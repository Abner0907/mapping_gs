#include "gcp.h"
#include "ui.h"
#include <ogr_spatialref.h>
#include <cmath>

namespace mg {
namespace {
enum Column { Ignore, Name, X, Y, Z, XYPrecision, ZPrecision, Longitude, Latitude, Height, Kind };
const QStringList columns{
    "忽略",     "名称",     "X/E · 经度",       "Y/N · 纬度",       "Z/U · 高度",
    "水平精度", "垂直精度", "对应 WGS 84 经度", "对应 WGS 84 纬度", "对应 WGS 84 高度",
    "类型"};

QStringList splitFields(const QString &text, QChar sep, bool merge) {
    QStringList fields;
    QString current;
    bool quoted = false;
    for (int i = 0; i < text.size(); ++i) {
        auto c = text.at(i);
        if (c == '"') {
            if (quoted && i + 1 < text.size() && text.at(i + 1) == '"') {
                current += c;
                ++i;
            } else
                quoted = !quoted;
        } else if (!quoted && (c == sep || (sep == ' ' && c.isSpace()))) {
            if (!merge || !current.isEmpty())
                fields << current.trimmed();
            current.clear();
        } else
            current += c;
    }
    require(!quoted, "引号未闭合");
    if (!merge || !current.isEmpty())
        fields << current.trimmed();
    return fields;
}
} // namespace
GroundImport importControlFile(QWidget *parent, const QString &file, int project, int vertical,
                               bool fixed, const QSet<QString> &names) {
    QFile stream(file);
    require(stream.open(QIODevice::ReadOnly), "无法打开像控点文件");
    auto lines = QString::fromUtf8(stream.readAll()).split('\n');
    require(!lines.isEmpty(), "文件为空");
    QDialog dialog(parent);
    dialog.setWindowTitle("格式与属性");
    dialog.resize(1000, 620);
    dialog.setObjectName("gcpImport");
    auto root = new QVBoxLayout(&dialog);
    root->addWidget(label(QFileInfo(file).fileName(), "fine"));
    auto middle = new QHBoxLayout;
    root->addLayout(middle, 1);
    auto attributes = new QFormLayout;
    attributes->setVerticalSpacing(10);
    middle->addLayout(attributes);
    attributes->addRow(label("文件格式", "heading"));
    QSpinBox skip;
    skip.setRange(0, lines.size());
    auto sep = choices({"逗号 ( , )", "分号 ( ; )", "制表符", "空格"});
    auto decimal = choices({"点 ( . )", "逗号 ( , )"});
    QCheckBox merge("连续分隔符号视为一个");
    int start = 0;
    while (start < lines.size() &&
           (lines[start].trimmed().isEmpty() || lines[start].trimmed().startsWith('#')))
        ++start;
    auto first = lines.value(start).trimmed();
    int delim = first.contains('\t') ? 2 : first.contains(';') ? 1 : first.contains(',') ? 0 : 3;
    sep->setCurrentIndex(delim);
    merge.setChecked(delim == 3);
    const QString delims = ",;\t ";
    auto rawHeader = splitFields(first, delims[delim], merge.isChecked());
    bool numeric = false;
    rawHeader.value(1).toDouble(&numeric);
    bool header =
        !numeric && first.contains(QRegularExpression("名称|点名|x|lat|经度|纬度|name|east",
                                                      QRegularExpression::CaseInsensitiveOption));
    skip.setValue(start + (header ? 1 : 0));
    attributes->addRow("忽略文件前几行", &skip);
    attributes->addRow("小数分隔符", decimal);
    attributes->addRow("列分隔符", sep);
    attributes->addRow(&merge);
    attributes->addRow(label("数据属性", "heading"));
    auto crs = choices({"已知坐标系", "任意坐标系"});
    QSpinBox input, target, height;
    for (auto box : {&input, &target, &height})
        box->setRange(0, 999999);
    bool degrees = header && (first.contains(QRegularExpression(
                                  "纬度|经度|lat|lon", QRegularExpression::CaseInsensitiveOption)) &&
                              !first.contains("对应"));
    input.setValue(degrees || !project ? 4326 : project);
    target.setValue(project);
    target.setSpecialValueText("自动选择 UTM");
    height.setValue(vertical);
    height.setSpecialValueText("椭球高 / 同输入");
    auto precision = choices({"使用默认精度  0.005 m", "使用自定义精度"});
    QCheckBox wgs("导入对应 WGS 84 坐标");
    if (header && first.contains("水平精度") && first.contains("垂直精度"))
        precision->setCurrentIndex(1);
    if (header && first.contains("对应") && first.contains("纬度") && (!fixed || !project))
        wgs.setChecked(true);
    attributes->addRow("像控点坐标系", crs);
    attributes->addRow("水平 EPSG", &input);
    attributes->addRow("项目 EPSG", &target);
    attributes->addRow("高程 EPSG", &height);
    attributes->addRow("数据精度", precision);
    attributes->addRow(&wgs);
    crs->setCurrentIndex((fixed && !project) || wgs.isChecked() ? 1 : 0);
    crs->setEnabled(!fixed);
    auto right = new QVBoxLayout;
    middle->addLayout(right, 1);
    right->addWidget(label("数据列定义", "heading"));
    QTableWidget data;
    data.setEditTriggers(QAbstractItemView::NoEditTriggers);
    data.horizontalHeader()->setVisible(false);
    data.verticalHeader()->setDefaultSectionSize(31);
    data.setObjectName("gcpImportPreview");
    right->addWidget(&data);
    auto hint =
        label("请核对经纬度顺序和单位。任意坐标系使用米，自动像控需要对应 WGS 84 坐标。", "fine");
    hint->setWordWrap(true);
    right->addWidget(hint);
    auto status = label("");
    status->setWordWrap(true);
    auto buttons = new QDialogButtonBox(QDialogButtonBox::Cancel | QDialogButtonBox::Ok);
    auto accept = buttons->button(QDialogButtonBox::Ok);
    accept->setText("导入");
    accept->setObjectName("primary");
    buttons->button(QDialogButtonBox::Cancel)->setText("取消");
    root->addLayout(row({status, buttons}));
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    GroundImport parsed;
    QList<QComboBox *> boxes;
    QList<QPair<int, QStringList>> rows;
    auto validate = [&] {
        accept->setEnabled(false);
        status->setStyleSheet("color:#ff857f");
        parsed = {};
        try {
            bool known = crs->currentIndex() == 0;
            bool custom = precision->currentIndex() == 1;
            input.setEnabled(known);
            target.setEnabled(known && !fixed);
            height.setEnabled(known && !fixed);
            wgs.setEnabled(!known);
            require(!(sep->currentIndex() == 0 && decimal->currentIndex() == 1),
                    "小数分隔符与列分隔符不能相同");
            require(!rows.isEmpty(), "没有可导入的点");
            QMap<int, int> mapping;
            for (int j = 0; j < boxes.size(); ++j) {
                int key = boxes[j]->currentIndex();
                if (!key)
                    continue;
                require(!mapping.contains(key), "列标题重复　" + columns[key]);
                mapping[key] = j;
            }
            QList<int> needed{Name, X, Y, Z};
            if (custom)
                needed << XYPrecision << ZPrecision;
            if (!known && wgs.isChecked())
                needed << Longitude << Latitude << Height;
            for (int k : needed)
                require(mapping.contains(k), "列标题必须包含　" + columns[k]);
            if (known) {
                require(input.value() != 0, "请选择输入水平坐标系");
                parsed.epsg = target.value();
                parsed.vertical = height.value();
                if (parsed.vertical) {
                    OGRSpatialReference cr;
                    require(cr.importFromEPSG(parsed.vertical) == OGRERR_NONE && cr.IsVertical() &&
                                std::abs(cr.GetLinearUnits() - 1) < 1e-8,
                            "高程 EPSG 无效");
                }
                if (parsed.epsg)
                    projectGPS({0., 0., 0.}, parsed.epsg);
            }
            QSet<QString> taken = names;
            for (const auto &line : rows) {
                auto prefix = QString("第 %1 行　").arg(line.first);
                auto val = [&](int key) { return line.second.value(mapping.value(key, -1)); };
                auto num = [&](int key) {
                    bool valid = false;
                    auto s = val(key);
                    if (decimal->currentIndex())
                        s.replace(',', '.');
                    double value = s.toDouble(&valid);
                    require(valid && std::isfinite(value), prefix + columns[key] + "无效");
                    return value;
                };
                GroundPoint point;
                point.name = val(Name);
                require(!point.name.isEmpty() && !taken.contains(point.name), prefix + "名称为空或重复");
                taken.insert(point.name);
                point.xyz = V(num(X), num(Y), num(Z));
                if (custom) {
                    point.xy = num(XYPrecision);
                    point.z = num(ZPrecision);
                    require(point.xy > 0 && point.z > 0 && point.xy <= 10000 && point.z <= 10000,
                            prefix + "水平和垂直精度必须在 (0, 10000] m 内");
                }
                auto role = val(Kind).toLower();
                point.check = role == "检查点" || role == "check" || role == "checkpoint" ||
                              role == "1" || role == "cp";
                require(point.check || role.isEmpty() || role == "控制点" || role == "control" ||
                            role == "gcp" || role == "0",
                        prefix + "类型应为控制点或检查点");
                if (known && (input.value() != parsed.epsg || !parsed.epsg)) {
                    V llh = unprojectGPS(point.xyz, input.value());
                    require(std::abs(llh[0]) <= 180 && std::abs(llh[1]) <= 90, prefix + "经纬度越界");
                    if (!parsed.epsg)
                        parsed.epsg = (llh[1] >= 0 ? 32600 : 32700) +
                                      std::clamp(int((llh[0] + 180) / 6) + 1, 1, 60);
                    point.xyz = projectGPS(llh, parsed.epsg);
                }
                if (!known && wgs.isChecked()) {
                    point.wgs = V(num(Longitude), num(Latitude), num(Height));
                    require(std::abs((*point.wgs)[0]) <= 180 && std::abs((*point.wgs)[1]) <= 90,
                            prefix + "对应经纬度越界");
                }
                parsed.points.append(point);
            }
            status->setStyleSheet("color:#60dcad");
            status->setText(QString("可导入 %1 个点   ").arg(parsed.points.size()) +
                            (parsed.epsg ? QString("EPSG %1").arg(parsed.epsg) : QString("任意坐标系")));
            accept->setEnabled(true);
        } catch (const std::exception &e) {
            status->setText(QString::fromUtf8(e.what()));
        }
    };
    auto rebuild = [&] {
        auto old = boxes;
        QList<int> mapping;
        for (auto box : old)
            mapping << box->currentIndex();
        boxes.clear();
        rows.clear();
        data.setRowCount(0);
        int width = 0;
        try {
            for (int k = skip.value(); k < lines.size(); ++k) {
                auto text = lines[k].trimmed();
                if (text.isEmpty() || text.startsWith('#'))
                    continue;
                auto fields = splitFields(text, delims[sep->currentIndex()], merge.isChecked());
                require(fields.size() <= 128, "文件列数超过 128，请检查列分隔符");
                width = std::max(width, int(fields.size()));
                rows.append({k + 1, fields});
            }
        } catch (const std::exception &e) {
            accept->setEnabled(false);
            status->setText(QString::fromUtf8(e.what()));
            return;
        }
        data.setColumnCount(width);
        data.setRowCount(1 + std::min<int>(rows.size(), 200));
        data.setRowHeight(0, 40);
        for (int i = 0; i < width; ++i) {
            int kind = i < 4 ? i + 1 : Ignore;
            if (i == 4 && width == 5)
                kind = Kind;
            if (precision->currentIndex() && i == width - 2)
                kind = XYPrecision;
            if (precision->currentIndex() && i == width - 1)
                kind = ZPrecision;
            if (wgs.isChecked() && i >= 4 && i <= 6)
                kind = Longitude + i - 4;
            if (header && skip.value() > start) {
                auto text = rawHeader.value(i).toLower();
                if (text.contains("纬度") || text.startsWith("lat"))
                    kind = text.contains("对应") ? Latitude : Y;
                if (text.contains("经度") || text.startsWith("lon"))
                    kind = text.contains("对应") ? Longitude : X;
                if (text.contains("水平精度"))
                    kind = XYPrecision;
                if (text.contains("垂直精度"))
                    kind = ZPrecision;
                if (text.contains("类型") || text == "role")
                    kind = Kind;
            }
            auto box = choices(columns);
            boxes << box;
            box->setCurrentIndex(mapping.value(i, kind));
            data.setCellWidget(0, i, box);
            data.setColumnWidth(i, 147);
            QObject::connect(box, &QComboBox::currentIndexChanged, &dialog, validate);
            for (int r = 1; r < data.rowCount(); ++r)
                data.setItem(r, i, new QTableWidgetItem(rows[r - 1].second.value(i)));
        }
        validate();
    };
    QObject::connect(&skip, &QSpinBox::valueChanged, &dialog, rebuild);
    QObject::connect(sep, &QComboBox::currentIndexChanged, &dialog, rebuild);
    QObject::connect(&merge, &QCheckBox::toggled, &dialog, rebuild);
    QObject::connect(precision, &QComboBox::currentIndexChanged, &dialog, [&] {
        if (boxes.size() >= 6 && precision->currentIndex()) {
            boxes.at(boxes.size() - 2)->setCurrentIndex(XYPrecision);
            boxes.last()->setCurrentIndex(ZPrecision);
        }
        validate();
    });
    QObject::connect(&wgs, &QCheckBox::toggled, &dialog, [&](bool checked) {
        if (checked && boxes.size() >= 7)
            for (int i = 4; i <= 6; ++i)
                boxes[i]->setCurrentIndex(Longitude + i - 4);
        validate();
    });
    for (auto box : {crs, decimal})
        QObject::connect(box, &QComboBox::currentIndexChanged, &dialog, validate);
    for (auto box : {&input, &target, &height})
        QObject::connect(box, &QSpinBox::valueChanged, &dialog, validate);
    rebuild();
    if (dialog.exec() != QDialog::Accepted)
        return {};
    return parsed;
}
} // namespace mg
