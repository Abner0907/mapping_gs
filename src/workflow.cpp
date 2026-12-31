#include "accuracy.h"
#include "ui.h"

namespace mg {
QStringList uiLanguages() {
    return {"简体中文", "English", "Français",  "日本語",  "Español",
            "한국어",   "Deutsch", "Português", "Italiano"};
}
// Translate UI captions only. Keys, project files and user-provided content
// must not depend on the language of the current workstation.
QString uiText(const QString &source) {
    int column = qApp->property("uiLanguage").toInt();
    if (!column || column >= 9 || column < 0)
        return source;
    static const auto dictionary = [] {
        static const unsigned char bytes[] = {
#include "language-data.inc"
        };
        const auto table = QString::fromUtf8(reinterpret_cast<const char *>(bytes), sizeof(bytes));
        QHash<QString, QStringList> rows;
        for (auto line : table.split('\n', Qt::SkipEmptyParts)) {
            auto parts = line.split('|');
            if (parts.size() == 9)
                rows.insert(parts.front(), parts);
        }
        return rows;
    }();
    static const QHash<QString, QString> aliases{{"可见光重建", "可见光"},
                                                 {"激光点云 / PLY", "激光雷达点云"},
                                                 {"多光谱指数", "多光谱"},
                                                 {"热红外测温", "热红外"}};
    auto it = dictionary.constFind(aliases.value(source, source));
    return it == dictionary.constEnd() ? source : it.value().at(column);
}
QStringList uiItems(QStringList items) {
    for (auto &item : items)
        item = uiText(item);
    return items;
}
QIcon symbol(QString key, QColor color) {
    QPixmap pix(96, 96);
    pix.fill(Qt::transparent);
    QPainter p(&pix);
    p.setRenderHint(QPainter::Antialiasing);
    p.scale(4, 4);
    p.setPen(QPen(color, 1.65, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    auto line = [&](QPolygonF points) { p.drawPolyline(points); };
    auto circle = [&](int x, int y, int r) { p.drawEllipse(QPoint(x, y), r, r); };
    if (key == "camera") {
        line({{2, 7}, {7, 7}, {9, 4}, {15, 4}, {17, 7}, {22, 7}, {22, 20}, {2, 20}, {2, 7}});
        circle(12, 13, 4);
    } else if (key == "bands" || key == "layers") {
        line({{2, 7}, {12, 2}, {22, 7}, {12, 12}, {2, 7}});
        for (int y : {12, 17})
            line({{2., double(y)}, {12., double(y + 5)}, {22., double(y)}});
    } else if (key == "cloud") {
        p.setPen(Qt::NoPen);
        p.setBrush(color);
        for (int i = -3; i <= 3; i++)
            for (int j = -3; j <= 3; j++)
                if (i * i + j * j <= 11)
                    p.drawEllipse(QPointF(12 + 3 * i, 12 + 2.6 * j + 1.4 * sin(i)), .81, .81);
    } else if (key == "heat") {
        circle(12, 17, 4);
        line({{9, 14}, {9, 4}, {11, 2}, {13, 2}, {15, 4}, {15, 14}});
        line({{12, 17}, {12, 9}});
        line({{18, 6}, {21, 6}});
        line({{18, 10}, {20, 10}});
    } else if (key == "back")
        line({{15, 4}, {7, 12}, {15, 20}});
    else if (key == "edit")
        line({{4, 20}, {5, 15}, {17, 3}, {21, 7}, {9, 19}, {4, 20}});
    else if (key == "folder")
        line({{2, 6}, {9, 6}, {11, 8}, {22, 8}, {22, 20}, {2, 20}, {2, 6}});
    else if (key == "copy") {
        p.drawRoundedRect(8, 8, 13, 13, 2, 2);
        line({{4, 16}, {3, 16}, {3, 3}, {16, 3}, {16, 4}});
    } else if (key == "bin") {
        line({{3, 6}, {21, 6}});
        line({{9, 3}, {15, 3}});
        line({{5, 6}, {7, 21}, {17, 21}, {19, 6}});
        line({{12, 10}, {12, 17}});
    } else if (key == "import" || key == "export") {
        line({{3, 15}, {3, 21}, {21, 21}, {21, 15}});
        if (key == "import") {
            p.translate(0, 17);
            p.scale(1, -1);
        }
        line({{6, 8}, {12, 2}, {18, 8}});
        line({{12, 2}, {12, 15}});
    } else if (key == "user") {
        circle(12, 7, 4);
        p.drawArc(3, 14, 18, 14, 0, 180 * 16);
    } else if (key == "messages") {
        p.drawRoundedRect(2, 5, 20, 14, 2, 2);
        line({{3, 6}, {12, 13}, {21, 6}});
    } else if (key == "help") {
        circle(12, 12, 10);
        p.drawArc(9, 6, 6, 6, 0, 180 * 16);
        line({{15, 9}, {12, 13}, {12, 14}});
        circle(12, 17, 0);
    } else if (key == "server") {
        for (int y : {4, 14}) {
            p.drawRoundedRect(3, y, 18, 6, 1, 1);
            p.drawPoint(7, y + 3);
            p.drawPoint(11, y + 3);
        }
    } else if (key == "search") {
        circle(10, 10, 7);
        line({{15, 15}, {21, 21}});
    } else if (key == "north") {
        line({{4, 21}, {12, 3}, {20, 21}, {12, 16}, {4, 21}});
    } else if (key == "pin") {
        circle(12, 9, 6);
        circle(12, 9, 2);
        line({{7, 12}, {12, 21}, {17, 12}});
    } else {
        circle(12, 12, 7);
        circle(12, 12, 2);
        p.translate(12, 12);
        for (int k = 0; k < (key == "settings" ? 8 : 4); ++k) {
            p.drawLine(0, 7, 0, 10);
            p.rotate(key == "settings" ? 45 : 90);
        }
    }
    return QIcon(pix);
}
QPushButton *glyph(QString key, QString title, Fn action, bool light) {
    auto b = button("", action, light ? "round" : "flat");
    b->setAccessibleName(title);
    b->setToolTip(uiText(title));
    b->setFixedSize(34, 34);
    b->setIcon(symbol(key, light ? QColor("#282d38") : QColor("#e6e7eb")));
    b->setIconSize(QSize(19, 19));
    return b;
}
int Window::chooseProject() {
    QDialog dialog(this);
    dialog.setWindowTitle(uiText("选择项目类型"));
    dialog.setMinimumWidth(680);
    QVBoxLayout box(&dialog);
    box.setContentsMargins(25, 18, 25, 28);
    box.setSpacing(16);
    box.addWidget(label("重建项目", "h1"));
    auto line = row({});
    box.addLayout(line);
    int selected = -1;
    for (int i : {0, 2, 1, 3}) {
        auto b = button(
            "",
            [&, i] {
                selected = i;
                dialog.accept();
            },
            "tile");
        auto text = QStringList{"可见光", "激光雷达点云", "多光谱", "热红外"}[i];
        b->setAccessibleName(uiText(text));
        b->setFixedSize(148, 148);
        auto l = new QVBoxLayout(b);
        l->setContentsMargins(5, 28, 5, 23);
        auto icon = label("");
        icon->setPixmap(symbol(QStringList{"camera", "cloud", "bands", "heat"}[i]).pixmap(43, 43));
        l->addWidget(icon, 0, Qt::AlignCenter);
        l->addWidget(label(text, "title"), 0, Qt::AlignCenter);
        for (auto child : b->findChildren<QLabel *>())
            child->setAttribute(Qt::WA_TransparentForMouseEvents);
        line->addWidget(b);
        if (!i)
            b->setFocus();
    }
    dialog.exec();
    return selected;
}
void Window::renameActive() {
    auto title =
        QInputDialog::getText(this, "重命名", "项目名称", QLineEdit::Normal, cfg["name"].toString())
            .trimmed();
    if (title.isEmpty())
        return;
    cfg["name"] = title;
    cfg["modified"] = stamp();
    store();
    heading->setText(title);
}
// Always read the selected batch, including its saved parameters. Edits to
// the next job must not change the report for a finished reconstruction.
void showQualityReport(QWidget *parent, QString folder) {
    const auto stats = load(path(folder, "quality.json"));
    const auto saved = load(path(folder, "settings.json"));
    const auto pdf = path(folder, "quality.pdf");
    require(!folder.isEmpty() && (!stats.empty() || QFileInfo::exists(pdf)),
            "当前批次没有可用的质量报告");
    QDialog dialog(parent);
    dialog.setWindowTitle(uiText("质量报告"));
    const auto data = stats.isEmpty() ? Json{} : accuracyData(folder, stats);
    dialog.resize(data.empty() ? QSize(810, 565) : QSize(1070, 670));
    QVBoxLayout layout(&dialog);
    auto title = label("", "h1");
    title->setTextFormat(Qt::PlainText);
    title->setText(stats["项目"].toString(saved["name"].toString()) + "   ·   " +
                   stats["完成时间"].toString());
    layout.addWidget(title);
    auto tabs = new QTabWidget;
    layout.addWidget(tabs, 1);
    auto page = [&](QString name, QStringList headings = QStringList{}) {
        auto table = new QTableWidget(0, headings.isEmpty() ? 2 : headings.size());
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table->setSelectionBehavior(QAbstractItemView::SelectRows);
        table->verticalHeader()->hide();
        table->horizontalHeader()->setStretchLastSection(true);
        if (headings.isEmpty()) {
            table->horizontalHeader()->hide();
            table->setColumnWidth(0, 240);
        } else {
            table->setHorizontalHeaderLabels(headings);
            table->setColumnWidth(0, 245);
        }
        if (!name.isEmpty())
            tabs->addTab(table, uiText(name));
        return table;
    };
    auto row = [](QTableWidget *table, const QStringList &values) {
        int i = table->rowCount();
        table->insertRow(i);
        for (int c = 0; c < values.size(); ++c) {
            auto item = new QTableWidgetItem(values[c]);
            item->setToolTip(values[c]);
            table->setItem(i, c, item);
        }
    };
    auto fields = [&](QTableWidget *table, QStringList keys) {
        for (auto k : keys)
            if (stats.contains(k)) {
                auto value = stats.value(k);
                if (value.isString() || value.isDouble() || value.isBool())
                    row(table, {uiText(k), value.isDouble() ? QString::number(value.toDouble(), 'g', 8)
                                                            : value.toVariant().toString()});
            }
    };
    QDoubleSpinBox *horizontal = nullptr, *vertical = nullptr;
    auto limits = [&] {
        return horizontal ? AccuracyLimits{horizontal->value(), vertical->value()} : AccuracyLimits{};
    };
    if (!data.isEmpty()) {
        const bool enabled =
            data["check"].toObject()["n"].toInt() > 0 && !data["incompleteChecks"].toBool();
        auto criteria = new QHBoxLayout;
        auto makeLimit = [&](QString caption) {
            auto spin = new QDoubleSpinBox;
            spin->setDecimals(4);
            spin->setRange(0., 9999.);
            spin->setSingleStep(.01);
            spin->setSpecialValueText(uiText("不比较"));
            spin->setSuffix(" m");
            spin->setEnabled(enabled);
            criteria->addWidget(label(caption));
            criteria->addWidget(spin);
            return spin;
        };
        horizontal = makeLimit("检查点平面 RMSE 限值");
        vertical = makeLimit("高程 RMSE 限值");
        criteria->addStretch();
        layout.insertLayout(1, criteria);
        auto status = label("");
        status->setWordWrap(true);
        status->setTextFormat(Qt::PlainText);
        auto update = [&, status] {
            status->setText(assessment(data, limits()) + (stats["来源"].toString().contains("合成")
                                                              ? "  合成样例，仅用于流程验证。"
                                                              : ""));
        };
        for (auto spin : {horizontal, vertical})
            QObject::connect(spin, &QDoubleSpinBox::valueChanged, &dialog, update);
        update();
        layout.insertWidget(2, status);

        auto number = [](QJsonValue v, int digits = 4) {
            if (!v.isDouble())
                return QStringLiteral("—");
            auto text = QString::number(v.toDouble(), 'f', digits);
            return text.startsWith('-') && text.toDouble() == 0 ? text.mid(1) : text;
        };
        auto delta = [&](const Json &p, int i) { return number(p["delta"].toArray().at(i)); };
        auto sheet = new QWidget;
        auto viewer = new QVBoxLayout(sheet);
        viewer->setContentsMargins(0, 4, 0, 0);
        auto toolbar = new QHBoxLayout;
        auto pageNumber = new QSpinBox;
        pageNumber->setMinimumWidth(112);
        auto zoom = new QComboBox;
        zoom->addItems({"适合宽度", "适合整页", "100%", "150%", "200%"});
        class PageView final : public QScrollArea {
          public:
            std::function<void()> fit;
            void resizeEvent(QResizeEvent *e) override {
                QScrollArea::resizeEvent(e);
                if (fit)
                    fit();
            }
        };
        auto area = new PageView;
        auto paper = new QLabel;
        area->setAlignment(Qt::AlignHCenter | Qt::AlignTop);
        area->setWidget(paper);
        auto pictures = std::make_shared<QList<QPicture>>();
        auto redraw = [pictures, pageNumber, zoom, paper, area]() {
            int i = pageNumber->value() - 1;
            if (i < 0 || i >= pictures->size())
                return;
            double width = std::max(280, area->viewport()->width() - 24);
            double factor =
                zoom->currentIndex() == 0 ? width / 794.
                : zoom->currentIndex() == 1
                    ? std::min(width / 794., std::max(200, area->viewport()->height() - 6) / 1123.)
                    : .5 * zoom->currentIndex();
            QPixmap pix(qRound(794 * factor), qRound(1123 * factor));
            pix.fill(Qt::white);
            QPainter brush(&pix);
            brush.scale(factor, factor);
            (*pictures)[i].play(&brush);
            brush.end();
            paper->setPixmap(pix);
            paper->resize(pix.size());
            area->verticalScrollBar()->setValue(0);
        };
        area->fit = [redraw, zoom] {
            if (zoom->currentIndex() < 2)
                redraw();
        };
        auto refresh = [&, pictures, pageNumber, redraw] {
            *pictures = reportPreview(stats, data, limits());
            QSignalBlocker guard(pageNumber);
            pageNumber->setRange(1, pictures->size());
            pageNumber->setSuffix(" / " + QString::number(pictures->size()));
            redraw();
        };
        toolbar->addWidget(button("上一页", [pageNumber] { pageNumber->stepDown(); }, "flat"));
        toolbar->addWidget(pageNumber);
        toolbar->addWidget(button("下一页", [pageNumber] { pageNumber->stepUp(); }, "flat"));
        toolbar->addWidget(zoom);
        toolbar->addStretch();
        toolbar->addWidget(label("图表预览 · 逐片明细及参数附录见导出 PDF", "fine"));
        viewer->addLayout(toolbar);
        viewer->addWidget(area);
        tabs->addTab(sheet, uiText("质量报告"));
        QObject::connect(pageNumber, &QSpinBox::valueChanged, paper, redraw);
        QObject::connect(zoom, &QComboBox::currentIndexChanged, paper, redraw);
        for (auto spin : {horizontal, vertical})
            QObject::connect(spin, &QDoubleSpinBox::editingFinished, sheet,
                             [sheet, refresh] { guarded(sheet, refresh); });
        QTimer::singleShot(0, sheet, [sheet, refresh] { guarded(sheet, refresh); });
        auto overview = new QWidget;
        auto blocks = new QVBoxLayout(overview);
        tabs->addTab(overview, uiText("精度概览"));
        auto metrics = page({}, {"统计对象", "样本数", "X RMSE", "Y RMSE", "Z RMSE", "平面 RMSE",
                                 "三维 RMSE", "平面最大值", "高程绝对最大值"});
        auto bias = page(
            {}, {"统计对象", "平均 ΔX", "平均 ΔY", "平均 ΔZ", "平面最大点", "高程最大点", "三维最大点"});
        auto group = [&](QString name, const Json &s) {
            row(metrics, {name, number(s["n"], 0), number(s["x"]), number(s["y"]), number(s["z"]),
                          number(s["h"]), number(s["xyz"]), number(s["maxH"]), number(s["maxZ"])});
            auto d = s["bias"].toArray();
            row(bias, {name, number(d.at(0)), number(d.at(1)), number(d.at(2)), s["nameH"].toString("—"),
                       s["nameZ"].toString("—"), s["name3"].toString("—")});
        };
        group("独立检查点", data["check"].toObject());
        group("控制点拟合", data["control"].toObject());
        const bool laser = data["laser"].toBool();
        if (!laser)
            group("相机 POS", data["pos"].toObject());
        auto block = [&](QString name, QTableWidget *table) {
            blocks->addWidget(label(name));
            auto header = table->horizontalHeader();
            header->setStretchLastSection(false);
            header->setSectionResizeMode(QHeaderView::Stretch);
            header->setMinimumSectionSize(88);
            for (int i = 0; i < table->rowCount(); ++i)
                for (int c = 0; c < table->columnCount(); ++c)
                    table->item(i, c)->setTextAlignment(Qt::AlignCenter);
            blocks->addWidget(table);
        };
        block("均方根误差与最大偏差（m）", metrics);
        block("平均偏差与优先复核对象", bias);
        const auto t = data["tie"].toObject();
        auto info = label("");
        info->setTextFormat(Qt::PlainText);
        info->setWordWrap(true);
        info->setText(
            QString("同名点观测 %1 条    RMS %2 px    中位数 %3 px    P95 %4 px    最大值 %5 px")
                .arg(number(t["n"], 0),
                     number(t.contains("rms") ? t["rms"] : stats["重投影 RMS (px)"], 3),
                     number(t["p50"], 3), number(t["p95"], 3), number(t["max"], 3)));
        if (laser)
            info->setText(
                "检查点与控制点按导入点对统计。水平半径 0.20 m 的邻域样本仅用于复核地表起伏。");
        blocks->addWidget(info);
        // Sort the displayed residuals numerically and keep missing values distinct from zero.
        auto sortable = [](QTableWidget *table, int first, int last) {
            class NumberItem final : public QTableWidgetItem {
              public:
                using QTableWidgetItem::QTableWidgetItem;
                bool operator<(const QTableWidgetItem &other) const override {
                    if (text() == "—" || other.text() == "—")
                        return text() == "—" && other.text() != "—";
                    return text().toDouble() < other.text().toDouble();
                }
            };
            for (int i = 0; i < table->rowCount(); ++i)
                for (int c = first; c <= last; ++c) {
                    auto item = new NumberItem(table->item(i, c)->text());
                    item->setToolTip(item->text());
                    item->setTextAlignment(Qt::AlignCenter);
                    table->setItem(i, c, item);
                }
            table->horizontalHeader()->setSortIndicator(-1, Qt::AscendingOrder);
            table->setSortingEnabled(true);
            table->resizeColumnsToContents();
        };
        auto note = label(
            "坐标误差单位为 m，Δ = 解算值 − 参考值。控制点拟合、POS 偏差和重投影误差不能代替独立检查。");
        note->setWordWrap(true);
        layout.insertWidget(3, note);
        for (auto message : data["warnings"].toArray()) {
            auto warn = label("");
            warn->setTextFormat(Qt::PlainText);
            warn->setText(message.toString());
            warn->setWordWrap(true);
            layout.addWidget(warn);
        }
        if (laser && !data["points"].toArray().empty()) {
            auto pts = page("逐点残差", {"点名", "类型", "ΔX", "ΔY", "ΔZ", "平面", "三维", "邻域点数",
                                         "最大绝对高差", "平均高差", "高程标准差", "高差 RMSE"});
            for (auto v : data["points"].toArray()) {
                const auto p = v.toObject(), s = p["sample"].toObject();
                row(pts,
                    {p["name"].toString(), p["check"].toBool() ? "检查点" : "控制点", delta(p, 0),
                     delta(p, 1), delta(p, 2), number(p["h"]), number(p["error"]), number(s["n"], 0),
                     number(s["maxAbs"]), number(s["mean"]), number(s["std"]), number(s["rms"])});
            }
            sortable(pts, 2, 11);
        } else if (!data["points"].toArray().empty()) {
            auto pts =
                page("逐点残差", {"点名", "类型", "刺点照片数", "可见照片数", "前方交会残差 m", "ΔX",
                                  "ΔY", "ΔZ", "平面", "三维", "RMS px", "最大值 px", "误差最大影像"});
            auto marks = page({}, {"点名", "影像", "标记", "Δu px", "Δv px", "距离 px", "交会距 m"});
            for (auto item : data["points"].toArray()) {
                const auto p = item.toObject(), peak = p["worst"].toObject();
                row(pts, {p["name"].toString(), p["check"].toBool() ? "检查点" : "控制点",
                          number(p.contains("marked") ? p["marked"] : p["n"], 0),
                          number(p["visible"], 0), number(p["intersection"]), delta(p, 0), delta(p, 1),
                          delta(p, 2), number(p["h"]), number(p["error"]), number(p["rms"], 3),
                          number(peak["error"], 3), peak["photo"].toString("—")});
                for (auto obs : p["marks"].toArray()) {
                    const auto m = obs.toObject();
                    row(marks, {p["name"].toString(), m["photo"].toString(),
                                stats["来源"].toString().contains("合成") ? "模拟"
                                : m["auto"].toBool()                      ? "自动"
                                                                          : "手动",
                                number(m["dx"], 3), number(m["dy"], 3), number(m["error"], 3),
                                number(m["rayDistance"])});
                }
            }
            sortable(pts, 2, 11);
            if (marks->rowCount()) {
                tabs->addTab(marks, uiText("刺点影像"));
                sortable(marks, 3, 6);
                marks->sortItems(5, Qt::DescendingOrder);
            } else
                delete marks;
        }
        if (!data["cameras"].toArray().empty()) {
            auto cams = page("逐片残差", {"影像", "POS 状态", "RTK 状态", "PPK 解算", "原始标志", "ΔX",
                                          "ΔY", "ΔZ", "平面", "三维", "观测数", "RMS px", "最大值 px"});
            for (auto item : data["cameras"].toArray()) {
                const auto p = item.toObject(), t = p["tie"].toObject();
                QString state = !p["located"].toBool()   ? "未定位"
                                : p["rejected"].toBool() ? "已排除"
                                : p.contains("delta")    ? "参与统计"
                                                         : "无残差";
                row(cams,
                    {p["name"].toString(), state, p["state"].toString("—"),
                     p["ppk"] == "fixed"   ? "固定"
                     : p["ppk"] == "float" ? "浮点"
                                           : "—",
                     number(p["rtk"], 0), delta(p, 0), delta(p, 1), delta(p, 2), number(p["h"]),
                     number(p["error"]), number(t["n"], 0), number(t["rms"], 3), number(t["max"], 3)});
            }
            sortable(cams, 4, 12);
        }
    }
    auto summary = page("成果概览");
    fields(summary,
           {"主成果",          "坐标系",     "输入照片",      "已定位相机",       "未定位相机",
            "重投影 RMS (px)", "空三稀疏点", "稠密匹配点",    "航测异常高程移除", "地面异常种子剔除",
            "地面点数",        "成果点数",   "高斯质量",      "训练 PSNR (dB)",   "DOM 像素",
            "DSM 像素",        "DEM 像素",   "高斯 DOM 像素", "耗时 (s)",         "任务标识"});
    auto pos = page("RTK / POS");
    fields(pos, {"POS 来源", "POS 数量", "MRK 匹配照片", "PPK 固定曝光", "PPK 浮点曝光",
                 "PPK 未覆盖曝光", "平差前 POS RMS (m)", "POS 拟合 RMS (m)", "最大 POS 残差 (m)",
                 "最大残差照片", "控制点 RMS (m)", "检查点 RMS (m)"});
    if (!stats.contains("PPK 固定曝光") && data["codes"].toObject().isEmpty())
        row(pos, {"RTK / PPK", "未记录固定解统计，不能根据照片坐标判定固定率"});
    auto cameras = load(path(folder, "scene.json"))["cameras"].toArray();
    if (cameras.isEmpty())
        cameras = load(path(folder, "at.json"))["cameras"].toArray();
    if (!cameras.isEmpty()) {
        auto photos =
            page("相机信息", {uiText("素材"), uiText("分辨率"), "f (px)", "cx (px)", "cy (px)"});
        for (auto item : cameras) {
            auto c = item.toObject();
            auto px = [&](QString k) {
                return c.contains(k) ? QString::number(c[k].toDouble(), 'f', 2) : QStringLiteral("—");
            };
            row(photos, {QFileInfo(c["photo"].toString()).fileName(),
                         QString("%1 × %2").arg(c["width"].toInt()).arg(c["height"].toInt()), px("f"),
                         px("cx"), px("cy")});
        }
    }
    auto params = page("软件参数");
    fields(params, {"软件版本", "训练后端", "高斯质量", "训练迭代", "细分评估视角", "高斯颜色",
                    "优化耗时 (ms)", "分类网格边长", "长度单位", "模型原点"});
    auto setting = [&](QString key, QString name, double scale = 1.) {
        if (saved[key].toDouble() > 0)
            row(params, {uiText(name), QString::number(scale * saved[key].toDouble())});
    };
    setting("workers", "CPU 线程");
    if (saved["ground"].toBool() || saved["dem"].toBool())
        setting("groundTolerance", "地面高差阈值");
    if (saved["dem"].toBool())
        setting("demGsd", "像元大小 (m)");
    if (saved["contours"].toBool())
        setting("contour", "等高距");
    if (saved["dom"].toBool())
        setting("gsd", "分辨率 (cm/px)", 100.);
    if (saved["mesh"].toBool())
        setting("meshEdge", "分块边长 (m)");
    auto actions = new QHBoxLayout;
    actions->addStretch();
    auto open = button(
        "打开 PDF",
        [&] {
            QString preview = pdf;
            if (!data.empty()) {
                static QTemporaryDir reports;
                require(reports.isValid(), "无法创建报告预览目录");
                preview = reports.filePath(QUuid::createUuid().toString(QUuid::WithoutBraces) + ".pdf");
                accuracyPdf(preview, stats, data, limits());
            }
            require(QDesktopServices::openUrl(QUrl::fromLocalFile(preview)), "无法打开 PDF 阅读器");
        },
        "flat");
    auto exportFile = button(
        "导出 PDF",
        [&] {
            auto file = QFileDialog::getSaveFileName(&dialog, uiText("导出 PDF"),
                                                     "quality-" + QFileInfo(folder).fileName() + ".pdf",
                                                     "PDF (*.pdf)");
            if (file.isEmpty())
                return;
            if (!file.endsWith(".pdf", Qt::CaseInsensitive))
                file += ".pdf";
            require(QFileInfo(file) != QFileInfo(pdf), "请另选文件名，保留原批次报告");
            if (!data.empty()) {
                accuracyPdf(file, stats, data, limits());
                return;
            }
            QFile src(pdf);
            QSaveFile dest(file);
            require(src.open(QIODevice::ReadOnly) && dest.open(QIODevice::WriteOnly),
                    "无法打开报告或导出目录");
            auto content = src.readAll();
            require(content.size() == src.size() && content.startsWith("%PDF-") &&
                        dest.write(content) == content.size() && dest.commit(),
                    "PDF 导出失败");
        },
        "primary");
    for (auto b : {open, exportFile}) {
        b->setEnabled(!data.empty() || QFileInfo::exists(pdf));
        actions->addWidget(b);
    }
    actions->addWidget(button("关闭", [&] { dialog.accept(); }, "flat"));
    layout.addLayout(actions);
    dialog.exec();
}

void Window::initHeader(QHBoxLayout *header) {
    auto rename = glyph("edit", "修改项目名称", [this] { renameActive(); });
    rename->setObjectName("rename");
    rename->hide();
    header->addWidget(rename);
    projectActions = new QWidget;
    projectActions->hide();
    auto actions = new QHBoxLayout(projectActions);
    actions->setContentsMargins(0, 0, 0, 0);
    report = button("质量报告", [this] { showQualityReport(this, runDir); }, "flat");
    actions->addWidget(report);
    actions->addWidget(button(
        "大疆智模",
        [this] {
            require(!dir.isEmpty(), "请先选择项目");
            libraryAction("转交编辑", dir, runDir.isEmpty() ? QString() : QFileInfo(runDir).fileName());
        },
        "flat"));
    actions->addWidget(button(
        "历史批次",
        [this] {
            sidebar->show();
            sections["历史批次与成果"]->setChecked(true);
            QTimer::singleShot(0, this, [this] { options->ensureWidgetVisible(history); });
        },
        "flat"));
    auto b = new QPushButton(uiText("应用"));
    b->setObjectName("flat");
    actions->addWidget(b);
    auto menu = new QMenu(b);
    b->setMenu(menu);
    connect(menu, &QMenu::aboutToShow, this, [this, menu] {
        menu->clear();
        auto entry = [&](QString name, Fn fn) {
            menu->addAction(uiText(name), this, [this, fn] { guarded(this, fn); });
        };
        if (cfg["type"].toInt() == 2)
            entry("农业应用 · 处方图", [this] { field(); });
        if (cfg["type"].toInt() == 3)
            entry("照片测温", [this] { thermalPhoto(); });
        if (cfg["type"].toInt() < 2)
            entry("精细化巡检", [this] { inspection(); });
        if (cfg["type"].toInt() < 2)
            entry("精细化巡检 · 导入底图", [this] {
                auto name =
                    QFileDialog::getOpenFileName(this, "选择实景网格或点云", dir,
                                                 "Terra 分块模型 / OBJ / LAS / LAZ (metadata.xml "
                                                 "Metadata.xml *.obj *.OBJ *.las *.LAS *.laz *.LAZ)");
                if (!name.isEmpty())
                    inspection(name);
            });
        entry("标注与测量", [this] {
            require(layers->count(), "请先完成空三或重建");
            if (!stage->currentIndex())
                switchView("AT");
            if (!stage->currentIndex())
                changeLayer();
            tools->show();
            mode->setCurrentIndex(1);
        });
        entry("量算记录", [this] { measurements(); });
        entry("打开成果目录", [this] {
            QDesktopServices::openUrl(QUrl::fromLocalFile(runDir.isEmpty() ? dir : runDir));
        });
        entry("保存项目", [this] { store(); });
    });
}
void Window::layoutProject(bool editing) {
    panes->setCurrentIndex(editing);
    split->insertWidget(editing ? 1 : 0, panes);
    split->setStretchFactor(editing ? 1 : 0, 0);
    split->setStretchFactor(editing ? 0 : 1, 1);
    sidebar->show();
    auto side = std::clamp(int(width() * (editing ? .29 : .26)), 360, 430);
    split->setSizes(editing ? QList<int>{width() - side, side} : QList<int>{side, width() - side});
    brand->setVisible(!editing);
    back->setVisible(editing);
    projectActions->setVisible(editing);
    findChild<QPushButton *>("rename")->setVisible(editing);
    coordinates->setVisible(editing && cfg["type"].toInt() < 2);
    toggle->setText(editing ? "»" : "«");
    badge->setVisible(!editing);
    nav->setVisible(editing);
    mapCamera->setChecked(true);
    map->cameras = view->cameras = true;
    map->selectedPin = -1;
    options->verticalScrollBar()->setValue(0);
    for (auto it = sections.begin(); it != sections.end(); ++it)
        it.value()->setChecked(it.key() == "素材" || it.key() == "处理" || it.key() == "预处理（空三）");
    stage->setCurrentIndex(0);
}
void Window::initNavigation() {

    nav = new QWidget;
    nav->hide();
    auto l = new QVBoxLayout(nav);
    l->setContentsMargins(0, 0, 0, 0);
    l->setSpacing(1);
    mapCamera = glyph(
        "camera", "显示或隐藏拍摄位置",
        [this] {
            map->cameras = view->cameras = mapCamera->isChecked();
            map->update();
            view->update();
        },
        true);
    mapCamera->setCheckable(true);
    mapCamera->setChecked(true);
    mapCamera->setStyleSheet("QPushButton:!checked {background:#abb1bb;}");
    l->addWidget(mapCamera, 0, Qt::AlignCenter);
    l->addSpacing(12);
    for (auto name : {"地图", "AT", "2D", "3D"}) {
        auto b = button(name, [this, name] { switchView(name); }, "viewChoice");
        b->setCheckable(true);
        b->setFixedWidth(std::max(40, b->fontMetrics().horizontalAdvance(b->text()) + 12));
        l->addWidget(b);
        selectors << b;
    }
    l->setContentsMargins(0, 16, 12, 0);
    map->onPin = [this](int i) {
        if (dir.isEmpty() || i < 0 || i >= indexedPins.size())
            return;
        photos->setCurrentRow(indexedPins[i], QItemSelectionModel::ClearAndSelect);
        hint->setText(photos->currentItem()->text() + "   ·   在照片列表中双击查看原片");
    };
    connect(stage, &QStackedWidget::currentChanged, this, [this] {
        nav->raise();
        updateNavigation();
    });
}
void Window::showMap() {
    mode->setCurrentIndex(0);
    stage->setCurrentIndex(0);
    nav->raise();
    updateNavigation();
}
void Window::switchView(QString category) {
    if (category == "地图") {
        showMap();
        return;
    }
    // Remember the explicit choice for each view within this batch.
    // Two previews can share a path with the primary model.
    int index = lastLayer.value(category, -1);
    if (index < 0) {
        for (int i = 0; i < layers->count(); ++i) {
            if (!layers->itemText(i).startsWith(category))
                continue;
            if (index < 0)
                index = i;
            auto file = layers->itemData(i).toString();
            if (file == "DOM.tif" || file == "NDVI.tif" || file == "Temperature.tif" ||
                (category == "3D" && file == modelName(runDir) &&
                 !layers->itemData(i, Qt::UserRole + 2).isValid())) {
                index = i;
                break;
            }
        }
    }
    if (index < 0 && category == "3D" && cfg["type"].toInt() == 1 && photos->count()) {
        photos->itemDoubleClicked(photos->currentItem() ? photos->currentItem() : photos->item(0));
        return;
    }
    if (index < 0) {
        updateNavigation();
        return;
    }
    if (layers->currentIndex() == index && view->layer == layers->itemData(index).toString() &&
        lastLayer.value(category, -1) == index) {
        stage->setCurrentIndex(1);
        updateNavigation();
        return;
    }
    layers->setCurrentIndex(index);
    changeLayer();
}
void Window::updateNavigation() {
    nav->raise();
    if (auto orbit = results->findChild<QPushButton *>("dragOrbit")) {
        bool active = stage->currentIndex() && !view->scene.points.empty();
        if (!active)
            orbit->setChecked(false);
        orbit->setEnabled(active);
    }
    report->setEnabled(!runDir.isEmpty());
    for (auto b : selectors) {
        bool mapButton = b->text() == uiText("地图");
        bool cloud = b->text() == "3D" && cfg["type"].toInt() == 1 && photos->count();
        bool available = mapButton || cloud;
        for (int i = 0; i < layers->count(); ++i)
            available |= layers->itemText(i).startsWith(b->text());
        b->setEnabled(available);
        b->setChecked(mapButton
                          ? !stage->currentIndex()
                          : stage->currentIndex() &&
                                (layers->currentText().startsWith(b->text()) ||
                                 (cloud && layers->currentIndex() < 0 && !view->scene.points.empty())));
    }
    mapCamera->setVisible(cfg["type"].toInt() != 1);
}
void Window::updateMaterial(bool locate) {
    int type = cfg["type"].toInt(), n = photos->count();
    const int payloads = type == 1 ? cfg["laserFolders"].toArray().size() : 0;
    if (auto form = qobject_cast<QFormLayout *>(imports->parentWidget()->layout())) {
        form->setRowVisible(imports, !n && !payloads);
        form->setRowVisible(photoInfo, n || payloads);
    }
    fileButton->setText(uiText(type == 1 ? "选择点云文件" : type == 0 ? "选择文件" : "选择照片"));
    photoFolder->setText(uiText(type == 1   ? "选择负载数据文件夹"
                                : type == 0 ? "选择文件夹"
                                            : "选择照片文件夹"));
    capture->setVisible(!type);
    countLabel->setText(payloads ? (n ? QString("负载目录 %1 个 · 点云 %2 个  ›").arg(payloads).arg(n)
                                      : QString("负载目录 %1 个 · 待追加解算点云  ›").arg(payloads))
                        : type == 1 ? QString("点云文件     %1 个      ›").arg(n)
                                    : QString("照片数量     %1 张      ›").arg(n));
    photos->setVisible(n && type != 0);
    map->pins.clear();
    indexedPins.clear();
    map->selectedPin = -1;
    const auto pos = cfg["pos"].toObject();
    bool rolling = false, l3 = n > 0 && !type;
    for (int i = 0; i < n; ++i) {
        auto name = photos->item(i)->data(Qt::UserRole).toString();
        if (!type && (!rolling || l3)) {
            auto item = photos->item(i);
            if (!item->data(Qt::UserRole + 10).isValid()) {
                auto model = cameraExif(name)["model"].toString();
                item->setData(Qt::UserRole + 10, rollingCamera(model));
                item->setData(Qt::UserRole + 11, l3Camera(model));
            }
            l3 = l3 && item->data(Qt::UserRole + 11).toBool();
            rolling |= item->data(Qt::UserRole + 10).toBool();
        }
        if (!pos.contains(name))
            continue;
        auto p = vec(pos[name]);
        indexedPins << i;
        if (photos->item(i)->isSelected())
            map->selectedPin = map->pins.size();
        map->pins.append(QPointF(p[0], p[1]));
    }
    posInfo->setText(QString("照片 POS     %1 / %2    ›").arg(indexedPins.size()).arg(n));
    controls["l3Optimize"]->setVisible(l3);
    controls["weakRtk"]->setVisible(!type);
    controls["rsOptimize"]->setProperty("eligible", rolling);
    controls["rsOptimize"]->setVisible(rolling && !cfg["orbit"].toBool());
    posInfo->setToolTip(uiText("查看或导入照片位置与姿态"));
    // Refresh size hints bottom up after exchanging the import and summary
    // rows. The scroll area may still cache the height of the hidden list.
    for (auto widget = photoInfo; widget && widget != options; widget = widget->parentWidget()) {
        if (auto layout = widget->layout()) {
            layout->invalidate();
            layout->activate();
        }
        widget->updateGeometry();
        if (widget == options->widget())
            break;
    }
    if (locate)
        map->home();
    else
        map->update();
    updateActions();
}
void Window::updateActions() {
    auto on = [&](QString key) { return static_cast<QCheckBox *>(controls[key])->isChecked(); };
    int type = cfg["type"].toInt();
    auto images = cfg["fusion"].toArray();
    auto laser = editBar->findChild<QPushButton *>("laserPhotos");
    if (laser) {
        laser->setVisible(type == 1);
        laser->setText(images.empty() ? uiText("添加可见光照片")
                                      : QString("融合影像 · %1").arg(images.size()));
        editBar->findChild<QPushButton *>("clearLaser")->setVisible(type == 1 && !images.empty());
        controls["laserImageOptimize"]->setVisible(type == 1 && !images.empty());
        controls["laserWeakRtk"]->setVisible(type == 1 && !images.empty());
    }
    bool survey = type >= 2 && on("surveyRaster");
    for (auto key : {"预处理（空三）", "定位与空三高级设置"})
        sectionBoxes[key]->setVisible(!type || survey);
    for (auto key : {"ppk", "autoFocal"})
        controls[key]->setEnabled(type == 0);
    for (auto b : editBar->findChildren<QPushButton *>())
        if (b->property("controlPointAction").toBool()) {
            b->setVisible(type == 0);
            b->setEnabled(photos->count() >= 2);
            auto draft = cfg["controlDraft"].toObject();
            int n = cfg["gcp"].toArray().size();
            auto status =
                draft["pending"].toBool() ? (n ? QString("已应用 + 草稿") : QString("草稿"))
                : n ? (cfg["baseline"].toDouble() > 0 ? QString("缩放约束") : QString("%1 个点").arg(n))
                    : QString("未设置");
            b->setText(uiText("像控点和约束") + "     " + uiText(status) + "   ›");
        }
    for (auto c : {"dense", "stereo", "cacheStereo"})
        controls[c]->setEnabled(!type);
    for (auto c : {"resume", "adaptive", "quickPolish", "steps", "edgeSupport", "shareDensity"})
        controls[c]->setEnabled(!type || (type == 1 && !images.empty()));
    if (type >= 2) {
        controls["orthoGsd"]->setEnabled(survey);
        controls["surveyRaster"]->setToolTip("光谱每组一张五波段或五张配准的 _B、_G、_R、_RE、_NIR "
                                             "TIFF。热红外为 R-JPEG 或单波段 TIFF。请核对焦距。");
    }
    bool output = cfg["type"].toInt() >= 2 || on("dom") || on("mesh") || on("gs") || on("pc") ||
                  on("dem") || on("contours") || on("tin");
    bool atOnly = !output && !cfg["type"].toInt();
    start->setProperty("atOnly", atOnly);
    start->setText(uiText(atOnly ? "空三" : "开始重建"));
    start->setEnabled(photos->count() >= (type && !survey ? 1 : 2) &&
                      (output || cfg["type"].toInt() == 0) && dir != active &&
                      state.value(dir) != "排队");
    at->setEnabled(start->isEnabled() && photos->count() >= 2);
    at->setVisible(output && (type == 0 || survey));
    auto epsg = static_cast<QDoubleSpinBox *>(controls["epsg"])->value();
    auto v = static_cast<QDoubleSpinBox *>(controls["verticalOut"])->value();
    bool local = !type && static_cast<QComboBox *>(controls["outputFrame"])->currentIndex() == 1;
    QString caption = epsg > 0 ? QString("EPSG:%1").arg(int(epsg)) : "坐标系 · 自动";
    if (!type && v > 0)
        caption += QString(" + %1").arg(int(v));
    coordinates->setText((local ? QString("任意坐标系") : caption) + "  ›");
}
void Window::drawRegion(QString key) {
    auto layer = layers->findData(cfg["type"].toInt() == 1 ? "cloud.ply" : "sparse.ply");
    require(layer >= 0, "请先完成空三或载入点云");
    layers->setCurrentIndex(layer);
    changeLayer();
    roiKey = key;
    mode->setCurrentIndex(key == "water" ? 6 : 5);
    if (cfg[key].toArray().size() >= 3)
        view->showMark({{"type", mode->currentIndex()},
                        {"points", cfg[key]},
                        {"text", "拖动顶点编辑，Ctrl + 左键移动范围，右键应用"}});
    else if (key != "water")
        hint->setText("左键编辑顶点，Ctrl + 左键移动范围，Delete 删点，右键或应用结束");
}
void Window::openPlan() {
    auto item = projects->currentItem();
    if (!item)
        return;
    auto filename = item->data(Qt::UserRole + 1).toString();
    auto root = item->data(Qt::UserRole).toString();
    auto folder = QFileInfo(filename).dir();
    bool agriculture = filename.endsWith("draft.json");
    QString layer =
        agriculture ? folder.dirName().mid(13) : QFileInfo(filename).completeBaseName().mid(11);
    if (agriculture)
        folder.cdUp();
    enter(root);
    auto i = history->findText(folder.dirName());
    require(i >= 0, "草稿对应批次不存在");
    if (i != history->currentIndex()) {
        history->setCurrentIndex(i);
        changeRun();
    }
    for (int k = 0; k < layers->count(); ++k)
        if (QFileInfo(layers->itemData(k).toString()).completeBaseName() == layer) {
            layers->setCurrentIndex(k);
            changeLayer();
            break;
        }
    if (agriculture)
        field();
    else
        inspection();
}

static const QStringList builtin = {"通用", "快速二维", "快速三维", "地形成果", "电力线", "农业"};
void Window::populateTemplates() {
    QSignalBlocker guard(preset);
    preset->clear();
    preset->addItem("自定义");
    if (cfg["type"].toInt() == 0)
        preset->addItems(builtin);
    auto custom = load(path(workspace, "templates.json"));
    for (auto name : custom.keys())
        if (custom[name].toObject()["type"].toInt(cfg["type"].toInt()) == cfg["type"].toInt())
            preset->addItem(name);
    preset->setCurrentIndex(std::max(0, preset->findText(cfg["template"].toString())));
}
void Window::useTemplate(QString name) {
    cfg = values();
    int i = builtin.indexOf(name);
    if (i >= 0 && cfg["type"].toInt() == 0) {
        for (auto key : {"computeMode", "computeAt", "computeDom", "computeMesh", "computeGs",
                         "computeCloud", "computeRaster"})
            cfg[key] = 0;
        for (auto k :
             {"pc",   "dom",        "gs",      "gsDom", "gsTiles",  "mesh", "meshPly", "editorPackage",
              "b3dm", "meshBlocks", "meshS3m", "s3mb",  "i3s",      "osgb", "fbx",     "las",
              "laz",  "tiles",      "pcd",     "dem",   "contours", "tin",  "ground",  "wire"})
            cfg[k] = false;
        cfg["route"] = i == 4 ? 2 : 0;
        cfg["mapScene"] = i == 5 ? 1 : 0;
        cfg["cloudScene"] = 0;
        cfg["features"] = i == 4 ? 1 : 0;
        cfg["gs"] = i == 0;
        cfg["dom"] = i == 0 || i == 1 || i == 5;
        cfg["mesh"] = i == 0 || i == 2;
        cfg["pc"] = i == 3 || i == 4;
        cfg["las"] = i == 3 || i == 4;
        cfg["wire"] = i == 4;
        for (auto k : {"dem", "contours", "tin", "ground"})
            cfg[k] = i == 3;
        cfg["quality"] = (i == 1 || i == 2) ? 0 : 1;
        cfg["meshQuality"] = i == 2 ? 2 : 0;
        cfg["dense"] = true;
        cfg["resolution"] = 0;
        cfg["gsd"] = 0;
        cfg["steps"] = 0;
        cfg["contour"] = 1.;
    } else {
        auto settings = load(path(workspace, "templates.json"))[name].toObject();
        for (auto key : settings.keys())
            if (controls.contains(key))
                cfg[key] = settings[key];
    }
    cfg["template"] = name;
    readFields();
    store();
}
void Window::templates(bool saveAs) {
    if (!saveAs) {
        preset->showPopup();
        return;
    }
    auto name = QInputDialog::getText(this, "处理参数存为模板", "模板名称").trimmed();
    if (name.isEmpty())
        return;
    require(!builtin.contains(name) && name != "自定义", "请使用其他模板名");
    auto file = path(workspace, "templates.json");
    auto set = load(file);
    if (set.contains(name) &&
        QMessageBox::question(this, "替换模板", name + " 已存在，确定替换？") != QMessageBox::Yes)
        return;
    Json params, all = values();
    for (auto key : controls.keys())
        params[key] = all[key];
    params["type"] = cfg["type"];
    set[name] = params;
    save(file, set);
    cfg["template"] = name;
    populateTemplates();
    store();
}

void Window::manager() {
    QDialog d(this);
    d.resize(880, 510);
    d.setWindowTitle(uiText("重建管理"));
    QVBoxLayout layout(&d);
    auto summary = label("", "h1");
    layout.addWidget(summary);
    QTableWidget table(0, 5);
    table.setHorizontalHeaderLabels({"项目", "任务", "状态", "进度", "当前阶段"});
    table.setSelectionMode(QAbstractItemView::SingleSelection);
    table.setSelectionBehavior(QAbstractItemView::SelectRows);
    table.setEditTriggers(QAbstractItemView::NoEditTriggers);
    table.horizontalHeader()->setStretchLastSection(true);
    table.setColumnWidth(0, 214);
    table.verticalHeader()->setVisible(false);
    layout.addWidget(&table);
    auto selectedRoot = [&]() -> QString {
        auto item = table.item(table.currentRow(), 0);
        return item ? item->data(Qt::UserRole).toString() : QString();
    };
    auto refreshRows = [&] {
        auto previous = selectedRoot();
        int current = 0;
        table.setRowCount(0);
        auto add = [&](QString root, Json config, QString state, QString percent, QString stage) {
            int r = table.rowCount();
            table.insertRow(r);
            QStringList row{config["name"].toString(), config["atOnly"].toBool() ? "空三" : "重建",
                            state, percent, stage};
            for (int col = 0; col < row.size(); ++col) {
                auto item = new QTableWidgetItem(row[col]);
                item->setToolTip(col ? row[col] : root);
                item->setData(Qt::UserRole, root);
                table.setItem(r, col, item);
            }
            if (root == previous)
                current = r;
        };
        if (!active.isEmpty())
            add(active, requests.value(active), cancel ? "停止中" : "进行中",
                QString::number(progress->value()) + "%", phase.value(active));
        for (auto &r : queue)
            add(r.dir, r.cfg, "排队", "—", "等待执行");
        for (auto &root : recent)
            if (root != active && state.value(root) != "排队")
                add(root, requests.value(root), state.value(root),
                    state.value(root) == "完成" ? "100%" : "—", phase.value(root));
        if (table.rowCount())
            table.selectRow(current);
        summary->setText(QString("本机任务    进行中 %1     排队 %2")
                             .arg(active.isEmpty() ? 0 : 1)
                             .arg(queue.size()));
    };
    auto queued = [&]() {
        for (int i = 0; i < queue.size(); ++i)
            if (queue.at(i).dir == selectedRoot())
                return i;
        require(false, "请选择队列中等待的任务");
        return -1;
    };
    auto stop = button("停止任务", [&] {
        auto root = selectedRoot();
        require(!root.isEmpty(), "请选择任务");
        if (root == active) {
            cancel = true;
            halt->setEnabled(false);
        } else {
            queue.removeAt(queued());
            state[root] = "已停止";
            phase[root] = "已从队列移除";
            updateActions();
            refresh();
        }
        refreshRows();
    });
    layout.addLayout(
        row({button("置顶",
                    [&] {
                        queue.move(queued(), 0);
                        refreshRows();
                    }),
             stop,
             button("继续 / 重试",
                    [&] {
                        auto root = selectedRoot();
                        require(state.value(root) == "已停止" || state.value(root) == "失败",
                                "请选择已停止或失败的任务");
                        auto settings = requests.value(root);
                        require(!settings.empty() && QFileInfo::exists(path(root, "project.json")),
                                "原任务已移动");
                        for (auto v : settings["photos"].toArray())
                            require(QFileInfo::exists(v.toString()), "素材已移动 " + v.toString());
                        state[root] = "排队";
                        queue.enqueue({root, settings});
                        process();
                        refresh();
                        refreshRows();
                    }),
             button("执行记录",
                    [&] {
                        auto root = selectedRoot();
                        require(!root.isEmpty(), "请选择任务");
                        logSearch->setText(requests.value(root)["name"].toString());
                        logState->setCurrentIndex(0);
                        logPanel->show();
                        d.accept();
                    }),
             button("打开项目",
                    [&] {
                        auto root = selectedRoot();
                        require(!root.isEmpty(), "请选择项目");
                        open(root);
                        d.accept();
                    }),
             button("共享节点", [&] { shared(); })}));
    layout.addWidget(
        label("本次会话的任务按提交时的参数执行。继续时复用匹配的空三和训练断点。", "fine"));
    QTimer timer;
    connect(&timer, &QTimer::timeout, &d, refreshRows);
    timer.start(750);
    refreshRows();
    d.exec();
}
} // namespace mg
