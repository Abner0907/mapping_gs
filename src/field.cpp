#include "canvas.h"
#include "fieldexport.h"
#include <QtConcurrent/QtConcurrentRun>
#include <opencv2/imgproc.hpp>
namespace mg {
bool editAtmosphere(QWidget *parent, Json &current) {
    QDialog d(parent);
    d.setWindowTitle(uiText("测温参数 · 大气修正"));
    QFormLayout form(&d);
    QDoubleSpinBox distance, humidity, air, dry, wet;
    distance.setRange(0, 50000);
    distance.setValue(current["distanceM"].toDouble());
    humidity.setRange(0, 100);
    humidity.setValue(current["humidityPct"].toDouble(50));
    air.setRange(-90, 120);
    air.setValue(current["airC"].toDouble(20));
    for (auto *v : {&dry, &wet}) {
        v->setRange(0, 1000);
        v->setDecimals(6);
        v->setSingleStep(.01);
    }
    dry.setValue(current["dryPerKm"].toDouble());
    wet.setValue(current["wetPerKm"].toDouble());
    form.addRow(uiText("目标距离 (m)"), &distance);
    form.addRow("相对湿度 (%)", &humidity);
    form.addRow(uiText("大气温度 (°C)"), &air);
    form.addRow(uiText("干燥消光系数 (1/km)"), &dry);
    form.addRow(uiText("饱和消光系数 (1/km)"), &wet);
    form.addRow(new QLabel("仅适用未经补偿的亮温。距离为零时关闭大气修正。\n根据实际波段和环境标定系数，"
                           "按相对湿度线性插值。"));
    auto feedback = new QLabel;
    form.addRow(feedback);
    QDialogButtonBox actions(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form.addRow(&actions);
    QObject::connect(&actions, &QDialogButtonBox::rejected, &d, &QDialog::reject);
    QObject::connect(&actions, &QDialogButtonBox::accepted, &d, [&] {
        double k = dry.value() + (wet.value() - dry.value()) * humidity.value() / 100.;
        if (wet.value() < dry.value() || (distance.value() > 0 && k <= 0) ||
            std::exp(-k * distance.value() / 1000.) < .05) {
            feedback->setText("请检查标定系数和距离。透过率应至少为 5%。");
            return;
        }
        current["distanceM"] = distance.value();
        current["airC"] = air.value();
        current["humidityPct"] = humidity.value();
        current["dryPerKm"] = dry.value();
        current["wetPerKm"] = wet.value();
        d.accept();
    });
    return d.exec() == QDialog::Accepted;
}
namespace {
QPolygonF unpackShape(Array edge, double h) {
    QPolygonF shape;
    for (auto v : edge) {
        auto a = vec(v);
        shape << QPointF(a[0], -a[1] * h);
    }
    return shape;
}
Array packShape(QPolygonF shape, double h) {
    Array out;
    for (auto p : shape)
        out.append(Array{clamp(p.x()), clamp(-p.y() / h), 0});
    return out;
}
void raster(QPainter &p, const Canvas &map, const QImage &img, double h, double alpha = 1) {
    p.save();
    p.setOpacity(alpha);
    p.drawImage(QRectF(map.xy({0, 0}), map.xy({1, -h})), img);
    p.restore();
}
} // namespace
void Window::panels() {
    store();
    QDialog d(this);
    d.setWindowTitle("辐射标定 · 1 至 3 组五波段标定板影像");
    d.resize(990, 680);
    QVBoxLayout layout(&d);
    QComboBox list;
    layout.addWidget(&list);
    auto entries = cfg["panels"].toArray();
    auto refresh = [&] {
        list.clear();
        for (auto a : entries)
            list.addItem(a.toObject()["name"].toString());
    };
    refresh();
    auto edit = [&](int index) {
        require(index >= 0 && index < 3 && index <= entries.size(), "最多三组，请选择要替换的标定组");
        auto file =
            QFileDialog::getOpenFileName(&d, "选择对齐的五波段标定图", {}, "TIFF (*.tif *.tiff *.TIF)");
        if (file.isEmpty())
            return;
        auto image = preview(file, 1);
        double h = double(image.height()) / image.width();
        auto src = entries.at(index < entries.size() ? index : index - 1).toObject();
        auto edge = unpackShape(src["boundary"].toArray(), h);
        QDialog box(&d);
        box.setWindowTitle("标定板 · 左键画边界或拖动，右键删除点，滚轮缩放");
        box.resize(860, 650);
        QVBoxLayout body(&box);
        Canvas map;
        body.addWidget(&map, 1);
        int drag = -1;
        map.draw = [&](QPainter &p) {
            raster(p, map, image, h);
            map.polygon(p, edge, "#f4bd53");
        };
        map.press = [&](QPointF p, Qt::MouseButton b, auto) {
            drag = map.nearest(edge, p);
            if (b == Qt::RightButton) {
                if (drag >= 0)
                    edge.removeAt(drag);
                drag = -1;
                return;
            }
            if (drag < 0) {
                edge << p;
                drag = edge.size() - 1;
            }
        };
        map.move = [&](QPointF pt) {
            if (drag >= 0)
                edge[drag] = pt;
        };
        QDoubleSpinBox values[5];
        QHBoxLayout inputs;
        body.addLayout(&inputs);
        for (int i = 0; i < 5; i++) {
            auto w = values + i;
            w->setDecimals(5);
            w->setRange(0, 1);
            w->setSingleStep(.01);
            w->setValue(src["reflectance"].toArray().at(i).toDouble());
            inputs.addWidget(label(QStringList{"蓝", "绿", "红", "红边", "近红外"}[i]));
            inputs.addWidget(w);
        }
        body.addLayout(row({button("清空边界",
                                   [&] {
                                       edge.clear();
                                       map.update();
                                   }),
                            button(
                                "记录板面与反射率",
                                [&] {
                                    Array refs;
                                    for (auto &v : values) {
                                        require(v.value() > 0, "输入每波段反射率 (0–1)");
                                        refs.append(v.value());
                                    }
                                    auto poly = packShape(edge, h);
                                    auto means = panelMeans(file, unpackShape(poly, -1));
                                    Json item{{"name", QFileInfo(file).fileName()},
                                              {"boundary", poly},
                                              {"reflectance", refs},
                                              {"measured", means}};
                                    if (index < entries.size())
                                        entries[index] = item;
                                    else
                                        entries.append(item);
                                    refresh();
                                    list.setCurrentIndex(index);
                                    box.accept();
                                },
                                "primary")}));
        QTimer::singleShot(0, &box, [&] { map.fit(QRectF(0, -h, 1, h)); });
        box.exec();
    };
    QPlainTextEdit summary;
    summary.setReadOnly(true);
    auto details = [&] { summary.setPlainText(QString::fromUtf8(QJsonDocument(entries).toJson())); };
    connect(&list, &QComboBox::currentIndexChanged, &d, details);
    details();
    layout.addWidget(&summary);
    layout.addLayout(
        row({button("添加", [&] { edit(entries.size()); }),
             button("替换", [&] { edit(list.currentIndex()); }),
             button("移除",
                    [&] {
                        if (list.currentIndex() >= 0) {
                            entries.removeAt(list.currentIndex());
                            refresh();
                            details();
                        }
                    }),
             button(
                 "应用",
                 [&] {
                     if (!entries.empty())
                         calibration(entries);
                     cfg["panels"] = entries;
                     static_cast<QCheckBox *>(controls["calibrate"])->setChecked(!entries.empty());
                     store();
                     d.accept();
                 },
                 "primary")}));
    d.exec();
}
class DoseLegend : public QWidget {
    QImage bar;

  public:
    double low = 0, high = 1;
    QString unit;
    DoseLegend() {
        setFixedSize(76, 310);
        setMouseTracking(true);
        cv::Mat1b ramp(256, 1);
        for (int i = 0; i < 256; ++i)
            ramp(i) = 255 - i;
        cv::Mat colors;
        cv::applyColorMap(ramp, colors, cv::COLORMAP_TURBO);
        cv::cvtColor(colors, colors, cv::COLOR_BGR2RGB);
        bar = QImage(colors.data, 1, 256, colors.step, QImage::Format_RGB888).copy();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.drawImage(QRect(27, 24, 20, 256), bar);
        p.drawText(QRect(0, 0, 76, 22), Qt::AlignCenter, QString::number(high, 'g', 5));
        p.drawText(QRect(0, 281, 76, 25), Qt::AlignCenter, QString::number(low, 'g', 5));
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        double v = low + (high - low) * clamp((279 - e->position().y()) / 255.);
        QToolTip::showText(e->globalPosition().toPoint(), QString::number(v, 'f', 3) + " " + unit, this);
    }
};
void Window::field() {
    require(!runDir.isEmpty(), "请先打开已重建的指数图");
    QStringList layers;
    for (auto n : {"NDVI", "NDRE", "GNDVI", "LCI", "OSAVI"})
        if (QFileInfo::exists(path(runDir, QString(n) + ".tif")))
            layers << n;
    require(!layers.empty(), "此批次没有多光谱指数图");
    auto active = QFileInfo(view->layer).completeBaseName();
    auto name = layers.contains(active) ? active : layers.first();
    QString file = path(runDir, name + ".tif"), folder = path(runDir, "prescription-" + name);
    auto image = preview(file, 1);
    double h = double(image.height()) / image.width();
    auto saved = load(path(folder, "draft.json"));
    auto edge = unpackShape(saved["field"].toArray(), h);
    Array marks = saved["marks"].toArray();
    QDialog d(this);
    d.resize(1140, 740);
    d.setWindowTitle("农业应用 · 处方图 · " + name);
    QHBoxLayout root(&d);
    DoseLegend legend;
    root.addWidget(&legend);
    legend.hide();
    Canvas map;
    root.addWidget(&map, 1);
    auto pane = new QScrollArea;
    pane->setWidgetResizable(true);
    pane->setFixedWidth(350);
    auto panel = new QWidget;
    panel->setObjectName("panel");
    pane->setWidget(panel);
    root.addWidget(pane);
    QVBoxLayout bar(panel);
    QCheckBox show(uiText("识别结果    F5")), overlay("处方图    F6"), obstacles("绕过障碍物    F7");
    show.setChecked(true);
    obstacles.setChecked(saved["avoid"].toBool(true));
    QCheckBox joinPasses(uiText("航带间停喷接驳")), detour("沿可作业区域绕行"), showRoute("显示航线");
    showRoute.setChecked(true);
    detour.setChecked(saved["detour"].toBool(true));
    detour.setToolTip("绕过障碍物时，可在地块内寻找不超过十倍幅宽的停喷路径。无法连通的航段另起一组。");
    joinPasses.setToolTip(
        "相邻航带经过掩膜检查后直线接驳。可开启绕行避开障碍，无法连通的航段另起一组。");
    joinPasses.setChecked(saved["joinPasses"].toBool(true));
    bar.addWidget(&show);
    auto mode = choices({"农田点", "标定点", "农田", "果树", "建筑", "地面", "水面", "电线杆",
                         "清除修正", "劣长势", "平均长势", "优长势"});
    QList<int> codes{0, 6, 7, 8, 5, 9, 4, 10, 11, 1, 2, 3};
    bar.addWidget(label("识别结果修正", "h1"));
    bar.addWidget(mode);
    QFormLayout form;
    bar.addLayout(&form);
    QFormLayout flight;
    auto spin = [&](QString key, QString label, double def, double min, double max) {
        auto w = new QDoubleSpinBox;
        w->setRange(min, max);
        w->setDecimals(3);
        w->setSingleStep(.05);
        w->setValue(saved[key].toDouble(def));
        if (key == "angle" || key == "width" || key == "height")
            flight.addRow(label, w);
        else
            form.addRow(label, w);
        return w;
    };
    auto radius = spin("radius", "画笔半径 m", 2, .01, 1000);
    auto width = spin("width", "航线宽度 (m)", 5, .01, 10000);
    auto height = spin("height", "相对作物高度 (m)", 3, .01, 500);
    auto angle = spin("angle", "航线角度 (°) · 从北顺时针", 0, -180, 180);
    if (saved.contains("angle") && !saved["northBearing"].toBool())
        angle->setValue(std::remainder(90. - saved["angle"].toDouble(), 360.));
    form.addRow(label("参数设置", "h1"));
    auto low = spin("low", "劣长势上限", .2, -100, 100);
    auto high = spin("high", "优长势下限", .6, -100, 100);
    auto units = choices({"升/亩", "公斤/亩"});
    units->setCurrentIndex(saved["unit"].toString() == "kg");
    form.addRow(uiText("用量单位"), units);
    QDoubleSpinBox doses[3];
    for (int i : {1, 2, 0}) {
        doses[i].setRange(0, 100000);
        doses[i].setDecimals(5);
        doses[i].setValue(saved["doses"].toArray().at(i).toDouble() / 15.);
        form.addRow(QStringList{"劣长势用量", "平均值用量", "优长势用量"}[i], &doses[i]);
    }
    QLabel result;
    result.setWordWrap(true);
    result.setMaximumWidth(310);
    QImage dose, recognition;
    QCheckBox detect("识别地物 · 应用时排除水面和障碍");
    detect.setChecked(saved["detectCover"].toBool());
    QLineEdit aboveGround(saved["aboveGround"].toString());
    aboveGround.setPlaceholderText(uiText("可选，同网格离地高度 m"));
    auto chooseHeight = button("选择 nDSM", [&] {
        auto file = QFileDialog::getOpenFileName(&d, "同网格离地高度，非地表高程", {},
                                                 "GeoTIFF (*.tif *.tiff *.TIF)");
        if (!file.isEmpty())
            aboveGround.setText(file);
    });
    auto key = label(
        "黄为农田候选，蓝为水面候选。提供离地高度后，绿为树冠，红为障碍。请在生成航线前核对。", "fine");
    key->setWordWrap(true);
    bar.addWidget(&detect);
    bar.addLayout(row({&aboveGround, chooseHeight}));
    bar.addWidget(key);
    auto visibility = [&] {
        for (auto item : QList<QWidget *>{&aboveGround, chooseHeight, key})
            item->setVisible(detect.isChecked());
    };
    visibility();
    connect(&detect, &QCheckBox::toggled, &d, visibility);
    Array lines;
    for (auto c : {&show, &overlay, &obstacles})
        connect(c, &QCheckBox::toggled, &d, [&] { map.update(); });
    connect(&overlay, &QCheckBox::toggled, &d,
            [&] { legend.setVisible(overlay.isChecked() && !dose.isNull()); });
    QString exportBatch;
    auto exportPlan = button("导出规划", [&] {
        require(!exportBatch.isEmpty(), "请先应用处方或生成航线");
        auto file = QFileDialog::getSaveFileName(
            &d, "导出规划图层 · 仅供 GIS 复核",
            path(folder, name + "-" + QFileInfo(exportBatch).fileName() + ".gpkg"),
            "GeoPackage (*.gpkg)");
        if (file.isEmpty())
            return;
        require(file.endsWith(".gpkg", Qt::CaseInsensitive), "请指定 .gpkg 扩展名");
        exportFieldPackage(exportBatch, file);
        result.setText("已导出 " + QFileInfo(file).fileName() + "，仅供 GIS 复核");
    });
    exportPlan->setToolTip("包含边界、修正标记及当前生成的作业条带或果树节点。导出三维前请选择 DSM。");
    auto clearExport = [&] {
        exportBatch.clear();
        exportPlan->setEnabled(false);
    };
    clearExport();
    bool applied = false;
    auto invalidate = [&] {
        applied = false;
        clearExport();
        lines = {};
        dose = {};
        recognition = {};
        overlay.setChecked(false);
        result.setText("参数或范围已更改，请重新应用");
        map.update();
    };
    for (auto b : {low, high, &doses[0], &doses[1], &doses[2]})
        connect(b, &QDoubleSpinBox::valueChanged, &d, invalidate);
    connect(units, &QComboBox::currentIndexChanged, &d, invalidate);
    connect(&detect, &QCheckBox::toggled, &d, invalidate);
    connect(&aboveGround, &QLineEdit::textChanged, &d, invalidate);
    for (auto b : {width, height, angle})
        connect(b, &QDoubleSpinBox::valueChanged, &d, [&] {
            clearExport();
            lines = {};
            map.update();
        });
    connect(&obstacles, &QCheckBox::toggled, &d, [&] {
        clearExport();
        lines = {};
        map.update();
    });
    auto orchard =
        choices({"连续喷洒 · 自动等距", "定点喷洒 · 自动树心", "定点喷洒 · 半自动", "定点喷洒 · 手动",
                 "连续喷洒 · 自动树心", "连续喷洒 · 半自动", "连续喷洒 · 手动"});
    orchard->setCurrentIndex(std::clamp(saved["orchard"].toInt(), 0, 6));
    flight.addRow(uiText("作业方式"), orchard);
    flight.addRow(&showRoute);
    connect(&showRoute, &QCheckBox::toggled, &d, [&] { map.update(); });
    flight.addRow(&joinPasses);
    flight.addRow(&detour);
    auto updateLink = [&] {
        detour.setEnabled(joinPasses.isChecked() && obstacles.isChecked() && !orchard->currentIndex());
    };
    updateLink();
    connect(orchard, &QComboBox::currentIndexChanged, &d, updateLink);
    connect(&joinPasses, &QCheckBox::toggled, &d, updateLink);
    connect(&obstacles, &QCheckBox::toggled, &d, updateLink);
    connect(&detour, &QCheckBox::toggled, &d, [&] {
        clearExport();
        lines = {};
        map.update();
    });
    joinPasses.setEnabled(!orchard->currentIndex());
    connect(orchard, &QComboBox::currentIndexChanged, &d,
            [&](int type) { joinPasses.setEnabled(!type); });
    connect(&joinPasses, &QCheckBox::toggled, &d, [&] {
        clearExport();
        lines = {};
        map.update();
    });
    QLineEdit dsm(saved["heightMap"].toString());
    dsm.setPlaceholderText(uiText("可选，DSM 高程单位 m"));
    auto pick = button("选择 DSM", [&] {
        auto file =
            QFileDialog::getOpenFileName(&d, "同坐标系 DSM，单位米", {}, "GeoTIFF (*.tif *.tiff *.TIF)");
        if (!file.isEmpty())
            dsm.setText(file);
    });
    flight.addRow(&dsm, pick);
    connect(&dsm, &QLineEdit::textChanged, &d, invalidate);
    auto separation = spin("treeSpacing", "最小株距 (m)", 3, .05, 1000);
    auto identify = button("识别树心", [&] {
        bool assisted = orchard->currentIndex() == 2 || orchard->currentIndex() == 5;
        auto candidate = crowns(file,
                                {{"field", packShape(edge, h)},
                                 {"marks", marks},
                                 {"treeSpacing", separation->value()},
                                 {"high", high->value()}},
                                assisted);
        require(!candidate.isEmpty(), "没有匹配的独立树冠。请检查优长势下限和株距。");
        Array kept;
        for (auto v : marks) {
            auto a = v.toArray();
            if (a.at(2).toInt() != 8 || (!a.at(4).toBool() && !assisted))
                kept.append(a);
        }
        if (assisted && QMessageBox::question(
                            &d, "确认半自动识别",
                            QString("以 %1 个匹配树心替换本次树心标注？没有匹配的标注将移除。")
                                .arg(candidate.size()),
                            QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
            return;
        for (auto v : candidate)
            kept.append(v);
        marks = kept;
        invalidate();
        show.setChecked(true);
        mode->setCurrentIndex(3);
        result.setText(QString("识别 %1 个候选树心，请核对并应用。").arg(candidate.size()));
    });
    bar.addWidget(identify);
    auto changeOrchard = [&] {
        identify->setVisible(orchard->currentIndex() % 3 != 0);
        separation->setEnabled(orchard->currentIndex() % 3 != 0);
        if (orchard->currentIndex())
            mode->setCurrentIndex(3);
        angle->setEnabled(!orchard->currentIndex() || orchard->currentIndex() == 4 ||
                          orchard->currentIndex() == 5);
        dsm.setVisible(orchard->currentIndex() >= 4);
        pick->setVisible(orchard->currentIndex() >= 4);
    };
    changeOrchard();
    connect(orchard, &QComboBox::currentIndexChanged, &d, [&] {
        changeOrchard();
        invalidate();
    });
    connect(separation, &QDoubleSpinBox::valueChanged, &d, invalidate);
    int brush = 0;
    int drag = -1;
    bool isMark = mode->currentIndex() != 0;
    auto dots = [&] {
        QPolygonF p;
        for (auto v : marks) {
            auto a = v.toArray();
            p << QPointF(a[0].toDouble(), -a[1].toDouble() * h);
        }
        return p;
    };
    map.draw = [&](QPainter &p) {
        raster(p, map, image, h);
        if (show.isChecked() && !recognition.isNull() && !overlay.isChecked())
            raster(p, map, recognition, h, .73);
        if (overlay.isChecked() && !dose.isNull())
            raster(p, map, dose, h, .7);
        map.polygon(p, edge, "#f6f2bc");
        p.setPen(QPen(QColor("#50f9ff"), 1.2));
        if (showRoute.isChecked())
            for (auto line : lines) {
                auto a = line.toArray();
                p.setPen(a.size() > 4 && a[4].toBool() ? QPen(QColor("#ffc365"), 1.6, Qt::DashLine)
                                                       : QPen(QColor("#50f9ff"), 1.2));
                p.drawLine(map.xy({a[0].toDouble(), -a[1].toDouble() * h}),
                           map.xy({a[2].toDouble(), -a[3].toDouble() * h}));
            }
        if (!show.isChecked())
            return;
        auto pts = dots();
        for (int k = 0; k < marks.size(); ++k) {
            int type = marks.at(k).toArray().at(2).toInt();
            if (type < 1 || type > 11)
                continue;
            auto q = map.xy(pts[k]);
            p.setPen(Qt::white);
            p.setBrush(
                QColor(QStringList{"#cc544e", "#ffca5e", "#42c788", "#237feb", "#1a2030", "#bb62da",
                                   "#e4e089", "#419b58", "#a28064", "#e24926", "#ffffff"}[type - 1]));
            p.drawEllipse(q, 6, 6);
        }
    };
    auto erase = [&] {
        invalidate();
        if (isMark && !marks.empty())
            marks.removeAt(drag >= 0 && drag < marks.size() ? drag : marks.size() - 1);
        if (!isMark && !edge.empty())
            edge.removeAt(drag >= 0 && drag < edge.size() ? drag : edge.size() - 1);
        drag = -1;
        map.update();
    };
    map.press = [&](QPointF p, Qt::MouseButton b, Qt::KeyboardModifiers mods) {
        brush = (mods & Qt::ControlModifier) ? 8 : codes.at(mode->currentIndex());
        isMark = brush > 0;
        invalidate();
        drag = map.nearest(isMark ? dots() : edge, p);
        if (b == Qt::RightButton) {
            if (drag >= 0)
                erase();
            return;
        }
        if (drag >= 0)
            return;
        if (!isMark) {
            edge << p;
            drag = edge.size() - 1;
            return;
        }
        auto x = clamp(p.x()), y = clamp(-p.y() / h);
        marks.append(Array{x, y, brush, radius->value()});
        drag = marks.size() - 1;
        if (brush == 6)
            result.setText(QString("标定点 %1 = %2").arg(name).arg(sampleRaster(file, {x, y})));
    };
    map.move = [&](QPointF p) {
        if (drag < 0)
            return;
        if (isMark && brush != 6 && !(brush == 8 && orchard->currentIndex())) {
            auto last = dots().last();
            if (QLineF(map.xy(last), map.xy(p)).length() > 6) {
                marks.append(Array{clamp(p.x()), clamp(-p.y() / h), brush, radius->value()});
                drag = marks.size() - 1;
            }
            return;
        }
        if (isMark) {
            auto mark = marks.at(drag).toArray();
            mark[0] = clamp(p.x());
            mark[1] = clamp(-p.y() / h);
            marks[drag] = mark;
        } else
            edge[drag] = p;
    };
    auto persist = [&] {
        saved =
            Json{{"field", packShape(edge, h)},
                 {"marks", marks},
                 {"radius", radius->value()},
                 {"width", width->value()},
                 {"low", low->value()},
                 {"high", high->value()},
                 {"doses", Array{15 * doses[0].value(), 15 * doses[1].value(), 15 * doses[2].value()}},
                 {"unit", units->currentIndex() ? "kg" : "L"},
                 {"height", height->value()},
                 {"angle",
                  orchard->currentIndex() ? std::remainder(90. - angle->value(), 360.) : angle->value()},
                 {"northBearing", !orchard->currentIndex()},
                 {"detour", detour.isChecked()},
                 {"avoid", obstacles.isChecked()},
                 {"joinPasses", joinPasses.isChecked()},
                 {"orchard", orchard->currentIndex()},
                 {"heightMap", dsm.text().trimmed()},
                 {"detectCover", detect.isChecked()},
                 {"aboveGround", aboveGround.text().trimmed()},
                 {"treeSpacing", separation->value()},
                 {"index", name}};
        QDir().mkpath(folder);
        save(path(folder, "draft.json"), saved);
        result.setText("草稿已保存");
    };
    auto compute = [&](bool write, bool route) {
        require(!route || applied, "请先应用处方图设置");
        persist();
        auto batch = write ? path(folder, QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz"))
                           : QString();
        auto plan = saved;
        plan["routes"] = route;
        if (write)
            clearExport();
        auto report = prescription(file, plan, batch);
        QString text =
            QString("有效面积   %1 亩\n预估总用量   %2 %3")
                .arg(report["有效面积 (m²)"].toDouble() * .0015, 0, 'f', 3)
                .arg(report[units->currentIndex() ? "估算总量 (kg)" : "估算总量 (L)"].toDouble(), 0, 'f',
                     3)
                .arg(units->currentIndex() ? "公斤" : "升");
        if (write) {
            auto raster =
                path(batch, units->currentIndex() ? "dose_kg_per_ha.tif" : "dose_L_per_ha.tif");
            auto range = rasterRange(raster);
            legend.low = range.first / 15.;
            legend.high = range.second / 15.;
            legend.unit = units->currentText();
            dose = preview(raster);
            if (detect.isChecked()) {
                recognition = coverPreview(batch);
                show.setChecked(true);
                text += QString("\n水面 %1 ㎡，树冠 %2 ㎡，障碍 %3 ㎡")
                            .arg(report["水面面积 (m²)"].toDouble(), 0, 'f', 1)
                            .arg(report["树冠面积 (m²)"].toDouble(), 0, 'f', 1)
                            .arg(report["障碍面积 (m²)"].toDouble(), 0, 'f', 1);
            }
            overlay.setChecked(!detect.isChecked() || route);
            legend.setVisible(overlay.isChecked());
            legend.update();
            applied = true;
            lines = load(path(batch, "overlay.json"))["segments"].toArray();
            if (route && orchard->currentIndex())
                text += QString("\n有效树心   %1 个，已导出 CSV").arg(report["有效作业树心"].toInt());
            else if (route)
                text += QString("\n作业分段 %1 个，用量区段 %2 个")
                            .arg(report["作业分段"].toInt())
                            .arg(report["独立作业条带"].toInt());
            if (report.contains("停喷接驳段"))
                text += QString("\n停喷接驳 %1 段，分为 %2 组")
                            .arg(report["停喷接驳段"].toInt())
                            .arg(report["未连接区段组"].toInt());
            if (report.contains("作业路径段"))
                text += QString("\n喷洒 %1 m，停喷 %2 m，绕行 %3 次")
                            .arg(report["喷洒长度 (m)"].toDouble(), 0, 'f', 1)
                            .arg(report["停喷长度 (m)"].toDouble(), 0, 'f', 1)
                            .arg(report["绕行次数"].toInt());
            if (report.contains("果树草稿节点"))
                text += QString("\n%1草稿 %2 个节点，%3 段，需人工核查，不可直接执行")
                            .arg(report["三维草稿"].toBool() ? "三维" : "相对高度")
                            .arg(report["果树草稿节点"].toInt())
                            .arg(report["果树规划分段"].toInt());
            exportBatch = batch;
            exportPlan->setEnabled(true);
            map.update();
        }
        result.setText(text);
    };
    bar.addWidget(&result);
    bar.addLayout(row({button("预估总用量", [&] { compute(false, false); }),
                       button("应用", [&] { compute(true, false); }, "primary")}));
    bar.addWidget(&overlay);
    bar.addWidget(label("作业规划", "h1"));
    bar.addWidget(&obstacles);
    bar.addLayout(&flight);
    auto generate = button("生成航线", [&] { compute(true, true); }, "primary");
    auto updateTitle = [&] {
        generate->setText(orchard->currentIndex() >= 4 ? "生成果树航线草稿"
                          : orchard->currentIndex()    ? "导出树心草稿"
                                                       : "生成航线");
    };
    connect(orchard, &QComboBox::currentIndexChanged, &d, updateTitle);
    updateTitle();
    bar.addLayout(row({generate, exportPlan}));
    bar.addLayout(row({button("删点", erase), button("保存", persist), button("导出目录", [&] {
                           persist();
                           QDesktopServices::openUrl(QUrl::fromLocalFile(folder));
                       })}));
    auto note = label("树冠候选基于优长势阈值和株距，请核对。用量为整块估算。角度从投影东向逆时针计。条"
                      "带可选停喷直线接驳，未校验转弯、净空和飞"
                      "行安全，仅供规划。",
                      "fine");
    note->setWordWrap(true);
    bar.addWidget(note);
    bar.addStretch();
    auto shortcut = [&](QString key, Fn fn) {
        connect(new QShortcut(QKeySequence(key), &d), &QShortcut::activated, &d,
                [&, fn] { guarded(&d, fn); });
    };
    shortcut("Ctrl+S", persist);
    shortcut("Delete", erase);
    shortcut("F5", [&] { show.toggle(); });
    shortcut("F6", [&] { overlay.toggle(); });
    shortcut("F7", [&] { obstacles.toggle(); });
    shortcut("Tab", [&] { mode->setCurrentIndex(mode->currentIndex() == 0 ? 1 : 0); });
    connect(mode, &QComboBox::currentIndexChanged, &d, [&](int i) {
        isMark = i != 0;
        drag = -1;
    });
    QTimer::singleShot(0, &d, [&] { map.fit(QRectF(0, -h, 1, h)); });
    d.exec();
}

void Window::flightTrack(bool recompute) {
    require(!dir.isEmpty(), "请先打开项目");
    auto name = cfg["trajectory"].toString();
    if (recompute || name.isEmpty()) {
        QDialog prompt(this);
        prompt.setWindowTitle(uiText("POS 解算"));
        QFormLayout form(&prompt);
        auto mode = choices(uiItems({"数据原始 POS", "本地 PPK"}));
        mode->setCurrentIndex(1);
        form.addRow(uiText("解算方式"), mode);
        QLineEdit flight, base, nav, attitude;
        auto pick = [&](QLineEdit &field, QString title, QString mask) {
            auto btn = button("选择", [&, title, mask, box = &field] {
                auto file = mask.isEmpty()
                                ? QFileDialog::getExistingDirectory(&prompt, title)
                                : QFileDialog::getOpenFileName(&prompt, title, flight.text(), mask);
                if (!file.isEmpty())
                    box->setText(file);
            });
            form.addRow(uiText(title), row({&field, btn}));
            return btn;
        };
        pick(flight, "机载数据目录", {});
        auto loadBase = pick(base, "基站观测文件",
                             "OBS / RTCM (*.obs *.OBS *.??o *.??O *.rtcm3 *.RTB *.rtb *.dat *.DAT)");
        pick(nav, "星历文件", "NAV (*.nav *.NAV *.??n *.??N *.??p *.??P)");
        pick(attitude, "IMU 或姿态（可选）", "CSV (*.csv *.CSV)");
        connect(mode, &QComboBox::currentIndexChanged, &prompt, [&, loadBase](int index) {
            base.setEnabled(index == 1);
            loadBase->setEnabled(index == 1);
        });
        QDateTimeEdit date;
        date.setDisplayFormat("yyyy-MM-dd HH:mm:ss");
        date.setDateTime(QDateTime::currentDateTimeUtc());
        date.setEnabled(false);
        QCheckBox manual(uiText("指定 GPST 日期"));
        connect(&manual, &QCheckBox::toggled, &date, &QWidget::setEnabled);
        form.addRow(&manual, &date);
        auto tip = label(
            "原始模式读取目录中的 RTB。本地 PPK 可指定另一目录的基站和星历，留空时自动查找。仅支持 "
            "RTCM3 或 RINEX。IMU 输入为标准 CSV，默认零杆臂和自动 UTM。");
        tip->setWordWrap(true);
        form.addRow(tip);
        form.addRow(row({button("取消", [&] { prompt.reject(); }),
                         button("开始解算", [&] { prompt.accept(); }, "primary")}));
        prompt.resize(580, 340);
        if (!prompt.exec())
            return;
        auto input = flight.text().trimmed();
        require(QFileInfo(input).isDir(), "请选择机载数据目录");
        Json station{{"original", mode->currentIndex() == 0},
                     {"base", base.text().trimmed()},
                     {"nav", nav.text().trimmed()},
                     {"attitude", attitude.text().trimmed()}};
        if (manual.isChecked())
            station["gpst"] = QDateTime(QDate(1980, 1, 6), QTime(0, 0), Qt::UTC)
                                  .secsTo(QDateTime(date.date(), date.time(), Qt::UTC));
        name = "track-" + QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz");
        auto dest = path(dir, name);
        QProgressDialog progress("正在解算 GNSS 位置轨迹…", "停止", 0, 0, this);
        progress.setWindowModality(Qt::ApplicationModal);
        std::atomic_bool stop = false;
        QFutureWatcher<QString> task;
        connect(&progress, &QProgressDialog::canceled, &progress, [&] { stop = true; });
        connect(&task, &QFutureWatcher<QString>::finished, &progress, &QDialog::accept);
        Array samples;
        task.setFuture(QtConcurrent::run([input, dest, &stop, station, &samples]() -> QString {
            try {
                solveTrajectory(input, dest, &stop, station, &samples);
                return {};
            } catch (const std::exception &e) {
                return QString::fromUtf8(e.what());
            }
        }));
        if (!task.isFinished())
            progress.exec();
        if (!task.isFinished())
            stop = true;
        task.waitForFinished();
        if (stop)
            return;
        auto error = task.result();
        require(error.isEmpty(), error);
        cfg["trajectory"] = name;
        cfg.remove("flightSamples");
        cfg.remove("poseFile");
        if (!samples.empty()) {
            cfg["poseFile"] = "pose.csv";
            cfg["flightSamples"] = samples;
            static_cast<QCheckBox *>(controls["stripReport"])->setChecked(true);
        }
        store();
    }
    require(QRegularExpression("^track-[0-9]{8}-[0-9]{6}-[0-9]{3}$").match(name).hasMatch(),
            "无效轨迹目录");
    auto folder = path(dir, name);
    auto stats = load(path(folder, "quality.json"));
    QFile f(path(folder, "track.csv"));
    require(f.open(QFile::ReadOnly), "轨迹不存在，请重新解算");
    f.readLine();
    QPolygonF pts;
    vector<double> times;
    vector<int> quality;
    QPointF origin;
    while (!f.atEnd()) {
        auto s = f.readLine().trimmed().split(',');
        require(s.size() == 9 && pts.size() < 2000000, "轨迹表字段错误或超过 200 万历元");
        bool valid = false;
        auto stamp = s[0].toDouble(&valid);
        require(valid && std::isfinite(stamp) && (times.empty() || stamp >= times.back()),
                "轨迹时间异常");
        QPointF ll(s[4].toDouble(), s[5].toDouble());
        if (times.empty())
            origin = ll;
        pts << QPointF((ll.x() - origin.x()) * std::cos(origin.y() * CV_PI / 180.) * 111320,
                       (ll.y() - origin.y()) * 110574);
        times.push_back(stamp);
        quality.push_back(s[7].toInt());
    }
    require(times.size() >= 2, "轨迹历元不足");
    QDialog dlg(this);
    dlg.setWindowTitle("GNSS 轨迹 · 选择有效区段");
    dlg.resize(880, 630);
    QVBoxLayout layout(&dlg);
    layout.addWidget(label(QString("固定解 %1   浮点解 %2    固定率 %3%    最大间隔 %4 s")
                               .arg(stats["PPK 固定历元"].toInt())
                               .arg(stats["PPK 浮点历元"].toInt())
                               .arg(stats["固定率 (%)"].toDouble(), 0, 'f', 2)
                               .arg(stats["最大历元间隔 (s)"].toDouble(), 0, 'f', 3),
                           "h1"));
    layout.addWidget(label(
        "绿为固定解，橙为浮点解。左键定起点，右键定终点。仅按时间裁切已解算 LAS / LAZ，未融合 IMU。"));
    Canvas map;
    layout.addWidget(&map, 1);
    QSlider a(Qt::Horizontal), b(Qt::Horizontal);
    a.setRange(0, int(times.size() - 1));
    b.setRange(0, a.maximum());
    b.setValue(b.maximum());
    QLabel period;
    auto refresh = [&] {
        period.setText(QString("GPST  %1 — %2    时长 %3 秒")
                           .arg(times[a.value()], 0, 'f', 3)
                           .arg(times[b.value()], 0, 'f', 3)
                           .arg(times[b.value()] - times[a.value()], 0, 'f', 3));
        map.update();
    };
    map.draw = [&](QPainter &p) {
        for (int i = 1; i < pts.size(); ++i) {
            if (times[i] - times[i - 1] > 2)
                continue;
            p.setPen(QPen(i <= a.value() || i > b.value() ? QColor("#596676")
                          : quality[i] == 1               ? QColor("#67e1a0")
                                                          : QColor("#f8a648"),
                          2.1));
            p.drawLine(map.xy(pts[i - 1]), map.xy(pts[i]));
        }
        p.setPen(QPen(Qt::white, 2));
        for (auto s : {&a, &b}) {
            auto pos = map.xy(pts[s->value()]);
            p.drawEllipse(pos, 5, 5);
            p.drawText(pos + QPointF(7, -4), s == &a ? "起点" : "终点");
        }
    };
    map.press = [&](QPointF p, Qt::MouseButton key, auto) {
        int id = map.nearest(pts, p, 15);
        if (id >= 0)
            (key == Qt::LeftButton ? a : b).setValue(id);
    };
    for (auto slider : {&a, &b}) {
        layout.addLayout(row({label(slider == &a ? "起点" : "终点"), slider}));
        connect(slider, &QSlider::valueChanged, &dlg, refresh);
    }
    layout.addWidget(&period);
    layout.addLayout(row(
        {button("最长连续固定解",
                [&] {
                    int best = -1, finish = -1, left = 0;
                    double duration = 0;
                    for (int k = 0; k < int(times.size()); k++) {
                        if (quality[k] != 1) {
                            left = k + 1;
                            continue;
                        }
                        if (k > left && times[k] - times[k - 1] > 2.)
                            left = k;
                        if (times[k] - times[left] > duration) {
                            best = left;
                            finish = k;
                            duration = times[k] - times[left];
                        }
                    }
                    require(best >= 0, "未找到间隔不超过两秒的连续固定解");
                    a.setValue(best);
                    b.setValue(finish);
                }),
         button("组合 POS 解算", [&] {
             require(a.value() < b.value(), "请先选择有效区段");
             QDialog align(&dlg);
             align.setWindowTitle("组合 POS 解算 · GNSS 与 IMU");
             QFormLayout form(&align);
             form.addRow(label("CSV 表头 gpst,strip,qw,qx,qy,qz\nGPST "
                               "连续秒、航带编号、机体到投影网格的单位四元数。\n按姿态时刻插值固定或浮点"
                               "位置，跳过两秒以上的断档。"));
             form.addRow(label("也可使用 IMU 表头 gpst,strip,gx,gy,gz,ax,ay,az,qw,qx,qy,qz\n"
                               "角速度以投影网格为参考（rad/s），比力为机体系 m/s²。\n"
                               "首行、换带、断档后及每 60 秒内给定一次绝对姿态，其余四元数填 0。"));
             QSpinBox epsg;
             epsg.setRange(0, 999999);
             epsg.setSpecialValueText("自动选择 UTM");
             epsg.setValue(cfg["epsg"].toInt());
             form.addRow(uiText("米制 EPSG"), &epsg);
             QDoubleSpinBox offset[3];
             for (int i = 0; i < 3; i++) {
                 offset[i].setDecimals(4);
                 offset[i].setRange(-50, 50);
                 form.addRow("天线到激光器 · 机体系 " + QString("XYZ").mid(i, 1) + " (m)", &offset[i]);
             }
             form.addRow(label("导入后会替换当前航线姿态，生成新的 CSV 文件。"));
             form.addRow(button("选择 IMU 或姿态 CSV", [&] { align.accept(); }, "primary"));
             if (!align.exec())
                 return;
             auto file =
                 QFileDialog::getOpenFileName(&dlg, "选择 IMU 或已解算姿态", {}, "CSV (*.csv *.CSV)");
             if (file.isEmpty())
                 return;
             int code = epsg.value();
             QString target =
                 "pose-" + QDateTime::currentDateTime().toString("yyyyMMdd-hhmmss-zzz") + ".csv";
             auto rows = synchronizeTrack(f.fileName(), file, times[a.value()], times[b.value()],
                                          {offset[0].value(), offset[1].value(), offset[2].value()},
                                          code, path(folder, target));
             cfg["flightSamples"] = rows;
             cfg["poseFile"] = target;
             static_cast<QCheckBox *>(controls["stripReport"])->setChecked(true);
             store();
             QMessageBox::information(&dlg, "同步完成",
                                      QString("%1 个姿态样本，EPSG %2\n%3")
                                          .arg(rows.size())
                                          .arg(code)
                                          .arg(path(folder, target)));
         })}));
    layout.addLayout(
        row({button("打开轨迹目录", [&] { QDesktopServices::openUrl(QUrl::fromLocalFile(folder)); }),
             button(
                 "应用至点云裁切",
                 [&] {
                     require(a.value() < b.value() && photos->count(),
                             "请添加已解算 LAS / LAZ，并按时间先后选择区段");
                     auto cloud = readCloud(photos->item(0)->data(Qt::UserRole).toString());
                     require(cloud.stats.contains("LAS 调整标准时间"), "请使用带 GPS 时间的 LAS / LAZ");
                     bool adjusted = cloud.stats["LAS 调整标准时间"].toBool();
                     double offset = adjusted ? 1.e9 : std::floor(times[a.value()] / 604800.) * 604800.;
                     double start = times[a.value()] - offset, end = times[b.value()] - offset;
                     require(start >= 0 && end > start && (adjusted || end < 604800.),
                             "周秒不能跨周裁切，请缩短区段");
                     static_cast<QDoubleSpinBox *>(controls["timeFrom"])->setValue(start);
                     static_cast<QDoubleSpinBox *>(controls["timeTo"])->setValue(end);
                     static_cast<QCheckBox *>(controls["timeCrop"])->setChecked(true);
                     store();
                     dlg.accept();
                 },
                 "primary")}));
    QTimer::singleShot(0, &dlg, [&] { map.fit(pts.boundingRect()); });
    refresh();
    dlg.exec();
}
void Window::thermalList() {
    store();
    QDialog d(this);
    d.setWindowTitle(uiText("热红外 · 照片列表与数据检查"));
    d.resize(950, 570);
    QVBoxLayout layout(&d);
    QTreeWidget table;
    table.setRootIsDecorated(false);
    table.setHeaderLabels({"照片", "数据格式", "温度分辨率", "POS", "可见光配对", "检查"});
    table.header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table.setSelectionMode(QAbstractItemView::SingleSelection);
    auto pairs = cfg["visiblePairs"].toObject(), pos = cfg["pos"].toObject();
    auto totals = label("");
    layout.addWidget(totals);
    layout.addWidget(&table);
    QProgressDialog progress("逐张检验温度通道与配对影像", "取消", 0, photos->count(), this);
    progress.setWindowModality(Qt::WindowModal);
    int invalid = 0, unpaired = 0;
    for (int i = 0; i < photos->count(); ++i) {
        progress.setValue(i);
        if (progress.wasCanceled())
            return;
        QString name = photos->item(i)->data(Qt::UserRole).toString();
        QString pair = pairs.value(name).toString();
        if (pair.isEmpty())
            ++unpaired;
        QString status = "可读", size;
        try {
            auto shape = checkThermal(name);
            size = QString("%1 × %2").arg(shape.width()).arg(shape.height());
            if (!pair.isEmpty()) {
                require(QFileInfo(pair).isFile(), "可见光文件缺失");
                require(QImageReader(pair).size() == shape, "请检查可见光尺寸和配准");
            }
        } catch (const std::exception &error) {
            status = QString::fromUtf8(error.what());
            ++invalid;
        }
        auto item = new QTreeWidgetItem(
            &table, {QFileInfo(name).fileName(), isJpeg(name) ? "R-JPEG" : "TIFF", size,
                     pos.contains(name) ? "有" : "无",
                     pair.isEmpty() ? "未关联" : QFileInfo(pair).fileName(), status});
        item->setData(0, Qt::UserRole, i);
        item->setToolTip(0, name);
        item->setToolTip(4, pair);
        if (status != "可读")
            item->setForeground(5, QColor("#ffad71"));
    }
    progress.setValue(photos->count());
    table.setSortingEnabled(true);
    totals->setText(
        QString("共 %1 张 · 需检查 %2 张 · 未配对 %3 张。可见光配对可选，配准情况需人工复核。")
            .arg(photos->count())
            .arg(invalid)
            .arg(unpaired));
    auto visit = [&] {
        if (!table.currentItem())
            return;
        photos->setCurrentRow(table.currentItem()->data(0, Qt::UserRole).toInt());
        d.accept();
    };
    connect(&table, &QTreeWidget::itemDoubleClicked, &d, visit);
    layout.addLayout(
        row({button("回到素材", [&] { d.reject(); }), button("打开照片测温", visit, "primary")}));
    if (d.exec())
        thermalPhoto();
}
void Window::thermalPhoto(std::optional<QPointF> location) {
    require(cfg["type"].toInt() == 3 && photos->count(), "请先添加测温 R-JPEG 或温度 TIFF");
    auto config = values();
    auto fileList = config["photos"].toVariant().toStringList();
    auto pos = config["pos"].toObject();
    QTemporaryDir scratch;
    require(scratch.isValid(), "无法建立临时测温目录");
    int start = std::max(0, photos->currentRow());
    std::optional<QPointF> sourcePoint;
    if (location) {
        auto source = path(runDir, "thermal-source");
        auto batch = load(path(runDir, "settings.json"));
        auto list = batch["photos"].toVariant().toStringList();
        require(std::isfinite(sampleRaster(path(runDir, "Temperature.tif"), *location)),
                "该处无有效温度");
        int id = 0;
        if (list.size() > 1) {
            auto f = path(source, "index.tif");
            require(QFileInfo::exists(f), "此批次没有原片索引，请重新重建");
            auto n = sampleRaster(f, *location);
            require(std::isfinite(n) && n >= 0 && n < list.size(), "该处无原片覆盖");
            id = qRound(n);
        }
        start = fileList.indexOf(list.value(id));
        require(start >= 0, "项目中的测温原片已改变");
        sourcePoint = location;
        if (QFileInfo::exists(path(source, "x.tif"))) {
            double x = sampleRaster(path(source, "x.tif"), *location),
                   y = sampleRaster(path(source, "y.tif"), *location);
            require(x >= 0 && x <= 1 && y >= 0 && y <= 1, "原片索引无效");
            sourcePoint = QPointF(x, y);
        }
        config["gain"] = batch["gain"];
        config["bias"] = batch["bias"];
    }
    auto original = fileList[start];
    auto convert = [&](int index) {
        auto sub = path(scratch.path(), QString::number(index));
        if (!QFileInfo::exists(path(sub, "Temperature.tif"))) {
            require(QDir().mkpath(sub), "无法建立测温缓存");
            auto photo = config;
            photo["photos"] = Array{fileList[index]};
            if (isJpeg(fileList[index])) {
                photo["gain"] = 1;
                photo["bias"] = 0;
            }
            photo.remove("visiblePairs");
            photo["rasterEpsg"] = 0;
            photo["mapEpsg"] = 0;
            photo["rasterTile"] = 0;
            spectral({sub, photo, nullptr, {}}, sub);
        }
        return path(sub, "Temperature.tif");
    };
    auto thermal = convert(start);
    QDialog d(this);
    d.resize(1070, 720);
    d.setWindowTitle("照片测温 · " + QFileInfo(original).fileName());
    QVBoxLayout layout(&d);
    Canvas map;
    QImage visible, heat = preview(thermal, 2);
    double h = double(heat.height()) / heat.width();
    QSlider alpha(Qt::Horizontal);
    alpha.setRange(0, 100);
    alpha.setValue(100);
    QLabel status("左键读取温度。中键平移，滚轮缩放。可见光影像需预先与温度图像素配准。");
    auto colors =
        choices({"涡轮", "翠绿", "熔岩", "彩虹", "热度", "灰白", "海洋", "岩浆", "光谱", "蓝黄"});
    colors->setCurrentIndex(2);
    auto unit = choices({"°C", "°F"});
    unit->setCurrentIndex(QSettings().value("fahrenheit").toBool() ? 1 : 0);
    QDoubleSpinBox emissivity, reflected;
    emissivity.setRange(.01, 1);
    emissivity.setValue(1);
    emissivity.setSingleStep(.01);
    reflected.setRange(-273.14, 2000);
    reflected.setValue(20);
    reflected.setSuffix(" °C");
    Json atmosphere;
    auto parameters = [&] {
        Json settings = atmosphere;
        settings["emissivity"] = emissivity.value();
        settings["reflectedC"] = reflected.value();
        return settings;
    };
    std::optional<QPointF> point;
    if (sourcePoint)
        point = QPointF(sourcePoint->x(), -sourcePoint->y() * h);
    auto loadPaired = [&] {
        auto file = cfg["visiblePairs"].toObject()[original].toString();
        if (!file.isEmpty() && QFileInfo::exists(file)) {
            auto image = fallbackPhoto(file, 2000);
            if (image.size() == heat.size()) {
                visible = image;
                alpha.setValue(55);
            }
        }
    };
    loadPaired();
    map.draw = [&](QPainter &p) {
        if (!visible.isNull())
            raster(p, map, visible, h);
        raster(p, map, heat, h, visible.isNull() ? 1 : alpha.value() / 100.);
        if (point) {
            p.setPen(QPen(Qt::white, 2));
            p.drawEllipse(map.xy(*point), 6, 6);
        }
    };
    auto read = [&] {
        if (!point)
            return;
        auto result = rasterMeasure(thermal, {{point->x(), -point->y() / h, 0}}, 1,
                                    unit->currentIndex() == 1, false, 0, parameters());
        status.setText(result["text"].toString());
    };
    map.press = [&](QPointF p, Qt::MouseButton, auto) {
        if (p.x() < 0 || p.x() > 1 || p.y() > 0 || p.y() < -h)
            return;
        point = p;
        read();
    };
    connect(unit, &QComboBox::activated, &d, [&] { guarded(&d, read); });
    connect(&alpha, &QSlider::valueChanged, &d, [&] { map.update(); });
    connect(colors, &QComboBox::activated, &d, [&](int k) {
        guarded(&d, [&] {
            heat = preview(thermal, k, NAN, NAN, parameters());
            map.update();
        });
    });
    layout.addLayout(
        row({button("载入配准可见光",
                    [&] {
                        auto f = QFileDialog::getOpenFileName(&d, "选择同幅面的已配准影像", {},
                                                              "图片 (*.jpg *.JPG *.png *.tif *.tiff)");
                        if (f.isEmpty())
                            return;
                        auto rgb = fallbackPhoto(f, 2000);
                        require(rgb.size() == heat.size(), "影像预览像素尺寸不匹配");
                        visible = rgb;
                        auto pairs = cfg["visiblePairs"].toObject();
                        pairs[original] = f;
                        cfg["visiblePairs"] = pairs;
                        store();
                        alpha.setValue(55);
                        map.update();
                    }),
             label("红外叠加"), &alpha, colors, unit, button("打开原片目录", [&] {
                 require(QFileInfo::exists(original), "原片已移动");
                 QDesktopServices::openUrl(QUrl::fromLocalFile(QFileInfo(original).absolutePath()));
             })}));
    auto selectedPhoto = choices({});
    Canvas locations;
    locations.setMinimumSize(210, 160);
    locations.setMaximumWidth(255);
    QPolygonF pins;
    QList<int> indices;
    for (int k = 0; k < fileList.size(); ++k) {
        selectedPhoto->addItem(QFileInfo(fileList[k]).fileName());
        if (!pos.contains(fileList[k]))
            continue;
        auto ll = vec(pos[fileList[k]]);
        pins << QPointF(ll[0], ll[1]);
        indices << k;
    }
    selectedPhoto->setCurrentIndex(start);
    int current = start;
    auto mark = [&] {
        photos->setCurrentRow(current, QItemSelectionModel::ClearAndSelect);
        d.setWindowTitle("照片测温 · " + QFileInfo(original).fileName());
        locations.update();
    };
    locations.draw = [&](QPainter &p) {
        if (pins.empty()) {
            p.setPen(Qt::white);
            p.drawText(locations.rect(), Qt::AlignCenter, "无拍摄位置");
            return;
        }
        p.setPen(QPen(Qt::white, 1));
        for (int i = 0; i < pins.size(); ++i) {
            auto selected = indices[i] == current;
            p.setBrush(QColor(selected ? "#ff9933" : "#3d8afe"));
            p.drawEllipse(locations.xy(pins[i]), selected ? 6 : 4, selected ? 6 : 4);
        }
    };
    locations.press = [&](QPointF p, auto, auto) {
        int idx = locations.nearest(pins, p);
        if (idx >= 0)
            selectedPhoto->setCurrentIndex(indices[idx]);
    };
    auto recolor = [&] {
        heat = preview(thermal, colors->currentIndex(), NAN, NAN, parameters());
        map.update();
        read();
    };
    for (auto item : {&emissivity, &reflected}) {
        item->setKeyboardTracking(false);
        connect(item, &QDoubleSpinBox::valueChanged, &d, [&] { guarded(&d, recolor); });
    }
    connect(selectedPhoto, &QComboBox::currentIndexChanged, &d, [&](int index) {
        guarded(&d, [&] {
            auto file = convert(index);
            auto image = preview(file, colors->currentIndex(), NAN, NAN, parameters());
            thermal = file;
            heat = image;
            original = fileList[index];
            current = index;
            visible = {};
            loadPaired();
            point.reset();
            h = double(image.height()) / image.width();
            map.fit(QRectF(0, -h, 1, h));
            status.setText("请选择测温位置");
            mark();
        });
        QSignalBlocker guard(selectedPhoto);
        selectedPhoto->setCurrentIndex(current);
    });
    QComboBox material;
    material.addItems({"亮温", "自定义"});
    QMap<QString, Json> profiles;
    auto saved = cfg["thermalProfiles"].toObject();
    profiles["非金属通用"] = Json{{"emissivity", .95}, {"reflectedC", 20.}};
    for (auto key : saved.keys())
        profiles[key] = saved[key].toObject();
    material.addItems(profiles.keys());
    auto activate = [&] {
        if (material.currentIndex() == 1)
            return;
        auto p = profiles.value(material.currentText());
        atmosphere = p;
        QSignalBlocker a(emissivity), b(reflected);
        emissivity.setValue(p["emissivity"].toDouble(1));
        reflected.setValue(p["reflectedC"].toDouble(20));
        recolor();
    };
    connect(&material, &QComboBox::activated, &d, [&] { guarded(&d, activate); });
    for (auto box : {&emissivity, &reflected})
        connect(box, &QDoubleSpinBox::valueChanged, &d, [&] { material.setCurrentIndex(1); });
    if (location && !view->material.empty()) {
        material.setCurrentText(view->material["material"].toString());
        activate();
    }
    layout.addLayout(
        row({selectedPhoto, &material, label("发射率"), &emissivity, label("反射温度"), &reflected,
             button("大气参数",
                    [&] {
                        if (editAtmosphere(&d, atmosphere)) {
                            material.setCurrentIndex(1);
                            recolor();
                        }
                    }),
             button("记住材质", [&] {
                 auto name = QInputDialog::getText(&d, "项目材质图层 · 各批次共用", "材质名").trimmed();
                 if (name.isEmpty())
                     return;
                 require(material.findText(name) < 0, "材质名已存在");
                 profiles[name] = parameters();
                 saved[name] = parameters();
                 cfg["thermalProfiles"] = saved;
                 store();
                 if (!runDir.isEmpty() && layers->findData("Temperature.tif") >= 0) {
                     auto selected = parameters();
                     selected["material"] = name;
                     layers->addItem("2D   " + name + " (" + QString::number(emissivity.value()) + ")",
                                     "Temperature.tif");
                     layers->setItemData(layers->count() - 1, selected, Qt::UserRole + 1);
                 }
                 material.addItem(name);
                 material.setCurrentText(name);
             })}));
    auto body = row({&map, &locations});
    body->setStretch(0, 1);
    layout.addLayout(body, 1);
    layout.addWidget(&status);
    if (sourcePoint)
        read();
    QTimer::singleShot(0, &d, [&] {
        locations.fit(pins.boundingRect());
        mark();
    });
    QTimer::singleShot(0, &d, [&] { map.fit(QRectF(0, -h, 1, h)); });
    d.exec();
}

} // namespace mg
