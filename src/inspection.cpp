#include "canvas.h"
#include <QCryptographicHash>
#include <QStorageInfo>
#include <QStandardPaths>
namespace mg {
void Window::inspection(QString external) {
    Scene imported;
    vector<cv::Vec3i> importedFaces;
    QString layerName = view->layer, rootDir = runDir;
    if (!external.isEmpty()) {
        imported = inspectionReference(external, importedFaces);
        if (imported.unit != "m") {
            if (QMessageBox::question(this, "确认模型单位",
                                      "OBJ "
                                      "没有可用的投影与原点。已确认坐标以米为单位，按局部坐标规划？局部"
                                      "坐标不可导出经纬度航线。",
                                      QMessageBox::Yes | QMessageBox::Cancel,
                                      QMessageBox::Cancel) != QMessageBox::Yes)
                return;
            imported.unit = "m";
        }
        QFileInfo file(external);
        auto fingerprint =
            file.canonicalFilePath().toUtf8() + QByteArray::number(file.size()) +
            QByteArray::number(file.lastModified().toMSecsSinceEpoch()) +
            (file.suffix().toLower() == "xml" ? imported.stats["外部模型标识"].toString().toUtf8()
                                              : QByteArray{});
        rootDir = path(
            dir,
            "inspection-references/" +
                QString(
                    QCryptographicHash::hash(fingerprint, QCryptographicHash::Sha256).toHex().left(20)));
        require(!dir.isEmpty() && QDir().mkpath(rootDir), "不能创建巡检草稿目录");
        layerName = file.fileName();
        if (imported.stats["外部网格分块"].toInt() > 1)
            layerName =
                file.dir().dirName() + QString(" · %1 块").arg(imported.stats["外部网格分块"].toInt());
    } else {
        require(!view->estimated, "请切回实测模型图层再作巡检检查");
        require(!runDir.isEmpty() && !view->scene.points.empty() &&
                    QFileInfo::exists(path(runDir, view->layer)),
                "先选择批次图层，或使用精细化巡检的导入底图功能");
    }
    const auto &triangles = external.isEmpty() ? view->meshFaces() : importedFaces;
    auto &s = external.isEmpty() ? view->scene : imported;
    require(s.unit == "m", "请先用 POS、控制点或已知长度确定米制比例");
    auto file = path(rootDir, "inspection-" + QFileInfo(layerName).completeBaseName() + ".json");
    auto plan = load(file);
    QDialog d(this);
    d.setWindowTitle("巡检规划草稿  ·  " + layerName);
    d.resize(1210, 790);
    QHBoxLayout root(&d);
    QVBoxLayout body;
    root.addLayout(&body, 1);
    Canvas map;
    body.addWidget(&map, 1);
    QLabel message;
    message.setWordWrap(true);
    body.addWidget(&message);
    auto panel = new QWidget;
    panel->setObjectName("panel");
    auto scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setWidget(panel);
    scroll->setFixedWidth(395);
    root.addWidget(scroll);
    QVBoxLayout pane(panel);
    QLabel preview;
    preview.setFixedSize(343, 200);
    preview.setAlignment(Qt::AlignCenter);
    pane.addWidget(&preview);
    QFormLayout form;
    pane.addLayout(&form);
    QLineEdit title(plan["name"].toString(cfg["name"].toString() + "巡检")),
        drone(plan["aircraft"].toString());
    form.addRow(uiText("任务名"), &title);
    drone.setPlaceholderText("KMZ 支持 M3E / M3T");
    form.addRow(uiText("飞行器型号"), &drone);
    auto combo = [&](QString field, QString text, QStringList opts) {
        auto c = choices(opts);
        int v = c->findText(plan[field].toString());
        if (v >= 0)
            c->setCurrentIndex(v);
        form.addRow(text, c);
        return c;
    };
    auto yaw = combo("yaw", "机头", {"朝向目标", "沿航向", "保持初始"});
    auto finish = combo("finish", "结束动作", {"悬停", "返航", "原地降落"});
    auto ratio = combo("ratio", "画幅", {"3:2", "4:3", "16:9"});
    auto number = [&](QString name, double value, double lo, double hi) {
        auto w = new QDoubleSpinBox;
        w->setDecimals(3);
        w->setRange(lo, hi);
        w->setSingleStep(.5);
        w->setValue(value);
        form.addRow(name, w);
        return w;
    };
    auto speed = number("初速 m/s", plan["speed"].toDouble(3), .01, 100);
    auto distance = number("拍摄距离 m", plan["distance"].toDouble(20), .1, 10000);
    auto margin = number("检查间距 m", plan["margin"].toDouble(5), 0, 1000);
    auto radius = number("机体包络半径 m", plan["radius"].toDouble(), 0, 100);
    auto uncertainty = number("定位及模型余量 m", plan["uncertainty"].toDouble(), 0, 1000);
    auto focal = number("等效焦距 mm", plan["focal35"].toDouble(24), 1, 2000);
    auto maxZoom = number("设备最大变焦", plan["maxZoom"].toDouble(30), 1, 100);
    auto pitchMin = number("云台最低角 °", plan["pitchMin"].toDouble(-90), -90, 90);
    auto pitchMax = number("云台最高角 °", plan["pitchMax"].toDouble(90), -90, 90);
    radius->setToolTip("用包含桨叶的外接球估算。0 表示未填写，检查仅限采样点。");
    QLabel pose;
    pose.setWordWrap(true);
    form.addRow(uiText("相机指向"), &pose);
    QCheckBox names(uiText("显示目标名称"));
    names.setChecked(plan["labels"].toBool(true));
    form.addRow(&names);
    QComboBox selector;
    form.addRow(uiText("当前航点"), &selector);
    QCheckBox aim(uiText("相机朝向目标点"));
    aim.setChecked(true);
    form.addRow(&aim);
    auto bearingInput = number("偏航角 ° · 从 +Y 顺时针", 0, -180, 180);
    auto pitchInput = number("云台俯仰角 °", -90, -90, 90);
    bearingInput->setEnabled(false);
    pitchInput->setEnabled(false);
    auto kind = combo("", "航点类型", {"进入点", "巡检点", "过渡点"});
    auto action = combo("", "动作", {"拍照", "开始录像", "结束录像", "悬停", "无"});
    QLineEdit id;
    form.addRow(uiText("目标名称"), &id);
    auto hold = number("悬停 s", 0, 0, 3600);
    auto zoom = number("相机变焦", 1, .5, 30);
    auto mm = number("H20 变焦 mm", 31.7, 31.7, 200);
    auto h20 = [&] {
        return drone.text().contains(QRegularExpression("M(?:atrice)?\\s*300",
                                                        QRegularExpression::CaseInsensitiveOption)) &&
               drone.text().trimmed().toUpper().contains("H20");
    };
    auto profile = [&] {
        const bool h = h20();
        mm->setVisible(h);
        form.labelForField(mm)->setVisible(h);
        zoom->setEnabled(!h);
        focal->setEnabled(!h);
        maxZoom->setEnabled(!h);
        ratio->setEnabled(!h);
        if (h)
            ratio->setCurrentIndex(1);
    };
    form.addRow(button("M300 RTK + H20 系列", [&] { drone.setText("M300 RTK + H20"); }));
    profile();
    auto velocity = number("速度 m/s", 3, .01, 100);
    QDoubleSpinBox *coord[6];
    for (int i = 0; i < 6; i++)
        coord[i] = number((i < 3 ? QString("航点 ") : QString("目标 ")) + QString("XYZ").mid(i % 3, 1),
                          0, -1.e8, 1.e8);
    Array items = plan["points"].toArray();
    int current = -1, drag = -1;
    bool loading = false;
    std::unique_ptr<Compute> engine;
    Scene proxy;
    auto previewImage = [&] {
        preview.clear();
        pose.clear();
        if (current < 0) {
            preview.setText("在左侧点选模型表面添加目标");
            return;
        }
        try {
            if (!engine) {
                if (!s.splat) {
                    proxy = s;
                    initShapes(proxy);
                }
                engine = std::make_unique<Compute>(s.splat ? s : proxy, 0);
            }
            auto p = items.at(current).toObject();
            double aspect = ratio->currentIndex() == 0   ? 1.5
                            : ratio->currentIndex() == 1 ? 4. / 3
                                                         : 16. / 9;
            auto ray = cameraAim(p) - vec(p["eye"]);
            double pitch = std::atan2(ray[2], std::hypot(ray[0], ray[1])) * 180 / CV_PI;
            double bearing = std::fmod(std::atan2(ray[0], ray[1]) * 180 / CV_PI + 360., 360.);
            if (!p["aim"].toBool(true))
                bearing = std::fmod(p["bearing"].toDouble() + 360., 360.);
            double factor = h20() ? 1. : p["zoom"].toDouble(1);
            double focalMM = h20() ? p["focalH20"].toDouble(31.7) : factor * focal->value();
            pose.setText(QString("相对 +Y 方位 %1° · 俯仰 %2° · %3 mm")
                             .arg(bearing, 0, 'f', 1)
                             .arg(pitch, 0, 'f', 1)
                             .arg(focalMM, 0, 'f', 1));
            require(factor <= maxZoom->value() && pitch >= pitchMin->value() &&
                        pitch <= pitchMax->value(),
                    "当前变焦或俯仰超出设定的设备范围");
            auto f = inspectionFrame(p, focalMM / 24., aspect);
            auto rgb = engine->image(s.splat ? s : proxy, f, 6, {.07, .08, .09});
            cv::Mat pixels;
            rgb.convertTo(pixels, CV_8U, 255);
            QImage img(pixels.data, pixels.cols, pixels.rows, pixels.step, QImage::Format_RGB888);
            preview.setPixmap(QPixmap::fromImage(img).scaled(preview.size(), Qt::KeepAspectRatio,
                                                             Qt::SmoothTransformation));
        } catch (std::exception &e) {
            preview.setText(e.what());
        }
    };
    QTimer redraw;
    redraw.setSingleShot(true);
    connect(&redraw, &QTimer::timeout, &d, previewImage);
    auto select = [&](int k) {
        loading = true;
        current = items.isEmpty() ? -1 : std::clamp(k, 0, int(items.size()) - 1);
        selector.clear();
        for (auto v : items)
            selector.addItem(QString::number(selector.count() + 1) + " · " +
                             v.toObject()["name"].toString());
        selector.setCurrentIndex(current);
        auto p = current >= 0 ? items.at(current).toObject() : Json{};
        for (int i = 0; i < 6; i++) {
            coord[i]->setEnabled(current >= 0);
            coord[i]->setValue((vec(p[i < 3 ? "eye" : "target"]) + s.origin)[i % 3]);
        }
        aim.setChecked(p["aim"].toBool(true));
        bearingInput->setEnabled(!aim.isChecked());
        pitchInput->setEnabled(!aim.isChecked());
        auto ray = vec(p["target"]) - vec(p["eye"]);
        bearingInput->setValue(p["bearing"].toDouble(std::atan2(ray[0], ray[1]) * 180 / CV_PI));
        pitchInput->setValue(
            p["pitch"].toDouble(std::atan2(ray[2], std::hypot(ray[0], ray[1])) * 180 / CV_PI));
        mm->setValue(p["focalH20"].toDouble(31.7));
        id.setText(p["name"].toString());
        action->setCurrentText(p["action"].toString("拍照"));
        kind->setCurrentText(p["type"].toString("巡检点"));
        zoom->setValue(p["zoom"].toDouble(1));
        hold->setValue(p["hold"].toDouble());
        velocity->setValue(p["speed"].toDouble(speed->value()));
        loading = false;
        map.update();
        redraw.start(90);
    };
    auto update = [&] {
        if (loading || current < 0)
            return;
        auto read = [&](int i) {
            return arr(V(coord[i]->value(), coord[i + 1]->value(), coord[i + 2]->value()) - s.origin);
        };
        items[current] = Json{{"eye", read(0)},
                              {"target", read(3)},
                              {"name", id.text()},
                              {"action", action->currentText()},
                              {"type", kind->currentText()},
                              {"aim", aim.isChecked()},
                              {"bearing", bearingInput->value()},
                              {"pitch", pitchInput->value()},
                              {"focalH20", mm->value()},
                              {"zoom", zoom->value()},
                              {"hold", hold->value()},
                              {"speed", velocity->value()}};
        selector.setItemText(current, QString::number(current + 1) + " · " + id.text());
        map.update();
        redraw.start(120);
    };
    connect(&selector, &QComboBox::activated, &d, select);
    for (auto w : coord)
        connect(w, &QDoubleSpinBox::valueChanged, &d, update);
    connect(&drone, &QLineEdit::textChanged, &d, [&] {
        profile();
        redraw.start(80);
    });
    connect(&aim, &QCheckBox::toggled, &d, [&](bool on) {
        if (loading)
            return;
        if (!on && current >= 0) {
            auto p = items[current].toObject();
            auto ray = vec(p["target"]) - vec(p["eye"]);
            QSignalBlocker yawBlock(bearingInput), pitchBlock(pitchInput);
            bearingInput->setValue(std::atan2(ray[0], ray[1]) * 180 / CV_PI);
            pitchInput->setValue(std::atan2(ray[2], std::hypot(ray[0], ray[1])) * 180 / CV_PI);
        }
        bearingInput->setEnabled(!on);
        pitchInput->setEnabled(!on);
        update();
    });
    for (auto w : {hold, zoom, velocity, mm, bearingInput, pitchInput})
        connect(w, &QDoubleSpinBox::valueChanged, &d, update);
    for (auto w : {kind, action})
        connect(w, &QComboBox::activated, &d, update);
    connect(ratio, &QComboBox::activated, &d, previewImage);
    for (auto w : {maxZoom, pitchMin, pitchMax, focal})
        connect(w, &QDoubleSpinBox::valueChanged, &d, [&] { redraw.start(120); });
    connect(&id, &QLineEdit::textChanged, &d, update);
    connect(&names, &QCheckBox::toggled, &d, [&] { map.update(); });
    auto point = [](V p) { return QPointF(p[0], p[1]); };
    auto [lo, hi] = s.bounds();
    QRectF box(point(lo), point(hi));
    auto fit = [&] { map.fit(box.normalized()); };
    auto pins = [&](QString key) {
        QPolygonF list;
        for (auto item : items)
            list << point(vec(item.toObject()[key]));
        return list;
    };
    map.draw = [&](QPainter &p) {
        p.setRenderHint(QPainter::Antialiasing, false);
        for (size_t k = 0; k < s.points.size(); k += 1 + s.points.size() / 170000) {
            auto &v = s.points[k];
            p.fillRect(QRectF(map.xy(point(v.p)), QSizeF(3, 3)),
                       QColor::fromRgbF(clamp(v.rgb[0]), clamp(v.rgb[1]), clamp(v.rgb[2])));
        }
        p.setRenderHint(QPainter::Antialiasing);
        auto eyes = pins("eye"), targets = pins("target");
        for (int i = 0; i < items.size(); i++) {
            auto a = map.xy(eyes[i]), b = map.xy(targets[i]);
            p.setPen(QPen(QColor("#80ffde"), 2));
            if (i)
                p.drawLine(map.xy(eyes[i - 1]), a);
            p.setPen(QPen(Qt::yellow, 1, Qt::DashLine));
            auto waypoint = items.at(i).toObject();
            if (waypoint["aim"].toBool(true))
                p.drawLine(a, b);
            else {
                auto yaw = waypoint["bearing"].toDouble() * CV_PI / 180;
                p.drawLine(a, a + QPointF(std::sin(yaw), -std::cos(yaw)) * 44);
            }
            p.setPen(Qt::white);
            p.setBrush(QColor(i == current ? "#f14b50" : "#399262"));
            p.drawEllipse(b, 5, 5);
            p.setBrush(QColor(i == current ? "#16a6fe" : "#ffffff"));
            p.setPen(QPen(i == current ? Qt::white : Qt::black, 1));
            p.drawEllipse(a, 11, 11);
            p.drawText(QRectF(a - QPointF(11, 11), QSizeF(22, 22)), Qt::AlignCenter,
                       QString::number(i + 1));
            if (names.isChecked())
                p.drawText(b + QPointF(14, 0), items.at(i).toObject()["name"].toString());
        }
    };
    map.press = [&](QPointF pos, Qt::MouseButton button, Qt::KeyboardModifiers m) {
        if (button != Qt::LeftButton)
            return;
        drag = m.testFlag(Qt::ShiftModifier) ? 3 : 0;
        int k = map.nearest(pins(drag ? "target" : "eye"), pos, 12);
        if (k >= 0) {
            select(k);
            return;
        }
        double min = INFINITY;
        V target;
        for (auto &pt : s.points) {
            auto d = point(pt.p) - pos;
            double dist = QPointF::dotProduct(d, d);
            if (dist < min) {
                min = dist;
                target = pt.p;
            }
        }
        require(QLineF(map.xy(point(target)), map.xy(pos)).length() < 35, "附近没有采样点");
        auto eye = target + V(0, 0, distance->value());
        items.append(Json{{"target", arr(target)},
                          {"eye", arr(eye)},
                          {"name", QString("目标 %1").arg(items.size() + 1)},
                          {"type", items.empty() ? "进入点" : "巡检点"},
                          {"action", "拍照"},
                          {"zoom", 1},
                          {"speed", speed->value()}});
        select(items.size() - 1);
        drag = -1;
    };
    map.move = [&](QPointF pos) {
        if (drag < 0 || current < 0)
            return;
        coord[drag]->setValue(pos.x() + s.origin[0]);
        coord[drag + 1]->setValue(pos.y() + s.origin[1]);
    };
    map.release = [&] { drag = -1; };
    auto remove = [&] {
        if (current >= 0) {
            items.removeAt(current);
            select(current);
        }
    };
    auto persist = [&] {
        plan = Json{{"name", title.text()},
                    {"aircraft", drone.text()},
                    {"yaw", yaw->currentText()},
                    {"finish", finish->currentText()},
                    {"ratio", ratio->currentText()},
                    {"speed", speed->value()},
                    {"distance", distance->value()},
                    {"margin", margin->value()},
                    {"radius", radius->value()},
                    {"uncertainty", uncertainty->value()},
                    {"focal35", focal->value()},
                    {"maxZoom", maxZoom->value()},
                    {"pitchMin", pitchMin->value()},
                    {"pitchMax", pitchMax->value()},
                    {"labels", names.isChecked()},
                    {"points", items},
                    {"origin", arr(s.origin)},
                    {"epsg", s.epsg},
                    {"layer", layerName},
                    {"reference", external}};
        save(file, plan);
        message.setText("已保存  " + file);
    };
    auto check = [&] {
        require(!items.empty(), "请先添加航点");
        require(pitchMin->value() <= pitchMax->value(), "云台最低角不能高于最高角");
        double nearest = INFINITY;
        QStringList alerts, angleWarnings;
        V prev;
        for (int i = 0; i < items.size(); i++) {
            auto p = items.at(i).toObject();
            V eye = vec(p["eye"]), dir = cameraAim(p) - eye;
            double pitch = std::atan2(dir[2], std::hypot(dir[0], dir[1])) * 180 / CV_PI;
            if (cv::norm(dir) < 1e-5 || pitch < pitchMin->value() || pitch > pitchMax->value() ||
                (h20() ? (p["focalH20"].toDouble(31.7) < 31.7 || p["focalH20"].toDouble(31.7) > 200)
                       : p["zoom"].toDouble(1) > maxZoom->value()))
                angleWarnings << QString::number(i + 1);
            // Distance to the swept sphere for this segment. Negative values
            // indicate overlap of the buffered envelope with observed points.
            double gap =
                clearance(s, i ? prev : eye, eye, triangles) - radius->value() - uncertainty->value();
            prev = eye;
            if (gap <= margin->value())
                alerts << QString::number(i + 1);
            nearest = std::min(nearest, gap);
        }
        message.setText(QString("扣除机体和误差余量后最近 %1 m · 间距不足的航段终点 %2 · 相机超限 "
                                "%3。%4只检查导入的采样点及网格面，不覆盖空洞、未观测障碍和起降返航。")
                            .arg(nearest, 0, 'f', 2)
                            .arg(alerts.empty() ? "无" : alerts.join(", "))
                            .arg(angleWarnings.empty() ? "无" : angleWarnings.join(", "))
                            .arg(radius->value() > 0 ? "" : "未填机体包络。"));
        return alerts.empty() && angleWarnings.empty();
    };
    body.addWidget(label(
        "左键添加，拖动蓝点调整航点，Shift 拖动目标。方向键微调，Ctrl + 左右切换。仅供规划预览。"));
    body.addLayout(row({button("全图", fit), button("上一点", [&] { select(current - 1); }),
                        button("下一点", [&] { select(current + 1); }), button("删除", remove),
                        button("清空",
                               [&] {
                                   if (QMessageBox::question(&d, "清空", "清空当前草稿航点？") ==
                                       QMessageBox::Yes) {
                                       items = {};
                                       select(-1);
                                   }
                               }),
                        button("间距检查", check)}));
    auto transferToMedia = [&](const QString &name) {
        const bool pilot = name.endsWith(".kmz", Qt::CaseInsensitive);
        QStringList dirs;
        for (const auto &medium : QStorageInfo::mountedVolumes()) {
            auto dir = medium.rootPath();
            if (medium.isReady() && !medium.isReadOnly() &&
                (dir.startsWith("/media/") || dir.startsWith("/run/media/") || dir.startsWith("/mnt/") ||
                 dir.startsWith("/Volumes/")))
                dirs << dir;
        }
        auto runtime = QStandardPaths::writableLocation(QStandardPaths::RuntimeLocation);
        if (!runtime.isEmpty()) {
            QDir gvfs(runtime + "/gvfs");
            for (auto &entry : gvfs.entryList({"mtp:*"}, QDir::Dirs))
                dirs << gvfs.absoluteFilePath(entry);
        }
        QDialog choose(&d);
        choose.setWindowTitle(uiText("另存至遥控器或 SD 卡"));
        QFormLayout form(&choose);
        QComboBox mounts;
        mounts.addItems(dirs);
        mounts.addItem(uiText("其他位置"));
        form.addRow(uiText("存储介质"), &mounts);
        form.addRow(label(pilot ? "导入后，在 Pilot 2 "
                                  "航线库核对机型、高度、拍摄距离和安全距离。\n此草稿未经实机验证，RTK "
                                  "未达到 FIX 前不要起飞。"
                                : "此 KML 包含航点、目标和巡检折线，只用于可视化。"));
        form.addRow(button(
            "选择保存位置",
            [&] {
                auto dir = dirs.value(mounts.currentIndex(), QDir::homePath());
                auto target =
                    QFileDialog::getSaveFileName(&choose, uiText("另存至遥控器或 SD 卡"),
                                                 QDir(dir).filePath(QFileInfo(name).fileName()),
                                                 pilot ? "Pilot 2 (*.kmz)" : "KML (*.kml)");
                if (target.isEmpty())
                    return;
                copyPilotPackage(name, target);
                message.setText(
                    (pilot ? "已回读航线，请在 Pilot 2 航线库导入复核  " : "已回读可视化 KML  ") +
                    target);
                choose.accept();
            },
            "primary"));
        choose.exec();
    };
    auto bar = new QHBoxLayout;
    QCheckBox secondCopy(uiText("另存至遥控器或 SD 卡"));
    bar->addWidget(button("保存草稿", persist));
    bar->addStretch();
    bar->addWidget(&secondCopy);
    bar->addWidget(button(
        "导出 KML 文件",
        [&] {
            auto name = QFileDialog::getSaveFileName(&d, "可视化航线草稿",
                                                     path(rootDir, "inspection.kml"), "KML (*.kml)");
            if (name.isEmpty())
                return;
            persist();
            routeKml(name, s, plan);
            message.setText("已导出可视化 KML  " + name);
            if (secondCopy.isChecked())
                transferToMedia(name);
        },
        "primary"));
    body.insertLayout(0, bar);
    body.addWidget(button("导出至 Pilot 2 · KMZ 草稿", [&] {
        require(check(), "请先检查间距和相机参数。");
        persist();
        QDialog confirm(&d);
        confirm.setWindowTitle(uiText("导出航线 · Pilot 2"));
        QFormLayout form(&confirm);
        auto tip = label(
            QString("机型 %1，广角 1×，相对起飞点高度。失联退出任务并返航。结束动作 %2。\n"
                    "填写与模型同基准的起飞点绝对高程，另设相对起飞高度。可保存到已挂载存储介质。\n"
                    "尚未在遥控器验证。请在 Pilot 2 航线库导入复核，不能据此直接执行飞行。")
                .arg(drone.text(), finish->currentText()));
        tip->setWordWrap(true);
        form.addRow(tip);
        QLineEdit z, climb;
        form.addRow(uiText("起飞点高程 (m)"), &z);
        form.addRow(uiText("起飞高度 (m)"), &climb);
        QCheckBox transfer(uiText("另存至遥控器或 SD 卡"));
        transfer.setChecked(secondCopy.isChecked());
        form.addRow(&transfer);
        form.addRow(button(
            "选择保存位置",
            [&] {
                bool ok = false;
                double base = z.text().toDouble(&ok);
                require(ok, "请输入起飞点高程");
                double height = climb.text().toDouble(&ok);
                require(ok, "请输入起飞高度");
                auto name = QFileDialog::getSaveFileName(
                    &confirm, "保存航线草稿", path(rootDir, "inspection.kmz"), "Pilot 2 (*.kmz)");
                if (name.isEmpty())
                    return;
                pilotPackage(name, s, plan, base, height);
                message.setText("已校验并保存 KMZ 草稿，请在 Pilot 2 航线库导入复核  " + name);
                if (transfer.isChecked())
                    transferToMedia(name);
                confirm.accept();
            },
            "primary"));
        confirm.exec();
    }));
    auto shortcut = [&](QString key, Fn fn, bool canvas = false) {
        auto sc = new QShortcut(QKeySequence(key), canvas ? static_cast<QWidget *>(&map) : &d);
        if (canvas)
            sc->setContext(Qt::WidgetShortcut);
        connect(sc, &QShortcut::activated, &d, [&, fn] { guarded(&d, fn); });
    };
    shortcut("Ctrl+S", persist);
    shortcut("Delete", remove);
    shortcut("Ctrl+Left", [&] { select(current - 1); });
    shortcut("Ctrl+Right", [&] { select(current + 1); });
    shortcut("Up", [&] { coord[1]->stepUp(); }, true);
    shortcut("Down", [&] { coord[1]->stepDown(); }, true);
    shortcut("Left", [&] { coord[0]->stepDown(); }, true);
    shortcut("Right", [&] { coord[0]->stepUp(); }, true);
    if (qApp->property("isolated").toBool() && items.empty() && s.points.size() > 50) {
        for (int i = 0; i < 3; ++i) {
            auto p = s.points[(i + 1) * s.points.size() / 4].p;
            items.append(Json{{"eye", arr(p + V(1., -2., 25.))},
                              {"target", arr(p)},
                              {"name", QString("目标 %1").arg(i + 1)},
                              {"action", "拍照"},
                              {"type", i ? "巡检点" : "进入点"}});
        }
    }
    select(0);
    QTimer::singleShot(0, &d, [&] {
        fit();
        map.setFocus();
    });
    d.exec();
}
} // namespace mg
