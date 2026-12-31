#include "ui.h"
#include <QtConcurrent/QtConcurrentRun>

namespace mg {
void Window::submit(bool atOnly) {
    store();
    int type = cfg["type"].toInt();
    require(photos->count() >= (type && !cfg["surveyRaster"].toBool() ? 1 : 2), "请先导入有效素材");
    require(dir != active && state.value(dir) != "排队", "此项目正在处理中");
    for (int i = 0; i < photos->count(); ++i) {
        auto f = photos->item(i)->data(Qt::UserRole).toString();
        require(QFileInfo(f).isFile(), "找不到素材 " + f);
    }
    if (!atOnly && type <= 1 && cfg["contours"].toBool() && cfg["contour"].toDouble() < .05) {
        auto interval = cfg["contour"].toDouble();
        QMessageBox warning(
            QMessageBox::Warning, "核对等高距",
            QString("等高距为 %1 米，每米高差约 %2 级，可能需要数 GB 空间并显著延长导出时间。")
                .arg(interval, 0, 'f', 3)
                .arg(qRound(1. / interval)),
            QMessageBox::Cancel, this);
        auto useDefault = warning.addButton("改为 1 米", QMessageBox::AcceptRole);
        auto keep = warning.addButton("按当前等高距生成", QMessageBox::ActionRole);
        warning.button(QMessageBox::Cancel)->setText("返回设置");
        warning.setDefaultButton(QMessageBox::Cancel);
        warning.exec();
        if (warning.clickedButton() == useDefault) {
            static_cast<QDoubleSpinBox *>(controls["contour"])->setValue(1.);
            store();
        } else if (warning.clickedButton() != keep) {
            options->ensureWidgetVisible(controls["contour"]);
            return;
        }
    }
    Json settings = cfg;
    settings["atOnly"] = atOnly;
    settings["workers"] = QSettings().value("workers", 6).toInt();
    const auto plan = computationPlan(settings, atOnly);
    const bool routed = plan.size() > 1 || plan.at(0).toObject()["shared"].toBool();
    if (QSettings().value("check", true).toBool() && !qApp->property("isolated").toBool()) {
        QStringList outputs;
        if (type == 0 || settings["surveyRaster"].toBool())
            outputs << "空三";
        if ((!type || settings["surveyRaster"].toBool()) && settings["xml"].toBool())
            outputs << "相机 XML";
        if (!type && !atOnly && !settings["fusion"].toArray().isEmpty())
            outputs << "LAS 融合";
        if (type == 1 && settings["gs"].toBool() && !settings["fusion"].toArray().empty())
            outputs
                << QString("融合空三与训练 · %1 张可见光影像").arg(settings["fusion"].toArray().size());
        if (type <= 1 && !atOnly) {
            if (settings["pc"].toBool(true))
                outputs << "点云 PLY";
            if (settings["gs"].toBool())
                outputs << (settings["gsPly"].toBool(true) ? "高斯模型 · MGS + PLY" : "高斯模型 · MGS");
            if (settings["gs"].toBool() && settings["gsTiles"].toBool())
                outputs << "高斯 3D Tiles";
            if (settings["gs"].toBool() && settings["gsDom"].toBool())
                outputs << "高斯 DOM";
            if (settings["tin"].toBool())
                outputs << "点网格和 TIN";
            if (settings["contours"].toBool())
                outputs << QString("等高线 · %1 m").arg(settings["contour"].toDouble());
            if (settings["dem"].toBool())
                outputs << "DEM";
            if (settings["mesh"].toBool())
                outputs << "地表 OBJ";
            if (settings["dom"].toBool())
                outputs << "DOM / DSM";
            for (auto flag : {"las", "laz", "pcd", "s3mb", "tiles"})
                if (settings["pc"].toBool(true) && settings[flag].toBool())
                    outputs << QString(flag).toUpper();
        }
        if (!atOnly && type == 0 && settings["gs"].toBool())
            outputs << deviceLabel(settings["backend"].toInt());
        if (type >= 2 && !atOnly)
            outputs << (type == 2 ? "植被指数 GeoTIFF" : "温度 GeoTIFF");
        auto message =
            QString(
                "%1\n\n素材    %2 个\n输出    %3\n本机    CPU · %4 线程\n范围    %5\n\n提交至本机队列？")
                .arg(cfg["name"].toString())
                .arg(photos->count())
                .arg(outputs.join("，"))
                .arg(settings["workers"].toInt())
                .arg(cfg["roi"].toArray().size() >= 3 && !atOnly ? "自定义 ROI" : "完整");
        if (routed) {
            message = message.section("本机    CPU", 0, 0);
            for (auto stage : plan) {
                auto item = stage.toObject();
                message +=
                    QString("%1    %2\n")
                        .arg(item["name"].toString(), item["shared"].toBool() ? "共享队列" : "本机");
            }
            message += plan.size() > 1 ? "\n按阶段保留独立批次。本机需保持加入计算。确定提交？"
                                       : "\n提交到共享队列？";
        }
        QMessageBox confirm(QMessageBox::Question, "重建参数检查", message,
                            QMessageBox::Yes | QMessageBox::No, this);
        confirm.button(QMessageBox::Yes)->setText("确定");
        confirm.button(QMessageBox::No)->setText("取消");
        confirm.setCheckBox(new QCheckBox(uiText("不再提示，可在偏好设置中恢复")));
        if (confirm.exec() != QMessageBox::Yes)
            return;
        if (confirm.checkBox()->isChecked())
            QSettings().setValue("check", false);
    }
    if (routed) {
        require(active.isEmpty() || plan.size() == 1, "混合计算需等当前本机任务完成");
        QString root =
            QFileDialog::getExistingDirectory(this, "提交到可信共享队列 · 各节点须挂载同一路径",
                                              QSettings().value("sharedPath", workspace).toString());
        if (root.isEmpty())
            return;
        auto record = enqueueShared(root, dir, atOnly, true);
        QSettings().setValue("sharedPath", root);
        log("已提交到共享队列 " + record, dir);
        hint->setText("在设备管理中查看共享进度，完成后重新打开项目");
        if (plan.size() > 1)
            shared(root, true);
        return;
    }
    requests[dir] = settings;
    recent.removeAll(dir);
    recent.prepend(dir);
    queue.enqueue({dir, settings});
    state[dir] = "排队";
    process();
    refresh();
}
void Window::process() {
    updateActions();
    at->setEnabled(start->isEnabled() && photos->count() >= 2);
    if (!active.isEmpty() || queue.empty())
        return;
    auto job = queue.dequeue();
    active = job.dir;
    activeName = job.cfg["name"].toString(QFileInfo(job.dir).fileName());
    cancel = false;
    state[active] = "进行中";
    halt->show();
    halt->setEnabled(true);
    status->setText("● 处理中");
    progress->setValue(0);
    if (dir == active) {
        at->setEnabled(false);
        start->setEnabled(false);
    }
    auto report = [this, folder = active, name = job.cfg["name"].toString()](int value, QString stage) {
        QMetaObject::invokeMethod(
            this,
            [this, folder, name, value, stage] {
                phase[folder] = stage;
                progress->setValue(value);
                hint->setText(QString("%1%    %2    ·    %3").arg(value).arg(name, stage));
                if (value < 100)
                    log(stage, folder);
            },
            Qt::QueuedConnection);
    };
    watcher.setFuture(QtConcurrent::run([this, job, report]() -> QString {
        try {
            run({job.dir, job.cfg, &cancel, report});
            return {};
        } catch (std::exception &e) {
            return QString::fromUtf8(e.what());
        }
    }));
}
void Window::filterLogs() {
    QStringList filtered;
    for (auto &entry : logEntries)
        if ((!logState->currentIndex() || entry.first == logState->currentIndex()) &&
            entry.second.contains(logSearch->text(), Qt::CaseInsensitive))
            filtered << entry.second;
    logs->setPlainText(filtered.join("\n"));
    logs->moveCursor(QTextCursor::End);
}
void Window::log(QString msg, QString project) {
    int level = state[project] == "完成"     ? 2
                : state[project] == "已停止" ? 3
                : state[project] == "失败"   ? 4
                                             : 1;
    QString name = activeName.isEmpty() ? QFileInfo(project).fileName() : activeName;
    QString line = stamp() + "   " + name + "   [" + logState->itemText(level) + "]   " + msg;
    logEntries.append({level, line});
    if (logEntries.size() > 4000) {
        logEntries.removeFirst();
        filterLogs();
    } else if ((!logState->currentIndex() || level == logState->currentIndex()) &&
               line.contains(logSearch->text(), Qt::CaseInsensitive))
        logs->appendPlainText(line);
    auto logDir = path(project, "logs");
    QDir().mkpath(logDir);
    QFile file(path(logDir, "execution.log"));
    if (file.open(QFile::WriteOnly | QFile::Append))
        file.write((line + "\n").toUtf8());
}
void Window::showResults() {
    auto list = QDir(path(dir, "runs"))
                    .entryList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name | QDir::Reversed);
    history->clear();
    for (auto &id : list)
        if (QFileInfo::exists(path(dir, "runs/" + id + "/quality.json")))
            history->addItem(id);
    changeRun();
}
void Window::changeRun() {
    lastLayer.clear();
    layers->clear();
    auto summary = editBar->findChild<QLabel *>("summary");
    auto control = editBar->findChild<QPushButton *>("controlReport");
    auto mapReport = editBar->findChild<QPushButton *>("mapReport");
    mapReport->hide();
    control->hide();
    summary->setText("尚无已完成批次");
    runDir.clear();
    if (!history->count()) {
        view->display({}, {});
        showMap();
        return;
    }
    runDir = path(dir, "runs/" + history->currentText());
    auto stats = load(path(runDir, "quality.json"));
    mapReport->setVisible(QFileInfo::exists(path(runDir, "quality-2d.pdf")) ||
                          QFileInfo::exists(path(runDir, "3dgs/3dgs_dom_tif/quality-2d.pdf")));
    control->setVisible(QFileInfo::exists(path(runDir, "control.csv")));
    QStringList lines;
    for (auto k : {"来源",
                   "已定位相机",
                   "空三稀疏点",
                   "重投影 RMS (px)",
                   "POS 拟合 RMS (m)",
                   "重定位相机",
                   "PPK 固定曝光",
                   "PPK 浮点曝光",
                   "控制点 RMS (m)",
                   "已知距离定标 (m)",
                   "距离检核差 (m)",
                   "端点 1 重投影 RMS (px)",
                   "端点 2 重投影 RMS (px)",
                   "检查点 RMS (m)",
                   "稠密缓存",
                   "成果点数",
                   "高斯异常高程移除",
                   "高斯颜色",
                   "高斯弱覆盖补点",
                   "高斯合并重复采样",
                   "高斯孤立点移除",
                   "细分新增高斯",
                   "地面点数",
                   "融合 LAS 点数",
                   "高斯分块数",
                   "水面平整点数",
                   "训练后端",
                   "回退原因",
                   "续算起始步",
                   "训练迭代",
                   "优化耗时 (ms)",
                   "训练 PSNR (dB)",
                   "坐标系",
                   "长度单位",
                   "耗时 (s)"})
        if (stats.contains(k))
            lines << QString(k) + "    " +
                         (stats[k].isDouble() ? QString::number(stats[k].toDouble(), 'g', 6)
                                              : stats[k].toString());
    summary->setText(lines.join("\n"));
    auto add = [this](QString label, QString name) {
        if (QFileInfo::exists(path(runDir, name)))
            layers->addItem(label, name);
    };
    for (auto value : stats["导入成果"].toArray()) {
        auto f = value.toString();
        if (!QRegularExpression("^import/[0-9]+/[^/\\\\]+[.](las|laz|tif|ply|obj)$").match(f).hasMatch())
            continue;
        add(QString(f.endsWith(".tif") ? "2D   " : "3D   ") + QFileInfo(f).fileName(), f);
    }
    add("AT   空三", "sparse.ply");
    for (auto name : QDir(runDir).entryList({"*.tif"}, QDir::Files)) {
        if (name == "Temperature.tif") {
            add("2D   温度图 · 原始亮温", name);
            auto profiles = cfg["thermalProfiles"].toObject();
            if (!profiles.contains("非金属通用"))
                profiles["非金属通用"] = Json{{"emissivity", .95}, {"reflectedC", 20.}};
            for (auto key : profiles.keys()) {
                auto p = profiles[key].toObject();
                p["material"] = key;
                add("2D   " + key + " (" + QString::number(p["emissivity"].toDouble(1)) + ")", name);
                layers->setItemData(layers->count() - 1, p, Qt::UserRole + 1);
            }
        } else
            add(name == "Visible.tif" ? "2D   可见光" : "2D   " + name.section('.', 0, 0), name);
    }
    add("2D   高斯 DOM", "3dgs/3dgs_dom_tif/DOM.tif");
    add("3D   点云", "cloud.ply");
    add("3D   LAS 点云", "cloud.las");
    add("3D   LAZ 点云", "cloud.laz");
    add("3D   电线点云", "conductors.ply");
    add("3D   架空线候选点", "line-candidates.ply");
    add("3D   地表网格", "surface.obj");
    add("3D   单视角边缘估计 · 仅预览", edgeFile);
    add("3D   高斯泼溅", modelName(runDir));
    if (stats["高斯支撑距离"].toDouble() > 0 && QFileInfo::exists(path(runDir, modelName(runDir)))) {
        layers->addItem("3D   散点抑制 · 仅预览", modelName(runDir));
        layers->setItemData(layers->count() - 1, stats["高斯支撑距离"].toDouble() * .55,
                            Qt::UserRole + 2);
    }
    layers->setCurrentIndex(layers->findData(stats["主成果"].toString()));
    if (layers->currentIndex() < 0)
        layers->setCurrentIndex(0);
    changeLayer();
}
void Window::changeLayer() {
    mode->setCurrentIndex(0);
    view->material = layers->currentData(Qt::UserRole + 1).toJsonObject();
    view->display(runDir, layers->currentData().toString());
    double threshold = layers->currentData(Qt::UserRole + 2).toDouble();
    if (threshold > 0 && view->scene.splat) {
        auto display = std::make_unique<Scene>(view->scene);
        isolatePreview(*display, threshold);
        view->estimated = std::move(display);
        view->update();
    }
    view->refreshPins(dir, history->currentText());
    if (layers->currentIndex() >= 0)
        lastLayer[layers->currentText().section(' ', 0, 0)] = layers->currentIndex();
    stage->setCurrentIndex(1);
    updateNavigation();
    hint->setText(
        layers->currentText() + "   ·   F4 切换图层" +
        (view->scene.points.empty() ? "" : "   ·   中键或 Alt 加左键旋转，Shift 加左键平移") +
        (view->layer == "Temperature.tif" ? "   ·   点击测量点查看原片 · Ctrl + 左键自由定位" : ""));
}
void Window::appendMark(Json item) {
    auto points = item["points"].toArray();
    if (item["type"].toInt() == 5 || item["type"].toInt() == 6) {
        bool water = item["type"].toInt() == 6;
        QString key = water ? "water" : roiKey;
        cfg[key] = points;
        double scale = view->scene.stats["手动缩放"].toDouble(1);
        if (scale != 1 && view->layer != "sparse.ply" && view->scene.unit == "m" && !view->scene.epsg &&
            cfg["type"].toInt() == 0) {
            Array normalized;
            for (auto p : points)
                normalized.append(arr(vec(p) / scale));
            cfg[key] = normalized;
        }
        store();
        hint->setText(water ? "已保存水域，重建时按边界采样点中位高程平整"
                            : "兴趣区域已保存，下次完整重建时生效");
        return;
    }
    auto name =
        QInputDialog::getText(this, "保存量算", item["text"].toString() + "\n名称", QLineEdit::Normal,
                              mode->currentText() + " " + QTime::currentTime().toString());
    if (name.trimmed().isEmpty())
        return;
    item["name"] = name;
    item["run"] = history->currentText();
    item["origin"] = arr(view->scene.origin);
    item["epsg"] = item["raster"].toObject()["epsg"].toInt(view->scene.epsg);
    auto file = path(dir, "marks.json");
    auto entries = load(file)["entries"].toArray();
    entries.append(item);
    save(file, {{"entries", entries}});
    view->refreshPins(dir, history->currentText());
}
void Window::measurements() {
    auto file = path(dir, "marks.json");
    auto data = load(file)["entries"].toArray();
    QDialog d(this);
    d.setWindowTitle(uiText("标注与量算"));
    d.resize(690, 420);
    QVBoxLayout layout(&d);
    QListWidget list;
    list.setSelectionMode(QAbstractItemView::ExtendedSelection);
    layout.addWidget(&list);
    bool expanded = false;
    auto refresh = [&] {
        list.clear();
        for (auto x : data) {
            auto o = x.toObject();
            auto text = o["name"].toString() + "     " + o["text"].toString();
            if (expanded)
                text += "\n  " + o["layer"].toString() + "  ·  " + o["run"].toString() +
                        QString("  ·  %1 个顶点").arg(o["points"].toArray().size());
            list.addItem(text);
        }
        save(file, {{"entries", data}});
        view->refreshPins(dir, history->currentText());
    };
    refresh();
    auto detailToggle = new QShortcut(QKeySequence("Ctrl+Q"), &d);
    connect(detailToggle, &QShortcut::activated, &d, [&] {
        expanded = !expanded;
        refresh();
    });
    auto show = [&] {
        if (list.currentRow() < 0)
            return;
        auto mark = data[list.currentRow()].toObject();
        int i = history->findText(mark["run"].toString());
        require(i >= 0, "批次不存在");
        history->setCurrentIndex(i);
        changeRun();
        int layer = layers->findData(mark["layer"].toString());
        require(layer >= 0, "图层不存在");
        layers->setCurrentIndex(layer);
        changeLayer();
        mode->setCurrentIndex(mark["type"].toInt());
        tools->findChild<QComboBox *>("volumePlane")->setCurrentIndex(mark["fitPlane"].toBool() ? 1 : 0);
        view->showMark(mark);
        d.accept();
    };
    auto selection = [&]() {
        Array chosen;
        for (int i = 0; i < list.count(); ++i)
            if (list.item(i)->isSelected())
                chosen.append(data[i]);
        return chosen.isEmpty() ? data : chosen;
    };
    auto remove = button("删除所选", [&] {
        auto ids = list.selectionModel()->selectedIndexes();
        std::sort(ids.begin(), ids.end(), [](auto a, auto b) { return a.row() > b.row(); });
        for (auto i : ids)
            data.removeAt(i.row());
        refresh();
    });
    auto erase = new QShortcut(QKeySequence::Delete, &list);
    connect(erase, &QShortcut::activated, remove, &QPushButton::click);
    auto next = new QShortcut(QKeySequence(Qt::Key_Tab), &list);
    next->setContext(Qt::WidgetShortcut);
    connect(next, &QShortcut::activated, &list, [&] {
        if (list.count())
            list.setCurrentRow((list.currentRow() + 1) % list.count());
    });
    layout.addLayout(
        row({button("量算详情",
                    [&] {
                        int i = list.currentRow();
                        if (i < 0)
                            return;
                        QDialog detail(&d);
                        detail.setWindowTitle(uiText("量算点及统计值"));
                        detail.resize(650, 480);
                        QVBoxLayout l(&detail);
                        QPlainTextEdit contents;
                        contents.setReadOnly(true);
                        contents.setPlainText(
                            QString::fromUtf8(QJsonDocument(data.at(i).toObject()).toJson()));
                        l.addWidget(&contents);
                        detail.exec();
                    }),
             button("材质与发射率",
                    [&] {
                        int i = list.currentRow();
                        require(i >= 0, "请选择一条温度量算");
                        auto mark = data.at(i).toObject();
                        auto old = mark["raster"].toObject();
                        require(mark["layer"].toString() == "Temperature.tif" &&
                                    history->findText(mark["run"].toString()) >= 0,
                                "请选择有效批次中的温度量算");
                        QDialog dialog(&d);
                        dialog.setWindowTitle(uiText("单个测量对象的辐射修正"));
                        QFormLayout form(&dialog);
                        QLineEdit name(old["material"].toString());
                        QDoubleSpinBox e, t;
                        e.setDecimals(4);
                        e.setRange(.01, 1);
                        e.setSingleStep(.01);
                        e.setValue(old["emissivity"].toDouble(1));
                        t.setRange(-273, 3000);
                        t.setValue(old["reflectedC"].toDouble(20));
                        form.addRow(uiText("材质"), &name);
                        form.addRow(uiText("发射率"), &e);
                        form.addRow(uiText("反射温度 °C"), &t);
                        Json atmosphere;
                        for (auto k : {"distanceM", "humidityPct", "airC", "dryPerKm", "wetPerKm"})
                            atmosphere[k] = old.value(k);
                        form.addRow(
                            button("大气、湿度与测距", [&] { editAtmosphere(&dialog, atmosphere); }));
                        form.addRow(label("仅适用于未经补偿的亮温，按灰体模型近似计算。"));
                        form.addRow(button("从原栅格重算", [&] { dialog.accept(); }, "primary"));
                        if (!dialog.exec())
                            return;
                        vector<V> coords;
                        for (auto p : mark["points"].toArray())
                            coords.push_back(vec(p));
                        auto raster = path(dir, "runs/" + mark["run"].toString() + "/Temperature.tif");
                        atmosphere["material"] = name.text();
                        atmosphere["emissivity"] = e.value();
                        atmosphere["reflectedC"] = t.value();
                        auto stats = rasterMeasure(raster, coords, mark["type"].toInt(),
                                                   QSettings().value("fahrenheit").toBool(),
                                                   QSettings().value("feet").toBool(),
                                                   QSettings().value("areaUnit").toInt(), atmosphere);
                        mark["raster"] = stats;
                        mark["text"] = stats["text"];
                        data[i] = mark;
                        refresh();
                        list.setCurrentRow(i);
                    }),
             button("导出 XLSX", [&] {
                 auto name =
                     QFileDialog::getSaveFileName(&d, "导出量算", "measurements.xlsx", "Excel (*.xlsx)");
                 if (!name.isEmpty())
                     measurementWorkbook(name, selection());
             })}));
    layout.addLayout(row({button("定位", show), button("全选", [&] { list.selectAll(); }),
                          button("导出 PDF",
                                 [&] {
                                     auto dest = QFileDialog::getSaveFileName(&d, "导出量算",
                                                                              "measurements.pdf");
                                     if (dest.isEmpty())
                                         return;
                                     Json items;
                                     for (auto value : selection()) {
                                         auto o = value.toObject();
                                         items[QString("%1 · %2")
                                                   .arg(items.size() + 1, 4, 10, QChar('0'))
                                                   .arg(o["name"].toString())] =
                                             o["layer"].toString() + "   " + o["text"].toString();
                                     }
                                     require(!items.isEmpty(), "没有量算记录");
                                     pdfReport(dest, items, "量算与测温报告");
                                 }),
                          button("重命名",
                                 [&] {
                                     int i = list.currentRow();
                                     if (i < 0)
                                         return;
                                     auto mark = data[i].toObject();
                                     auto v = QInputDialog::getText(&d, "重命名", "名称");
                                     if (!v.isEmpty()) {
                                         mark["name"] = v;
                                         data[i] = mark;
                                         refresh();
                                     }
                                 }),
                          remove, button("导出 JSON", [&] {
                              auto dest = QFileDialog::getSaveFileName(&d, "导出量算", "marks.json");
                              if (!dest.isEmpty())
                                  save(dest, {{"entries", selection()}});
                          })}));
    d.exec();
}
void Window::keyPressEvent(QKeyEvent *e) {
    guarded(this, [&] {
        auto k = e->key();
        auto m = e->modifiers();
        bool ctrl = m & Qt::ControlModifier;
        if (ctrl && k == Qt::Key_N) {
            create();
            return;
        }
        if (ctrl && k == Qt::Key_S) {
            store();
            hint->setText("已保存");
            return;
        }
        if (ctrl && (k == Qt::Key_L || ((m & Qt::AltModifier) && k == Qt::Key_F))) {
            auto root = dir.isEmpty() ? selected().value(0, workspace) : dir;
            if (k == Qt::Key_L && QDir(path(root, "logs")).exists())
                root = path(root, "logs");
            QDesktopServices::openUrl(QUrl::fromLocalFile(root));
            return;
        }
        if (dir.isEmpty()) {
            if (k == Qt::Key_Delete)
                libraryAction("移入回收站");
            if (k == Qt::Key_Plus || k == Qt::Key_Equal || k == Qt::Key_Minus)
                map->zoom(k == Qt::Key_Minus ? -1 : 1);
        } else if (k == Qt::Key_F2)
            view->front();
        else if (k == Qt::Key_F3)
            view->top();
        else if (k == Qt::Key_F4 && layers->count()) {
            layers->setCurrentIndex((layers->currentIndex() + 1) % layers->count());
            changeLayer();
        } else if (k == Qt::Key_Escape) {
            mode->setCurrentIndex(0);
            view->clear();
        } else if (k == Qt::Key_Delete) {
            if (!stage->currentIndex() && !photos->selectedItems().isEmpty()) {
                if (QMessageBox::question(this, "移除照片", "从项目移除选中的照片？磁盘原片将保留。") ==
                    QMessageBox::Yes)
                    photos->actions().first()->trigger();
            } else
                view->deletePoint();
        } else
            QMainWindow::keyPressEvent(e);
    });
}
void Window::dragEnterEvent(QDragEnterEvent *e) {
    if (e->mimeData()->hasUrls())
        e->acceptProposedAction();
}
void Window::dropEvent(QDropEvent *e) {
    QStringList list;
    for (auto url : e->mimeData()->urls())
        if (url.isLocalFile())
            list << url.toLocalFile();
    guarded(this, [&] { add(list); });
}
void Window::closeEvent(QCloseEvent *e) {
    if (!active.isEmpty() &&
        QMessageBox::question(this, "退出", "停止当前任务并放弃待处理队列？") != QMessageBox::Yes) {
        e->ignore();
        return;
    }
    try {
        store();
    } catch (std::exception &error) {
        e->ignore();
        QMessageBox::warning(this, "保存失败", error.what());
        return;
    }
    cancel = true;
    queue.clear();
    e->accept();
}
// Exercise both the material preview and batch-coordinate paths with actual
// LAS/LAZ records. A pure pan moves the scene centre but cannot change its axes.
void Window::verifyLas(QString root, QString dest) {
    auto points = readCloud(path(root, "sparse.ply"));
    restore(points, load(path(root, "at.json")));
    require(!points.points.empty(), "没有可测试的空三点");
    auto first = points.origin + points.points.front().p;
    QTemporaryDir tmp;
    require(tmp.isValid(), "点云测试临时目录不可用");
    points.unit = "m";
    writeLas(tmp.filePath("cloud.las"), points, true);
    writeLaz(tmp.filePath("cloud.laz"), points, true);
    save(tmp.filePath("scene.json"), metadata(points));
    save(tmp.filePath("project.json"), {{"type", 1}, {"name", "点云交互验证"}});
    enter(tmp.path());
    add({tmp.filePath("cloud.las"), tmp.filePath("cloud.laz")});
    auto orbit = results->findChild<QPushButton *>("dragOrbit");
    require(orbit && orbit->isEnabled() && stage->currentIndex() == 1, "导入点云没有进入三维视图");
    auto drag = [&](Qt::MouseButton btn, Qt::KeyboardModifiers mods = Qt::NoModifier) {
        QPointF a = view->rect().center(), b = a + QPointF(76, -49);
        QMouseEvent press(QEvent::MouseButtonPress, a, a, btn, btn, mods);
        QMouseEvent move(QEvent::MouseMove, b, b, Qt::NoButton, btn, mods);
        QMouseEvent release(QEvent::MouseButtonRelease, b, b, btn, Qt::NoButton, mods);
        for (auto e : {&press, &move, &release})
            QApplication::sendEvent(view, e);
        return view->grab().toImage();
    };
    auto check = [&] {
        auto &s = view->scene;
        require(!s.points.empty() && cv::norm(first - s.origin - s.points.front().p) < .01,
                "点云重开后绝对坐标漂移");
    };
    for (int i = 0; i < 2; ++i) {
        photos->itemDoubleClicked(photos->item(i));
        QApplication::processEvents();
        check();
        auto base = view->grab().toImage();
        if (!dest.isEmpty() && !i)
            require(grab().save(path(dest, "las-preview.png")), "无法保存点云测试截图");
        if (orbit->isChecked())
            orbit->click();
        auto pan = drag(Qt::LeftButton);
        view->reset();
        auto rotated = drag(Qt::MiddleButton);
        require(rotated != base && rotated != pan && pan != base, "平移与旋转未正确区分");
        view->reset();
        require(drag(Qt::LeftButton, Qt::AltModifier) == rotated, "Alt 左键旋转不一致");
        view->reset();
        orbit->click();
        require(drag(Qt::LeftButton) == rotated, "拖动旋转按钮未生效");
        if (!dest.isEmpty() && !i)
            require(grab().save(path(dest, "las-rotate.png")), "无法保存点云旋转截图");
        view->reset();
        require(drag(Qt::LeftButton, Qt::ShiftModifier) == pan, "旋转模式无法切换平移");
        view->display(tmp.path(), i ? "cloud.laz" : "cloud.las");
        check();
        view->reset();
        auto before = view->grab().toImage();
        require(drag(Qt::MiddleButton) != before, "成果点云无法旋转");
        switchView("地图");
        switchView("3D");
        require(stage->currentIndex() == 1, "预览三维入口失效");
    }
    qInfo() << "LAS/LAZ: raw+batch world coordinates, pan, middle/Alt/left orbit OK"
            << points.points.size();
    leave();
}
void Window::verifyFolder(QString input) {
    QString root = path(workspace, "photo-test");
    require(QDir().mkpath(root), "无法新建测试项目");
    save(path(root, "project.json"), {{"type", 0},
                                      {"name", QFileInfo(input).fileName() + " · 可见光"},
                                      {"created", stamp()},
                                      {"modified", stamp()},
                                      {"quality", 1},
                                      {"gs", false},
                                      {"pc", false}});
    enter(root);
    auto shot = [&](QString name) {
        QApplication::processEvents();
        require(grab().save(path(workspace, name + ".png")), "截图失败");
    };
    shot("empty");
    add({input});
    require(start->isEnabled() && start->text() == uiText("空三") && stage->currentIndex() == 0,
            "初始操作状态错误");
    shot("photos");
    auto processAndWait = [&] {
        start->click();
        while (!active.isEmpty()) {
            QApplication::processEvents(QEventLoop::AllEvents, 30);
            QThread::msleep(10);
        }
        require(state.value(dir) == "完成", "重建失败 " + logs->toPlainText().right(800));
    };
    processAndWait();
    require(view->layer == "sparse.ply", "未显示空三");
    shot("at");
    static_cast<QCheckBox *>(controls["gs"])->click();
    require(start->text() == uiText("开始重建") && values()["quality"].toInt() == 1, "高斯参数错误");
    options->ensureWidgetVisible(controls["quality"], 12, 160);
    processAndWait();
    require(view->scene.splat && layers->findData("cloud.ply") == -1, "高斯独立输出错误");
    switchView("AT");
    switchView("3D");
    require(!view->estimated && layers->currentData() == modelName(runDir), "切回高斯主成果失败");
    mapCamera->click();
    shot("gs");
    qInfo().noquote()
        << QJsonDocument(load(path(runDir, "quality.json"))).toJson(QJsonDocument::Compact);
    switchView("地图");
    require(!stage->currentIndex(), "切回地图失败");
    leave();
    enter(root);
    require(view->scene.splat && history->count() == 2, "重开项目失败");
    auto source = runDir;
    leave();
    verifyLas(source, workspace);
}
void Window::test(QString dest) {
    auto snap = [this, &dest](QString file) {
        QApplication::processEvents();
        if (!dest.isEmpty())
            require(grab().save(path(dest, file)), "截图失败");
    };
    map->testAircraft();
    snap("home.png");
    auto tool = [&](QString title) {
        for (auto b : findChildren<QPushButton *>())
            if (b->text() == uiText(title))
                return b;
        return static_cast<QPushButton *>(nullptr);
    };
    auto chat = tool("使用咨询");
    require(chat, "右下角缺少问答入口");
    for (int turn = 0; turn < 2; ++turn) {
        bool ok = false;
        QTimer::singleShot(50, this, [&] {
            auto box = QApplication::activeModalWidget();
            if (!box)
                return;
            auto input = box->findChild<QLineEdit *>("helpQuestion");
            auto history = box->findChild<QTextBrowser *>();
            if (input && history) {
                if (!turn) {
                    input->setText("如何进行本地 PPK 解算");
                    input->returnPressed();
                    input->setText("未发送的草稿");
                }
                ok = history->toPlainText().contains("浮点解") && input->text() == "未发送的草稿";
            }
            box->close();
        });
        chat->click();
        require(ok, "问答关闭后丢失草稿或历史");
    }
    auto checkReports = [&](bool inProject) {
        auto entry = tool("异常报告");
        require(entry, "缺少报告入口");
        bool ok = false;
        QTimer::singleShot(50, this, [&] {
            auto dialog = QApplication::activeModalWidget();
            if (!dialog)
                return;
            auto records = dialog->findChild<QTableWidget *>();
            for (auto b : dialog->findChildren<QPushButton *>())
                if (b->text() == uiText("新建异常报告")) {
                    ok = records && records->columnCount() == 6 && b->isEnabled() == inProject;
                    if (ok && inProject) {
                        bool previewOk = false;
                        QTimer::singleShot(30, this, [&] {
                            auto w = QApplication::activeModalWidget();
                            if (!w)
                                return;
                            auto fields = w->findChild<QLineEdit *>("reportDescription");
                            auto contact = w->findChild<QLineEdit *>("reportContact");
                            auto address = w->findChild<QLineEdit *>("reportDestination");
                            auto preview = w->findChild<QPlainTextEdit *>("reportPreview");
                            if (fields && contact && address && preview) {
                                fields->setText("sample " + dir);
                                contact->setText("test@example.invalid");
                                auto click = [&](QString key) {
                                    for (auto b : w->findChildren<QPushButton *>())
                                        if (b->text() == uiText(key)) {
                                            b->click();
                                            break;
                                        }
                                };
                                click("将表单加入预览");
                                click("隐藏本机路径");
                                previewOk = address->text().isEmpty() &&
                                            !preview->toPlainText().contains(dir) &&
                                            preview->toPlainText().contains("test@example.invalid") &&
                                            preview->toPlainText().contains("[项目]");
                            }
                            w->close();
                        });
                        b->click();
                        ok = previewOk;
                    }
                }
            dialog->close();
        });
        entry->click();
        require(ok, "报告列表或创建入口不符合当前状态");
    };
    checkReports(false);
    QTimer::singleShot(80, this, [&] {
        auto dlg = QApplication::activeModalWidget();
        if (!dlg)
            return;
        if (!dest.isEmpty())
            dlg->grab().save(path(dest, "types.png"));
        for (auto b : dlg->findChildren<QPushButton *>())
            if (b->accessibleName() == "多光谱" && b->height() > 120) {
                b->click();
                return;
            }
        dlg->close();
    });
    require(chooseProject() == 2, "项目类型选择错误");
    sample();
    require(stage->currentIndex() == 0 && map->pins.size() == 9, "导入后地图未显示");
    snap("input.png");
    auto inputBox = sectionBoxes["素材"];
    require(inputBox->height() <= inputBox->sizeHint().height() + 45, "素材区存在多余空白");
    checkReports(true);
    auto ppk = tool("照片 POS · 本地 PPK 设置");
    require(ppk, "缺少本地 PPK 入口");
    bool shown = false;
    QTimer::singleShot(50, this, [&] {
        auto dialog = QApplication::activeModalWidget();
        if (!dialog)
            return;
        auto table = dialog->findChild<QTableWidget *>();
        shown = table && table->rowCount() == 1 && table->columnCount() == 5;
        dialog->close();
    });
    ppk->click();
    require(shown, "无法对照片架次配置基站");
    auto atMode = static_cast<QComboBox *>(controls["computeAt"]);
    auto gsMode = static_cast<QComboBox *>(controls["computeGs"]);
    int previous = gsMode->currentIndex();
    gsMode->setCurrentIndex(1 - atMode->currentIndex());
    require(values()["computeAt"].toInt() != values()["computeGs"].toInt(), "各模块计算模式仍被联动");
    gsMode->setCurrentIndex(previous);
    auto press = [](QWidget *target, Qt::Key key, Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
        QKeyEvent down(QEvent::KeyPress, key, modifiers);
        QKeyEvent up(QEvent::KeyRelease, key, modifiers);
        QApplication::sendEvent(target, &down);
        QApplication::sendEvent(target, &up);
    };
    bool parameterKeys = false, deleteKey = false, allKeys = false;
    QTimer::singleShot(120, this, [&] {
        auto dlg = QApplication::activeModalWidget();
        if (!dlg)
            return;
        auto t = dlg->findChild<QTableWidget *>("gcpList");
        for (auto b : dlg->findChildren<QPushButton *>())
            if (t && b->objectName() == "gcpAdd") {
                auto start = t->rowCount();
                b->click();
                press(t, Qt::Key_Tab);
                parameterKeys = t->currentColumn() == 1 && t->currentRow() == start;
                press(t, Qt::Key_Backtab, Qt::ShiftModifier);
                parameterKeys &= t->currentColumn() == 0;
                press(t, Qt::Key_Delete);
                deleteKey = t->rowCount() == start;
                break;
            }
        dlg->close();
    });
    controlPoints();
    require(parameterKeys && deleteKey,
            QString("像控点切换 %1 删除 %2").arg(parameterKeys).arg(deleteKey));
    QTimer::singleShot(100, this, [&] {
        auto dlg = QApplication::activeModalWidget();
        if (!dlg)
            return;
        auto list = dlg->findChild<QListWidget *>();
        if (list) {
            list->setFocus();
            press(list, Qt::Key_A, Qt::ControlModifier);
            allKeys = list->selectedItems().size() == photos->count();
        }
        dlg->close();
    });
    region(nullptr);
    require(allKeys, "照片管理全选失败");
    bool pickerKeys = false;
    auto sampleDir = path(dir, "image");
    require(QDir().mkpath(path(sampleDir, "ignored")), "测试文件夹创建失败");
    QTimer::singleShot(60, this, [&] {
        auto dlg = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
        if (!dlg)
            return;
        dlg->setDirectory(sampleDir);
        QTimer::singleShot(200, dlg, [&, dlg] {
            for (auto view : dlg->findChildren<QTreeView *>())
                if (view->isVisible() && qobject_cast<QFileSystemModel *>(view->model())) {
                    view->setFocus();
                    press(view, Qt::Key_A, Qt::ControlModifier);
                    auto chosen = dlg->selectedFiles();
                    pickerKeys = chosen.size() == photos->count() &&
                                 std::all_of(chosen.begin(), chosen.end(),
                                             [](QString file) { return QFileInfo(file).isFile(); });
                    break;
                }
            dlg->reject();
        });
    });
    fileButton->click();
    require(pickerKeys, "导入窗口 Ctrl+A 未正确选择当前目录的九张照片");
    submit(true);
    auto wait = [this] {
        QElapsedTimer timer;
        timer.start();
        while (!active.isEmpty() && timer.elapsed() < 100000) {
            QApplication::processEvents(QEventLoop::AllEvents, 20);
            QThread::msleep(5);
        }
        require(active.isEmpty() && state.value(dir) == "完成", "队列失败 " + logs->toPlainText());
    };
    wait();
    require(view->scene.cameras.size() == 9, "AT 未载入");
    require(split->indexOf(panes) == 1 && stage->currentIndex() == 1, "项目布局错误");
    options->ensureWidgetVisible(controls["quality"], 20, 140);
    snap("params.png");
    drawRegion("roi");
    view->regionBounds(false);
    view->applyBoundary();
    require(cfg["roi"].toArray().size() == 4, "兴趣区域未保存");
    drawRegion("meshRoi");
    view->regionBounds(true);
    view->applyBoundary();
    require(cfg["meshRoi"].toArray().size() == 4, "独立网格区域未保存");
    cfg.remove("roi");
    cfg.remove("meshRoi");
    mode->setCurrentIndex(0);
    submit(false);
    wait();
    require(view->scene.splat, "高斯视图加载失败");
    switchView("AT");
    switchView("2D");
    switchView("3D");
    require(view->scene.splat && !view->estimated && layers->currentData() == modelName(runDir),
            "3D 未回到高斯主成果");
    auto modelStorage = view->scene.points.data();
    switchView("地图");
    switchView("3D");
    require(view->scene.points.data() == modelStorage, "切换地图后不应重读同一模型");
    snap("model.png");
    auto testDialog = [&](QString title, Fn open) {
        bool visible = false;
        QTimer::singleShot(180, this, [&] {
            if (auto modal = qobject_cast<QDialog *>(QApplication::activeModalWidget())) {
                visible = true;
                if (!dest.isEmpty())
                    visible = modal->grab().save(path(dest, title + ".png"));
                modal->accept();
            }
        });
        open();
        require(visible, "对话框检查失败 " + title);
    };
    testDialog("quality-report", [this] { report->click(); });
    bool compared = false;
    for (auto b : results->findChildren<QPushButton *>())
        if (b->text() == uiText("航片视角")) {
            QTimer::singleShot(0, this, [&] {
                auto dlg = QApplication::activeModalWidget();
                if (!dlg)
                    return;
                for (auto c : dlg->findChildren<QCheckBox *>())
                    if (c->text() == uiText("对比原片"))
                        c->setChecked(true);
                auto slider = dlg->findChild<QSlider *>("comparisonPosition");
                if (slider) {
                    slider->setValue(38);
                    compared = slider->isVisible();
                }
            });
            testDialog("comparison", [&] { b->click(); });
            break;
        }
    require(compared, "原片卷帘对比未启用");
    testDialog("inspection", [&] { inspection(); });
    testDialog("controls", [&] { controlPoints(); });
    testDialog("queue", [&] { manager(); });
    testDialog("cameras", [&] { intrinsics(); });
    testDialog("footprint", [&] { region(nullptr); });
    testDialog("transform", [&] { conversion(); });
    require(!qApp->windowIcon().isNull(), "应用标志加载失败");
    logState->setCurrentIndex(2);
    require(logs->toPlainText().contains("重建完成") && !logs->toPlainText().contains("高斯优化"),
            "日志状态筛选失败");
    logSearch->setText("不存在的测试项目");
    require(logs->toPlainText().isEmpty(), "关键词筛选失败");
    logSearch->clear();
    logState->setCurrentIndex(0);
    layers->setCurrentIndex(layers->findData("surface.obj"));
    changeLayer();
    require(view->layer == "surface.obj" && !view->scene.points.empty(), "地表网格未读入");
    snap("mesh.png");
    layers->setCurrentIndex(layers->findData("DOM.tif"));
    changeLayer();
    snap("dom.png");
    auto rasterSample = path(runDir, "DSM.tif");
    auto testSource = runDir;
    leave();
    require(projects->count() == 1, "任务库异常");
    projects->setCurrentRow(0);
    require(split->indexOf(panes) == 0 && stage->currentIndex() == 0, "任务库布局错误");
    snap("library.png");
    auto first = selected().first();
    enter(first);
    submit(false);
    cancel = true;
    leave();
    sample();
    submit(true);
    wait();
    require(state.value(first) == "已停止" && state.value(dir) == "完成", "跨项目排队与停止失败");
    require(logs->toPlainText().contains("复用匹配"), "匹配空三未复用");
    auto verifyOutput = [&](QString name, QStringList keys) {
        useTemplate(name);
        auto v = values();
        for (QString key : {"dom", "mesh", "gs", "pc", "tin", "contours", "dem"})
            require(v[key].toBool() == keys.contains(key), "模板错误 " + name + " · " + key);
    };
    verifyOutput("通用", {"dom", "mesh", "gs"});
    verifyOutput("快速三维", {"mesh"});
    verifyOutput("地形成果", {"pc", "tin", "contours", "dem"});
    {
        auto before = cfg;
        cfg["contours"] = false;
        cfg["contour"] = 0.;
        cfg["meshEdge"] = 0.;
        cfg["meshMode"] = 0;
        readFields();
        require(values()["contour"].toDouble() == 1 && values()["meshEdge"].toDouble() == 100,
                "禁用的参数不应退化为 1 mm");
        cfg["contours"] = true;
        cfg["contour"] = .001;
        readFields();
        require(values()["contour"].toDouble() == .001, "不得更改用户指定的等高距");
        cfg = before;
        readFields();
    }
    verifyOutput("电力线", {"pc"});
    verifyOutput("农业", {"dom"});
    verifyOutput("快速二维", {"dom"});
    static_cast<QCheckBox *>(controls["dom"])->click();
    require(start->text() == uiText("空三") && preset->currentIndex() == 0, "关闭所有输出应回到空三");
    static_cast<QCheckBox *>(controls["gs"])->click();
    require(start->text() == uiText("开始重建"), "未启用重建");
    leave();
    verifyLas(testSource, dest);
    for (int type : {2, 3}) {
        auto root = path(workspace, QString("raster-%1").arg(type));
        require(QDir().mkpath(root), "无法新建测试项目");
        Array files;
        Json pos;
        for (int k = 0; k < (type == 2 ? 5 : 1); ++k) {
            auto f = path(root, QString("band-%1.tif").arg(k));
            require(QFile::copy(rasterSample, f), "复制栅格失败");
            files.append(f);
            pos[f] = Array{114.0, 22.55, 20.};
        }
        save(path(root, "project.json"),
             {{"type", type}, {"name", "合成栅格"}, {"photos", files}, {"pos", pos}, {"gain", .01}});
        enter(root);
        submit(false);
        wait();
        require(layers->findData(type == 2 ? "NDVI.tif" : "Temperature.tif") >= 0, "指数或热图未生成");
        if (type == 2)
            testDialog("field", [&] { field(); });
        else
            testDialog("thermal", [&] { thermalPhoto(); });
        leave();
    }
}
} // namespace mg
