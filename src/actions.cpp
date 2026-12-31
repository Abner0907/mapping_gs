#include "ui.h"
#include "frames.h"
#include <QCryptographicHash>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
namespace mg {
static QString newDir(QString root) {
    QString d = path(root, "task-" + QUuid::createUuid().toString(QUuid::Id128).left(12));
    require(QDir().mkpath(d), "无法创建项目");
    return d;
}
void Window::libraryAction(QString op, QString project, QString currentBatch) {
    if (op == "导入") {
        QString file = QFileDialog::getOpenFileName(this, uiText("导入任务"), {},
                                                    "任务清单或任务包 (project.json *.zip *.ZIP)");
        if (!file.isEmpty())
            open(file.endsWith(".zip", Qt::CaseInsensitive) ? unpack(file, workspace)
                                                            : QFileInfo(file).absolutePath());
        return;
    }
    if (project.isEmpty() && tasks->currentIndex() == 1) {
        if (op == "打开") {
            openPlan();
            return;
        }
        require(op == "打开目录", "请切回重建任务管理项目。航线草稿属于各自的历史批次。");
    }
    auto ids = project.isEmpty() ? selected() : QStringList{project};
    require(!ids.empty(), "请先选择项目");
    if (op == "打开") {
        open(ids.first());
        return;
    }
    if (op == "转交编辑") {
        require(ids.size() == 1, "请选择单个任务");
        auto root = ids.front();
        auto batch =
            currentBatch.isEmpty() ? load(path(root, "latest.json"))["id"].toString() : currentBatch;
        auto folder = root;
        if (!batch.isEmpty()) {
            require(QFileInfo(batch).fileName() == batch && !batch.startsWith("."), "批次名无效");
            folder = path(root, "runs/" + batch);
        }
        QStringList files;
        for (auto name : {"surface.ply", "surface.obj", "surface.fbx", "surface.osgb", "cloud.las",
                          "cloud.laz", "cloud.ply"}) {
            auto f = QFileInfo(path(folder, name));
            if (f.isFile() && !f.isSymLink())
                files << name;
        }
        if (batch.isEmpty() && load(path(root, "project.json"))["type"].toInt() == 1) {
            for (auto f : load(path(root, "project.json"))["photos"].toArray()) {
                auto name = f.toString();
                QFileInfo fi(name);
                if (fi.isAbsolute() && fi.isFile() && !fi.isSymLink() && fi.suffix().toLower() == "las")
                    files << name;
            }
        }
        if (!batch.isEmpty()) {
            for (auto entry : load(path(folder, "quality.json"))["导入成果"].toArray()) {
                auto file = entry.toString();
                if (QRegularExpression("^import/[0-9]+/[^/\\\\]+[.](las|laz|ply|obj)$")
                        .match(file)
                        .hasMatch() &&
                    QFileInfo(path(folder, file)).isFile() && !QFileInfo(path(folder, file)).isSymLink())
                    files << file;
            }
        }
        QDialog d(this);
        d.setWindowTitle(uiText("转交大疆智模或其他编辑器"));
        QFormLayout form(&d);
        QComboBox model;
        model.addItems(files);
        QLineEdit app(QSettings().value("localEditor").toString());
        QString prepared = editingDirectory(folder);
        if (!prepared.isEmpty()) {
            auto files = load(path(prepared, "editing.json"))["files"].toArray();
            QStringList choices;
            for (auto file : files) {
                auto name = file.toString();
                if (QStringList{"surface.ply", "mesh_b3dm/tileset.json", "exchange/AT.xml", "cloud.las",
                                "cloud.laz"}
                        .contains(name) &&
                    QFileInfo(path(prepared, name)).isFile())
                    choices << name;
            }
            if (!choices.isEmpty()) {
                form.addRow(uiText("智模新建项目"), label(choices.join("\n")));
                form.addRow(label(
                    "网格使用相同局部原点。核对交换影像目录 exchange/images 与坐标清单 editing.json。"));
            }
        }
        auto association =
            "modify/" +
            QString::fromLatin1(QCryptographicHash::hash(QFileInfo(root).canonicalFilePath().toUtf8(),
                                                         QCryptographicHash::Sha256)
                                    .toHex());
        QLineEdit paired(QSettings().value(association).toString());
        paired.setReadOnly(true);
        form.addRow(uiText("大疆智模项目"),
                    row({&paired,
                         button("关联项目",
                                [&] {
                                    auto name = QFileDialog::getOpenFileName(
                                        &d, "选择已解压且受信任的智模项目", folder,
                                        "DJI Modify (*.dmep *.DMEP)");
                                    if (name.isEmpty())
                                        return;
                                    QFileInfo file(name);
                                    require(file.isFile() && !file.isSymLink() &&
                                                file.suffix().toLower() == "dmep",
                                            "请选择有效的 DMEP");
                                    paired.setText(file.canonicalFilePath());
                                    QSettings().setValue(association, paired.text());
                                }),
                         button("解除关联", [&] {
                             QSettings().remove(association);
                             paired.clear();
                         })}));
        form.addRow(button("打开已关联的智模项目", [&] {
            QFileInfo file(paired.text());
            require(file.isFile() && !file.isSymLink() && file.suffix().toLower() == "dmep" &&
                        QDesktopServices::openUrl(QUrl::fromLocalFile(file.absoluteFilePath())),
                    "请核对本机文件关联及 DMEP 路径");
        }));
        auto ensureMesh = [&] {
            if (prepared.isEmpty()) {
                require(active != root && state[root] != "排队", "请先等待当前重建结束");
                Job j;
                j.dir = root;
                j.cfg = load(path(root, "project.json"));
                prepared = prepareEditor(folder, j);
            }
        };
        if (!prepared.isEmpty() || files.contains("surface.obj")) {
            auto attach = new QCheckBox(uiText("同时转交空三和校正照片"));
            form.addRow(attach);
            form.addRow(row({button("编辑三维网格模型",
                                    [&] {
                                        if (!paired.text().isEmpty()) {
                                            QFileInfo file(paired.text());
                                            require(file.isFile() && !file.isSymLink() &&
                                                        file.suffix().toLower() == "dmep" &&
                                                        QDesktopServices::openUrl(QUrl::fromLocalFile(
                                                            file.canonicalFilePath())),
                                                    "请核对本机文件关联及 DMEP 路径");
                                            return;
                                        }
                                        ensureMesh();
                                        require(QDesktopServices::openUrl(QUrl::fromLocalFile(prepared)),
                                                "无法打开交接目录");
                                    }),
                             button("导出智模交接目录", [&, attach] {
                                 auto dir = QFileDialog::getExistingDirectory(&d, "选择目标目录");
                                 if (dir.isEmpty())
                                     return;
                                 ensureMesh();
                                 auto out = exportEditing(prepared, dir, attach->isChecked());
                                 QDesktopServices::openUrl(QUrl::fromLocalFile(out));
                             })}));
            form.addRow(label("已关联时打开智模工程。未关联时准备并打开交接目录，供智模新建网格项目。"));
        }
        if (files.contains("surface.obj")) {
            form.addRow(button("从已有网格生成交接文件", [&] {
                require(active != root && state[root] != "排队", "请先等待当前重建结束");
                QProgressDialog status("准备交接文件", "取消", 0, 0, &d);
                status.setWindowModality(Qt::WindowModal);
                status.show();
                Job job;
                job.dir = root;
                job.cfg = load(path(root, "project.json"));
                job.notify = [&](int, QString message) {
                    status.setLabelText(message);
                    QApplication::processEvents();
                    require(!status.wasCanceled(), "已取消");
                };
                auto dest = prepareEditor(folder, job);
                prepared = dest;
                status.close();
                QDesktopServices::openUrl(QUrl::fromLocalFile(dest));
                QMessageBox::information(&d, "交接文件已生成",
                                         "请在智模新建项目时核对 B3DM、PLY、AT XML 和照片。\n" + dest);
            }));
            form.addRow(
                label("生成独立交换目录，不重跑空三。大疆智模对第三方网格的兼容性需在目标程序核验。"));
        }
        if (files.isEmpty()) {
            form.addRow(label("当前批次没有可交接的普通网格或点云。可选择已有的智模项目。"));
            d.exec();
            return;
        }
        auto modelPath = [&](QString name) {
            if (QFileInfo(name).isAbsolute())
                return name;
            auto location = QFileInfo(path(folder, name));
            require(location.canonicalFilePath() == QFileInfo(folder).canonicalFilePath() + "/" + name,
                    "成果路径无效");
            return location.absoluteFilePath();
        };
        auto launchModel = [&](QString name) {
            QFileInfo binary(app.text());
            require(binary.isAbsolute() && binary.isFile() && binary.isExecutable(),
                    "请选择可信的本机可执行文件");
            auto file = modelPath(name);
            require(QFileInfo(file).isFile() && !QFileInfo(file).isSymLink() &&
                        QProcess::startDetached(binary.canonicalFilePath(), {file}),
                    "无法启动编辑应用");
            QSettings().setValue("localEditor", binary.canonicalFilePath());
            d.accept();
        };
        QStringList clouds;
        for (auto &f : files)
            if (f.endsWith(".las", Qt::CaseInsensitive))
                clouds << f;
        if (!clouds.empty()) {
            form.addRow(button("编辑点云", [&, clouds] {
                auto selected = clouds.size() == 1
                                    ? clouds.front()
                                    : QInputDialog::getItem(&d, "编辑点云", "LAS", clouds, 0, false);
                if (!selected.isEmpty())
                    launchModel(selected);
            }));
        }
        form.addRow(uiText("成果文件"), &model);
        form.addRow(uiText("本机应用"), row({&app, button("选择", [&] {
                                                 auto program = QFileDialog::getOpenFileName(
                                                     &d, "选择已安装且可信的模型编辑器");
                                                 if (!program.isEmpty())
                                                     app.setText(program);
                                             })}));
        form.addRow(
            label("仅向本机程序传递一个标准模型文件路径。请核对编辑器支持的输入格式和坐标原点。"));
        form.addRow(
            button("打开成果目录", [&] { QDesktopServices::openUrl(QUrl::fromLocalFile(folder)); }));
        form.addRow(button("打开模型", [&] { launchModel(model.currentText()); }, "primary"));
        d.exec();
        return;
    }
    if (op == "迁移项目") {
        require(ids.size() == 1 && active != ids.front() && state[ids.front()] != "排队",
                "请单选一个未运行的项目");
        auto old = ids.front();
        auto base = QFileDialog::getExistingDirectory(this, "迁移到目录，保留原件备份");
        if (base.isEmpty())
            return;
        QString out = migrateProject(old, base);
        open(out);
        return;
    }
    if (op == "打开目录") {
        QDesktopServices::openUrl(QUrl::fromLocalFile(ids.first()));
        return;
    }
    if (op == "导出任务包") {
        QDialog d(this);
        QFormLayout form(&d);
        d.setWindowTitle(uiText("任务包内容"));
        QCheckBox media("原片、配对可见光、位置、轨迹与融合点云"), batches("历史批次和量算");
        media.setChecked(true);
        batches.setChecked(true);
        form.addRow(label("包含参数。历史批次可含原路径与坐标。基站文件需另选。"));
        form.addRow(&media);
        form.addRow(&batches);
        form.addRow(button("下一步", [&] { d.accept(); }, "primary"));
        if (!d.exec())
            return;
        auto to = QFileDialog::getExistingDirectory(this, "选择打包位置");
        if (to.isEmpty())
            return;
        for (auto root : ids)
            pack(root, path(to, QFileInfo(root).fileName() + ".zip"), media.isChecked(),
                 batches.isChecked());
        hint->setText("已导出 " + to);
        return;
    }
    if (op == "移入回收站" || op == "清理空三和训练缓存") {
        if (QMessageBox::question(
                this, op,
                QString(op == "移入回收站" ? "%1 个项目将执行「%2」，项目内的素材也会随项目移动。"
                                           : "%1 个项目将执行「%2」，已保存的训练断点也将移入回收站。")
                    .arg(ids.size())
                    .arg(op)) != QMessageBox::Yes)
            return;
        for (auto root : ids) {
            require(active != root && state[root] != "排队", "请等待任务结束");
            QString target = op == "移入回收站" ? root : cacheRoot(root);
            require(!QFileInfo::exists(target) || QFile::moveToTrash(target),
                    "无法移至回收站 " + target);
        }
    } else {
        Json d = load(path(ids.first(), "project.json"));
        auto title = QInputDialog::getText(this, op, "项目名称", QLineEdit::Normal,
                                           d["name"].toString() + (op == "重命名" ? "" : " - 副本"))
                         .trimmed();
        if (title.isEmpty())
            return;
        d["name"] = title;
        d["modified"] = stamp();
        auto root = ids.first();
        if (op == "复制项目") {
            root = newDir(workspace);
            d["created"] = stamp();

            auto temp = cacheRoot(ids.first());
            QDirIterator it(temp, QDir::Files, QDirIterator::Subdirectories);
            while (it.hasNext()) {
                auto file = it.next();
                auto dest = path(cacheRoot(root), QDir(temp).relativeFilePath(file));
                QDir().mkpath(QFileInfo(dest).absolutePath());
                require(QFile::copy(file, dest), "复制缓存失败");
            }
        }
        save(path(root, "project.json"), d);
    }
    refresh();
    process();
}
void Window::create() {
    int type = chooseProject();
    if (type < 0)
        return;
    QDialog d(this);
    d.setWindowTitle(uiText("新建项目"));
    d.setMinimumWidth(470);
    QFormLayout form(&d);
    form.setSpacing(14);
    QLineEdit name("测绘任务 " + QDateTime::currentDateTime().toString("MMdd-hhmmss"));
    auto kind = label(QStringList{"可见光", "激光雷达点云", "多光谱", "热红外"}.at(type));
    QLineEdit location(workspace);
    form.addRow(uiText("项目名称"), &name);
    form.addRow(uiText("任务类型"), kind);
    form.addRow(uiText("存储位置"), row({&location, button("选择", [&] {
                                             auto folder = QFileDialog::getExistingDirectory(
                                                 &d, uiText("存储位置"), workspace);
                                             if (!folder.isEmpty())
                                                 location.setText(folder);
                                         })}));
    auto note = label("", "fine");
    form.addRow(note);
    auto explain = [=](int type) {
        note->setText(QStringList{"输入重叠影像，可单独空三或训练 3DGS。",
                                  "可合并多份未压缩 LAS 或 PLY。支持高斯 PLY 或 MGS 查看。",
                                  "配准的四或五波段 TIFF，也可按通道分别添加。",
                                  "导入 DJI 测温 R-JPEG 或已标定单波段 TIFF。"}[type]);
    };
    explain(type);
    name.selectAll();
    name.setFocus();
    form.addRow(button("创建项目", [&] { d.accept(); }, "primary"));
    if (!d.exec())
        return;
    require(!name.text().trimmed().isEmpty() && QDir::isAbsolutePath(location.text()),
            "名称不能为空，路径需为绝对路径");
    QString root = newDir(location.text());
    save(path(root, "project.json"), {{"name", name.text().trimmed()},
                                      {"type", type},
                                      {"pc", type == 1},
                                      {"gs", false},
                                      {"quality", 1},
                                      {"gsDom", false},
                                      {"created", stamp()},
                                      {"modified", stamp()}});
    open(root);
}
void Window::sample() {
    open(sampleProject(workspace));
}
void Window::open(QString root) {
    if (!dir.isEmpty())
        store();
    root = QFileInfo(root).absoluteFilePath();
    require(!load(path(root, "project.json")).isEmpty(), "未找到 project.json");
    if (QFileInfo(root).absolutePath() != workspace && !qApp->property("isolated").toBool()) {
        auto files = QSettings().value("external").toStringList();
        if (!files.contains(root))
            files << root;
        QSettings().setValue("external", files);
    }
    enter(root);
}
void Window::enter(QString root) {
    Json data = load(path(root, "project.json"));
    require(!data.isEmpty() && data["type"].toInt() >= 0 && data["type"].toInt() < 4,
            "找不到项目或类型无效");
    dir = root;
    cfg = data;
    loading = true;
    layoutProject(true);
    heading->setText(cfg["name"].toString());
    photos->clear();
    for (auto p : cfg["photos"].toArray()) {
        auto name = p.toString();
        auto item = new QListWidgetItem(QFileInfo(name).fileName(), photos);
        item->setToolTip(name);
        item->setData(Qt::UserRole, name);
    }
    readFields();
    int type = cfg["type"].toInt();
    photos->setDragDropMode(type == 2 ? QAbstractItemView::InternalMove : QAbstractItemView::NoDragDrop);
    controls["surveyRaster"]->setVisible(type >= 2);
    editBar->findChild<QPushButton *>("fieldTool")->setVisible(type == 2);
    editBar->findChild<QPushButton *>("heatTool")->setVisible(type == 3);
    editBar->findChild<QPushButton *>("inspectTool")->setVisible(type < 2);
    editBar->findChild<QWidget *>("cameraReports")->setVisible(type == 0);
    editBar->findChild<QLabel *>("tips")->setText(
        QStringList{"支持 JPG、JPEG、PNG、TIFF、HEIC 及视频抽帧。",
                    "添加同测区航片可融合训练高斯。已有 3DGS 可双击浏览。",
                    "四或五波段 TIFF 或同组对齐的单波段 TIFF。多次曝光勾选航测序列。带蓝光的五波段使用 "
                    "_B、_G、_R、_RE、_NIR 五张对齐 TIFF。",
                    "DJI R-JPEG 使用 SDK 默认测温参数和摄氏度，乘数 1、偏移 0。另支持单波段温度 TIFF。"}
            .value(type));
    loading = false;
    mode->setCurrentIndex(0);
    updateMaterial(true);
    showResults();
    updateNavigation();
    hint->setText("选择拍摄点  ·  Ctrl + S 保存  ·  Ctrl + Alt + F 打开项目目录");
    refresh();
    process();
}
void Window::leave() {
    store();
    dir.clear();
    cfg = {};
    view->display({}, {});
    layoutProject(false);
    stage->setCurrentIndex(0);
    back->hide();
    heading->clear();
    refresh();
    hint->setText("双击打开任务  ·  Ctrl + N 新建项目");
}
Json Window::values() {
    Json data = cfg;
    for (auto it = controls.begin(); it != controls.end(); ++it) {
        QWidget *w = it.value();
        if (auto c = qobject_cast<QCheckBox *>(w))
            data[it.key()] = c->isChecked();
        if (auto c = qobject_cast<QComboBox *>(w))
            data[it.key()] = c->currentData().toInt() == allGpus ? allGpus : c->currentIndex();
        if (auto c = qobject_cast<QDoubleSpinBox *>(w))
            data[it.key()] = it.key() == "gsd" ? c->value() / 100. : c->value();
    }
    Array a;
    for (int k = 0; k < photos->count(); ++k)
        a.append(photos->item(k)->data(Qt::UserRole).toString());
    data["photos"] = a;
    data["fine"] = data["features"].toInt() == 1;
    data["orbit"] = data["route"].toInt() == 1;
    if (data["route"].toInt() == 2 && !data["type"].toInt())
        data["wire"] = true;

    return data;
}
void Window::readFields() {
    int type = cfg["type"].toInt();
    QScopedValueRollback<bool> guard(loading, true);
    for (auto w : sectionBoxes)
        w->setVisible(w->property("types").toString().contains(QString::number(type)));
    // Keep the defaults of projects created before output switches existed.
    if (!cfg.contains("meshMode"))
        cfg["meshMode"] = cfg["meshEdge"].toDouble() > 0 ? 2 : cfg.contains("meshBudget") ? 1 : 0;
    if (!cfg.contains("blockGiB") && cfg.contains("meshBudget"))
        cfg["blockGiB"] = cfg["meshBudget"].toDouble() / 1024.;
    if (!cfg.contains("pc"))
        cfg["pc"] = type < 2;
    if (!cfg.contains("gs"))
        cfg["gs"] = type < 2;
    if (!cfg.contains("gsDom"))
        cfg["gsDom"] = cfg["gs"].toBool() && cfg["dom"].toBool();
    if (!cfg.contains("route"))
        cfg["route"] = cfg["orbit"].toBool() ? 1 : 0;
    if (!cfg.contains("features"))
        cfg["features"] = cfg["fine"].toBool() ? 1 : 0;
    if (!cfg.contains("smartFill"))
        cfg["smartFill"] = cfg["fill"].toInt() > 0;
    if (!cfg.contains("contours"))
        cfg["contours"] = cfg["contour"].toDouble() > 0;
    if (!cfg.contains("resolution"))
        cfg["resolution"] = cfg["gsd"].toDouble() > 0 ? 4 : 0;
    if (!cfg.contains("precision"))
        cfg["precision"] = cfg["smoothing"].toDouble() > 0;
    for (auto key :
         {"computeAt", "computeDom", "computeMesh", "computeGs", "computeCloud", "computeRaster"})
        if (!cfg.contains(key))
            cfg[key] = cfg["computeMode"].toInt();
    populateTemplates();
    for (auto it = controls.begin(); it != controls.end(); ++it) {
        auto w = it.value();
        // Disabled outputs in batch settings carry zero sentinels. Don't let
        // a spinbox clamp these to its minimum on the next project open.
        QVariant v = cfg.contains(it.key()) && !cfg[it.key()].isNull() ? cfg[it.key()].toVariant()
                                                                       : w->property("init");
        if (auto num = qobject_cast<QDoubleSpinBox *>(w); num && num->minimum() > 0 && v.toDouble() <= 0)
            v = num->property("init");
        if (it.key() == "contour" && !cfg["contours"].toBool() && v.toDouble() <= .001)
            v = w->property("init");
        if (it.key() == "meshEdge" && cfg["meshMode"].toInt() != 2 && v.toDouble() <= .001)
            v = w->property("init");
        if (!cfg.contains("autoFocal") && it.key() == "autoFocal")
            v = cfg["focal"].toDouble(1) == 1;
        if (!cfg.contains("bundle") && it.key() == "bundle" && cfg["synthetic"].toBool())
            v = false;
        if (auto c = qobject_cast<QCheckBox *>(w))
            c->setChecked(v.toBool());
        if (auto c = qobject_cast<QComboBox *>(w))
            c->setCurrentIndex(v.toInt() == allGpus
                                   ? std::max(0, c->findData(allGpus))
                                   : (v.toInt() < c->count() ? std::max(0, v.toInt()) : 0));
        if (auto c = qobject_cast<QDoubleSpinBox *>(w))
            c->setValue(it.key() == "gsd" ? v.toDouble() * 100. : v.toDouble());
    }
    auto cloudMode = controls["cloudScene"];
    static_cast<QFormLayout *>(cloudMode->parentWidget()->layout())->setRowVisible(cloudMode, type == 1);
    controls["smoothing"]->setEnabled(cfg["precision"].toBool());
    controls["fill"]->setEnabled(cfg["smartFill"].toBool());
    controls["gsd"]->setEnabled(cfg["resolution"].toInt() == 4);
    posInfo->setVisible(type != 1);
    for (auto key : {"dom", "mesh", "gs", "pc", "dem", "contours", "tin"}) {
        auto box = controls[key]->parentWidget();
        sections[sectionBoxes.key(box)]->setChecked(
            static_cast<QCheckBox *>(controls[key])->isChecked());
    }
    editBar->findChild<QPushButton *>("gnssDir")->setToolTip(cfg["gnssDir"].toString("首张照片目录"));
    auto fusion = editBar->findChild<QPushButton *>("fusion");
    auto extra = cfg["fusion"].toVariant().toStringList();
    fusion->setText(extra.isEmpty() ? uiText("选择融合 LAS")
                                    : QString("融合 LAS · %1 个").arg(extra.size()));
    fusion->setToolTip(extra.join("\n"));
    for (auto n : {"outputFrame", "verticalOut", "steps", "dense", "resume", "stereo", "edgeSupport",
                   "edgePreview"})
        controls[n]->setEnabled(type == 0);
    if (type == 1)
        static_cast<QCheckBox *>(controls["dense"])->setChecked(false);
    for (auto b : editBar->findChildren<QPushButton *>())
        if (QStringList{"抽帧", "导入 POS", "导出 POS", "像控点与检查点", "相机内参"}.contains(
                b->text()))
            b->setVisible(type == 0 || (type >= 2 && b->text().endsWith("POS")));
}
void Window::store() {
    if (dir.isEmpty())
        return;
    auto data = values();
    if (data != cfg)
        data["modified"] = stamp();
    cfg = data;
    save(path(dir, "project.json"), cfg);
    updateMaterial();
}
void Window::add(QStringList files) {
    if (files.isEmpty())
        return;
    if (dir.isEmpty()) {
        create();
        if (dir.isEmpty())
            return;
    }
    int type = cfg["type"].toInt();
    QStringList list;
    QSet<QString> seen;
    for (int i = 0; i < photos->count(); ++i)
        seen.insert(photos->item(i)->data(Qt::UserRole).toString());
    for (auto f : files)
        if (QFileInfo(f).isDir()) {
            QDirIterator it(f, QDir::Files, QDirIterator::Subdirectories);
            while (it.hasNext())
                list << it.next();
        } else
            list << f;
    list.sort();
    QStringList valid = QStringList{"jpg jpeg heic heif png tif tiff", "ply las laz mgs", "tif tiff",
                                    "tif tiff jpg jpeg"}
                            .at(type)
                            .split(" ");
    int before = photos->count();
    QMap<QString, QSize> thermalSizes;
    QStringList rejected;
    QProgressDialog progress("检查热红外通道、分辨率与温度数据", "取消", 0, list.size(), this);
    progress.setWindowModality(Qt::WindowModal);
    progress.setMinimumDuration(800);
    if (type == 3) {
        int i = 0;
        for (auto file : list) {
            progress.setValue(i++);
            if (progress.wasCanceled())
                return;
            if (seen.contains(file) || !valid.contains(QFileInfo(file).suffix().toLower()))
                continue;
            try {
                thermalSizes[file] = checkThermal(file);
            } catch (const std::exception &e) {
                rejected << QString::fromUtf8(e.what());
            }
        }
        progress.setValue(list.size());
        require(!thermalSizes.isEmpty() || rejected.isEmpty(), rejected.mid(0, 4).join("\n"));
    }
    Json pos = cfg["pos"].toObject();
    for (auto name : list) {
        if (seen.contains(name) || !valid.contains(QFileInfo(name).suffix().toLower()))
            continue;

        if (type == 3 && !thermalSizes.contains(name))
            continue;
        auto item = new QListWidgetItem(QFileInfo(name).fileName(), photos);
        item->setToolTip(name);
        item->setData(Qt::UserRole, name);
        seen.insert(name);
        if (type != 1)
            if (auto llh = gps(name))
                pos[name] = arr(*llh);
    }
    require(photos->count() > before,
            type >= 2 ? "请检查 TIFF 格式、重复文件及数量限制" : "没有可添加的素材，请检查格式或重复项");
    if ((type == 3 && photos->count() > 1) ||
        (type == 2 &&
         photos->count() != (static_cast<QCheckBox *>(controls["fourBands"])->isChecked() ? 4 : 5) &&
         photos->count() > 1))
        static_cast<QCheckBox *>(controls["surveyRaster"])->setChecked(true);
    if (type == 3) {
        Json pairs = cfg["visiblePairs"].toObject();
        QMap<QString, QStringList> candidates;
        for (auto name : list) {
            QFileInfo info(name);
            if (seen.contains(name) ||
                !QStringList{"jpg", "jpeg", "png"}.contains(info.suffix().toLower()))
                continue;
            auto base = info.completeBaseName();
            base.remove(
                QRegularExpression("_(RGB|V|W|VIS)$", QRegularExpression::CaseInsensitiveOption));
            candidates[path(info.absolutePath(), base.toCaseFolded())] << name;
        }
        for (int i = 0; i < photos->count(); i++) {
            auto item = photos->item(i);
            auto name = item->data(Qt::UserRole).toString();
            QFileInfo info(name);
            auto base = info.completeBaseName();
            base.remove(
                QRegularExpression("_(R|T|IR|THERMAL)$", QRegularExpression::CaseInsensitiveOption));
            auto found = candidates.value(path(info.absolutePath(), base.toCaseFolded()));
            if (!pairs.contains(name) && found.size() == 1) {
                auto a = thermalSizes.value(name, QImageReader(name).size()),
                     b = QImageReader(found.first()).size();
                if (a.isValid() && a == b)
                    pairs[name] = found.first();
            }
            item->setToolTip(name + "\n" +
                             (pairs.contains(name)
                                  ? "可见光候选 · 请核对像素配准 " + pairs[name].toString()
                                  : "未关联同尺寸可见光"));
        }
        cfg["visiblePairs"] = pairs;
        if (!rejected.isEmpty()) {
            QMessageBox note(
                QMessageBox::Information, "热红外素材检查",
                QString("可用测温影像 %1 张，其他文件 %2 个。普通照片只用作可见光配对候选。")
                    .arg(thermalSizes.size())
                    .arg(rejected.size()),
                QMessageBox::Ok, this);
            note.setDetailedText(rejected.join("\n"));
            note.exec();
        }
    }
    cfg["pos"] = pos;
    cfg.remove("meshRoi");
    cfg.remove("roi");
    cfg.remove("water");
    store();
    hint->setText(QString("共 %1 个素材 · 双击查看").arg(photos->count()));
    map->home();
    showMap();
    if (type == 1 && before == 0 && photos->count() &&
        QFileInfo(photos->item(0)->data(Qt::UserRole).toString()).size() < 180000000)
        photos->itemDoubleClicked(photos->item(0));
}
void Window::extract() {
    auto file =
        QFileDialog::getOpenFileName(this, "视频抽帧", {}, "视频 (*.mp4 *.MP4 *.ts *.TS *.avi *.mov)");
    if (file.isEmpty())
        return;
    QProgressDialog scan("读取视频帧数", "停止", 0, 0, this);
    scan.setWindowModality(Qt::WindowModal);
    Clip video(file, [&](int n) {
        scan.setLabelText(QString("已读 %1 帧").arg(n));
        QApplication::processEvents();
        return !scan.wasCanceled();
    });
    scan.close();
    if (!video.count)
        return;
    double fps = video.fps;
    int frames = video.count;
    QDialog d(this);
    d.setWindowTitle(uiText("选取视频区间"));
    QFormLayout l(&d);
    QDoubleSpinBox a, b, step;
    for (auto w : {&a, &b, &step})
        w->setRange(0, frames / fps);
    b.setValue(frames / fps);
    step.setValue(1);
    l.addRow(uiText("开始 (s)"), &a);
    l.addRow(uiText("结束 (s)"), &b);
    QSlider begin(Qt::Horizontal), end(Qt::Horizontal);
    for (auto slider : {&begin, &end}) {
        slider->setRange(0, frames);
        auto w = slider == &begin ? &a : &b;
        slider->setValue(qRound(w->value() * fps));
        QObject::connect(slider, &QSlider::valueChanged, &d, [=](int n) {
            QSignalBlocker lock(w);
            w->setValue(n / fps);
        });
        QObject::connect(w, &QDoubleSpinBox::valueChanged, &d, [=](double t) {
            QSignalBlocker lock(slider);
            slider->setValue(qRound(t * fps));
        });
    }
    l.addRow(uiText("起点"), &begin);
    l.addRow(uiText("终点"), &end);
    l.addRow(uiText("间隔 (s)，0 自动"), &step);
    l.addRow(button("提取", [&] { d.accept(); }, "primary"));
    if (!d.exec())
        return;
    require(b.value() > a.value(), "结束时间必须大于开始时间");
    QString folder = path(dir, "image/keyframes/" + QUuid::createUuid().toString(QUuid::Id128).left(8));
    int from = qRound(a.value() * fps), to = std::min(frames, qRound(b.value() * fps));
    QProgressDialog bar("正在解码", "停止", 0, to, this);
    bar.setWindowModality(Qt::WindowModal);
    auto out = video.extract(folder, from, to, step.value(), [&](int i) {
        bar.setValue(i);
        return !bar.wasCanceled();
    });
    bar.close();
    add(out);
}
void Window::importPos(bool write) {
    store();
    auto pos = cfg["pos"].toObject(), angles = cfg["angles"].toObject();
    auto name = write ? QFileDialog::getSaveFileName(this, "导出 WGS84 POS", "pos.csv")
                      : QFileDialog::getOpenFileName(this, uiText("导入 POS"), {},
                                                     "坐标 (*.csv *.txt *.tsv *.pos);;所有文件 (*)");
    if (name.isEmpty())
        return;
    int count = 0;
    if (write) {
        QSaveFile out(name);
        require(out.open(QFile::WriteOnly), "文件打开失败");
        QTextStream t(&out);
        t.setRealNumberPrecision(15);
        t << "file,longitude,latitude,altitude,"
          << (cfg["angleMode"].toInt() == 2 ? "omega,phi,kappa" : "yaw,pitch,roll") << "\n";
        for (auto v : cfg["photos"].toArray()) {
            auto f = v.toString();
            if (!pos.contains(f))
                continue;
            t << csvText(QFileInfo(f).fileName());
            for (auto a : pos[f].toArray())
                t << ',' << a.toDouble();
            if (angles.contains(f)) {
                for (auto a : angles[f].toArray())
                    t << ',' << a.toDouble();
            } else
                t << ",,,";
            t << "\n";
            ++count;
        }
        require(count, "未找到可导出的 POS");
        t.flush();
        require(t.status() == QTextStream::Ok && out.commit(), "导出失败");
    } else {
        QFile file(name);
        require(file.open(QFile::ReadOnly), "文件打开失败");
        QDialog d(this);
        d.setWindowTitle(uiText("POS 字段与坐标系"));
        QFormLayout form(&d);
        QPlainTextEdit sample;
        sample.setReadOnly(true);
        sample.setPlainText(QString::fromUtf8(file.peek(1800)));
        sample.setMaximumHeight(113);
        sample.setMinimumWidth(510);
        form.addRow(&sample);
        auto sep = choices({"逗号 CSV", "制表符", "分号", "连续空格"});
        auto first = sample.toPlainText().section('\n', 0, 0);
        sep->setCurrentIndex(first.contains(',')    ? 0
                             : first.contains('\t') ? 1
                             : first.contains(';')  ? 2
                                                    : 3);
        QSpinBox skip, code;
        skip.setRange(0, 100000);
        skip.setValue(first.contains(QRegularExpression("longitude|文件|经度|easting",
                                                        QRegularExpression::CaseInsensitiveOption)));
        code.setRange(1, 999999);
        code.setValue(4326);
        form.addRow(uiText("分隔符"), sep);
        form.addRow(uiText("跳过行数"), &skip);
        QString definition;
        form.addRow(uiText("水平 EPSG"),
                    row({&code,
                         button("从 PRJ 导入",
                                [&] {
                                    auto path = QFileDialog::getOpenFileName(
                                        &d, "POS 坐标定义", {}, "PRJ / WKT (*.prj *.PRJ *.wkt *.WKT)");
                                    if (path.isEmpty())
                                        return;
                                    QFile file(path);
                                    require(file.open(QIODevice::ReadOnly) && file.size() <= 1048576,
                                            "无法读取 PRJ");
                                    auto wkt = QString::fromUtf8(file.readAll()).trimmed();
                                    require(!wkt.isEmpty(), "坐标定义为空");
                                    posFromReference({}, 0, wkt, 0);
                                    definition = wkt;
                                    code.setEnabled(false);
                                    code.setToolTip(path);
                                    code.setPrefix("PRJ · 忽略 ");
                                }),
                         button("使用 EPSG", [&] {
                             definition.clear();
                             code.setEnabled(true);
                             code.setToolTip({});
                             code.setPrefix({});
                         })}));
        QSpinBox zCode;
        zCode.setRange(0, 999999);
        zCode.setSpecialValueText("沿用输入高度");
        form.addRow(uiText("垂直 EPSG"), &zCode);
        auto vertical = choices({"保留输入高度", "椭球高 → 正高（减 N）", "正高 → 椭球高（加 N）"});
        form.addRow(uiText("高程换算"), vertical);
        connect(&zCode, &QSpinBox::valueChanged, &d, [&](int z) {
            if (z)
                vertical->setCurrentIndex(0);
            vertical->setEnabled(!z);
        });
        QLineEdit grid;
        grid.setPlaceholderText("第一波段为大地水准面起伏 N，单位 m");
        form.addRow(uiText("大地水准面"), row({&grid, button("选择", [&] {
                                                   auto f = QFileDialog::getOpenFileName(
                                                       &d, "大地水准面起伏网格", {},
                                                       "高程网格 (*.tif *.tiff *.gtx);;所有文件 (*)");
                                                   if (!f.isEmpty())
                                                       grid.setText(f);
                                               })}));
        auto mode = choices({"无", "Yaw / Pitch / Roll", "Omega / Phi / Kappa"});
        form.addRow(uiText("姿态角"), mode);
        QSpinBox col[7];
        QStringList labels{"文件名", "经度 / X", "纬度 / Y", "高程 (m)", "偏航角", "俯仰角", "横滚角"};
        for (int i = 0; i < 7; i++) {
            col[i].setRange(i < 4 ? 1 : 0, 2048);
            if (i > 3)
                col[i].setSpecialValueText("不导入");
            col[i].setValue(i < 4 ? i + 1 : 0);
            form.addRow(labels[i] + " · 列", col + i);
        }
        auto showAngles = [&] {
            for (int i = 4; i < 7; i++) {
                labels[i] =
                    (mode->currentIndex() == 2 ? QStringList{"Omega", "Phi", "Kappa"}
                                               : QStringList{"偏航角", "俯仰角", "横滚角"})[i - 4];
                static_cast<QLabel *>(form.labelForField(col + i))->setText(labels[i] + " · 列");
                form.setRowVisible(col + i, mode->currentIndex() != 0);
                col[i].setValue(mode->currentIndex() ? i + 1 : 0);
            }
        };
        connect(mode, &QComboBox::currentIndexChanged, &d, showAngles);
        showAngles();
        form.addRow(label("相机姿态以度为单位。偏航自投影北顺时针，俯仰向下为负。OPK 采用相片到地面 Rx "
                          "Ry Rz。\n可在 POS 联合平差中指定姿态标准差，默认不约束。"));
        form.addRow(button(
            "核对并导入",
            [&] {
                Json next = pos, attitudes = angles;
                int n = 0;
                Json imported;
                QMap<QString, QString> byName;
                QSet<QString> used;
                for (auto file : cfg["photos"].toArray()) {
                    QString f = file.toString(), base = QFileInfo(f).fileName().toCaseFolded();
                    byName[base] = byName.contains(base) ? QString() : f;
                }
                bool rotation = mode->currentIndex() != 0;
                QSet<int> columns;
                for (int i = 0; i < (rotation ? 7 : 4); i++) {
                    require(col[i].value() && !columns.contains(col[i].value()),
                            "请指定不重复的列，姿态需同时指定三列");
                    columns.insert(col[i].value());
                }
                file.seek(0);
                QTextStream t(&file);
                int line = 0;
                while (!t.atEnd()) {
                    auto text = t.readLine().trimmed();
                    if (++line <= skip.value() || text.isEmpty())
                        continue;
                    QStringList row;
                    QString cell;
                    bool quoted = false;
                    if (sep->currentIndex() == 3)
                        row = text.simplified().split(" ");
                    else {
                        for (int i = 0; i < text.size(); i++) {
                            auto c = text[i];
                            if (c == '"') {
                                if (quoted && i + 1 < text.size() && text[i + 1] == '"') {
                                    cell += '"';
                                    i++;
                                } else
                                    quoted = !quoted;
                            } else if (!quoted && c == QString(",\t;")[sep->currentIndex()]) {
                                row << cell.trimmed();
                                cell.clear();
                            } else
                                cell += c;
                        }
                        row << cell.trimmed();
                    }
                    auto key = QFileInfo(row.value(col[0].value() - 1).replace('\\', '/'))
                                   .fileName()
                                   .toCaseFolded();
                    if (!byName.contains(key))
                        continue;
                    auto src = byName[key];
                    require(!src.isEmpty() && !used.contains(key),
                            QString("第 %1 行重名或重复记录 %2").arg(line).arg(key));
                    used.insert(key);
                    auto number = [&](int k) {
                        bool ok;
                        double v = row.value(col[k].value() - 1).toDouble(&ok);
                        require(ok && std::isfinite(v),
                                QString("第 %1 行 %2 数值无效").arg(line).arg(labels[k]));
                        return v;
                    };
                    V p(number(1), number(2), number(3));
                    imported[src] = arr(p);
                    if (rotation)
                        attitudes[src] = Array{number(4), number(5), number(6)};
                    else
                        attitudes.remove(src);
                    n++;
                }
                require(n > 0, "没有匹配到 POS 记录，请核对文件名和列号");
                imported = posFromReference(imported, code.value(), definition, zCode.value());
                if (vertical->currentIndex()) {
                    require(!grid.text().isEmpty(), "请先选择高程网格");
                    imported =
                        geoidCorrection(imported, grid.text(), vertical->currentIndex() == 1 ? -1 : 1);
                }
                for (auto i = imported.begin(); i != imported.end(); ++i)
                    next[i.key()] = i.value();
                if (rotation && cfg["angleMode"].toInt(1) != mode->currentIndex())
                    for (auto f : angles.keys())
                        require(imported.contains(f), "切换姿态角定义时须同时导入已有姿态的全部影像");
                if (rotation)
                    cfg["angleMode"] = mode->currentIndex();
                count = n;
                cfg["posInputReference"] = Json{{"epsg", definition.isEmpty() ? code.value() : 0},
                                                {"wkt", definition},
                                                {"vertical", zCode.value()}};
                pos = next;
                angles = attitudes;
                d.accept();
            },
            "primary"));
        if (!d.exec())
            return;
        cfg["pos"] = pos;
        cfg["angles"] = angles;
        cfg.remove("meshRoi");
        cfg.remove("roi");
        cfg.remove("water");
        store();
    }
    hint->setText(QString("已处理 %1 条拍摄位置").arg(count));
}
bool Window::prefs(Json proposal) {
    QSettings s;
    QDialog d(this);
    d.setWindowTitle(proposal.empty() ? uiText("偏好设置") : "核对节点设置 · 保存后应用到本机");
    QFormLayout form(&d);
    QSpinBox workers;
    workers.setRange(1, std::clamp(QThread::idealThreadCount(), 1, 64));
    workers.setValue(proposal.value("workers").toInt(s.value("workers", 6).toInt()));
    QCheckBox confirm(uiText("开始重建前核对参数")), fahrenheit(uiText("测温显示华氏度"));
    confirm.setChecked(s.value("check", true).toBool());
    fahrenheit.setChecked(s.value("fahrenheit", false).toBool());
    form.addRow(label("基础设置", "title"));
    QCheckBox offline(uiText("禁用联网底图，仅使用本地地图"));
    offline.setChecked(s.value("offline").toBool());
    auto source = choices(map->sources());
    source->setCurrentIndex(map->currentSource());
    source->setDisabled(offline.isChecked());
    connect(&offline, &QCheckBox::toggled, source, &QComboBox::setDisabled);
    auto region = choices(uiItems({"跟随系统地区", "中国大陆", "海外"}));
    region->setCurrentIndex(std::clamp(s.value("mapRegion", 0).toInt(), 0, 2));
    form.addRow(uiText("地图地区"), region);
    auto explainRegion = [&] {
        source->setItemText(10, uiText("按地区选择影像底图") + " · " +
                                    source->itemText(regionalMap(region->currentIndex())));
    };
    connect(region, &QComboBox::currentIndexChanged, &d, explainRegion);
    explainRegion();
    form.addRow(uiText("地图源"), source);
    form.addRow(
        label("中国大陆可选天地图，海外可选 Google Maps。在线底图密钥仅在本次会话使用。", "fine"));
    form.addRow(&offline);
    form.addRow(&fahrenheit);
    QCheckBox feet(uiText("距离、面积及体积换算为英尺制"));
    feet.setChecked(s.value("feet").toBool());
    form.addRow(&feet);
    auto area = choices(uiItems({"随长度单位", "平方米", "平方公里", "亩", "公顷"}));
    area->setCurrentIndex(s.value("areaUnit", 0).toInt());
    form.addRow(uiText("面积单位"), area);
    auto language = choices(uiLanguages());
    language->setCurrentIndex(std::clamp(s.value("uiLanguage", 0).toInt(), 0, 8));
    form.addRow(uiText("语言") + " / Language", row({language, label("重启后生效", "fine")}));
    form.addRow(label("重建设置", "title"));
    form.addRow(&confirm);
    form.addRow(label("设备管理", "title"));
    form.addRow(uiText("设备"),
                label(QSysInfo::prettyProductName() + " · " + QSysInfo::currentCpuArchitecture()));
    for (auto &gpu : hardware().cards)
        form.addRow(uiText("显卡"),
                    label(QString("%1 · %2 MiB").arg(deviceLabel(gpu.id + 2)).arg(gpu.memoryMiB)));
    if (hardware().cards.empty())
        form.addRow(uiText("CUDA"), label(QString::fromStdString(hardware().error)));
    auto mode = choices(uiItems({"标准", "高性能", "自定义"}));
    mode->setCurrentIndex(proposal.contains("workers") ? 2 : s.value("performance", 2).toInt());
    auto configure = [&] {
        int i = mode->currentIndex();
        workers.setEnabled(i == 2);
        if (i != 2)
            workers.setValue(i ? std::min(64, workers.maximum()) : std::min(6, workers.maximum()));
    };
    connect(mode, &QComboBox::currentIndexChanged, &d, configure);
    configure();
    form.addRow(uiText("性能模式"), mode);
    const auto launchDir =
        QStandardPaths::writableLocation(QStandardPaths::ConfigLocation) + "/autostart";
    const auto launchFile = path(launchDir, "mapping-gs.desktop");
    QCheckBox autoStart(uiText("桌面登录后启动 Mapping GS"));
    autoStart.setChecked(proposal["autoStart"].toBool(QFileInfo::exists(launchFile)));
    form.addRow(&autoStart);
    auto power = choices(uiItems({"保留当前系统设置", "节能", "平衡", "性能"}));
    power->setEnabled(!QStandardPaths::findExecutable("powerprofilesctl").isEmpty());
    form.addRow(uiText("本机电源"), power);
    form.addRow(uiText("CPU 线程"), &workers);
    QString cache = s.value("cacheDirectory").toString();
    QLineEdit location(proposal["cache"].toString(cache));
    location.setReadOnly(true);
    location.setPlaceholderText(uiText("各项目 .temp"));
    form.addRow(uiText("本机缓存"),
                row({&location,
                     button("选择",
                            [&] {
                                auto folder = QFileDialog::getExistingDirectory(&d, "空三与高斯缓存");
                                if (!folder.isEmpty())
                                    location.setText(folder);
                            }),
                     button("默认", [&] { location.clear(); })}));
    form.addRow(uiText("任务库"), label(workspace));
    form.addRow(
        button("打开任务库文件夹", [&] { QDesktopServices::openUrl(QUrl::fromLocalFile(workspace)); }));
    form.addRow(button("保存", [&] { d.accept(); }, "primary"));
    if (d.exec()) {
        if (!location.text().isEmpty() && location.text() != cache)
            require(QDir::isAbsolutePath(location.text()) && QFileInfo(location.text()).isDir() &&
                        QFileInfo(location.text()).isWritable() && !QDir(location.text()).isRoot(),
                    "请指定本机可写的缓存目录");
        if (autoStart.isChecked() != QFileInfo::exists(launchFile)) {
            require(QDir().mkpath(launchDir) && !QFileInfo(launchFile).isSymLink(),
                    "请检查自动启动目录");
            if (autoStart.isChecked()) {
                QSaveFile f(launchFile);
                auto executable = QCoreApplication::applicationFilePath();
                require(!executable.contains(QRegularExpression(R"bad(["$%\x60\n\r\\])bad")),
                        "安装路径含不支持的字符");
                auto entry = QString("[Desktop Entry]\nType=Application\nName=Mapping "
                                     "GS\nExec=\"%1\"\nTerminal=false\nX-MappingGS=true\n")
                                 .arg(executable)
                                 .toUtf8();
                require(f.open(QFile::WriteOnly) && f.write(entry) == entry.size() && f.commit(),
                        "设置自动启动失败");
            } else {
                QFile f(launchFile);
                require(f.open(QFile::ReadOnly) && f.readAll().contains("X-MappingGS=true"),
                        "此启动项不由 Mapping GS 管理");
                f.close();
                require(f.remove(), "取消自动启动失败");
            }
        }
        if (power->currentIndex()) {
            QProcess p;
            p.start("powerprofilesctl", {"set", QStringList{"", "power-saver", "balanced",
                                                            "performance"}[power->currentIndex()]});
            require(p.waitForFinished(8000) && p.exitStatus() == QProcess::NormalExit &&
                        p.exitCode() == 0,
                    "当前设备不支持此模式或系统拒绝修改电源设置");
        }
        s.setValue("uiLanguage", language->currentIndex());
        s.setValue("performance", mode->currentIndex());
        s.setValue("mapRegion", region->currentIndex());
        s.setValue("offline", offline.isChecked());
        if (offline.isChecked())
            map->offline();
        else
            map->selectSource(source->currentIndex());
        s.setValue("cacheDirectory", location.text());
        s.setValue("workers", workers.value());
        s.setValue("check", confirm.isChecked());
        s.setValue("fahrenheit", fahrenheit.isChecked());
        s.setValue("feet", feet.isChecked());
        s.setValue("areaUnit", area->currentIndex());
        view->update();
        return true;
    }
    return false;
}
} // namespace mg
