#include "canvas.h"
namespace mg {
// Keep the payload inventory separate from the validated cloud list. A flight
// can be added before its LAS files exist and revisited after post-processing.
void Window::laserDirectories(QAction *remove) {
    QDialog d(this);
    d.setWindowTitle(remove ? "编辑负载数据文件夹" : "添加素材 · 负载数据文件夹");
    d.resize(800, 510);
    QVBoxLayout layout(&d);
    QTreeWidget list;
    list.setHeaderLabels({"目录", "点云", "激光原始数据", "轨迹 / 惯导", "照片"});
    list.setRootIsDecorated(false);
    list.header()->setSectionResizeMode(0, QHeaderView::Stretch);
    list.setSelectionMode(QAbstractItemView::ExtendedSelection);
    list.setSelectionBehavior(QAbstractItemView::SelectRows);
    QMap<QString, QSet<QString>> clouds;
    QMap<QString, QStringList> pictures;
    QCheckBox fuse(uiText("添加可见光照片"));
    if (!remove) {
        fuse.setToolTip("添加选中目录内的 JPG、JPEG、HEIC 或 HEIF，用于与 LAS / LAZ 融合训练。");
        layout.addWidget(&fuse);
    }
    QSet<QString> seen;
    QMap<QString, Json> inventory;
    for (auto v : cfg["laserFolders"].toArray()) {
        auto entry = v.toObject();
        if (!entry["folder"].toString().isEmpty())
            inventory.insert(entry["folder"].toString(), entry);
    }
    QMap<QString, std::array<int, 3>> sources;
    auto note = label("支持多选目录。LAS / LAZ / PLY / MGS "
                      "可直接加载。原始负载可先入库，重建前请追加同航次的解算点云。",
                      "fine");
    note->setWordWrap(true);
    layout.addWidget(note);
    layout.addWidget(&list);
    auto insert = [&](QString file, bool known) {
        QFileInfo f(file);
        QString dir = f.absolutePath(), ext = f.suffix().toLower();
        if (seen.contains(file))
            return;
        seen.insert(file);
        if (known || QStringList{"las", "laz", "ply", "mgs"}.contains(ext))
            clouds[dir].insert(file);
        else if (ext == "ldr" || ext == "ldr2" || ext == "ldrt")
            ++sources[dir][0];
        else if (QStringList{"imu", "clc", "cli", "cmi", "mrk", "rtk", "rtb", "rtcm", "obs", "nav",
                             "rtl", "rts", "rta"}
                     .contains(ext))
            ++sources[dir][1];
        else if (QStringList{"jpg", "jpeg", "heic", "heif"}.contains(ext)) {
            ++sources[dir][2];
            pictures[dir] << file;
        }
    };
    auto update = [&] {
        list.clear();
        QSet<QString> dirs;
        for (auto &dir : clouds.keys())
            dirs.insert(dir);
        for (auto &dir : sources.keys())
            if (sources[dir][0])
                dirs.insert(dir);
        QStringList names = dirs.values();
        names.sort();
        for (auto dir : names) {
            auto n = sources.value(dir);
            auto item = new QTreeWidgetItem(&list, {dir, QString::number(clouds[dir].size()),
                                                    QString::number(n[0]), QString::number(n[1]),
                                                    QString::number(n[2])});
            item->setToolTip(0, dir);
            if (clouds[dir].isEmpty()) {
                item->setText(1, "待解算");
                item->setToolTip(1, "保留负载目录，添加对应的 LAS / LAZ 后可重建");
            }
            if (!QDir(dir).exists())
                item->setText(0, dir + "（目录不可用）");
            item->setData(0, Qt::UserRole, dir);
            if (!remove)
                item->setSelected(true);
        }
    };
    auto browse = [&] {
        QDialog picker(&d);
        picker.setWindowTitle("选择一个或多个文件夹 · Ctrl / Shift 多选");
        QVBoxLayout column(&picker);
        QFileSystemModel tree;
        tree.setFilter(QDir::Dirs | QDir::NoDotAndDotDot | QDir::Drives);
        QTreeView folders;
        folders.setModel(&tree);
        folders.setRootIndex(tree.setRootPath(QDir::rootPath()));
        folders.setSelectionMode(QAbstractItemView::ExtendedSelection);
        for (int i = 1; i < tree.columnCount(); ++i)
            folders.hideColumn(i);
        folders.setCurrentIndex(tree.index(QDir::homePath()));
        folders.expand(tree.index(QDir::homePath()));
        column.addWidget(&folders);
        column.addWidget(button("添加所选文件夹", [&] { picker.accept(); }, "primary"));
        picker.resize(600, 550);
        if (!picker.exec())
            return;
        for (auto index : folders.selectionModel()->selectedRows()) {
            auto dir = tree.filePath(index);
            if (QDir(dir).isRoot())
                continue;
            QDirIterator it(dir, QDir::Files | QDir::NoSymLinks, QDirIterator::Subdirectories);
            while (it.hasNext())
                insert(it.next(), false);
        }
        update();
        if (!list.topLevelItemCount())
            note->setText("目录内未找到负载数据或解算点云，请重新选择。");
    };
    if (remove) {
        for (auto it = inventory.cbegin(); it != inventory.cend(); ++it) {
            auto o = it.value();
            sources[it.key()] = {o["lidar"].toInt(), o["navigation"].toInt(), o["images"].toInt()};
        }
        for (int i = 0; i < photos->count(); ++i)
            insert(photos->item(i)->data(Qt::UserRole).toString(), true);
        note->setText("按目录选择，移除操作只更新项目清单，原始文件仍保存在磁盘。");
        update();
    } else
        layout.addWidget(button("＋  选择文件夹", browse));
    layout.addLayout(row({button("全选", [&] { list.selectAll(); }), button("取消", [&] { d.reject(); }),
                          button(
                              remove ? "移除所选目录" : "添加素材",
                              [&] {
                                  if (!list.selectedItems().empty())
                                      d.accept();
                              },
                              "primary")}));
    if (!d.exec())
        return;
    QSet<QString> files;
    auto photosToFuse = cfg["fusion"].toVariant().toStringList();
    for (auto item : list.selectedItems()) {
        auto folder = item->data(0, Qt::UserRole).toString();
        files.unite(clouds.value(folder));
        if (remove) {
            photosToFuse.removeIf(
                [&](const QString &f) { return QFileInfo(f).absolutePath() == folder; });
        } else if (fuse.isChecked())
            photosToFuse.append(pictures.value(folder));
        auto counts = sources.value(folder);
        if (remove)
            inventory.remove(folder);
        else if (counts[0])
            inventory[folder] = {{"folder", folder},
                                 {"lidar", counts[0]},
                                 {"navigation", counts[1]},
                                 {"images", counts[2]},
                                 {"scanned", stamp()}};
    }
    if (remove &&
        QMessageBox::question(this, "移除素材",
                              QString("从项目移除 %1 个目录及其中的 %2 个点云引用？原始文件会保留。")
                                  .arg(list.selectedItems().size())
                                  .arg(files.size())) != QMessageBox::Yes)
        return;
    Array saved;
    for (auto it = inventory.cbegin(); it != inventory.cend(); ++it)
        saved.append(it.value());
    if (!remove) {
        for (int i = 0; i < photos->count(); ++i)
            files.remove(photos->item(i)->data(Qt::UserRole).toString());
        if (!files.empty())
            add(files.values());
    }
    cfg["laserFolders"] = saved;
    if (remove || fuse.isChecked()) {
        photosToFuse.removeDuplicates();
        photosToFuse.sort(Qt::CaseInsensitive);
        cfg["fusion"] = Array::fromStringList(photosToFuse);
        updateActions();
    }
    cfg["modified"] = stamp();
    store();
    if (!remove || files.empty())
        return;
    photos->clearSelection();
    for (int i = 0; i < photos->count(); ++i) {
        auto item = photos->item(i);
        item->setSelected(files.contains(item->data(Qt::UserRole).toString()));
    }
    remove->trigger();
}
void Window::region(QAction *remove) {
    store();
    QDialog d(this);
    d.setWindowTitle(uiText("素材范围与拍摄位置"));
    d.resize(1050, 720);
    QVBoxLayout root(&d);
    QHBoxLayout body;
    QComboBox folders;
    folders.addItem("全部目录");
    QListWidget list;
    list.setMaximumWidth(305);
    list.setSelectionMode(QAbstractItemView::ExtendedSelection);
    Canvas map;
    QPolygonF pins, bound;
    QList<int> indices;
    int drag = -1;
    auto pos = cfg["pos"].toObject();
    double cosLat = 1;
    auto project = [&](QPointF ll) { return QPointF(ll.x() * cosLat, ll.y()); };
    for (int i = 0; i < photos->count(); i++) {
        auto file = photos->item(i)->data(Qt::UserRole).toString();
        QFileInfo info(file);
        auto dir = info.absolutePath();
        if (folders.findData(dir) == -1) {
            folders.addItem(info.dir().dirName(), dir);
            folders.setItemData(folders.count() - 1, dir, Qt::ToolTipRole);
        }
        auto it = new QListWidgetItem(info.fileName(), &list);
        it->setToolTip(file);
        it->setData(Qt::UserRole, dir);
        if (pos.contains(file)) {
            auto v = vec(pos[file]);
            if (pins.empty())
                cosLat = std::max(.01, std::cos(v[1] * CV_PI / 180));
            pins << project({v[0], v[1]});
            indices << i;
        } else
            it->setText(it->text() + " · 无 POS");
    }
    connect(&list, &QListWidget::itemDoubleClicked, &d, [&](QListWidgetItem *item) {
        auto index = list.row(item);
        d.accept();
        emit photos->itemDoubleClicked(photos->item(index));
    });
    for (auto item : photos->selectedItems())
        list.item(photos->row(item))->setSelected(true);
    root.addWidget(&folders);
    body.addWidget(&list);
    body.addWidget(&map, 1);
    root.addLayout(&body, 1);
    auto count = label("");
    root.addWidget(count);
    auto updateSelection = [&] {
        count->setText(
            QString(
                "%1 个拍摄点  ·  已选 %2 / %3  ·  左键画边界或拖动顶点，右键删点，中键平移，滚轮缩放")
                .arg(pins.size())
                .arg(list.selectedItems().size())
                .arg(list.count()));
        map.update();
    };
    connect(&folders, &QComboBox::currentIndexChanged, &d, [&](int k) {
        list.clearSelection();
        for (int i = 0; i < list.count(); i++)
            list.item(i)->setHidden(k && list.item(i)->data(Qt::UserRole) != folders.currentData());
        updateSelection();
    });
    connect(&list, &QListWidget::itemSelectionChanged, &d, updateSelection);
    map.draw = [&](QPainter &p) {
        map.polygon(p, bound, "#46e0ae");
        p.setPen(QColor("#10202c"));
        for (int i = 0; i < pins.size(); ++i) {
            auto item = list.item(indices[i]);
            if (item->isHidden())
                continue;
            bool selected = item->isSelected();
            p.setBrush(selected ? QColor("#ffad42") : QColor("#58aeff"));
            auto q = map.xy(pins[i]);
            int r = selected ? 7 : 4;
            p.drawEllipse(q, r, r);
            if (selected) {
                p.save();
                p.setPen(Qt::white);
                p.drawText(q + QPointF(9, -6), item->text());
                p.restore();
            }
        }
    };
    map.press = [&](QPointF p, Qt::MouseButton b, auto) {
        drag = map.nearest(bound, p);
        if (b == Qt::RightButton) {
            if (drag >= 0)
                bound.removeAt(drag);
            drag = -1;
            return;
        }
        if (drag < 0) {
            int idx = map.nearest(pins, p, 6);
            if (idx >= 0 && !list.item(indices[idx])->isHidden()) {
                list.setCurrentRow(indices[idx]);
                return;
            }
            bound << p;
            drag = bound.size() - 1;
        }
    };
    map.move = [&](QPointF p) {
        if (drag >= 0)
            bound[drag] = p;
    };
    map.release = [&] { drag = -1; };
    auto fit = [&] { map.fit(QPolygonF(pins + bound).boundingRect()); };
    auto select = [&](bool inside) {
        require(bound.size() >= 3, "先画多边形或载入 KML");
        {
            QSignalBlocker lock(&list);
            list.clearSelection();
            for (int i = 0; i < pins.size(); ++i) {
                auto item = list.item(indices[i]);
                if (!item->isHidden() && inside == bound.containsPoint(pins[i], Qt::OddEvenFill))
                    item->setSelected(true);
            }
        }
        updateSelection();
    };
    auto apply = [&](bool del) {
        if (list.selectedItems().isEmpty())
            return;
        if (del &&
            QMessageBox::question(
                &d, "移除素材",
                QString("从项目中移除 %1 项？磁盘原文件将保留。").arg(list.selectedItems().size())) !=
                QMessageBox::Yes)
            return;
        photos->clearSelection();
        for (auto i : list.selectedItems())
            photos->item(list.row(i))->setSelected(true);
        d.accept();
        if (del && remove)
            remove->trigger();
    };
    root.addLayout(
        row({button("载入 KML",
                    [&] {
                        auto file =
                            QFileDialog::getOpenFileName(&d, "首个多边形外环", {}, "KML (*.kml *.KML)");
                        if (file.isEmpty())
                            return;
                        auto poly = kmlBoundary(file);
                        bound.clear();
                        for (auto p : poly)
                            bound << project(p);
                        fit();
                    }),
             button("清空边界",
                    [&] {
                        bound.clear();
                        map.update();
                    }),
             button("全图", fit), button("选中内部", [&] { select(true); }),
             button("选中外部", [&] { select(false); }), button("移除所选", [&] { apply(true); }),
             button("同步选择", [&] { apply(false); }, "primary")}));
    auto allVisible = [&] {
        {
            QSignalBlocker hold(&list);
            list.clearSelection();
            list.selectAll();
        }
        updateSelection();
    };
    auto byFolder = button("移除当前文件夹", [&] {
        require(folders.currentIndex() > 0, "请先从上方列表选择一个目录");
        allVisible();
        apply(true);
    });
    root.addWidget(byFolder);
    auto selectAll = new QShortcut(QKeySequence::SelectAll, &d);
    connect(selectAll, &QShortcut::activated, &d, allVisible);
    auto del = new QShortcut(QKeySequence::Delete, &d);
    connect(del, &QShortcut::activated, &d, [&] { apply(true); });
    updateSelection();
    QTimer::singleShot(0, &d, fit);
    d.exec();
}
void Window::intrinsics() {
    store();
    QDialog d(this);
    d.setWindowTitle(uiText("相机内参 · 归一化针孔模型"));
    QVBoxLayout root(&d);
    QTableWidget table(0, 11);
    table.setHorizontalHeaderLabels({"相机", "张数", "等效 mm", "焦距 / 长边", "主点 X / 宽",
                                     "主点 Y / 高", "k1", "k2", "p1", "p2", "k3"});
    QMap<QString, int> counts;
    QMap<QString, double> focal;
    for (auto v : cfg["photos"].toArray()) {
        auto e = cameraExif(v.toString());
        auto id = e["model"].toString("未识别相机");
        ++counts[id];
        focal[id] = e["eq35"].toDouble();
    }
    require(!counts.isEmpty(), "请先添加照片");
    auto read = [&](Json lenses) {
        table.setRowCount(0);
        for (auto k : counts.keys()) {
            int r = table.rowCount();
            table.insertRow(r);
            QStringList cells{k, QString::number(counts[k]), QString::number(focal[k])};
            V v = lenses.contains(k)
                      ? vec(lenses[k])
                      : V(focal[k] > 0 && cfg["autoFocal"].toBool() ? focal[k] / 36.
                                                                    : cfg["focal"].toDouble(1),
                          .5, .5);
            for (double n : v.val)
                cells << QString::number(n, 'g', 12);
            auto params = lenses[k].toArray();
            require(params.isEmpty() || params.size() == 3 || params.size() == 8,
                    "内参表每行应有三个或八个数值");
            for (int j = 0; j < 5; ++j)
                cells << QString::number(params.size() == 8 ? params.at(j + 3).toDouble(NAN) : 0., 'g',
                                         12);
            for (int j = 0; j < 11; j++) {
                auto item = new QTableWidgetItem(cells[j]);
                if (j < 3)
                    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
                table.setItem(r, j, item);
            }
        }
    };
    auto fields = [&] {
        Json out;
        for (int r = 0; r < table.rowCount(); ++r) {
            V v;
            for (int k = 0; k < 3; ++k) {
                bool ok;
                v[k] = table.item(r, 3 + k)->text().toDouble(&ok);
                require(ok && v[k] > 0 && v[k] < (k ? 1 : 20), "相机参数超出范围");
            }
            Array fields = arr(v);
            bool calibrated = false;
            for (int j = 6; j < 11; ++j) {
                bool ok;
                auto x = table.item(r, j)->text().toDouble(&ok);
                require(ok && std::abs(x) < (j == 8 || j == 9 ? .2 : 3.), "镜头畸变系数超限");
                fields.append(x);
                calibrated |= x != 0.;
            }
            out[table.item(r, 0)->text()] = calibrated ? fields : arr(v);
        }
        return out;
    };
    read(cfg["lenses"].toObject());
    root.addWidget(&table);
    root.addWidget(label("畸变系数按 OpenCV 的 k1、k2、p1、p2、k3 "
                         "顺序填写。已校正原片请保留全零。固定焦距需关闭优化焦距。"));
    root.addLayout(row({button("导入 JSON",
                               [&] {
                                   auto f =
                                       QFileDialog::getOpenFileName(&d, "相机参数", {}, "JSON (*.json)");
                                   if (f.isEmpty())
                                       return;
                                   auto data = load(f);
                                   require(!data.isEmpty(), "文件无效");
                                   read(data);
                               }),
                        button("导出 JSON",
                               [&] {
                                   auto f = QFileDialog::getSaveFileName(&d, "相机参数", "camera.json");
                                   if (!f.isEmpty())
                                       save(f, fields());
                               }),
                        button("恢复自动",
                               [&] {
                                   cfg.remove("lenses");
                                   store();
                                   d.accept();
                               }),
                        button(
                            "应用内参",
                            [&] {
                                cfg["lenses"] = fields();
                                store();
                                d.accept();
                            },
                            "primary")}));
    d.resize(1100, 390);
    d.exec();
}
void Window::modelOrigin() {
    QDialog d(this);
    QFormLayout form(&d);
    d.setWindowTitle(uiText("模型原点 · 输出投影坐标"));
    QDoubleSpinBox boxes[3];
    V v = cfg.contains("origin") ? vec(cfg["origin"]) : view->scene.origin;
    for (int i = 0; i < 3; i++) {
        boxes[i].setRange(-1e8, 1e8);
        boxes[i].setDecimals(4);
        boxes[i].setValue(v[i]);
        form.addRow(QString("XYZ").mid(i, 1), boxes + i);
    }
    auto finish = [&] {
        cfg.remove("meshRoi");
        cfg.remove("roi");
        cfg.remove("water");
        store();
        d.accept();
    };
    form.addRow(label("改变原点时会重置当前 ROI 和水面范围。"));
    form.addRow(row({button("自动",
                            [&] {
                                cfg.remove("origin");
                                finish();
                            }),
                     button(
                         "应用",
                         [&] {
                             cfg["origin"] = Array{boxes[0].value(), boxes[1].value(), boxes[2].value()};
                             finish();
                         },
                         "primary")}));
    d.exec();
}

void Window::conversion() {
    QDialog d(this);
    d.setWindowTitle(uiText("三维相似变换 · 同名点"));
    d.resize(880, 650);
    QVBoxLayout body(&d);
    QPlainTextEdit pairs, output;
    pairs.setPlaceholderText("每行输入源 X Y Z 与目标 X Y Z，可用逗号、空格或 Tab "
                             "分隔。\n至少三对不共线同名点。若只转换坐标，每行输入源 X Y Z。");
    output.setReadOnly(true);
    QCheckBox geo(uiText("源坐标为经、纬、高"));
    QSpinBox code;
    code.setRange(1, 999999);
    code.setValue(std::max(1, values()["epsg"].toInt()));
    body.addLayout(row({&geo, label("先投影至米制 EPSG"), &code, button("导入同名点", [&] {
                            auto file = QFileDialog::getOpenFileName(&d, "同名点", {},
                                                                     "文本 (*.txt *.csv *.tsv)");
                            if (file.isEmpty())
                                return;
                            QFile f(file);
                            require(f.open(QFile::ReadOnly) && f.size() < 8000000, "无法读取同名点");
                            pairs.setPlainText(QString::fromUtf8(f.readAll()));
                        })}));
    body.addWidget(&pairs);
    body.addWidget(&output);
    Similarity t;
    bool ready = false;
    auto show = [&](bool fitNow) {
        vector<V> src, dst;
        for (auto line : pairs.toPlainText().split('\n')) {
            line = line.trimmed();
            if (line.isEmpty() || line.startsWith('#'))
                continue;
            auto cells = line.split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts);
            require(cells.size() == 6 || (!fitNow && cells.size() == 3),
                    "拟合需要 6 列，转换需要 3 列或 6 列");
            auto v = [&](int i) {
                V p;
                for (int k = 0; k < 3; k++) {
                    bool ok;
                    p[k] = cells[i + k].toDouble(&ok);
                    require(ok && std::isfinite(p[k]), "输入必须为有限数值");
                }
                return p;
            };
            src.push_back(geo.isChecked() ? projectGPS(v(0), code.value()) : v(0));
            if (fitNow)
                dst.push_back(v(3));
        }
        require(!src.empty(), "请先提供源坐标");
        if (fitNow) {
            require(src.size() >= 3, "至少三对同名点");
            t = fit(src, dst);
            ready = true;
        }
        require(ready, "请先拟合或导入变换");
        QString text;
        QTextStream s(&text);
        s.setRealNumberPrecision(14);
        s << "# 比例 " << t.scale << "   RMS " << t.rms << "\n# 平移 " << t.translation[0] << " "
          << t.translation[1] << " " << t.translation[2] << "\n";
        for (int k = 0; k < 3; k++)
            s << "# R " << t.rotation(k, 0) << " " << t.rotation(k, 1) << " " << t.rotation(k, 2)
              << "\n";
        s << (fitNow ? "X,Y,Z,residual\n" : "X,Y,Z\n");
        for (size_t i = 0; i < src.size(); i++) {
            auto p = t(src[i]);
            s << p[0] << "," << p[1] << "," << p[2];
            if (fitNow)
                s << "," << cv::norm(p - dst[i]);
            s << "\n";
        }
        s.flush();
        output.setPlainText(text);
    };
    connect(&geo, &QCheckBox::toggled, &d, [&] { ready = false; });
    connect(&code, &QSpinBox::valueChanged, &d, [&] { ready = false; });
    body.addLayout(row(
        {button(
             "拟合并检核", [&] { show(true); }, "primary"),
         button("转换", [&] { show(false); }),
         button("保存参数",
                [&] {
                    require(ready, "请先计算");
                    auto file = QFileDialog::getSaveFileName(&d, "变换参数", "similarity.json");
                    if (file.isEmpty())
                        return;
                    Array r;
                    for (double x : t.rotation.val)
                        r.append(x);
                    save(file, {{"R", r},
                                {"translation", arr(t.translation)},
                                {"scale", t.scale},
                                {"rms", t.rms},
                                {"geo", geo.isChecked()},
                                {"epsg", code.value()}});
                }),
         button("导入参数",
                [&] {
                    auto file = QFileDialog::getOpenFileName(&d, "变换参数", {}, "JSON (*.json)");
                    if (file.isEmpty())
                        return;
                    auto p = load(file);
                    Similarity candidate;
                    candidate.translation = vec(p["translation"]);
                    candidate.scale = p["scale"].toDouble();
                    candidate.rms = p["rms"].toDouble();
                    for (int k = 0; k < 9; k++)
                        candidate.rotation.val[k] = p["R"].toArray().at(k).toDouble(NAN);
                    require(p["translation"].toArray().size() == 3 && candidate.scale > 0 &&
                                std::abs(cv::determinant(candidate.rotation) - 1) < 1.e-6 &&
                                cv::norm(candidate.rotation.t() * candidate.rotation - M::eye()) < 1.e-6,
                            "无效三维相似变换");
                    geo.setChecked(p["geo"].toBool());
                    code.setValue(p["epsg"].toInt());
                    t = candidate;
                    ready = true;
                    output.setPlainText("已加载 " + file + "。输入源坐标后选择转换。");
                }),
         button("导出结果", [&] {
             auto file = QFileDialog::getSaveFileName(&d, "坐标及残差", "converted.csv");
             if (file.isEmpty())
                 return;
             QSaveFile f(file);
             auto bytes = output.toPlainText().toUtf8();
             require(f.open(QFile::WriteOnly) && f.write(bytes) == bytes.size() && f.commit(),
                     "保存失败");
         })}));
    d.exec();
}

} // namespace mg
