#include "canvas.h"
#include <opencv2/imgproc.hpp>

namespace mg {
class PinView : public QGraphicsView {
  public:
    std::function<void(QPointF)> hit;
    PinView() {
        setDragMode(ScrollHandDrag);
        setTransformationAnchor(AnchorUnderMouse);
        setBackgroundBrush(QColor("#15181b"));
        setRenderHint(QPainter::SmoothPixmapTransform);
    }
    void wheelEvent(QWheelEvent *e) override {
        double k = e->angleDelta().y() > 0 ? 1.3 : 1. / 1.3;
        scale(k, k);
    }
    void mouseDoubleClickEvent(QMouseEvent *e) override {
        auto p = mapToScene(e->pos());
        if (sceneRect().contains(p))
            hit(p);
    }
};
class ControlTable final : public QTableWidget {
  public:
    ControlTable() : QTableWidget(0, 5) {
        setSelectionMode(SingleSelection);
        setTabKeyNavigation(true);
        setToolTip("Tab / Shift+Tab 切换当前点参数，上下键换点，Delete 移除当前点");
    }

  protected:
    QModelIndex moveCursor(CursorAction action, Qt::KeyboardModifiers modifiers) override {
        if (currentRow() >= 0 && (action == MoveNext || action == MovePrevious)) {
            int col = (currentColumn() + (action == MoveNext ? 1 : -1) + columnCount()) % columnCount();
            return model()->index(currentRow(), col);
        }
        return QTableWidget::moveCursor(action, modifiers);
    }
};
void Window::controlPoints() {
    require(cfg["type"].toInt() == 0, "仅可见光项目支持像控点与距离约束");
    store();
    require(photos->count() >= 2, "请先添加多张重叠影像");
    QDialog dlg(this);
    dlg.setWindowTitle(uiText("像控点与检查点"));
    dlg.resize(1160, 810);
    QVBoxLayout layout(&dlg);
    layout.addWidget(
        label("导入米制坐标，选择点和照片，双击同一实物点刺点。每点至少两张影像，至少三个不共线控制点。",
              "fine"));
    QDoubleSpinBox baseline;
    baseline.setRange(0., 1.e6);
    baseline.setDecimals(5);
    baseline.setSpecialValueText("不使用");
    baseline.setValue(cfg["baseline"].toDouble());
    baseline.setSuffix(" m");
    layout.addLayout(
        row({label("两点已知距离"), &baseline,
             label("仅保留两个端点并分别刺点。无 POS 时确定比例，有有效 POS 时检核长度。", "fine")}));
    auto *line = new QHBoxLayout;
    auto *left = new QVBoxLayout;
    layout.addLayout(line, 1);
    line->addLayout(left);
    ControlTable table;
    table.setHorizontalHeaderLabels({"点名", "X", "Y", "Z", "检查点"});
    table.setSelectionBehavior(QAbstractItemView::SelectRows);
    table.setMaximumWidth(470);
    table.setColumnWidth(0, 66);
    table.setColumnWidth(4, 65);
    table.setStyleSheet("QHeaderView::section{background:#30343b;color:white;}");
    left->addWidget(&table);
    QListWidget files;
    QCheckBox marked(uiText("仅显示当前点已刺照片"));
    left->addWidget(&marked);
    Json suggestions;
    int selected = -1, outputCrs = cfg["epsg"].toInt();
    auto residuals = runDir.isEmpty() ? Array{} : load(path(runDir, "control.json"))["points"].toArray();
    auto pointInfo = label("", "fine");
    pointInfo->setWordWrap(true);
    left->addWidget(pointInfo);
    auto selectedView = label("", "fine");
    selectedView->setWordWrap(true);
    left->addWidget(selectedView);
    QMap<QString, double> errors;

    auto error = label("双击影像添加刺点");
    left->addWidget(error);
    left->addWidget(&files);
    QGraphicsScene canvas;
    PinView area;
    area.setScene(&canvas);
    line->addWidget(&area, 1);
    for (int i = 0; i < photos->count(); ++i)
        files.addItem(photos->item(i)->text());
    auto add = [&](QString name, V xyz, bool check, Json obs) {
        int n = table.rowCount();
        table.insertRow(n);
        auto *item = new QTableWidgetItem(name);
        item->setData(Qt::UserRole, obs);
        table.setItem(n, 0, item);
        for (int k = 0; k < 3; ++k)
            table.setItem(n, k + 1, new QTableWidgetItem(QString::number(xyz[k], 'g', 14)));
        auto *flag = new QTableWidgetItem;
        flag->setFlags(flag->flags() & ~Qt::ItemIsEditable);
        flag->setCheckState(check ? Qt::Checked : Qt::Unchecked);
        table.setItem(n, 4, flag);
        table.setCurrentCell(n, 0);
    };
    for (auto v : cfg["gcp"].toArray()) {
        auto point = v.toObject();
        add(point["name"].toString(), vec(point["xyz"]), point["check"].toBool(),
            point["uv"].toObject());
    }
    Scene solved;
    if (!runDir.isEmpty()) {
        restore(solved, load(path(runDir, "at.json")));
        if (!solved.cameras.empty() && QFileInfo::exists(path(runDir, "sparse.ply")))
            solved.points = readCloud(path(runDir, "sparse.ply")).points;
    }
    QMap<QString, int> keys;
    for (int i = 0; i < photos->count(); ++i)
        keys[photos->item(i)->data(Qt::UserRole).toString()] = i;
    Canvas overview;
    overview.setObjectName("atOverview");
    overview.setMinimumSize(285, 162);
    overview.setMaximumHeight(225);
    overview.setToolTip("空三俯视图 · "
                        "蓝色为拍摄点，绿色为已刺照片，橙色为当前照片或像控点。单击切换，中键平移，滚轮"
                        "缩放，右键复位。");
    QPolygonF eyes;
    QList<int> fileIds;
    for (auto &f : solved.cameras)
        if (keys.contains(f.file)) {
            eyes << QPointF(f.eye[0], f.eye[1]);
            fileIds << keys[f.file];
        }
    auto position = [&](int k) -> std::optional<QPointF> {
        if (k < 0 || (outputCrs && outputCrs != solved.epsg))
            return {};
        if (!table.item(k, 1) || !table.item(k, 2))
            return {};
        bool ok1, ok2;
        double x = table.item(k, 1)->text().toDouble(&ok1), y = table.item(k, 2)->text().toDouble(&ok2);
        if (!ok1 || !ok2 || !std::isfinite(x) || !std::isfinite(y))
            return {};
        return QPointF(x - solved.origin[0], y - solved.origin[1]);
    };
    auto fitOverview = [&] {
        auto box = eyes.boundingRect();
        double margin = std::max({box.width(), box.height(), 1.}) * .28;
        overview.fit(box.adjusted(-margin, -margin, margin, margin));
    };
    overview.draw = [&](QPainter &p) {
        p.setRenderHint(QPainter::Antialiasing, false);
        p.setPen(QColor("#7893a8"));
        for (size_t k = 0; k < solved.points.size();
             k += std::max<size_t>(1, solved.points.size() / 18000)) {
            auto v = solved.points[k].p;
            p.drawPoint(overview.xy({v[0], v[1]}));
        }
        p.setRenderHint(QPainter::Antialiasing);
        auto item = table.item(table.currentRow(), 0);
        auto obs = item ? item->data(Qt::UserRole).toJsonObject() : Json{};
        auto selected = position(table.currentRow());
        for (int n = 0; n < eyes.size(); ++n) {
            bool used = obs.contains(QString::number(fileIds[n]));
            bool active = fileIds[n] == files.currentRow();
            auto pixel = overview.xy(eyes[n]);
            if (selected && (active || used)) {
                p.setPen(active ? QColor("#ffb23d") : QColor("#429771"));
                p.drawLine(pixel, overview.xy(*selected));
            }
            p.setPen(Qt::black);
            p.setBrush(QColor(active ? "#ffb23d" : used ? "#57d68b" : "#50a8ff"));
            p.drawEllipse(pixel, active ? 5 : 3, active ? 5 : 3);
        }
        for (int k = 0; k < table.rowCount(); ++k)
            if (auto world = position(k)) {
                auto pt = overview.xy(*world);
                p.setPen(QPen(QColor(k == table.currentRow() ? "#ffb23d" : "#eceeff"), 2));
                p.drawLine(pt - QPointF(5, 0), pt + QPointF(5, 0));
                p.drawLine(pt - QPointF(0, 5), pt + QPointF(0, 5));
                if (table.item(k, 0))
                    p.drawText(pt + QPointF(6, -3), table.item(k, 0)->text());
            }
        p.setPen(Qt::white);
        p.drawText(7, 16, "AT  ·  空三俯视图");
    };
    overview.press = [&](QPointF world, Qt::MouseButton b, auto) {
        if (b == Qt::RightButton) {
            fitOverview();
            return;
        }
        for (int k = 0; k < table.rowCount(); ++k)
            if (auto v = position(k); v && QLineF(overview.xy(*v), overview.xy(world)).length() <= 6) {
                table.setCurrentCell(k, 0);
                return;
            }
        int n = overview.nearest(eyes, world);
        if (n >= 0) {
            if (files.item(fileIds[n])->isHidden())
                marked.setChecked(false);
            files.setCurrentRow(fileIds[n]);
        }
    };
    if (!eyes.isEmpty()) {
        left->insertWidget(1, &overview);
        QTimer::singleShot(0, &dlg, fitOverview);
        connect(&table, &QTableWidget::itemChanged, &overview, [&] { overview.update(); });
    } else
        overview.hide();
    QPixmap pixmap;
    int loaded = -1;
    auto draw = [&] {
        int i = files.currentRow(), k = table.currentRow();
        overview.update();
        canvas.clear();
        if (i < 0)
            return;
        bool change = i != loaded;
        if (change) {
            QImageReader r(photos->item(i)->data(Qt::UserRole).toString());
            r.setAutoTransform(true);
            pixmap = QPixmap::fromImage(r.read());
            if (pixmap.isNull())
                guarded(this, [&] { pixmap = QPixmap::fromImage(fallbackPhoto(r.fileName(), 6000)); });
            loaded = i;
        }
        canvas.addPixmap(pixmap);
        canvas.setSceneRect(pixmap.rect());
        if (change)
            area.fitInView(canvas.sceneRect(), Qt::KeepAspectRatio);
        Json observations;
        if (k >= 0 && table.item(k, 0))
            observations = table.item(k, 0)->data(Qt::UserRole).toJsonObject();
        if (k != selected) {
            suggestions = {};
            selected = k;
            pointInfo->clear();
            errors.clear();
            if (k >= 0 && table.item(k, 0))
                for (auto value : residuals) {
                    auto p = value.toObject();
                    if (p["name"].toString() != table.item(k, 0)->text())
                        continue;
                    V v = vec(p["delta"]);
                    pointInfo->setText(QString("上次空三    ΔX %1    ΔY %2    ΔZ %3 m\n三维误差 %4 m")
                                           .arg(v[0], 0, 'f', 3)
                                           .arg(v[1], 0, 'f', 3)
                                           .arg(v[2], 0, 'f', 3)
                                           .arg(p["error"].toDouble(), 0, 'f', 3));
                }
            error->clear();
        }
        for (int f = 0; f < files.count(); ++f) {
            files.item(f)->setHidden(marked.isChecked() && !observations.contains(QString::number(f)));
            files.item(f)->setText((observations.contains(QString::number(f)) ? "●   " : "     ") +
                                   photos->item(f)->text());
        }
        auto key = QString::number(i);
        selectedView->setText(errors.contains(key)
                                  ? QString("当前照片重投影误差    %1 px").arg(errors[key], 0, 'f', 3)
                                  : QString());
        bool predicted = !observations.contains(key);
        auto point = predicted ? suggestions.value(key) : observations.value(key);
        if (!point.isArray())
            return;
        auto uv = vec(point);
        double x = uv[0] * pixmap.width(), y = uv[1] * pixmap.height();
        QPen pen(QColor(predicted ? "#ffd240" : "#ff4352"), 2);
        pen.setCosmetic(true);
        double r = std::max(10., pixmap.width() / 90.);
        canvas.addLine(x - r, y, x + r, y, pen);
        canvas.addLine(x, y - r, x, y + r, pen);
        canvas.addEllipse(x - r * .5, y - r * .5, r, r, pen);
    };
    Fn project;
    auto update = [&](QPointF p) {
        if (table.currentRow() < 0 || files.currentRow() < 0 || pixmap.isNull())
            return;
        auto *item = table.item(table.currentRow(), 0);
        auto obs = item->data(Qt::UserRole).toJsonObject();
        auto key = QString::number(files.currentRow());
        if (p.x() < 0)
            obs.remove(key);
        else
            obs[key] = Array{p.x() / pixmap.width(), p.y() / pixmap.height()};
        item->setData(Qt::UserRole, obs);
        suggestions = {};
        error->clear();
        errors.clear();
        draw();
        if (project && obs.size() >= 2 && !runDir.isEmpty()) {
            try {
                project();
            } catch (const std::exception &e) {
                error->setText(QString::fromUtf8(e.what()));
            }
        }
    };
    area.hit = update;
    connect(&marked, &QCheckBox::toggled, &dlg, draw);
    project = [&] {
        int k = table.currentRow();
        require(k >= 0 && !runDir.isEmpty(), "请先单独空三，选择一个点并至少刺两张影像");
        const Scene &at = solved;
        auto uv = table.item(k, 0)->data(Qt::UserRole).toJsonObject();
        M A = M::zeros();
        V b{};
        int n = 0;
        for (auto &f : at.cameras) {
            auto key = QString::number(keys.value(f.file, -1));
            if (!uv.contains(key))
                continue;
            V p = vec(uv[key]);
            auto ray = cv::normalize(f.ray(f.correctedPixel({p[0] * f.w - .5, p[1] * f.h - .5})));
            M m = M::eye() - ray * ray.t();
            A += m;
            b += m * f.eye;
            ++n;
        }
        V x;
        require(n >= 2 && cv::determinant(A) > 1.e-7 && cv::solve(A, b, x, cv::DECOMP_CHOLESKY),
                "需要两张已定位且具有视差的刺点照片");
        suggestions = {};
        double sum = 0;
        for (auto &f : at.cameras) {
            auto i = keys.value(f.file, -1);
            if (i < 0)
                continue;
            auto key = QString::number(i);
            V q = f.project(x);
            auto raw = f.rawPixel({q[0], q[1]});
            q[0] = raw.x;
            q[1] = raw.y;
            if (uv.contains(key)) {
                V p = vec(uv[key]);
                errors[key] = std::hypot(q[0] + .5 - p[0] * f.w, q[1] + .5 - p[1] * f.h);
                sum += errors[key] * errors[key];
            } else if (q[2] > 0 && q[0] >= 0 && q[0] < f.w - 1 && q[1] >= 0 && q[1] < f.h - 1)
                suggestions[key] = Array{(q[0] + .5) / f.w, (q[1] + .5) / f.h};
        }
        marked.setChecked(false);
        draw();
        error->setText(QString("重投影 RMS %1 px · %2 张黄色建议，双击实物确认")
                           .arg(std::sqrt(sum / n), 0, 'f', 3)
                           .arg(suggestions.size()));
    };
    auto automatic = button("自动刺点辅助", [&] {
        project();
        int k = table.currentRow();
        auto obs = table.item(k, 0)->data(Qt::UserRole).toJsonObject();
        auto gray = [&](int i) {
            cv::Mat g;
            cv::cvtColor(photoBgr(photos->item(i)->data(Qt::UserRole).toString(), 2400), g,
                         cv::COLOR_BGR2GRAY);
            return g;
        };
        auto centre = [](const cv::Mat &g, V uv) {
            return cv::Point(qRound(g.cols * uv[0] - .5), qRound(g.rows * uv[1] - .5));
        };
        auto patch = [](cv::Mat image, cv::Point c, int r) -> cv::Mat {
            if (c.x < r || c.y < r || c.x + r >= image.cols || c.y + r >= image.rows)
                return {};
            return image(cv::Rect(c.x - r, c.y - r, 2 * r + 1, 2 * r + 1)).clone();
        };
        vector<cv::Mat> references;
        for (auto key : obs.keys()) {
            int i = key.toInt();
            if (i < 0 || i >= photos->count())
                continue;
            auto g = gray(i);
            auto tile = patch(g, centre(g, vec(obs[key])), 12);
            if (tile.empty())
                continue;
            cv::Scalar mean, dev;
            cv::meanStdDev(tile, mean, dev);
            if (dev[0] >= 6.)
                references.push_back(tile);
            if (references.size() == 4)
                break;
        }
        require(references.size() >= 2, "至少需要两张有纹理、远离照片边界的刺点局部影像");
        Json proposed;
        QProgressDialog bar("在相邻照片中校核刺点纹理", "取消", 0, suggestions.size(), &dlg);
        bar.setWindowModality(Qt::WindowModal);
        int done = 0;
        for (auto key : suggestions.keys()) {
            bar.setValue(done++);
            if (bar.wasCanceled())
                return;
            auto g = gray(key.toInt());
            cv::Point c = centre(g, vec(suggestions[key]));
            auto search = patch(g, c, 30);
            if (search.empty())
                continue;
            vector<cv::Point> votes;
            for (auto &tile : references) {
                cv::Mat scores;
                cv::matchTemplate(search, tile, scores, cv::TM_CCOEFF_NORMED);
                double best, second;
                cv::Point peak;
                cv::minMaxLoc(scores, nullptr, &best, nullptr, &peak);
                if (best < .81)
                    continue;
                cv::circle(scores, peak, 4, cv::Scalar(-1), -1);
                cv::minMaxLoc(scores, nullptr, &second);
                if (best - second > .07)
                    votes.push_back(peak - cv::Point(18, 18));
            }
            for (auto p : votes) {
                cv::Point2d delta;
                int agreeing = 0;
                for (auto v : votes)
                    if (cv::norm(v - p) <= 2.5) {
                        delta += cv::Point2d(v);
                        ++agreeing;
                    }
                if (agreeing < 2)
                    continue;
                proposed[key] = Array{(c.x + .5 + delta.x / agreeing) / g.cols,
                                      (c.y + .5 + delta.y / agreeing) / g.rows};
                break;
            }
        }
        bar.close();
        require(!proposed.empty(), "未找到通过两幅影像纹理校核的刺点，请手工确认黄色投影");
        if (QMessageBox::question(
                &dlg, "自动刺点辅助",
                QString(
                    "有 %1 张照片通过两幅参考影像的纹理校核。添加后请逐张核查，可撤销当前照片的刺点。")
                    .arg(proposed.size()),
                QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
            return;
        for (auto key : proposed.keys())
            obs[key] = proposed[key];
        table.item(k, 0)->setData(Qt::UserRole, obs);
        files.setCurrentRow(proposed.keys().first().toInt());
        project();
    });
    left->addLayout(row({button("空三辅助投影", project), automatic}));

    auto removePoint = [&] {
        if (table.currentRow() < 0)
            return;
        selected = -1;
        suggestions = {};
        errors.clear();
        pointInfo->clear();
        error->clear();
        table.removeRow(table.currentRow());
        draw();
    };
    auto erase = new QShortcut(QKeySequence::Delete, &table);
    erase->setContext(Qt::WidgetShortcut);
    connect(erase, &QShortcut::activated, &dlg, removePoint);
    for (auto widget : {static_cast<QWidget *>(&area), static_cast<QWidget *>(&files)}) {
        auto undo = new QShortcut(QKeySequence::Delete, widget);
        undo->setContext(Qt::WidgetShortcut);
        connect(undo, &QShortcut::activated, &dlg, [&] { update({-1, -1}); });
    }
    for (int step : {-1, 1}) {
        auto key = new QShortcut(QKeySequence(step < 0 ? Qt::Key_Up : Qt::Key_Down), &dlg);
        connect(key, &QShortcut::activated, &dlg, [&, step] {
            if (table.rowCount() > 0)
                table.setCurrentCell((table.currentRow() + step + table.rowCount()) % table.rowCount(),
                                     0);
        });
    }
    auto cycle = new QShortcut(QKeySequence("Ctrl+Down"), &dlg);
    connect(cycle, &QShortcut::activated, &dlg, [&] {
        if (table.rowCount())
            table.setCurrentCell((table.currentRow() + 1) % table.rowCount(), 0);
    });
    auto previous = new QShortcut(QKeySequence("Ctrl+Up"), &dlg);
    connect(previous, &QShortcut::activated, &dlg, [&] {
        if (table.rowCount())
            table.setCurrentCell((table.currentRow() + table.rowCount() - 1) % table.rowCount(), 0);
    });
    connect(&files, &QListWidget::currentRowChanged, &dlg, draw);
    connect(&table, &QTableWidget::currentCellChanged, &dlg, draw);
    layout.addLayout(row(
        {button(
             "导入点 CSV",
             [&] {
                 auto file = QFileDialog::getOpenFileName(&dlg, "导入像控点", {},
                                                          "坐标文件 (*.csv *.txt *.tsv);;所有文件 (*)");
                 if (file.isEmpty())
                     return;
                 QFile data(file);
                 require(data.open(QFile::ReadOnly), "坐标文件读取失败");
                 QDialog columns(&dlg);
                 columns.setWindowTitle(uiText("匹配坐标系和数据列"));
                 QFormLayout form(&columns);
                 QPlainTextEdit sample;
                 sample.setReadOnly(true);
                 sample.setPlainText(QString::fromUtf8(data.peek(1400)));
                 sample.setMaximumHeight(125);
                 form.addRow(&sample);
                 QSpinBox source, target, skip, fields[5];
                 for (auto box : {&source, &target}) {
                     box->setRange(0, 999999);
                     box->setValue(outputCrs);
                     box->setSpecialValueText("局部米制");
                 }
                 form.addRow(uiText("输入 EPSG"), &source);
                 form.addRow(uiText("项目 EPSG"), &target);
                 skip.setRange(0, 10000);
                 form.addRow(uiText("跳过开头行数"), &skip);
                 for (int i = 0; i < 5; ++i) {
                     fields[i].setRange(i == 4 ? 0 : 1, 256);
                     fields[i].setValue(i + 1);
                     form.addRow(QStringList{"点名列", "X / 经度列", "Y / 纬度列", "Z 列",
                                             "角色列（0 忽略）"}[i],
                                 &fields[i]);
                 }
                 form.addRow(label("支持逗号、分号、空格、制表符。角色可填 check 或 检查点。", "fine"));
                 form.addRow(button("导入", [&] { columns.accept(); }, "primary"));
                 if (!columns.exec())
                     return;
                 require((source.value() == 0) == (target.value() == 0),
                         "输入和项目须均有 EPSG 或均为局部米制");
                 require(!table.rowCount() || outputCrs == target.value(), "已有点时不能修改项目坐标系");
                 if (target.value())
                     projectGPS({0, 0, 0}, target.value());
                 QList<std::tuple<QString, V, bool>> imported;
                 for (int n = 0; !data.atEnd(); ++n) {
                     auto line = QString::fromUtf8(data.readLine()).trimmed();
                     if (n < skip.value() || line.isEmpty() || line.startsWith("#"))
                         continue;
                     auto values = line.split(QRegularExpression("[,;\\t]"));
                     if (values.size() == 1)
                         values = line.split(QRegularExpression("\\s+"));
                     auto column = [&](int k) { return values.value(fields[k].value() - 1).trimmed(); };
                     V v;
                     for (int k = 0; k < 3; ++k) {
                         bool ok;
                         v[k] = column(1 + k).toDouble(&ok);
                         require(ok && std::isfinite(v[k]),
                                 QString("第 %1 行坐标无效。请检查列号或跳过表头。").arg(n + 1));
                     }
                     require(!column(0).isEmpty(), "点名不能为空");
                     if (source.value() != target.value())
                         v = projectGPS(unprojectGPS(v, source.value()), target.value());
                     imported.append(std::make_tuple(
                         column(0), v, column(4).toLower() == "check" || column(4) == "检查点"));
                 }
                 require(!imported.empty(), "没有可导入的点");
                 outputCrs = target.value();
                 for (auto &[name, xyz, check] : imported)
                     add(name, xyz, check, {});
             }),
         button("新增点",
                [&] {
                    add("G" + QString::number(table.rowCount() + 1), {}, false, {});
                    table.setFocus();
                }),
         button("删除点", removePoint), button("撤销本片刺点", [&] { update({-1, -1}); }),
         button(
             "保存并用于下次空三",
             [&] {
                 Array all;
                 int controls = 0;
                 for (int r = 0; r < table.rowCount(); ++r) {
                     V xyz;
                     for (int k = 0; k < 3; ++k) {
                         bool ok;
                         xyz[k] = table.item(r, k + 1)->text().toDouble(&ok);
                         require(ok && std::isfinite(xyz[k]), "坐标无效");
                     }
                     auto uv = table.item(r, 0)->data(Qt::UserRole).toJsonObject();
                     require(uv.size() >= 2, "每个点至少需要两张照片刺点");
                     bool check = table.item(r, 4)->checkState() == Qt::Checked;
                     if (!check)
                         ++controls;
                     all.append(Json{{"name", table.item(r, 0)->text()},
                                     {"xyz", arr(xyz)},
                                     {"uv", uv},
                                     {"check", check}});
                 }
                 if (!all.isEmpty() && baseline.value() > 0)
                     require(all.size() == 2, "使用距离约束时只保留两个端点");
                 else
                     require(all.isEmpty() || controls >= 3, "需要至少三个控制点");
                 cfg["baseline"] = all.isEmpty() ? 0 : baseline.value();
                 static_cast<QDoubleSpinBox *>(this->controls["epsg"])->setValue(outputCrs);
                 cfg["gcp"] = all;
                 cfg.remove("meshRoi");
                 cfg.remove("roi");
                 cfg.remove("water");
                 store();
                 dlg.accept();
             },
             "primary")}));
    QTimer::singleShot(0, &dlg, [&] { files.setCurrentRow(0); });
    dlg.exec();
}
} // namespace mg
