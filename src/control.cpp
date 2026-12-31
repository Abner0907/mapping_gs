#include "ui.h"
#include "gcp.h"
#include <QtConcurrent/QtConcurrentRun>
#include <opencv2/imgproc.hpp>

#ifdef MAPPING_GCP_TESTS
#include "../tests/gcp_editor.h"
#endif

namespace mg {
namespace {
const QColor blue("#42bcff"), green("#49ed9b"), gold("#ffd248");
void cross(QPainter &p, QPointF xy, QColor col, double radius, bool ring) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    p.setBrush(Qt::NoBrush);
    for (auto pen : {QPen(QColor(0, 0, 0, 175), 3.5), QPen(col, 1.8)}) {
        p.setPen(pen);
        for (auto delta : {QPointF(radius, 0), QPointF(0, radius)})
            p.drawLine(xy - delta, xy + delta);
        if (ring)
            p.drawEllipse(xy, radius * .78, radius * .78);
    }
    p.restore();
}
QImage decodePicture(QString file, int edge) {
    try {
        QImageReader reader(file);
        reader.setAutoTransform(true);
        auto size = reader.size();
        if (edge && size.isValid())
            reader.setScaledSize(size.scaled(edge, edge, Qt::KeepAspectRatio));
        if (!edge && size.isValid() && reader.allocationLimit() > 0 &&
            qint64(size.width()) * size.height() * 4 > (qint64(reader.allocationLimit()) << 20))
            return fallbackPhoto(file, 0);
        auto image = reader.read();
        return image.isNull() ? fallbackPhoto(file, edge) : image;
    } catch (...) {
        return {};
    }
}
struct Overlay {
    std::optional<QPointF> estimate, mark, end, start;
    bool automatic = false;
    void paint(QPainter &p, QRectF box, bool compact) const {
        auto map = [&](QPointF uv) {
            return box.topLeft() + QPointF(uv.x() * box.width(), uv.y() * box.height());
        };
        if (estimate)
            cross(p, map(*estimate), blue, compact ? 10 : 26, true);
        if (mark && end) {
            p.setPen(QPen(green, 2));
            p.drawLine(map(*mark), map(*end));
            cross(p, map(*end), green, compact ? 5 : 12, false);
            p.drawText(map(*mark) + QPointF(7, -8), "S");
            p.drawText(map(*end) + QPointF(7, -8), "E");
        }
        if (mark)
            cross(p, map(*mark), green, compact ? 6 : 12, false);
    }
};
class PinView final : public QWidget {
    QPointF press, last, mouse, corner;
    bool dragging = false, down = false, inside = false;
    double zoom = 1;
    QRectF box() const { return {corner, QSizeF(image.size()) * zoom}; }
    QPointF uv(QPointF point) const {
        auto b = box();
        return {(point.x() - corner.x()) / b.width(), (point.y() - corner.y()) / b.height()};
    }
    void setScale(double factor, QPointF anchor) {
        if (image.isNull())
            return;
        auto prev = zoom;
        zoom = std::clamp(factor, .002, 32.);
        corner = anchor + (corner - anchor) * (zoom / prev);
        zoomed(zoom);
        update();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#17191b"));
        if (image.isNull()) {
            p.setPen(QColor("#b8c2cc"));
            p.drawText(rect(), Qt::AlignCenter, message);
            return;
        }
        p.setRenderHint(QPainter::SmoothPixmapTransform, zoom < 1.);
        p.drawImage(box(), image);
        p.setClipRect(box());
        marks.paint(p, box(), false);
        if (marks.start) {
            auto a =
                corner + QPointF(marks.start->x() * box().width(), marks.start->y() * box().height());
            p.setPen(QPen(gold, 2, Qt::DashLine));
            p.drawLine(a, mouse);
            cross(p, a, gold, 13, false);
            p.drawText(a + QPointF(5, -10), "S");
        }
        if (inside && !dragging)
            cross(p, mouse, gold, 19, true);
    }
    void resizeEvent(QResizeEvent *e) override {
        if (!image.isNull() && e->oldSize().isValid())
            corner += QPointF(e->size().width() - e->oldSize().width(),
                              e->size().height() - e->oldSize().height()) *
                      .5;
    }
    void wheelEvent(QWheelEvent *e) override {
        setScale(zoom * std::pow(1.24, e->angleDelta().y() / 120.), e->position());
        e->accept();
    }
    void mousePressEvent(QMouseEvent *e) override {
        if (e->button() == Qt::RightButton) {
            cancel();
            return;
        }
        if (e->button() != Qt::LeftButton || image.isNull())
            return;
        setFocus();
        down = true;
        dragging = false;
        press = last = mouse = e->position();
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        inside = true;
        mouse = e->position();
        if (down && (mouse - press).manhattanLength() > 3.)
            dragging = true;
        if (down && dragging) {
            corner += mouse - last;
            last = mouse;
        }
        setCursor(dragging                ? Qt::ClosedHandCursor
                  : box().contains(mouse) ? Qt::BlankCursor
                                          : Qt::ArrowCursor);
        update();
    }
    void mouseReleaseEvent(QMouseEvent *e) override {
        if (e->button() != Qt::LeftButton || !down)
            return;
        auto p = e->position();
        bool click = !dragging && (p - press).manhattanLength() <= 3.;
        down = dragging = false;
        setCursor(box().contains(p) ? Qt::BlankCursor : Qt::ArrowCursor);
        if (click && !image.isNull() && box().contains(p)) {
            auto pos = uv(p);
            if (pos.x() < 1 && pos.y() < 1)
                guarded(this, [&] { hit(pos); });
        }
        update();
    }
    void leaveEvent(QEvent *) override {
        inside = false;
        update();
    }

  public:
    PinView() {
        setMouseTracking(true);
        setFocusPolicy(Qt::StrongFocus);
        setMinimumSize(185, 120);
        setObjectName("gcpPhoto");
    }
    std::function<void(QPointF)> hit;
    std::function<void(double)> zoomed;
    Fn cancel;
    QImage image;
    QString message;
    Overlay marks;
    void cancelGesture() {
        down = dragging = inside = false;
        unsetCursor();
    }
    void fit() {
        if (image.isNull())
            return;
        zoom = .96 * std::min(double(width()) / image.width(), double(height()) / image.height());
        corner = QPointF((width() - image.width() * zoom) * .5, (height() - image.height() * zoom) * .5);
        zoomed(zoom);
        update();
    }
    void magnify(double value) { setScale(value, rect().center()); }
    void step(double value) { magnify(zoom * value); }
    void focusPin(bool keep) {
        if (image.isNull())
            return;
        auto pin = marks.mark ? marks.mark : marks.estimate;
        if (!pin) {
            fit();
            return;
        }
        if (!keep)
            zoom = std::max(.65, zoom);
        corner = QPointF(width() / 2. - pin->x() * image.width() * zoom,
                         height() / 2. - pin->y() * image.height() * zoom);
        zoomed(zoom);
        update();
    }
    QPointF screenPoint(QPointF uv) const {
        return corner + QPointF(uv.x() * box().width(), uv.y() * box().height());
    }
};

// Only decode the visible strip. Each thumbnail keeps the immutable photo ID,
// even when the display order changes or a filter hides its neighbours.
class Gallery final : public QAbstractScrollArea {
    QCache<int, QImage> cache{96};
    QSet<int> pending;
    static constexpr int cell = 143;
    void request(int id) {
        if (pending.size() >= 3 || pending.contains(id))
            return;
        pending.insert(id);
        auto w = new QFutureWatcher<QImage>(this);
        connect(w, &QFutureWatcher<QImage>::finished, this, [this, w, id] {
            pending.remove(id);
            cache.insert(id, new QImage(w->result()));
            w->deleteLater();
            viewport()->update();
        });
        w->setFuture(QtConcurrent::run([file = files[id]] { return decodePicture(file, 260); }));
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(viewport());
        p.fillRect(viewport()->rect(), QColor("#24272a"));
        p.setRenderHint(QPainter::SmoothPixmapTransform);
        int offset = horizontalScrollBar()->value();
        if (ids.isEmpty()) {
            p.setPen(Qt::lightGray);
            p.drawText(viewport()->rect(), Qt::AlignCenter, "没有符合筛选条件的照片");
        }
        for (int j = offset / cell; j < ids.size() && j * cell - offset < viewport()->width(); ++j) {
            int id = ids[j];
            QRect tile(j * cell - offset + 4, 4, cell - 9, viewport()->height() - 29);
            p.save();
            p.setClipRect(tile);
            p.fillRect(tile, QColor("#111416"));
            const auto *photo = cache.object(id);
            auto state = overlay(id);
            if (!photo)
                request(id);
            else if (!photo->isNull()) {
                auto sz = photo->size().scaled(tile.size(), Qt::KeepAspectRatio);
                QRect b(QPoint(), sz);
                b.moveCenter(tile.center());
                p.drawImage(b, *photo);
                state.paint(p, b, true);
            }
            if (state.mark) {
                QRect check(tile.right() - 47, tile.top(), 48, 19);
                p.fillRect(check, QColor(state.automatic ? "#168846" : "#0378de"));
                p.setPen(Qt::white);
                p.drawText(check, Qt::AlignCenter, state.automatic ? "✓ 自动" : "✓ 手动");
            }
            p.restore();
            p.setPen(QPen(QColor(id == current ? "#178aff" : "#40454a"), id == current ? 3 : 1));
            p.drawRect(tile);
            p.setPen(QColor(id == current ? "#62adff" : "#c2c7cc"));
            p.drawText(QRect(tile.x(), tile.bottom() + 3, tile.width(), 20), Qt::AlignCenter,
                       fontMetrics().elidedText(QFileInfo(files[id]).fileName(), Qt::ElideMiddle,
                                                tile.width()));
        }
    }
    void resizeEvent(QResizeEvent *) override { reveal(); }
    void wheelEvent(QWheelEvent *e) override {
        auto scroll = horizontalScrollBar();
        scroll->setValue(scroll->value() -
                         (e->angleDelta().x() ? e->angleDelta().x() : e->angleDelta().y()));
    }
    void mousePressEvent(QMouseEvent *e) override {
        int at = (e->position().x() + horizontalScrollBar()->value()) / cell;
        if (e->button() == Qt::LeftButton && at >= 0 && at < ids.size()) {
            setFocus();
            choose(ids[at]);
        }
    }

  public:
    QStringList files;
    QList<int> ids;
    int current = -1;
    std::function<Overlay(int)> overlay;
    std::function<void(int)> choose;
    Gallery() {
        setObjectName("gcpGallery");
        setFocusPolicy(Qt::StrongFocus);
        setFixedHeight(133);
        setFrameShape(QFrame::NoFrame);
        setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
        setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        horizontalScrollBar()->setSingleStep(cell);
    }
    void reveal() {
        auto scroll = horizontalScrollBar();
        int w = viewport()->width();
        scroll->setRange(0, std::max(0, int(ids.size()) * cell - w));
        scroll->setPageStep(w);
        int x = ids.indexOf(current) * cell;
        if (x >= 0 && (x < scroll->value() || x + cell > scroll->value() + w))
            scroll->setValue(x + cell / 2 - w / 2);
        viewport()->update();
    }
};
class ControlTable final : public QTableWidget {
  public:
    ControlTable() : QTableWidget(0, 3) {
        setObjectName("gcpList");
        setEditTriggers(NoEditTriggers);
        setSelectionBehavior(SelectRows);
        setSelectionMode(ExtendedSelection);
        setHorizontalHeaderLabels({"类型", "名称", "已刺"});
        horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
        verticalHeader()->setVisible(false);
        setColumnWidth(0, 82);
        setColumnWidth(2, 58);
        setShowGrid(false);
        setMinimumHeight(100);
        setMaximumHeight(180);
        setToolTip("Ctrl / Shift 多选，↑ ↓ 切换像控点，Delete 删除所选点");
    }
    QModelIndex moveCursor(CursorAction action, Qt::KeyboardModifiers mods) override {
        if (currentRow() >= 0 && (action == MoveNext || action == MovePrevious))
            return model()->index(currentRow(),
                                  (currentColumn() + (action == MoveNext ? 1 : -1) + columnCount()) %
                                      columnCount());
        return QTableWidget::moveCursor(action, mods);
    }
};

class GroundEditor final : public QDialog {
#ifdef MAPPING_GCP_TESTS
    friend struct mg::GroundEditorTest;
#endif
    Json config;
    QString folder, batch;
    QList<GroundPoint> points, ends;
    Poses poses;
    GroundProjection projection, otherEnd;
    int epsg = 0, vertical = 0, activePhoto = -1;
    bool syncing = false, dirty = false;
    std::optional<QPointF> start;
    View *atlas = new View;
    QWidget *previewPanel = new QWidget;
    PinView *photo = new PinView;
    Gallery *strip = new Gallery;
    ControlTable *table = new ControlTable;
    QTableWidget *segments = new QTableWidget(0, 2);
    QWidget *pointPane = new QWidget, *scalePane = new QWidget, *details = new QWidget;
    QComboBox *mode = choices({"像控点", "缩放约束"}), *role = choices({"控制点", "检查点"});
    QComboBox *filter = choices({"展示所有照片", "仅展示带像控点的照片", "仅展示已刺点的照片"});
    QComboBox *order = choices({"按照片与刺点的位置关系排序", "按照片名称排序", "按导入顺序排序"});
    QLineEdit *name = new QLineEdit;
    QDoubleSpinBox *values[5], *length = new QDoubleSpinBox;
    QCheckBox *assist = new QCheckBox("辅助刺点"), *target = new QCheckBox("自动像控"),
              *useAT = new QCheckBox("基于已有空三结果进行优化"),
              *usePos = new QCheckBox("使用影像 POS 约束");
    QSpinBox *limit = new QSpinBox;
    QSlider *zoom = new QSlider(Qt::Horizontal);
    QLabel *scaleText = label("100%"), *caption = label(""), *total = label("照片库"), *stat = label(""),
           *rms = label("—"), *distance = label("—"), *photoError = label(""), *coords = label(""),
           *tip = label(""), *empty = label("点击右下角「空三」生成相机位姿和稀疏点云");
    QPushButton *optimize, *reportButton, *detect, *erase, *remove, *atButton;
    QFutureWatcher<QImage> loader;
    int loading = -1;
    bool scale() const { return mode->currentIndex() == 1; }
    bool hasAT() const { return !poses.isEmpty(); }
    GroundPoint *current() {
        if (scale())
            return ends.isEmpty() ? nullptr : &ends[0];
        int k = table->currentRow();
        return k < 0 || k >= points.size() ? nullptr : &points[k];
    }
    void changed() {
        if (!syncing) {
            dirty = true;
            stat->setText("未保存");
        }
    }
    void showError(QLabel *l, std::optional<double> value, double normal, double high, QString unit) {
        l->setText(value ? QString::number(*value, 'f', 3) + " " + unit : QString("—"));
        auto col = !value            ? QColor("#aab1ba")
                   : *value < normal ? green
                   : *value < high   ? gold
                                     : QColor("#ff7373");
        l->setStyleSheet("color:" + col.name() + ";font-weight:600");
    }
    void fillRow(int i) {
        auto &p = points[i];
        for (int j = 0; j < 3; ++j)
            if (!table->item(i, j))
                table->setItem(i, j, new QTableWidgetItem);
        table->item(i, 0)->setText(p.check ? "检查点" : "控制点");
        table->item(i, 1)->setText(p.name);
        table->item(i, 2)->setText(QString("✓  %1").arg(p.uv.size()));
        table->item(i, 2)->setForeground(p.uv.size() < 2 ? gold : blue);
    }
    void refreshTable(int chosen) {
        QSignalBlocker block(table);
        table->setRowCount(points.size());
        for (int i = 0; i < points.size(); ++i)
            fillRow(i);
        if (!points.empty())
            table->setCurrentCell(std::clamp(chosen, 0, int(points.size()) - 1), 0);
        selectPoint();
    }
    void selectPoint() {
        photo->cancelGesture();
        QScopedValueRollback<bool> lock(syncing, true);
        start.reset();
        auto point = current();
        details->setEnabled(point);
        remove->setEnabled(point);
        name->setText(point ? point->name : "");
        role->setCurrentIndex(point && point->check ? 1 : 0);
        for (int i = 0; i < 5; ++i)
            values[i]->setValue(!point ? 0 : i < 3 ? point->xyz[i] : i == 3 ? point->xy : point->z);
        refresh(true);
    }
    void edit() {
        if (syncing || scale() || !current())
            return;
        auto &p = *current();
        p.name = name->text().trimmed();
        p.check = role->currentIndex() == 1;
        for (int i = 0; i < 3; ++i)
            if (sender() == values[i])
                p.xyz[i] = values[i]->value();
        if (sender() == values[3])
            p.xy = values[3]->value();
        if (sender() == values[4])
            p.z = values[4]->value();
        changed();
        fillRow(table->currentRow());
        refresh(false);
    }
    void addPoint() {
        GroundPoint point;
        int n = points.size() + 1;
        do {
            point.name = QString("Point %1").arg(n++, 2, 10, QChar('0'));
        } while (
            std::any_of(points.begin(), points.end(), [&](auto &p) { return p.name == point.name; }));
        points << point;
        filter->setCurrentIndex(0);
        changed();
        refreshTable(points.size() - 1);
        table->setFocus();
    }
    void dropPoints() {
        QList<int> rows;
        for (auto &index : table->selectionModel()->selectedRows())
            rows << index.row();
        if (rows.empty())
            return;
        bool marked =
            std::any_of(rows.begin(), rows.end(), [&](int i) { return !points[i].uv.isEmpty(); });
        if ((rows.size() > 1 || marked) &&
            QMessageBox::question(this, "删除像控点",
                                  QString("删除选中的 %1 个点及其全部刺点？").arg(rows.size())) !=
                QMessageBox::Yes)
            return;
        std::sort(rows.begin(), rows.end(), std::greater<int>());
        for (int i : rows)
            points.removeAt(i);
        changed();
        refreshTable(rows.last());
    }
    void importPoints() {
        auto file = QFileDialog::getOpenFileName(this, "导入像控点", {},
                                                 "像控点 (*.txt *.csv *.tsv);;所有文件 (*)");
        if (file.isEmpty())
            return;
        QSet<QString> names;
        for (auto &point : points)
            names.insert(point.name);
        auto data = importControlFile(this, file, epsg, vertical, !points.isEmpty(), names);
        if (data.points.empty())
            return;
        int first = points.size();
        epsg = data.epsg;
        vertical = data.vertical;
        if (!epsg || vertical == 5737)
            usePos->setChecked(false);
        points += data.points;
        changed();
        refreshTable(first);
    }
    int savedFilter[2] = {}, savedOrder[2] = {};
    bool previousScale = false;
    void useMode() {
        if (previousScale != scale()) {
            QSignalBlocker blockFilter(filter), blockOrder(order);
            savedFilter[previousScale] = filter->currentIndex();
            savedOrder[previousScale] = order->currentIndex();
            previousScale = scale();
            filter->setCurrentIndex(savedFilter[previousScale]);
            order->setCurrentIndex(savedOrder[previousScale]);
        }
        start.reset();
        pointPane->setVisible(!scale());
        scalePane->setVisible(scale());
        for (auto w : {assist, target, usePos})
            w->setVisible(!scale());
        detect->setVisible(!scale());
        limit->parentWidget()->setVisible(!scale());
        selectPoint();
    }
    Overlay overlay(int id) {
        Overlay o;
        auto p = current();
        if (!p || id < 0)
            return o;
        QString key = QString::number(id);
        if (p->uv.contains(key)) {
            o.mark = pinUV(p->uv, id);
            o.automatic = p->automatic.contains(key);
        }
        if (scale()) {
            if (ends.size() == 2 && ends[1].uv.contains(key))
                o.end = pinUV(ends[1].uv, id);
            if (id == activePhoto && start) {
                o.start = start;
                o.mark.reset();
                o.end.reset();
            }
        }
        if (projection.pixels.contains(id))
            o.estimate = projection.pixels[id];
        return o;
    }
    void orderPhotos() {
        QList<int> ids;
        auto point = current();
        for (int i = 0; i < strip->files.size(); ++i) {
            bool marked = point && point->uv.contains(QString::number(i));
            if (filter->currentIndex() == 2 && !marked)
                continue;
            if (filter->currentIndex() == 1 && !marked && !projection.pixels.contains(i))
                continue;
            ids << i;
        }
        if (order->currentIndex() == 0 && point) {
            auto score = [&](int i) {
                if (!projection.pixels.contains(i))
                    return point->uv.contains(QString::number(i)) ? 1. : 2.;
                auto p = projection.pixels[i] - QPointF(.5, .5);
                return QPointF::dotProduct(p, p);
            };
            std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) { return score(a) < score(b); });
        } else if (order->currentIndex() == 1)
            std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
                return QFileInfo(strip->files[a]).fileName() < QFileInfo(strip->files[b]).fileName();
            });
        strip->ids = ids;
        if (!ids.contains(activePhoto)) {
            start.reset();
            bool opened = !previewPanel->isHidden();
            activePhoto = ids.value(0, -1);
            if (activePhoto < 0) {
                previewPanel->hide();
                photo->image = {};
            } else if (opened)
                loadPicture();
        }
        strip->current = activePhoto;
        strip->reveal();
        total->setText(QString("照片库  %1/%2    已刺 %3")
                           .arg(ids.indexOf(activePhoto) + 1)
                           .arg(ids.size())
                           .arg(point ? point->uv.size() : 0));
    }
    void showMarks() {
        photo->marks = overlay(activePhoto);
        photo->update();
        auto e = projection.errors;
        photoError->setText(e.contains(activePhoto)
                                ? QString("重投影 %1 px").arg(e.value(activePhoto), 0, 'f', 2)
                                : QString());
        erase->setEnabled(photo->marks.mark.has_value() || start.has_value());
        strip->viewport()->update();
        atlas->update();
    }
    void listSegments() {
        QSignalBlocker lock(segments);
        segments->setRowCount(0);
        if (ends.size() != 2)
            return;
        for (int i = 0; i < strip->files.size(); ++i) {
            if (!ends[0].uv.contains(QString::number(i)) || !ends[1].uv.contains(QString::number(i)))
                continue;
            int row = segments->rowCount();
            segments->insertRow(row);
            auto item = new QTableWidgetItem(QFileInfo(strip->files[i]).fileName());
            item->setData(Qt::UserRole, i);
            item->setToolTip(strip->files[i]);
            segments->setItem(row, 0, item);
            auto error = new QTableWidgetItem("—");
            if (projection.errors.contains(i) && otherEnd.errors.contains(i)) {
                double value = std::max(projection.errors.value(i), otherEnd.errors.value(i));
                error->setText(QString::number(value, 'f', 2) + " px");
                error->setForeground(value < 1 ? green : value < 2 ? gold : QColor("#ff7373"));
            }
            segments->setItem(row, 1, error);
            if (i == activePhoto)
                segments->selectRow(row);
        }
    }
    void refresh(bool focus) {
        auto point = current();
        projection = {};
        otherEnd = {};
        if (point && hasAT()) {
            projection = predictGround(*point, atlas->scene, poses, epsg, scale());
            if (scale() && ends.size() == 2)
                otherEnd = predictGround(ends[1], atlas->scene, poses, epsg, true);
        }
        coords->setText(!epsg ? "任意坐标系"
                              : QString("EPSG %1").arg(epsg) +
                                    (vertical ? QString(" / %1").arg(vertical) : ""));
        usePos->setEnabled(epsg > 0);
        if (!scale()) {
            showError(rms, projection.rms, 1., 2., "px");
            double tol = point ? std::hypot(point->xy, point->z) : .005;
            showError(distance, projection.distance, std::max(.03, tol * 2), std::max(.1, tol * 5), "m");
        } else {
            std::optional<double> err;
            if (projection.rms && otherEnd.rms)
                err = std::max(*projection.rms, *otherEnd.rms);
            showError(rms, err, 1., 2., "px");
            std::optional<double> diff;
            if (err && atlas->scene.unit == "m" && length->value() > 0)
                diff = std::abs(cv::norm(*projection.world - *otherEnd.world) - length->value());
            showError(distance, diff, .03, .10, "m");
        }
        tip->setText(scale() ? (!point ? "点击「添加」，在至少两张照片上标出同一对端点。"
                                : start ? "左键标记终点 E，右键取消本次绘制。"
                                        : "左键依次标记 S、E，再次单击可重画。")
                     : !point   ? "请导入像控点或点击「＋」新增点，然后选择照片。"
                     : !hasAT() ? "尚无空三结果，可先手动刺点或点击「空三」。"
                     : point->uv.size() < 2 ? "单击同一实物点，至少在两张有视差的照片上标记。"
                     : !projection.rms ? "刺点未有效交会，请检查照片定位和视差。"
                                       : "请复核蓝色预测位置与绿色刺点的偏差。");
        assist->setEnabled(hasAT());
        useAT->setEnabled(hasAT());
        detect->setEnabled(hasAT() && point);
        optimize->setEnabled(point);
        reportButton->setEnabled(!batch.isEmpty());
        orderPhotos();
        showMarks();
        if (scale())
            listSegments();
        if (focus && !previewPanel->isHidden() && activePhoto == loadedId)
            photo->focusPin(false);
    }
    int loadedId = -1;
    void loadPicture() {
        if (activePhoto < 0 || previewPanel->isHidden())
            return;
        photo->cancelGesture();
        caption->setText(QFileInfo(strip->files[activePhoto]).fileName());
        caption->setToolTip(strip->files[activePhoto]);
        if (loadedId == activePhoto && !photo->image.isNull()) {
            photo->focusPin(true);
            return;
        }
        photo->image = {};
        photo->message = "正在读取原片…";
        photo->update();
        loadedId = -1;
        if (loading >= 0)
            return;
        loading = activePhoto;
        loader.setFuture(
            QtConcurrent::run([file = strip->files[loading]] { return decodePicture(file, 0); }));
    }
    void choose(int id) {
        if (id < 0 || id >= strip->files.size())
            return;
        start.reset();
        activePhoto = id;
        if (!strip->ids.contains(id)) {
            QSignalBlocker lock(filter);
            filter->setCurrentIndex(0);
        }
        previewPanel->show();
        orderPhotos();
        showMarks();
        if (scale())
            listSegments();
        loadPicture();
        photo->setFocus();
    }
    void stepPhoto(int delta) {
        int n = strip->ids.size();
        if (n)
            choose(strip->ids[(std::max(0, int(strip->ids.indexOf(activePhoto))) + delta + n) % n]);
    }
    void stepPoint(int delta) {
        if (scale() || points.empty())
            return;
        int n = points.size();
        table->setCurrentCell((table->currentRow() + delta + n) % n, 0,
                              QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
    }
    void mark(QPointF uv) {
        if (!current()) {
            tip->setText(scale() ? "请先添加缩放约束" : "请先选择像控点");
            return;
        }
        if (activePhoto < 0 || activePhoto != loadedId)
            return;
        QString id = QString::number(activePhoto);
        auto &p = *current();
        if (scale()) {
            if (!start) {
                start = uv;
                refresh(false);
                return;
            }
            require(QLineF(uv, *start).length() > .0001, "起点与终点不能重合");
            p.uv[id] = Array{start->x(), start->y()};
            ends[1].uv[id] = Array{uv.x(), uv.y()};
            start.reset();
        } else {
            p.uv[id] = Array{uv.x(), uv.y()};
            p.automatic.remove(id);
            fillRow(table->currentRow());
        }
        changed();
        refresh(false);
        if (!scale() && (assist->isChecked() || target->isChecked()) && hasAT())
            recognize(true);
    }
    void clearPins(bool all) {
        if (!current())
            return;
        if (all && QMessageBox::question(this, "删除所有刺点", "清除当前点在所有照片上的标记？") !=
                       QMessageBox::Yes)
            return;
        if (!all && start) {
            start.reset();
            refresh(false);
            return;
        }
        auto clear = [&](GroundPoint &p) {
            if (all) {
                p.uv = {};
                p.automatic = {};
            } else {
                auto id = QString::number(activePhoto);
                p.uv.remove(id);
                p.automatic.remove(id);
            }
        };
        clear(*current());
        if (scale())
            clear(ends[1]);
        else
            fillRow(table->currentRow());
        changed();
        refresh(false);
    }
    void recognize(bool implicit) {
        require(!scale() && current() && hasAT(), "请先完成空三并选中像控点");
        auto &p = *current();
        bool targets = target->isChecked();
        if (targets && ((!epsg && !p.wgs) || !atlas->scene.epsg ||
                        (atlas->scene.stats["POS 数量"].toInt() == 0 &&
                         atlas->scene.stats["像控联合 POS 数量"].toInt() == 0))) {
            tip->setText("自动像控需要带 POS 的空三和可定位的点。任意坐标系请导入对应 WGS 84 坐标。");
            return;
        }
        if (!targets && p.uv.empty()) {
            tip->setText("请先手动刺一张照片，再进行辅助刺点。");
            return;
        }
        QList<int> ids = projection.pixels.keys();
        auto score = [&](int id) { return QLineF(projection.pixels[id], QPointF(.5, .5)).length(); };
        std::sort(ids.begin(), ids.end(), [&](int a, int b) { return score(a) < score(b); });
        ids.removeIf([&](int i) { return p.uv.contains(QString::number(i)); });
        int needed = limit->value() - p.uv.size();
        if (needed <= 0) {
            tip->setText("已达到识别数量，可调整数量后继续。");
            return;
        }
        if (ids.isEmpty()) {
            tip->setText("当前点没有其他可用投影，请检查坐标或继续手动刺点。");
            return;
        }
        auto gray = [&](int i) {
            cv::Mat out;
            cv::cvtColor(photoBgr(strip->files[i], targets ? 5200 : 2400), out, cv::COLOR_BGR2GRAY);
            return out;
        };
        vector<cv::Mat> templates;
        if (!targets) {
            for (auto key : p.uv.keys()) {
                int i = key.toInt();
                if (p.automatic.contains(key) || !poses.contains(i))
                    continue;
                auto tile = groundPatch(gray(i), pinUV(p.uv, i), 12);
                if (tile.empty())
                    continue;
                cv::Scalar mean, dev;
                cv::meanStdDev(tile, mean, dev);
                if (dev[0] >= 6)
                    templates.push_back(tile);
                if (templates.size() == 4)
                    break;
            }
            if (templates.empty()) {
                tip->setText("参考纹理不足，请在清晰的照片上手动刺点。");
                return;
            }
        }
        Json additions;
        QProgressDialog progress(targets ? "识别黑白对角靶标" : "匹配同名点", "取消", 0, ids.size(),
                                 this);
        progress.setWindowModality(Qt::WindowModal);
        progress.setMinimumDuration(100);
        progress.setAutoClose(false);
        int done = 0;
        for (auto i : ids) {
            progress.setValue(done++);
            if (progress.wasCanceled())
                return;
            auto g = gray(i);
            auto uv = targets ? diagonalTarget(g, projection.pixels[i], 85)
                              : matchGround(g, projection.pixels[i], templates);
            if (uv)
                additions[QString::number(i)] = Array{uv->x(), uv->y()};
            if (additions.size() >= needed)
                break;
        }
        progress.close();
        if (additions.empty()) {
            tip->setText("没有可靠匹配，已保留手动刺点。");
            return;
        }
        if (!implicit && QMessageBox::question(
                             this, "确认刺点",
                             QString("找到 %1 个匹配位置，添加后请逐张核查。").arg(additions.size())) !=
                             QMessageBox::Yes)
            return;
        for (auto key : additions.keys()) {
            p.uv[key] = additions[key];
            p.automatic[key] = true;
        }
        changed();
        fillRow(table->currentRow());
        refresh(false);
        tip->setText(QString("自动添加 %1 张，请逐张复核。单击可改为手动刺点。").arg(additions.size()));
    }
    QPointF screen(const Frame &f, V v) const {
        auto p = f.project(v);
        return {p[0], p[1]};
    }
    std::optional<V> location(int index) {
        if (index == table->currentRow() && projection.world)
            return projection.world;
        if (atlas->scene.unit == "m" && epsg == atlas->scene.epsg)
            return points[index].xyz - atlas->scene.origin;
        return {};
    }
    void paintAT(QPainter &p, const Frame &f) {
        p.save();
        p.setRenderHint(QPainter::Antialiasing);
        auto point = current();
        if (atlas->cameras)
            for (auto it = poses.cbegin(); it != poses.cend(); ++it) {
                auto xy = screen(f, it->eye);
                bool used = point && point->uv.contains(QString::number(it.key()));
                auto color = it.key() == activePhoto ? gold : used ? green : blue;
                if (projection.world && (used || it.key() == activePhoto)) {
                    p.setPen(QPen(color, 1));
                    p.drawLine(xy, screen(f, *projection.world));
                }
                p.setPen(Qt::black);
                p.setBrush(color);
                p.drawEllipse(xy, 4, 4);
            }
        if (scale()) {
            if (projection.world && otherEnd.world) {
                p.setPen(QPen(gold, 2));
                p.drawLine(screen(f, *projection.world), screen(f, *otherEnd.world));
                p.drawText(screen(f, *projection.world), "S");
                p.drawText(screen(f, *otherEnd.world), "E");
            }
        } else {
            // Draw the selected label first. At overview zoom several survey
            // marks can be closer to each other than the width of their names.
            QRegion occupied;
            int selected = table->currentRow();
            auto draw = [&](int i) {
                auto v = location(i);
                if (!v)
                    return;
                auto pos = screen(f, *v);
                if (!QRectF(atlas->rect()).contains(pos))
                    return;
                auto c = i == selected ? gold : green;
                cross(p, pos, c, i == selected ? 10 : 6, true);
                auto text = p.fontMetrics().elidedText(points[i].name, Qt::ElideRight, 124);
                auto size = p.fontMetrics().size(Qt::TextSingleLine, text) + QSize(10, 4);
                for (auto d : {QPoint(12, -size.height()), QPoint(-size.width() - 12, -size.height()),
                               QPoint(12, 5), QPoint(-size.width() - 12, 5)}) {
                    QRect box(pos.toPoint() + d, size);
                    if (!atlas->rect().contains(box) || occupied.intersects(box))
                        continue;
                    p.fillRect(box, QColor(10, 14, 22, 216));
                    p.setPen(c);
                    p.drawText(box, Qt::AlignCenter, text);
                    occupied += box.adjusted(-2, -2, 2, 2);
                    break;
                }
            };
            if (selected >= 0 && selected < points.size())
                draw(selected);
            for (int i = 0; i < points.size(); ++i)
                if (i != selected)
                    draw(i);
        }
        p.restore();
    }
    bool selectAT(QPointF xy, const Frame &f) {
        int nearest = -1;
        double threshold = 10;
        if (!scale()) {
            for (int i = 0; i < points.size(); ++i)
                if (auto v = location(i)) {
                    double d = QLineF(screen(f, *v), xy).length();
                    if (d < threshold) {
                        nearest = i;
                        threshold = d;
                    }
                }
            if (nearest >= 0) {
                table->setCurrentCell(nearest, 0);
                return true;
            }
        }
        if (atlas->cameras)
            for (auto it = poses.cbegin(); it != poses.cend(); ++it) {
                auto d = QLineF(xy, screen(f, it->eye)).length();
                if (d < threshold) {
                    nearest = it.key();
                    threshold = d;
                }
            }
        if (nearest >= 0)
            choose(nearest);
        return nearest >= 0;
    }
    void openBatch(QString root) {
        poses.clear();
        batch.clear();
        if (!root.isEmpty() && QFileInfo::exists(path(root, "sparse.ply")) &&
            load(path(root, "settings.json"))["photos"].toArray() == config["photos"].toArray()) {
            atlas->display(root, "sparse.ply");
            QHash<QString, int> index;
            for (int i = 0; i < strip->files.size(); ++i)
                index.insert(strip->files[i], i);
            for (const auto &f : atlas->scene.cameras)
                if (index.contains(f.file))
                    poses.insert(index.value(f.file), f);
            if (hasAT())
                batch = root;
        }
        atlas->setVisible(hasAT());
        empty->setVisible(!hasAT());
        if (hasAT() && points.empty() && ends.empty() && !epsg)
            epsg = atlas->scene.epsg;
        atButton->setText(hasAT() ? "重新空三" : "空三");
        const bool joint = hasAT() && QFileInfo(path(root, "observations.bin")).size() > 0;
        useAT->setToolTip(!hasAT() ? "请先运行空三"
                          : joint
                              ? "复用当前同名点观测，像控点参与联合平差"
                              : "当前批次缺少同名点观测，复用时仅做加权配准。可取消勾选重新计算空三。");
    }
    static Array serialize(const QList<GroundPoint> &list) {
        Array data;
        for (auto &p : list)
            data.append(p.json());
        return data;
    }
    Json draft(bool pending) const {
        return {{"points", serialize(points)},
                {"ends", serialize(ends)},
                {"scale", scale()},
                {"distance", length->value()},
                {"epsg", epsg},
                {"vertical", vertical},
                {"useAT", useAT->isChecked()},
                {"usePos", usePos->isChecked()},
                {"assist", assist->isChecked()},
                {"target", target->isChecked()},
                {"limit", limit->value()},
                {"pending", pending}};
    }
    void saveDraft() {
        if (points.isEmpty() && ends.isEmpty() && config["gcp"].toArray().isEmpty())
            config.remove("controlDraft");
        else
            config["controlDraft"] = draft(true);
        persist(config);
        dirty = false;
        stat->setText("已保存草稿");
    }
    Json applySettings() {
        const auto &list = scale() ? ends : points;
        QSet<QString> names;
        int controls = 0;
        for (auto &p : list) {
            require(!p.name.isEmpty() && !names.contains(p.name), "名称不能为空或重复");
            names.insert(p.name);
            require(p.uv.size() >= 2, p.name + " 尚未完成两张有效刺点，可以先保存草稿");
            if (!p.check)
                ++controls;
        }
        if (!list.isEmpty() && scale())
            require(list.size() == 2 && length->value() > 0, "请为缩放约束输入实际距离");
        if (!list.isEmpty() && !scale()) {
            require(controls >= 3, "至少需要三个不共线的控制点，可以先保存草稿");
            vector<V> known;
            for (auto &p : list)
                if (!p.check)
                    known.push_back(p.xyz);
            fit(known, known);
        }
        Json next = config;
        next["controlDraft"] = draft(false);
        next["gcp"] = serialize(list);
        next["baseline"] = scale() && !list.empty() ? length->value() : 0.;
        next["applyScale"] = scale() && !list.empty();
        next["gcpUsePos"] = !list.empty() && !scale() && epsg > 0 && usePos->isChecked();
        if (!scale() && !list.empty()) {
            next["epsg"] = epsg;
            next["verticalOut"] = vertical;
            next["gps"] = next["gcpUsePos"];
        }
        if (next["gcp"] != config["gcp"] || next["baseline"] != config["baseline"] ||
            next["applyScale"].toBool() != config["applyScale"].toBool() ||
            next["gcpUsePos"].toBool() != config["gcpUsePos"].toBool() ||
            next["epsg"] != config["epsg"] || next["verticalOut"] != config["verticalOut"]) {
            if (!config["roi"].toArray().isEmpty() || !config["meshRoi"].toArray().isEmpty() ||
                !config["water"].toArray().isEmpty()) {
                require(QMessageBox::question(this, "更新坐标基准",
                                              "应用新约束会清除当前的重建范围和水面范围，继续？") ==
                            QMessageBox::Yes,
                        "已取消，原有范围未修改");
                for (auto key : {"roi", "meshRoi", "water"})
                    next.remove(key);
            }
        }
        return next;
    }
    void runAT(bool withPoints) {
        auto next = withPoints ? applySettings() : config;
        if (withPoints && !scale() && hasAT() && useAT->isChecked() &&
            QFileInfo(path(batch, "observations.bin")).size() <= 0 && poses.size() <= 240) {
            auto answer = QMessageBox::question(
                this, "旧空三批次",
                "当前批次没有同名点观测。重新计算空三并进行联合平差？选择“否”仅复用当前结果做加权配准。",
                QMessageBox::Yes | QMessageBox::No | QMessageBox::Cancel);
            if (answer == QMessageBox::Cancel)
                return;
            if (answer == QMessageBox::Yes) {
                useAT->setChecked(false);
                next["controlDraft"] = draft(false);
            }
        }
        saveDraft();
        if (!withPoints) {
            next.remove("gcp");
            next.remove("baseline");
            if (!next["gps"].toBool(true))
                next.remove("verticalOut");
        }
        next["atOnly"] = true;
        next["workers"] = QSettings().value("workers", 6).toInt();
        next.remove("controlDraft");
        std::atomic_bool stop{false};
        QProgressDialog progress(withPoints ? "正在优化空三" : "正在计算空三", "取消", 0, 100, this);
        progress.setMinimumWidth(440);
        progress.setWindowModality(Qt::WindowModal);
        progress.setAutoClose(false);
        progress.setAutoReset(false);
        progress.setValue(0);
        QFutureWatcher<QString> done;
        QString newBatch;
        Job job{folder, next, &stop, [&](int n, QString message) {
                    QMetaObject::invokeMethod(
                        &progress,
                        [&, n, message] {
                            progress.setLabelText(message);
                            progress.setValue(n);
                        },
                        Qt::QueuedConnection);
                }};
        if (withPoints && useAT->isChecked() && hasAT())
            job.controlAT = batch;
        connect(&done, &QFutureWatcher<QString>::finished, &progress, &QDialog::accept);
        connect(&progress, &QProgressDialog::canceled, &progress, [&] { stop = true; });
        done.setFuture(QtConcurrent::run([&]() -> QString {
            try {
                newBatch = run(job)["任务标识"].toString();
                return {};
            } catch (const std::exception &e) {
                return QString::fromUtf8(e.what());
            }
        }));
        progress.exec();
        if (!done.isFinished())
            stop = true;
        done.waitForFinished();
        auto problem = done.result();
        require(problem.isEmpty(), problem);
        if (withPoints) {
            const auto settingsBeforeRun = config;
            config = next;
            config.remove("atOnly");
            if (settingsBeforeRun.contains("workers"))
                config["workers"] = settingsBeforeRun["workers"];
            else
                config.remove("workers");
            config["controlDraft"] = draft(false);
            persist(config);
        }
        completed = true;
        openBatch(path(folder, "runs/" + newBatch));
        refresh(true);
        stat->setText(!withPoints                                       ? "空三完成"
                      : scale()                                         ? "已定标"
                      : atlas->scene.stats.contains("联合平差同名观测") ? "已联合平差"
                                                                        : "已加权配准");
        stat->setToolTip(atlas->scene.stats["像控点优化方法"].toString());
    }
    void createViewer(QVBoxLayout *main) {
        auto upper = new QSplitter(Qt::Horizontal);
        main->addWidget(upper, 1);
        previewPanel->setObjectName("panel");
        auto preview = new QVBoxLayout(previewPanel);
        zoom->setRange(0, 1000);
        zoom->setFixedWidth(88);
        photo->zoomed = [this](double scale) {
            QSignalBlocker block(zoom);
            zoom->setValue(qRound((std::log2(scale) + 9) * 1000. / 14));
            scaleText->setText(QString::number(100 * scale, 'f', scale < .1 ? 1 : 0) + "%");
        };
        connect(zoom, &QSlider::valueChanged, this,
                [this](int z) { photo->magnify(std::exp2(14. * z / 1000 - 9)); });
        erase = button("删除", [this] { clearPins(false); }, "flat");
        erase->setToolTip("删除当前照片的刺点  Delete");
        erase->setAccessibleName("删除本片刺点");
        preview->addLayout(row({label("图片预览"), erase,
                                button(
                                    "−", [this] { photo->step(.8); }, "flat"),
                                zoom,
                                button(
                                    "＋", [this] { photo->step(1.25); }, "flat"),
                                scaleText,
                                button(
                                    "适应", [this] { photo->fit(); }, "flat"),
                                button(
                                    "×",
                                    [this] {
                                        start.reset();
                                        previewPanel->hide();
                                    },
                                    "flat")}));
        caption->setAlignment(Qt::AlignCenter);
        caption->setMinimumWidth(10);
        caption->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        preview->addWidget(caption);
        preview->addWidget(photo, 1);
        preview->addLayout(row({button(
                                    "‹", [this] { stepPhoto(-1); }, "flat"),
                                photoError, button("›", [this] { stepPhoto(1); }, "flat")}));
        photo->hit = [this](QPointF uv) { mark(uv); };
        photo->cancel = [this] {
            start.reset();
            refresh(false);
        };
        connect(&loader, &QFutureWatcher<QImage>::finished, this, [this] {
            int id = loading;
            loading = -1;
            if (id != activePhoto) {
                loadPicture();
                return;
            }
            loadedId = id;
            photo->image = loader.result();
            photo->message = "无法读取照片，请检查路径和格式";
            photo->focusPin(false);
            photo->update();
        });
        upper->addWidget(previewPanel);
        auto space = new QWidget;
        auto right = new QVBoxLayout(space);
        right->setContentsMargins(2, 2, 2, 2);
        right->addLayout(row({label("空三"),
                              button(
                                  "相机",
                                  [this] {
                                      atlas->cameras = !atlas->cameras;
                                      atlas->update();
                                  },
                                  "flat"),
                              button(
                                  "俯视", [this] { atlas->top(); }, "flat"),
                              button("复位", [this] { atlas->reset(); }, "flat")}));
        empty->setWordWrap(true);
        empty->setAlignment(Qt::AlignCenter);
        empty->setMinimumWidth(60);
        empty->setStyleSheet("color:#aab2bd;background:#17191c;");
        right->addWidget(empty, 1);
        right->addWidget(atlas, 1);
        atlas->setObjectName("atOverview");
        atlas->atOverlay = [this](auto &p, auto &f) { paintAT(p, f); };
        atlas->atSelect = [this](auto xy, auto &f) { return selectAT(xy, f); };
        upper->addWidget(space);
        upper->setChildrenCollapsible(false);
        upper->setStretchFactor(0, 3);
        upper->setStretchFactor(1, 2);
        upper->setSizes({600, 400});
        previewPanel->hide();
        auto library = new QWidget;
        library->setObjectName("panel");
        auto bottom = new QVBoxLayout(library);
        main->addWidget(library);
        filter->setObjectName("gcpFilter");
        order->setObjectName("gcpSort");
        total->setMinimumWidth(144);
        auto clear = button("删除所有刺点", [this] { clearPins(true); }, "flat");
        bottom->addLayout(row({total, clear, filter, order}));
        auto countBox = new QWidget;
        auto line = new QHBoxLayout(countBox);
        line->setContentsMargins(0, 0, 0, 0);
        limit->setRange(2, 200);
        limit->setFixedWidth(75);
        line->addWidget(label("识别数量"));
        line->addWidget(limit);
        detect = button("识别并复核", [this] { recognize(false); }, "flat");
        assist->setToolTip("有空三成果时，手工刺一张后从其他照片匹配同名点");
        target->setToolTip("根据已知点的位置搜索黑白对角靶标，建议尺寸大于 20 像素");
        auto keys = label("← → 切照片    ↑ ↓ 切点", "fine");
        keys->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        bottom->addLayout(row({assist, countBox, detect, keys}));
        strip->overlay = [this](int id) { return overlay(id); };
        strip->choose = [this](int id) { choose(id); };
        bottom->addWidget(strip);
        connect(filter, &QComboBox::currentIndexChanged, this, [this] { refresh(false); });
        connect(order, &QComboBox::currentIndexChanged, this, [this] { refresh(false); });
        auto legend = row({label("●  手动准星"), label("●  预测位置"), label("●  已刺点"),
                           label("左键刺点 / 拖动平移 / 滚轮缩放", "fine")});
        int index = 0;
        for (auto c : {gold, blue, green})
            legend->itemAt(index++)->widget()->setStyleSheet("color:" + c.name());
        main->addLayout(legend);
    }
    void createPanel(QHBoxLayout *layout) {
        auto side = new QWidget;
        side->setObjectName("sidebar");
        side->setFixedWidth(width() >= 1450 ? 365 : 330);
        layout->addWidget(side);
        auto right = new QVBoxLayout(side);
        right->setContentsMargins(14, 12, 14, 12);
        auto title = label("像控点和约束");
        title->setStyleSheet("font-size:16px;font-weight:600");
        right->addLayout(row({button("‹", [this] { reject(); }, "flat"), title, stat}));
        auto scroll = new QScrollArea;
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        auto contents = new QWidget;
        contents->setObjectName("sidebar");
        scroll->setWidget(contents);
        auto column = new QVBoxLayout(contents);
        column->setContentsMargins(0, 0, 5, 0);
        right->addWidget(scroll, 1);
        mode->setObjectName("constraintMode");
        column->addLayout(row({label("模型约束方式"), mode}));
        column->addLayout(row({label("像控点坐标系", "fine"), coords}));
        auto pointList = new QVBoxLayout(pointPane);
        pointList->setContentsMargins(0, 0, 0, 0);
        remove = button("−", [this] { dropPoints(); });
        remove->setToolTip("删除选中点  Delete");
        auto add = button("＋", [this] { addPoint(); });
        add->setToolTip("新增像控点");
        add->setAccessibleName("新增像控点");
        add->setObjectName("gcpAdd");
        add->setFixedWidth(42);
        remove->setFixedWidth(42);
        auto importButton = button("导入像控点", [this] { importPoints(); });
        pointList->addLayout(row({importButton, add, remove}));
        pointList->addWidget(table);
        auto form = new QFormLayout(details);
        details->setObjectName("inset");
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setContentsMargins(10, 8, 10, 8);
        form->setSpacing(5);
        name->setObjectName("gcpName");
        form->addRow("名称", name);
        form->addRow("类型", role);
        QStringList labels{"X/E", "Y/N", "Z/U", "水平精度", "垂直精度"};
        for (int k = 0; k < 5; ++k) {
            auto box = values[k] = new QDoubleSpinBox;
            box->setObjectName(QString("gcpField%1").arg(k));
            box->setDecimals(k < 3 ? 6 : 5);
            box->setRange(k < 3 ? -1.e9 : .00001, k < 3 ? 1.e9 : 10000.);
            box->setButtonSymbols(QAbstractSpinBox::NoButtons);
            box->setKeyboardTracking(false);
            box->setSingleStep(k < 3 ? .01 : .001);
            if (k >= 3)
                box->setSuffix("  m");
            form->addRow(labels[k], box);
            connect(box, &QDoubleSpinBox::valueChanged, this, [this] { edit(); });
        }
        connect(name, &QLineEdit::textEdited, this, [this] { edit(); });
        connect(role, &QComboBox::currentIndexChanged, this, [this] { edit(); });
        pointList->addWidget(details);
        column->addWidget(pointPane);
        auto segment = new QVBoxLayout(scalePane);
        segment->setContentsMargins(0, 0, 0, 0);
        segment->addLayout(
            row({label("缩放约束"),
                 button("添加",
                        [this] {
                            if (ends.empty()) {
                                GroundPoint a, b;
                                a.name = "S";
                                b.name = "E";
                                ends << a << b;
                                changed();
                            }
                            refresh(true);
                            if (activePhoto >= 0)
                                choose(activePhoto);
                        }),
                 button("移除", [this] {
                     if (!ends.empty() &&
                         QMessageBox::question(this, "移除约束", "移除两端点和全部约束线？") ==
                             QMessageBox::Yes) {
                         ends.clear();
                         start.reset();
                         length->setValue(0);
                         changed();
                         refresh(false);
                     }
                 })}));
        segments->setHorizontalHeaderLabels({"约束照片", "端点误差"});
        segments->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        segments->setColumnWidth(1, 90);
        segments->verticalHeader()->hide();
        segments->setEditTriggers(QAbstractItemView::NoEditTriggers);
        segments->setSelectionBehavior(QAbstractItemView::SelectRows);
        segments->setSelectionMode(QAbstractItemView::SingleSelection);
        segments->setMaximumHeight(200);
        segments->setToolTip("点击照片名返回原片。误差显示 S 和 E 中较大的重投影误差。");
        segment->addWidget(segments);
        connect(segments, &QTableWidget::cellClicked, this,
                [this](int row, int) { choose(segments->item(row, 0)->data(Qt::UserRole).toInt()); });
        length->setRange(0, 1.e6);
        length->setDecimals(5);
        length->setSuffix(" m");
        length->setObjectName("scaleDistance");
        segment->addLayout(row({label("输入距离"), length}));
        auto scope = label(
            "在至少两张照片上按相同顺序标记 S 和 E。优化会以 S 为基点调整比例，可能改变与 POS 的偏差。",
            "fine");
        scope->setWordWrap(true);
        segment->addWidget(scope);
        column->addWidget(scalePane);
        rms->setObjectName("reprojectionError");
        distance->setObjectName("worldError");
        rms->setToolTip("按空三解算影像像素计算，低于 1 px 为绿色，达到 2 px 为红色");
        distance->setToolTip("与点坐标的三维距离。阈值根据输入精度设置，最小为 0.03、0.10 米");
        auto errorTitle = label("三维点误差");
        right->addLayout(row({label("重投影误差"), rms}));
        right->addLayout(row({errorTitle, distance}));
        rms->setAlignment(Qt::AlignRight);
        distance->setAlignment(Qt::AlignRight);
        tip->setWordWrap(true);
        tip->setObjectName("fine");
        tip->setMinimumHeight(40);
        column->addWidget(tip);
        column->addStretch();
        right->addWidget(target);
        right->addWidget(useAT);
        right->addWidget(usePos);
        reportButton = button(
            "质量报告  ↗",
            [this] {
                require(QDesktopServices::openUrl(QUrl::fromLocalFile(path(batch, "quality.pdf"))),
                        "无法打开质量报告");
            },
            "flat");
        right->addLayout(row({reportButton, button("保存草稿", [this] { saveDraft(); })}));
        atButton = button("空三", [this] { runAT(false); });
        optimize = button("优化", [this] { runAT(true); }, "primary");
        optimize->setToolTip("应用当前约束并创建新的空三批次，不覆盖原批次");
        right->addLayout(row({atButton, optimize}));
        auto saveButton = button("保存并返回", [this] {
            if (dirty || config["controlDraft"].toObject()["pending"].toBool()) {
                if (current() &&
                    (scale() ? length->value() <= 0 || current()->uv.size() < 2
                             : std::count_if(points.begin(), points.end(),
                                             [](auto &p) { return !p.check && p.uv.size() >= 2; }) < 3 ||
                                   std::any_of(points.begin(), points.end(),
                                               [](auto &p) { return p.uv.size() < 2; }))) {
                    saveDraft();
                } else {
                    config = applySettings();
                    persist(config);
                }
            }
            accept();
        });
        right->addWidget(saveButton);
        connect(mode, &QComboBox::currentIndexChanged, this, [this, errorTitle] {
            errorTitle->setText(scale() ? "距离差" : "三维点误差");
            changed();
            useMode();
        });
        connect(length, &QDoubleSpinBox::valueChanged, this, [this] {
            changed();
            refresh(false);
        });
        connect(table, &QTableWidget::currentCellChanged, this, [this](int row, int, int prev, int) {
            if (row != prev)
                selectPoint();
        });
        connect(limit, &QSpinBox::valueChanged, this, [this] { changed(); });
        for (auto box : {assist, target, useAT, usePos})
            connect(box, &QCheckBox::toggled, this, [this, box](bool on) {
                changed();
                if (on && box == assist)
                    target->setChecked(false);
                if (on && box == target)
                    assist->setChecked(false);
            });
    }
    void shortcuts() {
        for (int delta : {-1, 1}) {
            auto shift = [this, delta] { stepPoint(delta); };
            for (auto mod : {Qt::NoModifier, Qt::ControlModifier}) {
                auto shortcut = new QShortcut(
                    QKeySequence(QKeyCombination(mod, delta < 0 ? Qt::Key_Up : Qt::Key_Down)), this);
                connect(shortcut, &QShortcut::activated, this, shift);
            }
            auto next = new QShortcut(QKeySequence(delta < 0 ? Qt::Key_Left : Qt::Key_Right), this);
            connect(next, &QShortcut::activated, this, [this, delta] { stepPhoto(delta); });
        }
        for (auto w : QList<QWidget *>{table, strip, photo}) {
            auto key = new QShortcut(QKeySequence::Delete, w);
            key->setContext(Qt::WidgetShortcut);
            connect(key, &QShortcut::activated, this, [this, w] {
                if (w == table)
                    dropPoints();
                else
                    clearPins(false);
            });
        }
        connect(new QShortcut(QKeySequence::Save, this), &QShortcut::activated, this,
                [this] { guarded(this, [this] { saveDraft(); }); });
        for (auto btn : findChildren<QPushButton *>())
            btn->setAutoDefault(false);
    }

  public:
    std::function<void(Json)> persist;
    bool completed = false;
    GroundEditor(QWidget *owner, Json settings, QString project, QString lastBatch)
        : QDialog(owner), config(settings), folder(project) {
        setWindowTitle("像控点和约束  ·  " + settings["name"].toString());
        setObjectName("groundEditor");
        resize(owner->size()
                   .expandedTo({1100, 720})
                   .boundedTo(owner->screen()->availableGeometry().size()));
        setWindowFlag(Qt::WindowMaximizeButtonHint);
        setStyleSheet(R"(
          QDialog#groundEditor{background:#101113;}
          QWidget#sidebar,QWidget#panel{background:#24272b;border-radius:7px;}
          QWidget#inset{background:#303338;border-radius:5px;}
          QTableWidget#gcpList{background:#2e3135;border:0;selection-background-color:#364d64;}
          QHeaderView::section{color:#bec7d0;background:#30353b;border:0;padding:4px;}
          QLineEdit,QDoubleSpinBox,QComboBox,QSpinBox{min-height:19px;background:#17191c;padding:4px 6px;}
          QPushButton{padding:5px 8px;}
          QPushButton#primary{background:#087cf8;color:white;}
          QPushButton#flat{color:#67afff;background:transparent;border:0;}
          QPushButton:disabled{color:#818896;}
          QCheckBox{padding:2px;}
          QLabel#fine{color:#acb7c2;}
          QScrollBar:horizontal{height:9px;}
        )");
        strip->files = settings["photos"].toVariant().toStringList();
        auto layout = new QHBoxLayout(this);
        layout->setContentsMargins(8, 8, 8, 8);
        auto center = new QVBoxLayout;
        layout->addLayout(center, 1);
        createViewer(center);
        createPanel(layout);
        shortcuts();
        QScopedValueRollback<bool> lock(syncing, true);
        auto draft = settings["controlDraft"].toObject();
        epsg = draft["epsg"].toInt(config["epsg"].toInt());
        vertical = draft["vertical"].toInt(config["verticalOut"].toInt());
        auto read = [&](Array list) {
            QList<GroundPoint> out;
            for (auto item : list)
                out.append(GroundPoint::read(item.toObject()));
            return out;
        };
        if (!draft.isEmpty()) {
            points = read(draft["points"].toArray());
            ends = read(draft["ends"].toArray());
        } else if (settings["baseline"].toDouble() > 0)
            ends = read(settings["gcp"].toArray());
        else
            points = read(settings["gcp"].toArray());
        if (ends.size() != 2)
            ends.clear();
        openBatch(lastBatch);
        mode->setCurrentIndex(draft["scale"].toBool(!ends.isEmpty()) ? 1 : 0);
        length->setValue(draft["distance"].toDouble(config["baseline"].toDouble()));
        usePos->setChecked(draft["usePos"].toBool(config["gps"].toBool(true)));
        useAT->setChecked(draft["useAT"].toBool(true));
        assist->setChecked(draft["assist"].toBool());
        target->setChecked(draft["target"].toBool());
        limit->setValue(draft["limit"].toInt(9));
        refreshTable(0);
        useMode();
        stat->setText(draft["pending"].toBool() ? "草稿" : QString());
        stat->setObjectName("fine");
        if (!hasAT() && activePhoto >= 0)
            choose(activePhoto);
    }
    void reject() override {
        if (start) {
            start.reset();
            refresh(false);
            return;
        }
        if (dirty) {
            try {
                saveDraft();
            } catch (const std::exception &e) {
                QMessageBox::warning(this, "保存草稿失败", QString::fromUtf8(e.what()));
                return;
            }
        }
        QDialog::reject();
    }
};
} // namespace

#ifdef MAPPING_GCP_TESTS
void checkGround(QString project, QString screenshot) {
    GroundEditorTest::runChecks<GroundEditor>(project, screenshot);
}
#endif

void Window::controlPoints() {
    require(cfg["type"].toInt() == 0, "仅可见光项目支持像控点与距离约束");
    require(dir != active && state.value(dir) != "排队", "此项目正在处理，请等待完成");
    store();
    require(photos->count() >= 2, "请先添加多张重叠影像");
    GroundEditor editor(this, cfg, dir, runDir);
    editor.persist = [this](Json data) {
        data["modified"] = stamp();
        save(path(dir, "project.json"), data);
        cfg = data;
        QScopedValueRollback<bool> guard(loading, true);
        static_cast<QDoubleSpinBox *>(controls["epsg"])->setValue(cfg["epsg"].toInt());
        if (controls.contains("verticalOut"))
            static_cast<QDoubleSpinBox *>(controls["verticalOut"])->setValue(cfg["verticalOut"].toInt());
        static_cast<QCheckBox *>(controls["gps"])->setChecked(cfg["gps"].toBool(true));
        updateMaterial();
    };
    editor.exec();
    if (editor.completed)
        showResults();
    updateMaterial();
}
} // namespace mg
