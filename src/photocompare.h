#pragma once
#include <QtWidgets>
namespace mg {
// Both sides always use the same source rectangle. Moving the divider only
// repaints the viewport; it does not resample the whole image or call CUDA.
class PhotoCompare final : public QWidget {
    QImage rendered, reference;
    double split = .5, scale = 0;
    QPointF offset, last;
    bool panning = false;
    double factor() const {
        return scale > 0 ? scale
                         : std::min(width() / double(std::max(1, rendered.width())),
                                    height() / double(std::max(1, rendered.height())));
    }
    QPointF center() const { return QPointF(width() * .5, height() * .5); }
    QPointF bounded(QPointF p) const {
        double a = std::max(0., (factor() * rendered.width() - width()) * .5);
        double b = std::max(0., (factor() * rendered.height() - height()) * .5);
        return {std::clamp(p.x(), -a, a), std::clamp(p.y(), -b, b)};
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#111419"));
        if (rendered.isNull())
            return;
        auto k = factor();
        auto size = QSizeF(rendered.size()) * k;
        QPointF top = center() + bounded(offset) - QPointF(size.width() * .5, size.height() * .5);
        if (k >= 1)
            top = top.toPoint();
        QRectF dest(top, size);
        p.setRenderHint(QPainter::SmoothPixmapTransform, k < 1);
        p.drawImage(dest, rendered);
        if (!reference.isNull()) {
            int x = qRound(std::max(0., dest.left()) + split * (std::min(double(width()), dest.right()) -
                                                                std::max(0., dest.left())));
            p.setClipRect(0, 0, x, height());
            p.drawImage(dest, reference);
            p.setClipping(false);
            if (split > 0 && split < 1) {
                p.setPen(QPen(QColor("#64c6ff"), 2));
                p.drawLine(x, qRound(dest.top()), x, qRound(dest.bottom()));
            }
        }
    }
    void wheelEvent(QWheelEvent *e) override {
        if (rendered.isNull())
            return;
        auto k = factor(),
             fit = std::min(width() / double(rendered.width()), height() / double(rendered.height()));
        auto v = e->position() - center(), o = bounded(offset);
        double next = k * std::pow(1.22, e->angleDelta().y() / 120.);
        if (next <= fit)
            zoom(0);
        else {
            scale = std::min(std::max(8., fit), next);
            offset = bounded(v - (v - o) * (scale / k));
            update();
        }
        e->accept();
    }
    void mousePressEvent(QMouseEvent *e) override {
        if (e->button() == Qt::LeftButton || e->button() == Qt::MiddleButton) {
            panning = true;
            last = e->position();
            setCursor(Qt::ClosedHandCursor);
        }
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        if (!panning)
            return;
        offset = bounded(bounded(offset) + e->position() - last);
        last = e->position();
        update();
    }
    void mouseReleaseEvent(QMouseEvent *) override {
        panning = false;
        setCursor(Qt::OpenHandCursor);
    }
    void mouseDoubleClickEvent(QMouseEvent *) override { zoom(scale > 0 ? 0 : 1); }

  public:
    PhotoCompare() {
        setMinimumSize(320, 180);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        setToolTip("滚轮在鼠标位置缩放，拖动平移，双击切换原尺寸与适配。");
        setCursor(Qt::OpenHandCursor);
    }
    void zoom(double z) {
        scale = z;
        offset = {};
        update();
    }
    void showPair(const QImage &r, const QImage &src, double fraction) {
        if (rendered.size() != r.size())
            zoom(0);
        rendered = r;
        reference = src;
        split = fraction;
        update();
    }
};
} // namespace mg
