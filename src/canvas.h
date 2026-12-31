#pragma once
#include "ui.h"
namespace mg {
// World coordinates have north/up positive. Keep Qt screen coordinates out of project files.
class Canvas : public QWidget {
    QPointF center, last;
    double scale = 1;
    bool pan = false;

  public:
    Canvas() {
        setMinimumSize(420, 310);
        setFocusPolicy(Qt::StrongFocus);
    }
    std::function<void(QPainter &)> draw;
    std::function<void(QPointF, Qt::MouseButton, Qt::KeyboardModifiers)> press;
    std::function<void(QPointF)> move;
    std::function<void()> release;
    QPointF xy(QPointF p) const {
        return QPointF(width() / 2., height() / 2.) +
               QPointF(p.x() - center.x(), center.y() - p.y()) * scale;
    }
    QPointF world(QPointF p) const {
        return center + QPointF(p.x() - width() / 2., height() / 2. - p.y()) / scale;
    }
    void fit(QRectF rect) {
        center = rect.center();
        scale = .86 * std::min(width() / std::max(1.e-7, rect.width()),
                               height() / std::max(1.e-7, rect.height()));
        update();
    }
    int nearest(const QPolygonF &pts, QPointF p, double px = 10) const {
        int idx = -1;
        for (int i = 0; i < pts.size(); ++i) {
            double d = QLineF(p, pts[i]).length() * scale;
            if (d < px) {
                px = d;
                idx = i;
            }
        }
        return idx;
    }
    void polygon(QPainter &p, const QPolygonF &pts, QColor color) const {
        QPolygonF poly;
        for (auto &v : pts)
            poly << xy(v);
        p.setPen(QPen(color, 2));
        auto fill = color;
        fill.setAlpha(45);
        p.setBrush(fill);
        p.drawPolygon(poly);
        p.setBrush(color);
        for (auto &v : poly)
            p.drawEllipse(v, 4, 4);
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#192736"));
        p.setRenderHint(QPainter::Antialiasing);
        if (draw)
            draw(p);
    }
    void mousePressEvent(QMouseEvent *e) override {
        last = e->position();
        pan = e->button() == Qt::MiddleButton;
        if (!pan && press)
            guarded(this, [&] { press(world(last), e->button(), e->modifiers()); });
        update();
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        if (pan)
            center += world(last) - world(e->position());
        else if ((e->buttons() & Qt::LeftButton) && move)
            move(world(e->position()));
        last = e->position();
        update();
    }
    void mouseReleaseEvent(QMouseEvent *) override {
        pan = false;
        if (release)
            guarded(this, release);
        update();
    }
    void wheelEvent(QWheelEvent *e) override {
        auto p = world(e->position());
        scale = std::clamp(scale * (e->angleDelta().y() > 0 ? 1.2 : 1 / 1.2), 1.e-7, 1.e10);
        center += p - world(e->position());
        update();
    }
};
} // namespace mg
