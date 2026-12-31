#include "ui.h"
#include <opencv2/imgproc.hpp>
#include <QSettings>
namespace mg {
View::View() {
    setFocusPolicy(Qt::StrongFocus);
    setToolTip("三维视图 · 按住滚轮或 Alt 加左键旋转，左键平移。没有中键时可选择「拖动旋转」。");
    settle.setSingleShot(true);
    settle.setInterval(135);
    connect(&settle, &QTimer::timeout, this, [this] { update(); });
    spin.setInterval(33);
    connect(&spin, &QTimer::timeout, this, [this] {
        yaw += .018;
        update();
    });
}
void View::refreshPins(QString project, QString batch) {
    heatPins.clear();
    if (layer == "Temperature.tif" || layer == "Visible.tif") {
        for (auto v : load(path(project, "marks.json"))["entries"].toArray()) {
            auto m = v.toObject();
            if (m["type"].toInt() != 1 || m["layer"].toString() != "Temperature.tif" ||
                m["run"].toString() != batch || m["points"].toArray().isEmpty())
                continue;
            auto q = vec(m["points"].toArray().first());
            heatPins.append({q[0], q[1]});
        }
    }
    update();
}
void View::display(QString root, QString name, int palette, double lo, double hi, bool raw) {
    spin.stop();
    scene = {};
    renderer.reset();
    estimated.reset();
    faces.clear();
    raster.clear();
    bitmap = {};
    clear();
    heatPins.clear();
    if (name != "Temperature.tif")
        material = {};
    layer = name;
    if (name.endsWith(".tif")) {
        raster = path(root, name);
        bitmap = preview(raster, palette, lo, hi, material);
    } else if (name.startsWith("import/") && name.endsWith(".obj")) {
        scene = inspectionReference(path(root, name), faces);
    } else if (name == "surface.obj") {
        QFile file(path(root, name));
        require(file.open(QFile::ReadOnly), "无法打开网格");
        while (!file.atEnd()) {
            auto tokens = file.readLine(4096).simplified().split(' ');
            if (tokens[0] == "v" && tokens.size() >= 7) {
                Ellipsoid e;
                for (int k = 0; k < 3; ++k) {
                    e.p[k] = tokens[1 + k].toDouble();
                    e.rgb[k] = tokens[4 + k].toDouble();
                }
                require(std::isfinite(cv::norm(e.p)) && std::isfinite(cv::norm(e.rgb)), "无效网格顶点");
                scene.points.push_back(e);
            } else if (tokens[0] == "f" && tokens.size() == 4) {
                cv::Vec3i idx;
                for (int k = 0; k < 3; ++k) {
                    idx[k] = tokens[1 + k].toInt() - 1;
                    require(idx[k] >= 0 && idx[k] < int(scene.points.size()), "无效三角面");
                }
                faces.push_back(idx);
            }
        }
        require(!faces.empty(), "网格为空");
        restore(scene, load(path(root, "scene.json")));
    } else if (!name.isEmpty()) {
        scene = readCloud(path(root, name == edgeFile ? modelName(root) : name));
        bool absolute = scene.stats.contains("LAS 原始颜色");
        if (!absolute || !raw) {
            auto original = scene.origin;
            auto attributes = scene.stats;
            restore(scene, load(path(root, name == "sparse.ply" ? "at.json" : "scene.json")));
            if (absolute) {
                // LAS records use a first-point origin. Rebase their local coordinates
                // before drawing the batch cameras or reporting world coordinates.
                for (auto &point : scene.points)
                    point.p += original - scene.origin;
                for (auto key : attributes.keys())
                    scene.stats[key] = attributes[key];
            }
        }
    }
    if (name == edgeFile) {
        auto visual = std::make_unique<Scene>(scene);
        appendEdges(*visual, root);
        estimated = std::move(visual);
    }
    reset();
}
void View::photo(QString file) {
    spin.stop();
    scene = {};
    renderer.reset();
    estimated.reset();
    raster.clear();
    bitmap = {};
    clear();
    layer = QFileInfo(file).fileName();
    QImageReader reader(file);
    reader.setAutoTransform(true);
    auto size = reader.size();
    if (size.width() > 2200 || size.height() > 2200)
        reader.setScaledSize(size.scaled(2200, 2200, Qt::KeepAspectRatio));
    bitmap = reader.read();
    if (bitmap.isNull())
        bitmap = QStringList{"heic", "heif"}.contains(QFileInfo(file).suffix().toLower())
                     ? fallbackPhoto(file, 2200)
                     : preview(file);
    reset();
}
void View::reset() {
    orbiting = false;
    factor = 1;
    offset = {};
    yaw = 0;
    pitch = 1.22;
    spin.stop();
    if (!scene.points.empty()) {
        // Use quantiles to keep stray triangulations from taking over the viewport.
        V lo, hi;
        for (int k = 0; k < 3; ++k) {
            vector<double> xs;
            size_t step = std::max<size_t>(1, scene.points.size() / 60000);
            for (size_t i = 0; i < scene.points.size(); i += step)
                xs.push_back(scene.points[i].p[k]);
            std::sort(xs.begin(), xs.end());
            int trim = xs.size() / 100;
            lo[k] = xs[trim];
            hi[k] = xs[xs.size() - 1 - trim];
        }
        pivot = .5 * (lo + hi);
        radius = std::max(1.e-6, .5 * cv::norm(hi - lo));
    }
    update();
}
void View::angle(double p) {
    spin.stop();
    pitch = p;
    yaw = 0;
    offset = {};
    update();
}
void View::rotate() {
    if (spin.isActive())
        spin.stop();
    else if (!scene.points.empty())
        spin.start();
    update();
}
void View::zoom(double k) {
    double old = factor;
    factor = std::clamp(factor * std::pow(1.22, k), .04, 100.);
    offset *= factor / old;
    if (scene.splat)
        settle.start();
    update();
}
static QPointF pt(V q) {
    return {q[0], q[1]};
}
void View::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.fillRect(rect(), QColor("#12171e"));
    p.setRenderHint(QPainter::Antialiasing);
    QPointF center = QPointF(width() / 2., height() / 2.) + offset;
    if (!bitmap.isNull()) {
        QSizeF wh = bitmap.size();
        wh.scale(size(), Qt::KeepAspectRatio);
        wh *= factor;
        imageRect = QRectF(center - QPointF(wh.width() / 2, wh.height() / 2), wh);
        p.setRenderHint(QPainter::SmoothPixmapTransform);
        p.drawImage(imageRect, bitmap);
        p.setPen(QPen(Qt::white, 1.5));
        p.setBrush(QColor("#df542a"));
        for (auto v : heatPins)
            p.drawEllipse(imageRect.topLeft() + QPointF(v.x() * wh.width(), v.y() * wh.height()), 5, 5);
        p.setBrush(Qt::NoBrush);
        if (!raster.isEmpty() && !drawn.empty()) {
            QPolygonF contour;
            for (auto &q : drawn)
                contour << imageRect.topLeft() +
                               QPointF(q[0] * imageRect.width(), q[1] * imageRect.height());
            p.setPen(QPen(QColor("#ffdb56"), 2));
            if (tool == 3 && contour.size() > 2) {
                p.setBrush(QColor(255, 218, 60, 32));
                p.drawPolygon(contour);
            } else
                p.drawPolyline(contour);
            p.setBrush(Qt::white);
            for (auto q : contour)
                p.drawEllipse(q, 4, 4);
        }
        return;
    }
    if (scene.points.empty()) {
        p.setPen(QColor("#24313f"));
        for (int i = 0; i < width(); i += 40)
            p.drawLine(i, 0, i, height());
        for (int i = 0; i < height(); i += 40)
            p.drawLine(0, i, width(), i);
        p.setPen(QColor("#abb7c9"));
        p.drawText(rect(), Qt::AlignCenter, "添加照片、视频或点云开始重建\n\n也可以直接拖放文件至此");
        return;
    }
    double ca = cos(yaw), sa = sin(yaw), cp = cos(pitch), sp = sin(pitch);
    auto &f = camera;
    f.ortho = true;
    f.w = width();
    f.h = height();
    f.cx = center.x();
    f.cy = center.y();
    f.axes = {ca, sa, 0, sa * sp, -ca * sp, -cp, -sa * cp, ca * cp, -sp};
    f.eye = pivot - f.axes.t() * V(0, 0, 5 * radius);
    f.focal = .54 * std::min(width(), height()) * factor / radius;
    if (scene.splat) {
        try {
            if (!renderer) {
                cachedFrame = {};
                renderer = std::make_unique<Compute>(visual(), backend);
            }
            // Keep picking in logical pixels. Only oversample the resting
            // CUDA viewport, leaving training and metric renders unchanged.
            const bool moving = spin.isActive() || settle.isActive() || QApplication::mouseButtons();
            const bool gpu = renderer->gpu();
            const double limit = moving ? (gpu ? 1550. : 700.) : (gpu ? 2560. : 1800.);
            const double target = gpu && !moving ? std::clamp(double(devicePixelRatioF()), 1.5, 2.) : 1.;
            const double scale = std::min(target, limit / std::max(1, std::max(f.w, f.h)));
            auto frame = f.scaled(scale);
            // Hover, tool and label changes repaint the overlay without re-projecting
            // millions of splats. A replacement renderer always invalidates the frame.
            const auto &prevFrame = cachedCamera;
            if (cachedFrame.isNull() || frame.w != prevFrame.w || frame.h != prevFrame.h ||
                frame.cx != prevFrame.cx || frame.cy != prevFrame.cy || frame.focal != prevFrame.focal ||
                frame.eye != prevFrame.eye || frame.axes != prevFrame.axes) {
                try {
                    cachedFrame = renderer->display(visual(), frame, {.055, .073, .105});
                } catch (const std::exception &) {
                    if (scale <= 1.)
                        throw;
                    frame = f;
                    cachedFrame = renderer->display(visual(), frame, {.055, .073, .105});
                }
                cachedCamera = frame;
            }
            p.setRenderHint(QPainter::SmoothPixmapTransform);
            p.drawImage(rect(), cachedFrame);
        } catch (const std::exception &e) {
            p.drawText(rect(), Qt::AlignCenter, e.what());
        }
    } else {
        QImage image(size(), QImage::Format_RGB32);
        image.fill(QColor("#131923"));
        vector<float> depth(width() * height(), INFINITY);
        if (!faces.empty()) {
            vector<V> projected;
            projected.reserve(scene.points.size());
            for (auto &point : scene.points)
                projected.push_back(f.project(point.p));
            for (auto triangle : faces) {
                V a = projected[triangle[0]], b = projected[triangle[1]], c = projected[triangle[2]];
                V u = b - a, v = c - a;
                double det = u[0] * v[1] - u[1] * v[0];
                if (std::abs(det) < 1e-8)
                    continue;
                int x0 = int(std::clamp(std::min({a[0], b[0], c[0]}), 0., double(width() - 1)));
                int x1 = int(std::clamp(std::max({a[0], b[0], c[0]}), 0., double(width() - 1)));
                int y0 = int(std::clamp(std::min({a[1], b[1], c[1]}), 0., double(height() - 1)));
                int y1 = int(std::clamp(std::max({a[1], b[1], c[1]}), 0., double(height() - 1)));
                auto &pa = scene.points[triangle[0]], &pb = scene.points[triangle[1]],
                     &pc = scene.points[triangle[2]];
                V normal = cv::normalize((pb.p - pa.p).cross(pc.p - pa.p));
                double light = .62 + .42 * std::abs(normal.dot(V(.35, -.3, .88)));
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) {
                        double s = ((x - a[0]) * v[1] - (y - a[1]) * v[0]) / det;
                        double t = (u[0] * (y - a[1]) - u[1] * (x - a[0])) / det;
                        if (s < 0 || t < 0 || s + t > 1)
                            continue;
                        double z = a[2] + s * u[2] + t * v[2];
                        int idx = width() * y + x;
                        if (z >= depth[idx])
                            continue;
                        depth[idx] = z;
                        auto col = bgr((pa.rgb * (1 - s - t) + pb.rgb * s + pc.rgb * t) * light);
                        image.setPixel(x, y, qRgb(col[2], col[1], col[0]));
                    }
            }
        } else {
            int r = scene.points.size() < 85000 ? 1 : 0;
            // Subsample only during navigation; the release event schedules a full redraw.
            const size_t step = (spin.isActive() || orbiting || QApplication::mouseButtons())
                                    ? std::max<size_t>(1, (scene.points.size() + 549999) / 550000)
                                    : 1;
            for (size_t i = 0; i < scene.points.size(); i += step) {
                auto &s = scene.points[i];
                V v = f.project(s.p);
                if (v[0] < r || v[1] < r || v[0] >= width() - r || v[1] >= height() - r)
                    continue;
                auto c = bgr(s.rgb);
                for (int y = int(v[1]) - r; y <= int(v[1]) + r; ++y)
                    for (int x = int(v[0]) - r; x <= int(v[0]) + r; ++x) {
                        int k = width() * y + x;
                        if (v[2] < depth[k]) {
                            depth[k] = v[2];
                            image.setPixel(x, y, qRgb(c[2], c[1], c[0]));
                        }
                    }
            }
        }
        p.drawImage(0, 0, image);
    }
    if (cameras) {
        for (auto &eye : scene.cameras) {
            auto a = pt(f.project(eye.eye));
            QPolygonF corners;
            for (auto uv : {Pixel(0, 0), Pixel(eye.w, 0), Pixel(eye.w, eye.h), Pixel(0, eye.h)})
                corners << pt(f.project(eye.eye + eye.ray(uv) * (.06 * radius)));
            p.setPen(QPen(QColor("#8bc6ff"), 1.3));
            p.setBrush(QColor(41, 131, 254, 85));
            p.drawPolygon(corners);
            for (auto c : corners)
                p.drawLine(a, c);
            p.setBrush(QColor("#1484ff"));
            p.drawEllipse(a, 3, 3);
        }
    }
    if (atOverlay)
        atOverlay(p, f);
    p.setBrush(Qt::NoBrush);
    if (!drawn.empty()) {
        QPolygonF outline;
        for (auto v : drawn)
            outline << pt(f.project(v));
        p.setPen(QPen(QColor("#ffdb56"), 2));
        if (tool >= 3 && outline.size() >= 3) {
            p.setBrush(QColor(255, 218, 60, 32));
            p.drawPolygon(outline);
        } else
            p.drawPolyline(outline);
        int k = 0;
        for (auto q : outline) {
            p.setBrush(k++ == focusPoint ? QColor("#ff8943") : QColor(Qt::white));
            p.drawEllipse(q, 4, 4);
        }
        QString readout = measurement();
        int tw = p.fontMetrics().horizontalAdvance(readout);
        QRectF box(14, height() - 80, tw + 22, 32);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(10, 15, 22, 216));
        p.drawRoundedRect(box, 4, 4);
        p.setPen(Qt::white);
        p.drawText(box, Qt::AlignCenter, readout);
    }
    p.setPen(Qt::white);
    QString text = QString("%1   ·   %2 个%3   ·   %4")
                       .arg(layer.section('/', -1))
                       .arg(scene.points.size())
                       .arg(scene.splat ? "高斯" : "点")
                       .arg(scene.epsg ? QString("EPSG:%1").arg(scene.epsg) : "局部坐标");
    if (estimated)
        text = layer == edgeFile ? "单视角外观估计 · 仅供浏览"
                                 : QString("散点抑制预览 · 已隐藏 %1 个中心")
                                       .arg(scene.points.size() - estimated->points.size());
    if (scene.splat && renderer)
        text += "   ·   " + renderer->label;
    p.fillRect(10, 10, p.fontMetrics().horizontalAdvance(text) + 22, 28, QColor(13, 19, 28, 204));
    p.drawText(21, 29, text);
    double span = std::pow(10., std::floor(std::log10(120 / f.focal)));
    if (span * f.focal < 45)
        span *= 2;
    p.setPen(QPen(Qt::white, 2));
    p.drawLine(18, height() - 17, 18 + qRound(span * f.focal), height() - 17);
    bool useFeet = scene.unit == "m" && QSettings().value("feet").toBool();
    p.drawText(18, height() - 26,
               QString::number(useFeet ? span / .3048 : span, 'g', 4) + " " +
                   (useFeet ? "ft" : scene.unit));
    p.save();
    p.translate(width() - 45, height() - 55);
    p.rotate(-yaw * 180 / CV_PI);
    p.setBrush(QColor("#f55f55"));
    p.setPen(Qt::NoPen);
    p.drawPolygon(QPolygonF{{0, -18}, {-7, 5}, {0, 0}, {7, 5}});
    p.setPen(Qt::white);
    p.drawText(-6, -22, scene.epsg ? "N" : "Y");
    p.restore();
}
std::optional<V> View::pick(QPointF pos) const {
    double best = 1e30;
    std::optional<V> p;
    for (auto &e : scene.points) {
        auto q = camera.project(e.p);
        double d = QLineF(pt(q), pos).length();
        if (d > 18)
            continue;
        double score = d + q[2] * 8. / radius;
        if (score < best) {
            p = e.p;
            best = score;
        }
    }
    return p;
}
void View::regionBounds(bool full) {
    require(tool == 5 && !scene.points.empty(), "请先打开空三或点云的兴趣区域");
    clear();
    top();
    V a, b;
    std::tie(a, b) = scene.bounds();
    if (!full) {
        for (int k = 0; k < 2; ++k) {
            vector<double> coords;
            for (auto &p : scene.points)
                coords.push_back(p.p[k]);
            std::sort(coords.begin(), coords.end());
            auto n = coords.size() / 100;
            a[k] = coords[n];
            b[k] = coords[coords.size() - 1 - n];
        }
    }
    for (int k = 0; k < 2; k++) {
        double pad = std::max(1.e-6, (b[k] - a[k]) * .001);
        a[k] -= pad;
        b[k] += pad;
    }
    double z = .5 * (b[2] + a[2]);
    drawn = {{a[0], a[1], z}, {b[0], a[1], z}, {b[0], b[1], z}, {a[0], b[1], z}};
    pivot = .5 * (a + b);
    orbiting = false;
    factor = 1;
    radius = std::max(1.e-6, .65 * std::hypot(b[0] - a[0], b[1] - a[1]));
    update();
}
void View::mousePressEvent(QMouseEvent *e) {
    prev = e->position();
    if (atSelect && e->button() == Qt::LeftButton && e->modifiers() == Qt::NoModifier &&
        atSelect(prev, camera))
        return;
    focusPoint = -1;
    translateRegion = false;
    spin.stop();
    drag = -1;
    orbiting =
        !scene.points.empty() && (e->button() == Qt::MiddleButton ||
                                  (e->button() == Qt::LeftButton &&
                                   ((e->modifiers() & Qt::AltModifier) ||
                                    (leftOrbit && tool == 0 && !(e->modifiers() & Qt::ShiftModifier)))));
    if (orbiting) {
        // Absorb translation so a zoomed detail stays in the viewport when turning.
        if (camera.focal > 0 && !offset.isNull()) {
            pivot -= camera.axes.t() * V(offset.x() / camera.focal, offset.y() / camera.focal, 0);
            offset = {};
        }
        return;
    }
    if (estimated && tool) {
        info("预览图层不参与量算，请切回高斯泼溅或点云图层");
        return;
    }
    if (tool == 5 && (e->modifiers() & Qt::ControlModifier) && e->button() == Qt::LeftButton) {
        translateRegion = true;
        return;
    }
    if (e->button() == Qt::RightButton && tool && !drawn.empty()) {
        guarded(this, [this] { finish(); });
        return;
    }
    if (e->button() != Qt::LeftButton)
        return;
    if (!raster.isEmpty() && imageRect.contains(prev)) {
        QPointF q = prev - imageRect.topLeft();
        q = {clamp(q.x() / imageRect.width()), clamp(q.y() / imageRect.height())};
        if (!tool && onThermal) {
            for (auto v : heatPins) {
                auto at =
                    imageRect.topLeft() + QPointF(v.x() * imageRect.width(), v.y() * imageRect.height());
                if (QLineF(at, prev).length() <= 8) {
                    guarded(this, [&] { onThermal(v); });
                    return;
                }
            }
        }
        if ((layer == "Temperature.tif" || layer == "Visible.tif") &&
            (e->modifiers() & Qt::ControlModifier) && onThermal) {
            guarded(this, [&] { onThermal(q); });
            return;
        }
        if (tool && !(e->modifiers() & Qt::ShiftModifier)) {
            if (tool > 3) {
                info("栅格支持点、折线和多边形，请切换量算类型");
                return;
            }
            for (int k = 0; k < int(drawn.size()); ++k) {
                auto p = imageRect.topLeft() +
                         QPointF(drawn[k][0] * imageRect.width(), drawn[k][1] * imageRect.height());
                if (QLineF(p, prev).length() < 7) {
                    focusPoint = drag = k;
                    return;
                }
            }
            drawn.push_back(V(q.x(), q.y(), 0));
            if (tool == 1)
                guarded(this, [this] { finish(); });
            update();
            return;
        }
        guarded(this, [&] {
            double n = sampleRaster(raster, q);
            QString suffix;
            if (layer == "Temperature.tif" && !material.empty()) {
                auto stats = rasterMeasure(raster, {{q.x(), q.y(), 0}}, 1,
                                           QSettings().value("fahrenheit").toBool(), false, 0, material);
                info(material["material"].toString() + "  " + stats["text"].toString());
                return;
            }
            if (layer == "Temperature.tif") {
                if (QSettings().value("fahrenheit").toBool()) {
                    n = n * 1.8 + 32;
                    suffix = " °F";
                } else
                    suffix = " °C";
            }
            info(QString("%1   ·   像素值  %2%3").arg(layer).arg(n, 0, 'f', 4).arg(suffix));
        });
        return;
    }
    if ((e->modifiers() & Qt::ShiftModifier) || !tool || scene.points.empty())
        return;
    for (int k = 0; k < int(drawn.size()); ++k)
        if (QLineF(pt(camera.project(drawn[k])), prev).length() < 7) {
            focusPoint = drag = k;
            return;
        }
    if (tool == 5 && std::abs(camera.axes(2, 2)) > .999) {
        auto q = camera.eye + camera.axes.t() * V((prev.x() - camera.cx) / camera.focal,
                                                  (prev.y() - camera.cy) / camera.focal, 5 * radius);
        drawn.push_back(q);
        focusPoint = int(drawn.size()) - 1;
        update();
        return;
    }
    if (auto v = pick(prev)) {
        drawn.push_back(*v);
        info(measurement());
        if (tool == 1)
            guarded(this, [this] { finish(); });
        update();
    } else
        info("请在有数据的区域拾取点");
}
void View::mouseMoveEvent(QMouseEvent *e) {
    auto d = e->position() - prev;
    prev = e->position();
    if (translateRegion && (e->buttons() & Qt::LeftButton)) {
        V delta = camera.axes.t() * V(d.x() / camera.focal, d.y() / camera.focal, 0);
        delta[2] = 0;
        for (auto &point : drawn)
            point += delta;
    } else if (orbiting && (e->buttons() & (Qt::LeftButton | Qt::MiddleButton))) {
        yaw -= d.x() * .008;
        pitch = std::clamp(pitch + .008 * d.y(), -CV_PI * .5, CV_PI * .5);
    } else if (e->buttons() & Qt::RightButton)
        zoom(-d.y() * .035);
    else if (drag >= 0 && drag < int(drawn.size())) {
        if (!raster.isEmpty()) {
            auto q = prev - imageRect.topLeft();
            drawn[drag] = V(clamp(q.x() / imageRect.width()), clamp(q.y() / imageRect.height()), 0);
        } else if (tool == 5) {
            auto delta = camera.axes.t() * V(d.x() / camera.focal, d.y() / camera.focal, 0);
            delta[2] = 0;
            drawn[drag] += delta;
        } else if (auto v = pick(prev))
            drawn[drag] = *v;
    } else if ((e->buttons() & Qt::LeftButton) &&
               (!tool || e->modifiers() & Qt::ShiftModifier || (!bitmap.isNull() && raster.isEmpty())))
        offset += d;
    update();
}
QString View::measurement() const {
    if (drawn.empty())
        return {};
    auto fmt = [](double n) { return QString::number(n, 'f', 3); };
    bool feet = scene.unit == "m" && QSettings().value("feet").toBool();
    double scale = feet ? 1 / .3048 : 1;
    auto v = drawn.back() + scene.origin;
    if (drawn.size() == 1)
        return QString("X %1   Y %2   Z %3   %4").arg(fmt(v[0]), fmt(v[1]), fmt(v[2]), scene.unit);
    double dist = 0, horiz = 0, area = 0, low = drawn.front()[2], high = low;
    QPolygonF poly;
    for (int k = 0; k < int(drawn.size()); ++k) {
        auto a = drawn[k], b = drawn[(k + 1) % drawn.size()];
        area += a[0] * b[1] - a[1] * b[0];
        poly << pt(a);
        low = std::min(low, a[2]);
        high = std::max(high, a[2]);
        if (k + 1 < int(drawn.size()) || tool >= 3) {
            dist += cv::norm(a - b);
            horiz += QLineF(pt(a), pt(b)).length();
        }
    }
    double dz = drawn.back()[2] - drawn.front()[2];
    area = std::abs(area) * .5;
    QString unit = feet ? QString("ft") : scene.unit;
    if (tool < 3 || drawn.size() < 3)
        return QString("斜距 %1   平距 %2   高差 %3 %4   坡度 %5°")
            .arg(fmt(dist * scale), fmt(horiz * scale), fmt(dz * scale), unit,
                 fmt(std::atan2(dz, horiz) * 180 / CV_PI));
    QString text = QString("投影面积 %1   周长 %2 %3")
                       .arg(areaText(area * scale * scale, unit, QSettings().value("areaUnit").toInt()),
                            fmt(horiz * scale), unit);
    if (tool == 4) {
        // Fit z = ax + by + c to the chosen boundary in local coordinates.
        V plane(0, 0, low);
        if (fitPlane) {
            M normal = M::zeros();
            V rhs{};
            for (auto v : drawn) {
                V row(v[0] - drawn[0][0], v[1] - drawn[0][1], 1);
                normal += row * row.t();
                rhs += row * v[2];
            }
            if (std::abs(cv::determinant(normal)) < 1.e-14)
                return text + "   无法拟合基准面";
            plane = normal.inv(cv::DECOMP_SVD) * rhs;
        }
        QRectF bounds = poly.boundingRect();
        double bin = std::max(bounds.width(), bounds.height()) / 64;
        if (bin <= 0)
            return text;
        QMap<int, V> cells;
        for (auto &p : scene.points)
            if (poly.containsPoint(pt(p.p), Qt::OddEvenFill)) {
                int key = int((p.p[0] - bounds.left()) / bin) + 65 * int((p.p[1] - bounds.top()) / bin);
                if (!cells.contains(key) || cells[key][2] < p.p[2])
                    cells[key] = p.p;
            }
        double cut = 0, fill = 0;
        for (auto p : cells) {
            double zRef = plane.dot(V(p[0] - drawn[0][0], p[1] - drawn[0][1], 1));
            double vol = (p[2] - zRef) * bin * bin * scale * scale * scale;
            cut += std::max(0., vol);
            fill -= std::min(0., vol);
        }
        text += fitPlane ? "   拟合面" : "   最低点";
        text += QString("   挖 %1   填 %2 %3³（有效格网）").arg(fmt(cut), fmt(fill), unit);
    }
    return text;
}
void View::finish() {
    require(int(drawn.size()) >= std::min(3, tool), "点数不足，线至少需要两个点，面至少需要三个点");
    if (tool == 5) {
        QPolygonF shape;
        for (auto p : drawn)
            shape << QPointF(p[0], p[1]);
        require(std::any_of(scene.points.begin(), scene.points.end(),
                            [&](const auto &p) {
                                return shape.containsPoint({p.p[0], p.p[1]}, Qt::OddEvenFill);
                            }),
                "范围内没有有效点");
    }
    Array pts;
    for (auto v : drawn)
        pts.append(arr(v));
    Json mark{{"type", tool}, {"points", pts}, {"layer", layer}, {"fitPlane", fitPlane}};
    if (raster.isEmpty())
        mark["text"] = measurement();
    else {
        auto stats = rasterMeasure(raster, drawn, tool, QSettings().value("fahrenheit").toBool(),
                                   QSettings().value("feet").toBool(),
                                   QSettings().value("areaUnit").toInt(), material);
        mark["raster"] = stats;
        mark["text"] = stats["text"];
    }
    if (temporary && tool <= 4)
        info(mark["text"].toString());
    else
        onMark(mark);
    clear();
}
void View::showMark(Json m) {
    clear();
    tool = m["type"].toInt();
    fitPlane = m["fitPlane"].toBool();
    info(m["text"].toString());
    for (auto p : m["points"].toArray())
        drawn.push_back(vec(p));
    update();
}
} // namespace mg
