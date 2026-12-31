#include "compute.h"
#include <opencv2/imgproc.hpp>
namespace mg {
const device::Probe &hardware() {
#ifdef MG_CUDA
    static const auto info = device::probe();
#else
    static const device::Probe info{{}, "当前版本未编译 CUDA"};
#endif
    return info;
}
QString deviceLabel(int choice) {
    if (choice == 1)
        return "CPU";
    if (choice == allGpus)
        return QString("CUDA · %1 卡分区").arg(hardware().cards.size());
    for (auto &c : hardware().cards)
        if (choice == 0 || choice - 2 == c.id)
            return QString("CUDA %1 · %2").arg(c.id).arg(QString::fromStdString(c.name));
    return choice == 0 ? "CPU" : QString("CUDA %1 不可用").arg(choice - 2);
}
static device::Vec packed(V v) {
    return {float(v[0]), float(v[1]), float(v[2])};
}
static V unpacked(device::Vec v) {
    return {v.x, v.y, v.z};
}
static void rows(M m, device::Vec *a) {
    for (int i = 0; i < 3; ++i)
        a[i] = packed({m(i, 0), m(i, 1), m(i, 2)});
}
device::View Compute::camera(const Frame &f, V bg) const {
    device::View out{};
    out.eye = packed(f.eye - reference);
    rows(f.axes, out.axis);
    out.w = f.w;
    out.h = f.h;
    out.cx = f.cx;
    out.cy = f.cy;
    out.f = f.focal;
    out.ortho = f.ortho;
    out.background = packed(bg);
    out.emphasizeBorder = emphasizeBorder;
    out.previewBegin = previewBegin;
    return out;
}
Compute::Compute(const Scene &s, int choice, const vector<V> *initial) : mode(choice) {
    emphasizeBorder = s.stats.contains("高斯合并重复采样");
    previewBegin = int(s.previewBegin);
    if (mode == 1)
        return;
    try {
        int gpu = -1;
        for (auto &c : hardware().cards)
            if (!mode || mode == allGpus || mode - 2 == c.id) {
                gpu = c.id;
                break;
            }
        require(gpu >= 0, QString("CUDA 设备不可用，%1").arg(QString::fromStdString(hardware().error)));
#ifdef MG_CUDA
        auto bounds = s.bounds();
        reference = (bounds.first + bounds.second) * .5;
        vector<device::Point> data(s.points.size());
        require(!initial || initial->size() == data.size(), "初始半径数量不匹配");
#pragma omp parallel for num_threads(6) if (data.size() > 8192)
        for (qint64 k = 0; k < qint64(s.points.size()); ++k) {
            auto &e = s.points[k];
            auto &p = data[k];
            p.position = packed(e.p - reference);
            p.rgb = packed(e.rgb);
            rows(M(e.slope), p.slope);
            p.opacity = e.opacity;
            p.radius = packed(e.radius);
            p.base = packed(initial ? initial->at(k) : e.radius);
            rows(e.orientation.toRotMat3x3().t(), p.axis);
        }
        if (mode == allGpus) {
            vector<int> ids;
            for (auto &card : hardware().cards)
                ids.push_back(card.id);
            require(ids.size() > 1, "多卡模式至少需要两块可用的 CUDA 设备");
            engine = device::createGroup(ids, data);
        } else
            engine = device::create(gpu, data);
        label = deviceLabel(choice);
#else
        (void)s;
        (void)initial;
#endif
    } catch (const std::exception &e) {
        if (mode != 0)
            throw;
        fallback = QString::fromUtf8(e.what());
    }
}
cv::Mat Compute::image(const Scene &s, const Frame &f, int workers, V bg) {
    if (engine) {
        cv::Mat img(f.h, f.w, CV_32FC3);
        try {
            engine->image(camera(f, bg), img.ptr<float>());
            return img;
        } catch (const std::exception &e) {
            if (mode != 0)
                throw;
            fallback = QString::fromUtf8(e.what());
            label = "CPU";
            engine.reset();
        }
    }
    return render(s, f, workers, bg);
}
void Compute::step(const Frame &f, V bg, const cv::Mat &target, int index, double rate) {
    require(engine && target.isContinuous() && target.type() == CV_32FC3 && target.cols == f.w &&
                target.rows == f.h,
            "训练影像格式不一致");
    engine->step(camera(f, bg), target.ptr<float>(), index, float(rate));
}
QImage Compute::perspective(const Scene &s, int index, int longEdge) {
    require(s.splat && index >= 0 && index < int(s.cameras.size()), "请选择有效的高斯相机视角");
    auto &camera = s.cameras[index];
    require(camera.w > 0 && camera.h > 0 && longEdge >= 64 && longEdge <= 4096, "视图尺寸异常");
    Frame view = camera.scaled(double(longEdge) / std::max(camera.w, camera.h));
    return display(s, view, {.07, .075, .08});
}
QImage Compute::display(const Scene &s, const Frame &view, V bg) {
    if (engine) {
        try {
            QImage out(view.w, view.h, QImage::Format_RGBA8888);
            require(!out.isNull(), "显示缓冲区分配失败");
            engine->rgba(camera(view, bg), out.bits());
            return out;
        } catch (const std::exception &e) {
            if (mode != 0)
                throw;
            fallback = QString::fromUtf8(e.what());
            label = "CPU";
            engine.reset();
        }
    }
    auto rgb = image(s, view, 6, bg);
    cv::Mat pixels;
    rgb.convertTo(pixels, CV_8U, 255.);
    return QImage(pixels.data, pixels.cols, pixels.rows, pixels.step, QImage::Format_RGB888).copy();
}

cv::Mat1b Compute::transmission(const Scene &s, const Frame &f) {
    cv::Mat1b mask(f.h, f.w);
    if (engine) {
        try {
            auto v = camera(f, {});
            v.transmissionOnly = true;
            engine->rgba(v, mask.data);
            return mask;
        } catch (const std::exception &e) {
            if (mode != 0)
                throw;
            fallback = QString::fromUtf8(e.what());
            label = "CPU";
            engine.reset();
        }
    }
    auto black = display(s, f, {0, 0, 0}).convertToFormat(QImage::Format_RGB32);
    auto white = display(s, f, {1, 1, 1}).convertToFormat(QImage::Format_RGB32);
    for (int y = 0; y < f.h; ++y) {
        auto a = reinterpret_cast<const QRgb *>(black.constScanLine(y));
        auto b = reinterpret_cast<const QRgb *>(white.constScanLine(y));
        for (int x = 0; x < f.w; ++x)
            mask(y, x) = qGreen(b[x]) - qGreen(a[x]);
    }
    return mask;
}
Json coverage(const Scene &s, int index, QImage &rendered) {
    require(index >= 0 && index < int(s.cameras.size()) && !rendered.isNull(), "覆盖检查需要航片视角");
    const auto &src = s.cameras[index];
    require(src.w > 0 && src.h > 0 && src.focal > 0 && !src.ortho, "相机参数不支持覆盖检查");
    auto f = src.scaled(double(std::max(rendered.width(), rendered.height())) / std::max(src.w, src.h));
    require(f.w == rendered.width() && f.h == rendered.height(), "覆盖检查图像尺寸不匹配");
    auto [a, b] = s.bounds();
    double low = s.stats["高斯相对高程下限"].toDouble(a[2]);
    double high = s.stats["高斯相对高程上限"].toDouble(b[2]);
    require(low <= high, "高程区间异常");
    struct Plane {
        V normal;
        double offset;
    };
    using Pyramid = std::array<Plane, 5>;
    vector<Pyramid> frusta;
    for (auto &g : s.cameras) {
        if (&g == &src || g.ortho || g.focal <= 0 || cv::norm(g.eye - f.eye) < 1e-7)
            continue;
        auto plane = [&](V n, double cut = 0.) {
            V axis = g.axes.t() * n;
            return Plane{axis, axis.dot(f.eye - g.eye) - cut};
        };
        frusta.push_back({plane({0, 0, 1}, 1.e-6), plane({g.focal, 0, g.cx + .5}),
                          plane({-g.focal, 0, g.w - .5 - g.cx}), plane({0, g.focal, g.cy + .5}),
                          plane({0, -g.focal, g.h - .5 - g.cy})});
    }
    // Intersect the camera ray with the entire elevation slab, then clip
    // that interval to the five half-spaces of each other camera.
    auto overlap = [&](V ray) {
        double t0 = 1e-6, t1 = std::numeric_limits<double>::infinity();
        if (std::abs(ray[2]) < 1.e-12) {
            if (f.eye[2] < low || f.eye[2] > high)
                return false;
        } else {
            double l = (low - f.eye[2]) / ray[2], h = (high - f.eye[2]) / ray[2];
            t0 = std::max(t0, std::min(l, h));
            t1 = std::max(l, h);
        }
        if (t1 < t0)
            return false;
        for (auto &pyramid : frusta) {
            double nearLimit = t0, farLimit = t1;
            for (auto &plane : pyramid) {
                double d = plane.normal.dot(ray);
                if (d > 1.e-12)
                    nearLimit = std::max(nearLimit, -plane.offset / d);
                else if (d < -1.e-12)
                    farLimit = std::min(farLimit, -plane.offset / d);
                else if (plane.offset < 0)
                    farLimit = -1;
                if (nearLimit > farLimit)
                    break;
            }
            if (nearLimit <= farLimit)
                return true;
        }
        return false;
    };
    rendered = rendered.convertToFormat(QImage::Format_RGB32);
    auto bits = rendered.bits();
    const int pitch = rendered.bytesPerLine();
    int possible = 0, single = 0;
#pragma omp parallel for schedule(dynamic, 8) num_threads(6) reduction(+ : possible, single)
    for (int y = 0; y < f.h; ++y) {
        auto *row = reinterpret_cast<QRgb *>(bits + pitch * y);
        for (int x = 0; x < f.w; ++x) {
            if (row[x] != qRgb(18, 19, 20))
                continue;
            bool could = overlap(f.ray({double(x), double(y)}));
            row[x] = could ? qRgb(255, 181, 33) : qRgb(227, 50, 72);
            if (could)
                ++possible;
            else
                ++single;
        }
    }
    return {{"background_pixels", single + possible},
            {"possible_overlap_pixels", possible},
            {"outside_other_views_pixels", single},
            {"total_pixels", f.w * f.h},
            {"min_z", low},
            {"max_z", high}};
}

// Optional colour-only boundary extension. The caller writes a separate
// layer. Never put these centres into geometry, training or benchmark data.
static Scene estimateAtScale(const Scene &s, const Job &j, Compute &renderer, int edge) {
    Scene out;
    out.unit = s.unit;
    out.origin = s.origin;
    out.epsg = s.epsg;
    out.splat = true;
    if (!s.splat || !s.epsg || s.cameras.size() > 120 || s.cameras.size() < 4 ||
        !s.stats.contains("高斯支撑距离") || s.points.size() >= 5000000)
        return out;
    QPolygonF roi;
    for (auto q : j.cfg["roi"].toArray()) {
        V v = vec(q) * s.stats["手动缩放"].toDouble(1);
        roi << QPointF(v[0], v[1]);
    }
    const size_t cap = std::min<size_t>(5000000 - s.points.size(), j.quality() == 2 ? 1250000 : 650000);
    out.stats["previewLongEdge"] = edge;
    for (int i = 0; i < int(s.cameras.size()); ++i) {
        const auto &camera = s.cameras[i];
        if (camera.ortho || camera.axes(2, 2) > -.45)
            continue;
        j.progress(90, QString("估计单视角外观 · %1 / %2").arg(i + 1).arg(s.cameras.size()));
        auto f = camera.scaled(double(edge) / std::max(camera.w, camera.h));
        // Distinguish dark roofs from missing surfaces without a second GPU pass.
        auto mask = renderer.transmission(s, f);
        cv::Mat1b empty(f.h, f.w, uchar(0));
        int missing = 0;
        for (int y = 0; y < f.h; y++) {
            for (int x = 0; x < f.w; x++) {
                int transmission = mask(y, x);
                if (transmission > 225)
                    ++missing;
                if (transmission > 100)
                    empty(y, x) = 255;
            }
        }
        if (missing < 32)
            continue;
        cv::dilate(empty, empty, cv::Mat());
        // Median elevation in occupied cells. Interpolate over successively
        // larger neighbourhoods only for a bounded distance from local support.
        const int cell = qRound(edge / 40.);
        int rows = (f.h + cell - 1) / cell, cols = (f.w + cell - 1) / cell;
        vector<vector<float>> cells(rows * cols);
        for (size_t k = 0; k < s.points.size(); k += 2) {
            auto &p = s.points[k];
            if (p.opacity < .45)
                continue;
            auto at = f.project(p.p);
            if (at[2] > 0 && at[0] >= 0 && at[1] >= 0 && at[0] < f.w && at[1] < f.h)
                cells[int(at[1]) / cell * cols + int(at[0]) / cell].push_back(float(p.p[2]));
        }
        vector<V> support;
        vector<double> ground;
        for (int m = 0; m < int(cells.size()); ++m) {
            auto &points = cells[m];
            if (points.size() < 6)
                continue;
            auto mid = points.begin() + points.size() / 2;
            std::nth_element(points.begin(), mid, points.end());
            support.emplace_back(m % cols + .5, m / cols + .5, *mid);
            ground.push_back(*mid);
        }
        if (support.size() < 32)
            continue;
        std::sort(ground.begin(), ground.end());
        double agl = f.eye[2] - ground[ground.size() / 2];
        if (agl <= 0)
            continue;
        cv::Mat1f levels(rows, cols, NAN);
        for (int y = 0; y < rows; ++y)
            for (int x = 0; x < cols; ++x) {
                double sum = 0, weight = 0, nearest = 1e9;
                for (auto p : support) {
                    double a = x + .5 - p[0], b = y + .5 - p[1], d = a * a + b * b;
                    nearest = std::min(nearest, d);
                    if (d > 400.)
                        continue;
                    double w = 1. / ((d + 2) * (d + 2));
                    weight += w;
                    sum +=
                        w * std::clamp(p[2], ground[ground.size() / 5], ground[ground.size() * 4 / 5]);
                }
                if (nearest <= 289 && weight > 0)
                    levels(y, x) = float(sum / weight);
            }
        auto it = s.trainingPhotos.find(camera.file);
        auto source =
            it == s.trainingPhotos.end() ? camera.rectify(photoBgr(camera.file, 1280)) : it->second;
        cv::Mat photo;
        cv::resize(source, photo, {f.w, f.h}, 0, 0, cv::INTER_AREA);
        // Compensate only the low-pass filter of this separate display layer.
        cv::Mat low;
        cv::GaussianBlur(photo, low, {5, 5}, 1.1);
        cv::addWeighted(photo, 1.32, low, -.32, 0, photo);
        for (int y = 0; y < f.h; y++) {
            auto row = empty.ptr<uchar>(y);
            for (int x = 0; x < f.w; x++) {
                if (!row[x])
                    continue;
                double u = std::clamp(double(x) / cell - .5, 0., double(cols - 1));
                double v = std::clamp(double(y) / cell - .5, 0., double(rows - 1));
                int a = int(u), b = int(v);
                int c = std::min(a + 1, cols - 1), d = std::min(b + 1, rows - 1);
                u -= a;
                v -= b;
                double height = (1 - v) * ((1 - u) * levels(b, a) + u * levels(b, c)) +
                                v * ((1 - u) * levels(d, a) + u * levels(d, c));
                if (!std::isfinite(height))
                    continue;
                V ray = f.ray({double(x), double(y)});
                if (ray[2] > -.20)
                    continue;
                double distance = (height - f.eye[2]) / ray[2];
                if (distance < .2 * agl || distance > 5 * agl)
                    continue;
                Ellipsoid p;
                p.p = f.eye + ray * distance;
                if (roi.size() >= 3 && !roi.containsPoint({p.p[0], p.p[1]}, Qt::OddEvenFill))
                    continue;
                auto rgb = photo.at<cv::Vec3b>(y, x);
                p.rgb = V(rgb[2], rgb[1], rgb[0]) / 255.;
                // The long axis of the ground footprint follows the horizontal ray.
                double angle = std::atan2(ray[1], ray[0]);
                p.orientation = cv::Quatd(std::cos(angle / 2), 0, 0, std::sin(angle / 2));
                double r = .68 * distance / f.focal;
                p.radius = V(r * std::min(3., cv::norm(ray) / -ray[2]), r, .13 * r);
                p.opacity = .96;
                out.points.push_back(p);
                if (out.points.size() == cap) {
                    // Never leave a partially sampled final strip. Re-evaluate
                    // the complete block at the next coarser level.
                    vector<Ellipsoid>().swap(out.points);
                    if (edge <= 320)
                        return out;
                    j.progress(90, "单视角预览达到预算，降低分辨率后重新覆盖全部航带");
                    return estimateAtScale(s, j, renderer, std::max(320, edge * 2 / 3));
                }
            }
        }
    }
    return out;
}

Scene estimateEdges(const Scene &s, const Job &j, Compute &renderer) {
    return estimateAtScale(s, j, renderer, j.quality() == 2 ? 1280 : 960);
}
void appendEdges(Scene &s, QString root) {
    auto manifest = load(path(root, "3dgs/estimated-edge.json"));
    require(manifest["estimated"].toBool() && s.epsg == manifest["epsg"].toInt() &&
                cv::norm(s.origin - vec(manifest["origin"])) < 1.e-6,
            "边缘预览图层与模型基准不匹配");
    auto extra = readCloud(path(root, edgeFile));
    require(int(extra.points.size()) == manifest["count"].toInt(), "边缘预览文件不完整");
    require(s.splat && extra.splat && !extra.points.empty() &&
                s.points.size() + extra.points.size() <= 5000000,
            "边缘预览数据无效");
    require(!s.previewBegin && !s.points.empty(), "主模型为空或已经叠加边缘预览");
    s.previewBegin = s.points.size();
    s.points.insert(s.points.end(), extra.points.begin(), extra.points.end());
}
bool Compute::polish(const Frame &f, V bg, const cv::Mat &photo, int index, bool first, bool last,
                     bool quick) {
    require(engine && photo.type() == CV_32FC3 && photo.isContinuous() && photo.cols == f.w &&
                photo.rows == f.h,
            "颜色联合优化的目标分辨率不符");
    auto view = camera(f, bg);
    view.quickPolish = quick;
    return engine->polish(view, photo.ptr<float>(), index, first, last);
}
void Compute::sync(Scene &s) {
    if (!engine)
        return;
    vector<device::Point> data(s.points.size());
    engine->download(data.data());
    int invalid = 0;
#pragma omp parallel for num_threads(6) reduction(| : invalid) if (data.size() > 8192)
    for (qint64 k = 0; k < qint64(data.size()); ++k) {
        auto &p = data[k];
        auto &e = s.points[k];
        e.p = unpacked(p.position) + reference;
        e.radius = unpacked(p.radius);
        e.rgb = unpacked(p.rgb);
        for (int j = 0; j < 3; ++j) {
            V row = unpacked(p.slope[j]);
            invalid |= !std::isfinite(cv::norm(row));
            for (int a = 0; a < 3; ++a)
                e.slope(j, a) = float(row[a]);
        }
        e.opacity = p.opacity;
        M basis;
        for (int i = 0; i < 3; ++i) {
            V axis = unpacked(p.axis[i]);
            for (int j = 0; j < 3; ++j)
                basis(j, i) = axis[j];
        }
        try {
            e.orientation = cv::Quatd::createFromRotMat(basis).normalize();
            invalid |=
                !std::isfinite(cv::norm(e.p) + cv::norm(e.rgb) + cv::norm(e.radius) + e.opacity +
                               e.orientation.w + e.orientation.x + e.orientation.y + e.orientation.z);
        } catch (...) {
            invalid = true;
        }
    }
    require(!invalid, "高斯参数溢出");
}
} // namespace mg
