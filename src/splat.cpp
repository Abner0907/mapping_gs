#include "core.h"
#include "compute.h"
#include <unordered_map>
#include <QSaveFile>
#include <QScopeGuard>
#include <QElapsedTimer>
#include <QDataStream>
#include <QCryptographicHash>
#include <opencv2/flann.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <omp.h>
#include <numeric>

namespace mg {
void initShapes(Scene &s, int workers) {
    int n = s.points.size();
    require(n >= 4, "高斯初始化至少需要 4 个有效点");
    cv::Mat cloud(n, 3, CV_32F);
    for (int i = 0; i < n; ++i)
        for (int k = 0; k < 3; ++k)
            cloud.at<float>(i, k) = float(s.points[i].p[k]);
    // A spatial median tree works well in three dimensions. All queries are
    // exact and read-only, with per-thread result sets and a fixed output order.
    cv::flann::GenericIndex<cvflann::L2<float>> tree(cloud, cvflann::KDTreeSingleIndexParams(16));
    int count = std::min(n, 9);
    cv::Mat indices(n, count, CV_32S), distances(n, count, CV_32F);
#pragma omp parallel for num_threads(workers) schedule(dynamic) if (n > 8192)
    for (int i = 0; i < n; i += 2048) {
        int end = std::min(n, i + 2048);
        cv::Mat rows = cloud.rowRange(i, end), ids = indices.rowRange(i, end),
                ds = distances.rowRange(i, end);
        tree.knnSearch(rows, ids, ds, count, cvflann::SearchParams(-1));
    }
    vector<double> spacing(n);
    for (int i = 0; i < n; ++i)
        spacing[i] = std::sqrt(distances.at<float>(i, count - 1) / count);
    auto copy = spacing;
    std::nth_element(copy.begin(), copy.begin() + n / 2, copy.end());
    double median = std::max(1.e-7, copy[n / 2]);
    bool ultra = s.stats.contains("高斯高精度支撑");
    bool controlled = s.stats.contains("高斯合并重复采样");
#pragma omp parallel for num_threads(workers) if (n > 8192)
    for (int i = 0; i < n; ++i) {
        auto &e = s.points[i];
        M scatter = M::zeros();
        for (int k = 1; k < count; ++k) {
            V d = s.points[indices.at<int>(i, k)].p - e.p;
            scatter += d * d.t();
        }
        M U;
        V values;
        cv::eigen(scatter, values, U);
        if (cv::determinant(U) < 0)
            for (int k = 0; k < 3; ++k)
                U(2, k) = -U(2, k);
        e.orientation = cv::Quatd::createFromRotMat(U.t());
        double reach = controlled ? std::clamp(1.04 + (spacing[i] / median - 1.) * .46, 1., 1.78) : 1.48;
        if (ultra)
            reach = std::clamp(.96 + (spacing[i] / median - 1.) * .44, .93, 1.58);
        // A large support radius can obscure roofs on adjacent flight lines.
        // Widen only at the remote edge of a strip with few observing cameras.
        if (ultra && reach > 1.57) {
            double nearest = 1.e30;
            int visible = 0;
            for (const auto &f : s.cameras) {
                auto q = f.project(e.p);
                if (q[2] > 0 && q[0] >= 0 && q[0] < f.w && q[1] >= 0 && q[1] < f.h && ++visible >= 4)
                    break;
                V d = f.eye - e.p;
                nearest = std::min(nearest, (d[0] * d[0] + d[1] * d[1]) / std::max(1.e-8, d[2] * d[2]));
            }
            double rim = visible >= 4 ? 0. : std::clamp((std::sqrt(nearest) - .57) * 3.1, 0., 1.);
            reach += rim * (std::min(2.17, 1.1 + (spacing[i] / median - 1.) * .48) - reach);
        }
        double r = reach *
                   std::clamp(spacing[i], .2 * median, (controlled ? (ultra ? 5.5 : 4.5) : 6.) * median);
        for (int k = 0; k < 3; ++k)
            e.radius[k] =
                r * std::clamp(std::sqrt(std::max(0., values[k]) / (values[0] + 1.e-30)),
                               controlled && k == 1 && spacing[i] > 1.55 * median ? .50 : .26, 1.);
        e.opacity = controlled ? .90 : .72;
    }
    if (controlled && count >= 5) {
        size_t next = 0;
        for (int i = 0; i < n; ++i) {
            // Keep a thin feature with a close neighbour, even when its eighth
            // neighbour lies across a large gap. Remove isolated centres.
            if (distances.at<float>(i, 1) > (ultra ? 35 : 24) * median * median &&
                spacing[i] > 2.75 * median)
                continue;
            if (next != size_t(i))
                s.points[next] = s.points[i];
            ++next;
        }
        s.stats["高斯孤立点移除"] = qint64(n - next);
        s.points.resize(next);
    }
    s.splat = true;
}

namespace {
using F = cv::Vec3f;
struct Footprint {
    int index, x0, x1, y0, y1;
    double x, y, z;
    double a, b, c;     // Inverse 2D covariance matrix
    V dx, dy;           // Projection derivative w.r.t. world centre
    V lengthX, lengthY; // Projected principal axes, multiplied by standard deviations
};
struct Differential {
    V color{}, position{}, size{}, angle{};
    double alpha = 0, weight = 0;
};
struct Ray {
    F color{};
    float through = 1;
};

vector<Footprint> project(const Scene &s, const Frame &f) {
    vector<Footprint> list;
    list.reserve(s.points.size());
    for (int i = 0; i < int(s.points.size()); ++i) {
        auto &e = s.points[i];
        V q = f.project(e.p);
        if (q[2] < 1e-7 || !std::isfinite(cv::norm(q)))
            continue;
        double k = f.ortho ? f.focal : f.focal / q[2];
        V dx = f.axes.t() * V(k, 0, f.ortho ? 0 : -(q[0] - f.cx) / q[2]);
        V dy = f.axes.t() * V(0, k, f.ortho ? 0 : -(q[1] - f.cy) / q[2]);
        M basis = e.orientation.toRotMat3x3().t();
        V x = (basis * dx).mul(e.radius), y = (basis * dy).mul(e.radius);
        double a = x.dot(x) + .132, b = x.dot(y), c = y.dot(y) + .132, det = a * c - b * b;
        if (det < 1e-10 || !std::isfinite(det))
            continue;
        double w = std::min(3 * std::sqrt(a), double(f.w) * 2),
               h = std::min(3 * std::sqrt(c), double(f.h) * 2);
        if (q[0] + w < 0 || q[1] + h < 0 || q[0] - w >= f.w || q[1] - h >= f.h)
            continue;
        list.push_back({i, std::max(0, int(q[0] - w)), std::min(f.w, int(q[0] + w + 1)),
                        std::max(0, int(q[1] - h)), std::min(f.h, int(q[1] + h + 1)), q[0], q[1], q[2],
                        c / det, -b / det, a / det, dx, dy, x, y});
    }
    auto compare = [](auto &a, auto &b) { return float(a.z) < float(b.z); };
    auto boundary = list.end();
    if (s.previewBegin)
        boundary =
            std::lower_bound(list.begin(), list.end(), s.previewBegin,
                             [](const auto &item, size_t index) { return size_t(item.index) < index; });
    std::stable_sort(list.begin(), boundary, compare);
    std::stable_sort(boundary, list.end(), compare);
    return list;
}
// Each row band owns its pixels. On replay the final image and the current prefix give the
// exact colour behind a splat, so no list of per-pixel contributors needs to be stored.
cv::Mat paint(const Scene &s, const Frame &f, int threads, V bg, const cv::Mat &target,
              vector<Differential> *gradient) {
    auto list = project(s, f);
    cv::Mat output(f.h, f.w, CV_32FC3);
    constexpr int band = 24;
    vector<vector<int>> hits((f.h + band - 1) / band);
    for (int i = 0; i < int(list.size()); ++i)
        for (int j = list[i].y0 / band; j < int(hits.size()) && j * band < list[i].y1; ++j)
            hits[j].push_back(i);
#pragma omp parallel for num_threads(threads) schedule(dynamic)
    for (int j = 0; j < int(hits.size()); ++j) {
        bool emphasizeBorder = s.stats.contains("高斯合并重复采样");
        int top = j * band, bottom = std::min(f.h, top + band);
        vector<Ray> row((bottom - top) * f.w);
        for (int pass = 0; pass < (gradient ? 2 : 1); ++pass) {
            std::fill(row.begin(), row.end(), Ray{});
            for (int i : hits[j]) {
                auto &u = list[i];
                auto &e = s.points[u.index];
                F color = e.radiance(f);
                Differential d;
                M cov;
                if (pass)
                    cov = e.covariance();
                for (int y = std::max(top, u.y0); y < std::min(bottom, u.y1); ++y) {
                    auto *r = &row[(y - top) * f.w];
                    auto *out = output.ptr<F>(y);
                    auto truth = pass ? target.ptr<F>(y) : nullptr;
                    for (int x = u.x0; x < u.x1; ++x) {
                        if (r[x].through < .008f)
                            continue;
                        double px = x - u.x, py = y - u.y, l = u.a * px + u.b * py,
                               m = u.b * px + u.c * py;
                        double r2 = l * px + m * py;
                        if (r2 > 9)
                            continue;
                        float alpha = std::min(.998, e.opacity * std::exp(-.5 * r2)),
                              weight = r[x].through * alpha;
                        if (pass) {
                            F residual = out[x] - truth[x];
                            if (emphasizeBorder) {
                                double edge =
                                    std::max(std::abs(x - f.cx) / f.w, std::abs(y - f.cy) / f.h);
                                residual *= float(.84 + std::clamp((edge - .30) * 7., 0., .62));
                            }
                            F behind =
                                (out[x] - r[x].color - weight * color) / (r[x].through * (1 - alpha));
                            double g = residual.dot(color - behind) * weight;
                            d.color += V(residual) * weight;
                            d.alpha += g * (1 - e.opacity);
                            V h = u.dx * l + u.dy * m, c = cov * h;
                            d.angle += g * c.cross(h);
                            if (!f.ortho) {
                                V axis(f.axes(2, 0), f.axes(2, 1), f.axes(2, 2));
                                h -= (h * c.dot(axis) + axis * h.dot(c)) / u.z;
                            }
                            d.position += g * h;
                            V z = u.lengthX * l + u.lengthY * m;
                            d.size += g * z.mul(z);
                            d.weight += weight;
                        }
                        r[x].color += weight * color;
                        r[x].through *= 1 - alpha;
                    }
                }
                if (pass && d.weight > 0) {
                    auto &a = (*gradient)[u.index];
#pragma omp critical(mg_merge)
                    {
                        a.color += d.color;
                        a.position += d.position;
                        a.size += d.size;
                        a.angle += d.angle;
                        a.alpha += d.alpha;
                        a.weight += d.weight;
                    }
                }
            }
            if (!pass)
                for (int y = top; y < bottom; ++y) {
                    auto *out = output.ptr<F>(y);
                    for (int x = 0; x < f.w; ++x) {
                        auto &r = row[(y - top) * f.w + x];
                        out[x] = r.color + r.through * F(bg);
                    }
                }
        }
    }
    return output;
}
} // namespace
cv::Mat render(const Scene &s, const Frame &f, int workers, V bg) {
    return paint(s, f, workers, bg, {}, nullptr);
}
// Checkpoints are bound to the actual geometry, camera poses, source identities
// and learning schedule. A mismatched or truncated file is never applied.
static QString resumeFile(const Scene &s, const Job &job, int steps, int pixels) {
    if (!job.cfg["resume"].toBool(true) || job.dir.isEmpty())
        return {};
    QCryptographicHash h(QCryptographicHash::Sha256);
    h.addData(QByteArray(job.cfg["adaptive"].toBool(job.quality() > 0) ? "GS403A " : "GS403 ") +
              QByteArray::number(steps) + " " + QByteArray::number(pixels));
    h.addData(QJsonDocument(metadata(s)["cameras"].toArray()).toJson(QJsonDocument::Compact));
    for (auto &c : s.cameras) {
        QFileInfo info(c.file);
        h.addData(QByteArray::number(info.size()) + " " +
                  QByteArray::number(info.lastModified().toMSecsSinceEpoch()));
    }
    for (auto &p : s.points) {
        for (auto v : {p.p, p.rgb})
            h.addData(QByteArrayView(reinterpret_cast<const char *>(v.val), sizeof(v.val)));
    }
    QString dir = path(cacheRoot(job.dir), "gs");
    require(QDir().mkpath(dir), "不能创建断点目录");
    return path(dir, QString(h.result().toHex()) + ".bin");
}
static void checkpoint(const QString &file, int completed, double psnr, const Scene &s,
                       const vector<V> &base) {
    if (file.isEmpty() || !completed)
        return;
    QSaveFile out(file);
    require(out.open(QIODevice::WriteOnly), "无法保存训练断点");
    QDataStream d(&out);
    d << quint32(0x47533304) << qint32(completed) << quint64(s.points.size()) << psnr;
    QByteArray block;
    block.reserve(4096 * 173);
    for (size_t i = 0; i < s.points.size(); ++i) {
        auto &p = s.points[i];
        double values[17];
        int k = 0;
        for (auto v : {p.p, p.rgb, p.radius, base[i]})
            for (double x : v.val)
                values[k++] = x;
        for (int a = 0; a < 4; ++a)
            values[k++] = p.orientation[a];
        values[k] = p.opacity;
        block.append(reinterpret_cast<const char *>(values), sizeof(values));
        block.append(reinterpret_cast<const char *>(p.slope.val), 36);
        block.append(static_cast<char>(p.classification));
        if (block.size() >= 4096 * 173 || i + 1 == s.points.size()) {
            d.writeRawData(block.constData(), block.size());
            block.resize(0);
        }
    }
    require(d.status() == QDataStream::Ok && out.commit(), "训练断点写入失败");
}
static int resume(const QString &file, Scene &s, vector<V> &base, int steps, double &initial) {
    if (file.isEmpty())
        return 0;
    QFile in(file);
    if (!in.open(QIODevice::ReadOnly))
        return 0;
    QDataStream d(&in);
    quint32 tag;
    qint32 it;
    quint64 n;
    double psnr;
    d >> tag >> it >> n >> psnr;
    if (d.status() != QDataStream::Ok || !std::isfinite(psnr) || tag != 0x47533304 || it < 1 ||
        it > steps || n < s.points.size() || n > s.points.size() + s.points.size() / 5 || n > 5000000 ||
        quint64(in.size()) != 24 + 173 * n)
        return 0;
    vector<Ellipsoid> loaded(n);
    vector<V> original(n);
    for (size_t i = 0; i < n; ++i) {
        auto &p = loaded[i];

        double values[17];
        if (d.readRawData(reinterpret_cast<char *>(values), sizeof(values)) != sizeof(values))
            return 0;
        for (auto x : values)
            if (!std::isfinite(x))
                return 0;
        int k = 0;
        for (auto v : {&p.p, &p.rgb, &p.radius, &original[i]})
            for (double &x : v->val)
                x = values[k++];
        for (int a = 0; a < 3; ++a)
            if (!(original[i][a] > 0 && p.radius[a] > 0))
                return 0;
        for (int a = 0; a < 4; ++a)
            p.orientation[a] = values[k++];
        p.opacity = values[k];
        if (d.readRawData(reinterpret_cast<char *>(p.slope.val), 36) != 36 ||
            !std::isfinite(cv::norm(p.slope)))
            return 0;
        d >> p.classification;
        if (!(p.orientation.norm() > .5 && p.orientation.norm() < 2 && p.opacity > 0 && p.opacity < 1))
            return 0;
    }
    if (d.status() != QDataStream::Ok)
        return 0;
    s.points.swap(loaded);
    base.swap(original);
    initial = psnr;
    return it;
}

namespace {
// Both owner and helpers score the same frozen state. Only positions,
// footprint, opacity and scalar residuals are shared, never optimiser state.
struct DensityIndex {
    struct Sphere {
        V center;
        double radius;
    };
    static constexpr size_t block = 128;
    vector<Sphere> blocks;
    vector<V> centers;
    const Scene &s;
    size_t n;
    vector<cv::Vec3f> projected;
    vector<size_t> inView;
    explicit DensityIndex(const Scene &s) : s(s), n(s.points.size()), projected(n) {
        inView.reserve(n / 3);
        // Reuse a dense position stream for the visibility scan of each camera.
        // A full ellipsoid also includes colour, harmonics and rotation.
        centers.reserve(n);
        for (const auto &p : s.points)
            centers.push_back(p.p);
        // Morton locality allows whole runs of centres to be culled. The
        // visibility test only samples projected centres, never footprints.
        for (size_t i = 0; i < n; i += block) {
            V a = centers[i], b = a;
            for (size_t k = i + 1; k < std::min(i + block, n); k++)
                for (int j = 0; j < 3; j++) {
                    a[j] = std::min(a[j], centers[k][j]);
                    b[j] = std::max(b[j], centers[k][j]);
                }
            blocks.push_back({.5 * (a + b), .50001 * cv::norm(b - a) + 1.e-7});
        }
    }
    void accumulate(const Frame &f, const cv::Mat1f &loss, vector<float> &score, const cv::Mat &rgb = {},
                    const cv::Mat &truth = {}) {
        cv::Mat1f depth(f.h, f.w, 1.e30f);
        inView.clear();
        for (size_t t = 0; t < blocks.size(); t++) {
            auto q = f.axes * (blocks[t].center - f.eye);
            auto r = blocks[t].radius;
            if (q[2] + r <= 0)
                continue;
            if (!f.ortho && f.cx >= 0 && f.cy >= 0 && f.cx <= f.w && f.cy <= f.h && f.focal > 0) {
                double z = (q[2] + r) / f.focal;
                if (q[0] + r < -f.cx * z || q[1] + r < -f.cy * z || q[0] - r > (f.w - f.cx) * z ||
                    q[1] - r > (f.h - f.cy) * z)
                    continue;
            }
            for (size_t j = t * block; j < std::min(n, t * block + block); ++j) {
                auto q = f.project(centers[j]);
                if (q[2] <= 0 || q[0] < 0 || q[1] < 0 || q[0] >= f.w || q[1] >= f.h)
                    continue;
                inView.push_back(j);
                projected[j] = q;
                float &z = depth(int(q[1]), int(q[0]));
                z = std::min(z, float(q[2]));
            }
        }
        const bool detail = s.stats.contains("高斯高精度支撑");
        for (size_t j : inView) {
            auto q = projected[j];
            int x = std::min(f.w - 1, int(q[0])), y = std::min(f.h - 1, int(q[1]));
            auto &p = s.points[j];
            double major = std::max({p.radius[0], p.radius[1], p.radius[2]});
            double pixels = major * f.focal / q[2];
            if (pixels < 1.05 || p.opacity < .15 || q[2] > depth(y, x) + major)
                continue;
            auto sample = [&](int a, int b) {
                if (!loss.empty())
                    return loss(b, a);
                F d = rgb.at<F>(b, a) - truth.at<F>(b, a);
                return d.dot(d);
            };
            float sq = sample(x, y);
            if (detail && pixels > 1.55) {
                // Use a cross of residual samples so a large splat straddling
                // a high-contrast edge can split even when its centre fits.
                int r = std::min(4, qRound(pixels * .62));
                float surround = sample(std::max(0, x - r), y) + sample(std::min(f.w - 1, x + r), y) +
                                 sample(x, std::max(0, y - r)) + sample(x, std::min(f.h - 1, y + r));
                sq = .55f * sq + .1125f * surround;
            }
            score[j] += float(sq * std::min(5., pixels) * p.opacity);
        }
    }
};
cv::Mat1f residuals(const cv::Mat &rgb, const cv::Mat &truth) {
    cv::Mat1f loss(rgb.rows, rgb.cols);
    for (int y = 0; y < rgb.rows; ++y)
        for (int x = 0; x < rgb.cols; ++x) {
            F d = rgb.at<F>(y, x) - truth.at<F>(y, x);
            loss(y, x) = d.dot(d);
        }
    return loss;
}
// Temporary same-version jobs, limited to little endian IEEE workers.
bool publish(const QString &file, const void *data, qsizetype size) {
    QSaveFile dest(file);
    if (!dest.open(QIODevice::WriteOnly))
        return false;
    auto raw = QByteArrayView(static_cast<const char *>(data), size);
    auto sum = QCryptographicHash::hash(raw, QCryptographicHash::Sha256);
    return dest.write(sum) == sum.size() && dest.write(raw.data(), size) == size && dest.commit();
}
bool receive(const QString &file, void *data, qsizetype size) {
    QFile f(file);
    if (QFileInfo(file).isSymLink() || !f.open(QFile::ReadOnly) || f.size() != size + 32)
        return false;
    auto expected = f.read(32);
    auto ptr = static_cast<char *>(data);
    return f.read(ptr, size) == size &&
           QCryptographicHash::hash(QByteArrayView(ptr, size), QCryptographicHash::Sha256) == expected;
}
using FootprintRow = std::array<double, 5>;
} // namespace
bool helpDensity(const QString &dir, const Json &item, std::atomic_bool *stop) {
    int count = item["points"].toInt();
    auto views = item["cameras"].toArray();
    require(count >= 4 && count <= 5000000 && !views.empty() && views.size() <= 64, "细分协作清单无效");
    Scene s;
    restore(s, item);
    if (item["detail"].toBool())
        s.stats["高斯高精度支撑"] = true;
    {
        vector<FootprintRow> data(count);
        if (!receive(path(dir, "footprints"), data.data(), count * sizeof(FootprintRow)))
            return false;
        s.points.reserve(count);
        for (auto &r : data) {
            Ellipsoid p;
            p.p = V(r[0], r[1], r[2]);
            p.radius = V::all(r[3]);
            p.opacity = r[4];
            require(cv::norm(p.p) < 1.e10 && r[3] > 0 && r[3] < 1.e8 && r[4] >= 0 && r[4] <= 1,
                    "高斯快照错误");
            s.points.push_back(p);
        }
    }
    DensityIndex index(s);
    bool contributed = false;
    for (int i = int(views.size()) - 1; i >= 0; --i) {
        if ((stop && stop->load()) || !QFileInfo::exists(path(dir, "active.json")))
            break;
        auto key = path(dir, "view-" + QString::number(i));
        if (!QFileInfo::exists(key + ".loss"))
            continue;
        QFile claim(key + ".claim");
        if (!claim.open(QIODevice::NewOnly | QIODevice::WriteOnly))
            continue;
        claim.close();
        auto &f = s.cameras[i];
        require(f.w > 0 && f.h > 0 && f.w <= 1280 && f.h <= 1280 && f.focal > 0 && f.focal < 1.e7 &&
                    cv::norm(f.eye) < 1.e10 && cv::norm(f.axes) < 10 && std::abs(f.cx) < 1.e6 &&
                    std::abs(f.cy) < 1.e6,
                "高斯视角错误");
        cv::Mat1f loss(f.h, f.w);
        if (!receive(key + ".loss", loss.data, loss.total() * sizeof(float)))
            continue;
        vector<float> scores(count);
        index.accumulate(f, loss, scores);
        if (publish(key + ".score", scores.data(), scores.size() * sizeof(float)))
            contributed = true;
    }
    return contributed;
}
// Score visible, resolvable splats against training residuals. A centre-depth
// buffer prevents splitting occluded splats because of a roof in front of them.
static void refineDensity(Scene &s, const Job &job, const vector<Frame> &frames, Compute &renderer, V bg,
                          const std::function<cv::Mat(int)> &photo, vector<V> &base, int progress) {
    const size_t n = s.points.size();
    const bool full = s.stats.contains("高斯高精度支撑") && !job.cfg["quickPolish"].toBool();
    const size_t budget = std::min<size_t>(n / (full                                 ? 4
                                                : s.stats.contains("高斯高精度支撑") ? 6
                                                                                     : 5),
                                           5000000 - std::min<size_t>(n, 5000000));
    if (!budget)
        return;
    vector<float> score(n);
    int samples = std::min<int>(full ? 64 : 22, frames.size());
    s.stats["细分评估视角"] = samples;

    const auto dir = job.pairDirectory;
    bool shared =
        !dir.isEmpty() && !job.pairBatch.isEmpty() && samples >= 4 && job.cfg["shareDensity"].toBool();
    auto active = path(dir, "active.json");
    auto cleanup = qScopeGuard([&] {
        if (shared)
            QFile::remove(active);
    });
    auto key = [&](int k) { return path(dir, "view-" + QString::number(k)); };
    auto view = [&](int k) {
        int index = k * int(frames.size() - 1) / std::max(1, samples - 1);
        // The first and last pairs constrain otherwise one-sided areas.
        if (s.stats.contains("高斯高精度支撑") && int(frames.size()) >= samples * 2) {
            if (k == 1)
                return 1;
            if (k == samples - 2)
                return int(frames.size()) - 2;
        }
        return index;
    };
    auto loss = [&](int i) {
        auto truth = photo(i);
        return residuals(renderer.image(s, frames[i], job.workers(), bg), truth);
    };
    vector<cv::Mat1f> saved(samples);
    if (shared) {
        Scene snapshot;
        for (int k = 0; k < samples; ++k) {
            auto camera = frames[view(k)];
            camera.file.clear();
            snapshot.cameras.push_back(camera);
        }
        auto info = metadata(snapshot);
        info["version"] = 2;
        info["batch"] = job.pairBatch;
        info["points"] = qint64(n);
        info["detail"] = s.stats.contains("高斯高精度支撑");
        vector<FootprintRow> data;
        data.reserve(n);
        for (auto &p : s.points)
            data.push_back(
                {p.p[0], p.p[1], p.p[2], std::max({p.radius[0], p.radius[1], p.radius[2]}), p.opacity});
        shared = publish(path(dir, "footprints"), data.data(), n * sizeof(FootprintRow));
        if (shared) {
            for (int k = samples - 1; k >= samples / 2; --k) {
                job.progress(progress, "准备高斯细分视角");
                saved[k] = loss(view(k));
                publish(key(k) + ".loss", saved[k].data, saved[k].total() * sizeof(float));
                if (k == samples - 1)
                    save(active, info);
            }
        }
    }
    DensityIndex index(s);
    int helped = 0;
    for (int k = 0; k < samples; ++k) {
        job.progress(progress, QString("细分高残差高斯 · 视角 %1 / %2").arg(k + 1).arg(samples));
        if (shared && !saved[k].empty() && QFileInfo::exists(key(k) + ".score")) {
            vector<float> chunk(n);
            if (receive(key(k) + ".score", chunk.data(), n * sizeof(float)) &&
                std::all_of(chunk.begin(), chunk.end(), [](float v) { return v >= 0 && v <= 1.e5; })) {
                for (size_t j = 0; j < n; ++j)
                    score[j] += chunk[j];
                ++helped;
                continue;
            }
        }
        int i = view(k);
        if (saved[k].empty()) {
            auto truth = photo(i);
            index.accumulate(frames[i], {}, score, renderer.image(s, frames[i], job.workers(), bg),
                             truth);
        } else
            index.accumulate(frames[i], saved[k], score);
    }
    if (shared)
        s.stats["协作高斯细分视角"] = helped;
    // Broad splats on sparsely observed ground get fewer residual samples.
    // Prioritise visible ones without displacing fine structures at depth edges.
    const double support = s.stats["高斯支撑距离"].toDouble();
    if (support > 0)
        for (size_t i = 0; i < n; ++i) {
            auto &p = s.points[i];
            double extent = std::max({p.radius[0], p.radius[1], p.radius[2]}) / support;
            if (score[i] > 0 && extent > .36)
                score[i] *= float(std::min(5., 1. + (extent - .36) * 8.));
        }
    vector<size_t> candidates;
    for (size_t i = 0; i < n; ++i)
        if (score[i] > .007)
            candidates.push_back(i);
    if (candidates.size() > budget) {
        std::nth_element(candidates.begin(), candidates.begin() + budget, candidates.end(),
                         [&](size_t a, size_t b) { return score[a] > score[b]; });
        candidates.resize(budget);
    }
    s.points.reserve(n + candidates.size());
    base.reserve(n + candidates.size());
    for (size_t i : candidates) {
        auto &p = s.points[i];
        int k = std::max_element(p.radius.val, p.radius.val + 3) - p.radius.val;
        V v{};
        bool wide = support > 0 && p.radius[k] > .39 * support;
        // Limit separation in sparsely sampled cells. Splitting a large
        // principal axis along its full extent can detach both children.
        v[k] = wide ? std::min((full ? .34 : .26) * p.radius[k], (full ? .186 : .147) * support)
                    : (full ? .584 : .53) * p.radius[k];
        V shift = p.orientation.toRotMat3x3() * v;
        p.radius[k] *= wide ? (full ? .83 : .89) : (full ? .685 : .72);
        base[i][k] *= wide ? (full ? .83 : .89) : (full ? .685 : .72);
        p.opacity = std::clamp((1 - std::sqrt(1 - p.opacity)) / .763, .03, .995);
        auto child = p;
        p.p -= shift;
        child.p += shift;
        s.points.push_back(child);
        base.push_back(base[i]);
    }
}

// Extra support is for appearance only. Do not change the survey point cloud,
// the control network or the geometry used to create DSM and mesh products.
namespace {
struct SurveyBand {
    double low, high, height;
};
static std::optional<SurveyBand> surveyBand(const Scene &s) {
    if (s.points.size() < 1000 ||
        (!s.epsg && !s.stats["任意坐标系基准"].toObject()["sourceEPSG"].toInt()) || s.cameras.size() < 4)
        return {};
    vector<double> z;
    int down = 0;
    for (auto &f : s.cameras) {
        z.push_back(f.eye[2]);
        if (f.axes(2, 2) < -.42)
            ++down;
    }
    if (down * 5 < int(z.size()) * 4)
        return {};
    std::sort(z.begin(), z.end());
    double flight = z[z.size() / 2];
    z.clear();
    // Estimate from the central quantiles, never from the extreme point bounds.
    for (size_t i = 0; i < s.points.size(); i += std::max<size_t>(1, s.points.size() / 75000))
        z.push_back(s.points[i].p[2]);
    std::sort(z.begin(), z.end());
    double height = flight - z[z.size() / 2];
    double a = z[z.size() / 10], b = z[z.size() * 98 / 100];
    if (!(height > 1.e-6 && b - a < .58 * height))
        return {};
    return SurveyBand{a - .18 * height, b + .21 * height, height};
}
struct EdgeCamera {
    Frame camera;
    cv::Mat rgb;
    cv::Mat1b grey;
};
static vector<Ellipsoid> supplement(const vector<V> &centers, const vector<EdgeCamera> &frames,
                                    int index, const SurveyBand &band, int budget) {
    const auto &ref = frames[index];
    auto &f = ref.camera;
    if (f.axes(2, 2) > -.42)
        return {};
    vector<std::pair<double, int>> mates, cross;
    auto axis = f.axes.t() * V(0, 0, 1);
    for (int i = 0; i < int(frames.size()); ++i) {
        auto &g = frames[i].camera;
        double baseline = cv::norm(g.eye - f.eye) / band.height;
        double angle = axis.dot(g.axes.t() * V(0, 0, 1));
        if (angle > .62 && baseline > .045 && baseline < 1.5)
            mates.emplace_back(baseline + 1 - angle, i);
        else if (angle > -.20 && baseline > .70 && baseline < 3.4 && g.axes(2, 2) < -.42)
            cross.emplace_back(std::abs(baseline - 2.) + .25 * (1 - angle), i);
    }
    if (mates.empty())
        return {};
    std::sort(mates.begin(), mates.end());
    if (mates.size() > 14)
        mates.resize(14);
    const size_t primary = mates.size();
    std::sort(cross.begin(), cross.end());
    mates.insert(mates.end(), cross.begin(), cross.begin() + std::min<size_t>(cross.size(), 16));
    // A cell covers roughly one sample spacing. Retain the nearest surface
    // along the view ray rather than propagating ground depth through a roof.
    constexpr int cell = 3;
    int w = (f.w + cell - 1) / cell, h = (f.h + cell - 1) / cell;
    cv::Mat1f depths(h, w, 0.f);
    for (const auto &p : centers) {
        auto q = f.project(p);
        if (q[2] <= 0 || q[0] < 0 || q[1] < 0 || q[0] >= w * cell || q[1] >= h * cell)
            continue;
        auto &z = depths(int(q[1]) / cell, int(q[0]) / cell);
        if (!z || z > q[2])
            z = q[2];
    }
    vector<Ellipsoid> out, rim;
    // Integral image prevents a costly neighbourhood search for empty
    // regions which cannot be constrained by a nearby measured depth.
    cv::Mat1i density;
    cv::integral(depths > 0, density, CV_32S);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            if (depths(y, x))
                continue;
            auto neighbours = [&](int size) {
                int l = std::max(0, x - size), r = std::min(w, x + size + 1);
                int t = std::max(0, y - size), b = std::min(h, y + size + 1);
                return (density(b, r) - density(t, r) - density(b, l) + density(t, l)) / 255;
            };
            if (neighbours(1) >= 5 || neighbours(120) < 3)
                continue;
            int u = std::min(f.w - 2, x * cell + 1), v = std::min(f.h - 2, y * cell + 1);
            if (u < 1 || v < 1)
                continue;
            V ray = f.ray({double(u), double(v)});
            if (ray[2] > -.17)
                continue;
            // No surface support beyond this neighbourhood means no depth proposal.
            float local[32];
            int m = 0;
            auto probe = [&](int dx, int dy) {
                if (m == 32 || x + dx < 0 || y + dy < 0 || x + dx >= w || y + dy >= h)
                    return;
                double d = depths(y + dy, x + dx);
                if (d > 0)
                    local[m++] =
                        float(f.eye[2] + f.ray({double(u + cell * dx), double(v + cell * dy)})[2] * d);
            };
            bool sparseArea = neighbours(9) < 3;
            int first = 1;
            if (sparseArea) {
                int last = 120;
                while (first < last) {
                    int mid = (first + last) / 2;
                    if (neighbours(mid))
                        last = mid;
                    else
                        first = mid + 1;
                }
            }
            for (int r = first; r <= std::min(120, first + 18) && m < 7; ++r) {
                for (int i = -r; i < r; ++i) {
                    probe(i, -r);
                    probe(r, i);
                    probe(-i, r);
                    probe(-r, -i);
                }
            }
            if (m < 3)
                continue;
            std::nth_element(local, local + m / 2, local + m);
            double mid = local[m / 2], z = (mid - f.eye[2]) / ray[2];
            if (z <= 0)
                continue;
            auto color = ref.rgb.at<cv::Vec3b>(v, u);
            double best = sparseArea ? 19.6 : 19.;
            double depth = 0;
            auto basePt = f.eye + ray * z;
            int tried = 0;
            for (size_t k = 0; k < mates.size(); ++k) {
                bool wide = k >= primary;
                // Large changes of perspective are useful only where a nearer pair
                // failed. Require a textured patch and an unambiguous correlation.
                if (wide && (depth || !sparseArea || u < 2 || v < 2 || u >= f.w - 2 || v >= f.h - 2))
                    break;
                auto &mate = mates[k];
                auto &other = frames[mate.second];
                auto &g = other.camera;
                auto q = g.project(basePt);
                double border = sparseArea ? -21 : 2;
                if (q[2] < .1 * band.height || q[0] < border || q[1] < border || q[0] >= g.w - border ||
                    q[1] >= g.h - border)
                    continue;
                // Search a short interval on the epipolar line. Require agreement
                // of the actual colour and a cross of neighbouring samples.
                auto direction = g.axes * ray;
                double dx = (g.focal * direction[0] - (q[0] - g.cx) * direction[2]) / q[2];
                double dy = (g.focal * direction[1] - (q[1] - g.cy) * direction[2]) / q[2];
                double speed = std::hypot(dx, dy);
                if (speed * z < 8.)
                    continue;
                double step = std::min(.7 / speed, .012 * band.height / std::abs(ray[2]));
                // Map the cross through the local horizontal tangent plane.
                // Using identical image offsets fails for reciprocal flight lines.
                auto offsetPixel = [&](int i) {
                    V t = f.axes.t() * V(i == 0, i == 1, 0);
                    V dp = g.axes * (t - ray * (t[2] / ray[2])) * (z / f.focal);
                    return cv::Point(qRound((g.focal * dp[0] - (q[0] - g.cx) * dp[2]) / q[2]),
                                     qRound((g.focal * dp[1] - (q[1] - g.cy) * dp[2]) / q[2]));
                };
                auto right = offsetPixel(0), down = offsetPixel(1);
                int pad = std::max(
                    {std::abs(right.x), std::abs(right.y), std::abs(down.x), std::abs(down.y), 1});
                if (pad > 6)
                    continue;
                int extent = wide ? 40 : (sparseArea ? 23 : 3);
                double match = 1.e10, runner = 1.e10, candidate = 0;
                int lastX = -1, lastY = -1;
                if (wide)
                    pad *= 2;
                for (int delta = -extent; delta <= extent; ++delta) {
                    double offset = step * delta;
                    double ratio = q[2] / (q[2] + offset * direction[2]);
                    int a = qRound(q[0] + dx * offset * ratio), b = qRound(q[1] + dy * offset * ratio);
                    if (a < pad || b < pad || a >= g.w - pad || b >= g.h - pad)
                        continue;
                    if (wide && a == lastX && b == lastY)
                        continue;
                    lastX = a;
                    lastY = b;
                    auto second = other.rgb.at<cv::Vec3b>(b, a);
                    double loss = 0;
                    for (int c = 0; c < 3; ++c)
                        loss += std::abs(int(color[c]) - second[c]) / 6.;
                    if (loss >= best)
                        continue;
                    for (int sign : {-1, 1}) {
                        loss += std::abs(int(ref.grey(v, u + sign)) -
                                         other.grey(b + sign * right.y, a + sign * right.x)) *
                                .125;
                        loss += std::abs(int(ref.grey(v + sign, u)) -
                                         other.grey(b + sign * down.y, a + sign * down.x)) *
                                .125;
                    }
                    if (wide) {
                        int low = 255, high = 0;
                        double patch = 0;
                        for (int sy = -2; sy <= 2; sy += 2)
                            for (int sx = -2; sx <= 2; sx += 2) {
                                int value = ref.grey(v + sy, u + sx);
                                low = std::min(value, low);
                                high = std::max(value, high);
                                cv::Point t = right * sx + down * sy;
                                if (a + t.x < 0 || b + t.y < 0 || a + t.x >= g.w || b + t.y >= g.h) {
                                    patch = 1.e8;
                                    continue;
                                }
                                patch += std::abs(value - int(other.grey(b + t.y, a + t.x)));
                            }
                        if (high - low < 18)
                            continue;
                        loss = .45 * loss + .55 * patch / 9.;
                        if (loss < match) {
                            runner = match;
                            match = loss;
                            candidate = z + offset;
                        } else
                            runner = std::min(runner, loss);
                        continue;
                    }
                    loss += std::abs(delta) * (sparseArea ? .82 : 1.4);
                    if (loss < best) {
                        best = loss;
                        depth = z + offset;
                    }
                }
                if (wide && match < 11 && match < runner * .89) {
                    depth = candidate;
                    break;
                }
                if (best < 6 || ++tried >= (wide ? 7 : (sparseArea ? 5 : 3)))
                    break;
            }
            if (!depth)
                continue;
            Ellipsoid p;
            p.p = f.eye + ray * depth;
            if (p.p[2] < band.low || p.p[2] > band.high)
                continue;
            p.rgb = V(color[2], color[1], color[0]) / 255.;
            (sparseArea ? rim : out).push_back(p);
        }
    // Preserve scarce multi-view samples at the ends of a strip. The
    // uniform per-camera budget is reserved for already populated areas.
    if (int(out.size()) > budget) {
        for (int i = 0; i < budget; ++i)
            out[i] = out[size_t(i) * out.size() / budget];
        out.resize(budget);
    }
    int more = std::min<int>(rim.size(), budget * 4);
    for (int k = 0; k < more; ++k)
        out.push_back(rim[size_t(k) * rim.size() / more]);
    return out;
}
// Limit redundant centres in well-covered areas only. Morton order keeps
// neighbouring splats near one another for coalesced GPU accesses.
static uint64_t spread(uint64_t x) {
    x = (x | (x << 32)) & 0x1f00000000ffffULL;
    x = (x | (x << 16)) & 0x1f0000ff0000ffULL;
    x = (x | (x << 8)) & 0x100f00f00f00f00fULL;
    x = (x | (x << 4)) & 0x10c30c30c30c30c3ULL;
    return (x | (x << 2)) & 0x1249249249249249ULL;
}
static void consolidate(Scene &s, const Job &j, double height) {
    if (s.points.size() < 50000)
        return;
    auto [lo, hi] = s.bounds();
    double step = height / (j.quality() == 2 ? 428. : 305.);
    if (!(step > 0 && cv::norm(hi - lo) / step < 2097151))
        return;
    vector<std::pair<uint64_t, int>> ids;
    ids.reserve(s.points.size());
    for (int i = 0; i < int(s.points.size()); ++i) {
        V q = (s.points[i].p - lo) / step;
        ids.emplace_back(spread(q[0]) | (spread(q[1]) << 1) | (spread(q[2]) << 2), i);
    }
    std::sort(ids.begin(), ids.end());
    vector<Ellipsoid> merged;
    merged.reserve(ids.size());
    for (size_t i = 0; i < ids.size();) {
        auto &p = s.points[ids[i].second];
        auto q = p;
        size_t next = i + 1;
        while (next < ids.size() && ids[next].first == ids[i].first) {
            auto &v = s.points[ids[next++].second];
            q.p += v.p;
            q.rgb += v.rgb;
        }
        if (next > i + 1) {
            q.p /= double(next - i);
            q.rgb /= double(next - i);
        }
        merged.push_back(q);
        i = next;
    }
    s.stats["高斯合并重复采样"] = qint64(s.points.size() - merged.size());
    s.points.swap(merged);
}
// Recheck connectivity after optimisation. A point can lose its last neighbour
// when a component is filtered or clipped, or move away during gradient descent.
// Retain connected pairs, even on a thin wire. The range scales with the flight.
static void pruneDetached(Scene &s, bool adaptive = false) {
    if (!s.stats.contains("高斯支撑距离") || s.points.size() < 2)
        return;
    double radius = s.stats["高斯支撑距离"].toDouble();
    auto [lo, hi] = s.bounds();
    if (!(radius > 0) || cv::norm(hi - lo) / radius > 2097147)
        return;
    auto cell = [&](size_t i) {
        auto v = (s.points[i].p - lo) / radius;
        return cv::Vec3i(int(v[0]) + 1, int(v[1]) + 1, int(v[2]) + 1);
    };
    auto key = [](cv::Vec3i c) { return uint64_t(c[0]) | uint64_t(c[1]) << 21 | uint64_t(c[2]) << 42; };
    std::unordered_map<uint64_t, int> heads;
    heads.reserve(s.points.size() / 4);
    vector<int> next(s.points.size(), -1);
    for (int i = 0; i < int(next.size()); ++i) {
        auto [it, first] = heads.try_emplace(key(cell(i)), i);
        if (!first) {
            next[i] = it->second;
            it->second = i;
        }
    }
    vector<unsigned char> found(next.size());
    // The closest neighbour test alone removes useful broad supports on
    // the rim. A small or translucent splat cannot bridge that distance.
    // Test such centres against a shorter radius, then verify connectivity
    // once more after removal. Distances are relative to flight height.
    auto supported = [&](int i, int start, double limit2) {
        for (int k = start; k >= 0; k = next[k]) {
            if (k == i)
                continue;
            auto d = s.points[i].p - s.points[k].p;
            if (d.dot(d) <= limit2)
                return true;
        }
        return false;
    };
    for (int i = 0; i < int(next.size()); ++i) {
        auto c = cell(i);
        auto &p = s.points[i];
        double limit = radius;
        if (adaptive && p.opacity * std::max({p.radius[0], p.radius[1], p.radius[2]}) < .195 * radius)
            limit *= .585;
        if (supported(i, heads.at(key(c)), limit * limit)) {
            found[i] = 1;
            continue;
        }
        for (int z = -1; z <= 1 && !found[i]; z++)
            for (int y = -1; y <= 1 && !found[i]; y++)
                for (int x = -1; x <= 1 && !found[i]; x++) {
                    if (!x && !y && !z)
                        continue;
                    auto it = heads.find(key(c + cv::Vec3i(x, y, z)));
                    if (it != heads.end())
                        found[i] = supported(i, it->second, limit * limit);
                }
    }
    size_t out = 0;
    for (size_t i = 0; i < next.size(); ++i)
        if (found[i]) {
            if (out != i)
                s.points[out] = s.points[i];
            ++out;
        }
    require(out >= 4, "孤立点过滤后有效高斯过少，请关闭航带边缘优化");
    s.stats["训练后离群点移除"] = qint64(next.size() - out);
    s.points.resize(out);
}
} // namespace
// Reject gross stereo depths before making a point cloud, classifying ground
// or choosing raster bounds. Keep the original AT network and laser data.
void filterAerialDepth(Scene &s, const Job &j) {
    if (s.splat || j.cfg["type"].toInt() != 0 || !j.cfg["dense"].toBool(true) ||
        !j.cfg["fusion"].toArray().isEmpty() || !j.cfg["edgeSupport"].toBool(true) ||
        !j.cfg["water"].toArray().isEmpty() || !s.stats.contains("稠密匹配点"))
        return;
    auto band = surveyBand(s);
    if (!band)
        return;
    const auto original = s.points.size();
    auto reject = [&](const Ellipsoid &p) { return p.p[2] < band->low || p.p[2] > band->high; };
    auto count = std::count_if(s.points.cbegin(), s.points.cend(), reject);
    if (!count || size_t(count) > original / 10)
        return;
    s.points.erase(std::remove_if(s.points.begin(), s.points.end(), reject), s.points.end());
    s.stats["航测异常高程移除"] = qint64(count);
    s.stats["航测支撑高度"] = band->height;
    s.stats["航测相对高程下限"] = band->low;
    s.stats["航测相对高程上限"] = band->high;
    j.progress(56, QString("过滤异常匹配高程 · %1 / %2").arg(count).arg(original));
}
namespace {
static void cleanBoundary(Scene &s, const Job &j) {
    const bool laser = j.cfg["type"].toInt() == 1 && !j.cfg["fusion"].toArray().isEmpty();
    if (!j.cfg["edgeSupport"].toBool(true) || (!laser && !j.cfg["fusion"].toArray().isEmpty()) ||
        !j.cfg["water"].toArray().isEmpty() || s.splat)
        return;
    auto band = surveyBand(s);
    if (!laser && s.stats.value("航测支撑高度").toDouble() > 0)
        band = SurveyBand{s.stats["航测相对高程下限"].toDouble(), s.stats["航测相对高程上限"].toDouble(),
                          s.stats.value("航测支撑高度").toDouble()};
    if (!band)
        return;
    auto n = s.points.size();
    s.points.erase(std::remove_if(s.points.begin(), s.points.end(),
                                  [&](auto &p) { return p.p[2] < band->low || p.p[2] > band->high; }),
                   s.points.end());
    s.stats["高斯异常高程移除"] = qint64(n - s.points.size());
    n += size_t(s.stats.value("航测异常高程移除").toInteger());
    s.stats["高斯相对高程下限"] = band->low;
    s.stats["高斯相对高程上限"] = band->high;
    if (j.quality() == 0 || n > 3000000 || s.cameras.size() > 120)
        return;
    // The laser workflow does not run stereoDense. Cache the same level
    // once for both cross-view validation and subsequent colour training.
    if (laser && s.trainingPhotos.empty()) {
        j.progress(57, "读取融合训练航片");
        const int length = j.quality() == 2 ? 1496 : 1152;
        vector<cv::Mat> loaded(s.cameras.size());
        std::exception_ptr failure;
#pragma omp parallel for schedule(dynamic) num_threads(std::min(j.workers(), 8))
        for (int i = 0; i < int(loaded.size()); ++i) {
            if (j.stop && j.stop->load())
                continue;
            try {
                const auto &f = s.cameras[i];
                loaded[i] = f.rectify(photoBgr(f.file, length));
                require(!loaded[i].empty(), "无法读取融合影像 " + f.file);
            } catch (...) {
#pragma omp critical(mg_laser_load)
                {
                    if (!failure)
                        failure = std::current_exception();
                }
            }
        }
        if (failure)
            std::rethrow_exception(failure);
        j.progress(57, "融合影像就绪");
        for (int i = 0; i < int(loaded.size()); ++i)
            s.trainingPhotos.emplace(s.cameras[i].file, std::move(loaded[i]));
    }
    if (s.trainingPhotos.empty())
        return;
    j.progress(57, "交叉验证低覆盖区域");
    vector<EdgeCamera> frames;
    for (auto &src : s.cameras) {
        auto it = s.trainingPhotos.find(src.file);
        if (it == s.trainingPhotos.end())
            return;
        auto f = src.scaled(std::min(1., (j.quality() == 2 ? 1100. : 752.) / std::max(src.w, src.h)));
        EdgeCamera input{f, {}, {}};
        cv::resize(it->second, input.rgb, {f.w, f.h}, 0, 0, cv::INTER_AREA);
        cv::cvtColor(input.rgb, input.grey, cv::COLOR_BGR2GRAY);
        frames.push_back(input);
    }
    vector<V> centers;
    centers.reserve(s.points.size());
    for (const auto &p : s.points)
        centers.push_back(p.p);
    vector<vector<Ellipsoid>> chunks(frames.size());
    const int budget = std::max(1, int(std::min<size_t>(n / 3, 540000) / frames.size()));
    std::exception_ptr error;
#pragma omp parallel for schedule(dynamic) num_threads(j.workers())
    for (int i = 0; i < int(frames.size()); ++i) {
        if (j.stop && j.stop->load())
            continue;
        try {
            chunks[i] = supplement(centers, frames, i, *band, budget);
        } catch (...) {
#pragma omp critical(mg_supplement_error)
            { error = std::current_exception(); }
        }
    }
    if (error)
        std::rethrow_exception(error);
    QPolygonF polygon;
    for (auto a : j.cfg["roi"].toArray()) {
        V p = vec(a) * s.stats["手动缩放"].toDouble(1.);
        polygon << QPointF(p[0], p[1]);
    }
    if (polygon.size() >= 3)
        for (auto &chunk : chunks)
            chunk.erase(std::remove_if(chunk.begin(), chunk.end(),
                                       [&](const Ellipsoid &e) {
                                           return !polygon.containsPoint({e.p[0], e.p[1]},
                                                                         Qt::OddEvenFill);
                                       }),
                        chunk.end());
    size_t count = 0;
    for (auto &chunk : chunks)
        count += chunk.size();
    s.points.reserve(s.points.size() + count);
    for (auto &chunk : chunks)
        s.points.insert(s.points.end(), chunk.begin(), chunk.end());
    s.stats["高斯弱覆盖补点"] = qint64(count);
    consolidate(s, j, band->height);
    if (s.stats.contains("高斯合并重复采样"))
        s.stats["高斯支撑距离"] = (j.quality() == 2 ? .0195 : .020) * band->height;
}
} // namespace

// Observer-only suppression. Single-strand features and isolated roof corners
// can carry genuine appearance, so never remove them from the deliverable.
size_t isolatePreview(Scene &s, double distance) {
    require(s.splat && distance > 0 && std::isfinite(distance), "预览支撑半径无效");
    const auto saved = s.stats;
    const size_t before = s.points.size();
    s.stats["高斯支撑距离"] = distance;
    pruneDetached(s);
    s.stats = saved;
    return before - s.points.size();
}

void optimize(Scene &s, const Job &job) {
    cleanBoundary(s, job);
    if (job.quality() == 2 && s.stats.contains("高斯合并重复采样"))
        s.stats["高斯高精度支撑"] = true;
    require(!s.cameras.empty(), "高斯优化需要已定位影像");
    if (!s.splat)
        initShapes(s, job.workers());
    int count = int(s.cameras.size());
    int steps = std::clamp(job.cfg["steps"].toInt(), 0, 20000);
    const bool strip = s.stats.contains("高斯合并重复采样");
    const bool autoStrip = !steps && strip && job.quality() == 2 && count >= 24;
    if (!steps)
        steps = std::max(24, count) * (job.quality() == 0   ? 3
                                       : job.quality() == 1 ? (strip ? 10 : 12)
                                                            : (strip ? 23 : 35));
    const int baseSteps = steps;
    const int splitAt = baseSteps * 2 / 5;
    const bool fineSchedule = autoStrip && !job.cfg["quickPolish"].toBool();
    if (autoStrip)
        steps += (fineSchedule ? 11 : -1) * count;
    int pixels = job.quality() == 0   ? 400
                 : job.quality() == 1 ? (s.stats.contains("高斯合并重复采样") ? 896 : 720)
                                      : (strip ? 1280 : 1100);
    vector<Frame> frames;
    for (auto &src : s.cameras)
        frames.push_back(src.scaled(std::min(1., double(pixels) / std::max(src.w, src.h))));
    vector<cv::Mat> data(count);
    auto photo = [&](int i) {
        auto &img = data[i];
        auto &f = frames[i];
        if (img.empty()) {
            auto cached = s.trainingPhotos.find(f.file);
            auto bgr = cached == s.trainingPhotos.end() ? f.rectify(photoBgr(f.file, std::max(f.w, f.h)))
                                                        : cached->second;
            require(!bgr.empty(), "找不到训练影像 " + f.file);
            // Stereo keeps a low-pass filtered level near the training resolution.
            // Resampling it with another box filter suppresses one-pixel roof lines.
            bool nearNative = strip && bgr.cols > f.w && bgr.cols < f.w * 1.45;
            cv::resize(bgr, img, {f.w, f.h}, 0, 0, nearNative ? cv::INTER_CUBIC : cv::INTER_AREA);
            cv::cvtColor(img, img, cv::COLOR_BGR2RGB);
            img.convertTo(img, CV_32F, 1. / 255);
        }
        return img;
    };
    V bg(.07, .075, .08);
    vector<V> base;
    for (auto &p : s.points)
        base.push_back(p.radius);
    auto file = resumeFile(s, job, baseSteps, pixels);
    if (!file.isEmpty()) {
        if (autoStrip)
            file.insert(file.size() - 4, fineSchedule ? "-detail" : "-tail");
        if (job.cfg["quickPolish"].toBool())
            file.insert(file.size() - 4, "-quick");
    }
    size_t initialCount = s.points.size();
    double initial = 0;
    int completed = resume(file, s, base, steps, initial);
    const int choice = job.cfg["backend"].toInt();
    auto compute = std::make_unique<Compute>(s, choice, &base);
    auto measure = [&]() {
        double mse = 0;
        int n = std::min(count, 8);
        for (int k = 0; k < n; ++k) {
            int i = k * count / n;
            auto img = photo(i);
            mse += cv::norm(compute->image(s, frames[i], job.workers(), bg), img, cv::NORM_L2SQR) /
                   (3 * img.total());
            if (count > 100)
                data[i].release();
        }
        return -10 * std::log10(std::max(1e-12, mse / n));
    };
    if (!completed)
        initial = measure();
    s.stats["高斯颜色"] = strip ? "SH1 · 航带视差" : "SH1";
    s.stats["训练长边上限 (px)"] = pixels;
    s.stats["初始 PSNR (dB)"] = initial;
    s.stats["续算起始步"] = completed;
    if (!compute->fallback.isEmpty())
        s.stats["回退原因"] = compute->fallback;
    job.progress(58, compute->label + QString(" · 从第 %1 步开始").arg(completed));
    if (completed == splitAt && steps >= 24 && s.points.size() == initialCount &&
        job.cfg["adaptive"].toBool(job.quality() > 0)) {
        refineDensity(s, job, frames, *compute, bg, photo, base, 58 + 31 * completed / steps);
        compute.reset();
        compute = std::make_unique<Compute>(s, choice, &base);
    }
    int stride = strip ? std::max(1, int(count * .382)) : 1;
    while (std::gcd(stride, count) != 1)
        ++stride;
    int warmup =
        strip && steps >= 6 * count ? ((fineSchedule ? baseSteps : steps) / count / 4) * count : 0;
    vector<cv::Mat> coarse(count), detail(count);
    auto fineTarget = [&](int i) {
        if (detail[i].empty()) {
            auto target = photo(i);
            cv::Mat smooth;
            cv::GaussianBlur(target, smooth, {3, 3}, .85);
            const double gain = fineSchedule ? .37 : .29;
            cv::addWeighted(target, 1. + gain, smooth, -gain, 0, detail[i]);
            cv::max(detail[i], 0., detail[i]);
            cv::min(detail[i], 1., detail[i]);
            data[i].release();
        }
        return detail[i];
    };
    s.stats["航带粗尺度预训练步数"] = warmup;
    if (fineSchedule)
        s.stats["航带精调增加步数"] = steps - baseSteps;
    else if (autoStrip)
        s.stats["航带精调缩减步数"] = baseSteps - steps;
    int synced = completed;
    QElapsedTimer timer;
    timer.start();
    // A forced CUDA run cannot fall back to a stale CPU copy. Read back
    // the geometry only once after colour fitting on this path.
    const bool finalReadback = strip && choice > 1 && compute->gpu() && steps >= 6 * count;
    while (completed < steps) {
        if (job.stop && job.stop->load()) {
            compute->sync(s);
            checkpoint(file, completed, initial, s, base);
            if (!file.isEmpty() && completed && job.notify)
                job.notify(58 + 31 * completed / steps,
                           QString("已保存第 %1 步训练断点").arg(completed));
            throw std::runtime_error("已停止");
        }
        int it = completed;
        if (it % std::max(1, steps / 150) == 0 && job.notify)
            job.notify(58 + 31 * it / steps,
                       compute->label + QString("  高斯优化 %1 / %2").arg(it + 1).arg(steps));
        int i = (it % count * stride + it / count) % count;
        if (!strip)
            i = it % count;
        auto target = strip && !detail[i].empty() ? detail[i] : photo(i);
        Frame training = frames[i];
        if (it < warmup && training.w > 2 && training.h > 2) {
            training = training.scaled(.625);
            if (coarse[i].empty())
                cv::resize(target, coarse[i], {training.w, training.h}, 0, 0, cv::INTER_AREA);
            target = coarse[i];
        } else if (strip) {
            if (it == warmup) {
                for (auto &v : coarse)
                    v.release();
                // Prepare the sharp targets independently. Avoid decoding any
                // uncached images in parallel and keep memory bounded.
                if (compute->gpu() && count <= 64 && s.trainingPhotos.size() == size_t(count)) {
                    std::exception_ptr error;
#pragma omp parallel for schedule(dynamic) num_threads(std::min(job.workers(), 6))
                    for (int k = 0; k < count; k++) {
                        try {
                            fineTarget(k);
                        } catch (...) {
#pragma omp critical(mg_target_error)
                            {
                                if (!error)
                                    error = std::current_exception();
                            }
                        }
                    }
                    if (error)
                        std::rethrow_exception(error);
                }
            }
            // A mild high-frequency target is used only in the fine stage.
            // Measurement and densification always use the original image.
            target = fineTarget(i);
        }
        if (count > 100) {
            data[i].release();
            detail[i].release();
        }
        // Preserve the coarse geometry and the split point. Adjust the duration
        // of fine updates only after densification.
        double progress = double(it) / baseSteps;
        if (autoStrip && it > splitAt) {
            const double t = double(it - splitAt) / (steps - splitAt);
            progress += (1. - double(steps) / baseSteps) * (fineSchedule ? t * t : t * t * t);
            progress = std::clamp(progress, 0., 1.);
        }
        double lr = .1 + .9 * std::pow(1. - progress, .65);
        if (strip)
            lr *= (job.quality() == 2 ? (fineSchedule ? 1.27 : 1.255) : 1.13) *
                  std::min(1., .06 + 5. * (1. - progress));
        if (compute->gpu()) {
            try {
                compute->step(training, bg, target, it < warmup ? count + i : i, lr);
            } catch (const std::exception &e) {
                if (choice)
                    throw;
                compute.reset();
                compute = std::make_unique<Compute>(s, 1);
                s.stats["回退原因"] = QString::fromUtf8(e.what());
                completed = synced;
                job.progress(58 + 31 * synced / steps, "CUDA 计算失败，CPU 从最近同步点继续");
                continue;
            }
        } else {
            vector<Differential> grad(s.points.size());
            paint(s, training, job.workers(), bg, target, &grad);
            for (size_t k = 0; k < grad.size(); ++k) {
                auto &d = grad[k];
                if (d.weight < 1.e-4)
                    continue;
                auto &p = s.points[k];
                double rate = lr / (d.weight + .15);
                V ray = p.direction(training);
                if (strip)
                    ray[2] += .8;
                V dc = d.color * (rate / (1. + (strip ? 3.1 : 4.3) * ray.dot(ray)));
                p.rgb -= .74 * dc;
                for (int j = 0; j < 3; ++j) {
                    V v = V(p.slope(j, 0), p.slope(j, 1), p.slope(j, 2)) * .9995 -
                          ray * ((strip ? 4.2 : 6.1) * dc[j]);
                    v /= std::max(1., 1.24 * cv::norm(v));
                    if (strip)
                        p.rgb[j] += .8 * (v[2] - p.slope(j, 2));
                    for (int a = 0; a < 3; ++a)
                        p.slope(j, a) = float(v[a]);
                }
                for (int a = 0; a < 3; ++a) {
                    p.rgb[a] = clamp(p.rgb[a]);
                    p.radius[a] = std::clamp(
                        p.radius[a] *
                            std::exp(std::clamp(-(strip ? 1.13 : .41) * rate * d.size[a], -.08, .08)),
                        base[k][a] * .35, base[k][a] * 3.5);
                }
                p.opacity = std::clamp(p.opacity - (strip ? .84 : .61) * rate * d.alpha, .03, .995);
                V v = (strip ? -.062 : -.04) * rate * d.angle;
                v /= std::max(1., cv::norm(v) / .035);
                p.orientation = (cv::Quatd(1, v[0], v[1], v[2]) * p.orientation).normalize();
                double r = base[k][0];
                V delta = (strip ? .38 : .19) * rate * r * r * d.position;
                p.p -= delta / std::max(1., cv::norm(delta) / ((strip ? .056 : .065) * r));
            }
        }
        ++completed;
        if (job.cfg["adaptive"].toBool(job.quality() > 0) && steps >= 24 && completed == splitAt) {
            compute->sync(s);
            try {
                refineDensity(s, job, frames, *compute, bg, photo, base, 58 + 31 * completed / steps);
            } catch (...) {
                // Restart at the last completed update before refinement.
                if (job.stop && job.stop->load())
                    checkpoint(file, completed, initial, s, base);
                throw;
            }
            compute.reset();
            compute = std::make_unique<Compute>(s, choice, &base);
            synced = completed;
        }
        if (completed == steps ? !finalReadback : !file.isEmpty() && completed % 400 == 0) {
            compute->sync(s);
            synced = completed;
            if (completed < steps)
                checkpoint(file, completed, initial, s, base);
        }
    }
    if (strip && compute->gpu() && steps >= 6 * count) {
        int passes = 0;
        try {
            const bool quick = job.cfg["quickPolish"].toBool() && job.quality() == 2 && count <= 100;
            int epochs =
                count > 100 ? 1 : (job.quality() == 2 ? (quick ? 3 : (fineSchedule ? 7 : 4)) : 2);
            for (int epoch = 0; epoch < epochs; ++epoch) {
                job.progress(89, QString("多视角联合调色 %1 / %2").arg(epoch + 1).arg(epochs));
                bool supported = true;
                for (int i = 0; i < count; ++i) {
                    if (job.stop && job.stop->load())
                        throw std::runtime_error("已停止");
                    auto truth = fineTarget(i);
                    if (count > 100)
                        detail[i].release();
                    if (!compute->polish(frames[i], bg, truth, i, i == 0, i + 1 == count, quick)) {
                        supported = false;
                        break;
                    }
                }
                if (!supported)
                    break;
                ++passes;
            }
            if (passes || finalReadback)
                compute->sync(s);
            s.stats["多视角联合调色轮数"] = passes;
            if (passes)
                s.stats["联合调色基函数"] = "DC + SH1 XY";
        } catch (const std::exception &e) {
            if (choice || (job.stop && job.stop->load()))
                throw;
            s.stats["调色回退原因"] = QString::fromUtf8(e.what());
            compute = std::make_unique<Compute>(s, 1);
        }
    }
    s.stats["细分新增高斯"] = qint64(s.points.size() - initialCount);
    if (strip) {
        QPolygonF roi;
        for (auto v : job.cfg["roi"].toArray()) {
            V p = vec(v) * s.stats["手动缩放"].toDouble(1.);
            roi << QPointF(p[0], p[1]);
        }
        size_t before = s.points.size();
        s.clip(roi);
        // After the centres have converged, require closer neighbour support.
        if (job.quality() == 1)
            s.stats["高斯支撑距离"] = .935 * s.stats["高斯支撑距离"].toDouble();
        if (job.quality() == 2)
            s.stats["高斯支撑距离"] = .935 * s.stats["高斯支撑距离"].toDouble();
        if (job.quality() == 2) {
            size_t n = s.points.size();
            pruneDetached(s, true);
            if (s.points.size() != n)
                pruneDetached(s);
            s.stats["训练后离群点移除"] = qint64(n - s.points.size());
        } else
            pruneDetached(s);
        if (s.points.size() != before && compute->gpu()) {
            compute.reset();
            compute = std::make_unique<Compute>(s, choice);
        }
    }
    s.stats["训练后端"] = compute->label;
    s.stats["优化耗时 (ms)"] = timer.nsecsElapsed() / 1e6;
    s.stats["训练迭代"] = steps;
    s.stats["训练 PSNR (dB)"] = measure();
    if (!file.isEmpty())
        QFile::remove(file);
}
} // namespace mg
