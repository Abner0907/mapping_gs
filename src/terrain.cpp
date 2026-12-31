#include "core.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/flann.hpp>
#include <set>
#include <QTextStream>
#include <QElapsedTimer>
#include <QSaveFile>
#include <array>
#include <numeric>

namespace mg {
// Estimate radiometric gain only where distinct LAS point sources sample
// the same 3-D cell. Ignore shadows and saturated returns. No height changes.
static void balanceStrips(Scene &s) {
    struct Sample {
        std::array<int, 3> cell;
        quint16 id;
        float logY;
    };
    vector<Sample> samples;
    auto [lo, hi] = s.bounds();
    require(cv::norm(hi - lo) < 1.e8, "点云范围异常");
    for (auto &p : s.points) {
        double y = p.rgb.dot(V(.2126, .7152, .0722));
        if (y <= .04 || y >= .94)
            continue;
        auto v = (p.p - lo) / .5;
        samples.push_back({{int(v[0]), int(v[1]), int(v[2])}, p.sourceId, float(std::log(y))});
    }
    std::sort(samples.begin(), samples.end(), [](const auto &a, const auto &b) {
        return std::tie(a.cell, a.id) < std::tie(b.cell, b.id);
    });
    // Pairwise log gains allow a middle strip to tie together two
    // non-overlapping strips. Hold back every fifth spatial cell.
    struct Edge {
        vector<double> fit, check;
    };
    std::map<std::pair<quint16, quint16>, Edge> differences;
    vector<std::pair<quint16, double>> means;
    for (size_t i = 0; i < samples.size();) {
        auto cell = samples[i].cell;
        means.clear();
        while (i < samples.size() && samples[i].cell == cell) {
            auto id = samples[i].id;
            double sum = 0;
            int n = 0;
            while (i < samples.size() && samples[i].cell == cell && samples[i].id == id) {
                sum += samples[i++].logY;
                ++n;
            }
            means.emplace_back(id, sum / n);
        }
        bool hold = (cell[0] + 3LL * cell[1] + 7LL * cell[2]) % 5 == 0;
        for (size_t k = 1; k < means.size(); ++k) {
            auto [a, x] = means[k - 1];
            auto [b, y] = means[k];
            auto &e = differences[{a, b}];
            (hold ? e.check : e.fit).push_back(y - x);
        }
    }
    auto median = [](vector<double> &v) {
        auto mid = v.begin() + v.size() / 2;
        std::nth_element(v.begin(), mid, v.end());
        return *mid;
    };
    struct Link {
        quint16 id;
        double diff, weight;
    };
    std::map<quint16, vector<Link>> graph;
    int accepted = 0;
    for (auto &[pair, e] : differences) {
        if (e.fit.size() < 10 || e.check.size() < 3 || e.fit.size() + e.check.size() < 16)
            continue;
        double ratio = median(e.fit);
        vector<double> before, after;
        for (auto v : e.check) {
            before.push_back(std::abs(v));
            after.push_back(std::abs(v - ratio));
        }
        if (std::abs(ratio) > .6 || median(after) > .9 * median(before) + .005)
            continue;
        double w = std::sqrt(double(std::min<size_t>(e.fit.size(), 4096)));
        auto [a, b] = pair;
        graph[a].push_back({b, ratio, w});
        graph[b].push_back({a, -ratio, w});
        ++accepted;
    }
    std::map<quint16, double> logs, gains;
    for (auto &[id, neighbors] : graph)
        logs[id] = 0;
    for (int step = 0; step < 60; ++step) {
        auto next = logs;
        double peak = 0;
        for (auto &[id, neighbors] : graph) {
            double total = 0, sum = 0;
            for (auto &edge : neighbors) {
                double d = logs[edge.id] + edge.diff - logs[id];
                double w = edge.weight / std::max(.04, std::abs(d));
                sum += d * w;
                total += w;
            }
            next[id] += .5 * sum / total;
            peak = std::max(peak, std::abs(next[id] - logs[id]));
        }
        logs.swap(next);
        if (peak < 1.e-6)
            break;
    }
    std::set<quint16> visited;
    Json report;
    for (auto &[id, neighbors] : graph) {
        if (!visited.insert(id).second)
            continue;
        vector<quint16> group{id};
        double mean = 0;
        for (size_t k = 0; k < group.size(); ++k) {
            mean += logs[group[k]];
            for (auto &e : graph[group[k]])
                if (visited.insert(e.id).second)
                    group.push_back(e.id);
        }
        mean /= group.size();
        for (auto strip : group) {
            gains[strip] = std::clamp(std::exp(logs[strip] - mean), .8, 1.25);
            report[QString::number(strip)] = gains[strip];
        }
    }
    s.stats["光照均衡通过复核的航带对"] = accepted;
    s.stats["光照均衡增益"] = report;
    if (gains.size() < 2) {
        s.stats["航带光照均衡"] = "未应用，需至少 16 个重叠体素且独立区域亮度复核通过";
        return;
    }
    for (auto &p : s.points) {
        auto it = gains.find(p.sourceId);
        if (it != gains.end())
            for (double &c : p.rgb.val)
                c = clamp(c * it->second);
    }
    s.stats["光照均衡来源数"] = int(gains.size());
}
void mergeClouds(Scene &s, QStringList files, const Job &j, bool fusion) {
    if (fusion)
        require(!s.cameras.empty() && s.unit == "m", "融合需要已通过 POS 或控制点定向至米制坐标的空三");
    int count = 0;
    bool crop = !fusion && j.cfg["timeCrop"].toBool(),
         balance = !fusion && j.cfg["balanceStrips"].toBool();
    double from = j.cfg["timeFrom"].toDouble(), to = j.cfg["timeTo"].toDouble();
    require(!crop || to > from, "航段结束时间必须大于开始时间");
    qint64 outside = 0;
    std::optional<bool> adjusted;
    for (auto &name : files) {
        j.progress(fusion ? 55 : 30, QString("读取点云 %1 / %2").arg(++count).arg(files.size()));
        auto cloud = readCloud(name);
        if (balance)
            require(cloud.stats["LAS 原始颜色"].toBool(), "光照均衡需要带 RGB 的已解算 LAS / LAZ");
        if (!fusion && cloud.stats.contains("LAS 调整标准时间")) {
            bool timeScale = cloud.stats["LAS 调整标准时间"].toBool();
            require(!adjusted || *adjusted == timeScale, "LAS 的 GPS 周秒和调整标准时间不能混用");
            adjusted = timeScale;
        }
        if (crop) {
            require(cloud.stats.contains("LAS 调整标准时间") &&
                        std::any_of(
                            cloud.points.begin(), cloud.points.end(),
                            [](auto &p) { return std::isfinite(p.gpsSeconds) && p.gpsSeconds != 0.; }),
                    "航线裁切需要有效的 LAS / LAZ 点时间 " + name);
            auto before = cloud.points.size();
            cloud.points.erase(std::remove_if(cloud.points.begin(), cloud.points.end(),
                                              [&](auto &p) {
                                                  return !std::isfinite(p.gpsSeconds) ||
                                                         p.gpsSeconds < from || p.gpsSeconds > to;
                                              }),
                               cloud.points.end());
            outside += qint64(before - cloud.points.size());
            if (cloud.points.empty())
                continue;
        }
        if (fusion)
            require(QStringList{"las", "laz"}.contains(QFileInfo(name).suffix().toLower()),
                    "融合请使用已配准的 LAS");
        if (j.cfg["epsg"].toInt() > 0)
            require(!cloud.epsg || cloud.epsg == j.cfg["epsg"].toInt(),
                    "源 LAS 与指定 EPSG 不符，请先重投影");
        if (s.points.empty() && !fusion) {
            s = std::move(cloud);
            continue;
        }
        require(!s.epsg || !cloud.epsg || cloud.epsg == s.epsg, "点云坐标系不一致，请先重投影");
        require(s.stats.value("输出垂直 EPSG").toInt() == cloud.stats.value("输出垂直 EPSG").toInt(),
                "垂直基准不同或未标注，请先统一坐标系");
        require(s.splat == cloud.splat, "不能直接合并高斯和普通点云");
        require(s.points.size() + cloud.points.size() <= 5000000, "合并超过 500 万点，请先分块");
        size_t begin = s.points.size();
        for (auto p : cloud.points) {
            p.p += cloud.origin - s.origin;
            s.points.push_back(p);
        }
        if (!s.epsg)
            s.epsg = cloud.epsg;
        if (!fusion)
            continue;
        // Average the projections of visible points. The depth buffer includes
        // the photogrammetric cloud, so roof points can hide points below them.
        // Prefer near-centre observations, using the camera distance to
        // compare ground sampling. Downweight inconsistent colours.
        vector<float> views(cloud.points.size(), 0);
        vector<float> best(cloud.points.size(), 0);
        for (auto &f : s.cameras) {
            j.progress(56, "融合 LAS 影像投影 · " + QFileInfo(f.file).fileName());
            auto image = f.rectify(photoBgr(f.file, std::max(f.w, f.h)));
            require(!image.empty(), "无法读取融合照片");
            cv::resize(image, image, {f.w, f.h}, 0, 0, cv::INTER_AREA);
            cv::Mat1f z(f.h, f.w, 1e30f);
            for (auto &p : s.points) {
                auto q = f.project(p.p);
                if (q[2] <= 0 || q[0] < 0 || q[1] < 0 || q[0] >= f.w || q[1] >= f.h)
                    continue;
                auto &depth = z(int(q[1]), int(q[0]));
                depth = std::min(depth, float(q[2]));
            }
            for (size_t k = begin; k < s.points.size(); ++k) {
                auto &p = s.points[k];
                auto q = f.project(p.p);
                if (q[2] <= 0 || q[0] < 0 || q[1] < 0 || q[0] >= f.w || q[1] >= f.h)
                    continue;
                int x = int(q[0]), y = int(q[1]);
                if (q[2] > z(y, x) + std::max(.05, q[2] / f.focal))
                    continue;
                auto rgb = image.at<cv::Vec3b>(y, x);
                V c = V(rgb[2], rgb[1], rgb[0]) / 255.;
                double r2 = std::pow((q[0] - f.cx) / f.w, 2) + std::pow((q[1] - f.cy) / f.h, 2);
                float weight = std::pow(f.focal / q[2], 2) / (1. + 8. * r2);
                auto &total = views[k - begin], &peak = best[k - begin];
                if (total > 0 && weight < peak && cv::norm(c - p.rgb) > .28)
                    weight *= .2f;
                peak = std::max(peak, weight);
                total += weight;
                p.rgb += (c - p.rgb) * (weight / total);
            }
        }
        s.stats["融合可见多视角点"] =
            s.stats["融合可见多视角点"].toInt() +
            int(std::inner_product(views.begin(), views.end(), best.begin(), 0, std::plus<int>(),
                                   [](float a, float b) { return a > b; }));
        size_t dst = begin;
        for (size_t k = begin; k < s.points.size(); ++k)
            if (views[k - begin])
                s.points[dst++] = s.points[k];
        require(dst > begin, "LAS 在空三视野内没有可用点，请核对坐标系、高程基准和覆盖范围");
        s.points.resize(dst);
        s.stats["融合 LAS 点数"] = s.stats["融合 LAS 点数"].toInt() + int(dst - begin);
    }
    if (crop) {
        require(!s.points.empty(), "指定时间范围内没有点，请按源 LAS 时间填写");
        s.stats["航段裁切移除"] = outside;
        s.stats["保留航段 (s)"] = QString::number(from, 'f', 3) + " — " + QString::number(to, 'f', 3);
    }
    if (balance)
        balanceStrips(s);
    s.stats["输入点云文件"] = count;
}

void flatten(Scene &s, const Job &j, double scale) {
    auto water = j.cfg["water"].toArray();
    if (water.size() < 3)
        return;
    QPolygonF poly;
    vector<double> heights;
    for (auto v : water) {
        auto p = vec(v) * scale;
        poly << QPointF(p[0], p[1]);
        heights.push_back(p[2]);
    }
    auto m = heights.begin() + heights.size() / 2;
    std::nth_element(heights.begin(), m, heights.end());
    int changed = 0;
    for (auto &p : s.points)
        if (poly.containsPoint(QPointF(p.p[0], p.p[1]), Qt::OddEvenFill)) {
            p.p[2] = *m;
            ++changed;
        }
    s.stats["水面平整点数"] = changed;
    s.stats["水面高程"] = *m + s.origin[2];
}

static void classify(Scene &s, const Job &j) {
    auto [lo, hi] = s.bounds();
    double cell = j.cfg["groundCell"].toDouble();
    if (cell <= 0)
        cell = std::max(1e-6, std::max(hi[0] - lo[0], hi[1] - lo[1]) /
                                  std::clamp(std::sqrt(s.points.size()) * .45, 4., 1500.));
    require(std::max(hi[0] - lo[0], hi[1] - lo[1]) / cell < 4096, "地面分类网格过细，请增大网格边长");
    int w = 1 + int((hi[0] - lo[0]) / cell), h = 1 + int((hi[1] - lo[1]) / cell);
    cv::Mat1f grid(h, w, 1e30f);
    auto index = [&](V p) { return cv::Point(int((p[0] - lo[0]) / cell), int((p[1] - lo[1]) / cell)); };
    for (auto &p : s.points) {
        auto &z = grid(index(p.p));
        z = std::min(z, float(p.p[2]));
    }
    const bool aerial = j.cfg["type"].toInt() == 0 && s.stats.value("航测支撑高度").toDouble() > 0;
    // A lone stereo mismatch must not seed an opening over an entire block.
    // Check cell minima against a local lower quartile without filling gaps.
    if (aerial) {
        cv::Mat1f seeds = grid.clone();
        double tolerance = std::max(.8 * cell, .025 * s.stats.value("航测支撑高度").toDouble());
        int removed = 0;
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                if (grid(y, x) > 1.e29)
                    continue;
                float window[49];
                int n = 0;
                for (int v = std::max(0, y - 3); v <= std::min(h - 1, y + 3); v++)
                    for (int u = std::max(0, x - 3); u <= std::min(w - 1, x + 3); u++)
                        if (grid(v, u) < 1.e29)
                            window[n++] = grid(v, u);
                // Require nearby height support before a stereo sample can
                // anchor a TIN. An isolated high point is not a hilltop.
                int support = 0;
                for (int i = 0; i < n; i++)
                    support += std::abs(window[i] - grid(y, x)) <= tolerance;
                std::nth_element(window, window + n / 4, window + n);
                if (support < 4 || grid(y, x) + tolerance < window[n / 4]) {
                    seeds(y, x) = 1e30f;
                    ++removed;
                }
            }
        s.stats["地面异常种子剔除"] = removed;
        grid = seeds;
    }
    // Opening on cell minima. Missing samples cannot act as terrain seeds.
    int r = std::clamp(j.cfg["groundRadius"].toInt(3), 1, 40);
    auto kernel = cv::getStructuringElement(cv::MORPH_RECT, {2 * r + 1, 2 * r + 1});
    cv::Mat1f surface;
    cv::erode(grid, surface, kernel);
    surface.setTo(-1e30f, surface > 1e29f);
    cv::dilate(surface, surface, kernel);
    double tolerance = std::max(.0001, j.cfg["groundTolerance"].toDouble(.3));
    int ground = 0;
    for (auto &p : s.points) {
        double dz = p.p[2] - surface(index(p.p));
        p.classification = dz <= tolerance && (!aerial || dz >= -tolerance) ? 2 : 1;
        ground += p.classification == 2;
    }
    s.stats["地面点数"] = ground;
    s.stats["分类网格边长"] = cell;
}

void adjustLaser(Scene &s, const Job &j, QString folder) {
    auto rows = j.cfg["laserControl"].toArray();
    if (rows.empty())
        return;
    vector<V> source, target;
    for (auto row : rows) {
        auto o = row.toObject();
        require(o["observed"].toArray().size() == 3 && o["known"].toArray().size() == 3,
                "无效的点云控制点");
        if (o["check"].toBool())
            continue;
        source.push_back(vec(o["observed"]) - s.origin);
        target.push_back(vec(o["known"]));
    }
    bool refine = j.cfg["laserFit"].toBool();
    Similarity t;
    t.translation = s.origin;
    if (refine) {
        require(source.size() >= 3, "点云配准至少需要三个控制点");
        t = fit(source, target);
        s.stats["点云配准比例"] = t.scale;
        Array rows;
        for (int i = 0; i < 3; ++i)
            rows.append(Array{t.rotation(i, 0), t.rotation(i, 1), t.rotation(i, 2)});
        save(path(folder, "laser-registration.json"),
             {{"sourceOrigin", arr(s.origin)},
              {"rotation", rows},
              {"scale", t.scale},
              {"translation", arr(t.translation)},
              {"controlRmsM", t.rms},
              {"formula", "target = scale * rotation * (source - sourceOrigin) + translation"}});
    }
    QSaveFile file(path(folder, "laser-control.csv"));
    require(file.open(QFile::WriteOnly), "无法写入点云检核");
    QTextStream out(&file);
    out.setRealNumberPrecision(14);
    out << "id,role,dx,dy,dz,residual_m\n";
    double sum[2] = {};
    int count[2] = {};
    int index = 0;
    for (auto row : rows) {
        auto o = row.toObject();
        int k = o["check"].toBool();
        auto d = t(vec(o["observed"]) - s.origin) - vec(o["known"]);
        sum[k] += d.dot(d);
        ++count[k];
        out << ++index << "," << (k ? "check" : "control") << "," << d[0] << "," << d[1] << "," << d[2]
            << "," << cv::norm(d) << "\n";
    }
    out.flush();
    require(out.status() == QTextStream::Ok && file.commit(), "点云检核写入失败");
    if (count[0])
        s.stats["控制点 RMS (m)"] = std::sqrt(sum[0] / count[0]);
    if (count[1])
        s.stats["检查点 RMS (m)"] = std::sqrt(sum[1] / count[1]);
    if (refine) {
        s.origin = t.translation;
        for (double &x : s.origin.val)
            x = std::floor(x);
        t.translation -= s.origin;
        transform(s, t);
        s.unit = "m";
    }
}

// Form strands from local 3-D tangents. A narrow neighbourhood on both sides
// keeps parallel conductors separate. Accept a strand only after checking
// span, planarity, data gaps and the residual from a vertical parabola.
static void conductors(Scene &s, const Scene &candidates, const vector<V> &axes, const Job &j,
                       const QString &folder) {
    const int n = int(axes.size());
    if (n < 18)
        return;
    const auto &pts = candidates.points;
    auto span = std::max(2., j.cfg["wireSpan"].toDouble(8));
    cv::Mat1f xyz(n, 3);
    for (int i = 0; i < n; ++i)
        for (int k = 0; k < 3; ++k)
            xyz(i, k) = pts[i].p[k];
    cv::flann::Index tree(xyz, cv::flann::KDTreeIndexParams(2));
    vector<int> parents(n);
    for (int i = 0; i < n; ++i)
        parents[i] = i;
    auto root = [&](int i) {
        while (parents[i] != i) {
            parents[i] = parents[parents[i]];
            i = parents[i];
        }
        return i;
    };
    for (int i = 0; i < n; i += 4096) {
        j.progress(56, QString("连接架空导线 %1 / %2").arg(i).arg(n));
        auto batch = xyz.rowRange(i, std::min(n, i + 4096));
        cv::Mat neighbors, dists;
        tree.knnSearch(batch, neighbors, dists, 14, cv::flann::SearchParams(40));
        for (int k = 0; k < batch.rows; ++k)
            for (int m = 1; m < 14; ++m) {
                int a = i + k, b = neighbors.at<int>(k, m);
                auto delta = pts[a].p - pts[b].p;
                double length = cv::norm(delta);
                if (length > 1.8 || std::abs(axes[a].dot(axes[b])) < .97 ||
                    cv::norm(delta.cross(axes[a])) > .09 + .04 * length ||
                    cv::norm(delta.cross(axes[b])) > .09 + .04 * length)
                    continue;
                int u = root(a), v = root(b);
                if (u != v)
                    parents[std::max(u, v)] = std::min(u, v);
            }
    }
    std::map<int, vector<int>> groups;
    for (int i = 0; i < n; ++i)
        groups[root(i)].push_back(i);
    Scene wires;
    wires.origin = s.origin;
    wires.epsg = s.epsg;
    wires.unit = "m";
    Array spans;
    for (auto &[id, g] : groups) {
        if (g.size() < 18)
            continue;
        V c{};
        for (int i : g)
            c += pts[i].p;
        c /= double(g.size());
        double xy = 0, diff = 0;
        for (int i : g) {
            auto p = pts[i].p - c;
            xy += p[0] * p[1];
            diff += p[0] * p[0] - p[1] * p[1];
        }
        double a = .5 * std::atan2(2 * xy, diff);
        V axis(std::cos(a), std::sin(a), 0), side(-axis[1], axis[0], 0);
        double start = 0, end = 0, across = 0;
        M gram = M::zeros();
        V rhs{};
        vector<double> lengths;
        for (int i : g) {
            auto p = pts[i].p - c;
            double t = p.dot(axis);
            start = std::min(start, t);
            end = std::max(end, t);
            lengths.push_back(t);
            across += std::pow(p.dot(side), 2);
            V row(t * t, t, 1.);
            gram += row * row.t();
            rhs += row * p[2];
        }
        double distance = end - start;
        if (distance < span || std::sqrt(across / g.size()) > .11)
            continue;
        std::sort(lengths.begin(), lengths.end());
        double gap = 0;
        for (size_t k = 1; k < lengths.size(); ++k)
            gap = std::max(gap, lengths[k] - lengths[k - 1]);
        if (gap > 1.8)
            continue;
        V curve;
        if (!cv::solve(gram, rhs, curve, cv::DECOMP_CHOLESKY))
            continue;
        double sag = curve[0] * distance * distance / 4.;
        if (sag < .025 || sag > .18 * distance)
            continue;
        double residual = 0;
        for (int i : g) {
            auto p = pts[i].p - c;
            double t = p.dot(axis);
            residual += std::pow(p[2] - curve.dot(V(t * t, t, 1)), 2);
        }
        residual = std::sqrt(residual / g.size());
        if (residual > .12 || sag < residual * 1.5)
            continue;
        for (int i : g) {
            auto p = pts[i];
            p.classification = 14;
            wires.points.push_back(p);
        }
        spans.append(Json{{"start_m", start},
                          {"end_m", end},
                          {"span_m", distance},
                          {"sag_m", sag},
                          {"rms_m", residual},
                          {"points", int(g.size())},
                          {"center", arr(c + s.origin)},
                          {"direction", arr(axis)},
                          {"z_relative_abc", arr(curve)}});
    }
    s.stats["导线拟合段"] = spans.size();
    s.stats["提取导线点"] = int(wires.points.size());
    if (wires.points.empty())
        return;
    writePly(path(folder, "conductors.ply"), wires, false);
    writeLas(path(folder, "conductors.las"), wires, true);
    save(path(folder, "conductors.json"), {{"epsg", s.epsg}, {"spans", spans}});
}

// A geometric candidate filter, not a conductor classifier. Reject flat sheets
// and vertical edges, and require lower measurements in neighbouring cells.
void lineCandidates(Scene &s, const Job &j, QString folder) {
    if (!j.cfg["wire"].toBool())
        return;
    require(s.unit == "m" && s.points.size() >= 18, "线状点筛选需要米制模型且至少有 18 个点");
    double height = std::max(.1, j.cfg["lineHeight"].toDouble(3));
    auto [lo, hi] = s.bounds();
    double cell = std::max(4., std::max(hi[0] - lo[0], hi[1] - lo[1]) / 1600.);
    cv::Mat1f floor(int((hi[1] - lo[1]) / cell) + 1, int((hi[0] - lo[0]) / cell) + 1, 1.e30f);
    auto pos = [&](V p) { return cv::Point(int((p[0] - lo[0]) / cell), int((p[1] - lo[1]) / cell)); };
    cv::Mat1f xyz(int(s.points.size()), 3);
    for (int i = 0; i < xyz.rows; i++) {
        auto p = s.points[i].p;
        auto &base = floor(pos(p));
        base = std::min(base, float(p[2]));
        for (int k = 0; k < 3; k++)
            xyz(i, k) = p[k];
    }
    cv::erode(floor, floor, cv::Mat(), cv::Point(-1, -1), 2);
    cv::flann::Index tree(xyz, cv::flann::KDTreeIndexParams(2));
    Scene candidates;
    vector<V> axes;
    candidates.origin = s.origin;
    candidates.unit = s.unit;
    candidates.epsg = s.epsg;
    for (int i = 0; i < xyz.rows; i += 4096) {
        j.progress(56, QString("筛选架空线候选点 %1 / %2").arg(i).arg(xyz.rows));
        auto batch = xyz.rowRange(i, std::min(i + 4096, xyz.rows));
        cv::Mat idx, dist;
        tree.knnSearch(batch, idx, dist, 16, cv::flann::SearchParams(48));
        for (int k = 0; k < batch.rows; k++) {
            auto &p = s.points[i + k];
            if (p.p[2] < floor(pos(p.p)) + height)
                continue;
            V avg{};
            M cov = M::zeros();
            for (int a = 0; a < 16; a++) {
                auto v = s.points[idx.at<int>(k, a)].p - p.p;
                avg += v;
                cov += v * v.t();
            }
            avg /= 16.;
            cov = cov / 16. - avg * avg.t();
            V eigen;
            M basis;
            if (!cv::eigen(cov, eigen, basis) || eigen[0] < 1.e-6 || eigen[1] > .055 * eigen[0] ||
                std::abs(basis(0, 2)) > .55)
                continue;
            candidates.points.push_back(p);
            axes.push_back(V(basis(0, 0), basis(0, 1), basis(0, 2)));
        }
    }
    s.stats["架空线候选点"] = int(candidates.points.size());
    if (!candidates.points.empty()) {
        writePly(path(folder, "line-candidates.ply"), candidates, false);
        writeLas(path(folder, "line-candidates.las"), candidates, true);
        conductors(s, candidates, axes, j, folder);
    }
}

void prepareCloud(Scene &s, const Job &j) {
    QElapsedTimer timer;
    timer.start();
    size_t original = s.points.size();
    const bool station = j.cfg["type"].toInt() == 1 && j.cfg["cloudScene"].toInt() == 1;
    if (j.cfg["type"].toInt() == 1)
        s.stats["点云处理场景"] = station ? "变电站" : "点云处理";
    double step = j.cfg["spacing"].toDouble();
    int percent = std::clamp(j.cfg["density"].toInt(100), 1, 100);
    if (step > 0) {
        std::set<std::array<double, 3>> taken;
        auto keep = [&](auto &p) {
            auto a = p.p / step;
            return !taken.insert({std::floor(a[0]), std::floor(a[1]), std::floor(a[2])}).second;
        };
        s.points.erase(std::remove_if(s.points.begin(), s.points.end(), keep), s.points.end());
    } else if (percent < 100) {
        size_t n = std::max<size_t>(1, original * percent / 100);
        for (size_t k = 0; k < n; ++k)
            s.points[k] = s.points[k * original / n];
        s.points.resize(n);
    }
    const bool lidar = j.cfg["type"].toInt() == 1;
    if (lidar)
        s.stats["点云采样 (s)"] = timer.nsecsElapsed() * 1e-9;
    timer.restart();
    auto strength = clamp(j.cfg["smoothing"].toDouble() / 100.);
    if (j.cfg.contains("precision") && !j.cfg["precision"].toBool())
        strength = 0;
    if (j.cfg["precision"].toBool() && strength == 0)
        strength = .45;
    if ((j.cfg["denoise"].toBool() || strength > 0) && s.points.size() >= 10) {
        cv::Mat1f xyz(int(s.points.size()), 3);
        for (int i = 0; i < xyz.rows; ++i)
            for (int k = 0; k < 3; ++k)
                xyz(i, k) = s.points[i].p[k];
        cv::flann::Index tree(xyz, cv::flann::KDTreeIndexParams(2));
        vector<double> scores(xyz.rows);
        vector<double> second(station ? xyz.rows : 0);
        for (int i = 0; i < xyz.rows; i += 8192) {
            cv::Mat idx, dist;
            auto batch = xyz.rowRange(i, std::min(xyz.rows, i + 8192));
            tree.knnSearch(batch, idx, dist, 9, cv::flann::SearchParams(48));
            for (int k = 0; k < batch.rows; ++k) {
                scores[i + k] = std::sqrt(dist.at<float>(k, 8));
                if (station)
                    second[i + k] = std::sqrt(dist.at<float>(k, 2));
                if (strength <= 0)
                    continue;
                M cov = M::zeros();
                V mean{}, p = s.points[i + k].p;
                for (int n = 0; n < 9; n++) {
                    int row = idx.at<int>(k, n);
                    V delta = V(xyz(row, 0), xyz(row, 1), xyz(row, 2)) - p;
                    mean += delta;
                    cov += delta * delta.t();
                }
                mean /= 9.;
                cov = cov / 9. - mean * mean.t();
                M basis;
                V eigen;
                if (!cv::eigen(cov, eigen, basis) || eigen[1] <= 1e-15 || eigen[2] > .15 * eigen[1])
                    continue;
                // In a substation, conductors and the intersections of two
                // planes must not be drawn towards a fitted local surface.
                if (station && (eigen[1] < eigen[0] * .18 || eigen[2] > .04 * eigen[1]))
                    continue;
                V normal(basis(2, 0), basis(2, 1), basis(2, 2));
                double shift = mean.dot(normal);
                if (std::abs(shift) < scores[i + k] * (station ? .12 : .3))
                    s.points[i + k].p += normal * (shift * strength);
            }
        }
        auto sorted = scores;
        auto mid = sorted.begin() + sorted.size() / 2;
        std::nth_element(sorted.begin(), mid, sorted.end());
        size_t count = 0;
        if (strength > 0)
            s.stats["局部平面平滑 (%)"] = 100 * strength;
        if (j.cfg["denoise"].toBool() && *mid > 0) {
            for (size_t i = 0; i < s.points.size(); ++i)
                if (scores[i] <= *mid * 4 || (station && second[i] <= *mid * 1.5))
                    s.points[count++] = s.points[i];
            s.points.resize(count);
        }
    }
    s.stats["采样及去噪移除"] = qint64(original - s.points.size());
    if (lidar && (j.cfg["denoise"].toBool() || strength > 0))
        s.stats["点云平滑与去噪 (s)"] = timer.nsecsElapsed() * 1e-9;
    if (j.cfg["ground"].toBool() || j.cfg["dem"].toBool()) {
        timer.restart();
        classify(s, j);
        if (lidar)
            s.stats["地面点分类 (s)"] = timer.nsecsElapsed() * 1e-9;
    }
}
} // namespace mg
