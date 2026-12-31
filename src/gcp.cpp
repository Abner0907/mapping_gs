#include "gcp.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace mg {
Json GroundPoint::json() const {
    Json record{{"name", name},           {"xyz", arr(xyz)}, {"check", check}, {"uv", uv},
                {"automatic", automatic}, {"sigmaXY", xy},   {"sigmaZ", z}};
    if (wgs)
        record["wgs"] = arr(*wgs);
    return record;
}
GroundPoint GroundPoint::read(Json record) {
    GroundPoint p;
    p.name = record["name"].toString();
    p.xyz = vec(record["xyz"]);
    p.check = record["check"].toBool();
    p.xy = record["sigmaXY"].toDouble(.005);
    p.z = record["sigmaZ"].toDouble(.005);
    p.uv = record["uv"].toObject();
    p.automatic = record["automatic"].toObject();
    if (record["wgs"].toArray().size() == 3)
        p.wgs = vec(record["wgs"]);
    return p;
}

void removeGroundPhotos(Json &config, int originalCount, const QSet<int> &removed) {
    auto active = config["gcp"].toArray();
    auto draft = config["controlDraft"].toObject();
    if (active.empty() && draft.empty())
        return;
    QList<int> ids;
    int next = 0;
    for (int i = 0; i < originalCount; ++i)
        ids.append(removed.contains(i) ? -1 : next++);
    auto remap = [&](Array points) {
        for (int i = 0; i < points.size(); ++i) {
            Json point = points.at(i).toObject();
            for (auto key : {"uv", "automatic"}) {
                auto observations = point.value(key).toObject();
                if (observations.empty())
                    continue;
                Json saved;
                for (auto it = observations.constBegin(); it != observations.constEnd(); ++it) {
                    bool ok = false;
                    int id = ids.value(it.key().toInt(&ok), -1);
                    if (ok && id >= 0)
                        saved.insert(QString::number(id), it.value());
                }
                point[key] = saved;
            }
            points[i] = point;
        }
        return points;
    };
    if (draft.empty()) {
        bool scale = config["baseline"].toDouble() > 0;
        draft[scale ? "ends" : "points"] = active;
        draft["scale"] = scale;
        draft["distance"] = config["baseline"];
    }
    draft["points"] = remap(draft["points"].toArray());
    draft["ends"] = remap(draft["ends"].toArray());
    active = remap(active);
    bool complete = true;
    for (auto p : active)
        if (p.toObject()["uv"].toObject().size() < 2)
            complete = false;
    if (complete)
        config["gcp"] = active;
    else {
        draft["pending"] = true;
        for (auto key : {"gcp", "baseline", "gcpUsePos", "applyScale"})
            config.remove(key);
    }
    config["controlDraft"] = draft;
}

GroundProjection predictGround(const GroundPoint &point, const Scene &s, const Poses &poses, int crs,
                               bool scale) {
    GroundProjection result;
    if (poses.empty())
        return result;
    std::optional<V> prior;
    if (!scale && s.unit == "m") {
        if (s.epsg == crs)
            prior = point.xyz - s.origin;
        else if (s.epsg && (crs || point.wgs)) {
            try {
                V llh = crs ? unprojectGPS(point.xyz, crs) : *point.wgs;
                prior = projectGPS(llh, s.epsg) - s.origin;
            } catch (const std::exception &) {
                // An unmappable prior cannot be used as a measurement.
            }
        }
    }
    M normal = M::zeros();
    V rhs{}, eye{}, ray{};
    int n = 0;
    for (auto it = poses.cbegin(); it != poses.cend(); ++it) {
        if (!point.uv.contains(QString::number(it.key())))
            continue;
        const Frame &f = it.value();
        QPointF uv = pinUV(point.uv, it.key());
        eye = f.eye;
        ray = cv::normalize(f.ray(f.correctedPixel({uv.x() * f.w - .5, uv.y() * f.h - .5})));
        M m = M::eye() - ray * ray.t();
        normal += m;
        rhs += m * eye;
        ++n;
    }
    V x;
    bool measured =
        n >= 2 && cv::determinant(normal) > 1.e-7 && cv::solve(normal, rhs, x, cv::DECOMP_CHOLESKY);
    if (measured) {
        if (prior && crs == s.epsg)
            result.distance = cv::norm(x - *prior);
    } else if (n == 1) {
        // Estimate depth from the nearest sparse rays. One ray alone never
        // constitutes a triangulated observation or a reported 3D residual.
        vector<std::pair<double, double>> depthSamples;
        for (auto &p : s.points) {
            V delta = p.p - eye;
            double depth = delta.dot(ray);
            if (depth > 1.e-6)
                depthSamples.emplace_back(delta.dot(delta) / (depth * depth) - 1., depth);
        }
        double depth = prior ? (*prior - eye).dot(ray) : 0.;
        if (!depthSamples.empty()) {
            auto end = depthSamples.begin() + std::min<size_t>(depthSamples.size(), 11);
            std::partial_sort(depthSamples.begin(), end, depthSamples.end());
            if (depthSamples.front().first < .001 || depth <= 0.) {
                vector<double> depths;
                for (auto it = depthSamples.begin(); it != end; ++it)
                    depths.push_back(it->second);
                std::sort(depths.begin(), depths.end());
                depth = depths[depths.size() / 2];
            }
        }
        if (depth <= 0.)
            return result;
        x = eye + ray * depth;
    } else if (prior)
        x = *prior;
    else
        return result;
    result.world = x;
    double squared = 0;
    for (auto it = poses.cbegin(); it != poses.cend(); ++it) {
        const Frame &f = it.value();
        V q = f.project(x);
        if (q[2] <= 0 || f.w <= 0 || f.h <= 0)
            continue;
        auto raw = f.rawPixel({q[0], q[1]});
        QPointF uv((raw.x + .5) / f.w, (raw.y + .5) / f.h);
        if (!std::isfinite(uv.x() + uv.y()))
            continue;
        if (uv.x() >= 0 && uv.y() >= 0 && uv.x() < 1 && uv.y() < 1)
            result.pixels[it.key()] = uv;
        if (measured && point.uv.contains(QString::number(it.key()))) {
            auto delta = pinUV(point.uv, it.key()) - uv;
            auto d = std::hypot(delta.x() * f.w, delta.y() * f.h);
            result.errors[it.key()] = d;
            squared += d * d;
        }
    }
    if (measured && result.errors.size() == n)
        result.rms = std::sqrt(squared / n);
    return result;
}

static cv::Point center(const cv::Mat &g, QPointF p) {
    return {qRound(g.cols * p.x() - .5), qRound(g.rows * p.y() - .5)};
}
cv::Mat groundPatch(const cv::Mat &g, QPointF p, int radius) {
    cv::Point c = center(g, p);
    if (c.x < radius || c.y < radius || c.x + radius >= g.cols || c.y + radius >= g.rows)
        return {};
    return g(cv::Rect(c.x - radius, c.y - radius, 2 * radius + 1, 2 * radius + 1)).clone();
}
std::optional<QPointF> matchGround(const cv::Mat &g, QPointF prediction,
                                   const vector<cv::Mat> &templates) {
    constexpr int r = 42;
    auto search = groundPatch(g, prediction, r);
    if (search.empty())
        return {};
    vector<cv::Point> votes;
    for (auto &tile : templates) {
        cv::Mat scores;
        cv::matchTemplate(search, tile, scores, cv::TM_CCOEFF_NORMED);
        double peak, other;
        cv::Point p;
        cv::minMaxLoc(scores, nullptr, &peak, nullptr, &p);
        if (peak < (templates.size() == 1 ? .88 : .79))
            continue;
        cv::circle(scores, p, 5, cv::Scalar(-1), -1);
        cv::minMaxLoc(scores, nullptr, &other);
        if (peak - other > (templates.size() == 1 ? .10 : .07))
            votes.push_back(p - cv::Point(r - tile.cols / 2, r - tile.rows / 2));
    }
    for (auto &p : votes) {
        cv::Point2d delta;
        int count = 0;
        for (auto &v : votes)
            if (cv::norm(v - p) <= 2.5) {
                delta += cv::Point2d(v);
                ++count;
            }
        if (count < (templates.size() == 1 ? 1 : 2))
            continue;
        auto c = center(g, prediction);
        return QPointF((c.x + .5 + delta.x / count) / g.cols, (c.y + .5 + delta.y / count) / g.rows);
    }
    return {};
}

// A black/white survey target has alternating quadrants with opposite
// sectors of equal tone. Test several radii and rotations at subpixel corners.
std::optional<QPointF> diagonalTarget(const cv::Mat &g, QPointF prediction, int search) {
    if (g.empty())
        return {};
    auto c = center(g, prediction);
    cv::Rect region = cv::Rect(c.x - search, c.y - search, search * 2 + 1, search * 2 + 1) &
                      cv::Rect(0, 0, g.cols, g.rows);
    if (region.width < 18 || region.height < 18)
        return {};
    vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(g(region), corners, 120, .018, 5.);
    if (corners.empty())
        return {};
    cv::cornerSubPix(g(region), corners, {4, 4}, {-1, -1},
                     {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, .02});
    double best = 0., second = 0.;
    QPointF winner;
    for (auto raw : corners) {
        auto p = raw + cv::Point2f(region.tl());
        if (p.x < 7 || p.y < 7 || p.x + 7 >= g.cols || p.y + 7 >= g.rows)
            continue;
        double confidence = 0;
        for (int i = 0; i < 12; ++i) {
            double angle = CV_PI * i / 24.;
            int rings = 0;
            double strength = 0;
            for (int r : {3, 5, 7, 10, 14, 19}) {
                if (p.x < r + 1 || p.y < r + 1 || p.x + r + 1 >= g.cols || p.y + r + 1 >= g.rows)
                    break;
                int vals[4] = {};
                for (int j = 0; j < 4; ++j)
                    for (double drift : {-.32, 0., .32}) {
                        double t = angle + j * CV_PI * .5 + drift;
                        vals[j] +=
                            g.at<uchar>(qRound(p.y + r * std::sin(t)), qRound(p.x + r * std::cos(t)));
                    }
                double contrast = std::abs(vals[0] + vals[2] - vals[1] - vals[3]) / 6.;
                double mismatch = (std::abs(vals[0] - vals[2]) + std::abs(vals[1] - vals[3])) / 6.;
                if (contrast < 65 || mismatch > contrast * .32)
                    break;
                ++rings;
                strength += contrast - mismatch;
                if (rings >= 3)
                    confidence = std::max(confidence, strength / rings * (1 + .05 * rings));
            }
        }
        double score = confidence / (1. + cv::norm(p - cv::Point2f(c)) / search);
        if (score > best) {
            second = best;
            best = score;
            winner = QPointF((p.x + .5) / g.cols, (p.y + .5) / g.rows);
        } else
            second = std::max(second, score);
    }
    if (best < 85. || second > best * .87)
        return {};
    return winner;
}
} // namespace mg
