#include "photo_stage.h"
#include <ogr_spatialref.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <set>
#include <numeric>
#include <opencv2/flann.hpp>
#include <QDebug>
#include <QDataStream>
#include <QRegularExpression>

namespace mg {
Similarity fit(const vector<V> &a, const vector<V> &b) {
    require(a.size() == b.size() && a.size() >= 3, "至少需要三个同名点");
    V u{}, v{};
    for (size_t i = 0; i < a.size(); ++i) {
        u += a[i];
        v += b[i];
    }
    u /= double(a.size());
    v /= double(a.size());
    M cross = M::zeros();
    double power = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        V d = a[i] - u;
        cross += (b[i] - v) * d.t();
        power += d.dot(d);
    }
    M left, right;
    V w;
    cv::SVD::compute(cross, w, left, right);
    require(w[0] > 1e-12 && w[1] > w[0] * .0001,
            "控制点或拍摄点近似共线，无法定向。请补充侧向航线或关闭 POS");
    double sign = cv::determinant(left * right) > 0 ? 1 : -1;
    Similarity t;
    t.rotation = left * M::diag(V(1, 1, sign)) * right;
    t.scale = (w[0] + w[1] + sign * w[2]) / power;
    t.translation = v - t.scale * (t.rotation * u);
    for (size_t i = 0; i < a.size(); ++i) {
        auto d = t(a[i]) - b[i];
        t.rms += d.dot(d);
    }
    t.rms = std::sqrt(t.rms / a.size());
    return t;
}
void transform(Scene &s, Similarity t) {
    for (auto &c : s.cameras) {
        c.eye = t(c.eye);
        c.axes = c.axes * t.rotation.t();
    }
    for (auto &p : s.points) {
        p.p = t(p.p);
        if (s.splat) {
            p.radius *= t.scale;
            p.slope = cv::Matx33f(M(p.slope) * t.rotation.t());
            p.orientation = cv::Quatd::createFromRotMat(t.rotation * p.orientation.toRotMat3x3());
        }
    }
}
// Image axes are right, down and forward. In the projected ground frame
// yaw is clockwise from grid north. OPK uses a photographic (y-up) frame.
M attitudeAxes(V degrees, int mode) {
    V rad = degrees * (CV_PI / 180.);
    if (mode == 2) {
        M rx, ry, rz;
        cv::Rodrigues(V(rad[0], 0, 0), rx);
        cv::Rodrigues(V(0, rad[1], 0), ry);
        cv::Rodrigues(V(0, 0, rad[2]), rz);
        return M::diag(V(1, -1, -1)) * (rx * ry * rz).t();
    }
    double y = rad[0], p = rad[1], r = rad[2];
    V right(std::cos(y), -std::sin(y), 0);
    V forward(std::sin(y) * std::cos(p), std::cos(y) * std::cos(p), std::sin(p));
    V down = forward.cross(right);
    V a = right * std::cos(r) + down * std::sin(r), b = down * std::cos(r) - right * std::sin(r);
    return M(a[0], a[1], a[2], b[0], b[1], b[2], forward[0], forward[1], forward[2]);
}
bool l3Camera(QString model) {
    model = model.toUpper().simplified();
    if (model.startsWith("DJI "))
        model.remove(0, 4);
    static const QRegularExpression match(R"(^(?:(?:ZENMUSE|禅思) )?L3(?:[ _-](?:LV|RV))?$)");
    return match.match(model).hasMatch();
}
// Suppress only an isolated jump followed immediately by a return to the track.
// Missing locations, long gaps and turns are not replaced by invented positions.
int rejectPositionSpikes(vector<std::optional<V>> &centers) {
    vector<double> lengths;
    for (size_t i = 1; i < centers.size(); ++i)
        if (centers[i] && centers[i - 1]) {
            double d = cv::norm(*centers[i] - *centers[i - 1]);
            if (std::isfinite(d) && d > .05)
                lengths.push_back(d);
        }
    if (lengths.size() < 6)
        return 0;
    std::sort(lengths.begin(), lengths.end());
    double step = lengths[(lengths.size() - 1) / 2];
    int count = 0;
    for (size_t i = 1; i + 1 < centers.size(); ++i) {
        auto &p = centers[i];
        const auto &a = centers[i - 1], &b = centers[i + 1];
        if (!p || !a || !b)
            continue;
        if (cv::norm(*a - *b) < 3.2 * step &&
            std::min(cv::norm(*p - *a), cv::norm(*p - *b)) > std::max(4 * step, 4.0)) {
            p.reset();
            ++count;
        }
    }
    // A receiver may output a short, internally coherent, displaced burst.
    // Only reject a burst when both jumps are large, the intermediate
    // displacements agree, and the flanking velocities predict the bridge.
    for (size_t i = 2; i + 3 < centers.size(); i++) {
        if (!centers[i - 2] || !centers[i - 1] || !centers[i])
            continue;
        auto a = *centers[i - 1], v = a - *centers[i - 2];
        double gate = std::max(4. * step, 4.);
        if (cv::norm(*centers[i] - a) < gate || cv::norm(v) > 1.8 * step)
            continue;
        for (size_t length = 2; length <= 5 && i + length + 1 < centers.size(); length++) {
            auto j = i + length;
            if (!centers[j - 1])
                break;
            if (!centers[j] || !centers[j + 1] || cv::norm(*centers[j] - *centers[j - 1]) < gate)
                continue;
            V delta = (*centers[j] - a) / double(length + 1);
            bool left = cv::norm(delta - v) <= .55 * step;
            bool right = cv::norm(*centers[j + 1] - *centers[j] - delta) <= .55 * step;
            V offset = *centers[i] - a - delta;
            if (!left || !right) {
                // One flank can fall on a turn. The burst itself must then
                // supply two consistent velocity measurements.
                if ((!left && !right) || length < 3 || cv::norm(offset) < 2 * gate)
                    continue;
                bool smooth = true;
                for (size_t k = i + 1; k < j && smooth; k++)
                    smooth = centers[k] && centers[k - 1] &&
                             cv::norm(*centers[k] - *centers[k - 1] - delta) < .35 * step;
                if (!smooth)
                    continue;
            }
            bool valid = cv::norm(offset) > gate;
            for (size_t k = 0; k < length && valid; k++)
                valid = centers[i + k] &&
                        cv::norm(*centers[i + k] - a - (k + 1.) * delta - offset) < 1.2 * step;
            if (!valid)
                continue;
            for (size_t k = i; k < j; k++)
                centers[k].reset();
            count += int(length);
            i = j - 1;
            break;
        }
    }
    return count;
}
bool rollingCamera(QString model) {
    model = model.toUpper().simplified();
    if (model.startsWith("DJI "))
        model.remove(0, 4);
    return model == "M4T" || model == "M4TD" || model == "MATRICE 4T" || model == "MATRICE 4TD";
}
// Model a short readout by a linear displacement about the middle row.
// Each observation contains the normalised row and both reprojection residuals.
// Require distributed support and improvement on rows withheld from this fit.
Pixel rollingOffset(const vector<V> &obs) {
    if (obs.size() < 40)
        return {};
    Pixel drift;
    for (int iter = 0; iter < 4; iter++) {
        int top = 0, bottom = 0;
        double den = 0;
        Pixel sum;
        for (size_t i = 0; i < obs.size(); ++i) {
            if (i % 5 == 0)
                continue;
            auto p = obs[i];
            top += p[0] < -.2;
            bottom += p[0] > .2;
            Pixel e(p[1], p[2]);
            double w = 1. / std::max(1., cv::norm(e - drift * p[0]));
            den += w * p[0] * p[0];
            sum += e * (w * p[0]);
        }
        if (top < 5 || bottom < 5 || den < .5)
            return {};
        drift = sum * (1. / den);
    }
    if (!(cv::norm(drift) > .12 && cv::norm(drift) < 10.))
        return {};
    double before = 0, after = 0;
    for (size_t i = 0; i < obs.size(); i += 5) {
        auto p = obs[i];
        Pixel e(p[1], p[2]), r = e - drift * p[0];
        before += std::min(9., e.dot(e));
        after += std::min(9., r.dot(r));
    }
    return after < .95 * before ? drift : Pixel();
}
namespace {
struct View {
    Frame f;
    vector<cv::KeyPoint> kp;
    cv::Mat desc, rgb;
    vector<int> id;
    bool ready = false, rolling = false;
    Pixel drift{};
    Pixel pixel(int i) const {
        Pixel p = kp[i].pt;
        return p - drift * ((p.y + .5) / std::max(1, f.h) - .5);
    }
    V color(int i) const {
        auto b = rgb.at<cv::Vec3b>(cv::Point(kp[i].pt));
        return V(b[2], b[1], b[0]) / 255.;
    }
};
struct Pair {
    int a, b;
    vector<std::pair<int, int>> pairs;
};
struct Track {
    V p;
    std::map<int, int> observations;
};
double err(Frame f, V p, Pixel uv) {
    auto q = f.project(p);
    return q[2] <= 0 ? 1e9 : std::hypot(q[0] - uv.x, q[1] - uv.y);
}
// Intersect two rays in the least-squares sense. Reject weak parallax and occluded points.
bool crossRays(const Frame &a, const Frame &b, Pixel u, Pixel v, V &p, double tolerance) {
    V x = a.ray(u), y = b.ray(v), offset = b.eye - a.eye;
    double xx = x.dot(x), yy = y.dot(y), xy = x.dot(y), den = xx * yy - xy * xy;
    if (den < .00016 * xx * yy)
        return false;
    double m = (x.dot(offset) * yy - y.dot(offset) * xy) / den;
    double n = (x.dot(offset) * xy - y.dot(offset) * xx) / den;
    if (m <= 0 || n <= 0)
        return false;
    p = (a.eye + x * m + b.eye + y * n) * .5;
    return err(a, p, u) < tolerance && err(b, p, v) < tolerance;
}
void registerPair(Pair &pair, vector<View> &views, vector<Track> &tracks) {
    auto &a = views[pair.a], &b = views[pair.b];
    for (auto [i, k] : pair.pairs) {
        int ia = a.id[i], ib = b.id[k];
        if (ia >= 0 && ib >= 0)
            continue;
        if (ia < 0 && ib < 0) {
            V p;
            if (!crossRays(a.f, b.f, a.pixel(i), b.pixel(k), p, 2.4))
                continue;
            a.id[i] = b.id[k] = int(tracks.size());
            tracks.push_back({p, {{pair.a, i}, {pair.b, k}}});
        } else {
            int id = std::max(ia, ib), j = ia < 0 ? pair.a : pair.b, l = ia < 0 ? i : k;
            auto &t = tracks[id];
            auto &c = views[j];
            if (!t.observations.count(j) && err(c.f, t.p, c.pixel(l)) < 3) {
                c.id[l] = id;
                t.observations[j] = l;
            }
        }
    }
}
bool pose(View &v, const vector<cv::Point3d> &world, const vector<Pixel> &image, bool fresh) {
    if (world.size() < 10)
        return false;
    V r, t;
    cv::Mat inliers;
    if (fresh) {
        if (!cv::solvePnPRansac(world, image, v.f.K(), cv::noArray(), r, t, false, 500, 3, .999, inliers,
                                cv::SOLVEPNP_EPNP) ||
            inliers.rows < 10)
            return false;
    } else {
        cv::Rodrigues(v.f.axes, r);
        t = -(v.f.axes * v.f.eye);
        cv::solvePnPRefineLM(world, image, v.f.K(), cv::noArray(), r, t);
    }
    cv::Rodrigues(r, v.f.axes);
    v.f.eye = -(v.f.axes.t() * t);
    v.ready = true;
    return true;
}
void adjust(vector<View> &views, vector<Track> &tracks, int first, int second) {
    for (int iter = 0; iter < 5; ++iter) {
        for (auto &t : tracks) {
            M A = M::zeros();
            V rhs{};
            for (auto [j, k] : t.observations) {
                auto &v = views[j];
                auto ray = v.f.ray(v.pixel(k));
                auto delta = v.f.project(t.p);
                double dev = err(v.f, t.p, v.pixel(k));
                M P = (M::eye() - ray * ray.t() / ray.dot(ray)) *
                      (1. / (std::max(1., dev) * std::max(1e-5, delta[2] * delta[2])));
                A += P;
                rhs += P * v.f.eye;
            }
            V p;
            if (cv::solve(A, rhs, p, cv::DECOMP_CHOLESKY))
                t.p = p;
        }
        for (int j = 0; j < int(views.size()); ++j) {
            auto &v = views[j];
            if (!v.ready || j == first || j == second)
                continue;
            vector<cv::Point3d> world;
            vector<Pixel> img;
            for (int i = 0; i < int(v.id.size()); ++i)
                if (v.id[i] >= 0) {
                    auto &t = tracks[v.id[i]];
                    if (err(v.f, t.p, v.pixel(i)) < 3) {
                        world.emplace_back(t.p);
                        img.push_back(v.pixel(i));
                    }
                }
            pose(v, world, img, false);
        }
    }
}
// Joint bundle adjustment in local metres. Eliminate every 3-vector of
// landmark increments before solving the camera and shared log-focal system.
struct BundleObservation {
    int cam;
    Pixel xy;
    double jac[2][7];
    V world[2];
    V coupling[7];
};
struct BundlePoint {
    size_t index;
    vector<BundleObservation> obs;
    V xyz, rhs, delta;
    M inverse;
    V survey{}, surveyWeight{};
};
static void adjustBundle(vector<Frame> &cameras, vector<BundlePoint> &points,
                         const vector<std::optional<V>> &prior, const Job &job, Json &stats,
                         bool ground);
static void bundle(vector<View> &views, vector<Track> &tracks, const vector<std::optional<V>> &centers,
                   const Job &job, Json &stats) {
    vector<V> from, to;
    vector<Frame> cameras;
    vector<int> remap(views.size(), -1);
    vector<std::optional<V>> prior;
    for (int i = 0; i < int(views.size()); ++i)
        if (views[i].ready) {
            remap[i] = int(cameras.size());
            cameras.push_back(views[i].f);
            prior.push_back(centers[i]);
            if (centers[i]) {
                from.push_back(views[i].f.eye);
                to.push_back(*centers[i]);
            }
        }
    if (from.size() < 5 || cameras.size() > 240)
        return;
    auto tr = fit(from, to);
    V ref = to[0];
    tr.translation -= ref;
    for (auto &f : cameras) {
        f.eye = tr(f.eye);
        f.axes = f.axes * tr.rotation.t();
    }
    for (auto &p : prior)
        if (p)
            *p -= ref;
    vector<BundlePoint> points;
    for (size_t i = 0; i < tracks.size(); ++i) {
        auto &t = tracks[i];
        BundlePoint b{};
        b.index = i;
        b.xyz = tr(t.p);
        for (auto [j, k] : t.observations) {
            if (remap[j] < 0 || err(views[j].f, t.p, views[j].pixel(k)) > 5)
                continue;
            BundleObservation o{};
            o.cam = remap[j];
            o.xy = views[j].pixel(k);
            b.obs.push_back(o);
        }
        if (b.obs.size() >= 2)
            points.push_back(std::move(b));
    }
    if (points.size() < 12)
        return;
    adjustBundle(cameras, points, prior, job, stats, false);
    for (int i = 0; i < int(views.size()); ++i)
        if (remap[i] >= 0)
            views[i].f = cameras[remap[i]];
    for (auto &t : tracks)
        t.p = tr(t.p);
    for (auto &p : points)
        tracks[p.index].p = p.xyz;
    stats["平差前 POS RMS (m)"] = tr.rms;
}

static void adjustBundle(vector<Frame> &cameras, vector<BundlePoint> &points,
                         const vector<std::optional<V>> &prior, const Job &job, Json &stats,
                         bool ground) {
    int lens = int(cameras.size()) * 6, N = lens + 1;
    const double sigma = std::clamp(job.cfg["posSigma"].toDouble(.40), .01, 100.);
    double vertical = job.cfg["posSigmaZ"].toDouble();
    vertical = vertical > 0 ? std::clamp(vertical, .01, 100.) : sigma;
    const V priorW(1. / (sigma * sigma), 1. / (sigma * sigma), 1. / (vertical * vertical));
    const double lensW = job.cfg["refineFocal"].toBool(true) ? 400. : 1e12;
    // Optional orientation priors. A robust loss bounds the influence of
    // telemetry spikes and the update uses a left-multiplied SO(3) increment.
    vector<std::pair<int, M>> rotations;
    auto angles = job.cfg["angles"].toObject();
    double sigmaAngle = job.cfg["angleSigma"].toDouble();
    if (sigmaAngle > 0)
        for (int i = 0; i < int(cameras.size()); i++) {
            auto a = angles.value(cameras[i].file).toArray();
            if (a.size() != 3)
                continue;
            auto axes = attitudeAxes(vec(a), job.cfg["angleMode"].toInt(1));
            rotations.emplace_back(i, axes);
        }
    double rad = std::max(.05, sigmaAngle) * CV_PI / 180.;
    auto angular = [rad](const Frame &f, const M &axes) {
        V d;
        cv::Rodrigues(axes * f.axes.t(), d);
        return d / rad;
    };
    if (!rotations.empty()) {
        stats["姿态先验相机"] = int(rotations.size());
        stats["姿态标准差 (°)"] = sigmaAngle;
    }
    double logScale = 0;
    auto cost = [&](const vector<Frame> &cam, double lf, bool step) {
        double total = lensW * lf * lf;
        for (const auto &[i, axes] : rotations) {
            double e = cv::norm(angular(cam[i], axes));
            total += e < 3 ? e * e : 6 * e - 9;
        }
        for (int i = 0; i < int(cam.size()); ++i)
            if (prior[i]) {
                V d = cam[i].eye - *prior[i];
                total += d.dot(priorW.mul(d));
            }
        for (auto &p : points) {
            auto x = step ? p.xyz + p.delta : p.xyz;
            if (p.surveyWeight[0] > 0) {
                auto d = x - p.survey;
                total += d.dot(p.surveyWeight.mul(d));
            }
            for (auto &o : p.obs) {
                double e = err(cam[o.cam], x, o.xy);
                total += e < 2 ? e * e : 4 * e - 4;
            }
        }
        return total;
    };
    double last = cost(cameras, 0, false), damping = 1e-4;
    int accepted = 0;
    for (int iter = 0; iter < 28; ++iter) {
        job.progress(44 + iter / 14, QString(ground ? "像控点联合平差  %1" : "POS 联合平差  %1").arg(iter + 1));
        cv::Mat1d H(N, N, 0.), rhs(N, 1, 0.);
        H(lens, lens) = lensW;
        rhs(lens) = -lensW * logScale;
        for (const auto &[i, axes] : rotations) {
            V d = angular(cameras[i], axes);
            double w = 3. / std::max(3., cv::norm(d));
            for (int axis = 0; axis < 3; axis++) {
                int k = i * 6 + 3 + axis;
                H(k, k) += w / (rad * rad);
                rhs(k) += w * d[axis] / rad;
            }
        }
        for (int i = 0; i < int(cameras.size()); ++i)
            if (prior[i]) {
                V d = *prior[i] - cameras[i].eye;
                for (int a = 0; a < 3; ++a) {
                    int k = i * 6 + a;
                    H(k, k) += priorW[a];
                    rhs(k) += priorW[a] * d[a];
                }
            }
        for (auto &p : points) {
            M A = M::diag(p.surveyWeight);
            p.rhs = p.surveyWeight.mul(p.survey - p.xyz);
            for (auto &o : p.obs) {
                auto &f = cameras[o.cam];
                V q = f.axes * (p.xyz - f.eye);
                double k = f.focal / q[2], u = q[0] * k, v = q[1] * k;
                V d[2] = {{k, 0, -u / q[2]}, {0, k, -v / q[2]}};
                double r[2] = {o.xy.x - f.cx - u, o.xy.y - f.cy - v};
                const double weight = std::min(1., 2. / std::max(1e-9, std::hypot(r[0], r[1])));
                for (int t = 0; t < 2; ++t) {
                    V g = f.axes.t() * d[t], rot = q.cross(d[t]);
                    o.world[t] = g;
                    for (int a = 0; a < 3; ++a) {
                        o.jac[t][a] = -g[a];
                        o.jac[t][a + 3] = rot[a];
                    }
                    o.jac[t][6] = t ? v : u;
                    A += weight * g * g.t();
                    p.rhs += weight * r[t] * g;
                }
                for (int a = 0; a < 7; ++a) {
                    int ka = a == 6 ? lens : o.cam * 6 + a;
                    double x = weight * o.jac[0][a], y = weight * o.jac[1][a];
                    o.coupling[a] = x * o.world[0] + y * o.world[1];
                    rhs(ka) += x * r[0] + y * r[1];
                    auto row = H.ptr<double>(ka);
                    for (int b = 0; b < 7; ++b)
                        row[b == 6 ? lens : o.cam * 6 + b] += x * o.jac[0][b] + y * o.jac[1][b];
                }
            }
            for (int a = 0; a < 3; ++a)
                A(a, a) += damping * (A(a, a) + 1e-8);
            p.inverse = A.inv(cv::DECOMP_CHOLESKY);
            for (auto &o : p.obs)
                for (int a = 0; a < 7; ++a) {
                    int ka = a == 6 ? lens : o.cam * 6 + a;
                    V g = p.inverse * o.coupling[a];
                    rhs(ka) -= g.dot(p.rhs);
                    auto row = H.ptr<double>(ka);
                    for (auto &other : p.obs)
                        for (int b = 0; b < 7; ++b)
                            row[b == 6 ? lens : other.cam * 6 + b] -= g.dot(other.coupling[b]);
                }
        }
        for (int a = 0; a < N; ++a)
            H(a, a) += damping * (std::abs(H(a, a)) + 1e-6);
        cv::Mat1d dc;
        if (!cv::solve(H, rhs, dc, cv::DECOMP_CHOLESKY)) {
            damping *= 10;
            continue;
        }
        auto candidate = cameras;
        double ratio = std::clamp(logScale + dc(lens), -.18, .18);
        dc(lens) = ratio - logScale;
        for (int i = 0; i < int(candidate.size()); ++i) {
            auto &f = candidate[i];
            int k = 6 * i;
            f.eye += V(dc(k), dc(k + 1), dc(k + 2));
            M R;
            cv::Rodrigues(V(dc(k + 3), dc(k + 4), dc(k + 5)), R);
            f.axes = R * f.axes;
            f.focal *= std::exp(dc(lens));
        }
        for (auto &p : points) {
            V y = p.rhs;
            for (auto &o : p.obs)
                for (int a = 0; a < 7; ++a)
                    y -= o.coupling[a] * dc(a == 6 ? lens : o.cam * 6 + a);
            p.delta = p.inverse * y;
        }
        double next = cost(candidate, ratio, true);
        if (next < last) {
            ++accepted;
            cameras.swap(candidate);
            logScale = ratio;
            for (auto &p : points)
                p.xyz += p.delta;
            damping = std::max(1.e-9, damping * .3);
            if (last - next < 1e-7 * last)
                break;
            last = next;
        } else
            damping *= 8;
    }
    stats[ground ? "像控点联合平差迭代" : "联合平差迭代"] = accepted;
    stats[ground ? "像控点焦距优化倍率" : "焦距优化倍率"] = std::exp(logScale);
    if (std::any_of(prior.begin(), prior.end(), [](auto p) { return p.has_value(); })) {
        stats["POS 先验标准差 (m)"] = sigma;
        stats["POS 高程标准差 (m)"] = vertical;
    }
}

// Refine the similarity around the control centroid so projected coordinates in
// the millions do not dominate the rotation and scale columns. Checkpoints
// never enter these normal equations or the control RMS.
static Similarity controlTransform(const Scene &scene, const Job &job, vector<V> from, vector<V> to,
                                   const vector<V> &precision, const std::set<QString> &excluded,
                                   int &priors) {
    auto t = fit(from, to);
    const size_t controls = from.size();
    auto sigma = precision;
    const auto cfg = job.cfg;
    int epsg = cfg["epsg"].toInt();
    if (epsg && cfg["gps"].toBool(true) && cfg["gcpUsePos"].toBool()) {
        const auto pos = cfg["pos"].toObject();
        const double xy = std::max(.001, cfg["posSigma"].toDouble(.4));
        const double z = cfg["posSigmaZ"].toDouble();
        for (const auto &f : scene.cameras) {
            if (excluded.count(f.file))
                continue;
            auto llh = pos.contains(f.file) ? std::optional<V>(vec(pos[f.file])) : gps(f.file);
            if (!llh)
                continue;
            auto world = projectGPS(*llh, epsg);
            world[2] += cfg["dz"].toDouble();
            from.push_back(f.eye);
            to.push_back(world);
            sigma.emplace_back(xy, xy, z > 0 ? z : xy);
            ++priors;
        }
    }
    V pivot{};
    for (size_t i = 0; i < controls; ++i)
        pivot += from[i] / double(controls);
    V center = t(pivot);
    for (int pass = 0; pass < 12; ++pass) {
        cv::Mat A(int(3 * from.size()), 7, CV_64F), b(A.rows, 1, CV_64F), d;
        for (size_t i = 0; i < from.size(); ++i) {
            V p = t.scale * (t.rotation * (from[i] - pivot));
            V residual = to[i] - center - p;
            M spin(0, p[2], -p[1], -p[2], 0, p[0], p[1], -p[0], 0);
            for (int k = 0; k < 3; ++k) {
                int row = int(3 * i) + k;
                double weight = 1. / std::max(.00001, sigma[i][k]);
                for (int a = 0; a < 3; ++a) {
                    A.at<double>(row, a) = k == a ? weight : 0.;
                    A.at<double>(row, 3 + a) = weight * spin(k, a);
                }
                A.at<double>(row, 6) = p[k] * weight;
                b.at<double>(row) = residual[k] * weight;
            }
        }
        require(cv::solve(A, b, d, cv::DECOMP_SVD) && cv::checkRange(d),
                "像控点加权求解失败，请检查坐标系及精度");
        V omega(d.at<double>(3), d.at<double>(4), d.at<double>(5));
        M rotate;
        cv::Rodrigues(omega, rotate);
        center += V(d.at<double>(0), d.at<double>(1), d.at<double>(2));
        t.rotation = rotate * t.rotation;
        t.scale *= std::exp(std::clamp(d.at<double>(6), -.5, .5));
        if (cv::norm(d) < 1.e-10)
            break;
    }
    t.translation = center - t.scale * (t.rotation * pivot);
    double squared = 0;
    for (size_t i = 0; i < controls; ++i) {
        auto delta = t(from[i]) - to[i];
        squared += delta.dot(delta);
    }
    t.rms = std::sqrt(squared / controls);
    return t;
}

void reference(Scene &s, const Job &j, const std::set<QString> &excluded, bool reportOnly = false) {
    auto cfg = j.cfg;
    auto pos = cfg["pos"].toObject();
    vector<V> src, dst;
    int epsg = cfg["epsg"].toInt();
    if (!cfg["gcp"].toArray().isEmpty()) {
        if (epsg) {
            OGRSpatialReference crs;
            require(crs.importFromEPSG(epsg) == OGRERR_NONE && crs.IsProjected() &&
                        std::abs(crs.GetLinearUnits() - 1) < 1e-6,
                    "像控点需要米制投影坐标系");
        }
        double known = cfg["baseline"].toDouble();
        if (known > 0) {
            require(cfg["gcp"].toArray().size() == 2, "距离约束需要两个端点");
            if (j.controlAT.isEmpty()) {
                Job frame = j;
                frame.cfg.remove("gcp");
                frame.cfg.remove("baseline");
                reference(s, frame, excluded);
            }
        }
        const auto files = j.photos();
        vector<std::pair<V, V>> checks;
        vector<V> precision;
        Array residuals;
        double squared = 0;
        int count = 0;
        for (const auto item : cfg["gcp"].toArray()) {
            auto point = item.toObject(), uv = point["uv"].toObject();
            auto name = point["name"].toString();
            M A = M::zeros();
            V b{};
            vector<std::pair<Frame, Pixel>> rays;
            for (auto &f : s.cameras) {
                auto key = QString::number(files.indexOf(f.file));
                if (!uv.contains(key))
                    continue;
                V coord = vec(uv[key]);
                Pixel pixel(coord[0] * f.w - .5, coord[1] * f.h - .5);
                pixel = f.correctedPixel(pixel);
                V ray = cv::normalize(f.ray(pixel));
                M m = M::eye() - ray * ray.t();
                A += m;
                b += m * f.eye;
                rays.emplace_back(f, pixel);
            }
            V p;
            require(rays.size() >= 2 && cv::determinant(A) > 1e-7 &&
                        cv::solve(A, b, p, cv::DECOMP_CHOLESKY),
                    name + " 可用刺点不足或基线过短");
            double localSquared = 0;
            for (auto &[f, pix] : rays) {
                double d = err(f, p, pix);
                require(d < 20, name + " 刺点误差超过 20 px，请检查同名点");
                squared += d * d;
                localSquared += d * d;
                ++count;
            }
            if (known > 0) {
                src.push_back(p);
                s.stats[QString("端点 %1 重投影 RMS (px)").arg(src.size())] =
                    std::sqrt(localSquared / rays.size());
                continue;
            }
            V target = vec(point["xyz"]);
            residuals.append(Json{{"name", name},
                                  {"check", point["check"].toBool()},
                                  {"source", arr(p)},
                                  {"reference", arr(target)},
                                  {"n", int(rays.size())},
                                  {"rms", std::sqrt(localSquared / rays.size())}});
            if (point["check"].toBool())
                checks.emplace_back(p, target);
            else {
                src.push_back(p);
                dst.push_back(target);
                double xy = point["sigmaXY"].toDouble(.005), z = point["sigmaZ"].toDouble(.005);
                require(xy > 0 && z > 0, "像控点精度必须为正数");
                precision.emplace_back(xy, xy, z);
            }
        }
        if (known > 0) {
            double measured = cv::norm(src[1] - src[0]);
            require(measured > 1e-8, "距离约束的两个端点重合");
            const bool metric = s.unit == "m";
            if (metric) {
                s.stats["距离检核差 (m)"] = measured - known;
                s.stats["端点实测距离 (m)"] = measured;
            }
            // Keep legacy check-only projects unchanged until a scale constraint
            // is explicitly applied from the editor.
            if (!metric || cfg["applyScale"].toBool()) {
                Similarity t;
                t.scale = known / measured;
                if (metric)
                    t.translation = src[0] * (1. - t.scale);
                transform(s, t);
                s.stats["比例"] = t.scale;
                s.unit = "m";
                s.stats["已知距离定标 (m)"] = known;
            }
            s.stats["刺点 RMS (px)"] = std::sqrt(squared / count);
            return;
        }
        Similarity t;
        if (reportOnly) {
            // Re-triangulate after adjustment without re-fitting the frame. This
            // keeps checkpoints independent and avoids reporting constrained XYZ.
            t.translation = s.origin;
            double sum = 0;
            for (size_t i = 0; i < src.size(); ++i) {
                auto d = t(src[i]) - dst[i];
                sum += d.dot(d);
            }
            t.rms = std::sqrt(sum / src.size());
        } else {
            int priors = 0;
            t = controlTransform(s, j, src, dst, precision, excluded, priors);
            s.stats["像控联合 POS 数量"] = priors;
        }
        for (int index = 0; index < residuals.size(); ++index) {
            auto record = residuals.at(index).toObject();
            auto delta = t(vec(record.take("source"))) - vec(record["reference"]);
            record["delta"] = arr(delta);
            record["error"] = cv::norm(delta);
            residuals[index] = record;
        }
        s.stats["像控明细"] = residuals;
        s.stats["控制点 RMS (m)"] = t.rms;
        s.stats["刺点 RMS (px)"] = std::sqrt(squared / count);
        if (!checks.empty()) {
            double total = 0;
            for (auto &[p, ref] : checks) {
                V d = t(p) - ref;
                total += d.dot(d);
            }
            s.stats["检查点 RMS (m)"] = std::sqrt(total / checks.size());
        }
        s.stats["控制点数量"] = int(src.size());
        s.stats["检查点数量"] = int(checks.size());
        if (reportOnly)
            return;
        s.unit = "m";
        s.epsg = epsg;
        s.origin = dst.front();
        for (double &x : s.origin.val)
            x = std::floor(x);
        t.translation -= s.origin;
        transform(s, t);
        return;
    }
    if (cfg["gps"].toBool(true))
        for (auto &c : s.cameras) {
            if (excluded.count(c.file))
                continue;
            auto g = pos.contains(c.file) ? std::optional<V>(vec(pos[c.file])) : gps(c.file);
            if (!g)
                continue;
            if (!epsg)
                epsg =
                    (g->val[1] >= 0 ? 32600 : 32700) + std::clamp(1 + int((g->val[0] + 180) / 6), 1, 60);
            auto z = projectGPS(*g, epsg);
            z[2] += cfg["dz"].toDouble();
            src.push_back(c.eye);
            dst.push_back(z);
        }
    s.stats["POS 数量"] = int(src.size());
    if (src.size() >= 3) {
        Similarity t = fit(src, dst);
        s.unit = "m";
        s.epsg = epsg;
        s.stats["POS 拟合 RMS (m)"] = t.rms;
        s.stats["比例"] = t.scale;
        s.origin = dst.front();
        for (double &x : s.origin.val)
            x = std::floor(x);
        t.translation -= s.origin;
        transform(s, t);
    } else {
        // Nadir convention: first frame right is +X and image top is +Y.
        Similarity t;
        t.rotation = M::diag(V(1, -1, -1)) * s.cameras.front().axes;
        if (j.cfg["orbit"].toBool()) {
            V up{}, right{};
            for (auto &c : s.cameras)
                up -= c.axes.t() * V(0, 1, 0);
            if (cv::norm(up) > .1) {
                up = cv::normalize(up);
                right = cv::normalize((s.cameras.front().axes.t() * V(0, 0, 1)).cross(up));
                if (cv::norm(right) > .9) {
                    V y = up.cross(right);
                    for (int k = 0; k < 3; ++k) {
                        t.rotation(0, k) = right[k];
                        t.rotation(1, k) = y[k];
                        t.rotation(2, k) = up[k];
                    }
                }
            }
        }
        for (auto &p : s.points)
            t.translation -= t.rotation * p.p / double(s.points.size());
        transform(s, t);
    }
}
// Observations are corrected image coordinates in sparse.ply order. Each
// index refers to a located camera in at.json, never to a sorted thumbnail.
constexpr quint32 tieVersion = 0x4d475301;
static void groundBundle(Scene &s, const Job &j, const std::set<QString> &excluded,
                         const QByteArray &ties) {
    if (!j.cfg.contains("gcpUsePos") || j.cfg["gcp"].toArray().empty() ||
        j.cfg["baseline"].toDouble() > 0)
        return;
    if (ties.isEmpty() || s.cameras.size() > 240) {
        s.stats["像控点优化方法"] =
            s.cameras.size() > 240 ? "加权配准（超过 240 台相机）" : "加权配准（旧批次无同名点观测）";
        return;
    }
    QDataStream stream(ties);
    stream.setFloatingPointPrecision(QDataStream::SinglePrecision);
    quint32 version, cameras;
    stream >> version >> cameras;
    require(version == tieVersion && cameras == s.cameras.size(), "同名点记录不匹配，请重新空三");
    vector<BundlePoint> points;
    points.reserve(s.points.size() + j.cfg["gcp"].toArray().size());
    int terms = 0;
    for (size_t i = 0; i < s.points.size(); ++i) {
        BundlePoint p{};
        p.xyz = s.points[i].p;
        p.index = i;
        quint32 n;
        stream >> n;
        require(n >= 2 && n <= cameras, "同名点观测数量异常，请重新空三");
        p.obs.reserve(n);
        int previous = -1;
        for (quint32 k = 0; k < n; ++k) {
            qint32 cam;
            float x, y;
            stream >> cam >> x >> y;
            require(stream.status() == QDataStream::Ok && cam > previous && cam < int(cameras) &&
                        std::isfinite(x + y) && err(s.cameras[cam], p.xyz, {x, y}) < 20,
                    "稀疏点与影像观测不一致，请重新空三");
            previous = cam;
            BundleObservation o{};
            o.cam = cam;
            o.xy = {x, y};
            p.obs.push_back(o);
            ++terms;
        }
        points.push_back(std::move(p));
    }
    require(stream.atEnd(), "多余的同名点记录，请重新空三");
    const auto photos = j.photos();
    const auto pos = j.cfg["pos"].toObject();
    vector<std::optional<V>> prior(cameras);
    QStringList keys;
    for (int i = 0; i < int(cameras); ++i) {
        auto file = s.cameras[i].file;
        keys.append(QString::number(photos.indexOf(file)));
        if (!s.epsg || !j.cfg["gcpUsePos"].toBool() || !j.cfg["gps"].toBool(true) ||
            excluded.count(file))
            continue;
        auto llh = pos.contains(file) ? std::optional<V>(vec(pos[file])) : gps(file);
        if (llh) {
            auto p = projectGPS(*llh, s.epsg) - s.origin;
            p[2] += j.cfg["dz"].toDouble();
            prior[i] = p;
        }
    }
    for (auto entry : j.cfg["gcp"].toArray()) {
        auto record = entry.toObject();
        if (record["check"].toBool())
            continue;
        BundlePoint p{};
        p.xyz = p.survey = vec(record["xyz"]) - s.origin;
        double xy = std::max(.00001, record["sigmaXY"].toDouble(.005)),
               z = std::max(.00001, record["sigmaZ"].toDouble(.005));
        p.surveyWeight = V(1. / (xy * xy), 1. / (xy * xy), 1. / (z * z));
        auto obs = record["uv"].toObject();
        for (int i = 0; i < int(cameras); ++i) {
            if (!obs.contains(keys[i]))
                continue;
            auto uv = vec(obs[keys[i]]);
            auto &f = s.cameras[i];
            BundleObservation o{};
            o.cam = i;
            o.xy = f.correctedPixel({uv[0] * f.w - .5, uv[1] * f.h - .5});
            require(f.project(p.xyz)[2] > 0, "控制点不在相机前方，请检查坐标和 POS 约束");
            p.obs.push_back(o);
        }
        points.push_back(std::move(p));
    }
    s.stats["像控点优化方法"] = "同名点与像控点联合平差";
    s.stats["联合平差同名观测"] = terms;
    adjustBundle(s.cameras, points, prior, j, s.stats, true);
    double sum = 0;
    for (size_t i = 0; i < s.points.size(); ++i) {
        s.points[i].p = points[i].xyz;
        for (auto &o : points[i].obs) {
            double r = err(s.cameras[o.cam], points[i].xyz, o.xy);
            sum += r * r;
        }
    }
    s.stats["重投影 RMS (px)"] = std::sqrt(sum / terms);
    reference(s, j, excluded, true);
}
} // namespace
void refineControls(Scene &s, const Job &job, const QByteArray &measurements) {
    require(!s.cameras.empty() && !s.points.empty() && !job.cfg["gcp"].toArray().isEmpty(),
            "空三或像控点不完整，无法优化");
    std::set<QString> excluded;
    auto rejected = s.stats["排除定位先验的影像"].toArray().toVariantList();
    for (auto &c : s.cameras)
        if (rejected.contains(QFileInfo(c.file).fileName()))
            excluded.insert(c.file);
    for (auto key :
         {"像控明细", "控制点 RMS (m)", "检查点 RMS (m)", "刺点 RMS (px)", "控制点数量", "检查点数量",
          "像控联合 POS 数量", "端点实测距离 (m)", "距离检核差 (m)", "已知距离定标 (m)",
          "任意坐标系基准", "输出垂直 EPSG", "像控点优化方法", "联合平差同名观测", "像控点联合平差迭代",
          "像控点焦距优化倍率", "端点 1 重投影 RMS (px)", "端点 2 重投影 RMS (px)", "逐点误差"})
        s.stats.remove(key);
    reference(s, job, excluded);
    groundBundle(s, job, excluded, measurements);
    s.stats["优化来源空三"] = QFileInfo(job.controlAT).fileName();
}

Scene solve(const Job &job, QByteArray *measurements) {
    auto files = job.photos();
    int n = files.size();
    require(n >= 2, "空三需要至少两张有重叠和视差的照片");
    vector<View> views(n);
    bool l3 = !job.cfg["type"].toInt() && job.cfg["l3Optimize"].toBool(true);
    bool fine = job.cfg["fine"].toBool();
    cv::setNumThreads(job.workers());
    bool sift = job.cfg["matching"].toInt() == 1 || (job.cfg["matching"].toInt() == 0 && n > 24);
    bool autoFocal = job.cfg["autoFocal"].toBool(job.cfg["focal"].toDouble(1) == 1);
    auto pos = job.cfg["pos"].toObject();
    vector<std::optional<V>> centers(n);
    Json intrinsics;
    vector<V> lenses(n);
    int epsg = job.cfg["epsg"].toInt();
    for (int i = 0; i < n; ++i) {
        auto &f = views[i].f;
        f.file = files[i];
        auto ex = cameraExif(f.file);
        double eq = ex["eq35"].toDouble();
        f.focal = autoFocal && eq > 0 ? eq / 36. : job.cfg["focal"].toDouble(1.);
        auto model = ex["model"].toString("未识别相机");
        l3 = l3 && l3Camera(model);
        views[i].rolling = job.cfg["rsOptimize"].toBool(true) && !job.cfg["orbit"].toBool() &&
                           !job.cfg["type"].toInt() && rollingCamera(model);
        auto lens = job.cfg["lenses"].toObject()[model];
        lenses[i] = lens.isArray() ? vec(lens) : V(f.focal, .5, .5);
        f.focal = lenses[i][0];
        if (lens.toArray().size() > 3) {
            auto coeffs = lens.toArray();
            require(coeffs.size() == 8, "内参需要三个针孔参数和五个畸变系数");
            for (int k = 0; k < 5; ++k)
                f.distortion[k] = coeffs[k + 3].toDouble(NAN);
            require(cv::norm(f.distortion) < 6, "镜头畸变参数异常");
        }
        intrinsics[model] = f.focal;
        if (!job.cfg["gps"].toBool(true))
            continue;
        auto coords = pos.contains(f.file) ? std::optional<V>(vec(pos[f.file])) : gps(f.file);
        if (!coords)
            continue;
        if (!epsg)
            epsg = ((*coords)[1] >= 0 ? 32600 : 32700) +
                   std::clamp(1 + int(((*coords)[0] + 180) / 6), 1, 60);
        centers[i] = projectGPS(*coords, epsg);
    }
    std::set<QString> excluded;
    bool robust = l3 || (!job.cfg["type"].toInt() && job.cfg["weakRtk"].toBool());
    // L3's left/right cameras can be interleaved or listed in separate
    // directories. Screen each sensor's temporal trajectory independently.
    QMap<QString, vector<int>> streams;
    QMap<QString, QMap<QString, int>> triggers;
    if (l3) {
        static const QRegularExpression side(R"((^|[_-])(LV|RV)(?=$|[_-]))",
                                             QRegularExpression::CaseInsensitiveOption);
        for (int i = 0; i < n; ++i) {
            QString stem = QFileInfo(files[i]).completeBaseName().toUpper();
            auto hit = side.match(stem);
            auto key = hit.captured(2);
            streams[key].push_back(i);
            if (!key.isEmpty()) {
                stem.remove(hit.capturedStart(2), 2);
                auto &group = triggers[stem];
                group[key] = group.contains(key) ? -1 : i;
            }
        }
    }
    if (robust) {
        auto original = centers;
        if (streams.size() > 1) {
            for (const auto &ids : std::as_const(streams)) {
                vector<std::optional<V>> priors;
                for (int i : ids)
                    priors.push_back(centers[i]);
                rejectPositionSpikes(priors);
                for (size_t i = 0; i < ids.size(); ++i)
                    centers[ids[i]] = priors[i];
            }
            // An abrupt GNSS jump can straddle a genuine U-turn. Require
            // two corroborating sensors and two large, opposite jumps.
            const auto &left = streams["LV"], &right = streams["RV"];
            if (left.size() >= 8 && right.size() >= 8) {
                vector<double> travel;
                for (size_t k = 1; k < left.size(); ++k)
                    if (original[left[k]] && original[left[k - 1]])
                        travel.push_back(cv::norm(*original[left[k]] - *original[left[k - 1]]));
                if (travel.size() >= 7) {
                    std::sort(travel.begin(), travel.end());
                    double step = std::max(1., travel[travel.size() / 2]);
                    for (size_t i = 1; i + 1 < std::min(left.size(), right.size()); ++i) {
                        for (size_t len = 1; len <= 4 && i + len < std::min(left.size(), right.size());
                             ++len) {
                            auto jump = [&](const vector<int> &ids) -> std::optional<V> {
                                auto a = original[ids[i - 1]], b = original[ids[i]],
                                     c = original[ids[i + len - 1]], d = original[ids[i + len]];
                                if (!a || !b || !c || !d)
                                    return {};
                                V in = *b - *a, out = *d - *c;
                                if (std::min(cv::norm(in), cv::norm(out)) < 4.2 * step ||
                                    cv::norm(in + out) > 1.45 * step)
                                    return {};
                                for (size_t k = i + 1; k < i + len; ++k)
                                    if (!original[ids[k]] ||
                                        cv::norm(*original[ids[k]] - *original[ids[k - 1]]) > 1.6 * step)
                                        return {};
                                return in;
                            };
                            auto a = jump(left), b = jump(right);
                            if (!a || !b || cv::norm(*a - *b) > step)
                                continue;
                            bool matched = true;
                            for (size_t k = i - 1; k <= i + len; ++k) {
                                auto l = QFileInfo(files[left[k]]).completeBaseName().toUpper();
                                auto r = QFileInfo(files[right[k]]).completeBaseName().toUpper();
                                matched &= l.replace("LV", "RV") == r;
                            }
                            if (!matched)
                                continue;
                            for (size_t k = i; k < i + len; ++k) {
                                centers[left[k]].reset();
                                centers[right[k]].reset();
                            }
                            i += len - 1;
                            break;
                        }
                    }
                }
            }
        } else
            rejectPositionSpikes(centers);
        for (int i = 0; i < n; ++i)
            if (original[i] && !centers[i])
                excluded.insert(files[i]);
        if (job.cfg["matching"].toInt() == 0)
            sift = true;
        if (l3)
            fine = true;
    }
    // Retain sequence neighbours, and add cross-strip pairs by GNSS distance.
    vector<std::set<int>> neighbors(n);
    int stereoTriggers = 0;
    for (const auto &pair : std::as_const(triggers)) {
        int a = pair.value("LV", -1), b = pair.value("RV", -1);
        if (a >= 0 && b >= 0) {
            ++stereoTriggers;
            neighbors[std::min(a, b)].insert(std::max(a, b));
        }
    }
    if (streams.size() > 1)
        for (const auto &ids : std::as_const(streams))
            for (size_t i = 0; i < ids.size(); ++i)
                for (size_t k = i + 1; k < ids.size() && k <= i + 8; ++k)
                    neighbors[ids[i]].insert(ids[k]);
    for (int i = 0; i < n; ++i) {
        vector<std::pair<double, int>> ranked;
        for (int j = 0; j < n; ++j)
            if (i != j) {
                int d = std::abs(i - j);
                if (n <= 24 || d <= (robust ? (centers[i] ? 8 : 12) : (centers[i] ? 2 : 7)) ||
                    (job.cfg["orbit"].toBool() && n - d < 5))
                    neighbors[std::min(i, j)].insert(std::max(i, j));
                if (centers[i] && centers[j])
                    ranked.emplace_back(cv::norm(*centers[i] - *centers[j]), j);
            }
        std::sort(ranked.begin(), ranked.end());
        for (int k = 0; k < std::min<int>(robust ? 22 : (fine ? 18 : 14), ranked.size()); ++k) {
            int j = ranked[k].second;
            neighbors[std::min(i, j)].insert(std::max(i, j));
        }
    }
    auto parallel = [&](int start, int length, const QString &text, auto worker) {
        runPhotoStage(
            job, n,
            [&](int i) {
                if (sift)
                    cv::setRNGSeed(314159 + i);
                worker(i);
            },
            text, start, length, sift);
    };
    parallel(1, 12, sift ? "提取 RootSIFT 特征" : "提取 AKAZE 特征", [&](int i) {
        auto &v = views[i];
        auto &f = v.f;
        v.rgb = photoBgr(f.file, fine ? 2000 : 1280);
        f.w = v.rgb.cols;
        f.h = v.rgb.rows;
        f.cx = (f.w - 1) * lenses[i][1];
        f.cy = (f.h - 1) * lenses[i][2];
        f.focal *= std::max(f.w, f.h);
        require(f.focal > 1 && f.w > 30 && f.h > 30, "相机焦距或影像尺寸无效");
        if (cv::norm(f.distortion) > 0) {
            f.calibratedFocal = f.focal;
            v.rgb = f.rectify(v.rgb);
        }
        if (sift) {
            cv::SIFT::create(fine ? 7000 : 3800, 3, .025)
                ->detectAndCompute(v.rgb, cv::noArray(), v.kp, v.desc);
            for (int r = 0; r < v.desc.rows; ++r) {
                auto row = v.desc.row(r);
                cv::normalize(row, row, 1, 0, cv::NORM_L1);
            }
            if (!v.desc.empty())
                cv::sqrt(v.desc, v.desc);
        } else {
            auto detector =
                cv::AKAZE::create(cv::AKAZE::DESCRIPTOR_MLDB, 0, 3, fine ? .00022f : .00055f);
            detector->detect(v.rgb, v.kp);
            cv::KeyPointsFilter::retainBest(v.kp, fine ? 6500 : 3200);
            detector->compute(v.rgb, v.kp, v.desc);
        }
        v.id.assign(v.kp.size(), -1);
    });
    struct Edge {
        Pair link;
        double score = 0;
        M R;
        V t;
    };
    vector<vector<Edge>> graph(n);
    parallel(13, 18, "跨航带同名点匹配", [&](int i) {
        auto &a = views[i];
        if (a.desc.rows < 16)
            return;
        cv::Ptr<cv::DescriptorMatcher> matcher;
        if (sift)
            matcher = cv::makePtr<cv::FlannBasedMatcher>(
                cv::makePtr<cv::flann::KDTreeIndexParams>(4),
                cv::makePtr<cv::flann::SearchParams>(robust ? 80 : 48));
        else
            matcher = cv::BFMatcher::create(cv::NORM_HAMMING);
        if (sift) {
            matcher->add(vector<cv::Mat>{a.desc});
            matcher->train();
        }
        for (int j : neighbors[i]) {
            auto &b = views[j];
            if (b.desc.rows < 16)
                continue;
            vector<vector<cv::DMatch>> matches;
            if (sift)
                matcher->knnMatch(b.desc, matches, 2);
            else
                matcher->knnMatch(a.desc, b.desc, matches, 2);
            // Multiple queries can pick the same feature. Give it to the most
            // unambiguous descriptor before estimating epipolar geometry.
            if (robust) {
                auto ratio = [](const auto &m) {
                    return m.size() == 2 && m[1].distance > 0 ? m[0].distance / m[1].distance : 1.f;
                };
                std::stable_sort(matches.begin(), matches.end(),
                                 [&](const auto &x, const auto &y) { return ratio(x) < ratio(y); });
            }
            vector<Pixel> u, v;
            vector<std::pair<int, int>> ids;
            std::set<int> used;
            for (auto &m : matches)
                if (m.size() == 2 && m[0].distance < .79 * m[1].distance &&
                    used.insert(m[0].trainIdx).second) {
                    int p = m[0].queryIdx, q = m[0].trainIdx;
                    if (sift)
                        std::swap(p, q);
                    ids.emplace_back(p, q);
                    auto x = a.pixel(p), y = b.pixel(q);
                    u.emplace_back((x.x - a.f.cx) / a.f.focal, (x.y - a.f.cy) / a.f.focal);
                    v.emplace_back((y.x - b.f.cx) / b.f.focal, (y.y - b.f.cy) / b.f.focal);
                }
            if (ids.size() < 14)
                continue;
            cv::Mat mask;
            auto E = cv::findEssentialMat(u, v, 1., Pixel(), cv::RANSAC, .999, 1.3 / a.f.focal, mask);
            if (E.empty() || E.rows != 3)
                continue;
            Pair edge{i, j, {}};
            for (int k = 0; k < mask.rows; ++k)
                if (mask.at<uchar>(k))
                    edge.pairs.push_back(ids[k]);
            if (edge.pairs.size() < 12)
                continue;
            M R;
            V t;
            int count = cv::recoverPose(E, u, v, R, t, 1., Pixel(), mask);
            double score = 0;
            for (int k = 0; k < mask.rows; ++k)
                if (mask.at<uchar>(k)) {
                    V x = R * V(u[k].x, u[k].y, 1), y(v[k].x, v[k].y, 1);
                    score += std::min(.14, cv::norm(cv::normalize(x).cross(cv::normalize(y))));
                }
            graph[i].push_back({std::move(edge), count >= 12 ? score : 0, R, t});
        }
    });
    vector<Pair> links;
    int seed = -1;
    double best = 0;
    M initial;
    V translation;
    for (auto &row : graph)
        for (auto &e : row) {
            if (e.score > best) {
                best = e.score;
                initial = e.R;
                translation = e.t;
                seed = links.size();
            }
            links.push_back(std::move(e.link));
        }
    require(seed >= 0, "无法确定初始像对。检查照片重叠、视差和焦距，或改用高特征密度。");
    auto &base = links[seed];
    auto &b = views[base.b];
    b.f.axes = initial;
    b.f.eye = -(initial.t() * translation);
    views[base.a].ready = b.ready = true;
    vector<Track> tracks;
    registerPair(base, views, tracks);
    for (int done = 2; done < n; ++done) {
        job.progress(31 + 12 * done / n, QString("相机定位  %1 / %2").arg(done).arg(n));
        vector<std::map<int, int>> candidates(n);
        for (auto &e : links) {
            bool rev = views[e.b].ready;
            if (views[e.a].ready == rev)
                continue;
            int known = rev ? e.b : e.a, target = rev ? e.a : e.b;
            for (auto [i, k] : e.pairs) {
                int id = views[known].id[rev ? k : i];
                if (id >= 0)
                    candidates[target][rev ? i : k] = id;
            }
        }
        vector<int> order(n);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(),
                  [&](int i, int k) { return candidates[i].size() > candidates[k].size(); });
        int next = -1;
        for (int j : order) {
            if (candidates[j].size() < 10)
                break;
            vector<cv::Point3d> world;
            vector<Pixel> uv;
            for (auto [i, id] : candidates[j]) {
                world.emplace_back(tracks[id].p);
                uv.push_back(views[j].pixel(i));
            }
            if (pose(views[j], world, uv, true)) {
                next = j;
                break;
            }
        }
        if (next < 0)
            break;
        for (auto &e : links)
            if ((e.a == next || e.b == next) && views[e.a].ready && views[e.b].ready)
                registerPair(e, views, tracks);
    }
    job.progress(44, "交替优化相机外参与空间交会点");
    adjust(views, tracks, base.a, base.b);
    Scene scene;
    Json bundleStats;
    int eligible =
        std::count_if(views.begin(), views.end(), [](auto &v) { return v.ready && v.rolling; });
    if (eligible) {
        vector<vector<V>> errors(views.size());
        for (auto &t : tracks) {
            if (t.observations.size() < 3)
                continue;
            for (auto [j, k] : t.observations) {
                auto &v = views[j];
                if (!v.ready || !v.rolling)
                    continue;
                auto q = v.f.project(t.p);
                auto p = v.pixel(k);
                if (q[2] > 0 && std::hypot(p.x - q[0], p.y - q[1]) < 6.)
                    errors[j].push_back({(p.y + .5) / v.f.h - .5, p.x - q[0], p.y - q[1]});
            }
        }
        int corrected = 0;
        int checked = 0;
        double before = 0, after = 0;
        for (int i = 0; i < n; ++i) {
            views[i].drift = rollingOffset(errors[i]);
            if (cv::norm(views[i].drift) > 0)
                for (size_t k = 0; k < errors[i].size(); k += 5) {
                    auto &v = errors[i][k];
                    Pixel e(v[1], v[2]), r = e - views[i].drift * v[0];
                    before += std::min(9., e.dot(e));
                    after += std::min(9., r.dot(r));
                    ++checked;
                }
            if (cv::norm(views[i].drift) > 0)
                ++corrected;
        }
        if (corrected)
            adjust(views, tracks, base.a, base.b);
        if (checked) {
            bundleStats["RS 留出观测数"] = checked;
            bundleStats["RS 留出截断 RMS 修正前 (px)"] = std::sqrt(before / checked);
            bundleStats["RS 留出截断 RMS 修正后 (px)"] = std::sqrt(after / checked);
        }
        bundleStats["RS 支持照片"] = eligible;
        bundleStats["RS 行偏移修正照片"] = corrected;
    }
    if (job.cfg["bundle"].toBool(n > 24) && job.cfg["gcp"].toArray().isEmpty()) {
        bundle(views, tracks, centers, job, bundleStats);
        if (bundleStats.contains("联合平差迭代")) {
            // Re-test gross pose outliers against the original feature matches.
            // Only replace an initial pose with independent image support.
            V anchor{};
            vector<double> residual;
            bool anchored = false;
            for (int i = 0; i < n; ++i)
                if (views[i].ready && centers[i]) {
                    if (!anchored) {
                        anchored = true;
                        anchor = *centers[i];
                    }
                    residual.push_back(cv::norm(views[i].f.eye - (*centers[i] - anchor)));
                }
            std::sort(residual.begin(), residual.end());
            double limit = std::max(3., residual[residual.size() / 2] * 6);
            int recovered = 0;
            for (int i = 0; i < n; ++i)
                if (views[i].ready && centers[i] &&
                    cv::norm(views[i].f.eye - (*centers[i] - anchor)) > limit) {
                    auto votes = [&](const Frame &f) {
                        int support = 0;
                        for (auto &e : links)
                            if (e.a == i || e.b == i) {
                                auto &other = views[i == e.a ? e.b : e.a];
                                if (!other.ready)
                                    continue;
                                for (auto [a, b] : e.pairs) {
                                    if (e.b == i)
                                        std::swap(a, b);
                                    V p;
                                    if (crossRays(f, other.f, views[i].pixel(a), other.pixel(b), p, 2.5))
                                        ++support;
                                }
                            }
                        return support;
                    };
                    auto &f = views[i].f;
                    Frame best = f;
                    int maxSupport = std::max(12, votes(f));
                    for (int k : {i - 1, i + 1, i - 2, i + 2})
                        if (k >= 0 && k < n && views[k].ready && centers[k]) {
                            Frame guess = f;
                            guess.eye = views[k].f.eye + (*centers[i] - *centers[k]);
                            guess.axes = views[k].f.axes;
                            int support = votes(guess);
                            if (support > maxSupport) {
                                maxSupport = support;
                                best = guess;
                            }
                        }
                    if (cv::norm(best.eye - f.eye) > 1e-6) {
                        ++recovered;
                        f = best;
                    }
                }
            for (auto &v : views)
                std::fill(v.id.begin(), v.id.end(), -1);
            tracks.clear();
            std::stable_sort(links.begin(), links.end(),
                             [](auto &a, auto &b) { return a.pairs.size() > b.pairs.size(); });
            for (auto &e : links)
                if (views[e.a].ready && views[e.b].ready)
                    registerPair(e, views, tracks);
            Json second;
            bundle(views, tracks, centers, job, second);
            bundleStats["重定位相机"] = recovered;
            bundleStats["联合平差迭代"] =
                bundleStats["联合平差迭代"].toInt() + second["联合平差迭代"].toInt();
            bundleStats["焦距优化倍率"] =
                bundleStats["焦距优化倍率"].toDouble(1) * second["焦距优化倍率"].toDouble(1);
        }
    }

    for (auto &v : views)
        if (v.ready) {
            v.f.rowDrift = v.drift;
            scene.cameras.push_back(v.f);
        }
    QByteArray ties;
    QDataStream stream(&ties, QIODevice::WriteOnly);
    stream.setFloatingPointPrecision(QDataStream::SinglePrecision);
    bool collect = scene.cameras.size() <= 240 && (measurements || job.cfg.contains("gcpUsePos"));
    vector<int> remap(views.size(), -1);
    if (collect) {
        int camera = 0;
        for (int i = 0; i < n; ++i)
            if (views[i].ready)
                remap[i] = camera++;
        stream << tieVersion << quint32(camera);
    }
    double square = 0;
    int obs = 0;
    for (auto &t : tracks) {
        double worst = 0, sum = 0;
        Ellipsoid p;
        p.p = t.p;
        p.rgb = {};
        for (auto [j, k] : t.observations) {
            auto &v = views[j];
            double d = err(v.f, t.p, v.pixel(k));
            worst = std::max(d, worst);
            sum += d * d;
            p.rgb += v.color(k);
        }
        if (worst > 3 || !std::isfinite(sum))
            continue;
        square += sum;
        obs += int(t.observations.size());
        p.rgb /= double(t.observations.size());
        scene.points.push_back(p);
        if (collect) {
            stream << quint32(t.observations.size());
            for (auto [j, k] : t.observations) {
                auto uv = views[j].pixel(k);
                stream << qint32(remap[j]) << float(uv.x) << float(uv.y);
            }
        }
    }
    require(scene.points.size() >= 12, "有效三角化点过少");
    scene.stats = {{"输入照片", n},
                   {"已定位相机", int(scene.cameras.size())},
                   {"空三稀疏点", int(scene.points.size())},
                   {"重投影 RMS (px)", std::sqrt(square / obs)}};
    scene.stats["有效像对"] = int(links.size());
    scene.stats["特征算法"] = sift ? "RootSIFT" : "AKAZE";
    for (auto it = intrinsics.begin(); it != intrinsics.end(); ++it)
        scene.stats[it.key() + " 焦距 / 长边"] = it.value();
    for (auto it = bundleStats.begin(); it != bundleStats.end(); ++it)
        scene.stats[it.key()] = it.value();
    if (robust) {
        scene.stats["弱 RTK 匹配增强"] = true;
        scene.stats["剔除孤立 POS"] = int(excluded.size());
        scene.stats["排除异常 POS 数"] = int(excluded.size());
        if (!excluded.empty()) {
            Array names;
            for (auto &file : files)
                if (excluded.count(file))
                    names.append(QFileInfo(file).fileName());
            scene.stats["排除定位先验的影像"] = names;
        }
        if (l3) {
            scene.stats["禅思 L3 素材优化"] = true;
            scene.stats["L3 左右同名影像对"] = stereoTriggers;
            scene.stats["L3 左相机影像"] = int(streams["LV"].size());
            scene.stats["L3 右相机影像"] = int(streams["RV"].size());
        }
    }
    reference(scene, job, excluded);
    groundBundle(scene, job, excluded, ties);
    if (measurements)
        *measurements = std::move(ties);
    return scene;
}
void densify(Scene &s, const Job &j) {
    int mode = j.cfg["stereo"].toInt();
    if (mode == 1 || (mode == 0 && s.cameras.size() > 12)) {
        if (stereoDense(s, j))
            return;
        j.progress(47, "没有足够平行像对，切回双向光流");
    }
    // Bidirectional optical flow between registered neighbours, filtered by ray intersection.
    int count = s.cameras.size();
    auto base = flowCache(s, j);
    s.stats["续算光流像对"] = 0;
    for (int k = 1; k < count && s.points.size() < 700000; ++k) {
        j.progress(47 + 9 * k / count, "双向光流加密 " + QString::number(k));
        auto &a = s.cameras[k - 1], &b = s.cameras[k];
        if (a.w != b.w || a.h != b.h)
            continue;
        const auto checkpoint = base.isEmpty() ? QString{} : base + QString::number(k);
        if (restoreFlow(checkpoint, s))
            continue;
        auto first = s.points.size();
        auto image = [](const Frame &f) {
            cv::Mat m;
            cv::resize(f.rectify(photoBgr(f.file, std::max(f.w, f.h))), m, {f.w, f.h}, 0, 0,
                       cv::INTER_AREA);
            return m;
        };
        cv::Mat src = image(a), g, h;
        cv::cvtColor(src, g, cv::COLOR_BGR2GRAY);
        cv::cvtColor(image(b), h, cv::COLOR_BGR2GRAY);
        vector<cv::Point2f> x, y, z;
        vector<uchar> forward, back;
        vector<float> errors;
        int step = std::max(3, 10 - 3 * j.quality());
        for (int row = 10; row < a.h - 10; row += step)
            for (int col = 10; col < a.w - 10; col += step)
                x.emplace_back(col, row);
        if (x.empty())
            continue;
        cv::calcOpticalFlowPyrLK(g, h, x, y, forward, errors, {25, 25}, 5);
        cv::calcOpticalFlowPyrLK(h, g, y, z, back, errors, {25, 25}, 5);
        for (size_t i = 0; i < x.size(); ++i)
            if (forward[i] && back[i] && errors[i] < 16 && cv::norm(x[i] - z[i]) < .65) {
                Ellipsoid p;
                if (!crossRays(a, b, x[i], y[i], p.p, 1.1))
                    continue;
                auto c = src.at<cv::Vec3b>(cv::Point(x[i]));
                p.rgb = V(c[2], c[1], c[0]) / 255.;
                s.points.push_back(p);
                if (s.points.size() >= 700000)
                    break;
            }
        saveFlow(checkpoint, s, first);
    }
}
} // namespace mg
