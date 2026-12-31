#include <mutex>
#include "core.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <set>
#include <QCryptographicHash>
#include <QSaveFile>
#include <QDataStream>
#include <QScopeGuard>
namespace mg {
namespace {
V forward(const Frame &f) {
    return f.axes.t() * V(0, 0, 1);
}
static bool visible(const Frame &f, V p) {
    auto q = f.project(p);
    return q[2] > 0 && q[0] > 2 && q[1] > 2 && q[0] < f.w - 2 && q[1] < f.h - 2;
}
struct StereoPair {
    int a, b;
    double minZ, maxZ;
    V right, down, z;
};
// Choose mates by footprint overlap and lateral baseline. Consecutive exposures
// on an alternating strip can face away from one another.
vector<StereoPair> plan(const Scene &s) {
    vector<StereoPair> out;
    std::set<std::pair<int, int>> seen;
    auto &frames = s.cameras;
    for (int i = 0; i < int(frames.size()); ++i) {
        auto &a = frames[i];
        vector<V> support;
        for (size_t k = 0; k < s.points.size(); k += std::max<size_t>(1, s.points.size() / 3500)) {
            if (visible(a, s.points[k].p))
                support.push_back(s.points[k].p);
        }
        StereoPair selected{};
        double best = 0;
        for (int k = 0; k < int(frames.size()); ++k) {
            if (i == k || seen.count(std::minmax(i, k)))
                continue;
            auto &b = frames[k];
            V x = b.eye - a.eye;
            double base = cv::norm(x);
            double facing = forward(a).dot(forward(b));
            if (base < 1e-6 || facing < .94)
                continue;
            x /= base;
            V z = cv::normalize(forward(a) + forward(b));
            double offset = std::abs(z.dot(x));
            if (offset > .42)
                continue;
            z = cv::normalize(z - x * z.dot(x));
            vector<double> depth;
            for (auto p : support)
                if (visible(b, p) && (p - a.eye).dot(z) > 0)
                    depth.push_back((p - a.eye).dot(z));
            if (depth.size() < 16)
                continue;
            std::sort(depth.begin(), depth.end());
            double fraction = base / depth[depth.size() / 2];
            if (fraction < .035 || fraction > .59)
                continue;
            double score =
                depth.size() * std::min(1., fraction / .17) * std::pow(facing, 6) * (1 - offset);
            if (score > best) {
                best = score;
                selected = {i,
                            k,
                            depth[depth.size() / 30] * .76,
                            depth[depth.size() * 29 / 30] * 1.24,
                            x,
                            z.cross(x),
                            z};
            }
        }
        if (best > 0) {
            out.push_back(selected);
            seen.insert(std::minmax(i, selected.b));
        }
    }
    return out;
}
vector<Ellipsoid> stereo(const Scene &s, const StereoPair &pair, int quality, int budget) {
    auto &a = s.cameras[pair.a];
    auto &b = s.cameras[pair.b];
    M R(pair.right[0], pair.right[1], pair.right[2], pair.down[0], pair.down[1], pair.down[2], pair.z[0],
        pair.z[1], pair.z[2]);
    int w = quality == 0 ? 672 : quality == 1 ? 960 : 1280;
    int h = w * 3 / 4;
    double focal = w * .63, base = cv::norm(a.eye - b.eye);
    int minD = std::max(0, int(focal * base / pair.maxZ) - 3);
    int maxD = std::min(int(w * .58), int(std::ceil(focal * base / pair.minZ)) + 4);
    if (minD >= maxD)
        return {};
    int num = 16 * ((maxD - minD + 15) / 16);
    M K(focal, 0, .5 * w, 0, focal, .5 * h, 0, 0, 1);
    auto rectify = [&](const Frame &f) {
        auto src = s.trainingPhotos.at(f.file);
        Frame scaled = f.scaled(double(src.cols) / f.w);
        cv::Mat result;
        cv::warpPerspective(src, result, K * R * scaled.axes.t() * scaled.K().inv(), {w, h});
        return result;
    };
    cv::Mat left = rectify(a), right = rectify(b), l, r, disp, reverse;
    cv::cvtColor(left, l, cv::COLOR_BGR2GRAY);
    cv::cvtColor(right, r, cv::COLOR_BGR2GRAY);
    auto matcher =
        cv::StereoSGBM::create(minD, num, 5, 200, 800, 1, 31, 9, 60, 2, cv::StereoSGBM::MODE_SGBM);
    // Retain the image border where the range of admissible disparities
    // shrinks. SGBM otherwise discards an entire max-disparity strip.
    int pad = minD + num;
    cv::Mat pl, pr;
    cv::copyMakeBorder(l, pl, 0, 0, pad, 0, cv::BORDER_CONSTANT, 0);
    cv::copyMakeBorder(r, pr, 0, 0, pad, 0, cv::BORDER_CONSTANT, 0);
    matcher->compute(pl, pr, disp);
    cv::Mat revL, revR;
    cv::flip(l, revL, 1);
    cv::copyMakeBorder(revL, revL, 0, 0, pad, 0, cv::BORDER_CONSTANT, 0);
    cv::flip(r, revR, 1);
    cv::copyMakeBorder(revR, revR, 0, 0, pad, 0, cv::BORDER_CONSTANT, 0);
    matcher->compute(revR, revL, reverse);
    vector<Ellipsoid> result;
    result.reserve(budget);
    int step = std::max(2, int(std::round(std::sqrt(double(w) * h * .42 / budget))));
    for (int y = 3; y < h - 3; y += step)
        for (int x = 3; x < w - 3; x += step) {
            double d = disp.at<short>(y, x + pad) / 16.;
            if (d <= minD || d >= maxD)
                continue;
            int x2 = qRound(x - d);
            if (x2 < 3 || x2 >= w - 3 || l.at<uchar>(y, x) < 3 || r.at<uchar>(y, x2) < 3)
                continue;
            double other = reverse.at<short>(y, pad + w - 1 - x2) / 16.;
            if (other <= minD || std::abs(other - d) > 1.25 ||
                std::abs(l.at<uchar>(y, x) - r.at<uchar>(y, x2)) > 40)
                continue;
            double z = focal * base / d;
            if (z < pair.minZ || z > pair.maxZ)
                continue;
            auto c = left.at<cv::Vec3b>(y, x), e = right.at<cv::Vec3b>(y, x2);
            Ellipsoid p;
            p.p = a.eye + R.t() * V((x - .5 * w) * z / focal, (y - .5 * h) * z / focal, z);
            p.rgb = V(c[2] + e[2], c[1] + e[1], c[0] + e[0]) / 510.;
            result.push_back(p);
        }
    if (int(result.size()) > budget) {
        for (int i = 0; i < budget; ++i)
            result[i] = result[size_t(i) * result.size() / budget];
        result.resize(budget);
    }
    return result;
}
// Persist only positions and colors before sampling, filtering, fusion or
// training. Binary doubles preserve the original checkpoint identity.
static QString matchFile(const Scene &s, const Job &j) {
    if (j.dir.isEmpty() || !j.cfg["cacheStereo"].toBool(true))
        return {};
    QCryptographicHash hash(QCryptographicHash::Sha256);
    hash.addData("stereo-v1-" + QByteArray::number(j.quality()));
    hash.addData(QJsonDocument(metadata(s)["cameras"].toArray()).toJson(QJsonDocument::Compact));
    for (auto &c : s.cameras) {
        QFileInfo f(c.file);
        hash.addData(":" + QByteArray::number(f.size()) + ":" +
                     QByteArray::number(f.lastModified().toMSecsSinceEpoch()));
    }
    for (auto &point : s.points)
        hash.addData(QByteArrayView(reinterpret_cast<const char *>(point.p.val), sizeof(point.p.val)));
    auto root = path(cacheRoot(j.dir), "stereo");
    if (!QDir().mkpath(root))
        return {};
    return path(root, QString::fromLatin1(hash.result().toHex()) + ".dat");
}
static bool readMatch(const QString &file, Scene &s, int pairs, int budget = 0) {
    if (file.isEmpty())
        return false;
    QFile in(file);
    if (!in.open(QFile::ReadOnly) || in.size() < (budget ? 1 : 200) * 48 + 32 ||
        in.size() > (budget ? budget : 1650000) * 48 + 32 || (in.size() - 32) % 48)
        return false;
    auto size = in.size() - 32;
    QByteArray content = in.read(size);
    if (content.size() != size ||
        QCryptographicHash::hash(content, QCryptographicHash::Sha256) != in.read(32))
        return false;
    auto n = size / 48, offset = qint64(s.points.size());
    s.points.resize(offset + n);
    QDataStream stream(content);
    stream.setFloatingPointPrecision(QDataStream::DoublePrecision);
    for (int i = 0; i < n; ++i) {
        auto &point = s.points[offset + i];
        for (auto vec : {&point.p, &point.rgb})
            for (auto &x : vec->val)
                stream >> x;
        if (!std::isfinite(cv::norm(point.p) + cv::norm(point.rgb)) ||
            stream.status() != QDataStream::Ok) {
            s.points.resize(offset);
            return false;
        }
    }
    s.stats["稠密匹配点"] = int(n);
    s.stats["立体匹配像对"] = pairs;
    return true;
}
static bool writeMatch(const QString &file, const Scene &s, int count) {
    QSaveFile out(file);
    if (!out.open(QFile::WriteOnly))
        return false;
    QByteArray bytes;
    bytes.reserve(count * 48);
    QDataStream stream(&bytes, QIODevice::WriteOnly);
    stream.setFloatingPointPrecision(QDataStream::DoublePrecision);
    for (size_t i = s.points.size() - count; i < s.points.size(); ++i) {
        auto &pt = s.points[i];
        for (auto v : {pt.p, pt.rgb})
            for (auto x : v.val)
                stream << x;
    }
    return stream.status() == QDataStream::Ok && out.write(bytes) == bytes.size() &&
           out.write(QCryptographicHash::hash(bytes, QCryptographicHash::Sha256)) == 32 && out.commit();
}
} // namespace
QString flowCache(const Scene &s, const Job &j) {
    auto base = matchFile(s, j);
    return base.isEmpty() ? QString{} : base + ".flow-v1-";
}
bool restoreFlow(const QString &file, Scene &s) {
    if (file.isEmpty() || s.points.size() >= 700000)
        return false;
    Scene chunk;
    if (!readMatch(file, chunk, 1, int(700000 - s.points.size())))
        return false;
    s.points.insert(s.points.end(), chunk.points.begin(), chunk.points.end());
    s.stats["续算光流像对"] = s.stats["续算光流像对"].toInt() + 1;
    return true;
}
void saveFlow(const QString &file, const Scene &s, size_t first) {
    if (!file.isEmpty() && s.points.size() > first && !writeMatch(file, s, int(s.points.size() - first)))
        qWarning("Unable to save optical flow checkpoint");
}
static int stereoBudget(int quality, int count) {
    return (quality == 0 ? 550000 : quality == 1 ? 1050000 : 1650000) / count;
}
static int stereoResolution(int quality) {
    return quality == 0 ? 800 : quality == 1 ? 1152 : 1496;
}
// Idle nodes start at the opposite end of the pair list. A slow or lost
// helper never holds up the owner. Only atomic, verified chunks are merged.
bool helpStereo(Scene &s, QString directory, int quality, std::atomic_bool *stop) {
    const auto pairs = plan(s);
    auto active = path(directory, "active.json");
    auto manifest = load(active);
    if (pairs.empty() || manifest.value("version").toInt() != 1 ||
        int(pairs.size()) != manifest["pairs"].toInt() || manifest["quality"].toInt(-1) != quality)
        return false;
    int budget = stereoBudget(quality, int(pairs.size()));
    bool contributed = false;
    for (int i = int(pairs.size()) - 1; i >= 0; --i) {
        if ((stop && stop->load()) || !QFileInfo::exists(active) || load(active)["version"].toInt() != 1)
            break;
        QString file = path(directory, QString::number(i));
        QFile claim(file + ".claimed");
        if (!claim.open(QFile::WriteOnly | QFile::NewOnly))
            continue;
        claim.close();
        // Retain only the current two photos on helpers.
        auto &pair = pairs[i];
        for (auto it = s.trainingPhotos.begin(); it != s.trainingPhotos.end();) {
            if (it->first == s.cameras[pair.a].file || it->first == s.cameras[pair.b].file)
                ++it;
            else
                it = s.trainingPhotos.erase(it);
        }
        for (int k : {pair.a, pair.b}) {
            auto &f = s.cameras[k];
            if (!s.trainingPhotos.count(f.file))
                s.trainingPhotos.emplace(f.file, f.rectify(photoBgr(f.file, stereoResolution(quality))));
        }
        Scene part;
        part.points = stereo(s, pair, quality, budget);
        if (!part.points.empty() && QFileInfo::exists(active) &&
            writeMatch(file, part, int(part.points.size())))
            contributed = true;
    }
    return contributed;
}
bool stereoDense(Scene &s, const Job &j) {
    auto pairs = plan(s);
    if (pairs.empty() || s.cameras.size() > 240)
        return false;
    int budget = stereoBudget(j.quality(), int(pairs.size()));
    int longEdge = stereoResolution(j.quality());
    auto workers = std::min(j.workers(), 8);
    int count = 0;
    auto process = [&](int n, auto op, QString label, int start, int range) {
        std::exception_ptr error;
        std::atomic_bool failed = false;
        std::mutex progressMutex;
        int done = 0;
#pragma omp parallel for schedule(dynamic) num_threads(workers)
        for (int k = 0; k < n; k++) {
            if (failed.load())
                continue;
            try {
                op(k);
                {
                    std::lock_guard lock(progressMutex);
                    ++done;
                    j.progress(start + range * done / n, label + QString("  %1 / %2").arg(done).arg(n));
                }
            } catch (...) {
                {
                    std::lock_guard lock(progressMutex);
                    if (!failed.exchange(true))
                        error = std::current_exception();
                }
            }
        }
        if (error)
            std::rethrow_exception(error);
    };
    auto cache = matchFile(s, j);
    bool reused = readMatch(cache, s, int(pairs.size()));
    s.stats["稠密缓存"] = reused ? "已复用" : "未复用";
    if (reused) {
        j.progress(46, "复用匹配的立体点云");
        if (!j.cfg["gs"].toBool(true))
            return true;
    }
    QString active;
    if (!reused && !j.pairDirectory.isEmpty() && !j.pairBatch.isEmpty()) {
        active = path(j.pairDirectory, "active.json");
        save(active, {{"batch", j.pairBatch},
                      {"version", 1},
                      {"quality", j.quality()},
                      {"pairs", int(pairs.size())}});
    }
    auto cleanup = qScopeGuard([&] {
        if (!active.isEmpty())
            QFile::remove(active);
    });
    vector<cv::Mat> images(s.cameras.size());
    process(
        int(images.size()),
        [&](int i) { images[i] = s.cameras[i].rectify(photoBgr(s.cameras[i].file, longEdge)); },
        "读取训练航片", 46, 4);
    for (size_t i = 0; i < images.size(); ++i)
        s.trainingPhotos.emplace(s.cameras[i].file, images[i]);
    if (reused)
        return true;
    vector<vector<Ellipsoid>> chunks(pairs.size());
    // A stop saves only completed pairs. The final merge always follows plan
    // order, irrespective of worker scheduling or the previous stopping point.
    auto part = [&](int i) { return cache + ".pair-" + QString::number(i); };
    std::atomic_int resumed = 0, assisted = 0;
    try {
        process(
            int(pairs.size()),
            [&](int i) {
                Scene partial;
                if (!active.isEmpty()) {
                    auto file = path(j.pairDirectory, QString::number(i));
                    QFile claim(file + ".claimed");
                    if (!claim.open(QFile::WriteOnly | QFile::NewOnly) && !QFileInfo(file).isSymLink() &&
                        readMatch(file, partial, 1, budget)) {
                        chunks[i] = std::move(partial.points);
                        ++assisted;
                        return;
                    }
                }
                if (!cache.isEmpty() && readMatch(part(i), partial, 1, budget)) {
                    chunks[i] = std::move(partial.points);
                    ++resumed;
                } else
                    chunks[i] = stereo(s, pairs[i], j.quality(), budget);
            },
            "立体校正与双向稠密匹配", 50, 6);
    } catch (...) {
        if (!cache.isEmpty() && j.stop && j.stop->load()) {
            for (int i = 0; i < int(pairs.size()); ++i) {
                if (chunks[i].empty())
                    continue;
                Scene partial;
                partial.points.swap(chunks[i]);
                if (!writeMatch(part(i), partial, int(partial.points.size())))
                    qWarning("Unable to save stereo pair %d", i);
            }
        }
        throw;
    }
    s.stats["续算立体像对"] = resumed.load();
    if (!active.isEmpty())
        s.stats["协作节点贡献像对"] = assisted.load();
    for (auto &c : chunks)
        count += c.size();
    if (count < 200)
        return false;
    s.points.reserve(s.points.size() + count);
    for (auto &c : chunks)
        s.points.insert(s.points.end(), c.begin(), c.end());
    s.stats["立体匹配像对"] = int(pairs.size());
    s.stats["稠密匹配点"] = count;
    if (!cache.isEmpty()) {
        if (!writeMatch(cache, s, count))
            j.progress(56, "立体点云缓存写入失败，本次结果仍可用");
        else
            for (int i = 0; i < int(pairs.size()); ++i)
                QFile::remove(part(i));
    }
    return true;
}
} // namespace mg
