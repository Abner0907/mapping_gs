#include "lidar.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/flann.hpp>
#include <QSaveFile>
#include <QTemporaryFile>
#include <QSet>
#include <ogr_spatialref.h>
#include <QTextStream>
#include <numeric>
#include <set>
#include <cmath>

namespace mg {
// Rays are in the sensor frame, in metres from the optical centre.
// Never interpolate across different strips, bad quality or coverage gaps.
struct CalibrationRay {
    int strip;
    V ray, centre;
    cv::Quatd q;
};
static void writeTarget(QTextStream &out, const QString &name, const CalibrationRay &r) {
    out << name;
    for (auto value : {r.ray, r.centre})
        for (double c : value.val)
            out << "," << c;
    for (int k = 0; k < 4; k++)
        out << "," << r.q[k];
    out << "\n";
}
// Recover common, isolated returns from overlapping passes. Require reciprocal
// nearest neighbours in three strips and reject ambiguous matches. Each return
// can be assigned to only one group, including the independent holdout set.
static Json associateRays(const vector<CalibrationRay> &rays, QTextStream &out) {
    QMap<int, vector<int>> strips;
    for (int i = 0; i < int(rays.size()); ++i)
        strips[rays[i].strip].push_back(i);
    require(strips.size() >= 3 && strips.size() <= 32, "自动匹配需要 3 至 32 条交叉航带");
    cv::Mat points(int(rays.size()), 3, CV_32F);
    for (int i = 0; i < points.rows; ++i) {
        const auto &r = rays[i];
        V position = (r.centre - rays[0].centre) + r.q.toRotMat3x3() * r.ray;
        for (int c = 0; c < 3; c++)
            points.at<float>(i, c) = float(position[c]);
    }
    vector<vector<int>> nearest;
    vector<int> which(points.rows);
    for (auto &ids : strips) {
        require(ids.size() >= 10, "每条标定航带至少需要 10 条有效回波");
        cv::Mat group(int(ids.size()), 3, CV_32F);
        for (int i = 0; i < group.rows; ++i) {
            points.row(ids[i]).copyTo(group.row(i));
            which[ids[i]] = int(nearest.size());
        }
        cv::flann::Index tree(group, cv::flann::KDTreeIndexParams(1));
        cv::Mat indices, dist;
        tree.knnSearch(points, indices, dist, 2, cv::flann::SearchParams(64));
        vector<int> matches(points.rows, -1);
        for (int i = 0; i < points.rows; ++i) {
            float d = dist.at<float>(i, 0);
            if (d < 2.25f && d < .36f * dist.at<float>(i, 1))
                matches[i] = ids[indices.at<int>(i, 0)];
        }
        nearest.push_back(std::move(matches));
    }
    int count = 0;
    vector<bool> used(points.rows);
    for (int i = 0; i < points.rows; ++i) {
        if (used[i])
            continue;
        vector<int> group{i};
        for (auto &pass : nearest) {
            int j = pass[i];
            if (j < 0 || j == i || used[j])
                continue;
            bool agrees = true;
            for (auto k : group)
                if (nearest[which[k]][j] != k || nearest[which[j]][k] != j)
                    agrees = false;
            if (agrees)
                group.push_back(j);
        }
        if (group.size() < 3)
            continue;
        ++count;
        for (auto j : group) {
            used[j] = true;
            writeTarget(out, QString::number(count), rays[j]);
        }
    }
    require(count >= 10, "未找到 10 组跨三条航带的可靠同名回波。可改用带编号的同名点。");
    return {
        {"航带数", strips.size()}, {"同名点组", count}, {"候选回波", points.rows}, {"自动配对", true}};
}

static Scene alignReturns(const QString &poses, const QString &returns, const Json &calibration,
                          QTextStream *targets, const Job &job) {
    M correction = M::eye();
    if (!calibration.empty()) {
        auto rows = calibration["correction"].toArray();
        require(calibration["format"] == "MappingGS.boresight.1" && rows.size() == 3,
                "安装角文件格式不正确");
        for (int i = 0; i < 3; ++i) {
            auto row = rows[i].toArray();
            require(row.size() == 3, "安装角矩阵维度不正确");
            for (int k = 0; k < 3; ++k)
                correction(i, k) = row[k].toDouble(NAN);
        }
        require(cv::norm(correction * correction.t() - M::eye()) < 1.e-6 &&
                    cv::determinant(correction) > .99999 && cv::norm(correction - M::eye()) < .124,
                "安装角超限或矩阵不是旋转");
    }
    auto read = [](QFile &f, int n, QString *tag = nullptr) {
        auto row = f.readLine(1024).trimmed().split(',');
        if (tag) {
            require(row.size() == n + 1 && !row.last().trimmed().isEmpty(), "同名点编号不能为空");
            *tag = QString::fromUtf8(row.takeLast().trimmed());
        }
        require(row.size() == n, "列数错误 " + QFileInfo(f).fileName());
        std::array<double, 13> v{};
        for (int i = 0; i < n; ++i) {
            bool ok;
            v[i] = row[i].toDouble(&ok);
            require(ok && std::isfinite(v[i]) && std::abs(v[i]) < 1.e11, "非有限数或空字段");
        }
        require(v[1] >= 0 && v[1] <= 65535 && std::floor(v[1]) == v[1], "航带编号超限");
        return v;
    };
    Scene s;
    s.unit = "m";
    QFile file(poses);
    require(file.open(QFile::ReadOnly) &&
                file.readLine().trimmed() ==
                    "gpst,strip,epsg,east,north,ellipsoidal_m,qw,qx,qy,qz,roll_deg,pitch_deg,quality",
            "请选择组合姿态表");
    struct Pose {
        double t;
        int id;
        V pos;
        cv::Quatd q;
    };
    vector<Pose> track;
    while (!file.atEnd()) {
        auto v = read(file, 13);
        cv::Quatd q(v[6], v[7], v[8], v[9]);
        require(v[2] >= 1 && v[2] < 1000000 && v[2] == std::floor(v[2]) && (v[12] == 1 || v[12] == 2) &&
                    (track.empty() || (v[0] > track.back().t && v[2] == s.epsg)) &&
                    std::abs(q.norm() - 1.) < .02 && track.size() < 500000 && std::abs(v[3]) < 1.e8 &&
                    std::abs(v[4]) < 1.e8 && std::abs(v[5]) < 1.e5,
                "姿态、坐标、时间或定位质量无效");
        s.epsg = int(v[2]);
        track.push_back({v[0], int(v[1]), {v[3], v[4], v[5]}, q.normalize()});
    }
    OGRSpatialReference crs;
    require(track.size() >= 2 && crs.importFromEPSG(s.epsg) == OGRERR_NONE && crs.IsProjected() &&
                std::abs(crs.GetLinearUnits() - 1.) < 1.e-6,
            "需要米制投影和至少两条姿态");
    s.origin = track.front().pos;
    QFile rays(returns);
    require(rays.open(QFile::ReadOnly), "无法读取激光观测表");
    auto header = rays.readLine(1024).trimmed();
    const bool automatic = targets && header == "gpst,strip,x,y,z,r,g,b";
    vector<CalibrationRay> observations;
    if (targets)
        require(automatic || header == "gpst,strip,x,y,z,target", "请使用带时间的同名点或激光回波");
    else
        require(header == "gpst,strip,x,y,z,r,g,b", "激光观测表头应为 gpst,strip,x,y,z,r,g,b");
    QMap<QString, QSet<int>> strips;
    size_t idx = 1;
    qint64 seen = 0;
    double last = -1;
    while (!rays.atEnd()) {
        if (!(seen++ % 16384))
            job.progress(10 + int(80. * rays.pos() / rays.size()), "按拍摄时间投影激光点");
        QString tag;
        auto v = read(rays, targets && !automatic ? 5 : 8, targets && !automatic ? &tag : nullptr);
        require(v[1] >= 0 && v[1] <= 65535 && v[1] == std::floor(v[1]), "无效航带编号");
        const double t = v[0];
        require(t >= last && t > 1.e9 && t < 5.e9, "请按连续 GPST 秒排序，不能使用周秒或 UTC");
        last = t;
        while (idx + 1 < track.size() && t > track[idx].t)
            ++idx;
        const auto &a = track[idx - 1], &b = track[idx];
        if (t < a.t || t > b.t || (t != b.t && a.id != v[1]) || (t != a.t && b.id != v[1]) ||
            (t != a.t && t != b.t && b.t - a.t > .251))
            continue;
        double u = (t - a.t) / (b.t - a.t);
        auto q = cv::Quatd::slerp(a.q, b.q, u, cv::QUAT_ASSUME_UNIT, true);
        V xyz(v[2], v[3], v[4]);
        require(cv::norm(xyz) > .2 && cv::norm(xyz) < 5000., "激光距离无效");
        if (targets) {
            require(seen <= 150000, "标定同名点超过 15 万条");
            const int strip = int(v[1]);
            CalibrationRay ray{strip, xyz, a.pos + (b.pos - a.pos) * u, q};
            if (automatic) {
                observations.push_back(ray);
                continue;
            }
            if (strips[tag].contains(strip))
                continue;
            strips[tag].insert(strip);
            writeTarget(*targets, tag, ray);
            continue;
        }
        Ellipsoid p;
        p.p = (a.pos - s.origin) + (b.pos - a.pos) * u + q.toRotMat3x3() * (correction * xyz);
        p.sourceId = quint16(v[1]);
        p.gpsSeconds = t - 1.e9;
        for (int k = 0; k < 3; ++k) {
            auto c = v[5 + k];
            require(c >= 0 && c <= 255 && c == std::floor(c), "需要 8 位 RGB");
            p.rgb[k] = c / 255.;
        }
        require(s.points.size() < 5000000, "超过 500 万点，请按航带拆分输入");
        s.points.push_back(p);
    }
    if (targets) {
        if (automatic) {
            s.stats = associateRays(observations, *targets);
            s.stats["EPSG"] = s.epsg;
            return s;
        }
        require(strips.size() >= 10, "同步后不足 10 组同名点");
        QSet<int> distinct;
        for (auto i = strips.cbegin(); i != strips.cend(); ++i) {
            require(i.value().size() >= 2, "以下同名点没有覆盖两条航带 " + i.key());
            distinct.unite(i.value());
        }
        s.stats = {{"航带数", distinct.size()}, {"同名点组", strips.size()}, {"EPSG", s.epsg}};
        return s;
    }
    require(!s.points.empty(), "无重叠激光点，请检查航带号、GPST 和 250 ms 姿态间隔上限");
    s.stats = {{"LAS 调整标准时间", true},
               {"LAS 原始颜色", true},
               {"安装角改正", !calibration.empty()},
               {"有效点", qint64(s.points.size())},
               {"跨带或断档跳过", seen - qint64(s.points.size())},
               {"EPSG", s.epsg}};
    return s;
}
Scene projectReturns(const QString &poses, const QString &returns, const Json &calibration,
                     const Job &job) {
    return alignReturns(poses, returns, calibration, nullptr, job);
}
Json calibrateTrack(const QString &poses, const QString &targets) {
    QTemporaryFile aligned;
    require(aligned.open(), "无法创建标定暂存文件");
    QTextStream out(&aligned);
    out.setRealNumberPrecision(17);
    out << "target,x,y,z,sx,sy,sz,qw,qx,qy,qz\n";
    auto details = alignReturns(poses, targets, {}, &out, {}).stats;
    out.flush();
    require(out.status() == QTextStream::Ok && aligned.flush(), "标定观测写入失败");
    aligned.close();
    auto result = boresight(aligned.fileName());
    result["轨迹配准"] = details;
    return result;
}
// Self-calibration from repeated target observations. Sensor offsets are
// already included in the supplied optical centres. No surveyed target
// coordinates or changes to a flight controller are required.
Json boresight(const QString &file) {
    QFile input(file);
    require(input.open(QIODevice::ReadOnly) && input.size() < (32 << 20),
            "无法读取标定文件或超过 32 MiB");
    QTextStream stream(&input);
    require(stream.readLine().trimmed() == "target,x,y,z,sx,sy,sz,qw,qx,qy,qz",
            "表头应为 target,x,y,z,sx,sy,sz,qw,qx,qy,qz");
    struct Sample {
        V xyz, origin;
        M body;
    };
    QMap<QString, vector<Sample>> groups;
    int line = 1;
    while (!stream.atEnd()) {
        ++line;
        auto row = stream.readLine().trimmed();
        if (row.isEmpty())
            continue;
        auto values = row.split(',');
        auto invalid = QString("第 %1 行观测无效").arg(line);
        require(values.size() == 11 && !values[0].trimmed().isEmpty(), invalid);
        double a[10];
        for (int i = 0; i < 10; ++i) {
            bool ok;
            a[i] = values[i + 1].toDouble(&ok);
            require(ok && std::isfinite(a[i]) && std::abs(a[i]) < 1.e8, invalid);
        }
        cv::Quatd q(a[6], a[7], a[8], a[9]);
        V ray(a[0], a[1], a[2]);
        require(std::abs(q.norm() - 1) < .01 && cv::norm(ray) > .2 && cv::norm(ray) < 5000., invalid);
        groups[values[0].trimmed()].push_back({ray, {a[3], a[4], a[5]}, q.normalize().toRotMat3x3()});
    }
    require(groups.size() >= 10, "自标定至少需要 10 个重复观测的同名点，建议使用交叉航线");
    struct Pair {
        Sample a, b;
    };
    vector<Pair> training, check;
    int n = 0;
    for (auto &v : groups) {
        require(v.size() >= 2, "每个同名点至少需要两次独立观测");
        auto &dst = n++ % 5 == 0 ? check : training;
        for (size_t k = 1; k < v.size(); ++k)
            dst.push_back({v[0], v[k]});
    }
    M rotation = M::eye();
    auto error = [&](const Pair &p) -> V {
        return (p.a.origin - p.b.origin) + p.a.body * (rotation * p.a.xyz) -
               p.b.body * (rotation * p.b.xyz);
    };
    auto rms = [&](const vector<Pair> &pairs) {
        double sq = 0;
        for (auto &p : pairs) {
            V e = error(p);
            sq += e.dot(e);
        }
        return std::sqrt(sq / pairs.size());
    };
    const double before = rms(check);
    double cond = 0;
    for (int it = 0; it < 20; it++) {
        M normal = M::zeros();
        V rhs{};
        auto jacobian = [&](const Sample &p) -> M {
            V q = rotation * p.xyz;
            return p.body * M(0, q[2], -q[1], -q[2], 0, q[0], q[1], -q[0], 0);
        };
        for (auto &p : training) {
            V e = error(p);
            M j = jacobian(p.a) - jacobian(p.b);
            double weight = 1. / std::max(.03, cv::norm(e));
            normal += j.t() * j * weight;
            rhs -= j.t() * e * weight;
        }
        V eigen;
        cv::eigen(normal, eigen);
        require(eigen[2] > 1.e-8 && eigen[2] > 1.e-5 * eigen[0],
                "姿态或航向变化不足，无法确定三个安装角");
        cond = eigen[0] / eigen[2];
        V step = normal.inv(cv::DECOMP_SVD) * rhs;
        require(std::isfinite(cv::norm(step)) && cv::norm(step) < .15,
                "安装角过大，请核实坐标轴、时间同步和杆臂");
        if (cv::norm(step) < 1.e-10)
            break;
        M increment;
        cv::Rodrigues(step, increment);
        rotation = increment * rotation;
    }
    double after = rms(check);
    V angle;
    cv::Rodrigues(rotation, angle);
    require(cv::norm(angle) < .08727 && after < before * .99 && after < .25,
            "独立检查未通过或无明显改善，请核查同名点、传感器坐标系与 IMU 方向");
    Array rows;
    for (int i = 0; i < 3; ++i)
        rows.append(arr({rotation(i, 0), rotation(i, 1), rotation(i, 2)}));
    return {{"format", "MappingGS.boresight.1"},
            {"equation", "world = sensor_position + body_to_world * correction * local_xyz"},
            {"correction", rows},
            {"axisAngleDegrees", arr(angle * (180. / CV_PI))},
            {"fitPairs", qint64(training.size())},
            {"checkPairs", qint64(check.size())},
            {"normalCondition", cond},
            {"fitRmsMeters", rms(training)},
            {"checkBeforeMeters", before},
            {"checkAfterMeters", after}};
}

namespace {
void writeText(const QString &name, const QString &text) {
    QSaveFile out(name);
    auto data = text.toUtf8();
    require(out.open(QFile::WriteOnly) && out.write(data) == data.size() && out.commit(),
            "写入失败 " + name);
}
void requireMetric(const Scene &s) {
    require(!s.splat && s.unit == "m" && !s.points.empty(), "请使用已解算的米制点云");
}
QString csv(double d) {
    return std::isfinite(d) ? QString::number(d, 'g', 14) : QString();
}
QString distribution(const vector<double> &a) {
    if (a.empty())
        return ",,,,";
    double avg = std::accumulate(a.begin(), a.end(), 0.) / a.size(), v = 0;
    for (auto x : a)
        v += (x - avg) * (x - avg);
    v /= a.size();
    auto [min, max] = std::minmax_element(a.begin(), a.end());
    return csv(*min) + "," + csv(*max) + "," + csv(std::sqrt(v)) + "," + csv(v) + "," + csv(avg);
}
int gridIndex(double v) {
    require(std::isfinite(v) && std::abs(v) < 2.e9, "分块坐标超限，请增大分块边长");
    return int(std::floor(v));
}
} // namespace
QString Grid::key(V p) const {
    return QString("X%1_Y%2").arg(gridIndex((p[0] - x) / side)).arg(gridIndex((p[1] - y) / side));
}
Grid laserGrid(const Scene &s, const Json &cfg) {
    requireMetric(s);
    auto [lo, hi] = s.bounds();
    double width = hi[0] - lo[0], height = hi[1] - lo[1];
    double side = cfg["cloudEdge"].toDouble(100);
    int mode = cfg["cloudBlockMode"].toInt();
    if (mode != 2) {
        double mib = cfg["cloudGB"].toDouble(1) * 1024;
        if (mode == 0) {
            mib = 512;
            QFile mem("/proc/meminfo");
            if (mem.open(QFile::ReadOnly))
                for (auto line : mem.readAll().split('\n'))
                    if (line.startsWith("MemAvailable:"))
                        mib = std::max(16., line.simplified().split(' ').value(1).toDouble() / 4096.);
        }
        require(mib >= 1, "分块内存限制过低");
        double tiles = std::max(1., s.points.size() * double(sizeof(Ellipsoid) * 3) / (mib * 1048576.));
        side =
            tiles <= 1 ? std::max(width, height) + .01 : std::sqrt(std::max(1., width * height) / tiles);
    }
    require(std::isfinite(side) && side >= .01, "请增大分块边长");
    double x = lo[0] + s.origin[0] + cfg["cloudShiftX"].toDouble(),
           y = lo[1] + s.origin[1] + cfg["cloudShiftY"].toDouble();
    if (cfg.contains("gridPlan")) {
        auto p = cfg["gridPlan"].toObject();
        require(p["epsg"].toInt() == s.epsg, "分块方案坐标系变化，请重新选择");
        for (auto k : {"x", "y", "side"})
            require(p[k].isDouble(), "分块参数缺失");
        x = p["x"].toDouble();
        y = p["y"].toDouble();
        side = p["side"].toDouble();
        require(side >= .01, "无效的分块方案");
    }
    return {x, y, side};
}
void selectLaserGrid(Scene &s, const Job &j, Grid g) {
    auto selection = j.cfg["gridPlan"].toObject()["blocks"].toArray();
    if (selection.empty())
        return;
    QSet<QString> keys;
    for (auto k : selection)
        keys.insert(k.toString());
    auto n = s.points.size();
    s.points.erase(std::remove_if(s.points.begin(), s.points.end(),
                                  [&](auto &p) { return !keys.contains(g.key(p.p + s.origin)); }),
                   s.points.end());
    require(!s.points.empty(), "所选分块内没有点，请重新选择");
    s.stats["分块裁切移除"] = qint64(n - s.points.size());
}
void saveLaserGrid(Scene &s, const Job &j, Grid g, const QString &folder) {
    requireMetric(s);
    auto dir = path(folder, "cloud_tiles");
    require(QDir().mkpath(dir), "无法创建点云分块目录");
    std::map<std::pair<int, int>, vector<int>> ids;
    for (size_t i = 0; i < s.points.size(); ++i) {
        V p = s.points[i].p + s.origin;
        ids[{gridIndex((p[0] - g.x) / g.side), gridIndex((p[1] - g.y) / g.side)}].push_back(int(i));
        require(ids.size() <= 4096, "非空分块超过 4096 个，请增大边长");
    }
    Array index;
    bool modern = j.cfg["las14"].toBool();
    for (auto &[k, indices] : ids) {
        QString key = QString("X%1_Y%2").arg(k.first).arg(k.second);
        j.progress(57, "保存点云分块 " + key);
        Scene t;
        t.unit = s.unit;
        t.epsg = s.epsg;
        t.stats = s.stats;
        t.origin = s.origin;
        t.stats = s.stats;
        t.points.reserve(indices.size());
        for (int i : indices)
            t.points.push_back(s.points[i]);
        auto prefix = path(dir, key);
        writePly(prefix + ".ply", t, false);
        if (j.cfg["las"].toBool())
            writeLas(prefix + ".las", t, modern);
        if (j.cfg["laz"].toBool())
            writeLaz(prefix + ".laz", t, modern);
        index.append(Json{{"block", key},
                          {"count", qint64(indices.size())},
                          {"xmin", g.x + k.first * g.side},
                          {"ymin", g.y + k.second * g.side}});
    }
    save(path(dir, "index.json"),
         {{"sideM", g.side}, {"origin", arr(s.origin)}, {"epsg", s.epsg}, {"blocks", index}});
    s.stats["点云分块数"] = index.size();
    s.stats["点云分块边长 (m)"] = g.side;
}

// Input rows describe the carrier trajectory, not the laser returns.
Array readFlightRows(const QString &file) {
    QFile f(file);
    require(f.open(QFile::ReadOnly), "无法读取航线姿态表");
    Array rows;
    QTextStream in(&f);
    int line = 0;
    std::map<int, double> last;
    while (!in.atEnd()) {
        auto row = in.readLine().trimmed();
        ++line;
        if (row.isEmpty() || row.startsWith('#'))
            continue;
        if (rows.empty() && row.startsWith("strip,", Qt::CaseInsensitive))
            continue;
        auto fields = row.split(',');
        require(fields.size() == 7 && rows.size() < 500000, "航线列数不对或记录超过 50 万行");
        Array values;
        for (auto str : fields) {
            bool ok = false;
            auto v = str.toDouble(&ok);
            require(ok && std::isfinite(v) && std::abs(v) < 1.e12,
                    QString("航线表第 %1 行数值无效").arg(line));
            values.append(v);
        }
        auto id = values[0].toInt(-1);
        auto time = values[1].toDouble();
        require(id >= 0 && id <= 65535 && (!last.count(id) || time > last[id]) &&
                    std::abs(values[5].toDouble()) <= 180 && std::abs(values[6].toDouble()) <= 180,
                QString("第 %1 行航带编号、时间顺序或角度无效").arg(line));
        last[id] = time;
        rows.append(values);
    }
    require(!rows.empty(), "航线姿态表为空");
    return rows;
}

// Register already solved colour strips against the largest source. No
// extrapolation to a strip that has no common textured, height-consistent area.
static void alignColourStrips(Scene &s, const Job &j, QString folder) {
    requireMetric(s);
    using Id = quint16;
    struct Sample {
        double y = 0, z = 0;
        int n = 0;
    };
    using Bin = std::map<std::pair<int, int>, Sample>;
    std::map<Id, Bin> bins;
    constexpr double pitch = .1;
    V origin = s.bounds().first;
    for (auto &p : s.points) {
        V local = (p.p - origin) / pitch;
        auto &a = bins[p.sourceId][{gridIndex(local[0] + .5), gridIndex(local[1] + .5)}];
        a.y += p.rgb.dot(V(.299, .587, .114));
        a.z += p.p[2];
        ++a.n;
    }
    require(bins.size() > 1 && bins.size() <= 1024, "RGB 水平校正需要 2 至 1024 个不同 Point Source ID");
    for (auto &[id, grid] : bins)
        for (auto &[key, p] : grid) {
            p.y /= p.n;
            p.z /= p.n;
        }
    auto anchor = std::max_element(bins.begin(), bins.end(),
                                   [](auto &a, auto &b) { return a.second.size() < b.second.size(); });
    const auto &ref = anchor->second;
    std::map<Id, V> shifts;
    Array report;
    struct Stats {
        double x = 0, y = 0, xx = 0, xy = 0, yy = 0;
        int n = 0;
        void add(double a, double b) {
            x += a;
            y += b;
            xx += a * a;
            xy += a * b;
            yy += b * b;
            ++n;
        }
        double score() const {
            if (n < 80)
                return -2;
            double a = xx - x * x / n, b = yy - y * y / n;
            return std::min(a, b) > .0006 * n ? (xy - x * y / n) / std::sqrt(a * b) : -2;
        }
    };
    for (auto &[id, cells] : bins) {
        if (id == anchor->first)
            continue;
        j.progress(33, QString("检查 RGB 航带平面偏移 · %1").arg(id));
        struct Candidate {
            int x, y;
            Stats train, test;
        };
        vector<Candidate> trials;
        for (int dx = -4; dx <= 4; ++dx)
            for (int dy = -4; dy <= 4; ++dy) {
                if (dx * dx + dy * dy > 16)
                    continue;
                Candidate t{dx, dy, {}, {}};
                size_t index = 0;
                auto step = 1 + cells.size() / 32000;
                for (auto &[pos, p] : cells) {
                    if (index++ % step)
                        continue;
                    auto at = ref.find({pos.first + dx, pos.second + dy});
                    if (at == ref.end() || std::abs(p.z - at->second.z) > .45)
                        continue;
                    // Withhold entire 1 m cells, not random points of the same pixel.
                    auto &stats = (pos.first / 10 + pos.second / 10) % 3 == 0 ? t.test : t.train;
                    stats.add(p.y, at->second.y);
                }
                trials.push_back(t);
            }
        auto zero =
            *std::find_if(trials.begin(), trials.end(), [](auto &t) { return t.x == 0 && t.y == 0; });
        std::sort(trials.begin(), trials.end(),
                  [](auto &a, auto &b) { return a.train.score() > b.train.score(); });
        auto &best = trials.front();
        bool use = zero.test.score() > -2 && zero.train.score() > -2 && best.train.score() > .82 &&
                   best.test.score() > .8 && best.train.score() > trials[1].train.score() + .035 &&
                   best.test.score() > zero.test.score() + .08 && best.train.n >= .75 * zero.train.n &&
                   best.test.n >= .75 * zero.test.n;
        V shift = use ? V(pitch * best.x, pitch * best.y, 0) : V{};
        if (use)
            shifts[id] = shift;
        report.append(Json{
            {"strip", id},
            {"applied", use},
            {"shift_m", arr(shift)},
            {"training_n", best.train.n},
            {"check_n", best.test.n},
            {"check_before", zero.test.score() < -1 ? QJsonValue() : QJsonValue(zero.test.score())},
            {"check_proposed", best.test.score() < -1 ? QJsonValue() : QJsonValue(best.test.score())}});
    }
    for (auto &p : s.points) {
        auto a = shifts.find(p.sourceId);
        if (a != shifts.end())
            p.p += a->second;
    }
    s.stats["RGB 水平校正航带数"] = int(shifts.size());
    auto dest = path(folder, "report/flight_strip_accuracy");
    require(QDir().mkpath(dest), "RGB 航带报告目录无法创建");
    save(path(dest, "rgb-horizontal.json"),
         {{"reference", anchor->first}, {"pitch_m", pitch}, {"strips", report}});
}
void stripReport(Scene &s, const Job &job, const QString &folder) {
    if (job.cfg["rgbShift"].toBool())
        alignColourStrips(s, job, folder);
    if (!job.cfg["stripReport"].toBool() && !job.cfg["stripFit"].toBool())
        return;
    requireMetric(s);
    using Id = quint16;
    using Cell = std::pair<int, int>;
    struct Bin {
        double sum = 0, lo = INFINITY, hi = -INFINITY;
        int n = 0;
    };
    std::map<Id, std::map<Cell, Bin>> data;
    auto [lo, hi] = s.bounds();
    std::map<Cell, int> occupancy;
    for (auto &p : s.points) {
        V q = p.p - lo;
        Cell cell{gridIndex(q[0] * 2), gridIndex(q[1] * 2)};
        auto &bin = data[p.sourceId][cell];
        if (!bin.n++)
            ++occupancy[cell];
        bin.sum += q[2];
        bin.hi = std::max(bin.hi, q[2]);
        bin.lo = std::min(bin.lo, q[2]);
    }
    require(data.size() <= 1024, "航带编号超过 1024 个，需按航带设置 Point Source ID");
    bool fit = job.cfg["stripFit"].toBool();
    require(!fit || data.size() > 1, "精度优化至少需要两条不同 Point Source ID 的重叠航带");
    job.progress(34, "统计航带重叠与检查区");
    auto report = path(folder, "report/flight_strip_accuracy");
    require(QDir().mkpath(report), "无法创建航线报告");
    auto ref = std::max_element(data.begin(), data.end(),
                                [](auto &a, auto &b) { return a.second.size() < b.second.size(); });
    QString overlap = "strip,cells,overlap_min_percent,overlap_max_percent,overlap_mean_percent,shared_"
                      "cells_percent\n";
    QString roll = "strip,roll_min_deg,roll_max_deg,pitch_min_deg,pitch_max_deg,bend_max_m\n";
    QString speed = "strip,min_m_s,max_m_s,std_m_s,variance,mean_m_s\n";
    QString altitude = "strip,min_m,max_m,std_m,variance,mean_m\n";
    QString calibration = "strip,reference,fit_cells,check_cells,median_dz_m,before_check_rms_m,after_"
                          "check_rms_m,applied\n";
    std::map<Id, vector<Array>> observations;
    for (auto v : job.cfg["flightSamples"].toArray()) {
        auto a = v.toArray();
        int id = a.at(0).toInt(-1);
        require(a.size() == 7 && id >= 0 && id <= 65535 && data.count(id), "航线表与点云编号不一致");
        observations[id].push_back(a);
    }
    if (!observations.empty())
        require(observations.size() == data.size(), "航线姿态表未覆盖全部编号");
    std::map<Id, double> correction;
    Array serialized;
    int successes = 0;
    for (auto &[id, bins] : data) {
        std::map<Cell, std::pair<int, int>> windows;
        double shared = 0;
        vector<double> train, check;
        for (auto &[c, b] : bins) {
            auto &region = windows[{c.first / 20, c.second / 20}];
            ++region.second;
            if (occupancy[c] > 1) {
                ++region.first;
                shared++;
            }
            if (id == ref->first)
                continue;
            auto it = ref->second.find(c);
            if (it == ref->second.end() || b.hi - b.lo > .18 || it->second.hi - it->second.lo > .18)
                continue;
            double dz = it->second.sum / it->second.n - b.sum / b.n;
            if (std::abs(dz) > .60)
                continue;
            // Spatially separated validation cells do not enter the fit.
            ((c.first / 4 + c.second / 4 * 3) % 5 == 0 ? check : train).push_back(dz);
        }
        double mn = 100, mx = 0, avg = 0;
        for (auto &[_, v] : windows) {
            double percent = 100. * v.first / v.second;
            mn = std::min(mn, percent);
            mx = std::max(mx, percent);
            avg += percent;
        }
        auto prefix = QString::number(id) + ",";
        overlap += prefix + QString::number(bins.size()) + "," + csv(mn) + "," + csv(mx) + "," +
                   csv(avg / windows.size()) + "," + csv(100. * shared / bins.size()) + "\n";
        auto &flight = observations[id];
        vector<double> velocities, heights, rs, ps;
        double bend = NAN;
        for (size_t i = 0; i < flight.size(); i++) {
            auto &a = flight[i];
            heights.push_back(a[4].toDouble());
            rs.push_back(a[5].toDouble());
            ps.push_back(a[6].toDouble());
            if (i) {
                auto &b = flight[i - 1];
                double dt = a[1].toDouble() - b[1].toDouble();
                require(dt > 0, "同一航带轨迹时间须递增");
                velocities.push_back(
                    cv::norm(V(a[2].toDouble() - b[2].toDouble(), a[3].toDouble() - b[3].toDouble(),
                               a[4].toDouble() - b[4].toDouble())) /
                    dt);
            }
        }
        if (flight.size() > 1) {
            auto xy = [](const Array &a) { return V(a[2].toDouble(), a[3].toDouble(), 0); };
            auto start = xy(flight.front()), d = xy(flight.back()) - start;
            if (cv::norm(d) > .01) {
                bend = 0;
                for (auto &a : flight)
                    bend = std::max(bend, cv::norm((xy(a) - start).cross(d)) / cv::norm(d));
            }
        }
        auto extrema = [](auto &v) -> QString {
            if (v.empty())
                return ",";
            auto m = std::minmax_element(v.begin(), v.end());
            return csv(*m.first) + "," + csv(*m.second);
        };
        speed += prefix + distribution(velocities) + "\n";
        altitude += prefix + distribution(heights) + "\n";
        roll += prefix + extrema(rs) + "," + extrema(ps) + "," + csv(bend) + "\n";
        if (id == ref->first)
            continue;
        double dz = NAN, before = NAN, after = NAN;
        if (train.size() >= 32 && check.size() >= 8) {
            auto m = train.begin() + train.size() / 2;
            std::nth_element(train.begin(), m, train.end());
            dz = *m;
            auto rms = [&](double offset) {
                double sum = 0;
                for (auto v : check)
                    sum += (v - offset) * (v - offset);
                return std::sqrt(sum / check.size());
            };
            before = rms(0);
            after = rms(dz);
        }
        bool apply = fit && std::isfinite(after) && after + .002 < before && after < .95 * before &&
                     std::abs(dz) <= .40;
        if (apply) {
            correction[id] = dz;
            ++successes;
        }
        calibration += prefix +
                       QString("%1,%2,%3,").arg(ref->first).arg(train.size()).arg(check.size()) +
                       csv(dz) + "," + csv(before) + "," + csv(after) + "," + (apply ? "1\n" : "0\n");
        if (apply)
            serialized.append(
                Json{{"sourceId", id}, {"dzM", dz}, {"beforeRMS", before}, {"afterRMS", after}});
    }
    if (fit) {
        for (auto &p : s.points)
            if (auto i = correction.find(p.sourceId); i != correction.end())
                p.p[2] += i->second;
        s.stats["航带高程改正数"] = successes;
        if (!successes)
            s.stats["航带精度优化"] = "未改动。重叠、改正幅度或独立检查区改善不足";
    }
    save(path(report, "strip-adjustment.json"),
         {{"reference", ref->first},
          {"applied", serialized},
          {"model", "per-source elevation offsets in metres, not sensor calibration"}});
    writeText(path(report, "Strip_Adjustment.csv"), calibration);
    writeText(path(report, "Flight_Strip_Overlap_Ratio.csv"), overlap);
    s.stats["航线重叠统计"] = "0.5 m 网格，按 10 m 区域汇总";
    if (job.cfg["flightSamples"].toArray().size()) {
        writeText(path(report, "Flight_Strip_Roll_Accuracy.csv"), roll);
        writeText(path(report, "Flight_Strip_Speed_Accuracy.csv"), speed);
        writeText(path(report, "Flight_Strip_Altitude_Accuracy.csv"), altitude);
        s.stats["航线姿态样本"] = job.cfg["flightSamples"].toArray().size();
    } else
        s.stats["航线报告说明"] = "未导入姿态轨迹，未生成姿态、速度和高度统计";
    s.stats["航线报告"] = "report/flight_strip_accuracy";
    s.stats["点云来源航带数"] = int(data.size());
}
} // namespace mg
