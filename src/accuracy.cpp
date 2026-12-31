#include "accuracy.h"
#include "quality.h"
#include <numeric>
#include <QDataStream>
#include <QTextStream>
#include <QFileInfo>
#include <algorithm>
#include <cmath>

namespace mg {
namespace {
bool triple(QJsonValue v) {
    auto a = v.toArray();
    if (a.size() != 3)
        return false;
    for (auto k : a)
        if (!std::isfinite(k.toDouble(NAN)))
            return false;
    return true;
}
double median(vector<double> &v) {
    if (v.empty())
        return NAN;
    auto it = v.begin() + v.size() / 2;
    std::nth_element(v.begin(), it, v.end());
    return v.size() % 2 ? *it : (*it + *std::max_element(v.begin(), it)) * .5;
}
QString basename(QString name) {
    return name.replace('\\', '/').section('/', -1);
}
QStringList parseLine(const QString &line) {
    QStringList fields;
    QString field;
    bool quoted = false;
    for (int i = 0; i < line.size(); ++i) {
        auto c = line[i];
        if (c == '"') {
            if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
                field += c;
                ++i;
            } else
                quoted = !quoted;
        } else if (c == ',' && !quoted) {
            fields.append(field);
            field.clear();
        } else
            field += c;
    }
    fields.append(field);
    return quoted ? QStringList{} : fields;
}
Array readTable(QString file, bool camera) {
    QFile src(file);
    if (!src.open(QIODevice::ReadOnly | QIODevice::Text))
        return {};
    QTextStream in(&src);
    auto columns = parseLine(in.readLine());
    Array data;
    while (!in.atEnd()) {
        auto row = parseLine(in.readLine());
        auto read = [&](QString key) { return row.value(columns.indexOf(key)); };
        auto num = [&](QString key) -> QJsonValue {
            bool ok = false;
            double value = read(key).toDouble(&ok);
            return ok && std::isfinite(value) ? QJsonValue(value) : QJsonValue(QJsonValue::Null);
        };
        QString name = read(camera ? "photo" : "name");
        if (row.isEmpty() || (camera && read("located").isEmpty()))
            continue;
        Json rec{{"name", name}};
        Array delta{num("dx_m"), num("dy_m"), num("dz_m")};
        if (triple(delta))
            rec["delta"] = delta;
        if (camera) {
            rec["located"] = read("located") == "1";
            rec["rejected"] = read("pos_rejected") == "1";
            rec["model"] = read("model");
            Array xyz{num("X"), num("Y"), num("Z")};
            if (triple(xyz))
                rec["position"] = xyz;
            for (auto key : {"width", "height", "focal_px", "cx_px", "cy_px"})
                rec[key] = num(key);
        } else {
            if (read("role") != "check" && read("role") != "control")
                continue;
            rec["check"] = read("role") == "check";
            rec["n"] = num("views");
            rec["rms"] = num("rms_px");
        }
        data.append(rec);
    }
    return data;
}
void errors(Json &rec) {
    if (!triple(rec.value("delta")))
        return;
    auto d = vec(rec["delta"]);
    rec["h"] = std::hypot(d[0], d[1]);
    rec["error"] = cv::norm(d);
    if (triple(rec.value("reference")))
        rec["estimated"] = arr(vec(rec["reference"]) + d);
}
struct PixelStats {
    int count = 0;
    double sum = 0, peak = 0;
    void add(double err) {
        ++count;
        sum += err * err;
        peak = std::max(peak, err);
    }
    Json json() const {
        if (!count)
            return {};
        return {{"n", count}, {"rms", std::sqrt(sum / count)}, {"max", peak}};
    }
};
// Use exactly the measured, rectified image coordinates at AT resolution.
// Fail closed on missing or incompatible observations from older batches.
Json imageErrors(const QString &folder, const Scene &scene, QMap<QString, Json> &byPhoto, Json &report,
                 const Array &photos, const QStringList &files, const Json &cfg) {
    QMap<QString, Json> info;
    for (int i = 0; i < photos.size() && i < files.size(); i++)
        info[files[i]] = photos.at(i).toObject();
    Array groups;
    QMap<QString, int> groupIndex;
    vector<int> index;
    for (auto &f : scene.cameras) {
        require(f.w > 0 && f.h > 0 && f.focal > 0 && std::isfinite(f.focal),
                "相机参数无效，无法统计像面误差");
        auto item = info.value(f.file);
        QString name = item.value("model").toString();
        if (name.isEmpty())
            name = "未识别相机";
        int width = item.value("rawWidth").toInt(f.w), height = item.value("rawHeight").toInt(f.h);
        double factor = double(std::max(width, height)) / std::max(f.w, f.h);
        QString key = QStringList{name,
                                  item.value("bodySerial").toString(),
                                  item.value("lensSerial").toString(),
                                  item.value("lens").toString(),
                                  QString::number(width),
                                  QString::number(height),
                                  QString::number(f.focal, 'g', 10)}
                          .join('|');
        if (!groupIndex.contains(key)) {
            groupIndex[key] = groups.size();
            const auto &d = f.distortion;
            double start = scene.stats[name + " 焦距 / 长边"].toDouble(NAN) * std::max(f.w, f.h);
            if (f.calibratedFocal > 0)
                start = f.calibratedFocal;
            if (!std::isfinite(start)) {
                double multiplier = scene.stats["焦距优化倍率"].toDouble(1) *
                                    scene.stats["像控点焦距优化倍率"].toDouble(1);
                if (multiplier > 0)
                    start = f.focal / multiplier;
            }
            auto params = [&](double focal) {
                return Array{focal * factor,
                             (f.cx + .5) * width / f.w - .5,
                             (f.cy + .5) * height / f.h - .5,
                             d[0],
                             d[1],
                             d[4],
                             d[2],
                             d[3]};
            };
            groups.append(Json{
                {"name", name},
                {"serial", item.value("bodySerial")},
                {"lensSerial", item.value("lensSerial")},
                {"lens", item.value("lens")},
                {"w", width},
                {"h", height},
                {"workW", f.w},
                {"workH", f.h},
                {"raw", item.contains("rawWidth")},
                {"initial", params(start)},
                {"final", params(f.focal)},
                {"scale", factor},
                {"precalibrated", cfg["lenses"].toObject().contains(name) || f.calibratedFocal > 0}});
        }
        int i = groupIndex[key];
        auto group = groups.at(i).toObject();
        group["count"] = group.value("count").toInt() + 1;
        groups[i] = group;
        index.push_back(i);
    }
    report["sensors"] = groups;
    QFile observations(path(folder, "observations.bin"));
    if (scene.cameras.empty() || !observations.open(QIODevice::ReadOnly) || !observations.size())
        return {};
    QDataStream in(&observations);
    in.setFloatingPointPrecision(QDataStream::SinglePrecision);
    quint32 version = 0, cameras = 0;
    in >> version >> cameras;
    require(version == 0x4d475301 && cameras == scene.cameras.size(),
            "影像观测版本或相机数量与空三不一致");
    const auto cloud = readCloud(path(folder, "sparse.ply"));
    vector<PixelStats> per(cameras);
    vector<SensorStats> sensors(groups.size());
    vector<vector<double>> heights(cameras), ranges(cameras);
    vector<int> parent(cameras);
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](int i) {
        while (i != parent[i]) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    };
    vector<double> dist;
    PixelStats all;
    int bands[5] = {};
    for (const auto &p : cloud.points) {
        quint32 n = 0;
        in >> n;
        require(n >= 2 && n <= cameras, "同名点观测记录不完整");
        int previous = -1;
        for (quint32 k = 0; k < n; ++k) {
            qint32 i = -1;
            float x = 0, y = 0;
            in >> i >> x >> y;
            require(in.status() == QDataStream::Ok && i > previous && i < int(cameras),
                    "照片索引与空三不一致");
            if (previous >= 0)
                parent[root(i)] = root(previous);
            previous = i;
            auto q = scene.cameras[i].project(p.p);
            double e = std::hypot(q[0] - x, q[1] - y);
            require(q[2] > 0 && std::isfinite(e), "重投影无效");
            per[i].add(e);
            const auto &f = scene.cameras[i];
            sensors[index[i]].add(f, q, x, y);
            heights[i].push_back(f.eye[2] - p.p[2]);
            ranges[i].push_back(cv::norm(f.eye - p.p));
            all.add(e);
            dist.push_back(e);
            ++bands[e < .25 ? 0 : e < .5 ? 1 : e < 1 ? 2 : e < 2 ? 3 : 4];
        }
    }
    require(in.atEnd() && all.count > 0, "观测数与稀疏点云不一致");
    QMap<int, int> regions;
    vector<double> h(cameras), distances(cameras);
    int largest = 0;
    for (int i = 0; i < int(cameras); i++) {
        largest = std::max(largest, ++regions[root(i)]);
        byPhoto[scene.cameras[i].file] = per[i].json();
        h[i] = median(heights[i]);
        distances[i] = median(ranges[i]);
    }
    for (int j = 0; j < groups.size(); ++j) {
        auto group = groups.at(j).toObject();
        group["field"] = sensors[j].result(group.value("scale").toDouble());
        groups[j] = group;
    }
    report["sensors"] = groups;
    report["flight"] = flightMetrics(scene, h, distances, photos, files);
    Json result = all.json();
    result["components"] = regions.size();
    result["largest"] = largest;
    result["tracks"] = qint64(cloud.points.size());
    auto quantile = [&](double prob) {
        auto idx = size_t(std::ceil(prob * dist.size())) - 1;
        std::nth_element(dist.begin(), dist.begin() + idx, dist.end());
        return dist[idx];
    };
    result["p50"] = quantile(.5);
    result["p95"] = quantile(.95);
    result["bands"] = Array{bands[0], bands[1], bands[2], bands[3], bands[4]};
    return result;
}
void markDetails(Json &p, const Json &input, const QMap<QString, Frame> &poses, const QStringList &files,
                 const Scene &s, const Json &local) {
    if (!triple(p.value("estimated")) || input.isEmpty())
        return;
    V measured = vec(p["estimated"]);
    if (!local.isEmpty()) {
        double a = local["rotationCCW"].toDouble() * CV_PI / 180.;
        double c = std::cos(a), b = std::sin(a);
        measured = M(c, -b, 0, b, c, 0, 0, 0, 1) * (measured - vec(local["sourceOrigin"])) +
                   vec(local["localOrigin"]);
    }
    int visible = 0;
    for (const auto &f : poses) {
        auto q = f.project(measured - s.origin);
        if (q[2] <= 0)
            continue;
        auto xy = f.rawPixel({q[0], q[1]});
        if (xy.x >= -.5 && xy.y >= -.5 && xy.x < f.w - .5 && xy.y < f.h - .5)
            ++visible;
    }
    if (!poses.empty())
        p["visible"] = visible;
    double miss = 0;
    auto uv = input["uv"].toObject();
    p["marked"] = uv.size();
    auto automatic = input["automatic"].toObject();
    Array marks;
    double largest = -1;
    for (auto it = uv.constBegin(); it != uv.constEnd(); ++it) {
        bool valid = false;
        int id = it.key().toInt(&valid);
        auto file = files.value(id);
        auto f = poses.constFind(file);
        auto pair = it.value().toArray();
        if (!valid || f == poses.constEnd() || pair.size() != 2)
            continue;
        auto pix = f->correctedPixel(
            {pair.at(0).toDouble(NAN) * f->w - .5, pair.at(1).toDouble(NAN) * f->h - .5});
        auto xy = f->project(measured - s.origin);
        auto error = std::hypot(xy[0] - pix.x, xy[1] - pix.y);
        if (!std::isfinite(error) || xy[2] <= 0)
            continue;
        Json sample{{"photo", basename(file)},
                    {"error", error},
                    {"auto", automatic.contains(it.key())},
                    {"dx", xy[0] - pix.x},
                    {"dy", xy[1] - pix.y}};
        V ray = f->ray(pix);
        auto cross = (measured - s.origin - f->eye).cross(ray);
        double metres = cv::norm(cross) / cv::norm(ray);
        miss += metres * metres;
        sample["rayDistance"] = metres;
        marks.append(sample);
        if (error > largest) {
            largest = error;
            p["worst"] = sample;
        }
    }
    p["marks"] = marks;
    if (marks.size() >= 2 && marks.size() == p.value("n").toInt() && s.unit == "m")
        p["intersection"] = std::sqrt(miss / marks.size());
}
} // namespace

V surveyPosition(V p, const Json &frame) {
    if (frame.isEmpty())
        return p;
    double a = frame["rotationCCW"].toDouble() * CV_PI / 180.;
    double c = std::cos(a), s = std::sin(a);
    return M(c, s, 0, -s, c, 0, 0, 0, 1) * (p - vec(frame["localOrigin"])) + vec(frame["sourceOrigin"]);
}

Json errorSummary(const Array &records) {
    int n = 0;
    V bias{}, square{};
    double maxH = -1, maxZ = -1, max3 = -1;
    QString nameH, nameZ, name3;
    vector<double> values[6];
    for (auto value : records) {
        auto p = value.toObject();
        if (!triple(p.value("delta")))
            continue;
        auto d = vec(p["delta"]);
        auto name = p["name"].toString();
        ++n;
        bias += d;
        square += d.mul(d);
        double h = std::hypot(d[0], d[1]), z = std::abs(d[2]), r = cv::norm(d);
        for (int i = 0; i < 3; i++)
            values[i].push_back(d[i]);
        values[3].push_back(h);
        values[4].push_back(z);
        values[5].push_back(r);
        if (h > maxH) {
            maxH = h;
            nameH = name;
        }
        if (z > maxZ) {
            maxZ = z;
            nameZ = name;
        }
        if (r > max3) {
            max3 = r;
            name3 = name;
        }
    }
    if (!n)
        return {{"n", 0}};
    Array med;
    for (auto &v : values)
        med.append(median(v));
    square /= double(n);
    return {{"n", n},
            {"bias", arr(bias / double(n))},
            {"median", med},
            {"x", std::sqrt(square[0])},
            {"y", std::sqrt(square[1])},
            {"z", std::sqrt(square[2])},
            {"h", std::sqrt(square[0] + square[1])},
            {"xyz", std::sqrt(square[0] + square[1] + square[2])},
            {"maxH", maxH},
            {"maxZ", maxZ},
            {"max3", max3},
            {"nameH", nameH},
            {"nameZ", nameZ},
            {"name3", name3}};
}

Json accuracyData(const QString &folder, const Json &stats) {
    const auto existing = load(path(folder, "accuracy.json"));
    const bool same = existing["batch"] == stats["任务标识"] && !stats["任务标识"].toString().isEmpty();
    if (same && existing["schema"].toInt() == 2 && existing["check"].isObject() &&
        existing["control"].isObject() && existing["pos"].isObject() &&
        !stats["任务标识"].toString().isEmpty())
        return existing;
    const auto cfg = load(path(folder, "settings.json"));
    if (cfg["type"].toInt() == 1 &&
        (stats.contains("输入点云文件") || QFileInfo::exists(path(folder, "laser-control.csv")))) {
        Scene scene;
        restore(scene, load(path(folder, "scene.json")));
        auto context = load(path(folder, "report-context.json"));
        Array points, checks, controls;
        auto rows = cfg["laserControl"].toArray();
        QFile f(path(folder, "laser-control.csv"));
        if (f.open(QIODevice::ReadOnly)) {
            f.readLine();
            while (!f.atEnd()) {
                auto fields = parseLine(QString::fromUtf8(f.readLine()).trimmed());
                if (fields.size() != 6 || (fields[1] != "check" && fields[1] != "control"))
                    continue;
                int i = fields[0].toInt() - 1;
                const auto ref = rows.at(i).toObject();
                Array d;
                for (int k = 2; k <= 4; ++k) {
                    bool ok = false;
                    double v = fields[k].toDouble(&ok);
                    if (ok && std::isfinite(v))
                        d.append(v);
                }
                Json rec{{"name", ref["name"].toString(fields[0])},
                         {"check", fields[1] == "check"},
                         {"reference", ref["known"]},
                         {"delta", d}};
                rec["sample"] = context["laser"].toObject()["samples"].toArray().at(i);
                errors(rec);
                points.append(rec);
                (fields[1] == "check" ? checks : controls).append(rec);
            }
        }
        int expected = 0;
        for (auto row : rows)
            expected += row.toObject()["check"].toBool() ? 1 : 0;
        return {{"schema", 2},
                {"batch", stats["任务标识"]},
                {"frame", stats["坐标系"]},
                {"laser", true},
                {"check", errorSummary(checks)},
                {"control", errorSummary(controls)},
                {"points", points},
                {"pos", Json{{"n", 0}}},
                {"context", context},
                {"products", productMetrics(folder, scene, cfg)},
                {"incompleteChecks", errorSummary(checks)["n"].toInt() != expected}};
    }
    if (cfg["type"].toInt() != 0 || (!stats.contains("已定位相机") && !stats.contains("控制点数量") &&
                                     !QFileInfo::exists(path(folder, "control.json")) &&
                                     !QFileInfo::exists(path(folder, "cameras.csv"))))
        return {};
    Json report{{"schema", 2}, {"batch", stats["任务标识"]}};
    const auto context = load(path(folder, "report-context.json"));
    report["context"] = context;
    auto files = cfg["photos"].toVariant().toStringList();
    auto photos = load(path(folder, "capture.json"))["photos"].toArray();
    Array cameras = readTable(path(folder, "cameras.csv"), true), pos;
    if (cameras.isEmpty() && same)
        cameras = existing["cameras"].toArray();
    if (photos.empty())
        photos = cameras;
    Array warnings;
    const auto local = stats["任意坐标系基准"].toObject();
    Scene scene;
    QMap<QString, Json> perCamera;
    try {
        restore(scene, load(path(folder, "at.json")));
        if (files.empty())
            for (auto &f : scene.cameras)
                files.append(f.file);
        report["tie"] = imageErrors(folder, scene, perCamera, report, photos, files, cfg);
    } catch (const std::exception &e) {
        warnings.append("无法复算逐片重投影误差 · " + QString::fromUtf8(e.what()));
    }
    const int epsg = local["sourceEPSG"].toInt(scene.epsg ? scene.epsg : cfg["epsg"].toInt());
    const int vertical =
        local["sourceVertical"].toInt(stats["输出垂直 EPSG"].toInt(cfg["verticalOut"].toInt()));
    report["frame"] = epsg ? QString("EPSG %1").arg(epsg) +
                                 (vertical ? QString(" / 高程 EPSG %1").arg(vertical) : QString())
                      : cfg["gcp"].toArray().isEmpty() ? QString("局部模型坐标系")
                                                       : QString("像控点所在坐标系");
    if (same && report.value("tie").toObject().isEmpty())
        report["tie"] = existing["tie"];
    report["products"] = productMetrics(folder, scene, cfg);
    QMap<QString, Frame> poses;
    for (const auto &f : scene.cameras)
        poses.insert(f.file, f);
    Array source = load(path(folder, "control.json"))["points"].toArray();
    if (source.empty())
        source = readTable(path(folder, "control.csv"), false);
    if (source.empty() && same)
        source = existing["points"].toArray();
    auto gcp = cfg["gcp"].toArray();
    Array controls, checks;
    for (int i = 0; i < source.size(); ++i) {
        auto p = source.at(i).toObject();
        if (!p.value("check").isBool()) {
            report["incompleteChecks"] = true;
            warnings.append("已忽略类型不明的地面点记录。");
            continue;
        }
        auto input = i < gcp.size() ? gcp.at(i).toObject() : Json{};
        if (input.value("name").toString() != p.value("name").toString() ||
            input.value("check").toBool() != p.value("check").toBool())
            input = {};
        if (!triple(p.value("reference")) && triple(input.value("xyz")))
            p["reference"] = input["xyz"];
        if (p["name"].toString().isEmpty())
            p["name"] = QString("P%1").arg(i + 1);
        errors(p);
        if (!input.empty()) {
            p["sigmaXY"] = input.value("sigmaXY");
            p["sigmaZ"] = input.value("sigmaZ");
            markDetails(p, input, poses, files, scene, local);
            if (p.value("marks").toArray().size() != p.value("n").toInt())
                report["incompleteMarks"] = true;
        } else
            report["incompleteMarks"] = true;
        (p["check"].toBool() ? checks : controls).append(p);
    }
    if (report.value("incompleteMarks").toBool())
        warnings.append("部分刺点缺少可匹配的影像或相机参数，仅列出可复算的像面偏差。");
    auto combined = controls;
    for (auto item : checks)
        combined.append(item);
    report["points"] = combined;
    report["control"] = errorSummary(controls);
    report["check"] = errorSummary(checks);
    for (auto key : {"控制点", "检查点"}) {
        const auto summary = report[QString(key) == "控制点" ? "control" : "check"].toObject();
        auto n = summary["n"].toInt();
        int rows = QString(key) == "控制点" ? controls.size() : checks.size();
        auto expected = stats.value(QString(key) + "数量").toInt(rows);
        if ((n != expected || n != rows) && QString(key) == "检查点")
            report["incompleteChecks"] = true;
        if (n != expected || n != rows)
            warnings.append(QString("%1共 %2 个，明细 %3 条，有效三轴残差 %4 条。")
                                .arg(key)
                                .arg(expected)
                                .arg(rows)
                                .arg(n));
    }

    if (cameras.empty()) {
        for (auto file : files)
            cameras.append(Json{{"name", basename(file)}, {"located", poses.contains(file)}});
    }
    const auto savedPos = cfg["pos"].toObject();
    int rejected = 0, missing = 0, unlocated = 0;
    for (int i = 0; i < cameras.size(); ++i) {
        auto rec = cameras.at(i).toObject();
        if (i < photos.size()) {
            const auto capture = photos.at(i).toObject();
            for (auto k : {"rawWidth", "rawHeight", "rtk", "color", "positioned", "model"})
                if (capture.contains(k))
                    rec[k] = capture[k];
        }
        auto file = files.value(i);
        auto f = poses.constFind(file);
        if (f != poses.constEnd() && basename(file) == rec["name"].toString() &&
            rec["located"].toBool()) {
            V absolute = f->eye + scene.origin;
            rec["position"] = arr(absolute);
            if (perCamera.contains(file))
                rec["tie"] = perCamera.value(file);
            rec["width"] = f->w;
            rec["height"] = f->h;
            rec["focal_px"] = f->focal;
            // Prior batches did not export POS residuals after a change to
            // local axes. Only recover them from compatible, saved priors.
            if (!triple(rec.value("delta")) && epsg && !vertical && cfg["gps"].toBool(true) &&
                triple(savedPos.value(file))) {
                try {
                    V d = surveyPosition(absolute, local) - projectGPS(vec(savedPos[file]), epsg);
                    d[2] -= cfg["dz"].toDouble();
                    rec["delta"] = arr(d);
                } catch (const std::exception &) {
                }
            }
        }
        if (triple(rec.value("position")))
            rec["position"] = arr(surveyPosition(vec(rec["position"]), local));
        if (stats["排除定位先验的影像"].toArray().contains(rec["name"]))
            rec["rejected"] = true;
        errors(rec);
        if (!rec["located"].toBool())
            ++unlocated;
        else if (rec["rejected"].toBool())
            ++rejected;
        else if (triple(rec.value("delta")))
            pos.append(rec);
        else
            ++missing;
        cameras[i] = rec;
    }
    positionStatus(folder, cameras, report);
    report["pos"] = errorSummary(pos);
    report["cameras"] = cameras;
    report["unlocated"] = unlocated;
    report["excluded"] = rejected;
    report["missing"] = missing;
    report["warnings"] = warnings;
    return report;
}

QString assessment(const Json &data, AccuracyLimits limits) {
    const auto s = data["check"].toObject();
    int n = s["n"].toInt();
    if (!n)
        return "缺少独立检查点残差，无法评定成果的外部定位精度。";
    if (data.value("incompleteChecks").toBool())
        return "检查点残差不完整，仅统计有效样本，未作限差比较。";
    QStringList parts;
    auto compare = [&](QString name, double value, double limit) {
        if (limit > 0) {
            const auto threshold = QString::number(limit, 'g', 9);
            parts << QString("%1 %2 %3 m（%4）")
                         .arg(name, value <= limit ? "≤" : ">", threshold,
                              value <= limit ? "限内" : "超限");
        }
    };
    compare("平面", s["h"].toDouble(), limits.horizontal);
    compare("高程", s["z"].toDouble(), limits.vertical);
    return QString("独立检查点 %1 个").arg(n) +
           (parts.empty() ? "，未设置 RMSE 限值。" : "  ·  RMSE  " + parts.join("，"));
}
} // namespace mg
