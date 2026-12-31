#include "quality.h"
#include "compute.h"
#include <gdal_priv.h>
#include <opencv2/imgproc.hpp>
#include <QBuffer>
#include <QImageReader>
#include <QRegularExpression>
#include <QSettings>
#include <QSysInfo>
#include <QDirIterator>
#include <numeric>
#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace mg {
// Sample the registered cloud in the control-point frame, before output CRS transforms.
// Index the (few) target disks so memory does not scale with the cloud size.
Array laserNeighborhoods(const Scene &s, const Array &rows) {
    if (rows.isEmpty() || s.unit != "m")
        return {};
    constexpr double radius = .20;
    struct Sample {
        V ref;
        qint64 n = 0;
        double mean = 0, m2 = 0, peak = 0;
    };
    vector<Sample> acc;
    std::map<std::pair<double, double>, vector<int>> grid;
    for (auto r : rows) {
        V ref = vec(r.toObject()["known"]) - s.origin;
        double x = std::floor(ref[0] / radius), y = std::floor(ref[1] / radius);
        for (int i = -1; i <= 1; i++)
            for (int j = -1; j <= 1; j++)
                grid[{x + i, y + j}].push_back(int(acc.size()));
        acc.push_back({ref});
    }
    for (const auto &p : s.points) {
        auto it = grid.find({std::floor(p.p[0] / radius), std::floor(p.p[1] / radius)});
        if (it == grid.end())
            continue;
        for (int k : it->second) {
            auto &a = acc[k];
            const V d = p.p - a.ref;
            if (d[0] * d[0] + d[1] * d[1] > radius * radius || !std::isfinite(d[2]))
                continue;
            double offset = d[2] - a.mean;
            a.mean += offset / ++a.n;
            a.m2 += offset * (d[2] - a.mean);
            a.peak = std::max(a.peak, std::abs(d[2]));
        }
    }
    Array result;
    for (auto &a : acc) {
        Json stats{{"n", a.n}, {"radius", radius}};
        if (a.n) {
            double variance = std::max(0., a.m2 / a.n);
            stats["maxAbs"] = a.peak;
            stats["mean"] = a.mean;
            if (a.n > 1)
                stats["std"] = std::sqrt(variance);
            stats["rms"] = std::sqrt(variance + a.mean * a.mean);
        }
        result.append(stats);
    }
    return result;
}
Json laserMetrics(const Scene &s, const Json &cfg) {
    Json result{{"input", qint64(s.points.size())}};
    QMap<int, QPair<double, double>> strips;
    for (const auto &p : s.points) {
        if (!std::isfinite(p.gpsSeconds) || p.gpsSeconds <= 0)
            continue;
        auto it = strips.find(p.sourceId);
        if (it == strips.end())
            strips[p.sourceId] = {p.gpsSeconds, p.gpsSeconds};
        else {
            it.value().first = std::min(it.value().first, p.gpsSeconds);
            it.value().second = std::max(it.value().second, p.gpsSeconds);
        }
    }
    double sum = 0;
    for (auto range : strips)
        sum += range.second - range.first;
    if (sum > 0)
        result["cloudSeconds"] = sum;
    QMap<int, Array> last;
    double travelled = 0, seconds = 0, high = 0;
    int samples = 0;
    for (auto r : cfg["flightSamples"].toArray()) {
        auto a = r.toArray();
        if (a.size() != 7)
            continue;
        int i = a.at(0).toInt();
        auto b = last.value(i);
        high += a.at(4).toDouble();
        samples++;
        if (!b.empty() && a.at(1).toDouble() > b.at(1).toDouble()) {
            seconds += a.at(1).toDouble() - b.at(1).toDouble();
            V d;
            for (int k = 0; k < 3; k++)
                d[k] = a.at(k + 2).toDouble() - b.at(k + 2).toDouble();
            travelled += cv::norm(d);
        }
        last[i] = a;
    }
    if (seconds > 0) {
        result["posSeconds"] = seconds;
        result["speed"] = travelled / seconds;
    }
    if (samples)
        result["altitude"] = high / samples;
    return result;
}
Json qualitySystem() {
    Json info{{"os", QSysInfo::prettyProductName()}};
#ifdef Q_OS_WIN
    QSettings reg("HKEY_LOCAL_MACHINE\\HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0",
                  QSettings::NativeFormat);
    info["cpu"] = reg.value("ProcessorNameString").toString().trimmed();
    MEMORYSTATUSEX mem{};
    mem.dwLength = sizeof(mem);
    if (GlobalMemoryStatusEx(&mem))
        info["ram"] = double(mem.ullTotalPhys) / 1048576;
#else
    QFile cpu("/proc/cpuinfo"), mem("/proc/meminfo");
    if (cpu.open(QIODevice::ReadOnly))
        for (auto line : cpu.readAll().split('\n'))
            if (line.startsWith("model name")) {
                info["cpu"] = QString::fromUtf8(line).section(':', 1).simplified();
                break;
            }
    if (mem.open(QIODevice::ReadOnly)) {
        auto row = mem.readLine().simplified();
        if (row.startsWith("MemTotal:"))
            info["ram"] = row.split(' ').value(1).toDouble() / 1024.;
    }
#endif
    Array devices;
    for (auto &c : hardware().cards)
        devices.append(QString::fromStdString(c.name));
    info["gpu"] = devices;
    return info;
}
Json photoInfo(const QString &file, const Json &exif, bool positioned) {
    auto photo = exif;
    photo["positioned"] = positioned;
    QImageReader reader(file);
    auto dims = reader.size();
    if (dims.isValid()) {
        photo["rawWidth"] = dims.width();
        photo["rawHeight"] = dims.height();
    }
    auto fmt = reader.format();
    if (fmt == "jpeg" || fmt == "jpg") {
        QFile f(file);
        if (f.open(QIODevice::ReadOnly)) {
            auto header = f.read(192 * 1024);
            static const QRegularExpression flag(R"(\bRtkFlag\s*(?:=\s*["']|>)\s*([0-9]+))",
                                                 QRegularExpression::CaseInsensitiveOption);
            auto m = flag.match(QString::fromLatin1(header));
            if (m.hasMatch())
                photo["rtk"] = m.captured(1).toInt();
            // JPEG SOF segment specifies the number of components and their precision.
            const auto *d = reinterpret_cast<const uchar *>(header.constData());
            for (int k = 2; k + 10 < header.size() && d[k] == 255;) {
                int tag = d[k + 1], size = int(d[k + 2]) * 256 + d[k + 3];
                if (size < 2 || tag == 0xda)
                    break;
                if (tag >= 0xc0 && tag <= 0xc3) {
                    photo["color"] = QString("%1 bands, uint%2").arg(int(d[k + 9])).arg(int(d[k + 4]));
                    break;
                }
                k += 2 + size;
            }
        }
    }
    return photo;
}

void positionStatus(const QString &folder, Array &photos, Json &data) {
    QMap<QString, int> states, counts;
    QMap<QString, QString> solutions;
    QSet<QString> ambiguous;
    QDirIterator iter(path(folder, "gnss"), {"exposures.csv"}, QDir::Files,
                      QDirIterator::Subdirectories);
    while (iter.hasNext()) {
        QFile f(iter.next());
        if (!f.open(QIODevice::ReadOnly))
            continue;
        f.readLine();
        while (!f.atEnd()) {
            auto line = QString::fromUtf8(f.readLine());
            int quote = line.lastIndexOf("\",");
            if (quote < 1 || !line.startsWith('"'))
                continue;
            auto key = line.mid(1, quote - 1).replace("\"\"", "\"");
            auto fields = line.mid(quote + 2).split(',');
            bool ok = false;
            int code = fields.value(5).toInt(&ok);
            if (states.contains(key))
                ambiguous.insert(key);
            if (ok)
                states[key] = code;
            solutions[key] = fields.value(6);
        }
    }
    Json codes;
    int positions = 0, known = 0, unknown = 0;
    for (auto v : photos)
        counts[v.toObject()["name"].toString()]++;
    for (int i = 0; i < photos.size(); i++) {
        auto a = photos.at(i).toObject();
        auto key = a["name"].toString();
        if (!ambiguous.contains(key) && counts.value(key) == 1 && states.contains(key)) {
            a["mrk"] = states.value(key);
            if (!a.contains("rtk"))
                a["rtk"] = states.value(key);
            a["ppk"] = solutions.value(key);
        }
        if (a.contains("positioned")) {
            ++known;
            positions += int(a.value("positioned").toBool());
        }
        int code = a.value("rtk").toInt(-1);
        QString status = code == 50   ? "固定解"
                         : code == 34 ? "浮点解"
                         : code == 16 ? "单点解"
                         : code < 0   ? "未记录"
                                      : "其他";
        if (code < 0)
            ++unknown;
        else
            codes[QString::number(code)] = codes.value(QString::number(code)).toInt() + 1;
        a["state"] = status;
        photos[i] = a;
    }
    data["codes"] = codes;
    data["unknown"] = unknown;
    if (known && known == photos.size())
        data["positioned"] = positions;
}

void SensorStats::add(const Frame &f, V p, double x, double y) {
    double du = p[0] - x, dv = p[1] - y;
    int c = std::clamp(int((x + .5) * cols / f.w), 0, cols - 1),
        r = std::clamp(int((y + .5) * rows / f.h), 0, rows - 1);
    auto &b = bins[r * cols + c];
    b.n++;
    b.u += du;
    b.v += dv;
    // Conditional Brown camera information matrix at the saved solution, in
    // rectified pixels. Hold the exterior and tie-point geometry fixed.
    double u = (p[0] - f.cx) / f.focal, v = (p[1] - f.cy) / f.focal;
    double q = u * u + v * v, l = f.focal;
    double a[] = {
        u, 1, 0, l * u * q, l * u * q * q, l * u * q * q * q, 2 * l * u * v, l * (q + 2 * u * u)};
    double d[] = {
        v, 0, 1, l * v * q, l * v * q * q, l * v * q * q * q, l * (q + 2 * v * v), 2 * l * u * v};
    for (int i = 0; i < 8; i++)
        for (int j = 0; j < 8; j++)
            normal(i, j) += a[i] * a[j] + d[i] * d[j];
    squared += du * du + dv * dv;
    n++;
}
Json SensorStats::result(double scale) const {
    Array map;
    for (int i = 0; i < int(bins.size()); ++i) {
        auto &b = bins[i];
        if (b.n)
            map.append(Array{i, b.n, b.u / b.n, b.v / b.n});
    }
    Json result{{"cols", cols}, {"rows", rows}, {"bins", map}, {"n", n}};
    if (n <= 4 || squared <= 0)
        return result;
    cv::Mat normalized(8, 8, CV_64F), inv;
    double units[8];
    for (int i = 0; i < 8; i++) {
        if (!(normal(i, i) > 0))
            return result;
        units[i] = std::sqrt(normal(i, i));
    }
    for (int i = 0; i < 8; i++)
        for (int j = 0; j < 8; j++)
            normalized.at<double>(i, j) = normal(i, j) / (units[i] * units[j]);
    if (cv::invert(normalized, inv, cv::DECOMP_SVD) < 1e-10 || !cv::checkRange(inv))
        return result;
    Array sigmas, corr;
    for (int i = 0; i < 8; i++) {
        if (!(inv.at<double>(i, i) > 0))
            return result;
        sigmas.append(std::sqrt(inv.at<double>(i, i) * squared / (2. * n - 8)) / units[i] *
                      (i < 3 ? scale : 1));
        Array row;
        for (int j = 0; j < 8; j++)
            row.append(std::clamp(
                inv.at<double>(i, j) / std::sqrt(inv.at<double>(i, i) * inv.at<double>(j, j)), -1., 1.));
        corr.append(row);
    }
    result["sigma"] = sigmas;
    result["correlation"] = corr;
    return result;
}
namespace {
QString packImage(const QImage &im, const char *format = "PNG") {
    QByteArray bytes;
    QBuffer buf(&bytes);
    buf.open(QIODevice::WriteOnly);
    if (im.isNull() || !im.save(&buf, format, qstrcmp(format, "PNG") == 0 ? 30 : 91))
        return {};
    return QString::fromLatin1(bytes.toBase64());
}
QRgb ramp(double v, bool height) {
    static const QRgb dem[] = {0xff090096, 0xff073cff, 0xff17c7ff, 0xff83ffeb,
                               0xffc4ff94, 0xfffff26a, 0xffff7825, 0xff9e0f08};
    static const QRgb coverage[] = {0xffe54f1d, 0xffff9f2b, 0xffffe337, 0xffcbff39,
                                    0xff62ec48, 0xff2289bd, 0xff2012e6, 0xffa019fd};
    const auto *lut = height ? dem : coverage;
    double x = std::clamp(v, 0., 1.) * 7;
    int k = std::min(6, int(x));
    auto mix = [&](int a, int b) { return qRound(a + (b - a) * (x - k)); };
    return qRgb(mix(qRed(lut[k]), qRed(lut[k + 1])), mix(qGreen(lut[k]), qGreen(lut[k + 1])),
                mix(qBlue(lut[k]), qBlue(lut[k + 1])));
}
} // namespace
QImage paletteImage(const QImage &values, bool height) {
    QImage im(values.size(), QImage::Format_RGB32);
    for (int y = 0; y < im.height(); y++) {
        auto row = reinterpret_cast<QRgb *>(im.scanLine(y));
        auto src = values.constScanLine(y);
        for (int x = 0; x < im.width(); x++)
            row[x] = src[x] ? ramp((src[x] - 1.) / (height ? 254 : 9), height) : 0xffffffff;
    }
    return im;
}

Json flightMetrics(const Scene &s, const vector<double> &heights, const vector<double> &ranges,
                   const Array &photos, const QStringList &files) {
    Json metrics;
    if (s.cameras.empty())
        return metrics;
    QMap<QString, Json> meta;
    for (int i = 0; i < files.size() && i < photos.size(); ++i)
        meta[files[i]] = photos.at(i).toObject();
    double agl = 0, gsd = 0, dist = 0;
    int n = 0, raw = 0;
    vector<vector<QPointF>> outlines;
    double xmin = 1e100, ymin = xmin, xmax = -xmin, ymax = -xmin;
    for (int i = 0; i < int(s.cameras.size()); ++i) {
        auto &f = s.cameras[i];
        if (!(heights[i] > 0) || !std::isfinite(ranges[i]))
            continue;
        double h = heights[i];
        agl += h;
        dist += ranges[i];
        n++;
        const auto src = meta.value(f.file);
        int edge = std::max(src["rawWidth"].toInt(), src["rawHeight"].toInt());
        if (edge > 0) {
            gsd += h * std::max(f.w, f.h) / (f.focal * edge);
            ++raw;
        }
        vector<QPointF> poly;
        for (Pixel p :
             {Pixel(-.5, -.5), Pixel(f.w - .5, -.5), Pixel(f.w - .5, f.h - .5), Pixel(-.5, f.h - .5)}) {
            auto ray = f.ray(f.correctedPixel(p));
            if (ray[2] >= -1e-5) {
                poly.clear();
                break;
            }
            V q = f.eye - ray * (h / ray[2]);
            if (!std::isfinite(cv::norm(q))) {
                poly.clear();
                break;
            }
            poly.emplace_back(q[0], q[1]);
        }
        if (poly.size() != 4)
            continue;
        for (auto &q : poly) {
            xmin = std::min(xmin, q.x());
            ymin = std::min(ymin, q.y());
            xmax = std::max(xmax, q.x());
            ymax = std::max(ymax, q.y());
        }
        outlines.push_back(poly);
    }
    if (n && s.unit == "m") {
        metrics["height"] = agl / n;
        metrics["distance"] = dist / n;
        if (raw)
            metrics["gsd"] = gsd * 100 / raw;
    }
    metrics["footprints"] = int(outlines.size());
    if (outlines.empty() || !(xmax > xmin && ymax > ymin))
        return metrics;
    double step = std::max(xmax - xmin, ymax - ymin) / 1000;
    cv::Mat1b overlaps(int(std::ceil((ymax - ymin) / step)) + 1,
                       int(std::ceil((xmax - xmin) / step)) + 1, uchar(0));
    for (auto &outline : outlines) {
        vector<cv::Point> pts;
        for (auto &q : outline)
            pts.emplace_back(qRound((q.x() - xmin) / step), qRound((ymax - q.y()) / step));
        auto roi = cv::boundingRect(pts) & cv::Rect(0, 0, overlaps.cols, overlaps.rows);
        if (roi.empty())
            continue;
        cv::Mat1b block(roi.size(), uchar(0));
        for (auto &p : pts)
            p -= roi.tl();
        cv::fillConvexPoly(block, pts, cv::Scalar(1));
        auto view = overlaps(roi);
        cv::add(view, block, view);
    }
    if (s.unit == "m")
        metrics["area"] = cv::countNonZero(overlaps) * step * step / 1e6;
    metrics["overlap"] = packImage(paletteImage(
        QImage(overlaps.data, overlaps.cols, overlaps.rows, overlaps.step, QImage::Format_Grayscale8),
        false));
    return metrics;
}
namespace {
Json mapData(const QString &dir, const Scene &scene, bool gs) {
    Json map = load(path(dir, "quality-2d.json"));
    map["gs"] = gs;
    using Dataset = std::unique_ptr<GDALDataset, decltype(&GDALClose)>;
    auto open = [&](QString name) {
        return Dataset(
            static_cast<GDALDataset *>(GDALOpen(path(dir, name).toUtf8().constData(), GA_ReadOnly)),
            GDALClose);
    };
    auto dom = open("DOM.tif");
    if (!dom || dom->GetRasterCount() < 3)
        return {};
    int nx = dom->GetRasterXSize(), ny = dom->GetRasterYSize();
    if (nx <= 0 || ny <= 0)
        return {};
    double k = std::max(1., std::max(nx, ny) / 1050.);
    int w = std::max(1, qRound(nx / k)), h = std::max(1, qRound(ny / k));
    QImage image(w, h, QImage::Format_RGB888);
    if (image.isNull() || dom->RasterIO(GF_Read, 0, 0, nx, ny, image.bits(), w, h, GDT_Byte, 3, nullptr,
                                        3, image.bytesPerLine(), 1, nullptr) != CE_None)
        return {};
    map["size"] = QString("%1 × %2").arg(nx).arg(ny);
    double gt[6];
    bool geo = dom->GetGeoTransform(gt) == CE_None;
    if (geo && scene.unit == "m")
        map["gsd"] = std::hypot(gt[1], gt[4]);
    if (!QFileInfo::exists(path(dir, "DSM.tif"))) {
        map["ortho"] = packImage(image, "JPEG");
        return map;
    }
    auto ds = open("DSM.tif");
    if (!ds || ds->GetRasterCount() == 0 || ds->GetRasterXSize() != nx || ds->GetRasterYSize() != ny) {
        map["ortho"] = packImage(image, "JPEG");
        return map;
    }
    vector<float> z(w * h);
    auto band = ds->GetRasterBand(1);
    int set = 0;
    auto noData = band->GetNoDataValue(&set);
    if (band->RasterIO(GF_Read, 0, 0, nx, ny, z.data(), w, h, GDT_Float32, 0, 0, nullptr) != CE_None)
        return map;
    auto valid = [&](float a) { return std::isfinite(a) && (!set || a != noData); };
    double lo = 1e100, hi = -lo;
    for (auto value : z)
        if (valid(value)) {
            lo = std::min(lo, double(value));
            hi = std::max(hi, double(value));
        }
    if (hi < lo)
        return map;
    QImage relief(w, h, QImage::Format_Grayscale8);
    int peak = 0;
    // Bound work on large batches while keeping the projection count exact
    // at each sampled map pixel. Camera centres and DSM share the output frame.
    int stride =
        std::max(1, int(std::ceil(std::sqrt(double(w) * h * scene.cameras.size() / 60000000.))));
    QImage over((w + stride - 1) / stride, (h + stride - 1) / stride, QImage::Format_Grayscale8);
    over.fill(0);
    relief.fill(0);
    for (int y = 0; y < h; y++) {
        auto pix = image.scanLine(y);
        auto height = relief.scanLine(y);
        for (int x = 0; x < w; x++) {
            double v = z[y * w + x];
            if (!valid(v)) {
                pix[x * 3] = pix[x * 3 + 1] = pix[x * 3 + 2] = 255;
                continue;
            }
            height[x] = 1 + qRound(254 * (v - lo) / std::max(1e-10, hi - lo));
            if (!geo || x % stride || y % stride)
                continue;
            double a = (x + .5) * nx / w, b = (y + .5) * ny / h;
            auto pos = V(gt[0] + gt[1] * a + gt[2] * b, gt[3] + gt[4] * a + gt[5] * b, v) - scene.origin;
            int count = 0;
            for (auto &f : scene.cameras) {
                auto p = f.project(pos);
                if (p[2] <= 0)
                    continue;
                auto xy = f.rawPixel({p[0], p[1]});
                if (xy.x >= -.5 && xy.x < f.w - .5 && xy.y >= -.5 && xy.y < f.h - .5)
                    count++;
            }
            peak = std::max(peak, count);
            over.scanLine(y / stride)[x / stride] = uchar(std::min(count, 255));
        }
    }
    if (peak) {
        map["peak"] = peak;
        map["overlap"] = packImage(paletteImage(over, false));
    }
    map["min"] = lo;
    map["max"] = hi;
    map["surface"] = packImage(paletteImage(relief, true));
    map["ortho"] = packImage(image, "JPEG");
    return map;
}
} // namespace
Json productMetrics(const QString &folder, const Scene &s, const Json &cfg) {
    GDALAllRegister();
    Array maps, outputs;
    for (bool gs : {false, true}) {
        auto sub = gs ? path(folder, "3dgs/3dgs_dom_tif") : folder;
        if (!QFileInfo::exists(path(sub, "DOM.tif")))
            continue;
        auto m = mapData(sub, s, gs);
        if (!m.empty())
            maps.append(m);
    }
    for (auto file : {"at.xml",
                      "sparse.ply",
                      "cloud.ply",
                      "cloud.las",
                      "cloud.laz",
                      "cloud.pcd",
                      "cloud.s3mb",
                      "surface.obj",
                      "surface.ply",
                      "surface.fbx",
                      "surface.osgb",
                      "surface.s3mb",
                      "surface.slpk",
                      "mesh_b3dm/tileset.json",
                      "tileset.json",
                      "3dgs/3dgs_mgs/model.mgs",
                      "3dgs/3dgs_ply/model.ply",
                      "3dgs/3dgs_pc_las/centers.las",
                      "3dgs/3dgs_3dtiles/tileset.json",
                      "3dgs/3dgs_pc_pnts/tileset.json",
                      "3dgs/3dgs_dom_tif/DOM.tif",
                      "DOM.tif",
                      "DSM.tif",
                      "DEM.tif",
                      "terrain.obj",
                      "contours.geojson"}) {
        QFileInfo f(path(folder, file));
        if (f.isFile())
            outputs.append(Json{{"file", file}, {"bytes", f.size()}});
    }
    Json result{{"maps", maps}, {"outputs", outputs}, {"meshInfo", load(path(folder, "mesh.json"))}};
    const QImage preview(path(folder, "3dgs/preview.png"));
    if (!preview.isNull())
        result["gsPreview"] =
            packImage(preview.scaled(840, 500, Qt::KeepAspectRatio, Qt::SmoothTransformation), "JPEG");
    for (auto k :
         {"type",         "fine",     "xml",         "gps",        "gcpUsePos",     "bundle",
          "refineFocal",  "mapScene", "meshQuality", "resolution", "orbit",         "dense",
          "gs",           "gsDom",    "water",       "retain",     "meshEdge",      "meshBlocks",
          "atOnly",       "ppk",      "cloudBlocks", "stripFit",   "balanceStrips", "workers",
          "pc",           "dem",      "dom",         "mesh",       "backend",       "groundTolerance",
          "groundRadius", "density",  "spacing",     "smoothing",  "laserFit",      "demGsd",
          "ground",       "denoise"})
        if (cfg.contains(k))
            result[k] = cfg.value(k);
    return result;
}
} // namespace mg
