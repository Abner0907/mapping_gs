#include "core.h"
#include <QSaveFile>
#include <QDataStream>
#include <QRegularExpression>
#include <libexif/exif-data.h>
#include <QImageReader>
#include <QtEndian>
#include <libheif/heif.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <ogr_spatialref.h>
#include <cmath>
#include <cstring>

namespace mg {
Json load(const QString &name) {
    QFile f(name);
    if (!f.open(QFile::ReadOnly))
        return {};
    return QJsonDocument::fromJson(f.readAll()).object();
}
void save(const QString &name, Json obj) {
    QSaveFile f(name);
    auto bytes = QJsonDocument(obj).toJson();
    require(f.open(QFile::WriteOnly) && f.write(bytes) == bytes.size() && f.commit(),
            "无法保存 " + name);
}
Frame Frame::scaled(double k) const {
    Frame r = *this;
    r.focal *= k;
    r.calibratedFocal *= k;
    r.rowDrift *= k;
    r.cx = (cx + .5) * k - .5;
    r.cy = (cy + .5) * k - .5;
    r.w = qRound(w * k);
    r.h = qRound(h * k);
    return r;
}
// Forward map in pixel-centre coordinates, identical to View::pixel in solve.
// Drift is the total displacement over one frame readout at the AT resolution.
Pixel Frame::correctedPixel(Pixel raw) const {
    if (calibratedFocal > 0) {
        auto matrix = K();
        matrix(0, 0) = matrix(1, 1) = calibratedFocal;
        vector<Pixel> output;
        cv::undistortPoints(vector<Pixel>{raw}, output, matrix, distortion, cv::noArray(), matrix);
        raw = output.at(0);
    }
    return raw - rowDrift * ((raw.y + .5) / std::max(1, h) - .5);
}
Pixel Frame::rawPixel(Pixel p) const {
    const double t = ((p.y + .5) - .5 * h) / std::max(1., h - rowDrift.y);
    p += rowDrift * t;
    if (calibratedFocal <= 0)
        return p;
    double x = (p.x - cx) / calibratedFocal, y = (p.y - cy) / calibratedFocal, r = x * x + y * y;
    const auto &d = distortion;
    double scale = 1 + r * (d[0] + r * (d[1] + r * d[4]));
    return {cx + calibratedFocal * (x * scale + 2 * d[2] * x * y + d[3] * (r + 2 * x * x)),
            cy + calibratedFocal * (y * scale + 2 * d[3] * x * y + d[2] * (r + 2 * y * y))};
}
cv::Mat Frame::rectify(const cv::Mat &source) const {
    cv::Mat image = source;
    if (calibratedFocal > 0) {
        require(w > 0 && h > 0 && std::isfinite(calibratedFocal) && cv::norm(distortion) < 6,
                "镜头标定错误");
        double x = double(source.cols) / w, y = double(source.rows) / h;
        M input(calibratedFocal * x, 0, (cx + .5) * x - .5, 0, calibratedFocal * y, (cy + .5) * y - .5,
                0, 0, 1);
        cv::Mat result;
        cv::undistort(source, result, input, distortion, input);
        image = result;
    }
    if (!rowDrift.x && !rowDrift.y)
        return image;
    require(!image.empty() && w > 0 && h > 0 && std::isfinite(cv::norm(rowDrift)) &&
                std::abs(rowDrift.y) < h * .5 && std::abs(rowDrift.x) < w * .5,
            "无效的滚动快门参数");
    auto delta = Pixel(rowDrift.x * image.cols / w, rowDrift.y * image.rows / h);
    double offset = .5 - .5 / image.rows;
    cv::Matx23d correction(1., -delta.x / image.rows, offset * delta.x, 0., 1. - delta.y / image.rows,
                           offset * delta.y);
    cv::Mat result;
    cv::warpAffine(image, result, correction, image.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    return result;
}
M Ellipsoid::covariance() const {
    M a = orientation.toRotMat3x3();
    return a * M::diag(radius.mul(radius)) * a.t();
}
std::pair<V, V> Scene::bounds() const {
    require(!points.empty(), "点集为空");
    V lo = points.front().p, hi = lo;
    auto count = previewBegin ? std::min(previewBegin, points.size()) : points.size();
    for (size_t i = 0; i < count; ++i)
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], points[i].p[k]);
            hi[k] = std::max(hi[k], points[i].p[k]);
        }
    return {lo, hi};
}
void Scene::clip(QPolygonF poly) {
    if (poly.size() < 3)
        return;
    points.erase(
        std::remove_if(points.begin(), points.end(),
                       [&](auto &p) { return !poly.containsPoint({p.p[0], p.p[1]}, Qt::OddEvenFill); }),
        points.end());
    require(!points.empty(), "兴趣区域内没有点，请重置 ROI");
}
Json metadata(const Scene &s) {
    Array cams;
    for (auto &f : s.cameras) {
        Array a;
        for (double x : f.axes.val)
            a.append(x);
        Json camera{{"photo", f.file}, {"width", f.w}, {"height", f.h}, {"center", arr(f.eye)},
                    {"R", a},          {"f", f.focal}, {"cx", f.cx},    {"cy", f.cy}};
        if (f.rowDrift.x || f.rowDrift.y)
            camera["rowDrift"] = Array{f.rowDrift.x, f.rowDrift.y};
        if (f.calibratedFocal > 0) {
            Array coeffs;
            for (auto v : f.distortion.val)
                coeffs.append(v);
            camera["distortion"] = coeffs;
            camera["calibratedFocal"] = f.calibratedFocal;
        }
        cams.append(camera);
    }
    return {{"origin", arr(s.origin)},
            {"unit", s.unit},
            {"epsg", s.epsg},
            {"cameras", cams},
            {"stats", s.stats}};
}
void restore(Scene &s, Json data) {
    if (data.isEmpty())
        return;
    s.origin = vec(data["origin"]);
    s.unit = data["unit"].toString("u");
    s.epsg = data["epsg"].toInt();
    s.stats = data["stats"].toObject();
    s.cameras.clear();
    for (auto v : data["cameras"].toArray()) {
        auto o = v.toObject();
        Frame f;
        f.file = o["photo"].toString();
        f.eye = vec(o["center"]);
        f.w = o["width"].toInt();
        f.h = o["height"].toInt();
        f.focal = o["f"].toDouble();
        f.cx = o["cx"].toDouble();
        f.cy = o["cy"].toDouble();
        if (o.contains("distortion")) {
            auto d = o["distortion"].toArray();
            f.calibratedFocal = o["calibratedFocal"].toDouble();
            require(d.size() == 5 && f.calibratedFocal > 0 && f.calibratedFocal < 1.e7,
                    "标定记录不完整");
            for (int k = 0; k < 5; ++k)
                f.distortion[k] = d[k].toDouble(NAN);
            require(cv::norm(f.distortion) < 6, "标定参数无效");
        }
        auto drift = o["rowDrift"].toArray();
        if (drift.size() == 2)
            f.rowDrift = Pixel(drift[0].toDouble(), drift[1].toDouble());
        auto rotation = o["R"].toArray();
        require(rotation.size() == 9, "相机旋转矩阵缺失");
        for (int i = 0; i < 9; ++i)
            f.axes.val[i] = rotation.at(i).toDouble(NAN);
        require(std::isfinite(cv::norm(f.axes)), "相机旋转矩阵无效");
        s.cameras.push_back(f);
    }
}
static bool heic(QString file) {
    return QStringList{"heic", "heif"}.contains(QFileInfo(file).suffix().toLower());
}
struct Heif {
    std::unique_ptr<heif_context, decltype(&heif_context_free)> ctx{heif_context_alloc(),
                                                                    heif_context_free};
    std::unique_ptr<heif_image_handle, decltype(&heif_image_handle_release)> h{
        nullptr, heif_image_handle_release};
    explicit Heif(QString file) {
        heif_image_handle *handle = nullptr;
        if (ctx &&
            heif_context_read_from_file(ctx.get(), file.toUtf8(), nullptr).code == heif_error_Ok &&
            heif_context_get_primary_image_handle(ctx.get(), &handle).code == heif_error_Ok)
            h.reset(handle);
    }
    cv::Mat bgr() {
        require(bool(h), "无法读取 HEIC");
        int w = heif_image_handle_get_width(h.get()), height = heif_image_handle_get_height(h.get());
        require(w > 0 && height > 0 && qint64(w) * height <= 160000000, "HEIC 图像尺寸过大");
        heif_image *pixels = nullptr;
        require(heif_decode_image(h.get(), &pixels, heif_colorspace_RGB, heif_chroma_interleaved_RGB,
                                  nullptr)
                        .code == heif_error_Ok,
                "HEIC 主影像解码失败");
        std::unique_ptr<heif_image, decltype(&heif_image_release)> guard(pixels, heif_image_release);
        int stride = 0;
        auto ptr = heif_image_get_plane_readonly(pixels, heif_channel_interleaved, &stride);
        require(ptr && stride >= 3 * w &&
                    heif_image_get_height(pixels, heif_channel_interleaved) == height,
                "HEIC 缓冲尺寸异常");
        cv::Mat result;
        cv::cvtColor(cv::Mat(height, w, CV_8UC3, const_cast<uint8_t *>(ptr), stride), result,
                     cv::COLOR_RGB2BGR);
        return result;
    }
};
static ExifData *photoExif(QString file) {
    if (!heic(file))
        return exif_data_new_from_file(file.toUtf8());
    Heif img(file);
    heif_item_id id = 0;
    if (!img.h || !heif_image_handle_get_list_of_metadata_block_IDs(img.h.get(), "Exif", &id, 1))
        return nullptr;
    auto n = heif_image_handle_get_metadata_size(img.h.get(), id);
    if (n < 12 || n > 16000000)
        return nullptr;
    QByteArray bytes(n, 0);
    if (heif_image_handle_get_metadata(img.h.get(), id, bytes.data()).code != heif_error_Ok)
        return nullptr;
    auto start = quint64(4) + qFromBigEndian<quint32>(bytes.constData());
    if (start >= n)
        return nullptr;
    auto exif = QByteArray("Exif\0\0", 6) + bytes.mid(start);
    return exif_data_new_from_data(reinterpret_cast<const unsigned char *>(exif.constData()),
                                   exif.size());
}
QImage fallbackPhoto(QString file, int longEdge) {
    auto bgr = photoBgr(file, longEdge);
    return QImage(bgr.data, bgr.cols, bgr.rows, bgr.step, QImage::Format_BGR888).copy();
}

cv::Mat photoBgr(QString file, int longEdge) {
    QImageReader info(file);
    auto size = info.size();
    int original = std::max(size.width(), size.height());
    int flag = cv::IMREAD_COLOR;
    if (info.format() == "jpeg" && longEdge > 0 && original > 0) {
        if (original >= 8 * longEdge)
            flag = cv::IMREAD_REDUCED_COLOR_8;
        else if (original >= 4 * longEdge)
            flag = cv::IMREAD_REDUCED_COLOR_4;
        else if (original >= 2 * longEdge)
            flag = cv::IMREAD_REDUCED_COLOR_2;
    }
    auto bgr = heic(file) ? Heif(file).bgr() : cv::imread(file.toStdString(), flag);
    require(!bgr.empty(), "无法解码 " + file);
    double k = double(longEdge) / std::max(bgr.cols, bgr.rows);
    if (k > 0 && k < 1)
        cv::resize(bgr, bgr, {}, k, k, cv::INTER_AREA);
    return bgr;
}
Json cameraExif(QString file) {
    std::unique_ptr<ExifData, decltype(&exif_data_unref)> d(photoExif(file), exif_data_unref);
    if (!d)
        return {};
    Json out;
    char value[200] = {};
    if (auto model = exif_content_get_entry(d->ifd[EXIF_IFD_0], EXIF_TAG_MODEL))
        out["model"] = QString::fromUtf8(exif_entry_get_value(model, value, sizeof(value))).trimmed();
    for (int tag : {0xa431, 0xa434, 0xa435}) {
        if (auto entry = exif_content_get_entry(d->ifd[EXIF_IFD_EXIF], ExifTag(tag)))
            out[tag == 0xa431   ? "bodySerial"
                : tag == 0xa434 ? "lens"
                                : "lensSerial"] =
                QString::fromUtf8(exif_entry_get_value(entry, value, sizeof(value))).trimmed();
    }
    auto e = exif_content_get_entry(d->ifd[EXIF_IFD_EXIF], ExifTag(0xa405));
    if (e && e->format == EXIF_FORMAT_SHORT && e->size >= 2) {
        int mm = exif_get_short(e->data, exif_data_get_byte_order(d.get()));
        if (mm >= 5 && mm < 2000)
            out["eq35"] = mm;
    }
    return out;
}
std::optional<V> gps(QString file) {
    std::unique_ptr<ExifData, decltype(&exif_data_unref)> d(photoExif(file), exif_data_unref);
    if (!d)
        return {};
    auto entry = [&](int i) { return exif_content_get_entry(d->ifd[EXIF_IFD_GPS], ExifTag(i)); };
    auto value = [&](int i, int k = 0) -> double {
        auto e = entry(i);
        if (!e || e->format != EXIF_FORMAT_RATIONAL || e->size < 8u * (k + 1))
            return NAN;
        auto r = exif_get_rational(e->data + k * 8, exif_data_get_byte_order(d.get()));
        return r.denominator ? double(r.numerator) / r.denominator : NAN;
    };
    auto ref = [&](int i) {
        auto e = entry(i);
        return e && e->size ? int(e->data[0]) : 0;
    };
    auto angle = [&](int i) { return value(i) + value(i, 1) / 60. + value(i, 2) / 3600.; };
    V v((ref(3) == 'W' ? -1 : 1) * angle(4), (ref(1) == 'S' ? -1 : 1) * angle(2),
        (ref(5) == 1 ? -1 : 1) * value(6));
    if (!std::isfinite(cv::norm(v)) || std::abs(v[0]) > 180 || std::abs(v[1]) > 90)
        return {};
    return v;
}
V projectGPS(V llh, int code) {
    OGRSpatialReference a, b;
    a.importFromEPSG(4326);
    require(b.importFromEPSG(code) == OGRERR_NONE && b.IsProjected() &&
                std::abs(b.GetLinearUnits() - 1) < 1e-6,
            "输出 EPSG 必须是米制投影坐标系");
    a.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    b.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    auto t = OGRCreateCoordinateTransformation(&a, &b);
    bool ok = t && t->Transform(1, &llh[0], &llh[1], &llh[2]);
    if (t)
        OCTDestroyCoordinateTransformation(t);
    require(ok, "经纬度投影失败");
    return llh;
}

static constexpr double dc = .28209479177387814;
static void start(QDataStream &d) {
    d.setByteOrder(QDataStream::LittleEndian);
    d.setFloatingPointPrecision(QDataStream::SinglePrecision);
}
static constexpr double sh1 = .4886025119029199;
static QByteArray attributes(bool direction) {
    QByteArray s = "nx ny nz f_dc_0 f_dc_1 f_dc_2";
    if (direction)
        for (int k = 0; k < 9; ++k)
            s += " f_rest_" + QByteArray::number(k);
    return s + " opacity scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3";
}
static float shCoefficient(const Ellipsoid &p, int k) {
    constexpr int axis[]{1, 2, 0};
    return float(p.slope(k / 3, axis[k % 3]) / (k % 3 == 1 ? sh1 : -sh1));
}
void writePly(QString file, const Scene &s, bool splat) {
    QSaveFile f(file);
    require(f.open(QFile::WriteOnly), "不能创建 " + file);
    QByteArray h = "ply\nformat binary_little_endian 1.0\nelement vertex " +
                   QByteArray::number(qint64(s.points.size())) + "\n";
    h += "property float x\nproperty float y\nproperty float z\n";
    bool directional = splat && std::any_of(s.points.begin(), s.points.end(),
                                            [](auto &p) { return cv::norm(p.slope) > 0; });
    if (splat)
        for (auto key : attributes(directional).split(' '))
            h += "property float " + key + "\n";
    else
        h += "property uchar red\nproperty uchar green\nproperty uchar blue\n";
    f.write(h + "end_header\n");
#if Q_BYTE_ORDER == Q_LITTLE_ENDIAN
    if (splat) {
        std::array<float, 26> data{};
        int extra = directional ? 9 : 0;
        int bytes = 68 + 4 * extra;
        QByteArray block;
        block.reserve(4096 * bytes);
        for (auto &p : s.points) {
            for (int k = 0; k < 3; ++k) {
                data[k] = p.p[k];
                data[k + 6] = (p.rgb[k] - .5) / dc;
                data[k + 10 + extra] = std::log(std::max(1.e-10, p.radius[k]));
            }
            double a = std::clamp(p.opacity, 1e-6, .999999);
            for (int k = 0; k < extra; ++k)
                data[9 + k] = shCoefficient(p, k);
            data[9 + extra] = std::log(a / (1 - a));
            for (int k = 0; k < 4; ++k)
                data[k + 13 + extra] = p.orientation[k];
            block.append(reinterpret_cast<const char *>(data.data()), bytes);
            if (block.size() >= 4096 * bytes || &p == &s.points.back()) {
                if (f.write(block) != block.size())
                    throw std::runtime_error("高斯 PLY 写入失败");
                block.resize(0);
            }
        }
        require(f.commit(), "高斯 PLY 提交失败");
        return;
    }
#endif
    QDataStream stream(&f);
    start(stream);
    for (const auto &p : s.points) {
        for (double x : p.p.val)
            stream << float(x);
        if (splat) {
            stream << 0.f << 0.f << 0.f;
            for (double c : p.rgb.val)
                stream << float((c - .5) / dc);
            if (directional)
                for (int i = 0; i < 9; ++i)
                    stream << shCoefficient(p, i);
            double a = std::clamp(p.opacity, 1e-6, .999999);
            stream << float(std::log(a / (1 - a)));
            for (double r : p.radius.val)
                stream << float(std::log(std::max(1e-10, r)));
            for (int i = 0; i < 4; ++i)
                stream << float(p.orientation[i]);
        } else
            for (double c : p.rgb.val)
                stream << quint8(qRound(255 * clamp(c)));
    }
    require(stream.status() == QDataStream::Ok && f.commit(), "PLY 写入失败");
}
static Scene ply(QFile &f) {
    require(f.readLine().trimmed() == "ply", "无效 PLY");
    QList<QByteArray> type, names;
    bool vertex = false, ascii = false, done = false;
    int n = 0;
    for (int i = 0; i < 512 && !f.atEnd(); ++i) {
        auto a = f.readLine(4096).simplified().split(' ');
        if (a[0] == "format") {
            ascii = a.value(1) == "ascii";
            require(ascii || a.value(1) == "binary_little_endian", "仅支持 ASCII 或小端 PLY");
        }
        if (a[0] == "element") {
            vertex = a.value(1) == "vertex";
            if (vertex)
                n = a.value(2).toInt();
            else
                require(n > 0, "vertex 必须是首元素");
        }
        if (a[0] == "property" && vertex) {
            type << a.value(1);
            names << a.value(2);
        }
        if (a[0] == "end_header") {
            done = true;
            break;
        }
    }
    require(done && n > 0 && n <= 5000000 && names.contains("x") && names.contains("y") &&
                names.contains("z"),
            "PLY 顶点无效或超过 500 万");
    Scene scene;
    scene.splat = names.contains("scale_0") && names.contains("opacity");
    QDataStream ds(&f);
    start(ds);
    scene.points.reserve(n);
#if Q_BYTE_ORDER == Q_LITTLE_ENDIAN
    int extra = names.size() == 26 ? 9 : 0;
    if (!ascii && names.join(' ') == "x y z " + attributes(extra > 0) &&
        type.count("float") == 17 + extra) {
        int bytes = 68 + 4 * extra;
        require(f.size() - f.pos() >= qint64(bytes) * n, "高斯 PLY 数据截断");
        std::array<float, 26> v{};
        for (int i = 0; i < n; ++i) {
            if (f.read(reinterpret_cast<char *>(v.data()), bytes) != bytes ||
                !std::all_of(v.begin(), v.end(), [](float x) { return std::isfinite(x); }))
                throw std::runtime_error("高斯 PLY 数据损坏");
            Ellipsoid p;
            for (int k = 0; k < 3; ++k) {
                p.p[k] = v[k];
                p.rgb[k] = clamp(.5 + dc * v[k + 6]);
                p.radius[k] = std::exp(std::clamp(double(v[k + 10 + extra]), -23., 18.));
            }
            if (extra)
                for (int k = 0; k < 3; ++k) {
                    p.slope(k, 0) = -sh1 * v[11 + 3 * k];
                    p.slope(k, 1) = -sh1 * v[9 + 3 * k];
                    p.slope(k, 2) = sh1 * v[10 + 3 * k];
                }
            p.opacity = 1. / (1 + std::exp(-double(v[9 + extra])));
            cv::Quatd q(v[13 + extra], v[14 + extra], v[15 + extra], v[16 + extra]);
            if (q.norm() > 1.e-8)
                p.orientation = q.normalize();
            scene.points.push_back(p);
        }
        return scene;
    }
#endif
    int terms =
        std::count_if(names.begin(), names.end(), [](auto &n) { return n.startsWith("f_rest_"); }) / 3;
    vector<double> row(names.size());
    QHash<QByteArray, int> index;
    for (int i = 0; i < names.size(); ++i)
        index.insert(names[i], i);
    auto get = [&](QByteArray key, double fallback = 0.) {
        int i = index.value(key, -1);
        return i < 0 ? fallback : row[i];
    };
    for (int i = 0; i < n; ++i) {
        QList<QByteArray> line;
        if (ascii)
            line = f.readLine(65536).simplified().split(' ');
        for (int k = 0; k < type.size(); ++k) {
            const auto &t = type[k];
            double &v = row[k];
            if (ascii) {
                bool ok;
                v = line.value(k).toDouble(&ok);
                require(ok, "无效 ASCII PLY");
            } else if (t == "float" || t == "float32") {
                float x;
                ds >> x;
                v = x;
            } else if (t == "uchar" || t == "uint8") {
                quint8 x;
                ds >> x;
                v = x;
            } else if (t == "double" || t == "float64") {
                ds.setFloatingPointPrecision(QDataStream::DoublePrecision);
                ds >> v;
                start(ds);
            } else if (t == "int" || t == "int32") {
                qint32 x;
                ds >> x;
                v = x;
            } else if (t == "ushort" || t == "uint16") {
                quint16 x;
                ds >> x;
                v = x;
            } else
                require(false, "不支持 PLY 字段 " + QString(t));
            require(ds.status() == QDataStream::Ok && std::isfinite(v), "PLY 数据截断或非有限数");
        }
        Ellipsoid p;
        p.p = {get("x"), get("y"), get("z")};
        if (scene.splat) {
            for (int a = 0; a < 3; ++a) {
                if (terms >= 3) {
                    auto coeff = [&](int h) {
                        return sh1 * get("f_rest_" + QByteArray::number(a * terms + h));
                    };
                    p.slope(a, 0) = -coeff(2);
                    p.slope(a, 1) = -coeff(0);
                    p.slope(a, 2) = coeff(1);
                }
                p.rgb[a] = clamp(.5 + dc * get("f_dc_" + QByteArray::number(a)));
                p.radius[a] = std::exp(std::clamp(get("scale_" + QByteArray::number(a)), -23., 18.));
            }
            p.opacity = 1. / (1 + std::exp(-get("opacity")));
            cv::Quatd q(get("rot_0", 1), get("rot_1"), get("rot_2"), get("rot_3"));
            if (q.norm() > 1e-8)
                p.orientation = q.normalize();
        } else
            p.rgb = V(get("red", 155), get("green", 185), get("blue", 205)) / 255;
        scene.points.push_back(p);
    }
    return scene;
}

template <class T> static T at(const QByteArray &a, int pos) {
    T t{};
    require(pos >= 0 && pos + int(sizeof(t)) <= a.size(), "LAS 截断");
    std::memcpy(&t, a.constData() + pos, sizeof(t));
    return t;
}
static Scene las(QFile &f) {
    auto h = f.read(375);
    require(h.startsWith("LASF"), "无效 LAS");
    int format = at<quint8>(h, 104);
    int len = at<quint16>(h, 105);
    quint64 n = at<quint32>(h, 107);
    if (!n && at<quint8>(h, 25) >= 4)
        n = at<quint64>(h, 247);
    require(n && n <= 5000000 && format <= 10 && len >= 20 && f.seek(at<quint32>(h, 96)),
            "需要未压缩 LAS，最多 500 万点");
    int color = format == 2                                    ? 20
                : (format == 3 || format == 5)                 ? 28
                : (format == 7 || format == 8 || format == 10) ? 30
                                                               : 0;
    Scene s;
    s.unit = "m";
    bool timed = format != 0 && format != 2;
    if (timed)
        s.stats["LAS 调整标准时间"] = bool(at<quint16>(h, 6) & 1);
    s.stats["LAS 原始颜色"] = color != 0;
    // WKT CRS VLR in LAS 1.4. Unknown records may precede it.
    qint64 startOfPoints = f.pos();
    require(f.seek(at<quint16>(h, 94)), "LAS 头部无效");
    for (quint32 i = 0; i < at<quint32>(h, 100); ++i) {
        require(f.pos() + 54 <= startOfPoints, "LAS VLR 越界");
        auto info = f.read(54);
        auto length = at<quint16>(info, 20);
        require(f.pos() + length <= startOfPoints, "LAS VLR 长度错误");
        auto data = f.read(length);
        if (info.mid(2, 16).startsWith("LASF_Projection") && at<quint16>(info, 18) == 2112) {
            OGRSpatialReference ref;
            if (ref.importFromWkt(data.constData()) == OGRERR_NONE) {
                require(ref.IsProjected() && std::abs(ref.GetLinearUnits() - 1) < 1e-8,
                        "请先将 LAS 转为米制投影坐标");
                if (auto code = ref.GetAuthorityCode(ref.IsCompound() ? "PROJCS" : nullptr))
                    s.epsg = QString(code).toInt();
                if (ref.IsCompound()) {
                    if (auto vertical = ref.GetAuthorityCode("VERT_CS"))
                        s.stats["输出垂直 EPSG"] = QString(vertical).toInt();
                }
            }
        }
    }
    require(f.seek(startOfPoints), "LAS 文件损坏");
    for (quint64 i = 0; i < n; ++i) {
        auto a = f.read(len);
        require(a.size() == len, "LAS 点记录不完整");
        Ellipsoid p;
        p.sourceId = at<quint16>(a, format >= 6 ? 20 : 18);
        if (timed)
            p.gpsSeconds = at<double>(a, format >= 6 ? 22 : 20);
        p.classification = format >= 6 ? at<quint8>(a, 16) : (at<quint8>(a, 15) & 31);
        for (int k = 0; k < 3; ++k) {
            double x = at<qint32>(a, k * 4) * at<double>(h, 131 + k * 8) + at<double>(h, 155 + k * 8);
            require(std::isfinite(x), "非法 LAS 坐标");
            if (!i)
                s.origin[k] = std::floor(x);
            p.p[k] = x - s.origin[k];
            if (color)
                p.rgb[k] = at<quint16>(a, color + 2 * k) / 65535.;
        }
        s.points.push_back(p);
    }
    return s;
}
Scene readCloud(QString file) {
    if (QFileInfo(file).suffix().toLower() == "laz")
        return readLaz(file);
    QFile f(file);
    require(f.open(QFile::ReadOnly), "无法打开 " + file);
    if (f.peek(4) == "MGS1" || f.peek(4) == "MGS2")
        return readModel(f);
    return f.peek(4) == "LASF" ? las(f) : ply(f);
}
void writeLas(QString file, const Scene &s, bool modern) {
    QSaveFile f(file);
    require(f.open(QFile::WriteOnly), "无法创建 LAS");
    QByteArray header(modern ? 375 : 227, 0);
    QByteArray vlr;
    if (modern && s.epsg) {
        QByteArray wkt = outputWkt(s).toUtf8();
        wkt.append(char(0));
        require(wkt.size() < 65536, "LAS 投影信息过长");
        QDataStream ds(&vlr, QIODevice::WriteOnly);
        start(ds);
        ds << quint16(0);
        ds.writeRawData("LASF_Projection", 16);
        ds << quint16(2112) << quint16(wkt.size());
        ds.writeRawData(QByteArray(32, 0).constData(), 32);
        vlr += wkt;
    }
    auto put = [&](int offset, auto value) {
        std::memcpy(header.data() + offset, &value, sizeof(value));
    };
    header.replace(0, 4, "LASF");
    header[24] = 1;
    header[25] = modern ? 4 : 2;
    header.replace(58, 9, "MappingGS");
    put(94, quint16(header.size()));
    put(96, quint32(header.size() + vlr.size()));
    if (!vlr.isEmpty())
        put(100, quint32(1));
    bool timed = std::all_of(s.points.begin(), s.points.end(),
                             [](const Ellipsoid &p) { return std::isfinite(p.gpsSeconds); });
    header[104] = modern ? 7 : timed ? 3 : 2;
    put(105, quint16(modern ? 36 : timed ? 34 : 26));
    put(6, quint16((modern ? 16 : 0) | (timed && s.stats["LAS 调整标准时间"].toBool() ? 1 : 0)));
    if (modern) {
        put(247, quint64(s.points.size()));
        put(255, quint64(s.points.size()));
    } else {
        put(107, quint32(s.points.size()));
        put(111, quint32(s.points.size()));
    }
    auto [lo, hi] = s.bounds();
    V scale;
    for (int k = 0; k < 3; ++k) {
        scale[k] = std::max(s.unit == "m" ? .001 : 1e-6, (hi[k] - lo[k]) / 2e9);
        put(131 + k * 8, scale[k]);
        put(155 + k * 8, s.origin[k] + lo[k]);
        put(179 + k * 16, hi[k] + s.origin[k]);
        put(187 + k * 16, lo[k] + s.origin[k]);
    }
    require(f.write(header) == header.size() && f.write(vlr) == vlr.size(), "LAS 头部写入失败");
    QDataStream ds(&f);
    start(ds);
    for (auto &p : s.points) {
        for (int k = 0; k < 3; ++k)
            ds << qint32(std::llround((p.p[k] - lo[k]) / scale[k]));
        if (modern)
            ds << quint16(0) << quint8(17) << quint8(0) << p.classification << quint8(0) << qint16(0)
               << p.sourceId;
        else
            ds << quint16(0) << quint8(9) << quint8(p.classification > 31 ? 1 : p.classification)
               << quint16(0) << p.sourceId;
        if (modern || timed) {
            ds.setFloatingPointPrecision(QDataStream::DoublePrecision);
            ds << (timed ? p.gpsSeconds : 0.);
            ds.setFloatingPointPrecision(QDataStream::SinglePrecision);
        }
        for (double x : p.rgb.val)
            ds << quint16(qRound(clamp(x) * 65535));
    }
    require(ds.status() == QDataStream::Ok && f.commit(), "LAS 保存失败");
}
void writePcd(QString file, const Scene &s) {
    QSaveFile f(file);
    require(f.open(QFile::WriteOnly), "无法创建 PCD");
    QByteArray n = QByteArray::number(qint64(s.points.size()));
    f.write("VERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\nWIDTH " + n +
            "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " + n + "\nDATA binary\n");
    QDataStream ds(&f);
    start(ds);
    for (auto &p : s.points) {
        for (auto v : p.p.val)
            ds << float(v);
        auto c = bgr(p.rgb);
        ds << quint32(c[2] * 65536 + c[1] * 256 + c[0]);
    }
    require(f.commit(), "PCD 写入失败");
}
void tiles(QString folder, const Scene &s) {
    QDir().mkpath(folder);
    auto [lo, hi] = s.bounds();
    V center = (lo + hi) * .5;
    int n = int(s.points.size());
    Json feature{{"POINTS_LENGTH", n},
                 {"POSITION", Json{{"byteOffset", 0}}},
                 {"RGB", Json{{"byteOffset", 12 * n}}}};
    QByteArray info = QJsonDocument(feature).toJson(QJsonDocument::Compact);
    while ((28 + info.size()) % 8)
        info += " ";
    quint32 binary = (n * 15 + 7) & ~7u;
    QSaveFile f(path(folder, "points.pnts"));
    require(f.open(QFile::WriteOnly), "无法创建 PNTS");
    f.write("pnts");
    QDataStream ds(&f);
    start(ds);
    ds << quint32(1) << quint32(28 + info.size() + binary) << quint32(info.size()) << binary
       << quint32(0) << quint32(0);
    f.write(info);
    for (auto &p : s.points)
        for (double x : p.p.val)
            ds << float(x);
    for (auto &p : s.points)
        for (double c : p.rgb.val)
            ds << quint8(qRound(255 * clamp(c)));
    f.write(QByteArray(binary - n * 15, 0));
    require(f.commit(), "PNTS 写入失败");
    auto sphere = arr(center);
    sphere.append(cv::norm(hi - lo) / 2 + .001);
    Json root{{"boundingVolume", Json{{"sphere", sphere}}},
              {"geometricError", 0},
              {"refine", "ADD"},
              {"content", Json{{"uri", "points.pnts"}}}};
    save(path(folder, "tileset.json"),
         {{"asset", Json{{"version", "1.0"}}}, {"geometricError", 0}, {"root", root}});
}
} // namespace mg
