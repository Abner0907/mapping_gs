#include "core.h"
#include <zip.h>
#include <QRegularExpression>
#include <QSaveFile>
#include <QXmlStreamWriter>
#include <QDataStream>
#include <numeric>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <QDir>
#include <QTemporaryDir>
#include <QCryptographicHash>
#include <QXmlStreamReader>

namespace mg {
// An imported archive is untrusted. Reconstruct a list from fixed product
// names and validated relative paths, never copy its directory recursively.
static bool withinBundle(const QString &dir, const QString &name) {
    auto root = QFileInfo(dir).canonicalFilePath();
    auto f = QFileInfo(path(dir, name));
    return !root.isEmpty() && !QFileInfo(dir).isSymLink() && f.isFile() && !f.isSymLink() &&
           f.size() > 0 && f.canonicalFilePath() == root + "/" + name;
}
// Archive only the reviewed text and explicitly selected attachments.
// No recursive directory walk, source names for screenshots, or implicit job files.
QByteArray diagnosticArchive(const QByteArray &preview, const QString &root, const QStringList &logs,
                             const QStringList &pictures) {
    constexpr qint64 cap = 16 * 1024 * 1024;
    qint64 total = preview.size();
    require(total <= cap && !preview.trimmed().isEmpty() && logs.size() + pictures.size() <= 32,
            "诊断包限 32 个附件和 16 MiB 原文");
    QMap<QString, QByteArray> parts{{"report.txt", preview}};
    auto attach = [&](const QString &file, const QString &dest, bool image) {
        QFileInfo info(file);
        QFile f(file);
        require(!info.isSymLink() && info.isFile() && info.size() > 0 && info.size() <= cap - total &&
                    f.open(QFile::ReadOnly),
                "附件不可读或合计超过 16 MiB");
        auto content = f.read(info.size() + 1);
        require(content.size() == info.size(), "附件发生变化");
        if (image) {
            bool png = dest.endsWith(".png");
            require(png ? content.startsWith(QByteArray::fromHex("89504e470d0a1a0a"))
                        : content.startsWith(QByteArray::fromHex("ffd8ff")),
                    "图片格式与扩展名不匹配");
        }
        total += content.size();
        parts[dest] = content;
    };
    static const QRegularExpression allowed(
        R"(^(?:logs/[^/\\\r\n]+\.log|runs/[^/\\\r\n]+/quality\.json)$)");
    for (const auto &rel : logs) {
        require(allowed.match(rel).hasMatch() && withinBundle(root, rel),
                "仅允许当前任务内选择的日志及质量报告");
        attach(path(root, rel), rel, false);
    }
    int i = 0;
    for (const auto &file : pictures) {
        auto ext = QFileInfo(file).suffix().toLower();
        require(ext == "png" || ext == "jpg" || ext == "jpeg", "请选择 PNG 或 JPEG 截图");
        attach(file, QString("screenshots/%1.%2").arg(++i).arg(ext), true);
    }
    QTemporaryDir tmp;
    require(tmp.isValid(), "无法暂存诊断包");
    auto file = tmp.filePath("report.zip");
    using Handle = std::unique_ptr<zip_t, decltype(&zip_discard)>;
    Handle archive(zip_open(file.toUtf8(), ZIP_CREATE | ZIP_EXCL, nullptr), zip_discard);
    require(bool(archive), "无法创建诊断包");
    for (auto it = parts.cbegin(); it != parts.cend(); ++it) {
        auto data = zip_source_buffer(archive.get(), it->constData(), it->size(), 0);
        if (!data || zip_file_add(archive.get(), it.key().toUtf8(), data, ZIP_FL_ENC_UTF_8) < 0) {
            if (data)
                zip_source_free(data);
            throw std::runtime_error("写入诊断包失败");
        }
    }
    require(zip_close(archive.get()) == 0, "诊断包压缩失败");
    archive.release();
    archive.reset(zip_open(file.toUtf8(), ZIP_RDONLY | ZIP_CHECKCONS, nullptr));
    require(archive && zip_get_num_entries(archive.get(), 0) == parts.size(), "诊断包目录不完整");
    for (auto it = parts.cbegin(); it != parts.cend(); ++it) {
        std::unique_ptr<zip_file_t, decltype(&zip_fclose)> input(
            zip_fopen(archive.get(), it.key().toUtf8(), 0), zip_fclose);
        QByteArray actual(it->size(), Qt::Uninitialized);
        require(input && zip_fread(input.get(), actual.data(), actual.size()) == actual.size() &&
                    actual == it.value(),
                "诊断包回读不一致");
    }
    QFile data(file);
    require(data.open(QFile::ReadOnly), "无法回读诊断包");
    auto bytes = data.readAll();
    require(bytes.size() == data.size(), "诊断包读取不完整");
    return bytes;
}

QString editingDirectory(const QString &batch) {
    const auto dirs =
        QDir(batch).entryList({"editor-*"}, QDir::Dirs | QDir::NoSymLinks, QDir::Name | QDir::Reversed);
    QStringList candidates;
    for (auto &child : dirs)
        candidates << path(batch, child);
    candidates << batch;
    for (auto &dir : candidates)
        if (withinBundle(dir, "editing.json") && withinBundle(dir, "surface.ply") &&
            withinBundle(dir, "mesh_b3dm/tileset.json"))
            return dir;
    return {};
}
QString exportEditing(const QString &dir, const QString &parent, bool images) {
    require(!dir.isEmpty() && QFileInfo(parent).isDir() && withinBundle(dir, "editing.json") &&
                withinBundle(dir, "mesh_b3dm/tileset.json"),
            "请先生成智模交接文件");
    auto info = load(path(dir, "editing.json"));
    auto tiles = load(path(dir, "mesh_b3dm/tileset.json"))["root"].toObject();
    auto children = tiles["children"].toArray();
    if (children.empty())
        children.append(tiles);
    QStringList names{"surface.ply", "mesh_b3dm/tileset.json"};
    QSet<QString> used;
    for (auto el : children) {
        auto uri = el.toObject()["content"].toObject()["uri"].toString();
        require(QRegularExpression(R"(^(surface|block-[0-9]{5})\.b3dm$)").match(uri).hasMatch() &&
                    !used.contains(uri),
                "网格分块引用无效");
        used.insert(uri);
        names << "mesh_b3dm/" + uri;
    }
    if (images) {
        const QString at = "exchange/AT.xml";
        require(withinBundle(dir, at), "本批次缺少空三数据，可关闭附带照片");
        names << at;
        QFile f(path(dir, at));
        require(f.open(QFile::ReadOnly), "空三 XML 读取失败");
        QXmlStreamReader xml(&f);
        int count = 0;
        while (!xml.atEnd()) {
            xml.readNext();
            require(!xml.isDTD(), "空三 XML 不应包含外部声明");
            if (xml.isStartElement() && xml.name() == QStringLiteral("ImagePath")) {
                auto file = xml.readElementText();
                require(QRegularExpression(R"(^images/[0-9]{7}\.jpg$)").match(file).hasMatch() &&
                            !used.contains(file),
                        "影像引用不合法");
                names << "exchange/" + file;
                used.insert(file);
                ++count;
            }
        }
        require(!xml.hasError() && count, "空三影像清单损坏");
    }
    QTemporaryDir temp(path(parent, ".mapping-XXXXXX"));
    require(temp.isValid(), "交接目录不可写");
    Json checks;
    for (auto &name : names) {
        auto target = temp.filePath(name);
        require(withinBundle(dir, name) && QDir().mkpath(QFileInfo(target).absolutePath()),
                "缺少交接文件 " + name);
        QFile src(path(dir, name));
        QSaveFile out(target);
        require(src.open(QFile::ReadOnly) && out.open(QFile::WriteOnly), "无法读取或写入 " + name);
        QCryptographicHash digest(QCryptographicHash::Sha256);
        while (!src.atEnd()) {
            auto block = src.read(1 << 20);
            require(!block.isEmpty() && out.write(block) == block.size(), "复制交接文件失败 " + name);
            digest.addData(block);
        }
        require(src.error() == QFile::NoError && out.commit(), "交接文件未完整写入");
        QFile test(target);
        QCryptographicHash check(QCryptographicHash::Sha256);
        require(test.open(QFile::ReadOnly) && check.addData(&test) && check.result() == digest.result(),
                "交接文件回读失败");
        checks[name] = QString::fromLatin1(check.result().toHex());
    }
    Json meta{{"files", Array::fromStringList(names)},
              {"sha256", checks},
              {"tiles", int(children.size())},
              {"imagesIncluded", images}};
    for (auto key : {"name", "epsg", "unit", "localOrigin", "faces", "vertices"})
        if (info.contains(key))
            meta[key] = info.value(key);
    save(temp.filePath("editing.json"), meta);
    auto dest = path(parent, "Mesh-" + QDateTime::currentDateTime().toString("yyyyMMdd-hhmmss-zzz"));
    require(!QFileInfo::exists(dest) && QDir().rename(temp.path(), dest), "无法提交交接目录");
    temp.setAutoRemove(false);
    return dest;
}
void cameraXml(QString file, const Scene &s) {
    QSaveFile dst(file);
    require(dst.open(QFile::WriteOnly), "不能创建空三 XML");
    QXmlStreamWriter xml(&dst);
    xml.setAutoFormatting(true);
    xml.writeStartDocument();
    xml.writeStartElement("MappingGS");
    xml.writeAttribute("version", "1");
    xml.writeAttribute("unit", s.unit);
    xml.writeAttribute("epsg", QString::number(s.epsg));
    auto numbers = [](const auto &a) {
        QStringList list;
        for (double v : a)
            list.append(QString::number(v, 'g', 17));
        return list.join(' ');
    };
    xml.writeTextElement("Origin", numbers(s.origin.val));
    for (auto &f : s.cameras) {
        xml.writeStartElement("Camera");
        xml.writeAttribute("file", f.file);
        xml.writeAttribute("width", QString::number(f.w));
        xml.writeAttribute("height", QString::number(f.h));
        xml.writeTextElement("K", numbers(f.K().val));
        xml.writeTextElement("WorldToCameraRotation", numbers(f.axes.val));
        xml.writeTextElement("LocalCenter", numbers(f.eye.val));
        xml.writeEndElement();
    }
    xml.writeEndElement();
    xml.writeEndDocument();
    require(!xml.hasError() && dst.commit(), "空三 XML 写入失败");
}

// BlocksExchange 2.1. Both mesh vertices and photo centres use the local
// Cartesian frame. editing.json carries the translation to the survey CRS.
void exchangeBundle(const Scene &s, const Job &job, QString folder) {
    auto dir = path(folder, "exchange");
    require(QDir().mkpath(path(dir, "images")), "无法创建交接影像目录");
    QSaveFile target(path(dir, "AT.xml"));
    require(target.open(QIODevice::WriteOnly), "无法创建交接空三");
    QXmlStreamWriter xml(&target);
    xml.setAutoFormatting(true);
    auto start = [&](QString name) { xml.writeStartElement(name); };
    auto end = [&] { xml.writeEndElement(); };
    auto value = [&](QString name, double x) {
        require(std::isfinite(x), "交接空三含无效数字");
        xml.writeTextElement(name, QString::number(x, 'g', 17));
    };
    auto text = [&](QString tag, QString data) { xml.writeTextElement(tag, data); };
    xml.writeStartDocument();
    start("BlocksExchange");
    xml.writeAttribute("version", "2.1");
    start("Block");
    text("Name", job.cfg["name"].toString("Survey"));
    start("Photogroups");
    QMap<QString, QList<int>> groups;
    for (int i = 0; i < int(s.cameras.size()); ++i) {
        auto &f = s.cameras[i];
        require(!f.ortho && f.w > 0 && f.h > 0 && qint64(f.w) * f.h <= 150000000 && f.focal > 0,
                "不支持的交接相机");
        auto key = QString("%1/%2/%3/%4/%5")
                       .arg(f.w)
                       .arg(f.h)
                       .arg(f.focal, 0, 'g', 17)
                       .arg(f.cx, 0, 'g', 17)
                       .arg(f.cy, 0, 'g', 17);
        groups[key].append(i);
    }
    int n = 0;
    for (auto &group : std::as_const(groups)) {
        auto &g = s.cameras[group.front()];
        start("Photogroup");
        text("Name", "Camera " + QString::number(++n));
        start("ImageDimensions");
        value("Width", g.w);
        value("Height", g.h);
        end();
        text("CameraModelType", "Perspective");
        value("FocalLengthPixels", g.focal);
        text("CameraOrientation", "XRightYDown");
        start("PrincipalPoint");
        value("x", g.cx);
        value("y", g.cy);
        end();
        for (int i : group) {
            auto &f = s.cameras[i];
            job.progress(97, QString("准备交接照片 %1 / %2").arg(i + 1).arg(s.cameras.size()));
            QString name = QString("images/%1.jpg").arg(i + 1, 7, 10, QChar('0'));
            auto rgb = f.rectify(photoBgr(f.file, std::max(f.w, f.h)));
            if (rgb.cols != f.w || rgb.rows != f.h)
                cv::resize(rgb, rgb, {f.w, f.h}, 0, 0, cv::INTER_AREA);
            require(cv::imwrite(path(dir, name).toStdString(), rgb, {cv::IMWRITE_JPEG_QUALITY, 96}),
                    "无法写入交接照片");
            start("Photo");
            value("Id", i);
            text("ImagePath", name);
            start("Pose");
            start("Rotation");
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    value(QString("M_%1%2").arg(r).arg(c), f.axes(r, c));
            end();
            start("Center");
            for (int c = 0; c < 3; ++c)
                value(QString("xyz").mid(c, 1), f.eye[c]);
            end();
            end();
            end();
        }
        end();
    }
    end();
    end();
    end();
    xml.writeEndDocument();
    require(!xml.hasError() && target.commit(), "交接空三 XML 写入失败");
}
namespace {
using Iter = vector<size_t>::iterator;
// Interleaved glTF 2.0 points with linear scales/opacity, xyzw quaternion,
// degree-one SH and a linear RGB fallback for viewers without splat support.
void glb(QString file, const Scene &s, Iter from, int count, int samples) {
    QByteArray bytes;
    bytes.reserve(samples * 104);
    QDataStream d(&bytes, QIODevice::WriteOnly);
    d.setByteOrder(QDataStream::LittleEndian);
    d.setFloatingPointPrecision(QDataStream::SinglePrecision);
    V lo, hi;
    for (int i = 0; i < samples; ++i) {
        auto &p = s.points[from[qint64(i) * count / samples]];
        for (int k = 0; k < 3; ++k) {
            float v = p.p[k];
            d << v;
            if (!i || lo[k] > v)
                lo[k] = v;
            if (!i || hi[k] < v)
                hi[k] = v;
        }
        auto q = p.orientation.normalize();
        d << q.x << q.y << q.z << q.w;
        for (auto x : p.radius.val)
            d << std::max(1e-9, x);
        d << clamp(p.opacity);
        for (double x : p.rgb.val)
            d << (clamp(x) - .5) / .28209479177387814;
        for (double x : p.rgb.val) {
            x = clamp(x);
            d << (x <= .04045 ? x / 12.92 : std::pow((x + .055) / 1.055, 2.4));
        }
        for (int axis : {1, 2, 0})
            for (int channel = 0; channel < 3; ++channel)
                d << p.slope(channel, axis) / (axis == 2 ? .4886025119029199 : -.4886025119029199);
    }
    require(d.status() == QDataStream::Ok && bytes.size() == samples * 104, "GLB 顶点写入失败");
    QString ext = "KHR_gaussian_splatting";
    Json attrs;
    Array accessors;
    auto add = [&](QString name, int offset, QString type) {
        Json a{{"type", type},
               {"componentType", 5126},
               {"count", samples},
               {"bufferView", 0},
               {"byteOffset", offset}};
        if (name == "POSITION") {
            a["min"] = arr(lo);
            a["max"] = arr(hi);
        }
        attrs[name] = accessors.size();
        accessors.append(a);
    };
    add("POSITION", 0, "VEC3");
    add(ext + ":ROTATION", 12, "VEC4");
    add(ext + ":SCALE", 28, "VEC3");
    add(ext + ":OPACITY", 40, "SCALAR");
    add(ext + ":SH_DEGREE_0_COEF_0", 44, "VEC3");
    add("COLOR_0", 56, "VEC3");
    for (int k = 0; k < 3; ++k)
        add(ext + ":SH_DEGREE_1_COEF_" + QString::number(k), 68 + 12 * k, "VEC3");
    Json gs{{"kernel", "ellipse"}, {"colorSpace", "srgb_rec709_display"}};
    Json primitive{{"mode", 0}, {"attributes", attrs}, {"extensions", Json{{ext, gs}}}};
    // 3D Tiles converts glTF Y-up back to the scene's local Z-up.
    double q = std::sqrt(.5);
    Json root{
        {"asset", Json{{"version", "2.0"}, {"generator", "Mapping GS"}}},
        {"extensionsUsed", Array{ext}},
        {"scene", 0},
        {"scenes", Array{Json{{"nodes", Array{0}}}}},
        {"nodes", Array{Json{{"mesh", 0}, {"rotation", Array{-q, 0, 0, q}}}}},
        {"meshes", Array{Json{{"primitives", Array{primitive}}}}},
        {"buffers", Array{Json{{"byteLength", bytes.size()}}}},
        {"bufferViews",
         Array{
             Json{{"buffer", 0}, {"byteLength", bytes.size()}, {"byteStride", 104}, {"target", 34962}}}},
        {"accessors", accessors}};
    auto json = QJsonDocument(root).toJson(QJsonDocument::Compact);
    while (json.size() % 4)
        json.append(' ');
    QSaveFile f(file);
    require(f.open(QIODevice::WriteOnly), "不能创建 GLB");
    QDataStream writer(&f);
    writer.setByteOrder(QDataStream::LittleEndian);
    writer << quint32(0x46546c67) << quint32(2) << quint32(28 + bytes.size() + json.size())
           << quint32(json.size()) << quint32(0x4e4f534a);
    require(f.write(json) == json.size(), "GLB 写入失败");
    writer << quint32(bytes.size()) << quint32(0x004e4942);
    require(f.write(bytes) == bytes.size() && writer.status() == QDataStream::Ok && f.commit(),
            "GLB 保存失败");
}
} // namespace
int gaussianTiles(QString folder, const Scene &s, const Job &j) {
    require(s.splat && !s.points.empty() && QDir().mkpath(folder), "无法创建高斯分块目录");
    int cap = std::clamp(j.cfg["tilePoints"].toInt(0), 0, 500000);
    cap = cap ? std::max(cap, 1024) : (65536 >> j.quality());
    vector<size_t> ids(s.points.size());
    std::iota(ids.begin(), ids.end(), 0);
    int number = 0;
    std::function<Json(Iter, Iter, double)> split = [&](Iter first, Iter last, double parent) {
        V lo = s.points[*first].p, hi = lo;
        for (auto it = first; it != last; ++it) {
            auto &p = s.points[*it];
            double r = 3. * std::max({p.radius[0], p.radius[1], p.radius[2], 1e-5});
            for (int k = 0; k < 3; ++k) {
                lo[k] = std::min(lo[k], p.p[k] - r);
                hi[k] = std::max(hi[k], p.p[k] + r);
            }
        }
        int n = int(last - first);
        V c = (lo + hi) * .5, half = (hi - lo) * .5;
        Array box{c[0], c[1], c[2], half[0], 0, 0, 0, half[1], 0, 0, 0, half[2]};
        auto name = QString("block_%1.glb").arg(number++);
        if (j.stop && *j.stop)
            throw std::runtime_error("已停止");
        glb(path(folder, name), s, first, n, n <= cap ? n : cap / 4);
        double error = n <= cap ? 0 : std::min(parent * .5, 2 * cv::norm(half) / std::sqrt(cap / 4.));
        Json node{{"boundingVolume", Json{{"box", box}}},
                  {"refine", "REPLACE"},
                  {"geometricError", error},
                  {"content", Json{{"uri", name}}}};
        if (n > cap) {
            int axis = std::max_element(half.val, half.val + 3) - half.val;
            auto mid = first + n / 2;
            std::nth_element(first, mid, last, [&](size_t a, size_t b) {
                return s.points[a].p[axis] < s.points[b].p[axis];
            });
            node["children"] = Array{split(first, mid, error), split(mid, last, error)};
        }
        return node;
    };
    auto root = split(ids.begin(), ids.end(), 1e100);
    Json geo{{"origin", arr(s.origin)}, {"epsg", s.epsg}, {"unit", s.unit}};
    save(path(folder, "tileset.json"), {{"asset", Json{{"version", "1.1"}}},
                                        {"extras", geo},
                                        {"root", root},
                                        {"geometricError", root["geometricError"].toDouble() * 2}});
    return number;
}
} // namespace mg
