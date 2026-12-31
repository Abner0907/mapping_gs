#include "core.h"
#include <QSaveFile>
#include <QJsonDocument>
#include <QtEndian>
#include <cstring>

namespace mg {
namespace {
// SuperMap S3M 3.01, uncompressed standard skeleton. Section sizes exclude the
// length field. Alignment is local to each section, not the entire file.
struct Stream {
    QByteArray bytes;
    void u8(int n) { bytes.append(char(n)); }
    void u16(int n) {
        auto v = qToLittleEndian<quint16>(n);
        bytes.append(reinterpret_cast<const char *>(&v), 2);
    }
    void u32(quint32 n) {
        auto v = qToLittleEndian(n);
        bytes.append(reinterpret_cast<const char *>(&v), 4);
    }
    void f32(float x) {
        quint32 v;
        std::memcpy(&v, &x, 4);
        u32(v);
    }
    void f64(double x) {
        quint64 v;
        std::memcpy(&v, &x, 8);
        v = qToLittleEndian(v);
        bytes.append(reinterpret_cast<const char *>(&v), 8);
    }
    void xyz(V p) {
        for (double x : p.val)
            f64(x);
    }
    void pad() {
        while (bytes.size() % 4)
            u8(0);
    }
    void write(const QByteArray &s) {
        u32(s.size());
        bytes.append(s);
    }
    void take(Stream &s) {
        write(s.bytes);
        s.bytes.clear();
    }
};
Json point(V v) {
    return {{"x", v[0]}, {"y", v[1]}, {"z", v[2]}};
}
} // namespace
void writeS3m(const Scene &s, const Job &job, const QString &folder, const vector<size_t> &ids,
              const vector<cv::Vec3i> &faces) {
    const bool mesh = !faces.empty();
    const size_t count = mesh ? ids.size() : s.points.size();
    require(count > 0 && count <= 5000000 && faces.size() <= 3000000, "S3MB 数据量超出单瓦片范围");
    const QString stem = mesh ? "surface" : "cloud";
    auto vertex = [&](size_t i) -> const Ellipsoid & { return s.points[mesh ? ids[i] : i]; };
    V lo = vertex(0).p, hi = lo;
    for (size_t i = 0; i < count; i++) {
        auto &p = vertex(i);
        for (int a = 0; a < 3; a++) {
            lo[a] = std::min(lo[a], p.p[a]);
            hi[a] = std::max(hi[a], p.p[a]);
        }
    }
    V center = (hi + lo) * .5, delta = (hi - lo) * .5, origin = s.origin + center;
    auto box = [&](Stream &buf) {
        buf.xyz(V());
        for (int k = 0; k < 3; k++) {
            V v;
            v[k] = delta[k];
            buf.xyz(v);
        }
    };
    Stream lod;
    lod.u32(1);
    lod.f32(0);
    lod.u16(1);
    lod.xyz(V());
    lod.f64(cv::norm(delta));
    box(lod);
    lod.write({});
    lod.u32(1);
    for (int k = 0; k < 16; k++)
        lod.f64(k % 5 == 0 ? 1. : 0.);
    lod.u32(1);
    lod.write("geom");
    lod.write({});
    lod.pad();
    Stream attrs;
    attrs.bytes.reserve(16 * count + 64);
    attrs.u32(count);
    attrs.u16(3);
    attrs.u16(12);
    for (size_t i = 0; i < count; i++) {
        if (!(i % 262144))
            job.progress(mesh ? 94 : 57, QString("S3MB · %1 / %2").arg(i).arg(count));
        auto p = vertex(i).p - center;
        for (double d : p.val)
            attrs.f32(d);
    }
    attrs.u32(0); // no normals
    attrs.u32(count);
    attrs.u16(4);
    attrs.u16(0);
    for (size_t i = 0; i < count; i++) {
        for (double c : vertex(i).rgb.val)
            attrs.u8(qRound(clamp(c) * 255.));
        attrs.u8(255);
    }
    attrs.u32(0);
    attrs.u32(0);
    attrs.u32(0); // textures, instances, custom attributes
    attrs.write("{}");
    attrs.pad();
    attrs.u32(0); // tangent count
    Stream idx;
    idx.u32(mesh ? faces.size() * 3 : count);
    idx.u8(1);
    idx.u8(1);
    idx.u8(mesh ? 4 : 1);
    idx.u8(0);
    if (mesh)
        for (auto &tri : faces)
            for (int n : tri.val)
                idx.u32(n);
    else
        for (size_t i = 0; i < count; i++)
            idx.u32(i);
    idx.u32(1);
    idx.write("rgb0");
    idx.pad();
    Stream geom, models, textures;
    geom.write("geom");
    geom.u32(0);
    geom.take(attrs);
    geom.u32(1);
    geom.take(idx);
    box(geom);
    models.u32(1);
    models.take(geom);
    textures.u32(0);
    Json white{{"red", 1}, {"green", 1}, {"blue", 1}, {"alpha", 1}};
    Json pass{{"name", "rgb0"},
              {"type", "common"},
              {"ambient", white},
              {"diffuse", white},
              {"specular", Json{{"red", 0}, {"green", 0}, {"blue", 0}, {"alpha", 1}}},
              {"shininess", 0},
              {"cullMode", "none"},
              {"alphaMode", "opaque"},
              {"textureUnitStates", Array{}}};
    Stream package, header;
    package.u32(0);
    package.take(lod);
    package.take(models);
    package.take(textures);
    package.write(QJsonDocument(Json{{"materials", Array{Json{{"material", pass}}}}})
                      .toJson(QJsonDocument::Compact));
    package.write("{}");
    header.f32(3.01f);
    header.u32(0);
    header.u32(package.bytes.size());
    header.u32(package.bytes.size());
    QString filename = stem + ".s3mb";
    QSaveFile file(path(folder, filename));
    require(file.open(QIODevice::WriteOnly) && file.write(header.bytes) == header.bytes.size() &&
                file.write(package.bytes) == package.bytes.size() && file.commit(),
            "S3MB 写入失败");
    Json bounds{{"center", point({})},
                {"xExtent", point({delta[0], 0, 0})},
                {"yExtent", point({0, delta[1], 0})},
                {"zExtent", point({0, 0, delta[2]})}};
    save(path(folder, stem + ".scp.json"),
         {{"asset", "Mapping GS"},
          {"version", "3.01"},
          {"dataType", mesh ? "RealityMesh" : "PointCloud"},
          {"pyramidSplitType", "UnorderedTree"},
          {"lodType", "Replace"},
          {"geoBounds", Json{{"left", lo[0] + s.origin[0]},
                             {"right", hi[0] + s.origin[0]},
                             {"top", hi[1] + s.origin[1]},
                             {"bottom", lo[1] + s.origin[1]}}},
          {"heightRange", Json{{"min", lo[2] + s.origin[2]}, {"max", hi[2] + s.origin[2]}}},
          {"position", Json{{"point3D", point(origin)}, {"unit", "Meter"}}},
          {"crs", s.epsg ? outputWkt(s) : QString{}},
          {"rootTiles", Array{Json{{"url", filename}, {"boundingBox", bounds}}}},
          {"compressedPackageType", "None"}});
}
} // namespace mg
