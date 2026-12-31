#include "core.h"
#include <QTemporaryDir>
#include <QFile>
#include <numeric>
#include <ogr_spatialref.h>
#ifdef MG_I3S
#include <i3s/i3s_writer.h>
#include <utils/utl_i3s_resource_defines.h>
#endif
namespace mg {
bool i3sAvailable() {
#ifdef MG_I3S
    return true;
#else
    return false;
#endif
}

void writeI3s(const Scene &s, const Job &job, const QString &folder, const vector<size_t> &ids,
              const vector<cv::Vec3i> &faces) {
#ifdef MG_I3S
    using namespace i3slib;
    require(s.epsg && s.unit == "m", "I3S 需要带 EPSG 的米制坐标，请先设置成果坐标系");
    OGRSpatialReference src, geo;
    require(src.importFromEPSG(s.epsg) == OGRERR_NONE && geo.importFromEPSG(4326) == OGRERR_NONE,
            "I3S 坐标系无效");
    src.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    geo.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    std::unique_ptr<OGRCoordinateTransformation, decltype(&OCTDestroyCoordinateTransformation)> tx(
        OGRCreateCoordinateTransformation(&src, &geo), OCTDestroyCoordinateTransformation);
    require(bool(tx), "无法建立 I3S 经纬度转换");
    QTemporaryDir tmp(path(folder, ".slpk-XXXXXX"));
    require(tmp.isValid(), "不能创建 I3S 临时目录");
    auto file = path(tmp.path(), "surface.slpk");
    i3s::Ctx_properties props(i3s::Max_major_versions({}));
    auto context = i3s::create_i3s_writer_context(props);
    i3s::Layer_writer::Var writer(i3s::create_mesh_layer_builder(context, file.toStdString()));
    require(bool(writer), "无法初始化 I3S 场景层");
    i3s::Layer_meta meta;
    meta.type = i3s::Layer_type::Mesh_IM;
    meta.uid = meta.name = "surface";
    meta.desc = "Mapping GS - Integrated Mesh";
    meta.sr.wkid = 4326;
    meta.timestamp = QDateTime::currentMSecsSinceEpoch();
    writer->set_layer_meta(meta);
    vector<double> lon(ids.size()), lat(ids.size());
    for (size_t n = 0; n < ids.size(); ++n) {
        V v = s.points[ids[n]].p + s.origin;
        lon[n] = v[0];
        lat[n] = v[1];
    }
    vector<int> ok(ids.size());
    require(tx->Transform(int(ids.size()), lon.data(), lat.data(), nullptr, ok.data()) &&
                std::all_of(ok.begin(), ok.end(), [](int v) { return v != 0; }),
            "I3S 投影超出范围");
    vector<size_t> order(faces.size());
    std::iota(order.begin(), order.end(), 0);
    i3s::Simple_node_data root;
    root.node_depth = 0;
    // Subdivide in the horizontal plane. Keep each face intact across spatial cuts.
    std::function<void(size_t, size_t, int)> emitBlock = [&](size_t a, size_t b, int axis) {
        if (b - a > 32768) {
            size_t mid = (a + b) / 2;
            std::nth_element(
                order.begin() + a, order.begin() + mid, order.begin() + b, [&](auto l, auto r) {
                    return s.points[ids[faces[l][0]]].p[axis] < s.points[ids[faces[r][0]]].p[axis];
                });
            emitBlock(a, mid, 1 - axis);
            emitBlock(mid, b, 1 - axis);
            return;
        }
        job.progress(93, QString("I3S 场景层 · %1 / %2 面").arg(b).arg(faces.size()));
        vector<utl::Vec3d> xyz;
        vector<i3s::Rgba8> rgba;
        for (size_t k = a; k < b; ++k)
            for (int idx : faces[order[k]].val) {
                auto &p = s.points[ids[idx]];
                xyz.emplace_back(lon[idx], lat[idx], p.p[2] + s.origin[2]);
                rgba.emplace_back(qRound(255 * clamp(p.rgb[0])), qRound(255 * clamp(p.rgb[1])),
                                  qRound(255 * clamp(p.rgb[2])), 255);
            }
        i3s::Simple_raw_mesh mesh;
        mesh.abs_xyz = xyz.data();
        mesh.vertex_count = int(xyz.size());
        mesh.MAPPING_VERTEX_RGBA = rgba.data();
        i3s::Simple_node_data node;
        node.node_depth = 1;
        node.lod_threshold = 0;
        auto id = root.children.size();
        require(writer->create_mesh_from_raw(mesh, node.mesh) == IDS_I3S_OK &&
                    writer->create_node(node, id) == IDS_I3S_OK,
                "I3S 网格节点写入失败");
        root.children.push_back(id);
    };
    emitBlock(0, faces.size(), 0);
    require(writer->create_node(root, root.children.size()) == IDS_I3S_OK &&
                writer->save() == IDS_I3S_OK,
            "I3S 根节点或归档写入失败");
    writer.reset();
    require(QFile::rename(file, path(folder, "surface.slpk")), "无法保存 I3S 场景层");
#else
    throw std::runtime_error("本机构建没有 I3S 组件");
#endif
}
} // namespace mg
