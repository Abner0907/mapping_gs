#include "fieldexport.h"
#include <gdal_priv.h>
#include <ogrsf_frmts.h>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QTextStream>

namespace mg {
// Export the saved run, not the (possibly decimated) display overlay. Rows
// in each source table are emitted by prescription(), never a free-form CSV.
void exportFieldPackage(const QString &folder, const QString &file) {
    GDALAllRegister();
    auto plan = load(path(folder, "plan.json")), summary = load(path(folder, "summary.json"));
    require(!summary.empty() && !plan.empty(), "须先应用处方或生成航线");
    require(file.endsWith(".gpkg", Qt::CaseInsensitive) && !QFileInfo(file).isSymLink(),
            "请选择有效的 .gpkg 文件");
    bool kg = plan["unit"].toString() == "kg";
    const char *unit = kg ? "kg/ha" : "L/ha";
    auto driver = GetGDALDriverManager()->GetDriverByName("GPKG");
    QTemporaryDir tmp;
    require(driver && tmp.isValid(), "缺少 GeoPackage 驱动或临时目录不可用");
    auto name = tmp.filePath("field.gpkg");
    using Ds = std::unique_ptr<GDALDataset, decltype(&GDALClose)>;
    Ds raster(static_cast<GDALDataset *>(GDALOpen(
                  path(folder, kg ? "dose_kg_per_ha.tif" : "dose_L_per_ha.tif").toUtf8(), GA_ReadOnly)),
              GDALClose);
    double gt[6];
    require(raster && raster->GetSpatialRef() && raster->GetSpatialRef()->IsProjected() &&
                raster->GetGeoTransform(gt) == CE_None,
            "找不到该批次的米制处方或坐标系");
    auto crs = raster->GetSpatialRef();
    Ds db(driver->Create(name.toUtf8(), 0, 0, 0, GDT_Unknown, nullptr), GDALClose);
    require(db && db->StartTransaction() == OGRERR_NONE, "无法创建规划数据包");
    auto layer = [&](const char *id, OGRwkbGeometryType type,
                     std::initializer_list<const char *> attrs) {
        auto l = db->CreateLayer(id, crs, type, nullptr);
        require(l, "无法建图层");
        for (auto k : attrs) {
            OGRFieldDefn col(k, QString(k) == "unit" || QString(k) == "source" || QString(k) == "status"
                                    ? OFTString
                                    : OFTReal);
            require(l->CreateField(&col) == OGRERR_NONE, "无法建规划字段");
        }
        return l;
    };
    auto put = [](OGRLayer *l, OGRGeometry &geom, std::initializer_list<double> values) {
        OGRFeature f(l->GetLayerDefn());
        int i = 0;
        for (auto v : values)
            f.SetField(i++, v);
        require(f.SetGeometry(&geom) == OGRERR_NONE && l->CreateFeature(&f) == OGRERR_NONE,
                "写入要素失败");
    };
    auto coordinates = [&](const Array &a) {
        double px = clamp(a.at(0).toDouble()) * raster->GetRasterXSize(),
               py = clamp(a.at(1).toDouble()) * raster->GetRasterYSize();
        return OGRPoint(gt[0] + gt[1] * px + gt[2] * py, gt[3] + gt[4] * px + gt[5] * py);
    };
    OGRLinearRing ring;
    for (auto v : plan["field"].toArray()) {
        auto p = coordinates(v.toArray());
        ring.addPoint(&p);
    }
    ring.closeRings();
    OGRPolygon poly;
    require(ring.getNumPoints() >= 4 && poly.addRing(&ring) == OGRERR_NONE && poly.IsValid(),
            "请检查地块自交或边界缺失");
    auto parcel = layer("field", wkbPolygon,
                        {"source", "area_m2", "total", "unit", "status", "width_m", "angle_deg"});
    {
        OGRFeature meta(parcel->GetLayerDefn());
        meta.SetField(0, plan["index"].toString().toUtf8().constData());
        meta.SetField(1, summary["有效面积 (m²)"].toDouble());
        meta.SetField(2, summary[kg ? "估算总量 (kg)" : "估算总量 (L)"].toDouble());
        meta.SetField(3, kg ? "kg" : "L");
        meta.SetField(4, "planning_only");
        meta.SetField(5, plan["width"].toDouble());
        meta.SetField(6, plan["angle"].toDouble());
        require(meta.SetGeometry(&poly) == OGRERR_NONE && parcel->CreateFeature(&meta) == OGRERR_NONE,
                "保存地块失败");
    }
    auto marks = layer("marks", wkbPoint, {"code", "radius_m", "auto_mark"});
    for (auto v : plan["marks"].toArray()) {
        auto a = v.toArray();
        auto p = coordinates(a);
        put(marks, p, {a.at(2).toDouble(), a.at(3).toDouble(), a.at(4).toBool() ? 1. : 0.});
    }
    auto read = [&](QString csv, int expected, int width, auto row) {
        QFile f(path(folder, csv));
        require(f.open(QFile::ReadOnly), "缺少规划明细 " + csv);
        QTextStream input(&f);
        input.readLine();
        int n = 0;
        while (!input.atEnd()) {
            auto a = input.readLine().split(',');
            require(a.size() == width && ++n <= expected, "作业表格式或行数异常");
            auto num = [&](int i) {
                bool ok = false;
                auto v = a.at(i).toDouble(&ok);
                require(ok && std::isfinite(v), "无效的规划坐标或用量");
                return v;
            };
            row(num, a);
        }
        require(n == expected && input.status() == QTextStream::Ok, "作业表与批次统计不一致");
    };
    if (summary.contains("独立作业条带")) {
        auto l = layer("variable_strips", wkbLineString,
                       {"segment", "rate_ha", "relative_m", "unit", "pass_id", "part"});
        read("strips.csv", summary["独立作业条带"].toInt(), 9, [&](auto num, const QStringList &) {
            OGRLineString line;
            line.addPoint(num(1), num(2));
            line.addPoint(num(3), num(4));
            OGRFeature f(l->GetLayerDefn());
            f.SetField(0, num(0));
            f.SetField(1, num(5));
            f.SetField(2, num(6));
            f.SetField(3, unit);
            f.SetField(4, num(7));
            f.SetField(5, num(8));
            require(f.SetGeometry(&line) == OGRERR_NONE && l->CreateFeature(&f) == OGRERR_NONE,
                    "条带写入失败");
        });
    }
    if (summary["停喷接驳段"].toInt() > 0) {
        auto l = layer("transfers", wkbLineString, {"from_part", "to_part", "relative_m", "rate_ha"});
        read("transfers.csv", summary["停喷接驳段"].toInt(), 8, [&](auto num, const QStringList &) {
            OGRLineString line;
            line.addPoint(num(2), num(3));
            line.addPoint(num(4), num(5));
            require(num(7) == 0, "非零接驳用量");
            OGRFeature f(l->GetLayerDefn());
            f.SetField(0, num(0));
            f.SetField(1, num(1));
            f.SetField(2, num(6));
            f.SetField(3, 0.);
            require(f.SetGeometry(&line) == OGRERR_NONE && l->CreateFeature(&f) == OGRERR_NONE,
                    "接驳段写入失败");
        });
    }
    if (summary.contains("有效作业树心")) {
        auto l =
            layer("trees", wkbPoint, {"tree_id", "radius_m", "value", "rate_ha", "relative_m", "unit"});
        read("tree-centres.csv", summary["有效作业树心"].toInt(), 7, [&](auto num, const QStringList &) {
            OGRPoint p(num(1), num(2));
            OGRFeature f(l->GetLayerDefn());
            f.SetField(0, num(0));
            for (int i = 1; i < 5; ++i)
                f.SetField(i, num(i + 2));
            f.SetField(5, unit);
            require(f.SetGeometry(&p) == OGRERR_NONE && l->CreateFeature(&f) == OGRERR_NONE,
                    "树心写入失败");
        });
    }
    if (summary.contains("果树草稿节点")) {
        bool z = summary["三维草稿"].toBool();
        auto nodes = layer("orchard_samples", z ? wkbPoint25D : wkbPoint,
                           {"part", "seq", "relative_m", "surface_m", "rate_ha", "unit"});
        auto lines = layer("orchard_parts", z ? wkbLineString25D : wkbLineString, {"part"});
        OGRLineString line;
        int part = 0, seq = 0;
        auto flush = [&] {
            if (line.getNumPoints() >= 2)
                put(lines, line, {double(part)});
            line.empty();
            seq = 0;
        };
        read("orchard-draft.csv", summary["果树草稿节点"].toInt(), 9,
             [&](auto num, const QStringList &a) {
                 if (num(0) != part) {
                     flush();
                     require(num(0) == part + 1, "规划分段不连续");
                     ++part;
                 }
                 require(part > 0 && num(1) == ++seq && a.at(8) == (kg ? "kg" : "L"),
                         "节点顺序或单位异常");
                 OGRPoint p(num(2), num(3));
                 if (z)
                     p.setZ(num(6));
                 line.addPoint(&p);
                 OGRFeature f(nodes->GetLayerDefn());
                 f.SetField(0, part);
                 f.SetField(1, seq);
                 f.SetField(2, num(4));
                 if (z)
                     f.SetField(3, num(5));
                 f.SetField(4, num(7));
                 f.SetField(5, unit);
                 require(f.SetGeometry(&p) == OGRERR_NONE && nodes->CreateFeature(&f) == OGRERR_NONE,
                         "采样点写入失败");
             });
        flush();
        require(part == summary["果树规划分段"].toInt(), "分段数不一致");
    }
    require(db->CommitTransaction() == OGRERR_NONE, "写入规划数据包失败");
    db.reset();
    QFile source(name);
    QSaveFile target(file);
    require(source.open(QFile::ReadOnly) && source.size() > 0 && target.open(QFile::WriteOnly),
            "无法保存规划包");
    while (!source.atEnd()) {
        auto block = source.read(1024 * 1024);
        require(!block.isEmpty() && target.write(block) == block.size(), "规划包写入不完整");
    }
    require(target.commit(), "保存规划包失败");
}
} // namespace mg
