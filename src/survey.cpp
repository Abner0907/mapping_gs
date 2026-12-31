#include "accuracy.h"
#include "quality.h"
#include "core.h"
#include <ogr_spatialref.h>
#include <QSaveFile>
#include <QTextStream>
#include <QXmlStreamReader>

namespace mg {
V unprojectGPS(V v, int code) {
    OGRSpatialReference a, b;
    require(a.importFromEPSG(code) == OGRERR_NONE && b.importFromEPSG(4326) == OGRERR_NONE,
            "无法识别输入 EPSG");
    a.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    b.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    auto t = OGRCreateCoordinateTransformation(&a, &b);
    bool ok = t && t->Transform(1, &v[0], &v[1], &v[2]);
    if (t)
        OCTDestroyCoordinateTransformation(t);
    require(ok && std::abs(v[0]) <= 180 && std::abs(v[1]) <= 90 && std::isfinite(v[2]),
            "输入坐标不能转换到 WGS84");
    return v;
}
Json posFromReference(const Json &source, int epsg, QString wkt, int vertical) {
    OGRSpatialReference base, levels, compound, wgs;
    if (!wkt.trimmed().isEmpty()) {
        require(wkt.size() <= 1048576 && base.importFromWkt(wkt.toUtf8().constData()) == OGRERR_NONE,
                "PRJ / WKT 定义无效");
    } else
        require(base.importFromEPSG(epsg) == OGRERR_NONE, "水平 EPSG 无效");
    require(base.IsGeographic() || base.IsProjected(), "POS 输入需要地理或投影坐标系");
    auto *input = &base;
    if (vertical) {
        require(base.GetAxesCount() == 2 && levels.importFromEPSG(vertical) == OGRERR_NONE &&
                    levels.IsVertical() && compound.SetCompoundCS("POS", &base, &levels) == OGRERR_NONE,
                "请指定二维水平参考系和有效的垂直 EPSG");
        input = &compound;
    }
    bool elev = input->IsCompound() || input->GetAxesCount() == 3;
    require(wgs.importFromEPSG(elev ? 4979 : 4326) == OGRERR_NONE, "WGS84 定义不可用");
    input->SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    wgs.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    OGRCoordinateTransformationOptions options;
    options.SetBallparkAllowed(false);
    std::unique_ptr<OGRCoordinateTransformation, decltype(&OGRCoordinateTransformation::DestroyCT)> tr(
        OGRCreateCoordinateTransformation(input, &wgs, options), OGRCoordinateTransformation::DestroyCT);
    require(bool(tr), "缺少精确坐标转换或必要的基准网格，请核对本地 PROJ 数据");
    Json result;
    for (auto it = source.constBegin(); it != source.constEnd(); ++it) {
        V p = vec(it.value());
        require(tr->Transform(1, &p[0], &p[1], &p[2]) && std::abs(p[0]) <= 180 && std::abs(p[1]) <= 90 &&
                    std::isfinite(p[2]),
                "POS 坐标转换失败，请核对基准、网格及覆盖范围 " + it.key());
        result[it.key()] = arr(p);
    }
    return result;
}
int prjEpsg(QString file) {
    QFile input(file);
    require(input.open(QFile::ReadOnly) && input.size() < 1024 * 1024, "无法读取 PRJ");
    OGRSpatialReference crs;
    require(crs.importFromWkt(input.readAll().constData()) == OGRERR_NONE, "无效的 WKT 定义");
    crs.AutoIdentifyEPSG();
    auto code = QString::fromLatin1(crs.GetAuthorityCode(nullptr)).toInt();
    if (!code) {

        std::unique_ptr<OGRSpatialReference> best(crs.FindBestMatch(95, "EPSG", nullptr));
        if (best)
            code = QString::fromLatin1(best->GetAuthorityCode(nullptr)).toInt();
    }
    require(code > 0 && crs.IsProjected() && std::abs(crs.GetLinearUnits() - 1) < 1e-6,
            "需要可识别 EPSG 的米制投影 PRJ");
    return code;
}
KmlAreas kmlAreas(QString file) {
    KmlAreas areas;
    bool inner = false;
    QFile f(file);
    require(f.open(QFile::ReadOnly), "无法打开 KML");
    // Identify GeoJSON by content so a downloaded layer and a local file
    // take exactly the same path, including holes and multipolygons.
    auto header = f.peek(4096).trimmed();
    if (header.startsWith('{')) {
        require(f.size() <= 32 * 1024 * 1024, "GeoJSON 文件超过 32 MiB");
        auto obj = QJsonDocument::fromJson(f.readAll()).object();
        require(!obj.contains("crs"), "只接受 WGS84 经纬度 GeoJSON，请先重投影");
        auto polygon = [&](QJsonArray rings) {
            require(!rings.empty(), "空面");
            QList<QPolygonF> boundaries;
            for (auto points : rings) {
                QPolygonF ring;
                for (auto value : points.toArray()) {
                    auto p = value.toArray();
                    require(p.size() >= 2 && p.at(0).isDouble() && p.at(1).isDouble() &&
                                std::abs(p.at(0).toDouble()) <= 180 &&
                                std::abs(p.at(1).toDouble()) <= 90,
                            "GeoJSON 经纬度无效");
                    ring << QPointF(p.at(0).toDouble(), p.at(1).toDouble());
                }
                require(ring.size() >= 4 && ring.first() == ring.last(), "GeoJSON 边界未闭合");
                ring.removeLast();
                boundaries.append(ring);
            }
            areas.append(boundaries);
        };
        auto features = obj["type"] == "FeatureCollection" ? obj["features"].toArray() : Array{obj};
        for (auto item : features) {
            auto g = item.toObject();
            if (g["type"] == "Feature")
                g = g["geometry"].toObject();
            auto coords = g["coordinates"].toArray();
            if (g["type"] == "Polygon")
                polygon(coords);
            else if (g["type"] == "MultiPolygon") {
                require(!coords.empty(), "多面为空");
                for (auto sub : coords)
                    polygon(sub.toArray());
            } else
                require(false, "仅支持面及多面 GeoJSON 图层");
        }
        require(!areas.empty(), "GeoJSON 没有有效边界");
        return areas;
    }
    QXmlStreamReader xml(&f);
    while (!xml.atEnd()) {
        xml.readNext();
        if (xml.isStartElement() && xml.name() == u"innerBoundaryIs")
            inner = true;
        if (xml.isEndElement() && xml.name() == u"innerBoundaryIs")
            inner = false;
        if (!xml.isStartElement() || xml.name() != u"LinearRing")
            continue;
        while (xml.readNextStartElement()) {
            if (xml.name() != u"coordinates") {
                xml.skipCurrentElement();
                continue;
            }
            QPolygonF p;
            for (auto pair : xml.readElementText().simplified().split(" ", Qt::SkipEmptyParts)) {
                bool a, b;
                double x = pair.section(',', 0, 0).toDouble(&a),
                       y = pair.section(',', 1, 1).toDouble(&b);
                require(a && b && std::abs(x) <= 180 && std::abs(y) <= 90, "经纬度无效");
                p << QPointF(x, y);
            }
            if (p.size() > 1 && p.first() == p.last())
                p.removeLast();
            require(p.size() >= 3 && !xml.hasError(), "边界至少需要三个顶点");
            if (!inner)
                areas.append(QList<QPolygonF>{});
            require(!areas.isEmpty(), "内环缺少外环");
            areas.last().append(p);
        }
    }
    require(!xml.hasError() && !areas.isEmpty(), "KML 格式无效或未找到边界");
    return areas;
}
QPolygonF kmlBoundary(QString file) {
    return kmlAreas(file).first().first();
}

// The camera model is Cartesian. Convert ellipsoidal heights once, before
// bundle adjustment, so position priors and the reported residuals agree.
static OGRSpatialReference outputReference(int horizontal, int vertical) {
    OGRSpatialReference base, level, compound;
    require(base.importFromEPSG(horizontal) == OGRERR_NONE, "无法读取水平参考系");
    if (!vertical)
        return base;
    require(base.GetAxesCount() == 2 && level.importFromEPSG(vertical) == OGRERR_NONE &&
                level.IsVertical() && std::abs(level.GetLinearUnits() - 1.) < 1.e-8,
            "请使用米制垂直 EPSG 和二维水平参考系");
    auto name = QString("%1 + %2").arg(base.GetName(), level.GetName()).toUtf8();
    require(compound.SetCompoundCS(name.constData(), &base, &level) == OGRERR_NONE,
            "无法组合水平与垂直参考系");
    return compound;
}
QString outputWkt(const Scene &s) {
    if (!s.epsg)
        return {};
    auto ref = outputReference(s.epsg, s.stats["输出垂直 EPSG"].toInt());
    char *wkt = nullptr;
    const char *options[] = {"FORMAT=WKT2_2019", nullptr};
    require(ref.exportToWkt(&wkt, options) == OGRERR_NONE && wkt, "输出坐标系定义无效");
    auto result = QString::fromUtf8(wkt);
    CPLFree(wkt);
    return result;
}
void outputHeights(Job &j) {
    int vertical = j.cfg["verticalOut"].toInt();
    if (!vertical)
        return;
    // GCP heights are already measured in the selected vertical datum. With
    // POS disabled there are no camera priors to convert from ellipsoidal height.
    if (!j.cfg["type"].toInt() && !j.cfg["gps"].toBool(true) &&
        j.cfg["baseline"].toDouble() == 0 && !j.cfg["gcp"].toArray().isEmpty()) {
        outputReference(j.cfg["epsg"].toInt(), vertical);
        return;
    }
    require(!j.cfg["type"].toInt() && j.cfg["gps"].toBool(true), "高程参考系转换需要 WGS84 椭球高 POS");
    require(j.cfg["fusion"].toArray().empty(), "请先统一融合点云与照片的垂直基准，使用导入时高程换算");
    auto ref = outputReference(4326, vertical);
    OGRSpatialReference wgs;
    require(wgs.importFromEPSG(4979) == OGRERR_NONE, "无法读取 WGS84 三维基准");
    ref.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    wgs.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    OGRCoordinateTransformationOptions opts;
    opts.SetBallparkAllowed(false);
    std::unique_ptr<OGRCoordinateTransformation, decltype(&OGRCoordinateTransformation::DestroyCT)> tr(
        OGRCreateCoordinateTransformation(&wgs, &ref, opts), OGRCoordinateTransformation::DestroyCT);
    require(bool(tr), "缺少精确垂直基准转换网格，不能仅修改高程标签");
    Json pos = j.cfg["pos"].toObject();
    int converted = 0;
    for (auto file : j.photos()) {
        auto item = pos.contains(file) ? std::optional<V>(vec(pos[file])) : gps(file);
        if (!item)
            continue;
        V p = *item;
        require(tr->Transform(1, &p[0], &p[1], &p[2]) && std::isfinite(cv::norm(p)),
                "高程转换失败，请检查网格覆盖 " + file);
        pos[file] = arr(p);
        ++converted;
    }
    require(converted >= 3, "高程转换至少需要三个有效 POS");
    j.cfg["pos"] = pos;
}
void outputFrame(Scene &s, const Json &cfg) {
    if (int v = cfg["verticalOut"].toInt()) {
        require(s.epsg && s.unit == "m", "无法建立米制垂直参考系");
        s.stats["输出垂直 EPSG"] = v;
    }
    if (cfg["outputFrame"].toInt() != 1)
        return;
    require(cfg["fusion"].toArray().empty(), "融合请选已知坐标系，完成融合后再转换坐标");
    double yaw = cfg["localAngle"].toDouble() * CV_PI / 180.;
    double c = std::cos(yaw), t = std::sin(yaw);
    Similarity local;
    local.rotation = M(c, -t, 0, t, c, 0, 0, 0, 1);
    V offset(cfg["localX"].toDouble(), cfg["localY"].toDouble(), cfg["localZ"].toDouble());
    require(std::isfinite(yaw + cv::norm(offset)), "任意坐标系参数无效");
    // Preserve the relation to the surveyed origin without attaching a wrong CRS.
    s.stats["任意坐标系基准"] = Json{{"sourceEPSG", s.epsg},
                                     {"sourceOrigin", arr(s.origin)},
                                     {"localOrigin", arr(offset)},
                                     {"rotationCCW", cfg["localAngle"].toDouble()},
                                     {"sourceVertical", s.stats.take("输出垂直 EPSG").toInt()}};
    transform(s, local);
    s.epsg = 0;
    s.origin = offset;
}

void rebase(Scene &s, Json cfg) {
    if (cfg["origin"].toArray().size() != 3)
        return;
    V origin = vec(cfg["origin"]);
    Similarity shift;
    shift.translation = s.origin - origin;
    require(cv::norm(shift.translation) < 200000, "原点距离模型过远，请检查坐标系和单位");
    transform(s, shift);
    s.origin = origin;
}
QString csvText(QString v) {
    if (!v.isEmpty() && QString("=+-@\t\r").contains(v.front()))
        v.prepend('\'');
    return "\"" + v.replace("\"", "\"\"") + "\"";
}
void cameraReport(Scene &s, const Job &j, QString out) {
    QSaveFile f(path(out, "cameras.csv"));
    require(f.open(QFile::WriteOnly), "无法创建相机报告");
    QTextStream t(&f);
    t.setGenerateByteOrderMark(true);
    t.setRealNumberPrecision(15);
    t << "photo,model,eq35_mm,located,width,height,focal_px,cx_px,cy_px,X,Y,Z,dx_m,dy_m,dz_m,residual_"
         "m,rs_x_px,rs_y_px,pos_rejected\n";
    QMap<QString, Frame> poses;
    for (auto c : s.cameras)
        poses[c.file] = c;
    auto pos = j.cfg["pos"].toObject();
    double peak = -1;
    QString worst;
    const auto local = s.stats.value("任意坐标系基准").toObject();
    const auto excluded = s.stats.value("排除定位先验的影像").toArray();
    Array original;
    const int sourceCrs = local["sourceEPSG"].toInt(s.epsg);
    s.stats.remove("最大 POS 残差 (m)");
    s.stats.remove("最大残差照片");
    for (const auto &file : j.photos()) {
        auto ex = cameraExif(file);
        auto llh = pos.contains(file) ? std::optional<V>(vec(pos[file])) : gps(file);
        original.append(photoInfo(file, ex, bool(llh)));
        t << csvText(QFileInfo(file).fileName()) << ',' << csvText(ex["model"].toString()) << ','
          << ex["eq35"].toVariant().toString() << ',';
        if (!poses.contains(file)) {
            t << "0,,,,,,,,,,,,,,,\n";
            continue;
        }
        auto c = poses[file];
        const bool rejected = excluded.contains(QFileInfo(file).fileName());
        V p = c.eye + s.origin;
        t << "1," << c.w << ',' << c.h << ',' << c.focal << ',' << c.cx << ',' << c.cy << ',' << p[0]
          << ',' << p[1] << ',' << p[2];
        if (llh && sourceCrs && j.cfg["gps"].toBool(true)) {
            // Compare both positions in the original projected coordinate system.
            auto d = surveyPosition(p, local) - projectGPS(*llh, sourceCrs);
            d[2] -= j.cfg["dz"].toDouble();
            t << ',' << d[0] << ',' << d[1] << ',' << d[2] << ',' << cv::norm(d);
            if (!rejected && cv::norm(d) > peak) {
                peak = cv::norm(d);
                worst = QFileInfo(file).fileName();
            }
        } else
            t << ",,,,";
        t << ',' << c.rowDrift.x << ',' << c.rowDrift.y << ',' << int(rejected) << "\n";
    }
    t.flush();
    require(t.status() == QTextStream::Ok && f.commit(), "相机报告写入失败");
    save(path(out, "capture.json"), {{"photos", original}});
    s.stats["未定位相机"] = j.photos().size() - int(s.cameras.size());
    if (peak >= 0) {
        s.stats["最大 POS 残差 (m)"] = peak;
        s.stats["最大残差照片"] = worst;
    }
}
} // namespace mg
