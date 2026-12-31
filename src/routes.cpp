#include "core.h"
#include <ogr_spatialref.h>
#include <QRegularExpression>
#include <QXmlStreamReader>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QTemporaryFile>
#include <QCryptographicHash>
#include <QDirIterator>
#include <zip.h>
#include <QXmlStreamWriter>
namespace mg {
// Offline WPML export. Heights in both documents use the same explicit
// takeoff datum. Refuse unsupported actions instead of silently dropping them.
void pilotPackage(QString file, const Scene &s, const Json &plan, double launchZ, double climb) {
    auto points = plan["points"].toArray();
    const QString aircraft = plan["aircraft"].toString().trimmed().toUpper();
    require(aircraft == "M3E" || aircraft == "M3T", "当前 KMZ 支持 M3E、M3T，请核对飞行器型号");
    require(s.unit == "m" && s.epsg && points.size() >= 2 && points.size() <= 65535,
            "请使用米制投影模型，设置 2 至 65535 个航点");
    require(std::isfinite(launchZ) && climb >= 1.2 && climb <= 1500, "起飞点高程或起飞高度无效");
    auto speed = plan["speed"].toDouble(3);
    require(speed >= 1 && speed <= 15, "KMZ 初速范围为 1 至 15 m/s");
    auto yaw = plan["yaw"].toString();
    require(yaw == "朝向目标" || yaw == "沿航向" || yaw == "保持初始", "机头朝向未设置");
    auto finish = plan["finish"].toString();
    require(finish == "返航" || finish == "悬停" || finish == "原地降落", "结束动作未设置");
    auto decimal = [](double d) { return QString::number(d, 'f', 7); };
    auto doc = [&](bool edit) {
        QByteArray xml;
        QXmlStreamWriter w(&xml);
        w.writeStartDocument();
        w.writeStartElement("kml");
        w.writeDefaultNamespace("http://www.opengis.net/kml/2.2");
        w.writeNamespace("http://www.dji.com/wpmz/1.0.2", "wpml");
        w.writeStartElement("Document");
        auto start = [&](QString k) { w.writeStartElement("wpml:" + k); };
        auto end = [&] { w.writeEndElement(); };
        auto field = [&](QString k, QString v) { w.writeTextElement("wpml:" + k, v); };
        if (edit) {
            field("author", "Mapping GS");
            auto now = QString::number(QDateTime::currentMSecsSinceEpoch());
            field("createTime", now);
            field("updateTime", now);
        }
        start("missionConfig");
        field("flyToWaylineMode", "safely");
        field("finishAction", finish == "返航"       ? "goHome"
                              : finish == "原地降落" ? "autoLand"
                                                     : "noAction");
        field("exitOnRCLost", "executeLostAction");
        field("executeRCLostAction", "goBack");
        field("takeOffSecurityHeight", decimal(climb));
        field("globalTransitionalSpeed", decimal(speed));
        start("droneInfo");
        field("droneEnumValue", "77");
        field("droneSubEnumValue", aircraft == "M3E" ? "0" : "1");
        end();
        start("payloadInfo");
        field("payloadEnumValue", aircraft == "M3E" ? "66" : "67");
        field("payloadPositionIndex", "0");
        end();
        end();
        w.writeStartElement("Folder");
        if (edit)
            field("templateType", "waypoint");
        field("templateId", "0");
        if (edit) {
            start("waylineCoordinateSysParam");
            field("coordinateMode", "WGS84");
            field("heightMode", "relativeToStartPoint");
            end();
        } else {
            field("executeHeightMode", "relativeToStartPoint");
            field("waylineId", "0");
        }
        field("autoFlightSpeed", decimal(speed));
        const QString turn = "toPointAndStopWithDiscontinuityCurvature";
        if (edit) {
            field("gimbalPitchMode", "usePointSetting");
            start("globalWaypointHeadingParam");
            field("waypointHeadingMode", "followWayline");
            field("waypointHeadingPathMode", "followBadArc");
            end();
            field("globalWaypointTurnMode", turn);
            field("globalUseStraightLine", "1");
        }
        bool recording = false;
        for (int i = 0; i < points.size(); i++) {
            auto item = points[i].toObject();
            auto eye = vec(item["eye"]), target = cameraAim(item);
            auto ll = unprojectGPS(eye + s.origin, s.epsg);
            auto dest = unprojectGPS(target + s.origin, s.epsg);
            double h = eye[2] + s.origin[2] - launchZ;
            const auto d = target - eye;
            auto pitch = std::atan2(d[2], std::hypot(d[0], d[1])) * 180 / CV_PI;
            auto lon = (dest[0] - ll[0]) * CV_PI / 180, lat = ll[1] * CV_PI / 180,
                 to = dest[1] * CV_PI / 180;
            auto bearing =
                std::atan2(std::sin(lon) * std::cos(to),
                           std::cos(lat) * std::sin(to) - std::sin(lat) * std::cos(to) * std::cos(lon)) *
                180 / CV_PI;
            if (!item["aim"].toBool(true) && std::hypot(d[0], d[1]) < 1.e-7) {
                auto heading = item;
                heading["pitch"] = 0;
                auto dst = unprojectGPS(cameraAim(heading) + s.origin, s.epsg);
                double toLat = dst[1] * CV_PI / 180, dl = (dst[0] - ll[0]) * CV_PI / 180;
                bearing = std::atan2(std::sin(dl) * std::cos(toLat),
                                     std::cos(lat) * std::sin(toLat) -
                                         std::sin(lat) * std::cos(toLat) * std::cos(dl)) *
                          180 / CV_PI;
            }
            double velocity = item["speed"].toDouble(speed);
            auto invalid =
                QString("第 %1 个航点超出支持范围，请检查相对高度、速度、俯仰角、目标及变焦").arg(i + 1);
            require(cv::norm(d) > .01 && h > 0 && h <= 1500 && velocity >= 1 && velocity <= 15 &&
                        std::abs(ll[0]) <= 180 && std::abs(ll[1]) <= 90 && std::isfinite(bearing) &&
                        pitch >= -90 && pitch <= 0 && item["zoom"].toDouble(1) == 1,
                    invalid);
            w.writeStartElement("Placemark");
            w.writeStartElement("Point");
            w.writeTextElement("coordinates",
                               QString::number(ll[0], 'f', 10) + "," + QString::number(ll[1], 'f', 10));
            end();
            auto index = QString::number(i);
            field("index", index);
            if (edit) {
                field("ellipsoidHeight", decimal(h));
                field("height", decimal(h));
                for (auto k : {"useGlobalHeight", "useGlobalSpeed", "useGlobalHeadingParam",
                               "useGlobalTurnParam"})
                    field(k, "0");
            } else
                field("executeHeight", decimal(h));
            field("waypointSpeed", decimal(velocity));
            start("waypointHeadingParam");
            field("waypointHeadingMode", yaw == "朝向目标" || !item["aim"].toBool(true)
                                             ? "smoothTransition"
                                         : yaw == "沿航向" ? "followWayline"
                                                           : "fixed");
            if (yaw == "朝向目标" || !item["aim"].toBool(true))
                field("waypointHeadingAngle", decimal(bearing));
            field("waypointHeadingPathMode", "followBadArc");
            end();
            start("waypointTurnParam");
            field("waypointTurnMode", turn);
            field("waypointTurnDampingDist", "0");
            end();
            field("useStraightLine", "1");
            if (edit)
                field("gimbalPitchAngle", decimal(pitch));
            start("actionGroup");
            field("actionGroupId", index);
            field("actionGroupStartIndex", index);
            field("actionGroupEndIndex", index);
            field("actionGroupMode", "sequence");
            start("actionTrigger");
            field("actionTriggerType", "reachPoint");
            end();
            int id = 0;
            auto action = [&](QString kind) {
                start("action");
                field("actionId", QString::number(id++));
                field("actionActuatorFunc", kind);
                start("actionActuatorFuncParam");
                if (kind != "hover")
                    field("payloadPositionIndex", "0");
            };
            action("gimbalRotate");
            field("gimbalRotateMode", "absoluteAngle");
            field("gimbalPitchRotateEnable", "1");
            field("gimbalPitchRotateAngle", decimal(pitch));
            for (auto k : {"gimbalRollRotateEnable", "gimbalRollRotateAngle", "gimbalYawRotateEnable",
                           "gimbalYawRotateAngle", "gimbalRotateTimeEnable", "gimbalRotateTime"})
                field(k, "0");
            end();
            end();
            const QString cmd = item["action"].toString("无");
            const double hold = item["hold"].toDouble();
            require(hold >= 0 && hold <= 3600 && (cmd != "悬停" || hold > 0), "悬停时长无效");
            if (hold > 0) {
                action("hover");
                field("hoverTime", decimal(hold));
                end();
                end();
            }
            if (cmd == "拍照" || cmd == "开始录像" || cmd == "结束录像") {
                require(cmd == "结束录像" ? recording : !recording,
                        "录像开始与结束动作不匹配，录像中不支持拍照");
                action(cmd == "拍照" ? "takePhoto" : cmd == "开始录像" ? "startRecord" : "stopRecord");
                if (cmd != "结束录像")
                    field("fileSuffix", "point" + index);
                field("payloadLensIndex", "wide");
                field("useGlobalPayloadLensIndex", "0");
                recording = cmd == "开始录像";
                end();
                end();
            } else
                require(cmd == "无" || cmd == "悬停", "不支持的航点动作");
            end();
            end();
        }
        require(!recording, "请设置结束录像动作");
        w.writeEndDocument();
        require(!w.hasError(), "WPML 写入失败");
        return xml;
    };
    auto editable = doc(true), executable = doc(false);
    const std::pair<const char *, QByteArray *> entries[] = {{"wpmz/template.kml", &editable},
                                                             {"wpmz/waylines.wpml", &executable}};
    QTemporaryDir tmp;
    require(tmp.isValid(), "无法创建航线暂存目录");
    auto name = tmp.filePath("inspection.kmz");
    auto z = zip_open(name.toUtf8(), ZIP_CREATE | ZIP_EXCL, nullptr);
    require(z, "无法创建 KMZ");
    for (auto &entry : entries) {
        auto data = zip_source_buffer(z, entry.second->constData(), entry.second->size(), 0);
        if (!data || zip_file_add(z, entry.first, data, ZIP_FL_ENC_UTF_8) < 0) {
            if (data)
                zip_source_free(data);
            zip_discard(z);
            throw std::runtime_error("航线文件打包失败");
        }
    }
    if (zip_close(z) != 0) {
        zip_discard(z);
        throw std::runtime_error("KMZ 写入失败");
    }
    // Verify both independently parsed WPML documents before publication.
    std::unique_ptr<zip_t, decltype(&zip_discard)> check(
        zip_open(name.toUtf8(), ZIP_RDONLY | ZIP_CHECKCONS, nullptr), zip_discard);
    require(check && zip_get_num_entries(check.get(), 0) == 2, "KMZ 结构校验失败");
    for (auto &entry : entries) {
        std::unique_ptr<zip_file_t, decltype(&zip_fclose)> part(zip_fopen(check.get(), entry.first, 0),
                                                                zip_fclose);
        QByteArray unpacked(entry.second->size(), Qt::Uninitialized);
        require(part && zip_fread(part.get(), unpacked.data(), unpacked.size()) == unpacked.size() &&
                    unpacked == *entry.second,
                "航线压缩校验失败");
        QXmlStreamReader xml(unpacked);
        int count = 0;
        while (!xml.atEnd())
            if (xml.readNext() == QXmlStreamReader::StartElement &&
                xml.name() == QStringLiteral("Placemark"))
                ++count;
        require(!xml.hasError() && count == points.size(), "航点数量或文档结构不一致");
    }
    QFile in(name);
    QSaveFile out(file);
    require(in.open(QIODevice::ReadOnly) && out.open(QIODevice::WriteOnly) &&
                out.write(in.readAll()) == in.size() && out.commit(),
            "保存 KMZ 失败");
}

static QStringList missionGeometry(const QByteArray &data, bool pilot) {
    QXmlStreamReader xml(data);
    QStringList points;
    int marks = 0, indexed = 0;
    bool root = false, model = false;
    while (!xml.atEnd()) {
        auto token = xml.readNext();
        require(token != QXmlStreamReader::DTD, "航线不应包含外部文档定义");
        if (!xml.isStartElement())
            continue;
        auto name = xml.name();
        if (!root) {
            root = name == u"kml" && xml.namespaceUri() == u"http://www.opengis.net/kml/2.2";
            require(root, "航线 KML 根节点错误");
        } else if (name == u"Placemark") {
            ++marks;
        } else if (name == u"droneEnumValue" || name == u"droneSubEnumValue" || name == u"index") {
            bool primary = name == u"droneEnumValue", index = name == u"index";
            require(xml.namespaceUri() == u"http://www.dji.com/wpmz/1.0.2", "未知 WPML 版本");
            auto text = xml.readElementText();
            if (index)
                require(text == QString::number(indexed++), "航点索引不连续");
            else {
                points << text;
                model |= primary;
            }
        } else if (name == u"coordinates") {
            auto list = xml.readElementText().simplified().split(' ', Qt::SkipEmptyParts);
            require(!list.isEmpty() && (!pilot || list.size() == 1), "缺失航点坐标");
            for (auto &point : list) {
                auto fields = point.split(',');
                require(fields.size() == 2 || fields.size() == 3, "航点坐标列数错误");
                for (int i = 0; i < fields.size(); ++i) {
                    bool ok = false;
                    double value = fields[i].toDouble(&ok);
                    require(ok && std::isfinite(value) && (i == 2 || std::abs(value) <= (i ? 90 : 180)),
                            "航点坐标超出范围");
                }
            }
            points << list.join(' ');
        }
    }
    require(!xml.hasError() && marks > 0 && points.size() == marks + (pilot ? 2 : 0) &&
                (!pilot || (model && indexed == marks)),
            "航线文档不完整");
    return points;
}

static void verifyMissionCopy(const QString &file, const QByteArray &bytes, bool pilot) {
    if (!pilot) {
        missionGeometry(bytes, false);
        return;
    }
    std::unique_ptr<zip_t, decltype(&zip_discard)> zip(
        zip_open(file.toUtf8(), ZIP_RDONLY | ZIP_CHECKCONS, nullptr), zip_discard);
    require(zip && zip_get_num_entries(zip.get(), 0) == 2, "KMZ 目录错误");
    QStringList planned;
    for (auto part : {"wpmz/template.kml", "wpmz/waylines.wpml"}) {
        zip_stat_t stat;
        require(zip_stat(zip.get(), part, 0, &stat) == 0 && stat.size > 0 &&
                    stat.size <= 32 * 1024 * 1024,
                "KMZ 文档缺失或过大");
        std::unique_ptr<zip_file_t, decltype(&zip_fclose)> input(zip_fopen(zip.get(), part, 0),
                                                                 zip_fclose);
        QByteArray raw(stat.size, Qt::Uninitialized);
        char extra;
        require(input && zip_fread(input.get(), raw.data(), raw.size()) == raw.size() &&
                    zip_fread(input.get(), &extra, 1) == 0,
                "KMZ 文档损坏");
        auto actual = missionGeometry(raw, true);
        require(planned.empty() || planned == actual, "航线模板与执行文件的机型或坐标不一致");
        planned = actual;
    }
}

// Publish on mounted media without replacing an existing mission. Compare
// the bytes read back from the destination before showing a success message.
void copyPilotPackage(const QString &source, const QString &destination) {
    QFileInfo file(source), target(destination);
    require(file.isFile() && !file.isSymLink() && file.size() > 0 && file.size() <= 268435456 &&
                (file.suffix().toLower() == "kmz" || file.suffix().toLower() == "kml") &&
                target.suffix().toLower() == file.suffix().toLower() && !target.exists() &&
                !target.isSymLink(),
            "请选择扩展名一致的新航线文件，已有文件不会被覆盖");
    QFile input(source);
    require(input.open(QFile::ReadOnly), "无法读取导出的航线");
    auto bytes = input.readAll();
    require(bytes.size() == file.size(), "航线文件读取不完整");
    QTemporaryFile temp(target.dir().filePath(".mapping-transfer-XXXXXX"));
    require(temp.open() && temp.write(bytes) == bytes.size() && temp.flush(),
            "设备不可写或剩余空间不足");
    temp.close();
    QFile copied(temp.fileName());
    require(copied.open(QFile::ReadOnly) && copied.readAll() == bytes, "介质回读不一致");
    copied.close();
    verifyMissionCopy(temp.fileName(), bytes, file.suffix().toLower() == "kmz");
    require(temp.rename(destination), "目标文件已存在或无法写入，请更换名称");
    temp.setAutoRemove(false);
}
// Read a standard Terra export or a third-party background in a separate
// scene. Never replace the user's active reconstruction or copy it to the cache.
static void readTile(const QString &file, Scene &scene, vector<cv::Vec3i> &faces) {
    QFile obj(file);
    require(obj.open(QIODevice::ReadOnly), "无法读取巡检网格 " + file);
    const int base = int(scene.points.size());
    const auto previousFaces = faces.size();
    while (!obj.atEnd()) {
        auto line = obj.readLine(1048576);
        require(line.size() < 1048575, "OBJ 行长度超限");
        if (!line.isEmpty() && line[0] != 'v' && line[0] != 'f' && !line.startsWith(" "))
            continue;
        auto parts = line.split('#').first().simplified().split(' ');
        if (parts[0] == "v") {
            require(parts.size() >= 4 && scene.points.size() < 5000000, "OBJ 顶点无效或超过 500 万");
            Ellipsoid p;
            for (int k = 0; k < 3; k++) {
                bool ok;
                p.p[k] = parts[k + 1].toDouble(&ok);
                require(ok && std::isfinite(p.p[k]), "OBJ 顶点坐标无效");
                if (parts.size() >= 7) {
                    double c = parts[k + 4].toDouble(&ok);
                    require(ok && std::isfinite(c), "OBJ 顶点颜色无效");
                    p.rgb[k] = c;
                }
            }
            if (std::max({p.rgb[0], p.rgb[1], p.rgb[2]}) > 1)
                p.rgb /= 255.;
            scene.points.push_back(p);
        } else if (parts[0] == "f") {
            require(parts.size() >= 4 && parts.size() <= 1025, "OBJ 面顶点数无效");
            int first = 0, previous = 0;
            for (int k = 1; k < parts.size(); ++k) {
                bool ok;
                int id = parts[k].split('/').first().toInt(&ok);
                const int localSize = int(scene.points.size()) - base;
                require(ok && id != 0 && id >= -localSize && id <= localSize, "OBJ 面索引超出当前分块");
                int index = id < 0 ? int(scene.points.size()) + id : base + id - 1;
                if (k == 1)
                    first = index;
                if (k >= 3) {
                    require(faces.size() < 10000000, "OBJ 面数过多");
                    faces.emplace_back(first, previous, index);
                }
                previous = index;
            }
        }
    }
    require(faces.size() > previousFaces, "OBJ 没有可用面 " + file);
}
Scene inspectionReference(QString file, vector<cv::Vec3i> &faces) {
    faces.clear();
    QFileInfo info(file);
    bool multi = info.fileName().compare("metadata.xml", Qt::CaseInsensitive) == 0;
    if (!multi && info.suffix().toLower() != "obj") {
        auto scene = readCloud(file);
        require(scene.unit == "m" && !scene.points.empty(), "巡检底图需要米制点云");
        return scene;
    }
    Scene scene;
    QStringList tiles;
    auto metadata = multi ? file : info.dir().filePath("metadata.xml");
    if (multi) {
        require(!info.isSymLink() && info.isFile(), "选择模型根目录下的 metadata.xml");
        QDirIterator files(info.absolutePath(), QDir::Files | QDir::NoSymLinks,
                           QDirIterator::Subdirectories);
        while (files.hasNext()) {
            QFileInfo tile(files.next());
            if (tile.fileName().compare("metadata.xml", Qt::CaseInsensitive) == 0)
                require(tile.absoluteFilePath() == info.absoluteFilePath(),
                        "目录含多个模型基准，请选择具体成果目录");
            if (tile.suffix().compare("obj", Qt::CaseInsensitive) == 0) {
                require(tiles.size() < 4096, "外部网格分块超过 4096 个，请按区导入");
                tiles.append(tile.absoluteFilePath());
            }
        }
        require(!tiles.empty(), "此模型目录缺少 OBJ 分块，请先导出 OBJ 格式");
        tiles.sort();
    } else
        tiles << file;
    QCryptographicHash identity(QCryptographicHash::Sha256);
    auto identify = [&](const QString &path) {
        QFileInfo item(path);
        identity.addData(item.canonicalFilePath().toUtf8() + ":" + QByteArray::number(item.size()) +
                         ":" + QByteArray::number(item.lastModified().toMSecsSinceEpoch()) + "\n");
    };
    if (QFileInfo::exists(metadata))
        identify(metadata);
    for (const auto &tile : tiles) {
        identify(tile);
        readTile(tile, scene, faces);
    }
    scene.stats["外部网格分块"] = tiles.size();
    scene.stats["外部模型标识"] = QString::fromLatin1(identity.result().toHex());
    if (QFileInfo::exists(metadata)) {
        QFile xml(metadata);
        require(xml.open(QIODevice::ReadOnly) && xml.size() < 4 * 1024 * 1024, "网格元数据无法读取");
        QXmlStreamReader input(&xml);
        bool origin = false;
        while (!input.atEnd()) {
            input.readNext();
            if (!input.isStartElement())
                continue;
            if (input.name() == u"SRS") {
                auto value = input.readElementText().trimmed();
                auto epsg =
                    QRegularExpression("^EPSG:(\\d+)$", QRegularExpression::CaseInsensitiveOption)
                        .match(value);
                if (epsg.hasMatch())
                    scene.epsg = epsg.captured(1).toInt();
            } else if (input.name() == u"SRSOrigin") {
                auto a = input.readElementText().trimmed().split(QRegularExpression("[,\\s]+"),
                                                                 Qt::SkipEmptyParts);
                require(a.size() == 3, "SRSOrigin 格式无效");
                for (int k = 0; k < 3; ++k) {
                    bool ok;
                    scene.origin[k] = a[k].toDouble(&ok);
                    require(ok && std::isfinite(scene.origin[k]), "原点坐标无效");
                }
                origin = true;
            }
        }
        require(!input.hasError(), "网格元数据 XML 无效");
        if (scene.epsg && origin) {
            OGRSpatialReference ref;
            require(ref.importFromEPSG(scene.epsg) == OGRERR_NONE && ref.IsProjected() &&
                        std::abs(ref.GetLinearUnits() - 1.) < 1.e-8,
                    "需要米制投影坐标系");
            scene.unit = "m";
        } else
            scene.epsg = 0;
    }
    return scene;
}

V cameraAim(const Json &p) {
    if (p["aim"].toBool(true))
        return vec(p["target"]);
    double yaw = p["bearing"].toDouble(NAN);
    double pitch = p["pitch"].toDouble(NAN);
    require(std::isfinite(yaw) && std::abs(yaw) <= 360 && std::isfinite(pitch) && std::abs(pitch) <= 90,
            "手动相机方向超出范围");
    yaw *= CV_PI / 180;
    pitch *= CV_PI / 180;
    // A projected reference ray, independent of the tracked object's location.
    return vec(p["eye"]) +
           10. * V(std::sin(yaw) * std::cos(pitch), std::cos(yaw) * std::cos(pitch), std::sin(pitch));
}
Frame targetFrame(V eye, V target, double zoom, double ratio) {
    require(std::isfinite(zoom) && zoom > 0 && std::isfinite(ratio) && ratio >= .1 && ratio <= 10,
            "焦距倍率或画幅无效");
    auto direction = target - eye;
    require(cv::norm(direction) > 1.e-5, "航点与目标点重叠");
    auto z = cv::normalize(direction);
    V x = cv::normalize(z.cross(std::abs(z[2]) > .995 ? V(0, 1, 0) : V(0, 0, 1)));
    V y = z.cross(x);
    Frame f;
    f.eye = eye;
    f.w = 640;
    f.h = qRound(f.w / ratio);
    f.cx = (f.w - 1) * .5;
    f.cy = (f.h - 1) * .5;
    f.focal = f.w * zoom * 2 / 3;
    for (int k = 0; k < 3; ++k) {
        f.axes(0, k) = x[k];
        f.axes(1, k) = y[k];
        f.axes(2, k) = z[k];
    }
    return f;
}
Frame inspectionFrame(const Json &p, double zoom, double ratio) {
    auto f = targetFrame(vec(p["eye"]), cameraAim(p), zoom, ratio);
    if (!p["aim"].toBool(true)) {
        // At nadir the look vector alone does not specify the image rotation.
        double yaw = p["bearing"].toDouble() * CV_PI / 180;
        V right{std::cos(yaw), -std::sin(yaw), 0};
        V forward{f.axes(2, 0), f.axes(2, 1), f.axes(2, 2)};
        V down = forward.cross(right);
        for (int i = 0; i < 3; ++i) {
            f.axes(0, i) = right[i];
            f.axes(1, i) = down[i];
        }
    }
    return f;
}
// Closest point between two bounded segments. Clamp each parameter again
// when the other endpoint is active. Degenerate legs are allowed.
static double segmentGap2(V p, V q, V r, V s) {
    V a = q - p, b = s - r, d = p - r;
    double aa = a.dot(a), bb = b.dot(b), ab = a.dot(b), ad = a.dot(d), bd = b.dot(d);
    double det = aa * bb - ab * ab;
    double t = det > 1e-14 * aa * bb ? clamp((ab * bd - bb * ad) / det) : 0;
    double u = bb > 1e-24 ? clamp((ab * t + bd) / bb) : 0;
    if (aa > 1e-24)
        t = clamp((ab * u - ad) / aa);
    auto gap = d + a * t - b * u;
    return gap.dot(gap);
}
// Mesh distance includes sheet interiors. Point clouds still represent
// samples only. No unobserved surfaces are inferred for a clearance test.
double clearance(const Scene &s, V a, V b, const vector<cv::Vec3i> &faces) {
    V line = b - a;
    double sq = std::max(1e-24, line.dot(line)), best = INFINITY;
    for (auto &p : s.points) {
        V ap = p.p - a, d = ap - line * clamp(line.dot(ap) / sq);
        best = std::min(best, d.dot(d));
    }
    for (auto &face : faces) {
        V p = s.points.at(face[0]).p, q = s.points.at(face[1]).p, r = s.points.at(face[2]).p;
        // Cheap interval rejection before the exact test.
        bool outside = false;
        for (int k = 0; k < 3; ++k) {
            double d = std::max(std::min({p[k], q[k], r[k]}) - std::max(a[k], b[k]),
                                std::min(a[k], b[k]) - std::max({p[k], q[k], r[k]}));
            if (d > 0 && d * d >= best) {
                outside = true;
                break;
            }
        }
        if (outside)
            continue;
        V n = (q - p).cross(r - p);
        double area = n.dot(n);
        if (area > 1e-24) {
            auto inside = [&](V x) {
                return n.dot((q - p).cross(x - p)) >= -area * 1e-12 &&
                       n.dot((r - q).cross(x - q)) >= -area * 1e-12 &&
                       n.dot((p - r).cross(x - r)) >= -area * 1e-12;
            };
            double da = n.dot(a - p), db = n.dot(b - p);
            if (da * db <= 0 && da != db && inside(a + line * (da / (da - db))))
                return 0;
            if (inside(a))
                best = std::min(best, da * da / area);
            if (inside(b))
                best = std::min(best, db * db / area);
        }
        best =
            std::min({best, segmentGap2(a, b, p, q), segmentGap2(a, b, q, r), segmentGap2(a, b, r, p)});
    }
    return std::sqrt(best);
}
void routeKml(QString file, const Scene &s, Json plan) {
    auto points = plan["points"].toArray();
    require(s.epsg && s.unit == "m", "KML 需要米制投影及 EPSG");
    require(points.size() >= 2, "至少需要两个航点");
    auto coords = [&](QJsonValue p) {
        auto llh = unprojectGPS(vec(p) + s.origin, s.epsg);
        return QString("%1,%2,%3")
            .arg(llh[0], 0, 'f', 10)
            .arg(llh[1], 0, 'f', 10)
            .arg(llh[2], 0, 'f', 4);
    };
    QSaveFile out(file);
    require(out.open(QFile::WriteOnly), "无法写入 KML");
    QXmlStreamWriter w(&out);
    w.setAutoFormatting(true);
    w.writeStartDocument();
    w.writeStartElement("kml");
    w.writeDefaultNamespace("http://www.opengis.net/kml/2.2");
    w.writeStartElement("Document");
    w.writeTextElement("name", plan["name"].toString() + " · 巡检草稿");
    w.writeTextElement("description", "仅用于可视化。高度沿用模型基准，未作垂直基准转换或空域检查。");
    auto fields = [&](Json data) {
        w.writeStartElement("ExtendedData");
        for (auto k : data.keys()) {
            if (data[k].isArray())
                continue;
            w.writeStartElement("Data");
            w.writeAttribute("name", k);
            w.writeTextElement("value", data[k].toVariant().toString());
            w.writeEndElement();
        }
        w.writeEndElement();
    };
    QStringList line;
    for (auto item : points) {
        auto p = item.toObject();
        line << coords(p["eye"]);
        for (auto key : {"eye", "target"}) {
            w.writeStartElement("Placemark");
            w.writeTextElement("name",
                               p["name"].toString() + (QString(key) == "eye" ? " · 航点" : " · 目标"));
            fields(p);
            w.writeStartElement("Point");
            w.writeTextElement("altitudeMode", "absolute");
            w.writeTextElement("coordinates", coords(p[key]));
            w.writeEndElement();
            w.writeEndElement();
        }
    }
    w.writeStartElement("Placemark");
    w.writeTextElement("name", "巡检折线");
    fields(plan);
    w.writeStartElement("LineString");
    w.writeTextElement("altitudeMode", "absolute");
    w.writeTextElement("coordinates", line.join(' '));
    w.writeEndDocument();
    require(!w.hasError() && out.commit(), "KML 写入失败");
}
} // namespace mg
