#include "accuracy.h"
#include "quality.h"
#include "compute.h"
#include "lidar.h"
#include <QCryptographicHash>
#include <QUuid>
#include <QSaveFile>
#include <QDirIterator>
#include <QTextDocument>
#include <QPdfWriter>
#include <QImageReader>
#include <QElapsedTimer>
#include <zip.h>
#include <QSettings>
#include <QTemporaryDir>
#include <QCoreApplication>

namespace mg {
void pdfReport(QString file, Json report, QString title) {
    QPdfWriter pdf(file);
    pdf.setResolution(96);
    pdf.setPageSize(QPageSize(QPageSize::A4));
    QString html =
        "<body style='font-family:Noto Sans CJK SC;color:#243246'><h3 style='color:#2469d9'>MAPPING GS "
        "&nbsp; / &nbsp; SURVEY</h3><h1>" +
        title.toHtmlEscaped() +
        "</h1><table width='100%' cellspacing='0' "
        "cellpadding='7'>";
    int i = 0;
    for (auto it = report.begin(); it != report.end(); ++it) {
        QString value = it.value().isDouble() ? QString::number(it.value().toDouble(), 'g', 7)
                                              : it.value().toString();
        html +=
            QString("<tr bgcolor='%1'><td>%2</td><td>%3</td></tr>")
                .arg(++i % 2 ? "#edf3fa" : "#fafbfd", it.key().toHtmlEscaped(), value.toHtmlEscaped());
    }
    if (title == "二维地图质量报告")
        html += "</table><p>有效覆盖按输出栅格范围内的 DSM "
                "有效像元计算，自定义兴趣区域外不计入。高程标准差反映地表起伏。检查点 RMS "
                "仅在有独立检查点的情况下列出，未定尺度单位为 u。</p>";
    else if (title == "量算与测温报告")
        html += "</table><p>测温仅针对已标定栅格。未提供米制投影的距离及面积按像素统计。</p>";
    else
        html += "</table><p>PSNR 取最多八个训练视图。POS 残差为配准拟合误差，不代表独立检查点精度。u "
                "表示未定尺度的模型单位。</p>";
    QTextDocument doc;
    doc.setHtml(html);
    doc.print(&pdf);
    require(QFileInfo(file).size() > 0, "PDF 写入失败");
}
QString cacheRoot(QString project) {
    auto root = QSettings().value("cacheDirectory").toString();
    if (root.isEmpty() ||
        (QCoreApplication::instance() && QCoreApplication::instance()->property("isolated").toBool()))
        return path(project, ".temp");
    auto name = QCryptographicHash::hash(QFileInfo(project).absoluteFilePath().toUtf8(),
                                         QCryptographicHash::Sha256)
                    .toHex()
                    .left(20);
    return path(root, "MappingGS-" + QString(name));
}
QString migrateProject(QString source, QString parent) {
    QString old = QFileInfo(source).canonicalFilePath(), base = QFileInfo(parent).canonicalFilePath();
    require(!old.isEmpty() && !base.isEmpty() && QDir(base).exists() && old != "/" && base != old &&
                !base.startsWith(old + "/"),
            "目标不能位于原项目中");
    QString out = path(base, QFileInfo(old).fileName());
    require(!QFileInfo::exists(out) && !QFileInfo(out).isSymLink(), "目标项目已存在");
    QFile lock(path(old, ".mappinggs.lock"));
    require(!QFileInfo(lock.fileName()).isSymLink() && lock.open(QFile::ReadWrite) &&
                tryFileLock(lock),
            "无法锁定项目，请先停止重建");
    require(!load(path(old, "project.json")).isEmpty(), "项目清单无效");
    QString cache = cacheRoot(old), next = cacheRoot(out);
    bool external = cache != path(old, ".temp") && QDir(cache).exists();
    if (external) {
        auto c = QFileInfo(cache).canonicalFilePath();
        require(!c.isEmpty() && !QFileInfo(cache).isSymLink() && base != c &&
                    !base.startsWith(c + "/") && !c.startsWith(old + "/") && !old.startsWith(c + "/") &&
                    c != old && !QFileInfo::exists(next) && !QFileInfo(next).isSymLink(),
                "缓存目录重叠或已存在");
    }
    auto remap = [&](QString value) {
        auto replace = [&](const QString &from, const QString &to) {
            if (value == from || value.startsWith(from + "/")) {
                value = to + value.mid(from.size());
                return true;
            }
            return false;
        };
        if (!replace(cache, next) && !replace(old, out))
            replace(QFileInfo(source).absoluteFilePath(), out);
        return value;
    };
    std::function<QJsonValue(QJsonValue)> rewrite = [&](QJsonValue v) -> QJsonValue {
        if (v.isString())
            return remap(v.toString());
        if (v.isArray()) {
            Array a;
            for (auto x : v.toArray())
                a.append(rewrite(x));
            return a;
        }
        if (v.isObject()) {
            Json before = v.toObject(), after;
            for (auto it = before.begin(); it != before.end(); ++it) {
                auto k = remap(it.key());
                require(!after.contains(k), "迁移后路径冲突");
                after.insert(k, rewrite(it.value()));
            }
            return after;
        }
        return v;
    };
    auto copy = [&](const QString &from, QTemporaryDir &stage) {
        require(stage.isValid(), "无法创建临时目录");
        QDirIterator it(from, QDir::AllEntries | QDir::NoDotAndDotDot | QDir::Hidden | QDir::System,
                        QDirIterator::Subdirectories);
        while (it.hasNext()) {
            auto src = it.next();
            auto rel = QDir(from).relativeFilePath(src);
            if (rel == ".mappinggs.lock")
                continue;
            auto info = it.fileInfo();
            require(!info.isSymLink() && (info.isFile() || info.isDir()) && info.isReadable(),
                    "无法安全迁移 " + rel);
            auto dest = stage.filePath(rel);
            if (info.isDir()) {
                require(QDir().mkpath(dest), "无法建立 " + rel);
                continue;
            }
            require(QDir().mkpath(QFileInfo(dest).absolutePath()) && QFile::copy(src, dest) &&
                        QFileInfo(dest).size() == info.size(),
                    "复制失败 " + rel);
            if (info.suffix().toLower() == "json") {
                QFile doc(dest);
                require(doc.open(QIODevice::ReadOnly), "无法读取 " + rel);
                auto before = QJsonDocument::fromJson(doc.readAll());
                doc.close();
                if (!before.isNull()) {
                    QJsonValue v =
                        before.isArray() ? QJsonValue(before.array()) : QJsonValue(before.object());
                    auto after = rewrite(v);
                    if (v != after) {
                        QSaveFile dst(dest);
                        auto bytes = (after.isArray() ? QJsonDocument(after.toArray())
                                                      : QJsonDocument(after.toObject()))
                                         .toJson();
                        require(dst.open(QIODevice::WriteOnly) && dst.write(bytes) == bytes.size() &&
                                    dst.commit(),
                                "无法更新 " + rel);
                    }
                }
            }
            QFile destFile(dest);
            if (destFile.open(QIODevice::ReadWrite))
                destFile.setFileTime(info.lastModified(), QFileDevice::FileModificationTime);
        }
    };
    QTemporaryDir staging(path(base, ".moving-XXXXXX"));
    copy(old, staging);
    require(!load(staging.filePath("project.json")).isEmpty(), "迁移清单无效");
    if (external) {
        QTemporaryDir temp(path(QFileInfo(next).absolutePath(), ".cache-moving-XXXXXX"));
        copy(cache, temp);
        require(QDir().rename(temp.path(), next), "缓存迁移失败");
        temp.setAutoRemove(false);
    }
    if (!QDir().rename(staging.path(), out)) {
        if (external)
            QDir().rename(next, next + ".unattached-" + QUuid::createUuid().toString(QUuid::Id128));
        require(false, "项目目录提交失败，原项目及缓存均已保留");
    }
    staging.setAutoRemove(false);
    return out;
}
static QString key(const Job &job) {
    Json p;
    for (auto name : {"photos", "gcp", "baseline", "pos", "gps", "epsg", "dz", "fine", "orbit", "focal",
                      "autoFocal", "matching", "bundle", "posSigma", "refineFocal"})
        p[name] = job.cfg.value(name);
    Array files;
    for (auto name : job.photos()) {
        QFileInfo f(name);
        files.append(Array{f.size(), f.lastModified().toMSecsSinceEpoch()});
    }
    p["files"] = files;
    p["matching"] = job.cfg["matching"].toInt();
    p["autoFocal"] = job.cfg["autoFocal"].toBool(job.cfg["focal"].toDouble(1) == 1);
    p["bundle"] = job.cfg["bundle"].toBool(job.photos().size() > 24);
    p["posSigma"] = job.cfg["posSigma"].toDouble(.4);
    if (job.cfg["angleSigma"].toDouble() > 0)
        for (auto key : {"angleSigma", "angleMode", "angles"})
            p[key] = job.cfg[key];
    if (job.cfg["posSigmaZ"].toDouble() > 0)
        p["posSigmaZ"] = job.cfg["posSigmaZ"];
    if (!job.cfg["type"].toInt() && !job.cfg["orbit"].toBool() && job.cfg["rsOptimize"].toBool(true)) {
        for (const auto &file : job.photos())
            if (rollingCamera(cameraExif(file)["model"].toString())) {
                p["rollingCorrection"] = 3;
                break;
            }
    }
    if (!job.cfg["type"].toInt()) {
        if (job.cfg["weakRtk"].toBool())
            p["weakRtk"] = 2;
        auto images = job.photos();
        if (job.cfg["l3Optimize"].toBool(true) && !images.empty() &&
            std::all_of(images.begin(), images.end(),
                        [](const auto &file) { return l3Camera(cameraExif(file)["model"].toString()); }))
            p["l3Optimize"] = 4;
    }
    p["refineFocal"] = job.cfg["refineFocal"].toBool(true);
    if (job.cfg["outputFrame"].toInt() == 1)
        for (auto k : {"outputFrame", "localAngle", "localX", "localY", "localZ"})
            p[k] = job.cfg[k];
    if (job.cfg["verticalOut"].toInt())
        p["verticalOut"] = job.cfg["verticalOut"];
    p["origin"] = job.cfg["origin"];
    p["lenses"] = job.cfg["lenses"];
    p["version"] = job.cfg["gcp"].toArray().isEmpty() ? 4 : 7;
    if (!job.cfg["gcp"].toArray().isEmpty())
        p["gcpUsePos"] = job.cfg["gcpUsePos"].toBool();
    if (job.cfg["baseline"].toDouble() > 0)
        p["applyScale"] = job.cfg["applyScale"].toBool();
    return QCryptographicHash::hash(QJsonDocument(p).toJson(), QCryptographicHash::Sha256)
        .toHex()
        .left(20);
}
Json run(Job j) {
    QFile lock(path(j.dir, ".mappinggs.lock"));
    require(!QFileInfo(lock.fileName()).isSymLink() && lock.open(QFile::ReadWrite), "任务目录不可写");
    require(tryFileLock(lock), "同一项目已有任务运行");
    QElapsedTimer elapsed;
    elapsed.start();
    cv::setNumThreads(j.workers());
    j.progress(0, "检查输入");
    auto &options = j.cfg;
    if (options.contains("smartFill")) {
        if (!options["smartFill"].toBool())
            options["fill"] = 0;
        else if (!options["fill"].toInt())
            options["fill"] = std::clamp(8 << j.quality(), 8, 32);
    }
    if (options.contains("pc") && !options["pc"].toBool())
        for (auto k : {"las", "laz", "pcd", "s3mb", "tiles", "wire"})
            options[k] = false;
    if (options.contains("contours") && !options["contours"].toBool())
        options["contour"] = 0;
    if (options["contours"].toBool() && options["contour"].toDouble() <= 0)
        options["contour"] = 1.;
    if (options["tin"].toBool() || options["contours"].toBool())
        options["dem"] = true;
    if (options.contains("resolution") && options["resolution"].toInt() != 4)
        options["gsd"] = 0;
    if (options["dom"].toBool() && options["resolution"].toInt() == 4)
        require(options["gsd"].toDouble() > 0, "请设置自定义分辨率");
    auto cfg = j.cfg;
    int type = cfg["type"].toInt();
    bool atOnly = cfg["atOnly"].toBool();
    const bool gsDom = cfg["gs"].toBool(true) && cfg["gsDom"].toBool(cfg["dom"].toBool());
    const bool cloud = cfg.value("pc").toBool(true);
    if (!cloud && !cfg["gs"].toBool(true) && !cfg["dom"].toBool() && !cfg["mesh"].toBool() &&
        !cfg["dem"].toBool()) {
        if (!type) {
            atOnly = true;
            j.cfg["atOnly"] = true;
        }
        require(type != 1, "请至少选择一个成果类型");
    }
    auto photos = j.photos();
    const auto inputPos = cfg.value("pos");
    QString id = QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz");
    QString out = path(j.dir, "runs/" + id);
    require(QDir().mkpath(out), "无法创建成果目录");
    Json stats, stages, laser;
    QString primary;
    if (type == 2 || type == 3) {
        if (type == 3) {
            require(!photos.empty(), "请添加热红外影像");
            if (std::any_of(photos.begin(), photos.end(), isJpeg))
                require(cfg["gain"].toDouble(1) == 1 && cfg["bias"].toDouble() == 0,
                        "R-JPEG 直接输出摄氏度，乘数应为 1，偏移为 0");
        }
        if (cfg["surveyRaster"].toBool()) {
            stats = rasterFlight(j, out);
            primary = atOnly ? "sparse.ply" : type == 2 ? "NDVI.tif" : "Temperature.tif";
        } else {
            j.progress(25, type == 2 ? "计算多光谱指数" : "标定温度图");
            spectral(j, out);
            primary = type == 2 ? "NDVI.tif" : "Temperature.tif";
            stats["输入"] = QFileInfo(photos.first()).fileName();
        }
        if (type == 3) {
            int count = std::count_if(photos.begin(), photos.end(), isJpeg);
            if (count) {
                stats["R-JPEG 数量"] = count;
                stats["测温解码"] = "DJI TSDK 1.9 · float32 °C · SDK 默认参数";
            }
        }
    } else {
        Scene s;
        if (type == 0) {
            Json nav;
            try {
                nav = processGnss(j, out);
            } catch (const std::exception &e) {
                if (cfg["ppk"].toInt() != 0)
                    throw;
                nav["已跳过可选 MRK"] = QString::fromUtf8(e.what());
                j.progress(0, "已跳过可选 MRK · " + QString::fromUtf8(e.what()));
            }
            // An imported MRK/PPK result must not silently reactivate POS
            // for local or orthometric controls when the switch is off.
            if (j.cfg.contains("gcpUsePos") && !j.cfg["gcpUsePos"].toBool() &&
                !j.cfg["gcp"].toArray().empty() && j.cfg["baseline"].toDouble() == 0)
                j.cfg["gps"] = false;
            outputHeights(j);
            cfg = j.cfg;
            QString cache = path(cacheRoot(j.dir), key(j));
            QDir().mkpath(cache);
            QString json = path(cache, "scene.json"), data = path(cache, "sparse.ply");
            QString tieFile = path(cache, "observations.bin");
            if (!j.sourceAT.isEmpty()) {
                tieFile = path(j.sourceAT, "observations.bin");
                j.progress(44, "接收共享空三批次");
                data = path(j.sourceAT, "sparse.ply");
                s = readCloud(data);
                restore(s, load(path(j.sourceAT, "at.json")));
                require(!s.cameras.empty(), "共享空三缺少相机");
                s.stats["共享空三批次"] = QFileInfo(j.sourceAT).fileName();
            } else if (!atOnly && QFileInfo::exists(data) && !load(json).isEmpty()) {
                j.progress(44, "复用匹配的空三成果");
                s = readCloud(data);
                restore(s, load(json));
            } else {
                QByteArray ties;
                if (!j.controlAT.isEmpty()) {
                    j.progress(18, "基于已有空三结果优化像控点");
                    auto previous = load(path(j.controlAT, "settings.json"));
                    require(previous["photos"].toArray() == cfg["photos"].toArray(),
                            "照片或顺序已变化，请重新空三");
                    s = readCloud(path(j.controlAT, "sparse.ply"));
                    restore(s, load(path(j.controlAT, "at.json")));
                    QFile source(path(j.controlAT, "observations.bin"));
                    if (source.exists()) {
                        require(source.size() <= 512 * 1024 * 1024 && source.open(QIODevice::ReadOnly),
                                "空三观测文件读取失败，请重新空三");
                        ties = source.readAll();
                    }
                    refineControls(s, j, ties);
                } else {
                    s = solve(j, &ties);
                }
                QSaveFile observations(tieFile);
                require(observations.open(QIODevice::WriteOnly) &&
                            observations.write(ties) == ties.size() && observations.commit(),
                        "无法保存空三同名点观测");
                rebase(s, cfg);
                outputFrame(s, cfg);
                writePly(data, s, false);
                save(json, metadata(s));
                // Identical (quantized) inputs on a cold start and on a cache hit.
                s = readCloud(data);
                restore(s, load(json));
            }
            for (auto it = nav.begin(); it != nav.end(); ++it)
                s.stats[it.key()] = it.value();
            require(QFile::copy(data, path(out, "sparse.ply")), "空三文件复制失败");
            if (QFileInfo(tieFile).size() > 0)
                require(QFile::copy(tieFile, path(out, "observations.bin")), "空三观测复制失败");
            cameraReport(s, j, out);
            auto residuals = s.stats.take("像控明细").toArray();
            if (residuals.isEmpty() && !j.sourceAT.isEmpty())
                residuals = load(path(j.sourceAT, "control.json"))["points"].toArray();
            if (!residuals.isEmpty()) {
                save(path(out, "control.json"), {{"points", residuals}});
                QSaveFile csv(path(out, "control.csv"));
                require(csv.open(QFile::WriteOnly), "无法创建像控点报告");
                QTextStream text(&csv);
                text.setRealNumberPrecision(12);
                text << "name,role,views,rms_px,dx_m,dy_m,dz_m,error_m\n";
                for (auto entry : residuals) {
                    auto point = entry.toObject();
                    auto d = vec(point["delta"]);
                    text << csvText(point["name"].toString()) << ','
                         << (point["check"].toBool() ? "check" : "control") << ',' << point["n"].toInt()
                         << ',' << point["rms"].toDouble() << ',' << d[0] << ',' << d[1] << ',' << d[2]
                         << ',' << point["error"].toDouble() << '\n';
                }
                text.flush();
                require(csv.commit(), "像控点报告写入失败");
                s.stats["逐点误差"] = "control.csv";
            }
            primary = "sparse.ply";
            save(path(out, "at.json"), metadata(s));
            if (cfg["xml"].toBool())
                cameraXml(path(out, "at.xml"), s);
            stages["at"] = elapsed.nsecsElapsed() * 1e-9;
            if (!atOnly && cfg["dense"].toBool(true)) {
                j.pairBatch = id;
                densify(s, j);
                stages["dense"] = elapsed.nsecsElapsed() * 1e-9 - stages.value("at").toDouble();
            }
            if (!atOnly)
                filterAerialDepth(s, j);
            auto extra = cfg["fusion"].toVariant().toStringList();
            if (!atOnly && !extra.isEmpty())
                mergeClouds(s, extra, j, true);
        } else {
            require(!photos.isEmpty(), "请添加 LAS 或 PLY");
            mergeClouds(s, photos, j, false);
            stages["load"] = elapsed.nsecsElapsed() * 1e-9;
            laser = laserMetrics(s, cfg);
            if (cfg["metric"].toBool() || cfg["epsg"].toInt() > 0)
                s.unit = "m";
            stripReport(s, j, out);
            adjustLaser(s, j, out);
            laser["samples"] = laserNeighborhoods(s, cfg["laserControl"].toArray());
            stages["fit"] = elapsed.nsecsElapsed() * 1e-9 - stages.value("load").toDouble();
            rebase(s, cfg);
            if (cfg["metric"].toBool())
                s.unit = "m";
            if (cfg["epsg"].toInt() > 0) {
                s.epsg = cfg["epsg"].toInt();
                projectGPS(V(0, 0, 0), s.epsg);
                s.unit = "m";
            }
        }
        if (!atOnly) {
            std::optional<Grid> grid;
            if (type == 1 && cfg["cloudBlocks"].toBool()) {
                grid = laserGrid(s, cfg);
                selectLaserGrid(s, j, *grid);
            }
            QPolygonF roi;
            for (auto v : cfg["roi"].toArray()) {
                V p = vec(v);
                roi << QPointF(p[0], p[1]);
            }
            // The 2D map and GS share a boundary. A mesh may cover another area.
            if (cfg["mesh"].toBool() && cfg.contains("pc") &&
                cfg["meshRoi"].toArray() != cfg["roi"].toArray()) {
                Scene mesh = s;
                QPolygonF boundary;
                for (auto value : cfg["meshRoi"].toArray()) {
                    auto v = vec(value);
                    boundary << QPointF(v[0], v[1]);
                }
                mesh.clip(boundary);
                double scale = 1;
                if (cfg["scale"].toDouble() > 0 && mesh.unit == "u") {
                    Similarity transformScale;
                    scale = transformScale.scale = cfg["scale"].toDouble();
                    transform(mesh, transformScale);
                    mesh.unit = "m";
                }
                Job meshOnly = j;
                for (auto k : {"dom", "gs", "dem", "tin", "gsDom"})
                    meshOnly.cfg[k] = false;
                flatten(mesh, meshOnly, scale);
                prepareCloud(mesh, meshOnly);
                products(mesh, mesh, meshOnly, out);
                j.cfg["mesh"] = false;
            }
            if (type == 1 || !cfg.contains("pc") || cfg["gs"].toBool() || cfg["dom"].toBool())
                s.clip(roi);
            double appliedScale = 1;
            if (cfg["scale"].toDouble() > 0 && s.unit == "u") {
                appliedScale = cfg["scale"].toDouble();
                Similarity t;
                t.scale = cfg["scale"].toDouble();
                transform(s, t);
                s.unit = "m";
            }
            s.stats["手动缩放"] = appliedScale;
            flatten(s, j, appliedScale);
            auto beforeCloud = elapsed.nsecsElapsed();
            prepareCloud(s, j);
            if (type == 1)
                stages["filter"] = (elapsed.nsecsElapsed() - beforeCloud) * 1e-9;
            lineCandidates(s, j, out);
            if (cloud) {
                beforeCloud = elapsed.nsecsElapsed();
                j.progress(57, "保存点云");
                writePly(path(out, "cloud.ply"), s, false);
                primary = "cloud.ply";
                if (grid)
                    saveLaserGrid(s, j, *grid, out);
                if (cfg["las"].toBool())
                    writeLas(path(out, "cloud.las"), s, cfg["las14"].toBool());
                if (cfg["laz"].toBool())
                    writeLaz(path(out, "cloud.laz"), s, cfg["las14"].toBool());
                if (cfg["s3mb"].toBool())
                    writeS3m(s, j, out, {}, {});
                if (cfg["pcd"].toBool())
                    writePcd(path(out, "cloud.pcd"), s);
                if (cfg["tiles"].toBool() && !cfg["gs"].toBool(true))
                    tiles(path(out, "3dgs/3dgs_pc_pnts"), s);
            }
            if (type == 1 && cloud)
                stages["write"] = (elapsed.nsecsElapsed() - beforeCloud) * 1e-9;
            bool laserFusion = type == 1 && cfg["gs"].toBool(true) && !cfg["fusion"].toArray().isEmpty();
            if (laserFusion) {
                require(!s.splat && s.unit == "m" && s.epsg && !s.stats["输出垂直 EPSG"].toInt(),
                        "激光融合需要已注明米制投影的普通点云，并与照片使用同一椭球高基准");
                Job optical = j;
                optical.cfg["type"] = 0;
                optical.cfg["photos"] = cfg["fusion"];
                optical.cfg.remove("fusion");
                optical.cfg.remove("gcp");
                optical.cfg.remove("baseline");
                optical.cfg.remove("pos");
                optical.cfg.remove("angles");
                optical.cfg["gps"] = true;
                optical.cfg["epsg"] = s.epsg;
                optical.cfg["dz"] = 0;
                optical.cfg["l3Optimize"] = cfg["laserImageOptimize"].toBool(true);
                optical.cfg["weakRtk"] = cfg["laserWeakRtk"].toBool(false);
                optical.notify = [&](int, QString text) { j.progress(57, "融合空三 · " + text); };
                Scene at = solve(optical);
                require(at.epsg == s.epsg && at.unit == "m" && at.cameras.size() >= 3,
                        "融合空三未能定向至点云坐标系，请核对航片 GPS 和点云投影");
                cameraReport(at, optical, out);
                save(path(out, "at.json"), metadata(at));
                writePly(path(out, "sparse.ply"), at, false);
                for (auto f : at.cameras) {
                    f.eye += at.origin - s.origin;
                    s.cameras.push_back(f);
                }
                s.stats["激光融合定位影像"] = int(s.cameras.size());
                s.stats["融合空三"] = at.stats;
                s.stats["高斯来源"] = "激光点云与可见光融合训练";
            }
            // Preserve pre-optimisation survey points for geometry products.
            Scene geometry;
            if ((type == 0 || laserFusion) && cfg["gs"].toBool(true) &&
                (cfg["mesh"].toBool() || cfg["dom"].toBool() || cfg["dem"].toBool()))
                geometry = s;
            if (cfg["gs"].toBool(true)) {
                if (laserFusion) {
                    const auto before = s.points.size();
                    // Reject samples outside all calibrated frusta. Keep
                    // geometry outputs independent of optical coverage.
                    s.points.erase(std::remove_if(s.points.begin(), s.points.end(),
                                                  [&](const Ellipsoid &p) {
                                                      for (const auto &f : s.cameras) {
                                                          auto q = f.project(p.p);
                                                          if (q[2] > 0 && q[0] >= 0 && q[0] < f.w &&
                                                              q[1] >= 0 && q[1] < f.h)
                                                              return false;
                                                      }
                                                      return true;
                                                  }),
                                   s.points.end());
                    require(s.points.size() >= 4, "点云与相机视场没有有效交集，请检查水平和垂直基准");
                    s.stats["激光融合视场外点"] = qint64(before - s.points.size());
                    s.stats["激光融合训练点"] = qint64(s.points.size());
                }
                if (type == 0 || laserFusion) {
                    j.pairBatch = id;
                    double startGs = elapsed.nsecsElapsed() * 1e-9;
                    optimize(s, j);
                    stages["gs"] = elapsed.nsecsElapsed() * 1e-9 - startGs;
                } else if (!s.splat) {
                    initShapes(s);
                    s.stats["高斯来源"] = "点云初始化，无影像训练";
                } else
                    s.stats["高斯来源"] = "导入的高斯模型（保留至一阶球谐）";
                if (!roi.isEmpty()) {
                    for (auto &p : roi)
                        p *= appliedScale;
                    s.clip(roi);
                }
                flatten(s, j, appliedScale);
                require(QDir().mkpath(path(out, "3dgs/3dgs_mgs")), "无法创建高斯模型目录");
                primary = "3dgs/3dgs_mgs/model.mgs";
                writeModel(path(out, primary), s);
                s.stats["本地模型 (MiB)"] = QFileInfo(path(out, primary)).size() / 1048576.;
                if (cfg["gsPly"].toBool(true)) {
                    require(QDir().mkpath(path(out, "3dgs/3dgs_ply")), "无法创建高斯 PLY 目录");
                    primary = "3dgs/3dgs_ply/model.ply";
                    writePly(path(out, primary), s, true);
                    // Preserve the coordinate reference without embedding photo paths.
                    Scene ref;
                    ref.origin = s.origin;
                    ref.unit = s.unit;
                    ref.epsg = s.epsg;
                    cameraXml(path(out, "3dgs/3dgs_ply/metadata.xml"), ref);
                }
                if (!s.cameras.empty()) {
                    int selected = int(s.cameras.size() / 2);
                    Compute render(s, cfg["backend"].toInt());
                    auto image = render.perspective(s, selected, 1280);
                    require(image.save(path(out, "3dgs/preview.png")), "高斯预览写入失败");
                    s.stats["预览视角"] = QFileInfo(s.cameras[selected].file).fileName();
                    s.stats["渲染后端"] = render.label;
                    if (!type && cfg["edgePreview"].toBool()) {
                        auto extra = estimateEdges(s, j, render);
                        s.stats["外观估计点数（仅预览）"] = int(extra.points.size());
                        if (!extra.points.empty()) {
                            writePly(path(out, edgeFile), extra, true);
                            save(path(out, "3dgs/estimated-edge.json"),
                                 {{"estimated", true},
                                  {"longEdge", extra.stats["previewLongEdge"]},
                                  {"use", "单视角外观延伸，仅供浏览，禁止量算"},
                                  {"origin", arr(s.origin)},
                                  {"epsg", s.epsg},
                                  {"count", int(extra.points.size())}});
                        }
                    }
                }
                if (cfg["gsTiles"].toBool()) {
                    j.progress(90, "分层导出高斯 3D Tiles");
                    s.stats["高斯分块数"] = gaussianTiles(path(out, "3dgs/3dgs_3dtiles"), s, j);
                }
                if (cfg["las"].toBool()) {
                    auto sub = path(out, "3dgs/3dgs_pc_las");
                    QDir().mkpath(sub);
                    writeLas(path(sub, "centers.las"), s, cfg["las14"].toBool());
                }
                if (cfg["tiles"].toBool())
                    tiles(path(out, "3dgs/3dgs_pc_pnts"), s);
            } else
                s.splat = false;
            j.progress(91, "生成测绘成果");
            const auto &survey = geometry.points.empty() ? s : geometry;
            double startProducts = elapsed.nsecsElapsed() * 1e-9;
            products(survey, s, j, out);
            stages["products"] = elapsed.nsecsElapsed() * 1e-9 - startProducts;
            if (cfg["editorPackage"].toBool()) {
                if (QFileInfo(path(out, "surface.ply")).isFile() && !survey.cameras.empty())
                    exchangeBundle(survey, j, out);
                Array files;
                for (auto file : {"mesh_b3dm/tileset.json", "mesh_b3dm/surface.b3dm", "exchange/AT.xml",
                                  "surface.ply", "surface.obj", "surface.fbx", "surface.osgb",
                                  "cloud.ply", "cloud.las", "cloud.laz"})
                    if (QFileInfo::exists(path(out, file)))
                        files.append(file);
                const auto blocks =
                    QDir(path(out, "mesh_b3dm")).entryList({"block-*.b3dm"}, QDir::Files);
                for (const auto &tile : blocks)
                    files.append("mesh_b3dm/" + tile);
                if (!blocks.empty())
                    s.stats["编辑网格分块"] = blocks.size();
                if (QFileInfo(path(out, "exchange/images")).isDir())
                    files.append("exchange/images");
                if (!files.isEmpty()) {
                    save(path(out, "editing.json"), {{"files", files},
                                                     {"localOrigin", arr(survey.origin)},
                                                     {"epsg", survey.epsg},
                                                     {"unit", survey.unit},
                                                     {"name", cfg["name"]}});
                    s.stats["编辑交接文件"] = "editing.json";
                }
            }
            if (!cloud && !s.splat) {
                if (cfg["dom"].toBool())
                    primary = "DOM.tif";
                else if (cfg["mesh"].toBool())
                    primary = "surface.obj";
                else
                    primary = "DEM.tif";
            }
            if (s.splat && gsDom && !cfg.contains("gsDom")) {
                auto sub = path(out, "3dgs/3dgs_dom_tif");
                require(QDir().mkpath(sub) && QFile::copy(path(out, "DOM.tif"), path(sub, "DOM.tif")),
                        "高斯正射图复制失败");
            }
        }
        if (s.splat && !atOnly && QFileInfo(path(out, "3dgs/3dgs_mgs/model.mgs")).isFile()) {
            Array entries;
            for (auto layer : {"3dgs_mgs", "3dgs_ply", "3dgs_3dtiles", "3dgs_dom_tif", "3dgs_pc_las",
                               "3dgs_pc_pnts"}) {
                QDir folder(path(out, QString("3dgs/") + layer));
                if (!folder.exists())
                    continue;
                QDirIterator it(folder.absolutePath(), QDir::Files | QDir::NoSymLinks,
                                QDirIterator::Subdirectories);
                qint64 size = 0;
                int count = 0;
                while (it.hasNext()) {
                    QFileInfo f(it.next());
                    require(f.size() > 0, "空的高斯成果 " + f.fileName());
                    size += f.size();
                    ++count;
                }
                require(count > 0, "高斯目录为空 " + folder.dirName());
                entries.append(Json{{"directory", layer}, {"files", count}, {"bytes", size}});
            }
            save(path(out, "3dgs/manifest.json"),
                 {{"products", entries}, {"points", qint64(s.points.size())}, {"epsg", s.epsg}});
            s.stats["高斯成果清单"] = "3dgs/manifest.json";
        }
        if (s.stats.contains("任意坐标系基准"))
            save(path(out, "local-frame.json"), s.stats["任意坐标系基准"].toObject());
        if (s.epsg && s.stats.contains("输出垂直 EPSG")) {
            QSaveFile prj(path(out, "output.wkt"));
            auto wkt = outputWkt(s).toUtf8();
            require(prj.open(QFile::WriteOnly) && prj.write(wkt) == wkt.size() && prj.commit(),
                    "无法保存输出基准");
        }
        save(path(out, "scene.json"), metadata(s));
        stats = s.stats;
        stats["成果点数"] = qint64(s.points.size());
        stats["坐标系"] = s.epsg ? QString("EPSG:%1").arg(s.epsg) : "局部坐标";
        if (s.stats.contains("任意坐标系基准"))
            stats["坐标系"] = "任意坐标系";
        if (s.epsg && s.stats.contains("输出垂直 EPSG"))
            stats["坐标系"] = QString("EPSG:%1 + %2").arg(s.epsg).arg(s.stats["输出垂直 EPSG"].toInt());
        stats["长度单位"] = s.unit;
        stats["模型原点"] = QString("%1, %2, %3")
                                .arg(s.origin[0], 0, 'f', 3)
                                .arg(s.origin[1], 0, 'f', 3)
                                .arg(s.origin[2], 0, 'f', 3);
    }
    for (QString name : {"DOM", "DSM", "DEM", "NDVI", "Temperature", "3dgs/3dgs_dom_tif/DOM"}) {
        auto f = path(out, name + ".tif");
        if (!QFileInfo::exists(f))
            continue;
        auto size = QImageReader(f).size();
        auto key = name.contains("/") ? "高斯 DOM" : name;
        if (size.isValid())
            stats[key + " 像素"] = QString("%1 × %2").arg(size.width()).arg(size.height());
        stats[key + " (MiB)"] = QFileInfo(f).size() / 1048576.;
    }
    if (cfg["gs"].toBool() && !atOnly && type <= 1)
        stats["高斯质量"] = QStringList{"预览", "高", "极高"}[j.quality()];
    stats["项目"] = cfg["name"].toString();
    stats["软件版本"] = QCoreApplication::applicationVersion();
    stats["完成时间"] = stamp();
    stats["耗时 (s)"] = elapsed.elapsed() / 1000.;
    stats["主成果"] = primary;
    stats["任务标识"] = id;
    if (cfg["synthetic"].toBool())
        stats["来源"] = "合成航片，仅用于流程验证";
    j.progress(98, "写入质量报告");
    // Keep the input POS in replayable settings. The processed heights belong to the AT batch.
    if (!type && cfg["verticalOut"].toInt())
        cfg.insert("pos", inputPos);
    save(path(out, "settings.json"), cfg);
    if (type <= 1)
        save(path(out, "report-context.json"),
             {{"system", qualitySystem()}, {"stages", stages}, {"laser", laser}});
    if (!type || (type == 1 && stats.contains("输入点云文件"))) {
        const auto data = accuracyData(out, stats);
        save(path(out, "accuracy.json"), data);
        accuracyPdf(path(out, "quality.pdf"), stats, data);
        for (auto v : data["products"].toObject()["maps"].toArray()) {
            auto map = v.toObject();
            auto sub = map["gs"].toBool() ? path(out, "3dgs/3dgs_dom_tif") : out;
            accuracyPdf(path(sub, "quality-2d.pdf"), stats, data, {}, map);
        }
    } else {
        pdfReport(path(out, "quality.pdf"), stats);
    }
    save(path(out, "quality.json"), stats);
    save(path(j.dir, "latest.json"), {{"id", id}, {"primary", primary}});
    if (j.notify)
        j.notify(100, "重建完成");
    return stats;
}
void pack(QString dir, QString out, bool media, bool batches) {
    auto cfg = load(path(dir, "project.json"));
    require(!cfg.isEmpty(), "项目数据缺失");
    require(!QFileInfo(out).absoluteFilePath().startsWith(path(dir, "runs/")),
            "不要把任务包写入成果目录");
    if (!media)
        for (auto k : {"photos", "gridPlan", "flightSamples", "angles", "pos", "fusion", "roi",
                       "meshRoi", "water", "gcp", "controlDraft", "gcpUsePos", "applyScale", "baseline",
                       "gnssDir", "ppkStations", "visiblePairs", "trajectory"})
            cfg.remove(k);
    if (cfg["ppk"].toInt()) {
        cfg["packedPpk"] = cfg["ppk"];
        cfg["ppk"] = 0;
    }
    require(!QFileInfo::exists(out), "压缩包已存在，请换一个文件名");
    auto z = zip_open(out.toUtf8(), ZIP_CREATE | ZIP_EXCL, nullptr);
    require(z, "无法创建 ZIP");
    QByteArray manifest;
    try {
        auto add = [&](QString name, zip_source_t *src) {
            require(src, "无法添加 " + name);
            if (zip_file_add(z, name.toUtf8(), src, ZIP_FL_ENC_UTF_8) < 0) {
                zip_source_free(src);
                require(false, "写入压缩包失败");
            }
        };
        Array photos;
        Json pos;
        Json visible;
        QMap<QString, int> directories;
        for (auto v : cfg["photos"].toArray()) {
            QString old = v.toString();
            auto parent = QFileInfo(old).absolutePath();
            if (!directories.contains(parent))
                directories[parent] = int(directories.size());
            auto name =
                "media/" + QString::number(directories[parent]) + "/" + QFileInfo(old).fileName();
            auto pair = cfg["visiblePairs"].toObject().value(old).toString();
            if (!pair.isEmpty()) {
                auto dest =
                    "media/visible/" + QString::number(photos.size()) + "/" + QFileInfo(pair).fileName();
                add(dest, zip_source_file(z, pair.toUtf8(), 0, 0));
                visible[name] = dest;
            }
            add(name, zip_source_file(z, old.toUtf8(), 0, 0));
            photos.append(name);
            if (cfg["pos"].toObject().contains(old))
                pos[name] = cfg["pos"].toObject()[old];
        }
        Json angles;
        const auto originals = cfg["photos"].toArray();
        for (int i = 0; i < originals.size(); i++) {
            auto value = cfg["angles"].toObject().value(originals[i].toString());
            if (value.isArray())
                angles[photos.at(i).toString()] = value;
        }
        cfg["angles"] = angles;
        cfg.remove("gnssDir");
        cfg.remove("ppkStations");
        cfg["photos"] = photos;
        cfg["pos"] = pos;
        Array fusion;
        for (auto item : cfg["fusion"].toArray()) {
            auto src = item.toString();
            auto name = QString("media/fusion/%1/").arg(fusion.size()) + QFileInfo(src).fileName();
            add(name, zip_source_file(z, src.toUtf8(), 0, 0));
            fusion.append(name);
        }
        cfg["fusion"] = fusion;
        cfg["visiblePairs"] = visible;
        auto track = cfg["trajectory"].toString();
        if (media && QRegularExpression("^track-[0-9]{8}-[0-9]{6}-[0-9]{3}$").match(track).hasMatch()) {
            QStringList inputs{"track.csv", "quality.json", "trajectory.pos"};
            auto pose = cfg["poseFile"].toString();
            if (QRegularExpression("^pose(-[0-9]{8}-[0-9]{6}-[0-9]{3})?[.]csv$").match(pose).hasMatch())
                inputs << pose;
            else
                cfg.remove("poseFile");
            for (auto k : inputs) {
                auto n = track + "/" + k;
                auto src = path(dir, n);
                require(!QFileInfo(path(dir, track)).isSymLink() && !QFileInfo(src).isSymLink() &&
                            QFileInfo(src).isFile(),
                        "GNSS 轨迹文件缺失");
                add(n, zip_source_file(z, src.toUtf8(), 0, 0));
            }
        } else {
            cfg.remove("trajectory");
            cfg.remove("poseFile");
        }
        manifest = QJsonDocument(cfg).toJson();
        add("project.json", zip_source_buffer(z, manifest.data(), manifest.size(), 0));
        if (batches) {
            for (auto item : {"latest.json", "marks.json"})
                if (QFileInfo::exists(path(dir, item)))
                    add(item, zip_source_file(z, path(dir, item).toUtf8(), 0, 0));
            QDirIterator it(path(dir, "runs"), QDir::Files | QDir::NoSymLinks,
                            QDirIterator::Subdirectories);
            while (it.hasNext()) {
                QString file = it.next();
                if (!media && (QDir(dir).relativeFilePath(file).contains("/exchange/images/") ||
                               QDir(dir).relativeFilePath(file).contains("/source/")))
                    continue;
                add(QDir(dir).relativeFilePath(file), zip_source_file(z, file.toUtf8(), 0, 0));
            }
        }
        require(zip_close(z) == 0, "ZIP 保存失败，检查素材路径与磁盘空间");
    } catch (...) {
        zip_discard(z);
        throw;
    }
}
// Terra ZIPs carry a mission index, not the native Mapping GS manifest.
// Never follow paths, executables or remote addresses from an external index.
struct MissionPackage {
    QString prefix;
    QString id = QDateTime::currentDateTime().toString("yyyyMMdd-hhmmss-zzz");
    QStringList photos, products;
    QMap<QString, QString> original;
    QSet<QString> ancillary;
    bool terra = false;
    explicit MissionPackage(zip_t *z) {
        const auto count = zip_get_num_entries(z, 0);
        require(count > 0 && count <= 200000, "任务包目录数量无效");
        if (zip_name_locate(z, "project.json", 0) >= 0)
            return;
        for (int i = 0; i < count; ++i) {
            const char *entry = zip_get_name(z, i, 0);
            require(entry, "ZIP 文件名损坏");
            QString n = QString::fromUtf8(entry);
            if (n.section('/', -1).compare("mission.json", Qt::CaseInsensitive) != 0)
                continue;
            require(!terra && n.count('/') <= 1, "任务包存在多份或层级不明的 mission.json");
            terra = true;
            prefix = n.left(n.lastIndexOf('/') + 1);
        }
        require(terra, "任务包缺少 project.json 或 mission.json");
    }
    QString target(QString n, quint64 size) {
        if (!terra)
            return n;
        require(n.startsWith(prefix), "任务包中含有索引目录以外的文件");
        QString rel = n.mid(prefix.size());
        if (rel.compare("mission.json", Qt::CaseInsensitive) == 0) {
            require(size <= (64ull << 20), "mission.json 超过 64 MB");
            return "runs/" + id + "/mission.json";
        }
        auto ext = QFileInfo(rel).suffix().toLower();
        if (rel.startsWith("images/sentry_database/", Qt::CaseInsensitive))
            return {};
        // Preserve original raster georeferencing next to the corresponding TIFF.
        static const QMap<QString, QString> rasterNames{
            {"result", "DOM"}, {"dsm", "DSM"}, {"gsddsm", "DSM_GSD"}};
        auto base = QFileInfo(rel).completeBaseName().toLower();
        if (QFileInfo(rel).path().toLower() == "map" && rasterNames.contains(base) &&
            QStringList{"tif", "tiff", "prj", "tfw"}.contains(ext)) {
            if (ext == "tiff")
                ext = "tif";
            auto local = rasterNames.value(base) + "." + ext;
            if (ext == "tif")
                products << local;
            original[local] = rel;
            return "runs/" + id + "/" + local;
        }
        if (QStringList{"jpg", "jpeg", "heic", "heif"}.contains(ext)) {
            static const QRegularExpression derived(
                "(^|/)(thumb(nail)?s?|cache|preview|report|map|texture[s]?|mesh|3dgs|models?|2d|3d)(/"
                "|$)",
                QRegularExpression::CaseInsensitiveOption);
            if (derived.match(rel).hasMatch()) {
                if (rel.contains(QRegularExpression("(^|/)(models?|mesh|textures?|3d)/",
                                                    QRegularExpression::CaseInsensitiveOption)))
                    return "runs/" + id + "/source/" + rel;
                return {};
            }
            auto file = "media/" + rel;
            photos << file;
            return file;
        }
        if (QStringList{"tif", "tiff", "las", "laz", "ply", "obj"}.contains(ext)) {
            auto product =
                QString("import/%1/%2.%3")
                    .arg(products.size() + 1)
                    .arg(QFileInfo(rel).completeBaseName(), ext == "tiff" ? QString("tif") : ext);
            products << product;
            original[product] = rel;
            return "runs/" + id + "/" + product;
        }
        if (QStringList{"obs", "nav", "dat", "bin", "mrk",  "imu", "rtk", "rtb",  "rts",   "rpt",
                        "cli", "cmi", "clc", "ldr", "ldrt", "rtl", "sig", "rtcm", "rtcm3", "csv"}
                .contains(ext)) {
            ancillary.insert(rel);
            return "media/" + rel;
        }
        if (QStringList{"mtl", "png", "xml", "json", "b3dm", "glb", "pnts", "dmep"}.contains(ext))
            return "runs/" + id + "/source/" + rel;
        return {};
    }
    void finish(const QString &dir, const QString &zipFile) {
        auto run = path(dir, "runs/" + id);
        auto index = load(path(run, "mission.json"));
        // Some Terra exports store a non-JSON private mission record.
        // Keep it verbatim and use only the accompanying public image list,
        // embedded standard media and map products.
        Json pos, angles, lenses;
        auto catalogue = path(run, "source/images/survey/image_list.json");
        QFile list(catalogue);
        QStringList ordered;
        if (list.open(QFile::ReadOnly)) {
            require(list.size() <= 64 * 1024 * 1024, "影像清单超过 64 MiB");
            const auto records = QJsonDocument::fromJson(list.readAll()).array();
            QMap<QString, QString> files;
            for (auto &p : photos) {
                auto key = QFileInfo(p).fileName().toCaseFolded();
                files[key] = files.contains(key) ? QString() : p;
            }
            QSet<QString> used, rejected;
            for (auto v : records) {
                auto row = v.toObject();
                auto id = row["id"].toString();
                auto base = QFileInfo(row["path"].toString().replace('\\', '/')).fileName();
                auto local = files.value(base.toCaseFolded());
                if (local.isEmpty() || used.contains(local) ||
                    (!id.isEmpty() &&
                     QFileInfo(base).completeBaseName().compare(id, Qt::CaseInsensitive)))
                    continue;
                auto full = path(dir, local);
                used.insert(local);
                ordered << local;
                auto geo = row["geo_desc"].toObject();
                auto gps = row["gps"].toObject();
                if (geo["geo_cs"].toString().toUpper() == "EPSG:4326" && gps["lng"].isDouble() &&
                    gps["lat"].isDouble() && gps["altitude"].isDouble() &&
                    std::abs(gps["lng"].toDouble()) <= 180 && std::abs(gps["lat"].toDouble()) <= 90 &&
                    std::abs(gps["altitude"].toDouble()) < 1.e5)
                    pos[full] = Array{gps["lng"], gps["lat"], gps["altitude"]};
                auto ypr = row["orientation"].toArray();
                if (row["orientation_type"] == "YPR" && ypr.size() == 3 &&
                    std::all_of(ypr.constBegin(), ypr.constEnd(),
                                [](auto angle) { return std::abs(angle.toDouble(NAN)) <= 360; }))
                    angles[full] = ypr;
                auto params = row["pre_calib_param"].toArray();
                if (params.size() != 9 || !row["dewarp_flag"].isBool() || row["dewarp_flag"].toBool())
                    continue;
                double w = row["width"].toDouble(), h = row["height"].toDouble();
                double fx = params[0].toDouble(), fy = params[1].toDouble();
                if (!(w > 30 && h > 30 && fx > 10 && fx < 20 * std::max(w, h) &&
                      std::abs(fx - fy) < fx * .001 && std::abs(params[2].toDouble(NAN)) < .2 * w &&
                      std::abs(params[3].toDouble(NAN)) < .2 * h))
                    continue;
                auto model = cameraExif(full)["model"].toString();
                if (model.isEmpty() || rejected.contains(model))
                    continue;
                Array lens{(fx + fy) * .5 / std::max(w, h), .5 + params[2].toDouble() / w,
                           .5 + params[3].toDouble() / h};
                bool ok = true;
                for (int i = 4; i <= 8; ++i) {
                    ok &= std::abs(params[i].toDouble(NAN)) < ((i == 6 || i == 7) ? .2 : 3.);
                    lens.append(params[i]);
                }
                if (!ok || (lenses.contains(model) && lenses[model].toArray() != lens)) {
                    lenses.remove(model);
                    rejected.insert(model);
                } else
                    lenses[model] = lens;
            }
        }
        if (index.empty()) {
            QFile marker(path(run, "mission.json"));
            require(!ordered.empty() && marker.open(QFile::ReadOnly),
                    "任务索引损坏，未发现与包内照片匹配的影像清单");
            auto raw = marker.readAll().trimmed();
            require(raw.size() >= 32 && raw.size() % 2 == 0 &&
                        std::all_of(raw.cbegin(), raw.cend(),
                                    [](char c) {
                                        return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
                                               (c >= 'A' && c <= 'F');
                                    }),
                    "不支持的任务清单格式");
        }
        require(
            !photos.empty() || !products.empty(),
            "未找到可导入的原片、TIFF、LAS、LAZ、OBJ 或 PLY。请在原任务中包含原始数据或导出标准格式。");
        auto name = index["missionName"].toString(index["name"].toString()).trimmed().left(160);
        if (name.isEmpty())
            name = QFileInfo(zipFile).completeBaseName();
        photos.sort(Qt::CaseInsensitive);
        const int matchedPhotos = int(ordered.size());
        if (!ordered.empty()) {
            QSet<QString> used(ordered.cbegin(), ordered.cend());
            for (auto &f : photos)
                if (!used.contains(f))
                    ordered << f;
            photos = ordered;
        }
        Array input, layers;
        for (auto f : photos)
            input.append(path(dir, f));
        QString gaussian;
        qint64 count = 0;
        for (auto &product : products) {
            if (gaussian.isEmpty() && product.endsWith(".ply")) {
                QFile f(path(run, product));
                require(f.open(QFile::ReadOnly), "无法读取导入的 PLY");
                auto header = f.peek(65536);
                int end = header.indexOf("end_header");
                if (end > 0 && header.left(end).contains(" f_dc_0") &&
                    header.left(end).contains(" opacity")) {
                    // Verify the payload with the normal reader before making
                    // it the primary layer. Keep the original point records.
                    f.close();
                    auto model = readCloud(f.fileName());
                    require(model.splat && !model.points.empty(), "高斯 PLY 格式错误");
                    gaussian = "3dgs/3dgs_ply/model.ply";
                    require(QDir().mkpath(path(run, "3dgs/3dgs_ply")) &&
                                QFile::rename(f.fileName(), path(run, gaussian)),
                            "高斯成果整理失败");
                    count = qint64(model.points.size());
                    product = gaussian;
                    continue;
                }
            }
            layers.append(product);
        }
        // Record original paths independently from safe local layer names.
        // Do not follow absolute paths or commands from the incoming manifest.
        Json sourceFiles;
        for (auto it = original.begin(); it != original.end(); ++it)
            sourceFiles[it.key()] = it.value();
        save(path(run, "source-files.json"), sourceFiles);
        int type = 0;
        if (input.empty()) {
            for (auto f : products)
                if (!f.endsWith(".tif") && !f.endsWith(".obj"))
                    input.append(path(run, f));
            if (!input.empty())
                type = 1;
        }
        Json cfg{{"name", name},    {"created", stamp()},   {"modified", stamp()},
                 {"type", type},    {"pc", type == 1},      {"quality", 1},
                 {"photos", input}, {"source", "Terra ZIP"}};
        // The detector needs the original file basenames and directories.
        QSet<QString> raw;
        for (auto rel : ancillary) {
            auto ext = QFileInfo(rel).suffix().toLower();
            if (ext == "mrk")
                raw.insert(QFileInfo(path(dir, "media/" + rel)).absolutePath());
        }
        if (raw.size() == 1)
            cfg["gnssDir"] = *raw.cbegin();
        if (!pos.empty())
            cfg["pos"] = pos;
        if (!angles.empty()) {
            cfg["angles"] = angles;
            cfg["angleMode"] = 1;
        }
        if (!lenses.empty())
            cfg["lenses"] = lenses;
        if (products.contains("DOM.tif")) {
            cfg["dom"] = true;
            cfg["gs"] = false;
            QFileInfo report(path(run, "source/map/report/map_report.json"));
            if (report.isFile() && report.size() < 8 * 1024 * 1024) {
                auto info = load(report.filePath());
                double gsd = info["TDOM GSD"].toDouble();
                if (gsd >= .001 && gsd <= 10.) {
                    cfg["gsd"] = gsd;
                    cfg["resolution"] = 4;
                }
                cfg["quality"] = std::clamp(info["quality level"].toInt(1), 0, 2);
            }
        }
        cfg["importedSurveyFiles"] = int(ancillary.size());
        save(path(dir, "project.json"), cfg);
        if (!products.empty()) {
            auto primary = !gaussian.isEmpty()            ? gaussian
                           : products.contains("DOM.tif") ? QString("DOM.tif")
                                                          : products.first();
            Json stats{{"主成果", primary}, {"导入成果", layers}, {"来源", "Terra ZIP · 标准成果"}};
            if (count)
                stats["成果点数"] = count;
            stats["恢复影像清单"] = matchedPhotos;
            stats["恢复影像位置"] = pos.size();
            stats["恢复相机姿态"] = angles.size();
            stats["恢复相机内参"] = lenses.size();
            stats["原任务索引"] = index.empty() ? "原样保留，使用随包影像清单和标准成果" : "JSON";
            save(path(run, "settings.json"), cfg);
            save(path(run, "quality.json"), stats);
            save(path(dir, "latest.json"), {{"id", id}, {"primary", primary}});
        }
    }
};
QString unpack(QString file, QString parent) {
    auto z = zip_open(file.toUtf8(), ZIP_RDONLY, nullptr);
    require(z, "无法打开任务包");
    std::unique_ptr<zip_t, decltype(&zip_discard)> guard(z, zip_discard);
    QString dir = path(parent, QUuid::createUuid().toString(QUuid::Id128));
    require(QDir().mkpath(dir), "不能创建项目");
    try {
        MissionPackage package(z);
        quint64 total = 0;
        for (int i = 0; i < zip_get_num_entries(z, 0); ++i) {
            zip_stat_t st;
            require(zip_stat_index(z, i, 0, &st) == 0, "ZIP 目录错误");
            QString n = QString::fromUtf8(st.name);
            require(!n.startsWith('/') && !n.contains(':') && !n.contains('\\') &&
                        !n.split('/').contains("..") && !n.split('/').contains(".") && !n.contains("//"),
                    "不安全的 ZIP 路径 " + n);
            if (n.endsWith('/'))
                continue;
            zip_uint8_t system{};
            zip_uint32_t attr{};
            require(zip_file_get_external_attributes(z, i, 0, &system, &attr) == 0 &&
                        !(system == ZIP_OPSYS_UNIX && ((attr >> 16) & 0170000) == 0120000),
                    "不接受 ZIP 符号链接");
            n = package.target(n, st.size);
            if (n.isEmpty())
                continue;
            require(QDir::isRelativePath(n) && !n.contains('\\') && !n.split('/').contains("..") &&
                        (n == "project.json" || n == "marks.json" || n == "latest.json" ||
                         n.startsWith("media/") || n.startsWith("runs/") ||
                         QRegularExpression("^track-[0-9]{8}-[0-9]{6}-[0-9]{3}/"
                                            "(track[.]csv|quality[.]json|trajectory[.]pos|pose(-[0-9]{8}"
                                            "-[0-9]{6}-[0-9]{3})?[.]csv)$")
                             .match(n)
                             .hasMatch()),
                    "不接受 ZIP 条目 " + n);
            require(st.size <= (quint64(100) << 30) - total, "任务包展开后超过 100 GB");
            total += st.size;
            QString dest = path(dir, n);
            QDir().mkpath(QFileInfo(dest).absolutePath());
            QFile f(dest);
            require(f.open(QFile::WriteOnly | QFile::NewOnly), "无法提取 " + n);
            std::unique_ptr<zip_file_t, decltype(&zip_fclose)> entry(zip_fopen_index(z, i, 0),
                                                                     zip_fclose);
            require(bool(entry), "条目损坏");
            char buf[65536];
            qint64 len;
            while ((len = zip_fread(entry.get(), buf, sizeof buf)) > 0)
                require(quint64(f.size() + len) <= st.size && f.write(buf, len) == len,
                        "条目长度错误或磁盘写入失败");
            require(!len && quint64(f.size()) == st.size, "条目不完整");
        }
        if (package.terra) {
            package.finish(dir, file);
            return dir;
        }
        auto cfg = load(path(dir, "project.json"));
        require(!cfg.isEmpty(), "缺少项目清单");
        Array photos;
        Json pos;
        Json visible;
        for (auto item : cfg["photos"].toArray()) {
            QString n = item.toString();
            auto pair = cfg["visiblePairs"].toObject().value(n).toString();
            if (!pair.isEmpty() && pair.startsWith("media/")) {
                require(!pair.split('/').contains("..") && !pair.contains('\\') &&
                            QFileInfo(path(dir, pair)).isFile(),
                        "无效配对素材路径");
                visible[path(dir, n)] = path(dir, pair);
            }
            require(n.startsWith("media/") && !n.contains("..") && !n.contains('\\') &&
                        QFileInfo(path(dir, n)).isFile(),
                    "无效素材路径");
            photos.append(path(dir, n));
            if (cfg["pos"].toObject().contains(n))
                pos[path(dir, n)] = cfg["pos"].toObject()[n];
        }
        Json angles;
        const auto originals = cfg["photos"].toArray();
        for (int i = 0; i < originals.size(); i++) {
            auto value = cfg["angles"].toObject().value(originals[i].toString());
            if (value.isArray())
                angles[photos.at(i).toString()] = value;
        }
        cfg["angles"] = angles;
        cfg.remove("gnssDir");
        cfg.remove("ppkStations");
        cfg["photos"] = photos;
        cfg["pos"] = pos;
        Array fusion;
        for (auto item : cfg["fusion"].toArray()) {
            auto name = item.toString();
            require(name.startsWith("media/") && !name.contains("..") && !name.contains('\\') &&
                        QFileInfo(path(dir, name)).isFile(),
                    "无效融合点云路径");
            fusion.append(path(dir, name));
        }
        cfg["fusion"] = fusion;
        cfg["visiblePairs"] = visible;
        // Rebind camera paths in each archived batch to media in the new project.
        for (auto run : QDir(path(dir, "runs")).entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
            auto folder = path(dir, "runs/" + run);
            auto before = load(path(folder, "settings.json"))["photos"].toArray();
            QMap<QString, QString> names;
            for (auto p : photos) {
                auto file = p.toString();
                auto base = QFileInfo(file).fileName();
                if (names.contains(base))
                    names[base] = QString();
                else
                    names[base] = file;
            }
            auto settings = load(path(folder, "settings.json"));
            auto oldFusion = settings["fusion"].toArray();
            if (!settings.empty() && !photos.isEmpty()) {
                Array ordered;
                Json pairs;
                for (int k = 0; k < before.size(); ++k) {
                    auto base = QFileInfo(before.at(k).toString()).fileName();
                    auto file = names.value(base);
                    if (file.isEmpty() && k < photos.size() &&
                        QFileInfo(photos.at(k).toString()).fileName() == base)
                        file = photos.at(k).toString();
                    // Do not renumber historical contributor indices when originals are missing.
                    ordered.append(file);
                    if (visible.contains(file))
                        pairs[file] = visible.value(file);
                }
                settings["photos"] = ordered;
                settings["fusion"] = fusion;
                settings["visiblePairs"] = pairs;
                save(path(folder, "settings.json"), settings);
            }
            for (auto n : {"at.json", "scene.json"}) {
                auto filename = path(folder, n);
                auto metadata = load(filename);
                if (metadata.isEmpty())
                    continue;
                auto cams = metadata["cameras"].toArray();

                for (int i = 0; i < cams.size(); i++) {
                    auto camera = cams.at(i).toObject();
                    auto orig = camera["photo"].toString();
                    auto base = QFileInfo(orig).fileName();
                    auto dest = names.value(base);
                    int index = before.toVariantList().indexOf(orig);
                    if (dest.isEmpty() && index >= 0 && index < photos.size() &&
                        QFileInfo(photos[index].toString()).fileName() == base)
                        dest = photos[index].toString();
                    if (cfg["type"].toInt() == 1) {
                        dest.clear();
                        int k = oldFusion.toVariantList().indexOf(orig);
                        if (k >= 0 && k < fusion.size()) {
                            auto candidate = QFileInfo(fusion[k].toString()).fileName();
                            if (candidate == base || candidate.endsWith("_" + base))
                                dest = fusion[k].toString();
                        }
                    }
                    camera["photo"] = dest;
                    cams[i] = camera;
                }
                metadata["cameras"] = cams;
                save(filename, metadata);
            }
        }
        save(path(dir, "project.json"), cfg);
        return dir;
    } catch (...) {
        QDir(dir).removeRecursively();
        throw;
    }
}
} // namespace mg
