#include "accuracy.h"
#include "quality.h"
#include "compute.h"
#include "gcp.h"
#include "photo_stage.h"
#include <omp.h>
#include <opencv2/imgcodecs.hpp>
#include "lidar.h"
#include "frames.h"
#include "fieldexport.h"
#include <ogrsf_frmts.h>
#include <QApplication>
#include <QTemporaryDir>
#include <QDebug>
#include <QXmlStreamReader>
#include <QtEndian>
#include <zip.h>
#include <gdal_priv.h>
#include <cmath>
#ifdef MG_FBX
#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#endif
using namespace mg;
static void checkGroundMatches() {
    cv::Mat pattern(140, 140, CV_8U, cv::Scalar(128));
    for (int y = 40; y < 100; ++y)
        for (int x = 40; x < 100; ++x) {
            double dx = x - 69.5, dy = y - 69.5;
            pattern.at<uchar>(y, x) = (dx + .49 * dy) * (dy - .49 * dx) < 0 ? 22 : 235;
        }
    QPointF center(.5, .5);
    auto target = diagonalTarget(pattern, {.54, .52}, 26);
    require(target && QLineF(*target, center).length() * 140 < 1., "旋转对角靶标定位失败");
    pattern.setTo(cv::Scalar(92));
    require(!diagonalTarget(pattern, center, 32), "空白画面错误识别为靶标");
    cv::RNG rng(52);
    rng.fill(pattern, cv::RNG::UNIFORM, 0, 255);
    auto tile = groundPatch(pattern, center, 12);
    for (auto refs : {vector<cv::Mat>{tile}, vector<cv::Mat>{tile, tile}}) {
        auto xy = matchGround(pattern, {.57, .48}, refs);
        require(xy && QLineF(*xy, center).length() * 140 < 1., "纹理同名点定位失败");
    }
    GroundPoint a;
    a.uv = {{"0", Array{.25, .33}}, {"2", Array{.44, .5}}, {"3", Array{.51, .7}}};
    a.automatic["3"] = true;
    Json config{{"gcp", Array{a.json()}}};
    removeGroundPhotos(config, 4, {0});
    auto point = GroundPoint::read(config["gcp"].toArray().first().toObject());
    require(point.uv.size() == 2 && point.automatic.contains("2") &&
                pinUV(point.uv, 1) == QPointF(.44, .5), "移除原片后刺点索引错位");
    removeGroundPhotos(config, 3, {1});
    auto draft = config["controlDraft"].toObject();
    require(config["gcp"].toArray().empty() && draft["pending"].toBool() &&
                draft["points"].toArray().first().toObject()["automatic"].toObject().contains("1"),
            "移除原片后未保留有效刺点草稿");
    Job heights;
    heights.cfg = {{"epsg", 32651}, {"verticalOut", 5737}, {"gps", false}, {"gcp", Array{Json{}}}};
    outputHeights(heights);
    require(!heights.cfg.contains("pos"), "关闭 POS 后不能生成新高程先验");
}
static void checkPhotoStages() {
    Job job;
    job.cfg["workers"] = 16;
    for (bool concurrent : {false, true}) {
        int done = 0;
        vector<int> teams(32);
        job.notify = [&](int percent, QString) {
            require(percent == 10 + ++done, "影像处理进度应按完成顺序上报");
        };
        runPhotoStage(
            job, int(teams.size()), [&](int i) { teams[i] = omp_get_num_threads(); }, "影像处理", 10,
            int(teams.size()), concurrent);
        require(done == int(teams.size()), "影像处理进度不完整");
        for (int n : teams)
            require(n >= 1 && n <= (concurrent ? 8 : 1), "影像处理线程数错误");
    }
    job.notify = {};
    bool caught = false;
    try {
        runPhotoStage(
            job, 16,
            [](int i) {
                if (i == 3)
                    throw std::runtime_error("worker failure");
            },
            "影像处理", 0, 10);
    } catch (const std::runtime_error &e) {
        caught = QString::fromUtf8(e.what()) == "worker failure";
    }
    require(caught, "应在并行阶段结束后重新抛出任务异常");
}
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    try {
        checkPhotoStages();
        checkGroundMatches();
        QTemporaryDir root;
        {
            const auto a = errorSummary({Json{{"name", "p1"}, {"delta", Array{3., 4., -2.}}},
                                         Json{{"name", "p2"}, {"delta", Array{-3., 0., 2.}}},
                                         Json{{"delta", Array{1., 2., QJsonValue::Null}}}});
            require(a["n"].toInt() == 2 && a["median"].toArray().at(3).toDouble() == 4 &&
                        a["median"].toArray().at(0).toDouble() == 0 && a["nameH"] == "p1" &&
                        a["maxH"].toDouble() == 5 && a["maxZ"].toDouble() == 2 &&
                        cv::norm(vec(a["bias"]) - V(0, 2, 0)) < 1e-10 &&
                        std::abs(a["h"].toDouble() - std::sqrt(17.)) < 1e-10 &&
                        std::abs(a["xyz"].toDouble() - std::sqrt(21.)) < 1e-10,
                    "残差统计口径错误");
            Array photos{Json{{"name", "a"}, {"rtk", 50}}, Json{{"name", "b"}, {"rtk", 34}},
                         Json{{"name", "c"}, {"rtk", 16}}, Json{{"name", "d"}, {"rtk", 8}},
                         Json{{"name", "e"}}};
            Json flags;
            positionStatus(root.path(), photos, flags);
            require(flags["unknown"].toInt() == 1 && flags["codes"].toObject().size() == 4 &&
                        photos.at(0).toObject()["state"] == "固定解" &&
                        photos.at(1).toObject()["state"] == "浮点解" &&
                        photos.at(2).toObject()["state"] == "单点解" &&
                        photos.at(3).toObject()["state"] == "其他",
                    "定位标志分类或缺测值错误");
            Scene local;
            local.unit = "m";
            local.origin = V(500, 700, 100);
            local.points.resize(3);
            local.points[0].p = V(-.1, 0, 3);
            local.points[1].p = V(.08, .1, -1);
            local.points[2].p = V(.18, .18, 99);
            const auto samples =
                laserNeighborhoods(local, {Json{{"known", arr(local.origin)}},
                                           Json{{"known", arr(local.origin + V(2, 2, 2))}}});
            const auto m = samples.at(0).toObject();
            require(m["n"].toInt() == 2 && m["std"].toDouble() == 2 && m["mean"].toDouble() == 1 &&
                        std::abs(m["rms"].toDouble() - std::sqrt(5.)) < 1e-8 &&
                        !samples.at(1).toObject().contains("rms"),
                    "点云邻域高程差或空邻域错误");
            // Legacy CSV-only batch. Exclude rejected/absent priors, preserve zeroes,
            // and never compare the surviving subset of checkpoints to an RMSE limit.
            QTemporaryDir oldBatch;
            auto write = [&](QString name, QByteArray contents) {
                QFile file(oldBatch.filePath(name));
                require(file.open(QIODevice::WriteOnly) && file.write(contents) == contents.size(),
                        "测试数据写入失败");
            };
            write("cameras.csv", "photo,located,dx_m,dy_m,dz_m,pos_rejected\n"
                                 "a,1,0,0,0,0\nb,1,10,10,10,1\nc,0,,,,0\nd,1,1,2,,0\n");
            write("control.csv", "name,role,views,rms_px,dx_m,dy_m,dz_m,error_m\n"
                                 "\"C,1\",check,3,0.2,1,2,3,3.74\nC2,check,3,0.1,0,0,,\n");
            const auto legacy = accuracyData(oldBatch.path(), {{"检查点数量", 2}});
            require(legacy["pos"].toObject()["n"].toInt() == 1 && legacy["excluded"].toInt() == 1 &&
                        legacy["missing"].toInt() == 1 && legacy["unlocated"].toInt() == 1 &&
                        legacy["check"].toObject()["nameZ"] == "C,1" &&
                        assessment(legacy, {5., 5.}).contains("未作限差比较"),
                    "历史报告错误纳入缺测或被排除的观测");
        }
        {
            QFile owner(root.filePath("exclusive.lock"));
            QFile peer(owner.fileName());
            require(owner.open(QIODevice::ReadWrite) && peer.open(QIODevice::ReadWrite) &&
                        tryFileLock(owner) && !tryFileLock(peer),
                    "任务锁应互斥");
            owner.close();
            require(tryFileLock(peer), "文件关闭后应能重新获得任务锁");
        }
        {
            QTemporaryDir dest;
            QDir dir(dest.path());
            require(dir.mkpath("logs"), "日志目录失败");
            QFile file(dir.filePath("logs/one.log"));
            require(file.open(QFile::WriteOnly) && file.write("private") == 7, "测试日志失败");
            file.close();
            auto text = diagnosticArchive("reviewed", dest.path(), {}, {});
            auto full = diagnosticArchive("reviewed", dest.path(), {"logs/one.log"}, {});
            require(text.contains("report.txt") && !text.contains("logs/one.log") &&
                        full.contains("logs/one.log"),
                    "诊断包范围错误");
            for (QString key : {"project.json", "logs/../one.log"}) {
                bool refused = false;
                try {
                    diagnosticArchive("text", dest.path(), {key}, {});
                } catch (const std::exception &) {
                    refused = true;
                }
                require(refused, "不应添加选择范围外的原文件");
            }
        }
        {
            Scene test;
            Frame lens;
            lens.w = 800;
            lens.h = 600;
            lens.focal = 550;
            lens.calibratedFocal = 600;
            lens.cx = 391;
            lens.cy = 310;
            lens.distortion = {-.07, .01, .002, -.003, .001};
            lens.rowDrift = {2, -1};
            test.cameras.push_back(lens);
            Scene restored;
            restore(restored, metadata(test));
            Pixel sample(103, 172);
            auto raw = lens.rawPixel(sample);
            require(cv::norm(raw - sample) > 1. &&
                        cv::norm(restored.cameras.at(0).correctedPixel(raw) - sample) < 1.e-4,
                    "畸变与行偏移往返误差");
            auto nadir = attitudeAxes({0, -90, 0}, 1);
            require(cv::norm(nadir - attitudeAxes({0, 0, 0}, 2)) < 1.e-10 &&
                        cv::norm(attitudeAxes({90, 0, 0}, 1) * V(1, 0, 0) - V(0, 0, 1)) < 1.e-9,
                    "姿态角定义");
            QFile kml(path(root.path(), "areas.kml"));
            require(kml.open(QIODevice::WriteOnly), "范围测试");
            auto ring =
                QByteArray("<LinearRing><coordinates>0,0 2,0 0,2 0,0</coordinates></LinearRing>");
            kml.write("<kml><Polygon><outerBoundaryIs>" + ring + "</outerBoundaryIs><innerBoundaryIs>" +
                      ring + "</innerBoundaryIs></Polygon><Polygon><outerBoundaryIs>" + ring +
                      "</outerBoundaryIs></Polygon></kml>");
            kml.close();
            auto areas = kmlAreas(kml.fileName());
            QFile geo(root.filePath("areas.geojson"));
            require(geo.open(QIODevice::WriteOnly), "创建 GeoJSON 失败");
            geo.write(
                R"({"type":"FeatureCollection","features":[{"type":"Feature","geometry":{"type":"MultiPolygon","coordinates":[[[[0,0],[3,0],[0,3],[0,0]],[[1,1],[1,1.5],[1.5,1],[1,1]]],[[[3,3],[4,3],[4,4],[3,3]]]]}}]})");
            geo.close();
            auto polys = kmlAreas(geo.fileName());
            require(polys.size() == 2 && polys[0].size() == 2 && polys[1][0].size() == 3,
                    "GeoJSON 多面与孔洞");
            require(areas.size() == 2 && areas[0].size() == 2 && areas[1].size() == 1, "多范围和内环");
        }
        {
            QFile gnss(root.filePath("track.csv")), imu(root.filePath("imu.csv"));
            require(gnss.open(QFile::WriteOnly) && imu.open(QFile::WriteOnly), "姿态测试文件创建失败");
            gnss.write("gpst,week,sow,adjusted_gps,lon,lat,ellipsoidal_m,quality,satellites\n"
                       "10,0,10,0,117,35,10,1,20\n11,0,11,0,117,35,12,2,18\n15,0,15,0,117,35,13,1,20\n");
            gnss.close();
            imu.write("gpst,strip,qw,qx,qy,qz\n9,2,1,0,0,0\n10,2,1,0,0,0\n10.5,2,0.70710678,0.70710678,"
                      "0,0\n12,2,1,0,0,0\n16,2,1,0,0,0\n");
            imu.close();
            int code = 0;
            auto rows = synchronizeTrack(gnss.fileName(), imu.fileName(), 10, 15, {0, 1, 0}, code,
                                         root.filePath("pose.csv"));
            auto pose = rows.at(1).toArray();
            require(rows.size() == 2 && code == 32650 && std::abs(pose.at(4).toDouble() - 12) < 1.e-5 &&
                        std::abs(pose.at(5).toDouble() - 90) < 1.e-5,
                    "姿态区段、断档或杆臂旋转错误");
            QFile rates(root.filePath("rates.csv"));
            require(rates.open(QFile::WriteOnly), "IMU");
            rates.write("gpst,strip,gx,gy,gz,ax,ay,az,qw,qx,qy,qz\n"
                        "10,2,0,0,1,0,0,9.80665,1,0,0,0\n"
                        "10.1,2,0,0,1,0,0,9.80665,0,0,0,0\n");
            rates.close();
            auto drift =
                synchronizeTrack(gnss.fileName(), rates.fileName(), 10, 15, {1, 0, 0}, code, {});
            require(drift.size() == 2 &&
                        std::abs(drift.last().toArray()[2].toDouble() -
                                 drift.first().toArray()[2].toDouble() - std::cos(.1) + 1) < 1.e-7,
                    "角速度传播");
            QFile poses(root.filePath("poses.csv")), rays(root.filePath("rays.csv"));
            require(poses.open(QFile::WriteOnly) && rays.open(QFile::WriteOnly), "测试文件");
            poses.write(
                "gpst,strip,epsg,east,north,ellipsoidal_m,qw,qx,qy,qz,roll_deg,pitch_deg,quality\n"
                "1472450065,1,32651,302000,3467600,37,1,0,0,0,0,0,1\n"
                "1472450065.2,1,32651,302002,3467600,37,0.70710678,0,0,0.70710678,0,0,1\n"
                "1472450066,1,32651,302003,3467600,37,1,0,0,0,0,0,1\n");
            poses.close();
            rays.write("gpst,strip,x,y,z,r,g,b\n1472450065.1,1,1,0,-19,0,127,255\n"
                       "1472450065.1,2,1,0,-19,0,127,255\n1472450065.8,1,1,0,-19,0,127,255\n");
            rays.close();
            auto projected = projectReturns(poses.fileName(), rays.fileName());
            require(projected.points.size() == 1 &&
                        cv::norm(projected.points[0].p - V(1.70710678, .70710678, -19)) < 1.e-5 &&
                        projected.stats["跨带或断档跳过"].toInt() == 2,
                    "逐点位置或四元数插值错误");
            require(l3Camera("DJI Zenmuse L3") && l3Camera("DJI L3_RV") && l3Camera("Zenmuse L3 LV") &&
                        l3Camera("L3") && !l3Camera("ILX-LR1") && !l3Camera("L30"),
                    "L3 识别错误");
            vector<std::optional<V>> pathTest;
            for (int i = 0; i < 13; ++i)
                pathTest.push_back(V(i * 10, i == 5 ? 200 : 0, 100));
            pathTest[8].reset();
            require(rejectPositionSpikes(pathTest) == 1 && !pathTest[5] && pathTest[9] && !pathTest[8],
                    "孤立 POS 筛查错误");
            vector<std::optional<V>> burst, turn;
            for (int i = 0; i < 24; i++) {
                burst.push_back(V(10 * i, i >= 9 && i < 12 ? 180 : 0, 100));
                turn.push_back(V(10 * i, i >= 9 && i < 12 ? 180 : i >= 12 ? 25 : 0, 100));
            }
            burst[7] = V(80., -5, 100);
            require(rejectPositionSpikes(burst) == 3 && burst[8] && !burst[10] && burst[12] &&
                        !rejectPositionSpikes(turn),
                    "弱 RTK 连续偏移或真实转向误判");
            require(rollingCamera("DJI M4TD") && !rollingCamera("ILX-LR1"), "RS 机型识别错误");
            vector<V> samples;
            for (int i = 0; i < 100; i++) {
                double row = (i - 49.5) / 100;
                samples.push_back({row, row * 2., -row});
            }
            require(cv::norm(rollingOffset(samples) - Pixel(2, -1)) < 1.e-6, "RS 行偏移估计");
            for (size_t i = 0; i < samples.size(); i += 5)
                samples[i][1] = samples[i][2] = 0;
            require(cv::norm(rollingOffset(samples)) == 0, "RS 留出验证");
            Scene input, output;
            Frame rs;
            rs.w = rs.h = 21;
            rs.rowDrift = {3, 0};
            input.cameras.push_back(rs);
            restore(output, metadata(input));
            auto frame = output.cameras.front().scaled(3);
            cv::Mat pattern(63, 63, CV_8U, cv::Scalar(0));
            pattern.at<uchar>(52, 31) = 255;
            auto aligned = frame.rectify(pattern);
            require(aligned.at<uchar>(52, 28) == 255 && pattern.at<uchar>(52, 31) == 255,
                    "RS 纹理缩放与校正失败");
        }
        {
            Scene s;
            Frame f;
            f.w = 5;
            f.h = 3;
            f.focal = 2;
            f.cx = 2;
            f.cy = 1;
            s.cameras.push_back(f);
            f.eye = {2, 0, 0};
            s.cameras.push_back(f);
            s.points.push_back({{0, 0, 2}});
            QImage image(5, 3, QImage::Format_RGB888);
            image.fill(QColor(18, 19, 20));
            image.setPixelColor(4, 2, Qt::white);
            auto q = coverage(s, 0, image);
            require(q["outside_other_views_pixels"].toInt() == 6 &&
                        q["possible_overlap_pixels"].toInt() == 8 && image.pixelColor(4, 2) == Qt::white,
                    "相机视锥裁切与背景遮罩");
        }
        {
            auto project = path(root.path(), "move"), base = path(root.path(), "destination");
            require(QDir().mkpath(path(project, ".temp/empty")) && QDir().mkpath(base), "迁移目录测试");
            auto f = path(project, "a.jpg");
            save(path(project, "project.json"),
                 {{"photos", Array{f, "/external/b.jpg"}}, {"pairs", Json{{f, Array{f}}}}});
            save(path(project, ".temp/test.json"), {{"photo", f}});
            auto dest = migrateProject(project, base), photo = path(dest, "a.jpg");
            auto data = load(path(dest, "project.json"));
            require(data["pairs"].toObject()[photo].toArray().first() == photo &&
                        data["photos"].toArray().last() == "/external/b.jpg" &&
                        load(path(dest, ".temp/test.json"))["photo"] == photo &&
                        QDir(path(dest, ".temp/empty")).exists() &&
                        load(path(project, ".temp/test.json"))["photo"] == f,
                    "迁移含隐藏缓存和嵌套的原片路径");
            bool collision = false;
            try {
                migrateProject(project, base);
            } catch (...) {
                collision = true;
            }
            require(collision, "已有项目不可覆盖");
        }
        for (QString suffix : {"mp4", "ts"}) {
            auto file = path(root.path(), "test." + suffix);
            int codec = suffix == "mp4" ? cv::VideoWriter::fourcc('m', 'p', '4', 'v')
                                        : cv::VideoWriter::fourcc('M', 'P', 'G', '2');
            cv::VideoWriter w(file.toStdString(), codec, 25, {160, 120});
            require(w.isOpened(), "无法生成测试视频 " + suffix);
            for (int i = 0; i < 50; ++i) {
                cv::Mat im(120, 160, CV_8UC3, cv::Scalar(20, 20, 20));
                im(cv::Rect((i / 10) * 28, 10, 32, 92)).setTo(cv::Scalar(200, 210, 240));
                w.write(im);
            }
            w.release();
            Clip manual(file);
            require(manual.count >= 49 &&
                        manual.extract(path(root.path(), "manual" + suffix), 5, 45, .4).size() == 4,
                    "定间隔抽帧错误 " + suffix);
            auto chosen = Clip(file).extract(path(root.path(), "auto" + suffix), 0, 49, 0);
            require(chosen.size() >= 3 && chosen.size() <= 6, "自动筛帧错误 " + suffix);
        }
        QString dir = sampleProject(argc > 1 ? argv[1] : root.path());
        {
            QTemporaryDir temp;
            auto f = path(temp.path(), "observations.csv");
            QFile table(f);
            require(table.open(QIODevice::WriteOnly), "自标定观测文件");
            QTextStream os(&table);
            os.setRealNumberPrecision(16);
            os << "target,x,y,z,sx,sy,sz,qw,qx,qy,qz\n";
            QFile trackFile(path(temp.path(), "pos.csv")), markers(path(temp.path(), "target.csv"));
            require(trackFile.open(QIODevice::WriteOnly) && markers.open(QIODevice::WriteOnly),
                    "安装角测试输入");
            QTextStream track(&trackFile), observed(&markers);
            track.setRealNumberPrecision(17);
            observed.setRealNumberPrecision(17);
            track << "gpst,strip,epsg,east,north,ellipsoidal_m,qw,qx,qy,qz,roll_deg,pitch_deg,quality\n";
            observed << "gpst,strip,x,y,z,target\n";
            auto corr = cv::Quatd::createFromAngleAxis(.012, V(2, 3, 6) / 7.).toRotMat3x3();
            for (int k = 0; k < 25; k++)
                for (int j = 0; j < 3; j++) {
                    V feature(k % 5 * 7, k / 5 * 6, 2 * sin(k)),
                        centre(20 * j, k % 3 * 10 + j, 80 + 4 * j);
                    auto q = cv::Quatd::createFromAngleAxis(1.4 * j, V(0, 0, 1));
                    V xyz = corr.t() * q.toRotMat3x3().t() * (feature - centre);
                    double t = 1472450065. + (3 * k + j) * .1;
                    track << t << "," << j + 1 << ",32651";
                    for (auto a : centre.val)
                        track << "," << a;
                    for (int a = 0; a < 4; a++)
                        track << "," << q[a];
                    track << ",0,0,1\n";
                    observed << t << "," << j + 1;
                    for (auto a : xyz.val)
                        observed << "," << a;
                    observed << "," << k << "\n";
                    os << k;
                    for (auto v : {xyz, centre})
                        for (double c : v.val)
                            os << "," << c;
                    for (int i = 0; i < 4; i++)
                        os << "," << q[i];
                    os << "\n";
                }
            os.flush();
            table.close();
            track.flush();
            observed.flush();
            trackFile.close();
            markers.close();
            auto matched = calibrateTrack(trackFile.fileName(), markers.fileName());
            require(matched["轨迹配准"].toObject()["航带数"].toInt() == 3 &&
                        matched["checkAfterMeters"].toDouble() < 1.e-6,
                    "激光姿态与同名点匹配失败");
            require(markers.open(QFile::ReadOnly), "缺少回波");
            markers.readLine();
            QFile rays(path(temp.path(), "crossing.csv"));
            require(rays.open(QFile::WriteOnly), "无法创建回波");
            rays.write("gpst,strip,x,y,z,r,g,b\n");
            while (!markers.atEnd()) {
                auto line = markers.readLine();
                rays.write(line.left(line.lastIndexOf(',')) + ",20,30,40\n");
            }
            rays.close();
            auto automatic = calibrateTrack(trackFile.fileName(), rays.fileName());
            require(automatic["轨迹配准"].toObject()["自动配对"].toBool() &&
                        automatic["checkPairs"].toInt() >= 6 &&
                        automatic["checkAfterMeters"].toDouble() < 1.e-6,
                    "自动匹配失败");
            auto fit = boresight(f);
            require(fit["checkPairs"].toInt() == 10 && fit["checkAfterMeters"].toDouble() < 1.e-6 &&
                        fit["checkBeforeMeters"].toDouble() > .3,
                    "激光自标定独立检查");
        }

        qInfo() << dir;
        auto cfg = load(path(dir, "project.json"));
        cfg["steps"] = 36;
        cfg["contour"] = 2;
        cfg["tin"] = true;
        cfg["gridStep"] = 1;
        cfg["tiles"] = true;
        for (auto option : {"xml", "las14", "b3dm", "editorPackage", "gsTiles", "dem", "ground"})
            cfg[option] = true;
#ifdef MG_FBX
        cfg["fbx"] = true;
#endif
        cfg["i3s"] = i3sAvailable();
        cfg["osgb"] = osgbAvailable();
        cfg["meshS3m"] = true;
        cfg["s3mb"] = true;
        cfg["meshEdge"] = 28;
        cfg["meshShiftX"] = 5;
        cfg["meshBlocks"] = true;
#ifdef MG_MESH_DECIMATION
        cfg["retain"] = 55;
#endif
        cfg["tilePoints"] = 4096;
        cfg["tileSize"] = 256;
        cfg["fill"] = 5;
        cfg["pcd"] = true;
        Job j{dir, cfg, nullptr, [](int p, QString s) {
                  if (p % 10 == 0)
                      qInfo() << p << s;
              }};
        std::atomic_bool interrupted = false;
        {
            Job paused = j;
            paused.cfg["workers"] = 1;
            paused.cfg["quality"] = 0;
            paused.cfg["cacheStereo"] = true;
            auto initial = solve(paused);
            auto copy = initial;
            paused.stop = &interrupted;
            paused.notify = [&](int, QString label) {
                if (label.startsWith("立体校正"))
                    interrupted = true;
            };
            try {
                stereoDense(copy, paused);
                require(false, "立体匹配应当响应停止");
            } catch (std::exception &e) {
                if (QString::fromUtf8(e.what()) != "已停止")
                    throw;
            }
            interrupted = false;
            paused.notify = {};
            copy = initial;
            require(stereoDense(copy, paused) && copy.stats["续算立体像对"].toInt() >= 1,
                    "停止后像对未续算");
            paused.cfg["stereo"] = 2;
            auto flow = initial;
            densify(flow, paused);
            auto resumed = initial;
            densify(resumed, paused);
            require(resumed.stats["续算光流像对"].toInt() > 0 &&
                        resumed.points.size() == flow.points.size(),
                    "光流续算失败");
            for (size_t i = 0; i < flow.points.size(); ++i)
                require(flow.points[i].p == resumed.points[i].p &&
                            flow.points[i].rgb == resumed.points[i].rgb,
                        "光流像对续算不一致");
            paused.cfg["cacheStereo"] = false;
            require(stereoDense(initial, paused) && initial.points.size() == copy.points.size(),
                    "像对续算点数有误");
            for (size_t i = 0; i < copy.points.size(); ++i)
                require(initial.points[i].p == copy.points[i].p &&
                            initial.points[i].rgb == copy.points[i].rgb,
                        "像对续算坐标或颜色变化");
        }
        Job cold = j;
        cold.stop = &interrupted;
        cold.notify = [&](int, QString message) {
            if (message.contains("高斯优化 7 /"))
                interrupted = true;
        };
        try {
            run(cold);
            require(false, "中断未生效");
        } catch (std::exception &e) {
            if (QString::fromUtf8(e.what()) != "已停止")
                throw;
        }
        auto stats = run(j);
        require(stats["续算起始步"].toInt() == 7, "空三复用时未恢复训练");
        qInfo() << stats;
        require(stats["已定位相机"].toInt() == 9 && stats["重投影 RMS (px)"].toDouble() < 1, "空三精度");
        require(stats["训练 PSNR (dB)"].toDouble() > stats["初始 PSNR (dB)"].toDouble(), "训练未改善");
        QString folder = path(dir, "runs/" + stats["任务标识"].toString());
        {
            auto report = load(path(folder, "accuracy.json"));
            const auto ties = report["tie"].toObject();
            int n = 0;
            for (auto cam : report["cameras"].toArray())
                n += cam.toObject()["tie"].toObject()["n"].toInt();
            require(n > 0 && n == ties["n"].toInt() &&
                        ties["p95"].toDouble() >= ties["p50"].toDouble() &&
                        ties["bands"].toArray().size() == 5 && report["cameras"].toArray().size() == 9 &&
                        assessment(report, {.1, .1}).contains("无法评定") &&
                        report == accuracyData(folder, stats),
                    "逐片统计或无检查点提示错误");
            const auto products = report["products"].toObject();
            const auto map = products["maps"].toArray().at(0).toObject();
            require(report["schema"].toInt() == 2 && ties["components"].toInt() == 1 &&
                        ties["largest"].toInt() == 9 &&
                        report["flight"].toObject()["gsd"].toDouble() > 0 &&
                        products["meshInfo"].toObject()["faces"].toInt() > 0 &&
                        !reportPreview(stats, report).empty(),
                    "空三区块、GSD、网格或报告预览错误");
            for (auto key : {"ortho", "surface", "overlap"})
                require(
                    !QImage::fromData(QByteArray::fromBase64(map[key].toString().toLatin1())).isNull(),
                    QString("缺少二维报告图层 ") + key);
            int measured = 0;
            for (auto sensor : report["sensors"].toArray()) {
                const auto field = sensor.toObject()["field"].toObject();
                int count = 0;
                for (auto bin : field["bins"].toArray())
                    count += bin.toArray().at(1).toInt();
                measured += count;
                const auto corr = field["correlation"].toArray();
                require(count == field["n"].toInt() && corr.size() == 8 &&
                            field["sigma"].toArray().size() == 8,
                        "像面分布或相机参数缺失");
                for (int i = 0; i < 8; ++i) {
                    const auto row = corr.at(i).toArray();
                    require(std::abs(row.at(i).toDouble() - 1) < 1e-7, "条件相关矩阵主对角线错误");
                    for (int k = 0; k < i; ++k)
                        require(std::abs(row.at(k).toDouble() - corr.at(k).toArray().at(i).toDouble()) <
                                    1e-7,
                                "条件相关矩阵不对称");
                }
            }
            require(measured == n, "相机分组丢失同名点观测");
        }
        auto model = readCloud(path(folder, stats["主成果"].toString()));
        require(model.splat && int(model.points.size()) == stats["成果点数"].toInt(), "PLY 回读失败");
        for (auto stem : {"cloud", "surface"}) {
            QFile tile(path(folder, QString(stem) + ".s3mb"));
            require(tile.open(QIODevice::ReadOnly) && tile.size() > 1024,
                    QString(stem) + " S3MB 文件缺失");
            QDataStream src(&tile);
            src.setByteOrder(QDataStream::LittleEndian);
            src.setFloatingPointPrecision(QDataStream::SinglePrecision);
            float v;
            quint32 compression, size, stored;
            src >> v >> compression >> size >> stored;
            auto rootTile =
                load(path(folder, QString(stem) + ".scp.json"))["rootTiles"].toArray().at(0).toObject();
            require(std::abs(v - 3.01) < .0001 && compression == 0 && stored == size &&
                        tile.size() == 16 + size && rootTile["url"] == QString(stem) + ".s3mb",
                    "S3MB 头或索引无效");
        }
        if (i3sAvailable()) {
            QFile archive(path(folder, "surface.slpk"));
            require(archive.open(QIODevice::ReadOnly) && archive.read(4).toHex() == "504b0304" &&
                        archive.size() > 2048,
                    "I3S 场景包无效");
        }
        // Interrupt interpolation after one batch. Finish both products from
        // independent checkpoints and compare against a fresh, uninterrupted run.
        for (bool mesh : {false, true}) {
            Job surfaceJob{dir, {{"mesh", mesh}, {"dom", !mesh}, {"gsDom", false}, {"resolution", 3}}};
            auto cloud = readCloud(path(folder, "cloud.ply"));
            QTemporaryDir a, b;
            require(a.isValid() && b.isValid(), "无法建立断点测试目录");
            std::atomic_bool pause = false;
            surfaceJob.stop = &pause;
            bool restored = false;
            surfaceJob.notify = [&](int, QString text) {
                if (text.startsWith("插值") && text.contains("8192 /"))
                    pause = true;
            };
            try {
                products(cloud, cloud, surfaceJob, a.path());
                require(false, "插值未按预期停止");
            } catch (std::exception &e) {
                if (QString::fromUtf8(e.what()) != "已停止")
                    throw;
            }
            pause = false;
            surfaceJob.notify = [&](int, QString text) {
                restored |= text.startsWith("续算") && text.contains("8192 /");
            };
            products(cloud, cloud, surfaceJob, a.path());
            require(restored, "未找到插值断点");
            surfaceJob.stop = nullptr;
            products(cloud, cloud, surfaceJob, b.path());
            QString name = mesh ? "surface.obj" : "DOM.tif";
            QFile result(path(a.path(), name)), expected(path(b.path(), name));
            require(result.open(QIODevice::ReadOnly) && expected.open(QIODevice::ReadOnly) &&
                        result.readAll() == expected.readAll(),
                    "断点前后成果不一致");
        }
        {
            QTemporaryDir refs;
            auto write = [&](QString f, QByteArray data) {
                QFile file(refs.filePath(f));
                require(file.open(QIODevice::WriteOnly) && file.write(data) == data.size(),
                        "巡检底图样本");
            };
            write("tile.obj", "v 0 0 1\nv 0 1 0\nv 1 0 0\nv 1 1 0\nf -4/1/2 -3/2/2 -2/3/2 -1/4/2\n");
            write("metadata.xml", "<ModelMetadata><SRS>EPSG:32651</SRS><SRSOrigin>301878, "
                                  "3467735,116</SRSOrigin></ModelMetadata>");
            vector<cv::Vec3i> faces;
            auto ref = inspectionReference(refs.filePath("tile.obj"), faces);
            require(ref.unit == "m" && ref.epsg == 32651 && ref.origin == V(301878, 3467735, 116) &&
                        faces.size() == 2 && faces.back() == cv::Vec3i(0, 2, 3),
                    "OBJ 外部巡检基准错误");
            require(QDir().mkpath(refs.filePath("Tile/2")), "创建巡检瓦片");
            write("Tile/2/block.obj", "v 1 0 1\nv 2 0 1\nv 1 1 1\nf 1 2 3\n");
            auto assembly = inspectionReference(refs.filePath("metadata.xml"), faces);
            require(assembly.epsg == 32651 && assembly.points.size() == 7 && faces.size() == 3 &&
                        faces.front() == cv::Vec3i(0, 1, 2) && faces.back() == cv::Vec3i(3, 5, 6) &&
                        assembly.stats["外部网格分块"].toInt() == 2,
                    "多块模型的局部面编号或基准错误");
            write("zzz.obj", "v 1 1 1\nf -1 -2 -3\n");
            bool rejected = false;
            try {
                inspectionReference(refs.filePath("metadata.xml"), faces);
            } catch (...) {
                rejected = true;
            }
            require(rejected, "分块的负索引越过了当前文件");
            auto cloud = inspectionReference(path(folder, "cloud.las"), faces);
            require(cloud.unit == "m" && faces.empty() && cloud.points.size() > 100, "LAS 外部巡检底图");
            Scene preview;
            preview.splat = true;
            preview.points.resize(5);
            for (int n = 0; n < 5; ++n)
                preview.points[n].p = {n == 4 ? 100. : .1 * n, 0., 0.};
            require(isolatePreview(preview, .15) == 1 && preview.points.size() == 4, "显示散点筛选");
        }
        auto quality2d = load(path(folder, "quality-2d.json"));
        require(quality2d["DSM 有效像元"].toInt() > 1000 &&
                    quality2d["DSM 有效覆盖 (%)"].toDouble() <= 100 &&
                    QFileInfo(path(folder, "quality-2d.pdf")).size() > 2048,
                "二维质量报告不可用");
        auto autoPlan = meshPlan(model, Json{{"meshMode", 0}});
        auto memoryPlan = meshPlan(model, Json{{"meshMode", 1}, {"blockGiB", .001}, {"meshEdge", 5000}});
        auto lengthPlan = meshPlan(model, Json{{"meshMode", 2}, {"meshEdge", 15}});
        auto anchoredGrid = meshPlan(model, Json{{"meshMode", 2},
                                                 {"meshEdge", 15},
                                                 {"meshAbsolute", true},
                                                 {"meshAnchorX", 502321.5},
                                                 {"meshAnchorY", -9234.75}});
        require(std::abs(std::remainder(anchoredGrid.x + model.origin[0] - 502321.5, 15.)) < 1.e-6 &&
                    std::abs(std::remainder(anchoredGrid.y + model.origin[1] + 9234.75, 15.)) < 1.e-6,
                "分块起点未对齐");
        require(autoPlan.limitMiB > 0 && memoryPlan.limitMiB == 1.024 && lengthPlan.edge == 15 &&
                    lengthPlan.limitMiB == 0 && memoryPlan.edge < 5000,
                "分块模式或单位错误");
        auto compactFile = path(folder, "3dgs/3dgs_mgs/model.mgs");
        auto compact = readCloud(compactFile);
        require(compact.splat && compact.points.size() == model.points.size() && compact.epsg > 0 &&
                    QFileInfo(compactFile).size() <
                        QFileInfo(path(folder, stats["主成果"].toString())).size() / 2,
                "MGS 模型回读失败");
        for (size_t i = 0; i < model.points.size(); i += 83) {
            auto &a = compact.points[i], &b = model.points[i];
            require(cv::norm(a.p - b.p) < 1e-5 && cv::norm(a.rgb - b.rgb) < .004 &&
                        cv::norm(a.slope - b.slope) < .00005 &&
                        cv::norm(a.radius - b.radius) < .001 * cv::norm(b.radius) &&
                        cv::norm(a.orientation.toRotMat3x3() - b.orientation.toRotMat3x3()) < .0002 &&
                        std::abs(a.opacity - b.opacity) < .002,
                    "MGS 量化误差异常");
        }
        QFile damaged(compactFile);
        require(damaged.open(QIODevice::ReadWrite) && damaged.seek(damaged.size() - 1),
                "测试无法修改临时模型");
        char byte;
        require(damaged.getChar(&byte) && damaged.seek(damaged.size() - 1) && damaged.putChar(byte ^ 1),
                "无法模拟损坏");
        damaged.close();
        bool detected = false;
        try {
            readCloud(compactFile);
        } catch (const std::exception &) {
            detected = true;
        }
        require(detected, "MGS 未检测到模型损坏");
        writeModel(compactFile, compact);
        for (auto name :
             {"terrain.obj", "grid.csv", "surface.obj", "cloud.pcd", "3dgs/3dgs_pc_pnts/points.pnts",
              "quality.pdf", "editing.json", "contours.geojson", "surface.ply", "at.xml", "DEM.tif",
              "tiles/DEM/DEM_0_0.tif", "tiles/DSM/DSM_1_0.tif", "tiles/DOM/DOM_0_1.tif",
              "3dgs/3dgs_pc_las/centers.las", "3dgs/3dgs_dom_tif/DOM.tif"})
            require(QFileInfo(path(folder, name)).size() > 50, "成果缺失 " + QString(name));
        {
            auto *ds =
                static_cast<GDALDataset *>(GDALOpen(path(folder, "DSM_5m.tif").toUtf8(), GA_ReadOnly));
            double gt[6];
            require(ds && ds->GetGeoTransform(gt) == CE_None && gt[1] == 5. && gt[5] == -5. &&
                        ds->GetRasterBand(1)->GetNoDataValue() == -9999,
                    "测绘低分辨率 DSM");
            GDALClose(ds);
            require(!QFileInfo::exists(path(folder, "3dgs/3dgs_dom_tif/DSM_5m.tif")),
                    "高斯投影不应生成普通测绘概览");
        }
        {
            Job editor;
            editor.cfg = load(path(folder, "settings.json"));
            auto exchange = prepareEditor(folder, editor);
            require(QFileInfo(path(exchange, "mesh_b3dm/surface.b3dm")).size() > 100 &&
                        QFileInfo(path(exchange, "surface.ply")).size() > 100 &&
                        !load(path(exchange, "editing.json"))["files"].toArray().empty(),
                    "历史网格交接失败");
            require(editingDirectory(folder) == exchange, "未找到已准备的交接目录");
            auto bundle = exportEditing(exchange, root.path(), true);
            require(QFileInfo(path(bundle, "exchange/AT.xml")).isFile() &&
                        load(path(bundle, "editing.json"))["sha256"].toObject().size() >= 5,
                    "导出交接目录失败");
            auto plain = exportEditing(exchange, root.path(), false);
            require(!QFileInfo(path(plain, "exchange")).exists(), "未勾选照片时意外导出影像");
            QFile xml(path(folder, "exchange/AT.xml"));
            require(xml.open(QIODevice::ReadOnly), "缺少交接空三");
            QXmlStreamReader reader(&xml);
            int photos = 0, terms = 0;
            while (!reader.atEnd()) {
                if (reader.readNext() != QXmlStreamReader::StartElement)
                    continue;
                if (reader.name() == QStringLiteral("ImagePath")) {
                    auto f = reader.readElementText();
                    require(!cv::imread(path(folder, "exchange/" + f).toStdString()).empty(),
                            "交接影像无法读取");
                    ++photos;
                } else if (reader.name().startsWith(QStringLiteral("M_")))
                    ++terms;
            }
            require(!reader.hasError() && photos == 9 && terms == photos * 9,
                    "交接文件引用或旋转不完整");
            QFile tile(path(folder, "mesh_b3dm/surface.b3dm"));
            require(tile.open(QIODevice::ReadOnly), "B3DM 缺失");
            auto bytes = tile.readAll();
            auto get = [&](int k) { return qFromLittleEndian<quint32>(bytes.constData() + k); };
            require(bytes.startsWith("b3dm") && get(8) == bytes.size() && bytes.size() % 8 == 0,
                    "B3DM 长度错误");
            int start = 28 + get(12);
            require(start % 8 == 0 && bytes.mid(start, 4) == "glTF" &&
                        get(start + 8) == bytes.size() - start,
                    "GLB 长度错误");
            auto model = QJsonDocument::fromJson(bytes.mid(start + 20, get(start + 12))).object();
            auto a = model["accessors"].toArray();
            auto m = load(path(folder, "mesh.json"));
            require(a.size() == 3 && a[0].toObject()["count"] == m["vertices"] &&
                        a[2].toObject()["count"].toInt() == 3 * m["faces"].toInt(),
                    "瓦片面数或顶点数不一致");
        }
        auto mesh = load(path(folder, "mesh_tiles/index.json"));
        qint64 actual = 0;
        for (auto v : mesh["tiles"].toArray()) {
            QFile f(path(folder, "mesh_tiles/" + v.toObject()["file"].toString()));
            require(f.open(QIODevice::ReadOnly), "缺失网格块");
            actual += f.readAll().count("\nf ");
        }
        require(mesh["tiles"].toArray().size() > 1 && actual == mesh["faces"].toInteger() && actual > 0,
                "OBJ 分块丢失三角面");
#ifdef MG_FBX
        Assimp::Importer importer;
        auto fbx = importer.ReadFile(path(folder, "surface.fbx").toStdString(), 0);
        require(fbx && fbx->mNumMeshes == 1 && fbx->mMeshes[0]->mNumFaces == actual &&
                    fbx->mMeshes[0]->HasVertexColors(0),
                "FBX 回读或顶点色、面数错误");
#endif
        if (osgbAvailable()) {
            QFile binary(path(folder, "surface.osgb"));
            require(binary.open(QIODevice::ReadOnly) && binary.read(8).toHex() == "a10e916c4545fb1a" &&
                        binary.size() > actual,
                    "OSGB 网格输出错误");
        }
        auto reduction = load(path(folder, "mesh.json"));
        require(reduction["faces"].toInteger() == actual && reduction["vertices"].toInt() > 2,
                "网格面数与分块不符");
#ifdef MG_MESH_DECIMATION
        require(std::abs(reduction["actualPercent"].toDouble() - 55.) < .1, "网格未按面数简化");
#endif
        QFile obj(path(folder, "surface.obj")), ply(path(folder, "surface.ply"));
        require(obj.open(QIODevice::ReadOnly) && ply.open(QIODevice::ReadOnly), "无法验证网格");
        auto header = ply.read(400);
        require(obj.readAll().count("\nf ") == actual &&
                    header.contains("element face " + QByteArray::number(actual) + "\n") &&
                    header.contains("element vertex " +
                                    QByteArray::number(reduction["vertices"].toInt()) + "\n"),
                "网格 PLY 与 OBJ 面数或顶点数不符");
        auto tileRoot = path(folder, "3dgs/3dgs_3dtiles");
        int leaves = 0, nodes = 0;
        std::function<void(Json)> inspect = [&](Json node) {
            ++nodes;
            QFile f(path(tileRoot, node["content"].toObject()["uri"].toString()));
            require(f.open(QIODevice::ReadOnly), "GLB 不存在");
            auto data = f.readAll();
            auto u32 = [&](int offset) {
                require(offset >= 0 && offset + 4 <= data.size(), "GLB 数据越界");
                return qFromLittleEndian<quint32>(data.data() + offset);
            };
            require(data.startsWith("glTF") && u32(4) == 2 && u32(8) == data.size() &&
                        u32(16) == 0x4e4f534a,
                    "GLB 文件头");
            int size = u32(12);
            auto doc = QJsonDocument::fromJson(data.mid(20, size)).object();
            auto primitive =
                doc["meshes"].toArray().at(0).toObject()["primitives"].toArray().at(0).toObject();
            require(primitive["attributes"].toObject().contains("KHR_gaussian_splatting:SCALE") &&
                        primitive["attributes"].toObject().contains(
                            "KHR_gaussian_splatting:SH_DEGREE_1_COEF_2") &&
                        primitive["extensions"].toObject().contains("KHR_gaussian_splatting"),
                    "高斯属性缺失");
            int count = doc["accessors"].toArray().at(0).toObject()["count"].toInt();
            require(count > 0 && count <= 4096 && int(u32(20 + size)) == 104 * count &&
                        data.size() == 28 + size + 104 * count,
                    "GLB 数据长度");
            if (node["children"].toArray().isEmpty())
                leaves += count;
            for (auto child : node["children"].toArray())
                inspect(child.toObject());
        };
        inspect(load(path(tileRoot, "tileset.json"))["root"].toObject());
        require(nodes > 1 && nodes == stats["高斯分块数"].toInt() && leaves == int(model.points.size()),
                "高斯分块丢点");
        QFile at(path(folder, "at.xml"));
        require(at.open(QIODevice::ReadOnly), "相机导出失败");
        QXmlStreamReader doc(&at);
        int cameras = 0;
        while (!doc.atEnd())
            if (doc.readNext() == QXmlStreamReader::StartElement && doc.name() == QString("Camera"))
                ++cameras;
        require(!doc.hasError() && cameras == 9, "相机 XML 无效");
        auto las = readCloud(path(folder, "cloud.las"));
        require(las.epsg > 0 &&
                    std::count_if(las.points.begin(), las.points.end(),
                                  [](auto &p) { return p.classification == 2; }) ==
                        stats["地面点数"].toInt() &&
                    stats["地面点数"].toInt() > 0,
                "LAS 1.4 分类或投影丢失");
        for (bool modern : {false, true}) {
            auto laz = path(root.path(), modern ? "modern.laz" : "classic.laz");
            writeLaz(laz, las, modern);
            auto decompressed = readCloud(laz);
            require(decompressed.points.size() == las.points.size() &&
                        decompressed.points[42].classification == las.points[42].classification &&
                        (!modern || decompressed.epsg == las.epsg) &&
                        cv::norm(decompressed.points[42].p + decompressed.origin - las.points[42].p -
                                 las.origin) < .002,
                    "LAZ 坐标或投影回读错误");
        }
        {
            Scene laser;
            laser.unit = "m";
            laser.stats["LAS 调整标准时间"] = true;
            for (int i = 0; i < 50; i++)
                for (int k = 1; k <= 2; k++) {
                    Ellipsoid p;
                    p.p = {double(i), 0, 1};
                    p.gpsSeconds = 400000000.125 + i;
                    p.sourceId = k;
                    p.rgb = V::all(k == 1 ? .4 : .6);
                    laser.points.push_back(p);
                }
            auto file = path(root.path(), "strips.las");
            writeLas(file, laser, false);
            Job crop;
            crop.cfg = {{"timeCrop", true},
                        {"timeFrom", 400000010.125},
                        {"timeTo", 400000039.125},
                        {"balanceStrips", true}};
            Scene clipped;
            mergeClouds(clipped, {file}, crop, false);
            require(clipped.points.size() == 60 && clipped.points[0].gpsSeconds == 400000010.125 &&
                        clipped.stats["光照均衡来源数"].toInt() == 2 &&
                        cv::norm(clipped.points[0].rgb - clipped.points[1].rgb) < .001,
                    "航带时间裁切和重叠亮度均衡");
            Scene chain;
            chain.unit = "m";
            for (int i = 0; i < 120; ++i)
                for (int k = i / 60; k <= i / 60 + 1; ++k) {
                    Ellipsoid p;
                    p.p = {double(i), 0, 0};
                    p.sourceId = k + 1;
                    p.rgb = V::all(.42 + .06 * k);
                    chain.points.push_back(p);
                }
            auto chainFile = root.filePath("chain.las");
            writeLas(chainFile, chain);
            Job chainJob;
            chainJob.cfg["balanceStrips"] = true;
            Scene adjusted;
            mergeClouds(adjusted, {chainFile}, chainJob, false);
            require(adjusted.stats["光照均衡来源数"].toInt() == 3 &&
                        cv::norm(adjusted.points.front().rgb - adjusted.points.back().rgb) < .001,
                    "多航带亮度传递");
            auto dest = path(root.path(), "strips.laz");
            writeLaz(dest, clipped, true);
            auto back = readCloud(dest);
            require(back.stats["LAS 调整标准时间"].toBool() && back.points[1].sourceId == 2 &&
                        back.points.back().gpsSeconds == 400000039.125,
                    "LAZ 时间与航带来源保留");
        }
        {
            Scene survey;
            survey.unit = "m";
            survey.epsg = 32651;
            survey.origin = {300000, 3400000, 42};
            for (int k : {1, 2})
                for (int y = 0; y < 24; y++)
                    for (int x = 0; x < 32; x++) {
                        Ellipsoid p;
                        p.sourceId = k;
                        p.p = {x + .13, y + .15, x * .032 + (k == 2 ? .12 : 0.)};
                        p.gpsSeconds = 10 + x;
                        survey.points.push_back(p);
                    }
            auto motion = path(root.path(), "motion.csv");
            QFile table(motion);
            require(table.open(QFile::WriteOnly), "无法生成姿态样例");
            table.write("strip,time_s,x,y,alt,roll,pitch\n1,1,0,0,100,-2,-4\n1,2,3,4,100,3,7\n2,1,0,0,"
                        "110,0,4\n2,2,5,0,110,3,5\n");
            table.close();
            auto rows = readFlightRows(motion);
            Job j;
            j.cfg = {{"stripFit", true}, {"flightSamples", rows}, {"cloudBlockMode", 2},
                     {"cloudEdge", 8},   {"las", true},           {"laz", true},
                     {"las14", true}};
            auto folder = path(root.path(), "laser_test");
            stripReport(survey, j, folder);
            require(survey.stats["航带高程改正数"].toInt() == 1 &&
                        std::abs(survey.points[768].p[2]) < 1.e-6,
                    "航带高度改正未生效");
            auto detail = path(folder, "report/flight_strip_accuracy");
            QFile csv(path(detail, "Flight_Strip_Speed_Accuracy.csv"));
            require(csv.open(QFile::ReadOnly) && csv.readAll().contains("1,5,5,0,0,5") &&
                        QFileInfo(path(detail, "Flight_Strip_Altitude_Accuracy.csv")).size() > 20 &&
                        QFileInfo(path(detail, "Flight_Strip_Roll_Accuracy.csv")).size() > 20 &&
                        QFileInfo(path(detail, "Flight_Strip_Overlap_Ratio.csv")).size() > 20,
                    "航线报告内容错误");
            auto grid = laserGrid(survey, j.cfg);
            saveLaserGrid(survey, j, grid, folder);
            require(survey.stats["点云分块数"].toInt() == 12, "点云分块数量不对");
            j.cfg["gridPlan"] = Json{
                {"epsg", 32651}, {"x", grid.x}, {"y", grid.y}, {"side", 8}, {"blocks", Array{"X1_Y2"}}};
            selectLaserGrid(survey, j, laserGrid(survey, j.cfg));
            auto cloud = readCloud(path(folder, "cloud_tiles/X1_Y2.laz"));
            require(cloud.points.size() == 128 && survey.points.size() == 128 &&
                        cloud.points.back().sourceId == 2 &&
                        cv::norm(cloud.origin + cloud.points[0].p - survey.origin - survey.points[0].p) <
                            .01,
                    "分块重复、遗漏或定位错误");
            for (auto &p : survey.points)
                if (p.sourceId == 2)
                    p.p[2] += .55;
            stripReport(survey, j, folder);
            require(survey.stats["航带高程改正数"].toInt() == 0, "超限高程差不应自动改动");
        }
        {
            Scene rgb;
            rgb.unit = "m";
            cv::RNG rng(123);
            for (int x = 0; x < 70; ++x)
                for (int y = 0; y < 60; ++y) {
                    Ellipsoid p;
                    auto v = rng.uniform(.12, .84);
                    p.rgb = {v, v, v};
                    p.p = {x * .1, y * .1, 4};
                    p.sourceId = 1;
                    rgb.points.push_back(p);
                    p.p += V(.2, -.1, 0);
                    p.sourceId = 2;
                    p.rgb *= .87;
                    rgb.points.push_back(p);
                }
            Job correction;
            correction.cfg["rgbShift"] = true;
            stripReport(rgb, correction, root.path());
            require(rgb.stats["RGB 水平校正航带数"].toInt() == 1 &&
                        cv::norm(rgb.points[0].p - rgb.points[1].p) < 1.e-8,
                    "RGB 航带平移检查失败");
            for (auto &p : rgb.points)
                p.rgb = V(.4, .4, .4);
            stripReport(rgb, correction, root.path());
            require(rgb.stats["RGB 水平校正航带数"].toInt() == 0, "低纹理场景误校正");
        }
        Scene utility;
        utility.unit = "m";
        for (int i = 0; i < 100; i++) {
            Ellipsoid p;
            p.p = V(.1 * i, 0, 0);
            utility.points.push_back(p);
            p.p[2] = 8;
            utility.points.push_back(p);
        }
        Job checks;
        checks.cfg["wire"] = true;
        checks.cfg["laserFit"] = true;
        lineCandidates(utility, checks, root.path());
        require(utility.stats["架空线候选点"].toInt() == 100, "线性候选点检测失败");
        {
            require(!QFileInfo::exists(path(root.path(), "conductors.las")), "直边不应提取为悬垂导线");
            auto sagging = utility;
            for (auto &p : sagging.points)
                if (p.p[2] > 4)
                    p.p[2] += .018 * std::pow(p.p[0] - 5, 2);
            lineCandidates(sagging, checks, root.path());
            auto curve =
                load(path(root.path(), "conductors.json"))["spans"].toArray().first().toObject();
            auto wire = readCloud(path(root.path(), "conductors.las"));
            require(wire.points.size() == 100 && wire.points[0].classification == 14 &&
                        sagging.points[1].classification == 1 &&
                        std::abs(curve["sag_m"].toDouble() - .441045) < .001,
                    "导线点云或弧垂错误");
        }
        Array pairs;
        for (auto v : {V(0, 0, 0), V(0, 10, 0), V(10, 0, 0), V(10, 10, 0)}) {
            bool check = v[0] + v[1] > 15;
            pairs.append(Json{
                {"observed", arr(v)}, {"known", arr(v + V(1, 2, check ? 4 : 3))}, {"check", check}});
        }
        checks.cfg["laserControl"] = pairs;
        adjustLaser(utility, checks, root.path());
        require(cv::norm(utility.points[0].p + utility.origin - V(1, 2, 3)) < 1.e-6 &&
                    std::abs(utility.stats["检查点 RMS (m)"].toDouble() - 1) < 1.e-6,
                "点云检核错误");
        auto old = path(root.path(), "classic.las");
        writeLas(old, las);
        Scene merged;
        mergeClouds(merged, {old, path(folder, "cloud.las")}, j, false);
        require(merged.points.size() == 2 * las.points.size(), "多文件合并");
        Job thin = j;
        thin.cfg["density"] = 50;
        thin.cfg["denoise"] = true;
        thin.cfg["smoothing"] = 30;
        prepareCloud(merged, thin);
        require(merged.points.size() <= las.points.size() && !merged.points.empty(), "采样失败");
        Job water = j;
        water.cfg["water"] =
            Array{Array{-500, -500, 2}, Array{500, -500, 4}, Array{500, 500, 3}, Array{-500, 500, 3}};
        flatten(merged, water, 1);
        require(merged.points.front().p[2] == 3 && merged.stats["水面平整点数"].toInt() > 0,
                "水面平整失败");
        auto pc = readCloud(path(folder, "cloud.ply"));
        restore(pc, load(path(folder, "scene.json")));
        require(cv::norm((las.origin + las.points[0].p) - (pc.origin + pc.points[0].p)) < .002,
                "LAS 坐标不一致");
        require(!preview(path(folder, "DOM.tif")).isNull() && !preview(path(folder, "DSM.tif")).isNull(),
                "栅格预览");
        require(QFileInfo(path(folder, "cameras.csv")).size() > 250, "缺失相机报告");
        auto a = pc.cameras.front().eye, b = pc.cameras.back().eye, target = pc.points[0].p;
        {
            Scene plane;
            for (auto p : {V(0, 0, 0), V(8, 0, 0), V(0, 8, 0)})
                plane.points.push_back({p});
            vector<cv::Vec3i> faces{{0, 1, 2}};
            require(clearance(plane, {2, 2, -5}, {2, 2, 5}, faces) == 0 &&
                        clearance(plane, {1, 1, 3}, {3, 3, 3}, faces) == 3 &&
                        clearance(plane, {-2, 4, 0}, {-2, 4, 0}, faces) == 2 &&
                        clearance(plane, {-2, 1, 0}, {6, 1, 0}, faces) < 1e-9,
                    "网格穿越、悬停或边界间距错误");
        }
        Json manual{
            {"eye", arr(a)}, {"target", arr(target)}, {"aim", false}, {"bearing", 90}, {"pitch", -30}};
        auto manualRay = cameraAim(manual) - a;
        require(cv::norm(manualRay - V(std::sqrt(75.), 0, -5)) < 1.e-7, "巡检偏航俯仰手动模式错误");
        auto aimed = inspectionFrame(manual, 1., 1.5);
        require(cv::norm(aimed.axes * manualRay - V(0, 0, 10)) < 1.e-7, "手动预览未对准方位");
        manual["pitch"] = -90;
        auto nadir = inspectionFrame(manual, 1., 1.5);
        require(std::abs(nadir.axes(0, 1) + 1) < 1.e-7 && std::abs(nadir.axes(2, 2) + 1) < 1.e-7,
                "俯拍偏航预览错误");
        manual["aim"] = true;
        require(cv::norm(cameraAim(manual) - target) < 1.e-8, "目标锁定错误");
        auto sim = targetFrame(a, target, 1., 1.5);
        auto tele = targetFrame(a, target, 2, 1.5);
        require(tele.focal == 2 * sim.focal && tele.axes == sim.axes, "变焦改变了目标朝向");
        auto projectedTarget = sim.project(target);
        require(std::abs(sim.cx - projectedTarget[0]) + std::abs(sim.cy - projectedTarget[1]) < 1.e-6,
                "模拟视角错误");
        require(clearance(pc, a, target) < .00001 && clearance(pc, a, b) > 0, "航点间距计算错误");
        Array route{Json{{"name", "A <1>"}, {"eye", arr(a)}, {"target", arr(target)}},
                    Json{{"eye", arr(b)}, {"target", arr(target)}}};
        auto exportName = path(root.path(), "draft.kml");
        routeKml(exportName, pc, {{"points", route}});
        {
            auto name = path(root.path(), "draft.kmz");
            auto kmz =
                Json{{"points", route}, {"aircraft", "M3E"}, {"yaw", "朝向目标"}, {"finish", "返航"}};
            double z = pc.origin[2] + std::min(a[2], b[2]) - 65;
            pilotPackage(name, pc, kmz, z, 40.);
            auto duplicate = root.filePath("on-card.kmz");
            copyPilotPackage(name, duplicate);
            copyPilotPackage(exportName, root.filePath("on-card.kml"));
            for (QString ext : {"kml", "kmz"}) {
                QFile fake(root.filePath("broken." + ext));
                require(fake.open(QFile::WriteOnly), "测试介质不可写");
                fake.write(ext == "kml" ? "<kml "
                                          "xmlns='http://www.opengis.net/kml/"
                                          "2.2'><Placemark><Point><coordinates>200,92</coordinates></"
                                          "Point></Placemark></kml>"
                                        : "PKbroken");
                fake.close();
                auto dst = root.filePath("out." + ext);
                bool caught = false;
                try {
                    copyPilotPackage(fake.fileName(), dst);
                } catch (const std::exception &) {
                    caught = true;
                }
                require(caught && !QFileInfo::exists(dst), "损坏的航线不应发布");
            }
            bool blocked = false;
            try {
                copyPilotPackage(name, duplicate);
            } catch (const std::exception &) {
                blocked = true;
            }
            require(blocked && QFileInfo(duplicate).size() == QFileInfo(name).size(),
                    "介质副本或防覆盖校验失败");
            std::unique_ptr<zip_t, decltype(&zip_discard)> zip(
                zip_open(name.toUtf8(), ZIP_RDONLY | ZIP_CHECKCONS, nullptr), zip_discard);
            require(zip && zip_get_num_entries(zip.get(), 0) == 2, "KMZ 目录错误");
            for (auto part : {"wpmz/template.kml", "wpmz/waylines.wpml"}) {
                std::unique_ptr<zip_file_t, decltype(&zip_fclose)> doc(zip_fopen(zip.get(), part, 0),
                                                                       zip_fclose);
                QByteArray data(65536, 0);
                auto n = doc ? zip_fread(doc.get(), data.data(), data.size()) : 0;
                require(n > 0, "KMZ 文档缺失");
                data.resize(n);
                QXmlStreamReader r(data);
                int heights = 0;
                while (!r.atEnd()) {
                    r.readNext();
                    if (!r.isStartElement())
                        continue;
                    if (r.name() == u"height" || r.name() == u"executeHeight") {
                        require(r.namespaceUri() == u"http://www.dji.com/wpmz/1.0.2" &&
                                    std::abs(r.readElementText().toDouble() -
                                             (pc.origin[2] + (heights ? b : a)[2] - z)) < 1e-5,
                                "WPML 相对高度错误");
                        ++heights;
                    }
                }
                require(!r.hasError() && heights == 2 && data.contains("relativeToStartPoint") &&
                            data.contains("executeLostAction"),
                        "WPML 文件无效");
            }
            bool rejected = false;
            try {
                pilotPackage(name, pc, kmz, z + 10000, 40.);
            } catch (const std::exception &) {
                rejected = true;
            }
            require(rejected, "应拒绝未核对的负高度");
        }
        QFile draft(exportName);
        require(draft.open(QFile::ReadOnly), "巡检导出失败");
        QXmlStreamReader xml(&draft);
        int placemarks = 0;
        while (!xml.atEnd()) {
            xml.readNext();
            if (xml.isStartElement() && xml.name() == u"Placemark")
                placemarks++;
        }
        require(!xml.hasError() && placemarks == 5, "巡检 KML 内容错误");
        auto world = pc.origin + target;
        auto checkRoundTrip = projectGPS(unprojectGPS(world, pc.epsg), pc.epsg);
        require(cv::norm(world - checkRoundTrip) < 1.e-4, "投影往返错误");
        auto original = pc.origin;
        rebase(pc, {{"origin", arr(original + V(10, 0, 0))}});
        require(cv::norm(pc.points.front().p + pc.origin - world) < .00001, "原点移动破坏坐标");
        rebase(pc, {{"origin", arr(original)}});
        auto before = pc.points.size();
        mergeClouds(pc, {path(folder, "cloud.las")}, j, true);
        require(pc.points.size() > before, "融合失败");
        auto packed = load(path(dir, "project.json"));
        packed["fusion"] = Array{old};
        packed["visiblePairs"] =
            Json{{packed["photos"].toArray().first().toString(), packed["photos"].toArray().last()}};
        auto trackDir = QString("track-20240101-153020-101");
        packed["trajectory"] = trackDir;
        require(QDir().mkpath(path(dir, trackDir)), "建立轨迹测试目录失败");
        for (auto k : {"track.csv", "quality.json", "trajectory.pos"})
            save(path(path(dir, trackDir), k), Json{{"test", true}});
        save(path(dir, "project.json"), packed);
        auto zip = path(root.path(), "pack.zip");
        pack(dir, zip);
        auto copy = unpack(zip, root.path());
        require(load(path(copy, "project.json"))["photos"].toArray().size() == 9, "任务包回读");
        require(QFileInfo::exists(load(path(copy, "project.json"))["fusion"].toArray().at(0).toString()),
                "任务包丢失 LAS");
        auto copied = load(path(copy, "project.json"));
        auto firstName = copied["photos"].toArray().first().toString();
        require(QFileInfo(copied["visiblePairs"].toObject()[firstName].toString()).isFile() &&
                    QFileInfo(path(path(copy, trackDir), "track.csv")).isFile(),
                "配对文件或轨迹未打包");
        auto imported = load(path(copy, "runs/" + QFileInfo(folder).fileName() + "/scene.json"));
        require(QFileInfo::exists(imported["cameras"].toArray().first().toObject()["photo"].toString()),
                "导入后相机未绑定");
        {
            // Independent archive with an enclosing folder, absolute references in
            // the index, a standard point cloud, and a thumbnail to ignore.
            auto mission = [&](QString name, QByteArray filename, QByteArray index) {
                auto file = path(root.path(), name + ".ZIP");
                auto z = zip_open(file.toUtf8(), ZIP_CREATE | ZIP_EXCL, nullptr);
                require(z, "测试包创建失败");
                auto entry = [&](const char *n, zip_source_t *s) {
                    require(s && zip_file_add(z, n, s, ZIP_FL_ENC_UTF_8) >= 0, "测试条目创建失败");
                };
                entry("sample/mission.json", zip_source_buffer(z, index.constData(), index.size(), 0));
                entry("sample/thumbnail/view.jpg", zip_source_buffer(z, "abc", 3, 0));
                if (name == "catalogue") {
                    static const char list[] =
                        R"([{"id":"one","path":"./one.JPG","geo_desc":{"geo_cs":"EPSG:4326"},"gps":{"lng":118,"lat":40,"altitude":110},"orientation_type":"YPR","orientation":[-10,-90,0]}])";
                    entry("sample/images/survey/image_list.json",
                          zip_source_buffer(z, list, sizeof(list) - 1, 0));
                }
                auto jpeg = packed["photos"].toArray().first().toString();
                entry(filename.constData(), zip_source_file(z, jpeg.toUtf8(), 0, 0));
                entry("sample/3d/pointcloud.LAS", zip_source_file(z, old.toUtf8(), 0, 0));
                static const char triangle[] = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3/-1 -2/-1 -1/-1\n";
                entry("sample/3d/block.OBJ", zip_source_buffer(z, triangle, sizeof(triangle) - 1, 0));
                entry("sample/data/flight.MRK", zip_source_buffer(z, "example", 7, 0));
                require(zip_close(z) == 0, "任务包写入失败");
                return file;
            };
            auto index =
                QByteArray(R"({"missionName":"Air survey","photos":["/external/ignored.jpg"]})");
            auto task = unpack(mission("valid", "sample/data/sub/first.JPG", index), root.path());
            auto cfg = load(path(task, "project.json"));
            auto images = cfg["photos"].toArray();
            require(cfg["name"] == "Air survey" && images.size() == 1 &&
                        images.at(0).toString().endsWith("media/data/sub/first.JPG") &&
                        !photoBgr(images.at(0).toString(), 128).empty(),
                    "任务索引或影像路径错误");
            auto latest = load(path(task, "latest.json"));
            auto run = path(task, "runs/" + latest["id"].toString());
            require(!readCloud(path(run, latest["primary"].toString())).points.empty() &&
                        !load(path(run, "mission.json")).empty(),
                    "标准任务包点云或索引丢失");
            vector<cv::Vec3i> importedFaces;
            auto importedMesh = inspectionReference(path(run, "import/2/block.obj"), importedFaces);
            require(importedMesh.points.size() == 3 && importedFaces.size() == 1 &&
                        QFileInfo(path(cfg["gnssDir"].toString(), "flight.MRK")).isFile(),
                    "任务包 OBJ 和 GNSS 素材");
            auto real = load(
                path(unpack(mission("catalogue", "sample/images/survey/one.JPG", QByteArray(64, 'a')),
                            root.path()),
                     "project.json"));
            auto key = real["photos"].toArray().first().toString();
            require(real["pos"].toObject()[key].toArray() == Array{118, 40, 110} &&
                        real["angles"].toObject()[key].toArray() == Array{-10, -90, 0} &&
                        real["angleMode"].toInt() == 1,
                    "任务包影像清单的 GPS 与姿态未恢复");
            for (auto f : {mission("badpath", "sample/../escape.jpg", index),
                           mission("badindex", "sample/image.jpg", "invalid")}) {
                auto count = QDir(root.path()).entryList(QDir::Dirs).size();
                bool rejected = false;
                try {
                    unpack(f, root.path());
                } catch (const std::exception &) {
                    rejected = true;
                }
                require(rejected && QDir(root.path()).entryList(QDir::Dirs).size() == count,
                        "异常任务包应回滚");
            }
        }
        auto params = path(root.path(), "params.zip");
        pack(dir, params, false, false);
        auto fresh = unpack(params, root.path());
        require(load(path(fresh, "project.json"))["photos"].toArray().empty() &&
                    !QFileInfo::exists(path(fresh, "latest.json")),
                "参数包不应包含照片或批次");
        // Independently specified ground targets and their image observations. The
        // fourth target is a checkpoint; a 1 metre bias should stay in the residual.
        Array controls;
        for (V xyz : {V(-15, -13, 0), V(-15, 13, 0), V(15, 13, 0), V(15, -13, 0)}) {
            Json uv;
            for (int i = 0; i < 9; ++i) {
                int row = i / 3, col = row % 2 ? 2 - i % 3 : i % 3;
                double x = (col - 1) * 9, y = (row - 1) * 8, z = 86 + (i % 2) * 3 + (i % 3);
                uv[QString::number(i)] =
                    Array{.5 + 600 * (xyz[0] - x) / (z * 640), .5 - 600 * (xyz[1] - y) / (z * 480)};
            }
            bool check = controls.size() == 3;
            if (check)
                xyz[2] += 1;
            controls.append(Json{{"xyz", arr(xyz)}, {"uv", uv}, {"check", check}});
        }
        Job ground = j;
        ground.cfg["gcp"] = controls;
        ground.cfg["atOnly"] = true;
        auto independent = run(ground);
        qInfo() << independent;
        auto errors =
            load(path(dir, "runs/" + independent["任务标识"].toString() + "/control.json"))["points"]
                .toArray();
        require(errors.size() == 4 && errors.last().toObject()["check"].toBool() &&
                    errors.last().toObject()["error"].toDouble() > .6,
                "逐点三维误差错误");
        require(independent["控制点 RMS (m)"].toDouble() < .4 &&
                    independent["检查点 RMS (m)"].toDouble() > .6,
                "控制点或独立检查失败");
        {
            QString batch = path(dir, "runs/" + independent["任务标识"].toString());
            const auto data = load(path(batch, "accuracy.json"));
            const auto check = data["check"].toObject();
            const auto point = data["points"].toArray().last().toObject();
            const auto marks = point["marks"].toArray();
            double sum = 0;
            for (auto mark : marks)
                sum += std::pow(mark.toObject()["error"].toDouble(), 2);
            require(data["control"].toObject()["n"].toInt() == 3 && check["n"].toInt() == 1 &&
                        std::abs(check["xyz"].toDouble() - independent["检查点 RMS (m)"].toDouble()) <
                            1.e-7 &&
                        assessment(data, {100., .2}).contains("高程 >") && marks.size() == 9 &&
                        point["visible"].toInt() == 9 && point["marked"].toInt() == 9 &&
                        point["intersection"].isDouble() &&
                        marks.at(0).toObject()["rayDistance"].isDouble() &&
                        std::abs(std::sqrt(sum / marks.size()) - point["rms"].toDouble()) < 1.e-5,
                    "独立检查、逐刺点计算或限值比较错误");
            QFile pdf(path(batch, "quality.pdf"));
            require(pdf.open(QIODevice::ReadOnly) && pdf.read(5) == "%PDF-", "精度报告缺失");
        }
        ground.cfg["gcp"] = Array{controls[0], controls[1]};
        ground.cfg["baseline"] = 26.;
        ground.cfg["gps"] = false;
        auto anchored = run(ground);
        require(anchored["已知距离定标 (m)"].toInt() == 26 && anchored["长度单位"] == "m" &&
                    anchored["端点 1 重投影 RMS (px)"].toDouble() < 2,
                "距离约束失败");
        Job scaled = ground;
        scaled.controlAT = path(dir, "runs/" + anchored["任务标识"].toString());
        scaled.cfg["baseline"] = 39.;
        scaled.cfg["applyScale"] = true;
        auto metric = run(scaled);
        require(std::abs(metric["端点实测距离 (m)"].toDouble() - 26.) < 1.e-3 &&
                    std::abs(metric["比例"].toDouble() - 1.5) < 1.e-4,
                "已有米制空三未按输入约束缩放");
        scaled.controlAT = path(dir, "runs/" + metric["任务标识"].toString());
        auto again = run(scaled);
        require(std::abs(again["距离检核差 (m)"].toDouble(100.)) < 1.e-3,
                "重复优化错误叠加长度比例");
        // Multi-exposure calibrated inputs. The linear channel ratios must
        // survive the camera solution, reprojection, weighting and nodata mask.
        GDALAllRegister();
        for (int bands : {1, 5}) {
            Json config = load(path(dir, "project.json"));
            int count = 0;
            Array files;
            Json positions;
            for (auto v : config["photos"].toArray()) {
                QImage g = QImage(v.toString()).convertToFormat(QImage::Format_Grayscale8);
                int width = g.width(), height = g.height();
                require(!g.isNull(), "合成航片丢失");
                auto file = path(root.path(), QString("exposure-%1-%2.tif").arg(bands).arg(count++));
                auto ds = GetGDALDriverManager()->GetDriverByName("GTiff")->Create(
                    file.toUtf8(), width, height, bands, GDT_Float32, nullptr);
                require(ds, "生成辐射样例失败");
                vector<float> band(width * height);
                for (int k = 1; k <= bands; ++k) {
                    for (int y = 0; y < height; ++y)
                        for (int x = 0; x < width; ++x) {
                            float brightness = (1 + g.constScanLine(y)[x]) / 512.f;
                            band[y * width + x] = bands == 1 ? 25 + brightness * 10
                                                  : k == 5   ? 2 * brightness
                                                             : brightness;
                        }
                    if (bands == 5) {
                        auto name = file.chopped(4) + "_" +
                                    QStringList{"B", "G", "R", "RE", "NIR"}[k - 1] + ".tif";
                        auto single = GetGDALDriverManager()->GetDriverByName("GTiff")->Create(
                            name.toUtf8(), width, height, 1, GDT_Float32, nullptr);
                        require(single && single->GetRasterBand(1)->RasterIO(
                                              GF_Write, 0, 0, width, height, band.data(), width, height,
                                              GDT_Float32, 0, 0) == CE_None,
                                "分波段写入");
                        GDALClose(single);
                    }
                    require(ds->GetRasterBand(k)->RasterIO(GF_Write, 0, 0, width, height, band.data(),
                                                           width, height, GDT_Float32, 0, 0) == CE_None,
                            "写入航测测试波段失败");
                }
                GDALClose(ds);
                files.append(file);
                positions[file] = config["pos"].toObject()[v.toString()];
            }
            config["type"] = bands == 1 ? 3 : 2;
            config["surveyRaster"] = true;
            config.remove("fusion");
            config["photos"] = files;
            config["pos"] = positions;
            config["rasterEpsg"] = 32650;
            config["xml"] = true;
            config["bundle"] = false;
            config["rgb"] = true;
            Json report;
            if (bands == 5) {
                config["computeAt"] = 0;
                config["computeRaster"] = 1;
                save(path(dir, "project.json"), config);
                require(verifyShared(root.path(), dir).contains("9 个素材"), "节点读写检查失败");
                auto task = enqueueShared(root.path(), dir, false, true);
                require(!sharedNext(root.path(), "remote", nullptr), "远端抢占了单机阶段");
                require(sharedNext(root.path(), QSysInfo::machineHostName(), nullptr) &&
                            load(task)["status"] == "排队",
                        "空三阶段失败");
                require(sharedNext(root.path(), "remote", nullptr) && load(task)["status"] == "完成",
                        "地图阶段失败");
                auto records = load(task)["history"].toArray();
                report = load(path(dir, "runs/" + load(task)["batch"].toString() + "/quality.json"));
                require(records.size() == 2 &&
                            report["共享空三批次"] == records.first().toObject()["batch"],
                        "分阶段未复用空三");
                Json split = config, geo;
                Array photos;
                for (auto f : files) {
                    auto base = f.toString().chopped(4);
                    for (QString suffix : {"NIR", "B", "R", "RE", "G"})
                        photos.append(base + "_" + suffix + ".tif");
                    geo[base + "_B.tif"] = positions[f.toString()];
                }
                split["photos"] = photos;
                split["pos"] = geo;
                auto q = run({dir, split, nullptr, {}});
                auto idx = path(dir, "runs/" + q["任务标识"].toString() + "/NDVI.tif");
                require(q["已定位相机"].toInt() == 9 && q["分波段文件"].toInt() == 45 &&
                            std::abs(rasterRange(idx).second - 1. / 3) < .001,
                        "分波段分组与正射");
                photos.removeFirst();
                split["photos"] = photos;
                bool failed = false;
                try {
                    run({dir, split, nullptr, {}});
                } catch (const std::exception &e) {
                    failed = QString::fromUtf8(e.what()).contains("缺少");
                }
                require(failed, "缺波段应明确报错");
            } else
                report = run({dir, config, nullptr, {}});
            auto folder = path(dir, "runs/" + report["任务标识"].toString());
            require(report["已定位相机"].toInt() == 9 && report["正射有效像元"].toInt() > 10000 &&
                        QFileInfo::exists(path(folder, "at.xml")),
                    "航测空三或正射失败");
            if (bands == 1)
                require(QFileInfo(path(folder, "thermal-source/index.tif")).size() > 1024,
                        "缺少温度原片索引");
            auto range = rasterRange(path(folder, report["主成果"].toString()));
            if (bands == 5)
                require(std::abs(range.first - 1. / 3) < .001 && std::abs(range.second - 1. / 3) < .001,
                        "多光谱投影辐射值不守恒");
            else
                require(range.first >= 24.99 && range.second <= 30.01 && range.second > range.first,
                        "温度正射值错误");
        }
        {
            QString four = path(root.path(), "four.tif");
            auto ds = GetGDALDriverManager()->GetDriverByName("GTiff")->Create(four.toUtf8(), 128, 96, 4,
                                                                               GDT_Float32, nullptr);
            require(ds, "四波段测试文件创建");
            cv::Mat1f image(96, 128);
            cv::RNG rng(7654);
            rng.fill(image, cv::RNG::UNIFORM, .1, .4);
            for (int i = 1; i <= 4; ++i) {
                cv::Mat1f shifted = image.clone();
                if (i == 4) {
                    shifted.setTo(0);
                    image(cv::Rect(0, 0, 124, 96)).copyTo(shifted(cv::Rect(4, 0, 124, 96)));
                    shifted *= 2;
                }
                require(ds->GetRasterBand(i)->RasterIO(GF_Write, 0, 0, 128, 96, shifted.data, 128, 96,
                                                       GDT_Float32, 0, 0) == CE_None,
                        "波段写入");
            }
            GDALClose(ds);
            auto res = run(
                {root.path(),
                 Json{{"type", 2}, {"photos", Array{four}}, {"fourBands", true}, {"alignBands", true}},
                 nullptr,
                 {}});
            auto dir = path(root.path(), "runs/" + res["任务标识"].toString());
            auto log = load(path(dir, "band-alignment.json"))["channels"].toArray();
            require(log.size() == 3 && std::abs(log.last().toObject()["dx"].toDouble() - 4) < .25 &&
                        !QFileInfo::exists(path(dir, "Blue.tif")) &&
                        !QFileInfo::exists(path(dir, "RGB.tif")) &&
                        std::abs(sampleRaster(path(dir, "NDVI.tif"), {.5, .5}) - 1. / 3) < .055,
                    "四波段配准和指数");
        }
        QString tif = path(root.path(), "bands.tif");
        auto ds = GetGDALDriverManager()->GetDriverByName("GTiff")->Create(tif.toUtf8(), 16, 12, 5,
                                                                           GDT_Float32, nullptr);
        require(ds, "测试 TIFF 创建失败");
        for (int i = 1; i <= 5; ++i)
            require(ds->GetRasterBand(i)->Fill(i * .1) == CE_None, "波段写入失败");
        GDALClose(ds);
        Job bandJob{root.path(), Json{{"photos", Array{tif}}, {"type", 2}}, nullptr, {}};
        auto indexReport = run(bandJob);
        auto map = path(root.path(), "runs/" + indexReport["任务标识"].toString());
        require(std::abs(sampleRaster(path(map, "NDVI.tif"), {.1, .2}) - .25) < 1.e-5, "NDVI 无效");
        for (auto name : {"RGB", "Red", "Green", "Blue", "RedEdge", "NIR"})
            require(!preview(path(map, QString(name) + ".tif")).isNull(), "波段输出失败");
        QPolygonF boundary{{0, 0}, {1, 0}, {1, 1}, {0, 1}};
        auto means = panelMeans(tif, boundary);
        Array panels{Json{{"measured", means}, {"reflectance", Array{.1, .2, .25, .4, .75}}}};
        auto fit = calibration(panels);
        require(std::abs(fit.at(4).toArray()[0].toDouble() - 1.5) < 1.e-5, "标定板平均反射率错误");
        Job aligned = bandJob;
        Array sources;
        for (auto name : {"Blue", "Green", "Red", "RedEdge", "NIR"})
            sources.append(path(map, QString(name) + ".tif"));
        aligned.cfg["photos"] = sources;
        aligned.cfg["panels"] = panels;
        aligned.cfg["calibrate"] = true;
        auto batch = run(aligned);
        auto raster = path(root.path(), "runs/" + batch["任务标识"].toString() + "/NDVI.tif");
        require(std::abs(sampleRaster(raster, {.5, .5}) - .5) < 1.e-5, "五个单波段标定错误");
        auto geo = static_cast<GDALDataset *>(GDALOpen(raster.toUtf8(), GA_Update));
        double gt[6] = {500000, 2, 0, 3400000, 0, -2};
        OGRSpatialReference projection;
        projection.importFromEPSG(32651);
        require(geo && geo->SetGeoTransform(gt) == CE_None && geo->SetSpatialRef(&projection) == CE_None,
                "地块投影失败");
        GDALClose(geo);
        Job reproject{
            root.path(),
            Json{{"type", 3}, {"photos", Array{raster}}, {"mapEpsg", 3857}, {"rasterTile", 64}},
            nullptr,
            {}};
        QImage paired(preview(raster).size(), QImage::Format_RGB888);
        paired.fill(QColor(19, 107, 225));
        auto pairedPath = path(root.path(), "paired.png");
        require(paired.save(pairedPath), "无法写入可见光配图");
        reproject.cfg["visiblePairs"] = Json{{raster, pairedPath}};
        auto projectedStats = run(reproject);
        auto projectedFolder = path(root.path(), "runs/" + projectedStats["任务标识"].toString());
        auto convertedLayer = path(projectedFolder, "Temperature.tif");
        auto rgbPreview = preview(path(projectedFolder, "Visible.tif"));
        require(rgbPreview.size() == preview(convertedLayer).size() &&
                    rgbPreview.pixelColor(rgbPreview.width() / 2, rgbPreview.height() / 2) ==
                        QColor(19, 107, 225),
                "测温与可见光重投影错位");
        auto layerDs = static_cast<GDALDataset *>(GDALOpen(convertedLayer.toUtf8(), GA_ReadOnly));
        require(layerDs && layerDs->GetSpatialRef() &&
                    QString(layerDs->GetSpatialRef()->GetAuthorityCode(nullptr)) == "3857",
                "热图重投影失败");
        GDALClose(layerDs);
        auto px = sampleRaster(path(projectedFolder, "thermal-source/x.tif"), {.5, .5});
        auto py = sampleRaster(path(projectedFolder, "thermal-source/y.tif"), {.5, .5});
        require(px > .35 && px < .65 && py > .35 && py < .65 &&
                    std::abs(sampleRaster(convertedLayer, {.5, .5}) - sampleRaster(raster, {px, py})) <
                        1.e-5 &&
                    QFileInfo::exists(path(projectedFolder, "tiles/Temperature/Temperature_0_0.tif")),
                "测温原片索引或分幅错误");
        Json field{{"field", Array{Array{0, 0, 0}, Array{1, 0, 0}, Array{1, 1, 0}, Array{0, 1, 0}}},
                   {"doses", Array{8, 20, 4}},
                   {"low", .2},
                   {"high", .6},
                   {"width", 4}};
        auto centre = unprojectGPS({500009, 3399991, 20}, 32651);
        {
            OGRSpatialReference custom;
            custom.SetProjCS("Custom grid");
            custom.SetWellKnownGeogCS("WGS84");
            custom.SetTM(0., 123., .9996, 500009., 0.);
            char *wkt = nullptr;
            require(custom.exportToWkt(&wkt) == OGRERR_NONE, "WKT 导出");
            auto p = posFromReference({{"frame", arr({500009, 0, 16})}}, 0, QString::fromUtf8(wkt), 0);
            CPLFree(wkt);
            require(cv::norm(vec(p["frame"]) - V(123, 0, 16)) < 1.e-7, "自定义 PRJ 直接投影错误");
            bool rejected = false;
            try {
                posFromReference({}, 4326, {}, 4326);
            } catch (...) {
                rejected = true;
            }
            require(rejected, "无效垂直参考系未被拒绝");
        }
        {
            Scene local;
            local.unit = "m";
            local.epsg = 32650;
            local.origin = {102, 205, 8};
            local.points.resize(1);
            local.points.front().p = {11, 2, 3};
            Frame f;
            f.eye = {12, 3, 90};
            f.axes = M::eye();
            local.cameras.push_back(f);
            V ray = f.axes * (local.points.front().p - f.eye);
            outputFrame(local,
                        {{"outputFrame", 1}, {"localX", 500}, {"localY", 200}, {"localAngle", 90}});
            require(!local.epsg &&
                        cv::norm(local.points.front().p + local.origin - V(498, 211, 3)) < 1.e-8 &&
                        cv::norm(local.cameras[0].axes * (local.points[0].p - local.cameras[0].eye) -
                                 ray) < 1.e-8,
                    "局部坐标或相机方向错误");
            require(cv::norm(surveyPosition(local.cameras[0].eye + local.origin,
                                            local.stats["任意坐标系基准"].toObject()) -
                             V(114, 208, 98)) < 1e-8,
                    "任意坐标系下相机未还原到测量基准");
            if (QFileInfo::exists("/usr/share/proj/egm96_15.gtx")) {
                Json pos;
                for (auto k : {"a", "b", "c"})
                    pos[k] = arr({116.38, 39.90, 100});
                Job j;
                j.cfg = {{"verticalOut", 5773}, {"pos", pos}, {"photos", Array{"a", "b", "c"}}};
                outputHeights(j);
                auto v = vec(j.cfg["pos"].toObject()["a"]);
                require(std::abs(v[2] - 109.9414933) < .002 && std::abs(v[0] - 116.38) < 1.e-7,
                        "EGM96 转换错误");
                auto inverse = posFromReference(j.cfg["pos"].toObject(), 4326, {}, 5773);
                require(std::abs(vec(inverse["b"])[2] - 100) < .002, "高程往返不一致");
                Scene out;
                out.epsg = 32650;
                out.stats["输出垂直 EPSG"] = 5773;
                require(outputWkt(out).contains("EGM96"), "输出缺少垂直基准");
                out.points = las.points;
                auto wktFile = path(root.path(), "egm96.las");
                writeLas(wktFile, out, true);
                auto known = readCloud(wktFile);
                require(known.epsg == 32650 && known.stats["输出垂直 EPSG"].toInt() == 5773,
                        "LAS 复合基准丢失");
            }
        }
        auto converted = geoidCorrection({{"photo", arr(centre)}}, raster, -1);
        require(std::abs(vec(converted["photo"])[2] - (20 - sampleRaster(raster, {.3, .4}))) < 1.e-5,
                "高程网格换算错误");
        auto detail = prescription(raster, field, path(root.path(), "agri"));
        require(detail["有效面积 (m²)"].toDouble() == 768 &&
                    std::abs(detail["估算总量 (L)"].toDouble() - 1.536) < .00001 &&
                    detail["独立作业条带"].toInt() == 6,
                "处方分级或用量计算错误");
        auto connected = field;
        connected["joinPasses"] = true;
        auto together = prescription(raster, connected, path(root.path(), "linked"));
        require(together["停喷接驳段"].toInt() == 5 && together["未连接区段组"].toInt() == 1 &&
                    together["估算总量 (L)"] == detail["估算总量 (L)"],
                "停喷接驳或剂量计算错误");
        connected["marks"] = Array{Array{.5, .5, 4, 2}};
        auto apart = prescription(raster, connected, path(root.path(), "separated"));
        require(apart["未连接区段组"].toInt() > 1, "接驳横跨禁作区");
        auto alternate = connected;
        alternate["avoid"] = true;
        alternate["detour"] = true;
        alternate["northBearing"] = true;
        alternate["angle"] = 0.;
        auto detoured = prescription(raster, alternate, path(root.path(), "detour"));
        require(detoured["绕行次数"].toInt() > 0 && detoured["未连接区段组"].toInt() == 1 &&
                    detoured["北向顺时针角度"].toDouble(999) == 0 &&
                    detoured["停喷长度 (m)"].toDouble() > 0,
                "农田绕行与标定方向");
        QFile legs(path(root.path(), "detour/flight-path.csv"));
        require(legs.open(QIODevice::ReadOnly), "没有作业路径");
        legs.readLine();
        int leg = 0;
        while (!legs.atEnd()) {
            auto tokens = legs.readLine().trimmed().split(',');
            require(tokens.size() == 10 && tokens[1].toInt() == ++leg &&
                        (tokens[9] == "off" ? tokens[7].toDouble() == 0 : tokens[7].toDouble() > 0),
                    "作业路径的停喷标识或用量不正确");
        }
        require(leg == detoured["作业路径段"].toInt(), "作业路径段数");
        field["marks"] = Array{Array{.5, .5, 4, 2}};
        require(prescription(raster, field, {})["有效面积 (m²)"].toDouble() == 748, "水域扣除失败");
        field["unit"] = "kg";
        field["angle"] = 90.;
        field["avoid"] = true;
        field["height"] = 4.;
        field["marks"] = Array{Array{.5, .5, 10, 2}};
        auto rotated = prescription(raster, field, path(root.path(), "farm"));
        require(rotated["独立作业条带"].toInt() >= 8 &&
                    std::abs(rotated["估算总量 (kg)"].toDouble() - 1.496) < 1.e-5,
                "公斤用量或标记扣除错误");
        auto inspectField = [&](QString sub, const char *id, int count, bool hasZ = false) {
            auto file = path(root.path(), sub + ".gpkg");
            exportFieldPackage(path(root.path(), sub), file);
            auto src = static_cast<GDALDataset *>(
                GDALOpenEx(file.toUtf8(), GDAL_OF_VECTOR, nullptr, nullptr, nullptr));
            auto layer = src ? src->GetLayerByName(id) : nullptr;
            require(layer && layer->GetFeatureCount() == count && layer->GetSpatialRef() &&
                        layer->GetSpatialRef()->IsSame(&projection) &&
                        src->GetLayerByName("field")->GetFeatureCount() == 1,
                    "规划包数量或投影错误");
            if (hasZ) {
                auto row = layer->GetNextFeature();
                require(row && row->GetGeometryRef() && row->GetGeometryRef()->Is3D() &&
                            std::abs(row->GetGeometryRef()->toLineString()->getZ(0) - 4.83) < .001,
                        "规划包丢失三维高程");
                OGRFeature::DestroyFeature(row);
            }
            GDALClose(src);
        };
        inspectField("linked", "transfers", 5);
        inspectField("farm", "variable_strips", rotated["独立作业条带"].toInt());
        auto segments = load(path(root.path(), "farm/overlay.json"))["segments"].toArray();
        for (auto item : segments) {
            auto line = item.toArray();
            require(std::abs(line[0].toDouble() - line[2].toDouble()) < 1.e-6, "航向角未生效");
        }
        field["routes"] = false;
        field["marks"] = Array{Array{.5, .5, 4, 2}, Array{.5, .5, 7, 2}};
        auto noRoute = prescription(raster, field, path(root.path(), "apply"));
        require(noRoute["有效面积 (m²)"].toInt() == 768 && !noRoute.contains("独立作业条带") &&
                    QFileInfo::exists(path(root.path(), "apply/dose_kg_per_ha.tif")),
                "地物修正、独立应用处方失败");
        auto grove = static_cast<GDALDataset *>(GDALOpen(raster.toUtf8(), GA_Update));
        require(grove, "果树测试文件不可写");
        cv::Mat1f orch(12, 16, .12f);
        for (int y = 0; y < 12; ++y)
            for (int x = 0; x < 16; ++x)
                if (std::min(std::hypot(x - 4, y - 5), std::hypot(x - 12, y - 6)) < 2.4)
                    orch(y, x) = .83;
        require(grove->GetRasterBand(1)->RasterIO(GF_Write, 0, 0, 16, 12, orch.data, 16, 12, GDT_Float32,
                                                  0, 0) == CE_None,
                "测试树冠写入失败");
        GDALClose(grove);
        field["treeSpacing"] = 8;
        field["marks"] = Array{};
        auto trees = crowns(raster, field, false);
        require(trees.size() == 2, "自动树心识别数量错误");
        field["marks"] = Array{Array{.28, .45, 8, 2}};
        require(crowns(raster, field, true).size() == 1, "半自动树心定位错误");
        field["marks"] = trees;
        field["routes"] = true;
        field["orchard"] = 1;
        auto orchard = prescription(raster, field, path(root.path(), "grove"));
        require(orchard["有效作业树心"].toInt() == 2 &&
                    QFileInfo(path(root.path(), "grove/tree-centres.csv")).size() > 70,
                "树心导出错误");
        inspectField("grove", "trees", 2);
        field["orchard"] = 6;
        field["heightMap"] = raster;
        field["avoid"] = false;
        auto treeRoute = prescription(raster, field, path(root.path(), "grove3d"));
        require(treeRoute["三维草稿"].toBool() && treeRoute["树心连接段"].toInt() == 1 &&
                    treeRoute["果树草稿节点"].toInt() > 2,
                "果树三维草稿");
        field["marks"] = Array{Array{.15, .5, 8, 2}, Array{.85, .5, 8, 2}, Array{.5, .5, 4, 3}};
        auto cut = prescription(raster, field, path(root.path(), "grove-cut"));
        require(cut["树心连接段"].toInt() == 0 && cut["果树规划分段"].toInt() == 2,
                "树心路径应在水域断开");
        inspectField("grove3d", "orchard_parts", 1, true);
        inspectField("grove-cut", "orchard_parts", 0);
        auto varied = field;
        varied["marks"] = Array{};
        varied["orchard"] = 0;
        varied["angle"] = 0;
        auto strips = prescription(raster, varied, path(root.path(), "varied"));
        require(strips["作业分段"].toInt() == 6 && strips["独立作业条带"].toInt() > 6,
                "用量变化不应截断同一条带");
        inspectField("varied", "variable_strips", strips["独立作业条带"].toInt());
        // A tiny, georeferenced multispectral field. Keep each source separate
        // from the earlier radiometry tests so the geotransforms cannot leak.
        auto coverTest = path(root.path(), "classify");
        require(QDir().mkpath(coverTest), "识别样例目录");
        auto makeGrid = [&](QString name, cv::Mat1f values) {
            auto f = path(coverTest, name + ".tif");
            auto out = GetGDALDriverManager()->GetDriverByName("GTiff")->Create(f.toUtf8(), 16, 12, 1,
                                                                                GDT_Float32, nullptr);
            require(out && out->SetGeoTransform(gt) == CE_None &&
                        out->SetSpatialRef(&projection) == CE_None &&
                        out->GetRasterBand(1)->RasterIO(GF_Write, 0, 0, 16, 12, values.data, 16, 12,
                                                        GDT_Float32, 0, 0) == CE_None,
                    "地物测试样例写入失败");
            GDALClose(out);
            return f;
        };
        cv::Mat1f veg(12, 16, .5f), g(12, 16, .35f), heightField(12, 16, 0.f);
        veg(3, 3) = -.2f;
        g(3, 3) = -.4f;
        heightField(6, 6) = heightField(8, 8) = 3.f;
        veg(8, 8) = .1f;
        auto inputVegetation = makeGrid("NDVI", veg);
        makeGrid("GNDVI", g);
        varied["aboveGround"] = makeGrid("height", heightField);
        varied["detectCover"] = true;
        varied["routes"] = false;
        auto masks = prescription(inputVegetation, varied, path(coverTest, "out"));
        require(masks["水面面积 (m²)"].toInt() == 4 && masks["障碍面积 (m²)"].toInt() == 4 &&
                    masks["树冠面积 (m²)"].toInt() == 4 && masks["有效面积 (m²)"].toInt() == 760 &&
                    coverPreview(path(coverTest, "out")).pixel(3, 3) == 0xff237feb,
                "水面、树冠和障碍掩膜错误");
        varied["marks"] = Array{Array{.2, 3. / 11, 7, 1}};
        require(prescription(inputVegetation, varied, {})["有效面积 (m²)"].toInt() == 764,
                "农田修正未覆盖水面");
        varied["marks"] = Array{Array{.2, 3. / 11, 7, 1}, Array{.2, 3. / 11, 11, 1}};
        require(prescription(inputVegetation, varied, {})["有效面积 (m²)"].toInt() == 760,
                "清除修正未恢复识别结果");
        bandJob.cfg["type"] = 3;
        bool rejectedRGB = false;
        try {
            checkThermal(tif);
        } catch (const std::exception &) {
            rejectedRGB = true;
        }
        require(rejectedRGB, "不应把多波段 TIFF 直接用作测温数据");
        // The exported single band retains the fixture value of 0.1.
        bandJob.cfg["photos"] = Array{path(map, "Blue.tif")};
        bandJob.cfg["gain"] = 10;
        bandJob.cfg["bias"] = 23;
        auto temp = run(bandJob);
        require(std::abs(sampleRaster(path(root.path(),
                                           "runs/" + temp["任务标识"].toString() + "/Temperature.tif"),
                                      {.3, .6}) -
                         24) < 1.e-5,
                "温度换算");
        auto heat = path(root.path(), "runs/" + temp["任务标识"].toString() + "/Temperature.tif");
        auto node = sharedNode();
        require(node.contains("gpuFree") && node["logical"].toInt() != 0 &&
                    node.contains("memoryAvailable") && node.contains("load1"),
                "设备状态缺项");
        auto shared = path(root.path(), "node_test");
        require(QDir().mkpath(shared), "共享队列测试目录");
        save(path(shared, "project.json"), bandJob.cfg);
        auto routing = computationPlan(
            Json{{"computeGs", 1}, {"computeDom", 1}, {"dom", true}, {"pc", true}, {"gs", true}}, false);
        require(routing.size() == 3 && routing.first().toObject()["at"].toBool() &&
                    routing.last().toObject()["modules"].toArray().size() == 2,
                "高斯与二维调度错误");
        auto ticket = enqueueShared(root.path(), shared, false);
        auto task = load(ticket);
        task["status"] = "进行中";
        task["attempt"] = 1;
        save(ticket, task);
        require(sharedNext(root.path(), "test-node", nullptr), "任务未重新领取");
        auto receipt = load(ticket);
        qInfo() << receipt;
        require(receipt["status"] == "完成" && receipt["attempt"].toInt() == 2 &&
                    !sharedNext(root.path(), "second-node", nullptr),
                "共享任务重复处理或未完成");
        // Make the first node see a broken raster, then restore the file
        // without changing the request so a live peer can finish it.
        auto peer = sharedNode();
        peer["host"] = "standby";
        auto queue = QFileInfo(ticket).absolutePath();
        save(path(queue, "standby.node.json"), peer);
        auto fault = path(shared, "input.tif");
        auto recover = bandJob.cfg;
        recover["photos"] = Array{fault};
        save(path(shared, "project.json"), recover);
        QFile empty(fault);
        require(empty.open(QFile::WriteOnly), "测试栅格创建失败");
        empty.close();
        auto failover = enqueueShared(root.path(), shared, false);
        require(sharedNext(root.path(), "test-node", nullptr) && load(failover)["status"] == "排队" &&
                    load(failover)["failures"].toArray().size() == 1 &&
                    !sharedNext(root.path(), "test-node", nullptr),
                "失败节点不应重复抢占任务");
        require(QFile::remove(fault) && QFile::copy(heat, fault), "恢复临时测试影像失败");
        require(sharedNext(root.path(), "standby", nullptr) && load(failover)["status"] == "完成" &&
                    load(failover)["attempt"].toInt() == 2,
                "在线节点没有接续失败任务");
        auto line = rasterMeasure(heat, {{0, 0, 0}, {1, 0, 0}}, 2, true, false);
        auto area = rasterMeasure(heat, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, 3, false, false);
        require(line["length"].toInt() == 15 && std::abs(line["mean"].toDouble() - 75.2) < 1e-4 &&
                    area["validPixels"].toInt() == 192 && area["area"].toInt() == 165,
                "线面测温或温标错误");
        auto corrected = rasterMeasure(heat, {{.1, .5, 0}}, 1, false, false, 0,
                                       {{"material", "test"}, {"emissivity", .8}, {"reflectedC", 20.}});
        require(corrected["mean"].toDouble() > 24.9 && corrected["mean"].toDouble() < 25.1,
                "灰体亮温换算失败");
        Json weather{{"distanceM", 100.},
                     {"humidityPct", 50.},
                     {"airC", 10.},
                     {"dryPerKm", .2},
                     {"wetPerKm", .8}};
        auto air = rasterMeasure(heat, {{.1, .5, 0}}, 1, false, false, 0, weather);
        require(std::abs(air["transmittance"].toDouble() - std::exp(-.05)) < 1.e-8 &&
                    air["mean"].toDouble() > 24. && !preview(heat, 1, NAN, NAN, weather).isNull(),
                "测温大气修正与显示");
        weather["distanceM"] = 0;
        require(
            std::abs(rasterMeasure(heat, {{.1, .5, 0}}, 1, false, false, 0, weather)["mean"].toDouble() -
                     24) < 1.e-4,
            "禁用测距");
        auto book = path(root.path(), "measurement.xlsx");
        measurementWorkbook(book, Array{Json{{"name", "测温记录"}, {"raster", corrected}}});
        auto spreadsheet = static_cast<GDALDataset *>(
            GDALOpenEx(book.toUtf8(), GDAL_OF_VECTOR, nullptr, nullptr, nullptr));
        require(spreadsheet && spreadsheet->GetLayerCount() == 1, "温度工作簿未能读回");
        GDALClose(spreadsheet);
        auto projected = rasterMeasure(path(folder, "DSM.tif"), {{.4, .4, 0}, {.6, .4, 0}, {.6, .6, 0}},
                                       3, false, false);
        require(projected["unit"] == "m" && projected["area"].toDouble() > 1 &&
                    projected["epsg"].toInt() == las.epsg,
                "栅格投影量算失败");
        std::atomic_bool stop = true;
        j.stop = &stop;
        bool failed = false;
        try {
            run(j);
        } catch (...) {
            failed = true;
        }
        require(failed, "取消失败");
        return 0;
    } catch (std::exception &e) {
        qCritical() << e.what();
        return 1;
    }
}
