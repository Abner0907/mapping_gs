#include "accuracy.h"
#include "ui.h"
#include <cstdio>
#include <cstring>
#include "lidar.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

// Warm render latency includes GPU sorting, compositing, transfer and RGB conversion.
// Compare against area-resampled originals, independent of the training pyramid.
static void benchmark(const QString &folder, int edge, int samples, const QString &images,
                      bool timingOnly = false) {
    if (!images.isEmpty())
        mg::require(!QFileInfo::exists(images) && QDir().mkpath(images), "请指定新的对照图目录");
    auto scene = mg::readCloud(mg::path(folder, mg::modelName(folder)));
    mg::restore(scene, mg::load(mg::path(folder, "scene.json")));
    mg::require(samples > 0 && !scene.cameras.empty(), "需要已定位相机");
    samples = std::min(samples, int(scene.cameras.size()));
    mg::Compute renderer(scene, 0);
    auto render = [&](int i) {
        return renderer.perspective(scene, i * scene.cameras.size() / samples, edge);
    };
    std::vector<double> times;
    std::vector<QImage> views;
    for (int i = 0; i < samples; ++i)
        views.push_back(render(i));
    for (int k = 0; k < 5; ++k) {
        for (int i = 0; i < samples; ++i) {
            QElapsedTimer t;
            t.start();
            auto frame = render(i);
            times.push_back(t.nsecsElapsed() / 1.e6);
        }
    }
    std::sort(times.begin(), times.end());
    if (timingOnly) {
        qInfo().noquote() << QJsonDocument(mg::Json{{"backend", renderer.label},
                                                    {"edge", edge},
                                                    {"frames", int(times.size())},
                                                    {"p50_ms", times[times.size() / 2]},
                                                    {"p95_ms", times[times.size() * 95 / 100]}})
                                 .toJson(QJsonDocument::Compact);
        return;
    }
    mg::Array scores;
    double mse = 0, outer = 0, missing = 0;
    for (int i = 0; i < samples; ++i) {
        auto &ref = scene.cameras[i * scene.cameras.size() / samples];
        auto original = mg::photoBgr(ref.file, 0);
        mg::require(!original.empty(), "无法读取原片 " + ref.file);
        auto v = views[i].convertToFormat(QImage::Format_RGB888);
        cv::Mat rgb(v.height(), v.width(), CV_8UC3, v.bits(), v.bytesPerLine()), target;
        cv::resize(ref.rectify(original), target, rgb.size(), 0, 0, cv::INTER_AREA);
        cv::cvtColor(target, target, cv::COLOR_BGR2RGB);
        if (!images.isEmpty()) {
            QString suffix = QString::number(i * scene.cameras.size() / samples + 1) + ".png";
            QImage originalView(target.data, target.cols, target.rows, target.step,
                                QImage::Format_RGB888);
            mg::require(v.save(mg::path(images, "render-" + suffix)) &&
                            originalView.save(mg::path(images, "source-" + suffix)),
                        "无法保存逐机位对照图");
        }
        auto error = cv::norm(rgb, target, cv::NORM_L2SQR) / (rgb.total() * 3.);
        mse += error;
        double ring = 0, empty = 0;
        size_t count = 0;
        for (int y = 0; y < rgb.rows; ++y) {
            auto pred = rgb.ptr<cv::Vec3b>(y), gt = target.ptr<cv::Vec3b>(y);
            for (int x = 0; x < rgb.cols; ++x) {
                if (x >= rgb.cols / 8 && x < rgb.cols - rgb.cols / 8 && y >= rgb.rows / 8 &&
                    y < rgb.rows - rgb.rows / 8)
                    continue;
                for (int a = 0; a < 3; ++a) {
                    int d = int(pred[x][a]) - gt[x][a];
                    ring += d * d;
                }
                if (pred[x] == cv::Vec3b(18, 19, 20))
                    ++empty;
                ++count;
            }
        }
        mg::require(count > 0, "测量边缘需要更大的渲染尺寸");
        ring /= (3. * count);
        empty /= count;
        outer += ring;
        missing += empty;
        scores.append(mg::Json{{"photo", QFileInfo(ref.file).fileName()},
                               {"psnr", cv::PSNR(rgb, target)},
                               {"outer_psnr_db", 10 * std::log10(65025. / std::max(1.e-12, ring))},
                               {"outer_bg_percent", 100. * empty}});
    }
    mg::Json result{{"backend", renderer.label},
                    {"edge", edge},
                    {"frames", int(times.size())},
                    {"p50_ms", times[times.size() / 2]},
                    {"p95_ms", times[times.size() * 95 / 100]},
                    {"psnr_db", 10 * std::log10(255. * 255. * samples / std::max(1.e-12, mse))},
                    {"outer_psnr_db", 10 * std::log10(65025. * samples / std::max(1.e-12, outer))},
                    {"outer_bg_percent", 100. * missing / samples},
                    {"training_views", scores}};
    qInfo().noquote() << QJsonDocument(result).toJson(QJsonDocument::Compact);
}
static void benchmarkTransmission(const QString &folder, int edge) {
    mg::require(edge >= 64 && edge <= 4096, "长边范围 64 到 4096");
    auto scene = mg::readCloud(mg::path(folder, mg::modelName(folder)));
    mg::restore(scene, mg::load(mg::path(folder, "scene.json")));
    mg::require(!scene.cameras.empty(), "批次缺少相机");
    mg::Compute renderer(scene, 0);
    mg::require(renderer.gpu(), "此对比需要 CUDA");
    std::vector<double> direct, dual;
    quint64 pixels = 0, changed = 0;
    for (auto camera : scene.cameras) {
        auto f = camera.scaled(double(edge) / std::max(camera.w, camera.h));
        for (int pass = 0; pass <= 2; ++pass) {
            QElapsedTimer timer;
            cv::Mat1b mask, original;
            auto single = [&] {
                timer.start();
                mask = renderer.transmission(scene, f);
                if (pass)
                    direct.push_back(timer.nsecsElapsed() / 1.e6);
            };
            auto paired = [&] {
                timer.start();
                auto black = renderer.display(scene, f, {0, 0, 0}).convertToFormat(QImage::Format_RGB32);
                auto white = renderer.display(scene, f, {1, 1, 1}).convertToFormat(QImage::Format_RGB32);
                original.create(f.h, f.w);
                for (int y = 0; y < f.h; ++y) {
                    auto a = reinterpret_cast<const QRgb *>(black.constScanLine(y));
                    auto b = reinterpret_cast<const QRgb *>(white.constScanLine(y));
                    for (int x = 0; x < f.w; ++x)
                        original(y, x) = qGreen(b[x]) - qGreen(a[x]);
                }
                if (pass)
                    dual.push_back(timer.nsecsElapsed() / 1.e6);
            };
            if (pass == 1) {
                paired();
                single();
            } else {
                single();
                paired();
            }
            if (pass) {
                pixels += mask.total();
                changed += cv::countNonZero(mask != original);
            }
            mg::require(renderer.gpu(), "比较期间 CUDA 不可用");
        }
    }
    auto median = [](std::vector<double> &times) {
        std::sort(times.begin(), times.end());
        return .5 * (times[(times.size() - 1) / 2] + times[times.size() / 2]);
    };
    mg::Json report{{"backend", renderer.label},       {"width", edge},
                    {"frames", qint64(direct.size())}, {"pixels", qint64(pixels)},
                    {"changed", qint64(changed)},      {"single_p50_ms", median(direct)},
                    {"dual_p50_ms", median(dual)}};
    qInfo().noquote() << QJsonDocument(report).toJson(QJsonDocument::Compact);
    mg::require(!changed, "透射率逐像素比较失败");
}
int main(int argc, char **argv) {
    if (argc == 2 && std::strcmp(argv[1], "--version") == 0) {
        std::puts("Mapping GS " MAPPING_VERSION);
        return 0;
    }
    QApplication app(argc, argv);
    app.setApplicationVersion(QStringLiteral(MAPPING_VERSION));
#ifdef Q_OS_WIN
    // Relocatable packages carry the GDAL and projection databases next to the executable.
    const auto share = QCoreApplication::applicationDirPath() + "/share/";
    if (QFileInfo::exists(share + "proj/proj.db")) {
        qputenv("PROJ_DATA", (share + "proj").toUtf8());
        qputenv("PROJ_LIB", (share + "proj").toUtf8());
    }
    if (QFileInfo(share + "gdal").isDir())
        qputenv("GDAL_DATA", (share + "gdal").toUtf8());
#endif
    app.setOrganizationName("MappingGS");
    app.setApplicationName("MappingGS");
    app.setStyle("Fusion");
    static const unsigned char iconBytes[] = {
#include "icon.inc"
    };
    QPixmap icon;
    if (!icon.loadFromData(iconBytes, sizeof(iconBytes), "PNG"))
        return 2;
    app.setWindowIcon(QIcon(icon));
    auto args = app.arguments();
    app.setProperty("uiLanguage", QSettings().value("uiLanguage", 0).toInt());
    QTranslator qt;
    int language = app.property("uiLanguage").toInt();
    const QStringList locales = {"zh_CN", "en", "fr", "ja", "es", "ko", "de", "pt_BR", "it"};
    if (language >= 0 && language < locales.size() && language != 1 &&
        qt.load("qtbase_" + locales[language], QLibraryInfo::path(QLibraryInfo::TranslationsPath)))
        app.installTranslator(&qt);
    if (args.value(1) == "--check-languages") {
        QTemporaryDir scratch;
        if (!scratch.isValid())
            return 2;
        app.setProperty("isolated", true);
        if (mg::regionalMap(0, QLocale("zh_CN")) != 5 || mg::regionalMap(0, QLocale("de_DE")) != 9 ||
            mg::regionalMap(2, QLocale("zh_CN")) != 9 || mg::regionalMap(1, QLocale("en_US")) != 5)
            return 5;
        QSet<QString> labels;
        for (int i = 0; i < mg::uiLanguages().size(); ++i) {
            app.setProperty("uiLanguage", i);
            mg::Window w(scratch.path());
            bool found = false;
            for (auto b : w.findChildren<QPushButton *>())
                if (b->text() == "＋  " + mg::uiText("新建项目"))
                    found = true;
            if (!found)
                return 3;
            for (auto key : {"快速联合调色",
                             "地图",
                             "编辑点云",
                             "用户中心",
                             "导出 KML 文件",
                             "编辑三维网格模型",
                             "使用 ZIP 诊断包",
                             "激光雷达自标定",
                             "从组合 POS 和回波自标定",
                             "仅看未读",
                             "附上选中记录的原文件",
                             "航带边缘优化与孤立点过滤",
                             "点云保留 (%)",
                             "每 30 秒刷新接收方状态",
                             "地图地区",
                             "刷新官方公告",
                             "激光观测解算",
                             "组合 POS 解算",
                             "自适应高斯细分",
                             "另存至遥控器或 SD 卡",
                             "提交报告",
                             "点云控制与检查",
                             "设备管理"})
                if (i && (mg::uiText(key).isEmpty() || mg::uiText(key) == key))
                    return 6;
            bool localized = false;
            for (auto b : w.findChildren<QCheckBox *>())
                if (b->text() == mg::uiText("自适应高斯细分"))
                    localized = true;
            if (!localized)
                return 7;
            labels.insert(mg::uiText("新建项目"));
        }
        return labels.size() == 9 ? 0 : 4;
    }
    try {
        if (args.value(1) == "--check-notices") {
            QFile file(args.value(2));
            mg::require(file.open(QFile::ReadOnly) && file.size() <= 4194304, "公告页不可读");
            QVariantMap articles;
            auto items = mg::publicNotices(file.readAll(), &articles);
            if (args.contains("--links"))
                for (auto &item : items)
                    if (articles.contains(item))
                        item += "  https://www.dji.com/cn/mobile/media-center/announcements/" +
                                articles.value(item).toString();
            qInfo().noquote() << items.join("\n");
            return items.isEmpty() ? 1 : 0;
        }
        if (args.value(1) == "--queue-project") {
            mg::require(args.size() == 4, "用法 --queue-project 共享根目录 项目目录");
            qInfo().noquote() << mg::enqueueShared(args[2], args[3], false);
            return 0;
        }
        if (args.value(1) == "--worker-once") {
            mg::require(args.size() == 3, "用法 --worker-once 共享根目录");
            return mg::sharedNext(args[2], QSysInfo::machineHostName(), nullptr) ? 0 : 3;
        }
        if (args.value(1) == "--check-ppk") {
            mg::require(args.size() == 4, "用法 --check-ppk 项目目录 新的输出目录");
            auto cfg = mg::load(mg::path(args[2], "project.json"));
            cfg["ppk"] = 2;
            mg::require(!QFileInfo::exists(args[3]) && QDir().mkpath(args[3]), "请选择新的目录");
            mg::Job job{args[2], cfg, nullptr, {}};
            auto report = mg::processGnss(job, args[3]);
            mg::require(report["MRK 匹配照片"].toInt() > 0, "没有参与检查的照片");
            mg::save(mg::path(args[3], "report.json"), report);
            qInfo().noquote() << QJsonDocument(report).toJson(QJsonDocument::Compact);
            return 0;
        }
        if (args.value(1) == "--inspect-media") {
            mg::require(args.size() >= 3, "用法 --inspect-media 原片…");
            mg::Array checks;
            for (const auto &name : args.mid(2)) {
                auto img = mg::photoBgr(name, 1280);
                auto ex = mg::cameraExif(name);
                ex["file"] = QFileInfo(name).fileName();
                ex["decodedWidth"] = img.cols;
                ex["decodedHeight"] = img.rows;
                if (auto llh = mg::gps(name))
                    ex["llh"] = mg::arr(*llh);
                checks.append(ex);
            }
            qInfo().noquote() << QJsonDocument(checks).toJson(QJsonDocument::Compact);
            return 0;
        }
        if (args.value(1) == "--export-editor") {
            mg::require(args.size() == 4 || (args.size() == 5 && args[4] == "--images"),
                        "用法 --export-editor 网格批次目录 目标目录 [--images]");
            qInfo().noquote() << mg::exportEditing(mg::editingDirectory(args[2]), args[3],
                                                   args.size() == 5);
            return 0;
        }
        if (args.value(1) == "--prepare-editor") {
            mg::require(args.size() == 3, "用法 --prepare-editor 网格批次目录");
            mg::Job job;
            job.dir = QDir(args[2]).absoluteFilePath("../..");
            job.cfg = mg::load(mg::path(job.dir, "project.json"));
            qInfo().noquote() << mg::prepareEditor(args[2], job);
            return 0;
        }
        if (args.value(1) == "--import-package") {
            mg::require(args.size() == 4 && QFileInfo(args[3]).isDir(),
                        "用法 --import-package 任务.zip 本地项目库");
            qInfo().noquote() << mg::unpack(args[2], QFileInfo(args[3]).absoluteFilePath());
            return 0;
        }
        if (args.value(1) == "--calibrate-track") {
            mg::require(args.size() == 5 && !QFileInfo::exists(args[4]),
                        "用法 --calibrate-track 姿态.csv 回波或同名点.csv 新标定.json");
            mg::save(args[4], mg::calibrateTrack(args[2], args[3]));
            return 0;
        }
        if (args.value(1) == "--boresight") {
            mg::require(args.size() == 4 && !QFileInfo::exists(args[3]),
                        "用法 --boresight 观测.csv 新标定.json");
            mg::save(args[3], mg::boresight(args[2]));
            return 0;
        }
        if (args.value(1) == "--laser-returns") {
            mg::require((args.size() == 5 || args.size() == 6) &&
                            args[4].endsWith(".las", Qt::CaseInsensitive) && !QFileInfo::exists(args[4]),
                        "用法 --laser-returns 组合姿态.csv 激光点.csv 新成果.las [标定.json]");
            auto cal = args.size() == 6 ? mg::load(args[5]) : mg::Json{};
            mg::require(args.size() != 6 || !cal.empty(), "标定文件不可用");
            auto model = mg::projectReturns(args[2], args[3], cal);
            mg::writeLas(args[4], model, true);
            qInfo().noquote() << QJsonDocument(model.stats).toJson(QJsonDocument::Compact);
            return 0;
        }
        if (args.value(1) == "--sync-attitude") {
            mg::require(args.size() == 5 && !QFileInfo::exists(args[4]),
                        "用法 --sync-attitude 轨迹.csv 姿态.csv 新组合.csv");
            int code = 0;
            auto poses = mg::synchronizeTrack(args[2], args[3], 0, 1.e11, {}, code, args[4]);
            qInfo().noquote() << QJsonDocument(mg::Json{{"rows", poses.size()}, {"epsg", code}})
                                     .toJson(QJsonDocument::Compact);
            return 0;
        }
        if (args.value(1) == "--trajectory") {
            mg::require(args.size() == 4 || args.size() == 5,
                        "用法 --trajectory 观测目录 新轨迹目录 [参数.json]");
            auto station = args.size() == 5 ? mg::load(args[4]) : mg::Json{};
            mg::require(args.size() == 4 || !station.empty(), "POS 参数无效");
            qInfo().noquote() << QJsonDocument(mg::solveTrajectory(args[2], args[3], nullptr, station))
                                     .toJson(QJsonDocument::Compact);
            return 0;
        }
        if (args.value(1) == "--check-project") {
            mg::require(args.size() == 3 || args.size() == 5,
                        "用法 --check-project 已重建的项目目录 [机位序号 新截图.png]");
            app.setProperty("isolated", true);
            QTemporaryDir scratch;
            mg::require(scratch.isValid(), "无法创建临时目录");
            mg::Window win(scratch.path());
            win.show();
            auto root = QFileInfo(args.at(2)).absoluteFilePath();
            win.open(root);
            app.processEvents();
            auto id = mg::load(mg::path(root, "latest.json"))["id"].toString();
            auto dir = mg::path(root, "runs/" + id);
            auto stats = mg::load(mg::path(dir, "quality.json"));
            mg::require(!id.isEmpty() && !stats.isEmpty(), "未找到最近完成的批次");
            mg::View *canvas = nullptr;
            for (auto *child : win.findChildren<QWidget *>())
                if (auto *v = dynamic_cast<mg::View *>(child))
                    canvas = v;
            mg::require(canvas && canvas->layer == stats["主成果"].toString() &&
                            !canvas->layer.isEmpty(),
                        "打开后显示的图层与主成果不一致");
            qInfo() << id << canvas->layer << canvas->scene.points.size();
            if (canvas->scene.splat)
                mg::require(qint64(canvas->scene.points.size()) == stats["成果点数"].toInteger(),
                            "高斯回读点数不符");
            if (args.size() == 5) {
                int index = args[3].toInt() - 1;
                mg::require(canvas->scene.splat && index >= 0 &&
                                index < int(canvas->scene.cameras.size()) && args[4].endsWith(".png") &&
                                !QFileInfo::exists(args[4]),
                            "需要有效高斯、机位和新的 PNG 路径");
                bool ok = false;
                for (auto *open : win.findChildren<QPushButton *>())
                    if (open->text() == mg::uiText("航片视角")) {
                        QTimer::singleShot(0, &win, [&] {
                            auto dlg = qobject_cast<QDialog *>(QApplication::activeModalWidget());
                            if (!dlg)
                                return;
                            auto filter = dlg->findChild<QComboBox *>("cameraFilter");
                            auto camera = dlg->findChild<QComboBox *>("cameraChoice");
                            auto slider = dlg->findChild<QSlider *>("comparisonPosition");
                            if (filter && camera && slider) {
                                if (filter->findData(1) >= 0)
                                    filter->setCurrentIndex(filter->findData(1));
                                if (camera->findData(index) < 0)
                                    filter->setCurrentIndex(0);
                                int row = camera->findData(index);
                                if (row >= 0) {
                                    camera->setCurrentIndex(row);
                                    for (auto c : dlg->findChildren<QCheckBox *>())
                                        if (c->text() == mg::uiText("对比原片"))
                                            c->setChecked(true);
                                    slider->setValue(45);
                                    for (auto b : dlg->findChildren<QPushButton *>())
                                        if (b->text() == mg::uiText("原尺寸"))
                                            b->click();
                                    dlg->layout()->activate();
                                    qInfo() << filter->currentText() << camera->count()
                                            << camera->currentText();
                                    ok = !slider->isHidden() && camera->currentData().toInt() == index &&
                                         dlg->grab().save(args[4]);
                                }
                            }
                            dlg->accept();
                        });
                        open->click();
                        break;
                    }
                mg::require(ok, "筛选与对照窗口检查失败");
            }
            for (auto file : {"sparse.ply", "3dgs/3dgs_dom_tif/DOM.tif", "DOM.tif", "DSM.tif"}) {
                if (!QFileInfo::exists(mg::path(dir, file)))
                    continue;
                canvas->display(dir, file);
                app.processEvents();
                qInfo() << file << "OK";
            }
            return 0;
        }
        if (args.value(1) == "--check-folder") {
            mg::require(args.size() == 4 && QFileInfo(args[2]).isDir() && !QFileInfo::exists(args[3]),
                        "用法 --check-folder 原片目录 新的测试项目库");
            app.setProperty("isolated", true);
            mg::Window win(QFileInfo(args[3]).absoluteFilePath());
            win.show();
            win.verifyFolder(QFileInfo(args[2]).absoluteFilePath());
            return 0;
        }
#ifdef MAPPING_GCP_TESTS
        if (args.value(1) == "--check-gcp") {
            app.setProperty("isolated", true);
            mg::checkGround(args.value(2), args.value(3));
            return 0;
        }
#endif
        if (args.contains("--smoke")) {
            auto gga =
                mg::aircraftGga("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47");
            mg::require(gga && std::abs(gga->x() - 11.51666667) < 1.e-6 &&
                            std::abs(gga->y() - 48.1173) < 1.e-6 &&
                            !mg::aircraftGga(
                                "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48") &&
                            !mg::aircraftGga(
                                "$GPGGA,123519,4807.038,N,01131.000,E,0,08,0.9,545.4,M,46.9,M,,*46"),
                        "定位报文校验失败");
            app.setProperty("isolated", true);
            QTemporaryDir temp;
            mg::require(temp.isValid(), "临时目录失败");
            mg::Window win(temp.path());
            win.show();
            win.test(args.value(2));
            return 0;
        }
        QString workspace =
            QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) + "/MappingGS";
        if (args.value(1) == "--benchmark-transmission") {
            mg::require(args.size() == 3 || args.size() == 4,
                        "用法 --benchmark-transmission 批次目录 [长边]");
            benchmarkTransmission(args[2], args.value(3, "1280").toInt());
            return 0;
        }
        if (args.value(1) == "--benchmark" || args.value(1) == "--benchmark-render") {
            mg::require(args.size() >= 3, "用法 --benchmark 批次目录 [长边] [相机数] [新对照图目录]");
            benchmark(args[2], args.value(3, "1280").toInt(), args.value(4, "9").toInt(), args.value(5),
                      args.value(1) == "--benchmark-render");
            return 0;
        }
        if (args.value(1) == "--render" || args.value(1) == "--render-estimated" ||
            args.value(1) == "--coverage" || args.value(1) == "--render-clean") {
            mg::require(args.size() >= 5,
                        "用法 --render、--render-estimated、--render-clean 或 --coverage 批次目录 "
                        "相机序号(从1开始) 图片.png [长边]");
            QString folder = args[2];
            auto s = mg::readCloud(mg::path(folder, mg::modelName(folder)));
            mg::restore(s, mg::load(mg::path(folder, "scene.json")));
            if (args[1] == "--render-estimated")
                mg::appendEdges(s, folder);
            if (args[1] == "--render-clean") {
                double distance =
                    mg::load(mg::path(folder, "quality.json"))["高斯支撑距离"].toDouble() * .55;
                auto count = mg::isolatePreview(s, distance);
                QTextStream(stdout) << QJsonDocument(mg::Json{{"distance", distance},
                                                              {"hidden", qint64(count)},
                                                              {"visible", qint64(s.points.size())}})
                                           .toJson(QJsonDocument::Compact)
                                    << Qt::endl;
            }
            mg::Compute engine(s, 0);
            mg::require(!QFileInfo::exists(args[4]), "输出已存在，请改名");
            auto image = engine.perspective(s, args[3].toInt() - 1, args.value(5, "1280").toInt());
            if (args[1] == "--coverage") {
                auto stats = mg::coverage(s, args[3].toInt() - 1, image);
                QTextStream(stdout) << QJsonDocument(stats).toJson(QJsonDocument::Compact) << Qt::endl;
            }
            mg::require(image.save(args[4]), "图片写入失败");
            qInfo() << engine.label << image.size();
            return 0;
        }
        if (args.value(1) == "--reconstruct") {
            mg::require(
                args.size() >= 3,
                "用法 --reconstruct 项目目录 [--at-only] [--cpu|--cuda] [--quality 0|1|2] [--steps N]");
            auto dir = QFileInfo(args.at(2)).absoluteFilePath();
            auto cfg = mg::load(mg::path(dir, "project.json"));
            mg::require(!cfg.isEmpty(), "未找到项目清单");
            cfg["atOnly"] = false;
            for (int i = 3; i < args.size(); ++i) {
                auto flag = args[i];
                bool ok = false;
                if (flag == "--at-only")
                    cfg["atOnly"] = true;
                else if (flag == "--cuda")
                    cfg["backend"] = 2;
                else if (flag == "--ppk-report")
                    cfg["ppk"] = 2;
                else if (flag == "--cpu")
                    cfg["backend"] = 1;
                else if (flag == "--quality" || flag == "--steps") {
                    int v = args.value(++i).toInt(&ok);
                    mg::require(ok && v >= 0 && v <= (flag == "--quality" ? 2 : 20000),
                                "参数错误 " + flag);
                    cfg[flag.mid(2)] = v;
                } else
                    mg::require(false, "未知参数 " + flag);
            }
            QDir().mkpath(mg::path(dir, "logs"));
            QFile log(mg::path(dir, "logs/cli-" +
                                        QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz") +
                                        ".log"));
            log.open(QFile::WriteOnly | QFile::NewOnly);
            auto report = [&](int p, QString msg) {
                qInfo().noquote() << p << msg;
                if (log.isOpen()) {
                    log.write(QString("%1  %2  %3\n").arg(mg::stamp()).arg(p).arg(msg).toUtf8());
                    log.flush();
                }
            };
            mg::Json stats;
            try {
                stats = mg::run({dir, cfg, nullptr, report});
            } catch (const std::exception &e) {
                report(-1, QString::fromUtf8(e.what()));
                throw;
            }
            qInfo().noquote() << QJsonDocument(stats).toJson(QJsonDocument::Compact);
            return 0;
        }
        if (args.value(1) == "--quality-report") {
            mg::require(args.size() == 4 || args.size() == 6,
                        "用法 --quality-report 批次目录 新报告.pdf [平面RMSE限值m 高程RMSE限值m]");
            const auto folder = QFileInfo(args[2]).absoluteFilePath();
            const auto dest = QFileInfo(args[3]).absoluteFilePath();
            mg::require(QFileInfo(folder).isDir() && dest.endsWith(".pdf", Qt::CaseInsensitive) &&
                            !QFileInfo::exists(dest),
                        "需要已有批次目录和新的 PDF 路径");
            auto stats = mg::load(mg::path(folder, "quality.json"));
            mg::require(!stats.empty(), "批次目录中缺少 quality.json");
            mg::AccuracyLimits limits;
            if (args.size() == 6) {
                bool h = false, z = false;
                limits.horizontal = args[4].toDouble(&h);
                limits.vertical = args[5].toDouble(&z);
                mg::require(h && z && std::isfinite(limits.horizontal + limits.vertical) &&
                                limits.horizontal >= 0 && limits.vertical >= 0,
                            "限值应为非负米数，0 表示不比较");
            }
            const auto data = mg::accuracyData(folder, stats);
            mg::accuracyPdf(dest, stats, data, limits);
            qInfo().noquote() << mg::assessment(data, limits) << dest;
            return 0;
        }
        if (args.contains("--sample")) {
            auto project = mg::sampleProject(args.value(2, workspace));
            auto config = mg::load(mg::path(project, "project.json"));
            qInfo().noquote() << project;
            qInfo() << mg::run({project, config, nullptr, {}});
            return 0;
        }
        mg::Window window(workspace);
        window.show();
        if (args.size() > 1) {
            QFileInfo file(args[1]);
            if (file.isDir() || file.fileName() == "project.json")
                window.open(file.isDir() ? file.absoluteFilePath() : file.absolutePath());
            else if (file.suffix().compare("zip", Qt::CaseInsensitive) == 0)
                window.open(mg::unpack(args[1], workspace));
        }
        return app.exec();
    } catch (std::exception &e) {
        qCritical() << e.what();
        return 1;
    }
}
