#include "core.h"
#include <ogr_spatialref.h>
#include <QCoreApplication>
#include <QSet>
#include <QProcess>
#include <QSaveFile>
#include <QTextStream>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QElapsedTimer>
#include <QRegularExpression>
namespace mg {
namespace {
struct Trigger {
    double t;
    QString file;
    V llh, offset;
    int code;
};
struct Fix {
    double t;
    V llh;
    int quality, ns;
};
QString cli(QString name) {
    for (auto p : {"rtk/", "../bin/rtk/"}) {
        auto exe = path(QCoreApplication::applicationDirPath(), p + name);
        if (QFileInfo(exe).isExecutable())
            return exe;
    }
    auto file = QStandardPaths::findExecutable(name);
    require(!file.isEmpty(), "找不到 RTKLIB 工具 " + name);
    return file;
}
void execute(const Job &j, QString cwd, QString command, QStringList args) {
    QProcess process;
    process.setWorkingDirectory(cwd);
    process.setProcessChannelMode(QProcess::MergedChannels);
    process.start(cli(command), args);
    require(process.waitForStarted(), "启动 RTKLIB 失败 " + command);
    QByteArray log;
    QElapsedTimer timer;
    timer.start();
    while (!process.waitForFinished(200)) {
        log = (log + process.readAll()).right(2048);
        if ((j.stop && j.stop->load()) || timer.elapsed() > 900000) {
            process.kill();
            process.waitForFinished();
            throw std::runtime_error(j.stop && j.stop->load() ? "已停止" : "PPK 解算超时");
        }
    }
    log += process.readAll();
    require(process.exitStatus() == QProcess::NormalExit && process.exitCode() == 0,
            command + " 失败 " + QString::fromLocal8Bit(log.right(280)));
}
QString one(QDir root, QStringList names) {
    auto found = root.entryList(names, QDir::Files);
    return found.size() == 1 ? root.absoluteFilePath(found.front()) : QString{};
}
double numeric(QString s) {
    bool ok = false;
    double x = s.section(',', 0, 0).trimmed().toDouble(&ok);
    require(ok && std::isfinite(x), "时间标记数值无效 " + s);
    return x;
}
vector<Fix> trajectory(const Job &j, QDir folder, QString dir, double epoch, Json &report,
                       Json station = {}) {
    vector<Fix> solutions;
    auto rover = one(folder, {"PPKRAW*.bin", "*.RTK"});
    if (rover.isEmpty())
        rover = one(folder, {"*.rtcm3", "*.rtcm"});
    auto obs = station["base"].toString(), nav = station["nav"].toString();
    bool original = station.value("original").toBool();
    if (original) {
        obs = one(folder, {"*.RTB"});
        require(!obs.isEmpty(), "数据原始 POS 需要录制目录内唯一的 RTB 基站观测");
    } else if (obs.isEmpty()) {
        obs = one(folder, {"*.obs", "*.[0-9][0-9]o"});
        if (obs.isEmpty())
            obs = one(folder, {"*.dat", "*.RTB"});
    }
    if (nav.isEmpty() && !obs.isEmpty())
        nav = one(QFileInfo(obs).dir(), {"*.nav", "*.[0-9][0-9]n", "*.[0-9][0-9]p"});
    QTemporaryDir conversion;
    require(conversion.isValid(), "不可用的临时目录");
    require(QFileInfo(rover).isFile() && QFileInfo(obs).isFile() &&
                QFileInfo(obs).canonicalFilePath() != QFileInfo(rover).canonicalFilePath(),
            "需一份机载 RTCM3 和独立的基站观测文件");
    report["基站观测文件"] = QFileInfo(obs).fileName();
    if (QStringList{"rtcm", "rtcm3", "dat", "rtb"}.contains(QFileInfo(obs).suffix().toLower())) {
        if (epoch <= 0)
            epoch = station["gpst"].toDouble();
        if (epoch <= 0) {
            // Date disambiguates RTCM epochs; never use the copying time of a file.
            auto marker = one(folder, {"*.mrk"});
            if (!marker.isEmpty()) {
                QFile mrk(marker);
                require(mrk.open(QFile::ReadOnly), "无法读取 MRK 时间");
                auto match = QRegularExpression(R"((?:^|\s)(\d+(?:\.\d+)?)\s+\[(\d{3,4})\])")
                                 .match(QString::fromLatin1(mrk.readLine(2048)));
                if (match.hasMatch() && match.captured(1).toDouble() < 604800)
                    epoch = match.captured(2).toDouble() * 604800. + match.captured(1).toDouble();
            }
        }
        require(epoch > 0 && epoch < 5.e9, "RTCM 基站需要对应的 MRK 或起始 GPS 日期");
        auto dt = QDateTime(QDate(1980, 1, 6), QTime(0, 0), Qt::UTC).addSecs(qint64(epoch));
        require(QFile::copy(obs, conversion.filePath("base.rtcm3")), "复制基站数据失败");
        j.progress(0, "PPK · 转换基站 RTCM3");
        execute(j, conversion.path(), "convbin",
                {"-r", "rtcm3", "-tr", dt.toString("yyyy/MM/dd"), dt.toString("HH:mm:ss"), "-v", "3.04",
                 "-o", "ref.obs", "-n", "ref.nav", "base.rtcm3"});
        obs = conversion.filePath("ref.obs");
        if (nav.isEmpty())
            nav = conversion.filePath("ref.nav");
    }
    require(QFileInfo(nav).isFile(), "基站缺少导航文件，请添加对应时段的 NAV");
    QFile base(obs);
    require(base.open(QFile::ReadOnly), "无法打开基站 OBS");
    QStringList xyz;
    QDateTime first;
    auto observe = [&](const QString &line) {
        auto words = line.simplified().split(' ');
        if (words.size() < 6)
            return;
        first = QDateTime(QDate(words[0].toInt(), words[1].toInt(), words[2].toInt()),
                          QTime(words[3].toInt(), words[4].toInt(), int(words[5].toDouble())), Qt::UTC);
    };
    for (int n = 0; n < 512 && !base.atEnd(); ++n) {
        auto line = QString::fromLatin1(base.readLine());
        if (line.contains("APPROX POSITION XYZ"))
            xyz = line.left(60).simplified().split(" ");
        if (line.contains("TIME OF FIRST OBS"))
            observe(line);
        if (line.contains("END OF HEADER"))
            break;
    }
    if (epoch <= 0) {
        for (int n = 0; n < 4096 && !first.isValid() && !base.atEnd(); ++n) {
            auto row = base.readLine();
            if (row.startsWith('>'))
                observe(QString::fromLatin1(row.mid(1)));
        }
        require(first.isValid() && first.date().year() >= 1980, "基站 OBS 缺少首个 GPS 历元日期");
        epoch = QDateTime(QDate(1980, 1, 6), QTime(0, 0), Qt::UTC).secsTo(first);
    }
    auto overridePos = station["xyz"].toArray();
    if (!overridePos.empty()) {
        require(overridePos.size() == 3, "手填基站中心坐标需要三个分量");
        xyz.clear();
        for (auto value : overridePos) {
            require(value.isDouble() && std::isfinite(value.toDouble()), "基站坐标不是有限数");
            xyz << QString::number(value.toDouble(), 'f', 6);
        }
        report["基站中心来源"] = "用户指定 WGS84 ECEF";
    } else
        report["基站中心来源"] = "观测文件";
    require(xyz.size() == 3, "基站缺少 ECEF 坐标");
    double radius = cv::norm(V(numeric(xyz[0]), numeric(xyz[1]), numeric(xyz[2])));
    require(radius > 6.e6 && radius < 7.e6, "基站缺少有效 ECEF 坐标");
    QTemporaryDir temp;
    require(temp.isValid(), "无临时工作目录");
    // Isolate all RTKLIB outputs, including auxiliary navigation files.
    require(QFile::copy(rover, temp.filePath("rover.rtcm3")) &&
                QFile::copy(obs, temp.filePath("base.obs")) &&
                QFile::copy(nav, temp.filePath("base.nav")),
            "复制观测数据失败");
    j.progress(0, "PPK · 读取机载 RTCM3");
    auto stamp = QDateTime(QDate(1980, 1, 6), QTime(0, 0), Qt::UTC).addSecs(qint64(epoch));
    execute(j, temp.path(), "convbin",
            {"-r", "rtcm3", "-tr", stamp.toString("yyyy/MM/dd"), stamp.toString("HH:mm:ss"), "-v",
             "3.04", "-o", "rover.obs", "-n", "rover.nav", "rover.rtcm3"});
    j.progress(0, "PPK · 双向动态解算");
    execute(j, temp.path(), "rnx2rtkp",
            {"-p", "2", "-sys", "G,R,E,C", "-f", "2", "-c", "-r", xyz[0], xyz[1], xyz[2], "-o",
             "trajectory.pos", "rover.obs", "base.obs", "base.nav"});
    QFile result(temp.filePath("trajectory.pos"));
    require(result.open(QFile::ReadOnly), "未生成 PPK 轨迹");
    int fixed = 0;
    while (!result.atEnd()) {
        auto line = QString::fromLatin1(result.readLine()).simplified();
        if (line.isEmpty() || line.startsWith('%'))
            continue;
        auto p = line.split(' ');
        if (p.size() < 8)
            continue;
        int q = p[5].toInt();
        if (q != 1 && q != 2)
            continue;
        solutions.push_back({numeric(p[0]) * 604800 + numeric(p[1]),
                             {numeric(p[3]), numeric(p[2]), numeric(p[4])},
                             q,
                             p[6].toInt()});
        if (q == 1)
            ++fixed;
    }
    require(solutions.size() >= 2, "没有可用的 PPK 固定解或浮点解，请检查时间覆盖和基站");
    std::sort(solutions.begin(), solutions.end(), [](auto &a, auto &b) { return a.t < b.t; });
    require(QFile::copy(result.fileName(), path(dir, "trajectory.pos")), "保存 PPK 轨迹失败");
    report["PPK 固定历元"] = fixed;
    report["PPK 浮点历元"] = int(solutions.size()) - fixed;
    report["基站 ECEF (m)"] = xyz.join(", ");

    return solutions;
}
} // namespace
Json solveTrajectory(QString input, QString target, std::atomic_bool *stop, Json station,
                     Array *flight) {
    require(QFileInfo(input).isDir() && !QFileInfo::exists(target) &&
                QDir().mkpath(QFileInfo(target).absolutePath()),
            "请使用有效观测目录及新的轨迹输出目录");
    QTemporaryDir temp(path(QFileInfo(target).absolutePath(), ".pos-XXXXXX"));
    require(temp.isValid(), "轨迹暂存目录不可写");
    QString dir = temp.path();
    Json report;
    report["处理模式"] = station["original"].toBool() ? "数据原始 POS" : "本地 PPK";
    Job job{dir, {}, stop, {}};
    auto fixes = trajectory(job, QDir(input), dir, 0, report, station);
    QSaveFile table(path(dir, "track.csv"));
    require(table.open(QFile::WriteOnly), "无法写入轨迹表");
    QTextStream csv(&table);
    csv.setRealNumberPrecision(16);
    csv << "gpst,week,sow,adjusted_gps,lon,lat,ellipsoidal_m,quality,satellites\n";
    double maxGap = 0, last = fixes.front().t;
    for (auto &p : fixes) {
        require(std::abs(p.llh[0]) <= 180 && std::abs(p.llh[1]) <= 90, "无效轨迹坐标");
        csv << p.t << "," << int(p.t / 604800) << "," << std::fmod(p.t, 604800.) << "," << p.t - 1.e9
            << "," << p.llh[0] << "," << p.llh[1] << "," << p.llh[2] << "," << p.quality << "," << p.ns
            << "\n";
        maxGap = std::max(maxGap, p.t - last);
        last = p.t;
    }
    csv.flush();
    require(csv.status() == QTextStream::Ok && table.commit(), "无法保存轨迹表");
    report["固定率 (%)"] = 100. * report["PPK 固定历元"].toInt() / fixes.size();
    report["最大历元间隔 (s)"] = maxGap;
    report["起始 GPST (s)"] = fixes.front().t;
    report["终止 GPST (s)"] = fixes.back().t;
    report["解算类型"] = "机载天线 GNSS 位置，未融合 IMU 姿态";
    job.progress(98, "导出轨迹");
    auto imu = station["attitude"].toString();
    if (!imu.isEmpty()) {
        int code = station["epsg"].toInt();
        auto offset = station["lever"].toArray();
        require(offset.empty() || (offset.size() == 3 && offset[0].isDouble() && offset[1].isDouble() &&
                                   offset[2].isDouble()),
                "杆臂格式错误");
        V lever =
            offset.empty() ? V{} : V(offset[0].toDouble(), offset[1].toDouble(), offset[2].toDouble());
        auto poses = synchronizeTrack(table.fileName(), imu, fixes.front().t, fixes.back().t, lever,
                                      code, path(dir, "pose.csv"));
        report["姿态样本"] = poses.size();
        if (flight)
            *flight = poses;
        report["投影 EPSG"] = code;
        report["杆臂 (m)"] = arr(lever);
        report["解算类型"] = "GNSS 与姿态联合解算";
        report["组合姿态文件"] = "pose.csv";
    }
    save(path(dir, "quality.json"), report);
    job.progress(100, "POS 解算完成");
    require(!QFileInfo::exists(target) && QDir().rename(dir, target), "无法保存轨迹目录");
    temp.setAutoRemove(false);
    return report;
}
// External body-to-grid attitude is an observation, never inferred from
// course over ground. Use a single metric grid throughout the selected span.
Array synchronizeTrack(const QString &track, const QString &attitude, double start, double end, V lever,
                       int &epsg, const QString &output) {
    require(start < end && cv::norm(lever) < 100., "时间范围或天线至激光器的杆臂无效");
    struct FixRow {
        double t;
        V pos;
        int quality;
    };
    vector<FixRow> fixes;
    OGRSpatialReference src, dst;
    std::unique_ptr<OGRCoordinateTransformation, decltype(&OGRCoordinateTransformation::DestroyCT)> tr(
        nullptr, OGRCoordinateTransformation::DestroyCT);
    auto values = [](QByteArray row, int count) {
        auto fields = row.trimmed().split(',');
        require(fields.size() == count, "轨迹或姿态列数错误");
        vector<double> v;
        for (const auto &field : fields) {
            bool ok = false;
            double x = field.toDouble(&ok);
            require(ok && std::isfinite(x) && std::abs(x) < 1.e12, "轨迹或姿态数值无效");
            v.push_back(x);
        }
        return v;
    };
    QFile f(track);
    require(f.open(QFile::ReadOnly) && f.readLine().startsWith("gpst,week,sow,"), "无法读取 GNSS 历元");
    while (!f.atEnd()) {
        auto v = values(f.readLine(1024), 9);
        if (v[0] < start || v[0] > end)
            continue;
        require(std::abs(v[4]) <= 180 && v[5] >= -80 && v[5] <= 84 && fixes.size() < 2000000 &&
                    (fixes.empty() || v[0] > fixes.back().t),
                "GNSS 坐标或时间异常");
        if (!epsg)
            epsg = (v[5] >= 0 ? 32600 : 32700) + std::clamp(1 + int((v[4] + 180) / 6), 1, 60);
        if (!tr) {
            require(src.importFromEPSG(4326) == OGRERR_NONE && dst.importFromEPSG(epsg) == OGRERR_NONE &&
                        dst.IsProjected() && std::abs(dst.GetLinearUnits() - 1.) < 1.e-6,
                    "需要米制投影坐标系");
            src.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
            dst.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
            tr.reset(OGRCreateCoordinateTransformation(&src, &dst));
        }
        require(tr && tr->Transform(1, &v[4], &v[5]) && v[7] >= 0 && v[7] <= 9 &&
                    std::floor(v[7]) == v[7],
                "轨迹坐标或解质量异常");
        fixes.push_back({v[0], {v[4], v[5], v[6]}, int(v[7])});
    }
    require(fixes.size() >= 2, "选择区段内的 GNSS 采样不足");
    QFile a(attitude);
    require(a.open(QFile::ReadOnly), "无法打开姿态文件");
    auto header = a.readLine().trimmed().toLower();
    const bool inertial = header == "gpst,strip,gx,gy,gz,ax,ay,az,qw,qx,qy,qz";
    require(inertial || header == "gpst,strip,qw,qx,qy,qz", "姿态或 IMU 表头错误，请核对单位和初始姿态");
    // Strapdown propagation in a local projected grid. Rate is body relative
    // to the grid in rad/s. The accelerometer supplies specific force.
    cv::Quatd state(1, 0, 0, 0);
    int priorStrip = -1;
    V prevRate{};
    double anchor = -1;
    auto advance = [](V w) {
        double theta = cv::norm(w);
        return theta < 1.e-12 ? cv::Quatd(1, 0, 0, 0) : cv::Quatd::createFromAngleAxis(theta, w / theta);
    };
    Array rows;
    QSaveFile dest(output);
    if (!output.isEmpty())
        require(dest.open(QFile::WriteOnly), "无法创建组合姿态表");
    QTextStream csv(&dest);
    csv.setRealNumberPrecision(16);
    if (!output.isEmpty())
        csv << "gpst,strip,epsg,east,north,ellipsoidal_m,qw,qx,qy,qz,roll_deg,pitch_deg,quality\n";
    double last = -1;
    size_t j = 1;
    while (!a.atEnd()) {
        auto raw = a.readLine(1024).trimmed();
        if (raw.isEmpty())
            continue;
        auto v = values(raw, inertial ? 12 : 6);
        double t = v[0];
        require(t > last && v[1] >= 0 && v[1] <= 65535 && v[1] == std::floor(v[1]),
                "姿态时间应递增，航带编号应为 0 到 65535 的整数");
        double elapsed = t - last;
        last = t;
        V accel{};
        if (inertial) {
            V rate(v[2], v[3], v[4]), force(v[5], v[6], v[7]);
            cv::Quatd initial(v[8], v[9], v[10], v[11]);
            require(cv::norm(rate) < 25. && cv::norm(force) < 200., "陀螺或加速度单位错误");
            if (initial.norm() > 0.) {
                require(std::abs(initial.norm() - 1.) < .02, "IMU 姿态锚点无效");
                state = initial.normalize();
                anchor = t;
            } else {
                require(priorStrip == int(v[1]) && elapsed <= .201 && t - anchor <= 60.,
                        "IMU 起点、换带、断档后或每 60 秒需给出姿态锚点");
                state = (state * advance((prevRate + rate) * (.5 * elapsed))).normalize();
                V up = state.toRotMat3x3() * force;
                // Only apply the slow gravity correction when close to static.
                if (std::abs(cv::norm(up) - 9.80665) < .12 && cv::norm(rate) < .035 &&
                    std::hypot(up[0], up[1]) < .45 && up[2] > 9.)
                    state = (advance(cv::normalize(up).cross(V(0, 0, 1)) * (elapsed * .25)) * state)
                                .normalize();
            }
            priorStrip = int(v[1]);
            prevRate = rate;
            accel = state.toRotMat3x3() * force - V(0, 0, 9.80665);
            v[2] = state.w;
            v[3] = state.x;
            v[4] = state.y;
            v[5] = state.z;
        }
        if (t < fixes.front().t || t > fixes.back().t)
            continue;
        while (j + 1 < fixes.size() && fixes[j].t < t)
            ++j;
        auto &p = fixes[j - 1], &q = fixes[j];
        double dt = q.t - p.t, alpha = (t - p.t) / dt;
        if (dt > 2 && alpha > 0 && alpha < 1)
            continue;
        int quality = alpha == 0 ? p.quality : alpha == 1 ? q.quality : std::max(p.quality, q.quality);
        if ((alpha != 1 && p.quality < 1) || (alpha != 0 && q.quality < 1) || quality > 2)
            continue;
        cv::Quatd quat(v[2], v[3], v[4], v[5]);
        require(std::abs(quat.norm() - 1.) <= .02, "姿态四元数模长异常");
        quat = quat.normalize();
        auto R = quat.toRotMat3x3();
        auto pos = p.pos + (q.pos - p.pos) * alpha + R * lever;
        // Constant-acceleration bridge constrained at both GNSS epochs.
        // Disable on sparse fixes or high dynamics where it is unreliable.
        if (inertial && dt <= .5 && cv::norm(accel) < 12.)
            pos -= accel * (.5 * dt * dt * alpha * (1. - alpha));
        double roll = std::atan2(R(2, 1), R(2, 2)) * 180. / CV_PI;
        double pitch = std::asin(std::clamp(-R(2, 0), -1., 1.)) * 180. / CV_PI;
        require(rows.size() < 500000, "区段超过 50 万个姿态记录，请缩短范围");
        rows.append(Array{v[1], t, pos[0], pos[1], pos[2], roll, pitch});
        if (!output.isEmpty())
            csv << t << "," << int(v[1]) << "," << epsg << "," << pos[0] << "," << pos[1] << ","
                << pos[2] << "," << quat.w << "," << quat.x << "," << quat.y << "," << quat.z << ","
                << roll << "," << pitch << "," << quality << "\n";
    }
    require(rows.size() >= 2, "没有足够的重叠姿态与有效固定或浮点历元，请核对 GPST 秒和解质量");
    if (!output.isEmpty()) {
        csv.flush();
        require(csv.status() == QTextStream::Ok && dest.commit(), "组合姿态表保存失败");
    }
    return rows;
}
static Json solveFlight(Job &j, const QString &out, Json station, bool nested = false) {
    auto files = j.photos();
    if (files.empty())
        return {};
    int mode = j.cfg["ppk"].toInt();
    QDir folder(j.cfg["gnssDir"].toString(QFileInfo(files.front()).absolutePath()));
    auto source = one(folder, {"*.MRK"});
    if (source.isEmpty() && !mode)
        return {};
    require(!source.isEmpty(), "请选择包含一份 MRK 的定位数据目录");
    QMap<QString, QString> names;
    for (auto &f : files) {
        auto k = QFileInfo(f).fileName().toUpper();
        if (names.contains(k)) {
            if (!mode)
                return {};
            require(false, "定位数据含重名影像 " + k);
        }
        names[k] = f;
    }
    vector<Trigger> triggers;
    QSet<QString> unique;
    QFile mrk(source);
    require(mrk.open(QFile::ReadOnly), "无法读取时间标记");
    while (!mrk.atEnd()) {
        auto f = QString::fromUtf8(mrk.readLine()).trimmed().split('\t');
        auto file = names.value(f.value(0).trimmed().toUpper());
        if (file.isEmpty() || f.size() < 9)
            continue;
        require(!unique.contains(file), "MRK 中存在重复照片");
        unique.insert(file);
        double week = numeric(f[2].trimmed().remove('[').remove(']')), sow = numeric(f[1]);
        require(week >= 0 && week < 10000 && sow >= 0 && sow < 604800, "GPS 周或周内秒无效");
        Trigger event{week * 604800 + sow, file, V(numeric(f[7]), numeric(f[6]), numeric(f[8])),
                      V(numeric(f[3]), numeric(f[4]), numeric(f[5])) * .001,
                      f.last().section(',', 0, 0).toInt()};
        require(std::abs(event.llh[0]) <= 180 && std::abs(event.llh[1]) <= 90, "时间标记坐标无效");
        triggers.push_back(event);
    }
    if (!mode && triggers.empty())
        return {};
    require(!triggers.empty(), "MRK 中未找到相同照片名");
    Json report{{"MRK 匹配照片", int(triggers.size())}, {"定位文件", QFileInfo(source).fileName()}};
    auto dir = nested ? out : path(out, "gnss");
    require(QDir().mkpath(dir), "无法创建 GNSS 输出目录");
    vector<Fix> solutions;
    if (mode >= 2) {
        solutions = trajectory(j, folder, dir, triggers.front().t, report, station);
    }
    auto pos = j.cfg["pos"].toObject();
    QSaveFile csv(path(dir, "exposures.csv"));
    require(csv.open(QFile::WriteOnly), "无法创建曝光时间表");
    QTextStream outCsv(&csv);
    outCsv.setRealNumberPrecision(15);
    outCsv << "file,longitude,latitude,height,gps_week,seconds,mrk_code,ppk_status,antenna_lon,antenna_"
              "lat,antenna_h,delta_n_m,delta_e_m,delta_v_m\n";
    int fix = 0, flt = 0;
    for (auto &t : triggers) {
        V llh = t.llh;
        QString state = "none";
        V antenna{};
        auto next = std::lower_bound(solutions.begin(), solutions.end(), t.t,
                                     [](auto &a, double b) { return a.t < b; });
        bool exact = next != solutions.end() && std::abs(next->t - t.t) < 1.e-6;
        if (exact || (next != solutions.begin() && next != solutions.end() && next->t > (next - 1)->t &&
                      next->t - (next - 1)->t <= 1.001)) {
            auto &a = exact ? *next : *(next - 1);
            auto &b = *next;
            double k = exact ? 0. : (t.t - a.t) / (b.t - a.t);
            antenna = (1 - k) * a.llh + k * b.llh;
            if (a.quality == 1 && b.quality == 1) {
                state = "fixed";
                ++fix;
            } else {
                state = "float";
                ++flt;
            }
            if (mode == 3) {
                // User explicitly chose the camera-minus-antenna N/E/up convention.
                double phi = antenna[1] * CV_PI / 180.,
                       d = 1 - .00669437999014 * std::sin(phi) * std::sin(phi);
                llh = antenna + V(t.offset[1] / (6378137 / std::sqrt(d) * std::cos(phi)) * 180 / CV_PI,
                                  t.offset[0] / (6335439.327 / std::pow(d, 1.5)) * 180 / CV_PI,
                                  t.offset[2]);
            }
        }
        if (mode == 1 || mode == 3)
            pos[t.file] = arr(llh);
        auto name = QFileInfo(t.file).fileName();
        name.replace("\"", "\"\"");
        outCsv << "\"" << name << "\"," << llh[0] << "," << llh[1] << "," << llh[2] << ","
               << int(t.t / 604800) << "," << std::fmod(t.t, 604800.) << "," << t.code << "," << state
               << ",";
        if (state == "none")
            outCsv << ",,";
        else
            outCsv << antenna[0] << "," << antenna[1] << "," << antenna[2];
        outCsv << "," << t.offset[0] << "," << t.offset[1] << "," << t.offset[2] << "\n";
    }
    outCsv.flush();
    require(outCsv.status() == QTextStream::Ok && csv.commit(), "保存曝光时间表失败");
    if (mode >= 2) {
        report["PPK 固定曝光"] = fix;
        report["PPK 浮点曝光"] = flt;
        report["PPK 未覆盖曝光"] = int(triggers.size()) - fix - flt;
        require(fix + flt > 0, "曝光与 PPK 轨迹时间不重叠");
    }
    if (mode == 3)
        require(fix == int(files.size()), "曝光时刻并非全部为固定解，请先选 PPK 检查模式查看固定率");
    if (mode == 1 || mode == 3) {
        require(int(triggers.size()) == files.size(), "MRK 没有完全覆盖输入照片");
        j.cfg["pos"] = pos;
        j.cfg["gps"] = true;
    }
    report["POS 来源"] = mode == 1                   ? "MRK"
                         : mode == 3                 ? "PPK 固定解与 NEU 偏移"
                         : j.cfg["gps"].toBool(true) ? "原有 EXIF / POS"
                                                     : "未启用";
    return report;
}
Json processGnss(Job &j, const QString &out) {
    const auto stations = j.cfg["ppkStations"].toObject();
    if (j.cfg["ppk"].toInt() < 2 || stations.isEmpty())
        return solveFlight(j, out, {});
    QMap<QString, Array> groups;
    for (const auto &path : j.photos())
        groups[QFileInfo(path).absolutePath()].append(path);
    Json summary, positions = j.cfg["pos"].toObject();
    Array runs;
    int n = 0;
    for (auto it = groups.cbegin(); it != groups.cend(); ++it) {
        const auto station = stations.value(it.key()).toObject();
        require(!station.isEmpty(), "请为每个架次设置基站文件  " + it.key());
        Job job = j;
        job.cfg["photos"] = it.value();
        job.cfg["gnssDir"] = station["roverDir"].toString(it.key());
        auto sub =
            groups.size() == 1 ? out : path(out, QString("gnss/flight-%1").arg(++n, 3, 10, QChar('0')));
        auto one = solveFlight(job, sub, station, groups.size() > 1);
        require(one["MRK 匹配照片"].toInt() == it.value().size(),
                "时间标记与架次照片不一一对应 " + it.key());
        if (groups.size() == 1) {
            if (j.cfg["ppk"].toInt() == 3) {
                j.cfg["pos"] = job.cfg["pos"];
                j.cfg["gps"] = true;
            }
            return one;
        }
        auto solved = job.cfg["pos"].toObject();
        for (auto f : it.value())
            if (solved.contains(f.toString()))
                positions[f.toString()] = solved[f.toString()];
        for (auto k : {"MRK 匹配照片", "PPK 固定历元", "PPK 浮点历元", "PPK 固定曝光", "PPK 浮点曝光",
                       "PPK 未覆盖曝光"})
            summary[k] = summary.value(k).toInt() + one.value(k).toInt();
        summary["POS 来源"] = one["POS 来源"];
        one["架次"] = it.key();
        runs.append(one);
    }
    if (!runs.empty()) {
        save(path(out, "gnss/flights.json"), {{"flights", runs}});
        summary["基站解算架次"] = runs.size();
        if (j.cfg["ppk"].toInt() == 3) {
            j.cfg["pos"] = positions;
            j.cfg["gps"] = true;
        }
    }
    return summary;
}
} // namespace mg
