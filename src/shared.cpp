#include "compute.h"
#include <QSaveFile>
#include <QTemporaryFile>
#include <QTemporaryDir>
#include <QRegularExpression>
#include <QSettings>
#include <QThread>
#include <QElapsedTimer>
#include <QUuid>
#include <QNetworkInterface>
#include <QCryptographicHash>
#include <QCoreApplication>
namespace mg {
namespace {
QString board(QString root) {
    QDir base(root);
    auto name = base.filePath(".mappinggs-queue");
    require(!base.isRoot() && base.exists() && !QFileInfo(name).isSymLink() &&
                base.mkpath(".mappinggs-queue"),
            "请选择一个可写的专用共享目录");
    return name;
}
QString inside(QString root, QString file) {
    auto canonical = QFileInfo(file).canonicalFilePath();
    auto parent = QDir(root).canonicalPath();
    require(!parent.isEmpty() && canonical.startsWith(parent + "/") && QFileInfo(canonical).isReadable(),
            "路径不在共享目录或不可读 " + file);
    return canonical;
}
Json checked(QString share, QString project) {
    project = inside(share, project);
    auto cfg = load(inside(share, path(project, "project.json")));
    require(!cfg.isEmpty() && QFileInfo(project).isWritable(), "共享任务不可读写");
    require(cfg["photos"].isArray() && cfg["photos"].toArray().size() > 0, "没有素材");
    for (auto key : {"photos", "fusion"})
        for (auto p : cfg[key].toArray()) {
            auto file = inside(share, p.toString());
            require(QFileInfo(file).isFile() && QFileInfo(file).isReadable(), "素材在此节点不可读");
        }
    const auto pairs = cfg["visiblePairs"].toObject();
    for (auto photo : cfg["photos"].toArray()) {
        auto pair = pairs.value(photo.toString()).toString();
        if (!pair.isEmpty())
            inside(share, pair);
    }
    if (!cfg["gnssDir"].toString().isEmpty())
        inside(share, cfg["gnssDir"].toString());
    for (auto entry : cfg["ppkStations"].toObject()) {
        auto station = entry.toObject();
        for (auto key : {"roverDir", "base", "nav"})
            if (!station[key].toString().isEmpty())
                inside(share, station[key].toString());
    }
    for (auto dir : {"runs", "logs", ".temp", "latest.json"})
        require(!QFileInfo(path(project, dir)).isSymLink(), "不接受符号链接输出");
    return cfg;
}
QString fingerprint(Json cfg) {
    return QString(QCryptographicHash::hash(QJsonDocument(cfg).toJson(QJsonDocument::Compact),
                                            QCryptographicHash::Sha256)
                       .toHex());
}
} // namespace
QString verifyShared(QString share, QString project) {
    auto cfg = checked(share, project);
    QTemporaryFile probe(path(project, ".mg-XXXXXX"));
    require(probe.open() && probe.write("ok") == 2 && probe.flush() && probe.seek(0) &&
                probe.readAll() == "ok",
            "项目目录实际读写检查失败");
    auto files = cfg["photos"].toVariant().toStringList();
    auto pairs = cfg["visiblePairs"].toObject();
    for (auto name : cfg["photos"].toVariant().toStringList())
        if (!pairs.value(name).toString().isEmpty())
            files << pairs.value(name).toString();
    files << cfg["fusion"].toVariant().toStringList();
    auto gnss = cfg["gnssDir"].toString();
    if (!gnss.isEmpty())
        for (auto entry :
             QDir(gnss).entryList({"*.mrk", "*.obs", "*.nav", "*.rtcm3", "PPKRAW*.bin"}, QDir::Files))
            files << inside(share, path(gnss, entry));
    for (auto entry : cfg["ppkStations"].toObject()) {
        auto station = entry.toObject();
        for (auto key : {"base", "nav"})
            if (!station[key].toString().isEmpty())
                files << inside(share, station[key].toString());
    }
    files.removeDuplicates();
    QSet<QString> parents;
    int writable = 0, dirs = 0;
    for (auto f : files) {
        QFile input(f);
        require(input.open(QFile::ReadOnly) && !input.read(1).isEmpty(), "素材无法读取 " + f);
        auto info = QFileInfo(f);
        if (info.isWritable())
            ++writable;
        parents.insert(info.canonicalPath());
    }
    for (auto parent : parents) {
        QTemporaryFile probe(path(parent, ".mg-check-XXXXXX"));
        if (probe.open() && probe.write("ok") == 2 && probe.flush() && probe.seek(0) &&
            probe.readAll() == "ok")
            ++dirs;
    }
    return QString("%1 · 项目可读写，%2 个素材可读，%3 个有写权限，%4/%5 个素材目录可新建文件")
        .arg(QSysInfo::machineHostName())
        .arg(files.size())
        .arg(writable)
        .arg(dirs)
        .arg(parents.size());
}
// Keep all locally scheduled modules in one batch. A mixed plan first publishes
// the solved cameras, then routes each group with the immutable AT batch ID.
Array computationPlan(Json cfg, bool at) {
    auto remote = [&](QString key) {
        return cfg.value(key).toInt(cfg.value("computeMode").toInt()) == 1;
    };
    int type = cfg["type"].toInt();
    bool survey = type == 0 || (type >= 2 && cfg["surveyRaster"].toBool());
    QStringList names[2], keys[2];
    auto add = [&](QString key, QString name, bool enabled) {
        if (!enabled || at)
            return;
        int n = remote(key);
        names[n] << name;
        keys[n] << key;
    };
    if (type < 2) {
        add("computeCloud", "点云及地形",
            cfg.value("pc").toBool(true) || cfg["dem"].toBool() || cfg["contours"].toBool() ||
                cfg["tin"].toBool());
        add("computeDom", "二维地图", cfg["dom"].toBool());
        add("computeMesh", "三维网格", cfg["mesh"].toBool());
        add("computeGs", "高斯泼溅", cfg.value("gs").toBool(true));
    } else
        add("computeRaster", type == 2 ? "多光谱地图" : "温度地图", true);
    int first = remote("computeAt");
    Array plan;
    auto append = [&](int mode, bool solve, bool outputs) {
        QStringList labels;
        if (solve)
            labels << "空三";
        if (outputs)
            labels += names[mode];
        plan.append(Json{{"name", labels.join("、")},
                         {"shared", bool(mode)},
                         {"at", solve && !outputs},
                         {"modules", outputs ? Array::fromStringList(keys[mode]) : Array{}}});
    };
    if (!survey)
        first = names[0].empty();
    if (names[1 - first].empty()) {
        append(first, survey, !names[first].empty());
        return plan;
    }
    if (survey)
        append(first, true, false);
    int last = keys[0].contains("computeGs") ? 0 : 1;
    for (int m : {1 - last, last})
        if (!keys[m].empty())
            append(m, false, true);
    return plan;
}
QString enqueueShared(QString share, QString project, bool at, bool route) {
    auto cfg = checked(share, project);
    require(!at || cfg["type"].toInt() == 0 ||
                (cfg["type"].toInt() >= 2 && cfg["surveyRaster"].toBool()),
            "单独空三需航测序列");
    auto plan = route ? computationPlan(cfg, at) : Array{};
    auto first = plan.at(0).toObject();
    QString id = QDateTime::currentDateTimeUtc().toString("yyyyMMddHHmmsszzz") + "-" +
                 QUuid::createUuid().toString(QUuid::Id128);
    QString file = path(board(share), id + ".task.json");
    save(file, {{"project", QFileInfo(project).canonicalFilePath()},
                {"name", cfg.value("name").toString(QFileInfo(project).fileName())},
                {"fingerprint", fingerprint(cfg)},
                {"atOnly", at},
                {"routed", route},
                {"submitter", QSysInfo::machineHostName()},
                {"stage", first["name"]},
                {"target", route && !first["shared"].toBool() ? QSysInfo::machineHostName() : QString()},
                {"status", "排队"},
                {"progress", 0},
                {"submitted", stamp()}});
    return file;
}
Json sharedNode() {
    QStringList ips;
    for (auto a : QNetworkInterface::allAddresses())
        if (a.protocol() == QAbstractSocket::IPv4Protocol && !a.isLoopback())
            ips << a.toString();
    QStringList gpu;
#ifdef MG_CUDA
    for (auto &card : hardware().cards) {
        auto available = device::freeMiB(card.id);
        gpu << QString("%1 / %2 MiB")
                   .arg(available < 0 ? QString("未知") : QString::number(available))
                   .arg(card.memoryMiB);
    }
#endif
    QString ram, loadAvg;
    QFile mem("/proc/meminfo");
    if (mem.open(QIODevice::ReadOnly)) {
        for (auto row : mem.readAll().split('\n'))
            if (row.startsWith("MemAvailable:"))
                ram = QString::number(row.simplified().split(' ').value(1).toLongLong() / 1024) + " MiB";
    }
    QFile avg("/proc/loadavg");
    if (avg.open(QIODevice::ReadOnly))
        loadAvg = QString::fromLatin1(avg.readLine().split(' ').value(0));
    return {{"host", QSysInfo::machineHostName()},
            {"memoryAvailable", ram},
            {"gpuFree", gpu.join(", ")},
            {"load1", loadAvg},
            {"cpu", QSysInfo::currentCpuArchitecture()},
            {"logical", QThread::idealThreadCount()},
            {"ip", ips.join(", ")},
            {"version", QCoreApplication::applicationVersion()},
            {"device", deviceLabel(0)},
            {"workers", QSettings().value("workers", 6).toInt()},
            {"heartbeat", QDateTime::currentMSecsSinceEpoch()}};
}
static bool alternate(QString folder, const Array &failed) {
    auto generation = load(path(folder, "membership.json"))["generation"].toString();
    for (auto name : QDir(folder).entryList({"*.node.json"}, QDir::Files | QDir::NoSymLinks)) {
        auto peer = load(path(folder, name));
        auto now = QDateTime::currentMSecsSinceEpoch();
        auto age = now - peer["heartbeat"].toInteger();
        if (age >= -12000 && age < 12000 && peer["generation"].toString() == generation &&
            !peer["host"].toString().isEmpty() && !failed.contains(peer["host"]))
            return true;
    }
    return false;
}
static bool offerHelp(QString share, QString file, std::atomic_bool *stop) {
    auto task = load(file);
    QString sub = task.value("pairDirectory").toString();
    if (task.value("status").toString() != "进行中" || !task.value("target").toString().isEmpty() ||
        !QRegularExpression("^pairs-[a-zA-Z0-9]{6}$").match(sub).hasMatch())
        return false;
    QString dir = path(QFileInfo(file).absolutePath(), sub);
    if (QFileInfo(dir).isSymLink() || !QFileInfo::exists(path(dir, "active.json")))
        return false;
    auto manifest = load(inside(share, path(dir, "active.json")));
    QString id = manifest.value("batch").toString();
    if (!QRegularExpression("^[0-9]{8}-[0-9]{6}-[0-9]{3}$").match(id).hasMatch())
        return false;
    auto root = inside(share, task.value("project").toString());
    auto cfg = checked(share, root);
    require(fingerprint(cfg) == task.value("fingerprint").toString(), "协作时项目已变更");
    QString batch = inside(share, path(root, "runs/" + id));
    if (manifest["version"].toInt() == 2 && cfg["shareDensity"].toBool())
        return helpDensity(dir, manifest, stop);
    auto data = load(inside(share, path(batch, "at.json")));
    require(data["cameras"].toArray().size() <= 240, "协作相机过多");
    auto scene = readCloud(inside(share, path(batch, "sparse.ply")));
    restore(scene, data);
    auto photos = cfg["photos"].toVariant().toStringList();
    for (auto &f : scene.cameras) {
        require(photos.contains(f.file) && f.w > 0 && f.h > 0 && f.focal > 0, "协作相机不在项目中");
        inside(share, f.file);
    }
    return helpStereo(scene, dir, std::clamp(cfg["quality"].toInt(), 0, 2), stop);
}
bool sharedNext(QString share, QString node, std::atomic_bool *stop) {
    auto folder = board(share);
    for (auto filename :
         QDir(folder).entryList({"*.task.json"}, QDir::Files | QDir::NoSymLinks, QDir::Name)) {
        if (stop && stop->load())
            break;
        QString file = path(folder, filename);
        QFile lock(file + ".lock");
        if (QFileInfo(lock.fileName()).isSymLink() || !lock.open(QFile::ReadWrite))
            continue;
        if (!tryFileLock(lock)) {
            try {
                if (offerHelp(share, file, stop))
                    return true;
            } catch (const std::exception &e) {
                qWarning("Shared helper stopped: %s", e.what());
            }
            continue;
        }
        Json request = load(file);
        auto status = request["status"].toString();
        if (status != "排队" && status != "进行中")
            continue;
        auto root = request["project"].toString();
        auto target = request["target"].toString();
        if (!target.isEmpty() && target != node)
            continue;
        auto failures = request["failedHosts"].toArray();
        if (failures.contains(node)) {
            if (!alternate(folder, failures)) {
                request["status"] = "失败";
                request["message"] = "已无其他可接续节点 · " + request["message"].toString();
                save(file, request);
            }
            continue;
        }
        int attempt = request["attempt"].toInt() + 1;
        request["node"] = node;
        request["attempt"] = attempt;
        auto progress = [&](QString state, int percent, QString text) {
            request["status"] = state;
            request["progress"] = percent;
            request["message"] = text;
            request["updated"] = stamp();
            save(file, request);
        };
        bool canReassign = false;
        try {
            require(attempt <= 3, "任务多次意外中断，请检查工作节点");
            auto cfg = checked(share, root);
            require(fingerprint(cfg) == request["fingerprint"].toString(),
                    "项目提交后已修改，请重新提交");
            const bool at = request["atOnly"].toBool();
            const auto plan = request["routed"].toBool() ? computationPlan(cfg, at) : Array{};
            auto history = request["history"].toArray();
            int index = history.size();
            auto stage = plan.at(index).toObject();
            QString source;
            cfg["atOnly"] = at;
            if (plan.size() > 1) {
                require(index < plan.size(), "阶段记录不完整");
                if (!stage["shared"].toBool() && request["submitter"].toString() != node)
                    continue;
                cfg["atOnly"] = stage["at"].toBool();
                if (index && plan.first().toObject()["at"].toBool()) {
                    QString batch = history.first().toObject()["batch"].toString();
                    require(!batch.isEmpty() && !batch.contains("/") && !batch.startsWith("."),
                            "无效空三批次");
                    source = inside(share, path(root, "runs/" + batch));
                    for (auto k : {"at.json", "sparse.ply"})
                        inside(root, path(source, k));
                }
                if (!cfg["atOnly"].toBool() && cfg["type"].toInt() < 2) {
                    auto modules = stage["modules"].toArray();
                    if (!modules.contains("computeCloud"))
                        for (auto k : {"pc", "dem", "contours", "tin"})
                            cfg[k] = false;
                    if (!modules.contains("computeGs"))
                        cfg["gs"] = false;
                    if (!modules.contains("computeMesh"))
                        cfg["mesh"] = false;
                    if (!modules.contains("computeDom"))
                        cfg["dom"] = false;
                }
            }
            cfg["workers"] = QSettings().value("workers", 6).toInt();
            std::unique_ptr<QTemporaryDir> pairDir;
            request.remove("pairDirectory");
            const bool stereoTask = !cfg["type"].toInt() && cfg["dense"].toBool(true);
            const bool splitTask = cfg["shareDensity"].toBool() && cfg["gs"].toBool(true) &&
                                   cfg["adaptive"].toBool(true) &&
                                   (!cfg["type"].toInt() ||
                                    (cfg["type"].toInt() == 1 && !cfg["fusion"].toArray().isEmpty()));
            if (target.isEmpty() && !cfg["atOnly"].toBool() && (stereoTask || splitTask)) {
                pairDir = std::make_unique<QTemporaryDir>(path(folder, "pairs-XXXXXX"));
                if (pairDir->isValid())
                    request["pairDirectory"] = QFileInfo(pairDir->path()).fileName();
            }
            canReassign = target.isEmpty() && attempt < 3;
            progress("进行中", 0, attempt == 1 ? "启动" : "接续已退出节点的任务");
            QElapsedTimer throttle;
            throttle.start();
            auto result = run({root, cfg, stop,
                               [&](int n, QString text) {
                                   if (throttle.elapsed() >= 500 || n == 100) {
                                       progress("进行中", n, text);
                                       throttle.restart();
                                   }
                               },
                               source, pairDir && pairDir->isValid() ? pairDir->path() : QString{}});
            request.remove("pairDirectory");
            request["batch"] = result["任务标识"];
            history.append(Json{{"batch", result["任务标识"]},
                                {"node", node},
                                {"stage", stage.value("name").toString(at ? "空三" : "完整任务")},
                                {"attempt", attempt},
                                {"time", stamp()}});
            request["history"] = history;
            request.remove("failedHosts");
            if (index + 1 < plan.size()) {
                auto next = plan.at(index + 1).toObject();
                request["stage"] = next["name"];
                request["target"] =
                    next["shared"].toBool() ? QString() : request["submitter"].toString();
                request["node"] = "";
                request["attempt"] = 0;
                progress("排队", 0, "上一批次 " + result["任务标识"].toString());
            } else
                progress("完成", 100, result["任务标识"].toString());
        } catch (std::exception &e) {
            QString msg = QString::fromUtf8(e.what());
            bool retry = msg == "已停止" || msg == "同一项目已有任务运行";
            if (retry)
                request["attempt"] = attempt - 1;
            if (!retry && canReassign) {
                failures.append(node);
                auto log = request["failures"].toArray();
                log.append(Json{{"node", node},
                                {"stage", request["stage"]},
                                {"attempt", attempt},
                                {"time", stamp()},
                                {"reason", msg}});
                request["failures"] = log;
                if (alternate(folder, failures)) {
                    request["failedHosts"] = failures;
                    progress("排队", 0, "转派其他节点 · " + node + " · " + msg);
                    return true;
                }
            }
            progress(retry ? "排队" : "失败", 0, msg);
            if (retry && msg != "已停止")
                continue;
        }
        return true;
    }
    return false;
}
} // namespace mg
