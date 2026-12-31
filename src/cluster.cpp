#include "ui.h"
#include <QLockFile>
#include <QNetworkInterface>
#include <QtConcurrent/QtConcurrentRun>
namespace mg {
void Window::shared(QString share, bool autoJoin) {
    require(active.isEmpty(), "请等本机当前作业结束后再打开共享队列");
    if (!dir.isEmpty())
        store();
    if (share.isEmpty())
        share = QFileDialog::getExistingDirectory(this, "选择各节点同路径挂载、支持文件锁的可信目录",
                                                  QSettings().value("sharedPath", workspace).toString());
    if (share.isEmpty())
        return;
    auto folder = path(share, ".mappinggs-queue");
    require(!QFileInfo(folder).isSymLink(), "共享队列目录不能是符号链接");
    QDialog d(this);
    d.resize(1030, 630);
    d.setWindowTitle("集群设备管理 Beta · 共享计算");
    QVBoxLayout layout(&d);
    layout.addWidget(label("只加入可信的共享目录。各节点须具有相同绝对路径并支持跨主机文件锁。单机阶段由"
                           "提交主机执行，双击任务可查看节点记录。"));
    layout.addWidget(label(share));
    QTableWidget nodes(0, 9), jobs(0, 7);
    nodes.setHorizontalHeaderLabels({"节点", "局域网地址", "版本", "线程/逻辑核", "设备", "1 分钟负载",
                                     "可用内存", "可用/总显存", "读写检查"});
    jobs.setHorizontalHeaderLabels({"项目", "阶段", "状态", "进度", "节点", "尝试", "消息"});
    for (auto t : {&nodes, &jobs}) {
        t->setEditTriggers(QAbstractItemView::NoEditTriggers);
        t->horizontalHeader()->setStretchLastSection(true);
        layout.addWidget(t);
    }
    nodes.setMaximumHeight(165);
    nodes.setColumnWidth(8, 240);
    connect(&nodes, &QTableWidget::cellDoubleClicked, &d, [&](int r, int) {
        QStringList summary;
        for (int col = 0; col < nodes.columnCount(); ++col)
            summary << nodes.horizontalHeaderItem(col)->text() + "    " + nodes.item(r, col)->text();
        QMessageBox::information(&d, "节点状态", summary.join("\n"));
    });
    auto id = QUuid::createUuid().toString(QUuid::Id128);
    auto file = path(folder, id + ".node.json");
    QString control = path(folder, "membership.json"), request = path(folder, "preflight.json");
    QString generation = load(control)["generation"].toString(), lastCheck, checkText;
    std::atomic_bool stop = false;
    bool member = autoJoin;
    QStringList tickets;
    connect(&jobs, &QTableWidget::cellDoubleClicked, &d, [&](int row, int) {
        auto ticket = load(tickets.value(row));
        QStringList lines;
        for (auto v : ticket["failures"].toArray()) {
            auto failure = v.toObject();
            lines << failure["time"].toString() + "  " + failure["node"].toString() + "  " +
                         failure["reason"].toString();
        }
        for (auto v : ticket["history"].toArray()) {
            auto h = v.toObject();
            lines << QString("%1    %2    %3    %4")
                         .arg(h["stage"].toString(), h["node"].toString(), h["batch"].toString(),
                              h["time"].toString());
        }
        lines << "当前阶段  " + ticket["stage"].toString() + "    " + ticket["status"].toString() +
                     "    " + ticket["message"].toString();
        QMessageBox::information(&d, "节点执行记录", lines.join("\n"));
    });
    QFutureWatcher<bool> watcher;
    QTimer timer;
    auto info = label(member ? "已加入，保持此窗口打开以执行单机阶段" : "浏览模式 · 未加入");
    layout.addWidget(info);
    auto join = button("加入计算", [&] {
        require(!QDir(share).isRoot() && QDir().mkpath(folder), "共享目录不可写");
        QSettings().setValue("sharedPath", share);
        stop = false;
        generation = load(control)["generation"].toString();
        member = true;
        info->setText("已加入，正在等待任务");
    });
    auto create = button("创建集群", [&] {
        require(!QDir(share).isRoot() && QDir().mkpath(folder) && !QFileInfo(control).isSymLink(),
                "共享目录不可写");
        auto config = load(control);
        require(!member && !watcher.isRunning() && config["name"].toString().isEmpty(),
                "当前目录已有集群或本机已加入");
        auto name = QInputDialog::getText(&d, "创建集群", "集群名称").trimmed();
        if (name.isEmpty())
            return;
        require(!name.contains('<') && name.size() <= 64, "集群名称不合法");
        QLockFile lock(path(folder, "create.lock"));
        require(lock.tryLock(0) && nodes.rowCount() == 0 && load(control)["name"].toString().isEmpty(),
                "该目录已有集群或在线节点，请选择空闲的共享目录");
        generation = QUuid::createUuid().toString(QUuid::Id128);
        save(control, {{"name", name},
                       {"generation", generation},
                       {"owner", QSysInfo::machineHostName()},
                       {"time", stamp()}});
        join->click();
    });
    auto invite = button("添加子节点", [&] {
        auto config = load(control);
        require(member && !config["name"].toString().isEmpty() &&
                    config["owner"].toString() == QSysInfo::machineHostName() &&
                    config["generation"].toString() == generation,
                "请在创建集群的主机上添加节点");
        auto text =
            QInputDialog::getText(&d, "添加子节点", "局域网 IPv4 地址，子节点需打开同一共享目录确认加入")
                .trimmed();
        if (text.isEmpty())
            return;
        QHostAddress host(text);
        require(host.protocol() == QAbstractSocket::IPv4Protocol && !host.isLoopback() &&
                    !host.isMulticast() && host.toIPv4Address() != 0 &&
                    host.toIPv4Address() != 0xffffffff,
                "请输入有效的子节点 IPv4 地址");
        auto file = path(folder, "invite-" + host.toString() + ".json");
        require(!QFileInfo(file).isSymLink(), "邀请路径无效");
        save(file, {{"generation", generation},
                    {"host", config["owner"]},
                    {"ip", host.toString()},
                    {"time", stamp()}});
        info->setText("已邀请 " + host.toString() + "，等待对方在同一共享目录确认");
    });
    auto leave = button("退出计算", [&] {
        stop = true;
        member = false;
        QFile::remove(file);
        info->setText("已请求退出，运行中的任务将交回队列");
    });
    auto propose = button("节点设置", [&] {
        auto row = nodes.currentRow();
        require(member && row >= 0, "请加入并选择在线节点");
        auto target = nodes.item(row, 0)->data(Qt::UserRole).toString();
        if (target == file) {
            require(!watcher.isRunning(), "节点正在执行任务，请稍后操作");
            prefs();
            return;
        }
        auto peer = load(target);
        require(!peer.isEmpty(), "节点已离线");
        QDialog editor(&d);
        editor.setWindowTitle("节点设置 · " + peer["host"].toString());
        QFormLayout form(&editor);
        QSpinBox cores;
        cores.setRange(1, std::clamp(peer["logical"].toInt(), 1, 64));
        cores.setValue(peer["workers"].toInt());
        QLineEdit cache;
        cache.setPlaceholderText("留空保留原目录");
        auto start = choices({"保持原设置", "开启", "关闭"});
        form.addRow("CPU 线程", &cores);
        form.addRow("节点缓存路径", &cache);
        form.addRow("登录时启动", start);
        form.addRow(label("接收端核对并保存后生效。"));
        form.addRow(button("发送设置建议", [&] { editor.accept(); }, "primary"));
        if (!editor.exec())
            return;
        auto dest = target + ".proposal";
        require(QFileInfo::exists(target) && !QFileInfo::exists(dest) && !QFileInfo(dest).isSymLink(),
                "节点已离开或上次设置仍待处理");
        Json proposal{{"generation", generation},
                      {"workers", cores.value()},
                      {"sender", QSysInfo::machineHostName()}};
        if (!cache.text().trimmed().isEmpty())
            proposal["cache"] = cache.text().trimmed();
        if (start->currentIndex())
            proposal["autoStart"] = start->currentIndex() == 1;
        save(dest, proposal);
        info->setText("等待节点核对设置");
    });
    auto pending = button(
        "核对本机设置",
        [&] {
            require(!watcher.isRunning(), "节点正在执行任务，请稍后操作");
            auto src = file + ".proposal";
            auto proposal = load(src);
            require(member && !QFileInfo(src).isSymLink() && proposal.contains("workers") &&
                        proposal["generation"].toString() == generation,
                    "设置已过期");
            bool accepted = prefs(proposal);
            if (!accepted && QMessageBox::question(&d, "节点设置", "拒绝这次设置并保留本机参数？") !=
                                 QMessageBox::Yes)
                return;
            QFile::remove(src);
            checkText = accepted ? "已应用设置" : "已拒绝设置";
            info->setText(checkText);
        },
        "primary");
    pending->hide();
    auto submit = [&](bool at) {
        auto list = dir.isEmpty() ? selected() : QStringList{dir};
        require(!list.empty(), "请先选择项目");
        for (auto &p : list)
            enqueueShared(share, p, at);
        info->setText(QString("已提交 %1 个任务").arg(list.size()));
    };
    auto check = button("读写检查", [&] {
        auto selected = jobs.currentRow();
        QString project = selected >= 0 ? load(tickets.value(selected))["project"].toString() : dir;
        require(!project.isEmpty(), "双击查看任务或选中一项进行检查");
        auto local = verifyShared(share, project);
        require(QDir().mkpath(folder) && !QFileInfo(request).isSymLink(), "共享目录不可写");
        save(request, {{"id", QUuid::createUuid().toString(QUuid::Id128)},
                       {"project", project},
                       {"generation", load(control)["generation"]},
                       {"at", QDateTime::currentMSecsSinceEpoch()}});
        info->setText(local + "。各在线节点的结果见上表，双击或悬停可查看。");
    });
    check->setToolTip("逐文件只读检查，项目和素材目录用独立临时文件验证写入，结束后移除临时文件。");
    auto dissolve = button("解散集群", [&] {
        require(member, "请先加入计算");
        auto owner = load(control)["owner"].toString();
        require(owner.isEmpty() || owner == QSysInfo::machineHostName(), "请由创建集群的主机解散");
        if (QMessageBox::question(
                &d, "解散共享计算",
                "通知当前同一共享目录的节点退出，未完成工作交回队列。保留任务和源文件。") !=
            QMessageBox::Yes)
            return;
        require(!QFileInfo(control).isSymLink(), "控制文件路径无效");
        save(control, {{"generation", QUuid::createUuid().toString(QUuid::Id128)},
                       {"host", QSysInfo::machineHostName()},
                       {"time", stamp()}});
    });
    layout.addLayout(row({create, invite, propose, pending}));
    layout.addLayout(row({join, leave, dissolve, check,
                          button(
                              "提交选中项目", [&] { submit(false); }, "primary"),
                          button("仅提交空三", [&] { submit(true); })}));
    auto append = [](QTableWidget &table, QStringList values) {
        int n = table.rowCount();
        table.insertRow(n);
        for (int i = 0; i < values.size(); i++) {
            auto item = new QTableWidgetItem(values[i]);
            item->setToolTip(values[i]);
            table.setItem(n, i, item);
        }
    };
    connect(&watcher, &QFutureWatcher<bool>::finished, &d, [&] {
        if (watcher.future().isCanceled())
            return;
        try {
            if (watcher.result())
                info->setText(member ? "已处理一项，继续等待" : "已退出");
        } catch (...) {
            member = false;
            info->setText("共享队列读写失败，已退出");
        }
    });
    auto tick = [&] {
        auto config = load(control);
        auto current = config["generation"].toString();
        auto name = config["name"].toString();
        create->setEnabled(name.isEmpty() && !member && !watcher.isRunning());
        invite->setEnabled(!name.isEmpty() && member &&
                           config["owner"].toString() == QSysInfo::machineHostName());
        d.setWindowTitle("集群设备管理 Beta · " + (name.isEmpty() ? QString("共享计算") : name));
        join->setText("加入计算");
        if (!member && !name.isEmpty()) {
            for (auto ip : QNetworkInterface::allAddresses()) {
                if (ip.protocol() != QAbstractSocket::IPv4Protocol || ip.isLoopback())
                    continue;
                auto pathName = path(folder, "invite-" + ip.toString() + ".json");
                if (!QFileInfo::exists(pathName) || QFileInfo(pathName).isSymLink())
                    continue;
                auto request = load(pathName);
                if (request["generation"].toString() == current &&
                    request["ip"].toString() == ip.toString()) {
                    info->setText("收到集群邀请 · " + name + " · " + ip.toString());
                    join->setText("接受邀请并加入");
                    break;
                }
            }
        }
        if (member && generation != current) {
            member = false;
            stop = true;
            QFile::remove(file);
            info->setText("集群已解散，工作将交回队列。如需继续请重新加入。");
        }
        dissolve->setEnabled(member);
        auto checkRequest = load(request);
        auto checkId = checkRequest["id"].toString();
        auto age = QDateTime::currentMSecsSinceEpoch() - checkRequest["at"].toInteger();
        bool checking = !checkId.isEmpty() && age >= -12000 && age < 120000 &&
                        checkRequest["generation"].toString() == current;
        join->setEnabled(!member && !watcher.isRunning());
        leave->setEnabled(member);
        bool configuring = member && QFileInfo::exists(file + ".proposal");
        pending->setVisible(configuring);
        pending->setEnabled(!watcher.isRunning());
        if (member) {
            if (checking && checkId != lastCheck) {
                lastCheck = checkId;
                try {
                    checkText = verifyShared(share, checkRequest["project"].toString());
                } catch (const std::exception &e) {
                    checkText = "失败 · " + QString::fromUtf8(e.what());
                }
            }
            auto node = sharedNode();
            node["checkId"] = lastCheck;
            node["result"] = checkText;
            node["generation"] = generation;
            save(file, node);
            if (!watcher.isRunning() && !configuring && QApplication::activeModalWidget() == &d)
                watcher.setFuture(QtConcurrent::run(
                    [&, share] { return sharedNext(share, QSysInfo::machineHostName(), &stop); }));
        }
        QString selectedNode = nodes.currentRow() < 0
                                   ? QString()
                                   : nodes.item(nodes.currentRow(), 0)->data(Qt::UserRole).toString();
        nodes.setRowCount(0);
        QString previous = tickets.value(jobs.currentRow());
        jobs.setRowCount(0);
        tickets.clear();
        if (!QDir(folder).exists())
            return;
        for (auto &f : QDir(folder).entryList({"*.node.json", "*.task.json"},
                                              QDir::Files | QDir::NoSymLinks, QDir::Name)) {
            auto data = load(path(folder, f));
            auto text = [&](QString k) { return data[k].toVariant().toString(); };
            if (f.endsWith(".node.json")) {
                if (text("generation") == current &&
                    QDateTime::currentMSecsSinceEpoch() - data["heartbeat"].toInteger() < 12000) {
                    append(nodes, {text("host"), text("ip"), text("version"),
                                   text("workers") + "/" + text("logical"), text("device"),
                                   text("load1"), text("memoryAvailable"), text("gpuFree"),
                                   !checking                    ? "—"
                                   : checkId == text("checkId") ? text("result")
                                                                : "等待节点"});
                    auto record = path(folder, f);
                    nodes.item(nodes.rowCount() - 1, 0)->setData(Qt::UserRole, record);
                    if (selectedNode == record)
                        nodes.selectRow(nodes.rowCount() - 1);
                }
            } else {
                tickets << path(folder, f);
                auto name = text("stage");
                if (name.isEmpty())
                    name = data["atOnly"].toBool() ? "空三" : "完整任务";
                append(jobs, {text("name"), name, text("status"), text("progress") + "%",
                              text("node").isEmpty() ? text("target") : text("node"), text("attempt"),
                              text("message")});
                if (tickets.last() == previous)
                    jobs.selectRow(tickets.size() - 1);
            }
        }
    };
    connect(&timer, &QTimer::timeout, &d, [&] {
        try {
            tick();
        } catch (std::exception &e) {
            member = false;
            info->setText(e.what());
        }
    });
    tick();
    timer.start(1500);
    d.exec();
    timer.stop();
    stop = true;
    watcher.waitForFinished();
    if (QFile::exists(file))
        QFile::remove(file);
    if (!dir.isEmpty())
        showResults();
    refresh();
}
} // namespace mg
