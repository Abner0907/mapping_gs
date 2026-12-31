#include "ui.h"
#include "gcp.h"
#include <QtConcurrent/QtConcurrentRun>
#include <QNetworkProxy>
#include "photocompare.h"
#include "lidar.h"
namespace mg {
// Read the public download catalogue and newsroom. Never evaluate page scripts,
// follow third-party links or send task data to the catalogue service.
QStringList publicNotices(const QByteArray &html, QVariantMap *articles) {
    if (html.size() > 4 * 1024 * 1024)
        return {};
    auto start = html.indexOf("<script id=\"__NEXT_DATA__\"");
    if (start < 0 || (start = html.indexOf('>', start)) < 0)
        return {};
    auto end = html.indexOf("</script>", ++start);
    if (end <= start)
        return {};
    auto doc = QJsonDocument::fromJson(html.mid(start, end - start)).object();
    auto state = doc;
    for (auto key : {"props", "initialState", "page", "data"})
        state = state.value(key).toObject();
    QStringList news;
    for (auto component : state["components_data"].toArray()) {
        auto data = component.toObject();
        for (auto key : {"data", "mediaHubData", "data"})
            data = data.value(key).toObject();
        for (auto v : data["news_reports"].toArray()) {
            auto item = v.toObject();
            auto title = item["title"].toString().simplified();
            auto date = QDate::fromString(item["published_at"].toString().left(10), Qt::ISODate);
            if (title.isEmpty() || title.size() > 150 || !date.isValid())
                continue;
            news << date.toString(Qt::ISODate) + "   DJI · " + title;
            if (articles) {
                auto slug = item["slug"].toString();
                static const QRegularExpression valid("^[A-Za-z0-9_-]{1,160}\\z");
                if (valid.match(slug).hasMatch())
                    articles->insert(news.last(), slug);
            }
            if (news.size() == 32)
                break;
        }
        if (news.size() == 32)
            break;
    }
    for (auto key : {"props", "initialProps", "pageProps", "product", "final_download"})
        doc = doc.value(key).toObject();
    QStringList rows;
    for (auto v : doc.value("softwares").toArray()) {
        auto item = v.toObject();
        auto title = item["name"].toString().simplified();
        auto date = QDate::fromString(item["windows"].toObject()["release_at"].toString(), Qt::ISODate);
        if (title.isEmpty() || title.size() > 150 || !date.isValid() ||
            !item["slug"].toString().startsWith("dji-terra"))
            continue;
        rows << date.toString(Qt::ISODate) + "   " + title;
        if (rows.size() == 32)
            break;
    }
    if (rows.isEmpty())
        rows = news;
    rows.removeDuplicates();
    rows.sort();
    std::reverse(rows.begin(), rows.end());
    return rows;
}
static const QStringList kinds = {"可见光重建", "激光点云 / PLY", "多光谱指数", "热红外测温"};
static QIcon logo() {
    return QApplication::windowIcon();
}
static QString css() {
    return R"css(
 QWidget {font: 13px "Noto Sans CJK SC"; color:#e1e5eb;}
 QMainWindow, QDialog, QMessageBox {background:#1b1c1f;}
 QToolTip {color:#222;background:white;border:1px solid #84909e;padding:5px;}
 #body{background:#101113;} #panel, #top, #bottom {background:#202125;border-radius:0px;}
 #brand {font: italic bold 17px "DejaVu Sans";color:white;letter-spacing:1px;}
 #h1 {font-size:15px;font-weight:bold;color:#f7f8fb;}
 #blue {font-weight:bold;color:#629bff;}
 #fine {font-size:12px;color:#a6b0bd;}
 #status {color:#94deae;font-size:12px;}
 #title {font-size:14px;font-weight:bold;}
 QPushButton,QComboBox,QSpinBox,QDoubleSpinBox,QLineEdit {background:#383b40; border:1px solid #46494f; border-radius:4px; padding:5px 9px;min-height:19px;}
 QPushButton:hover,QComboBox:hover {background:#464c55;border-color:#586579;}
 QPushButton:pressed,QPushButton:checked {background:#254c82;color:#e4f0ff;}
 QLineEdit:focus,QSpinBox:focus,QDoubleSpinBox:focus {border:1px solid #4d88ff;}
 QComboBox QAbstractItemView,QMenu {background:#30343a;color:white;selection-background-color:#245193;padding:4px;}
 QMenu::item {padding:8px 20px;}
 QMenu::item:selected {background:#365780;}
 QPushButton#primary {background:#3877f7;border:1px solid #4482fa;color:#fff;font-weight:bold;padding:7px 10px;}
 QPushButton#primary:hover {background:#4889ff;}
 QPushButton#flat {background:transparent;border:0;padding:5px 7px;}
 QPushButton#flat:hover{background:#393f46;}
 QPushButton#paper,QLineEdit#paper,QComboBox#paper,QPushButton#round {background:#ffffff;color:#29313e;border:1px solid #cfdae0;border-radius:5px;}
 QPushButton#round {font-size:19px;font-weight:bold;min-width:32px;max-width:32px;min-height:32px;padding:0;border-radius:16px;}
 QPushButton#round:hover,QPushButton#paper:hover {background:#e1ebff;}
 QPushButton:disabled,QPushButton#primary:disabled,QCheckBox:disabled {color:#838a93;background:#2b2d31;border-color:#383b40;}
 QListWidget,QListView,QPlainTextEdit,QTableWidget {background:#202225;border:1px solid #34383d;outline:none;selection-background-color:#283f62;}
 QListWidget::item {padding:5px;border-bottom:1px solid #393c40;}
 QListWidget::item:selected {color:#ffffff;background:#2a4164;border-left:3px solid #508bff;}
 QListWidget::item:hover {background:#343d4c;}
 QScrollArea {border:0;background:transparent;}
 QHeaderView::section,QTableCornerButton::section{background:#34383d;color:#f3f5fa;border:1px solid #41464d;padding:5px;}
 QLabel#summary{color:#dbe6f4;padding:5px;}
 QScrollBar:vertical {width:7px;background:#24272b;}
 QScrollBar::handle:vertical {background:#575c64;min-height:36px;border-radius:3px;}
 QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
 QTabWidget::pane {border:none;}
 QTabBar::tab {padding:9px 11px;border-bottom:2px solid #35383c;color:#b0b6c0;}
 QTabBar::tab:selected {color:#689eff;border-bottom:2px solid #4b8aff;}
 QGroupBox {margin-top:11px;padding-top:12px;font-weight:bold;border:1px solid #3d4248;border-radius:4px;}
 QGroupBox::title {subcontrol-origin:margin;left:9px;padding:0px 5px;color:#e3e9f4;}
 QCheckBox {spacing:8px;min-height:23px;}
 QCheckBox::indicator{height:15px;width:15px;}
 QProgressBar{border:0;border-radius:2px;background:#42474e;max-height:5px;}
 QProgressBar::chunk {background:#4583fc;}
 QSplitter::handle {background:#121417;}
 #top,#bottom{background:#151619;}
 #card {background:#292a2e;border-radius:5px;}
 QPushButton#fold {text-align:left;font-size:14px;font-weight:bold;border:none;background:transparent; padding:7px 5px;}
 QPushButton#fold:hover {color:#87b8ff;}
 QPushButton#link {color:#609fff;border:none;background:transparent;padding:3px;}
 QPushButton#link:hover {color:#aaccff;}
 QPushButton#choose {background:#37393e;border:1px solid #414349;padding:7px;}
 QPushButton#choose:hover {background:#464a50;}
 QPushButton#tile {min-height:146px;max-height:146px;min-width:146px;max-width:146px;padding:0px;background:#2e3035;border:1px solid #3b3e43;border-radius:6px;}
 QPushButton#tile:hover,QPushButton#tile:focus {background:#243853;border-color:#4a91ff;}
 QPushButton#viewChoice{background:#fcfcfd;color:#2a2d31;border-radius:0;border:0;padding:7px 4px;font-weight:bold;}
 QPushButton#viewChoice:checked {background:#287aff;color:white;}
 QPushButton#viewChoice:disabled{color:#9a9da4;background:#ececef;}
 QPushButton#viewChoice:hover:!checked{background:#e0eaff;}
 QComboBox:disabled,QDoubleSpinBox:disabled{color:#898b91;background:#292a2e;}
 QPushButton#primary {background:#2676f6;border:none;font-weight:normal;font-size:14px;min-height:24px;}
 QTabBar#tasks::tab{font-size:14px;font-weight:bold;padding:8px 12px;}
 QListWidget#projects{border:0;}
 QListWidget#projects::item{padding:8px 9px;background:#292a2e;border:1px solid #292a2e;border-radius:5px;}
 QListWidget#projects::item:selected{background:#23344d;border-color:#418bff;}
 QListWidget#projects::item:hover{border-color:#568bd6;}
 QToolButton{color:white;}
 )css";
}
Window::Window(QString root) : workspace(root) {
    setWindowTitle("Mapping GS " + QCoreApplication::applicationVersion() + "  ·  测绘与三维重建");
    setWindowIcon(logo());
    setAcceptDrops(true);
    setMinimumSize(1040, 680);
    resize(1370, 840);
    setStyleSheet(css());
    require(QDir().mkpath(workspace), "任务库不可写 " + workspace);
    auto *body = new QWidget;
    body->setObjectName("body");
    setCentralWidget(body);
    auto *outer = new QVBoxLayout(body);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(1);
    auto *header = new QWidget;
    header->setObjectName("top");
    outer->addWidget(header);
    auto *line = new QHBoxLayout(header);
    line->setContentsMargins(12, 4, 10, 4);
    brand = new QWidget;
    auto homeLogo = new QHBoxLayout(brand);
    homeLogo->setContentsMargins(0, 0, 0, 0);
    auto icon = new QLabel;
    icon->setPixmap(logo().pixmap(29, 29));
    homeLogo->addWidget(icon);
    homeLogo->addWidget(label("MAPPING GS", "brand"));
    homeLogo->addWidget(label(QCoreApplication::applicationVersion(), "fine"));
    line->addWidget(brand);
    line->addSpacing(14);
    back = glyph("back", "返回任务库", [this] { leave(); });
    back->hide();
    line->addWidget(back);
    heading = label("", "title");
    line->addWidget(heading);
    initHeader(line);
    line->addStretch();
    badge = label("", "fine");
    line->addWidget(badge);
    line->addWidget(projectActions);
    auto messageCenter = [this](bool official) {
        QDialog box(this);
        box.setWindowTitle(uiText("消息中心"));
        box.resize(730, 460);
        QVBoxLayout body(&box);
        QLineEdit query;
        query.setPlaceholderText(uiText("搜索项目、时间或错误"));
        QListWidget messages;
        messages.setWordWrap(true);
        messages.setSpacing(6);
        QTabWidget tabs;
        QWidget local, enterprise;
        QVBoxLayout notices(&local), publications(&enterprise);
        tabs.addTab(&local, uiText("本机重建"));
        tabs.addTab(&enterprise, uiText("官方公告"));
        tabs.setCurrentIndex(official ? 1 : 0);
        body.addWidget(&tabs);
        notices.addWidget(&query);
        notices.addWidget(&messages);
        publications.addWidget(label(uiText("官方公告"), "h1"));
        QLineEdit search;
        search.setPlaceholderText(uiText("搜索公告"));
        search.setClearButtonEnabled(true);
        QCheckBox unread(uiText("仅看未读")), automatic(uiText("打开时刷新"));
        automatic.setChecked(QSettings().value("notices/refresh", false).toBool());
        auto category = choices(uiItems({"全部消息", "版本公告", "新闻与活动"}));
        publications.addLayout(row({category, &search, &unread, &automatic}));
        connect(&automatic, &QCheckBox::toggled, &box,
                [](bool checked) { QSettings().setValue("notices/refresh", checked); });
        QListWidget updates;
        updates.setWordWrap(true);
        QNetworkAccessManager network;
        int pendingFeeds = 0, failedFeeds = 0;
        QLabel summary;
        auto catalogue = [] {
            return QSettings().value("notices/catalogue").toStringList() +
                   QSettings().value("notices/news").toStringList();
        };
        auto render = [&] {
            updates.clear();
            auto seen = QSettings().value("notices/read").toStringList();
            auto all = catalogue();
            int pending = 0;
            for (auto &title : all) {
                bool news = title.contains("   DJI · ");
                if (!seen.contains(title))
                    ++pending;
                if ((unread.isChecked() && seen.contains(title)) ||
                    (category->currentIndex() && category->currentIndex() != (news ? 2 : 1)) ||
                    !title.contains(search.text().trimmed(), Qt::CaseInsensitive))
                    continue;
                auto row = new QListWidgetItem(title, &updates);
                QFont style = row->font();
                style.setBold(!seen.contains(title));
                row->setFont(style);
            }
            tabs.setTabText(1,
                            uiText("官方公告") + (pending ? QString(" (%1)").arg(pending) : QString{}));
            summary.setText(!all.empty() ? uiText("上次同步") + "  " +
                                               QSettings().value("notices/date").toString()
                                         : uiText("暂无公告缓存"));
        };
        render();
        connect(&search, &QLineEdit::textChanged, &box, render);
        connect(category, &QComboBox::currentIndexChanged, &box, render);
        connect(&unread, &QCheckBox::toggled, &box, render);
        connect(&updates, &QListWidget::itemClicked, &updates, [&](QListWidgetItem *item) {
            auto seen = QSettings().value("notices/read").toStringList();
            seen.removeAll(item->text());
            seen.prepend(item->text());
            QSettings().setValue("notices/read", seen.mid(0, 120));
            const auto title = item->text();
            QTimer::singleShot(0, &updates, render);
            if (QSettings().value("offline").toBool())
                return;
            QString url = "https://enterprise.dji.com/cn/dji-terra/downloads";
            if (title.contains("   DJI · ")) {
                url = "https://www.dji.com/cn/mobile/media-center";
                auto slug = QSettings().value("notices/articles").toMap().value(title).toString();
                if (QRegularExpression("^[A-Za-z0-9_-]{1,160}\\z").match(slug).hasMatch())
                    url += "/announcements/" + slug;
            }
            QDesktopServices::openUrl(QUrl(url));
        });
        auto refresh = button("刷新官方公告", [&] {
            require(!QSettings().value("offline").toBool(), "请先关闭离线模式");
            if (pendingFeeds)
                return;
            pendingFeeds = 2;
            failedFeeds = 0;
            summary.setText(uiText("正在同步"));
            auto fetch = [&](QString key, QString url) {
                QNetworkRequest get{QUrl(url)};
                get.setTransferTimeout(15000);
                get.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                                 QNetworkRequest::SameOriginRedirectPolicy);
                auto request = network.get(get);
                connect(request, &QNetworkReply::readyRead, &updates, [request] {
                    if (request->bytesAvailable() > 4 * 1024 * 1024)
                        request->abort();
                });
                connect(request, &QNetworkReply::finished, &updates, [&, key, request] {
                    QVariantMap articles;
                    auto rows = request->error() == QNetworkReply::NoError
                                    ? publicNotices(request->readAll(), &articles)
                                    : QStringList{};
                    request->deleteLater();
                    if (rows.isEmpty())
                        ++failedFeeds;
                    else
                        QSettings().setValue(key, rows);
                    if (!rows.empty() && key == "notices/news")
                        QSettings().setValue("notices/articles", articles);
                    if (--pendingFeeds)
                        return;
                    if (!failedFeeds)
                        QSettings().setValue("notices/date",
                                             QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm"));
                    render();
                    if (failedFeeds)
                        summary.setText(uiText("同步失败，保留本地缓存"));
                });
            };
            fetch("notices/catalogue", "https://enterprise.dji.com/cn/dji-terra/downloads");
            fetch("notices/news", "https://www.dji.com/cn/mobile/media-center");
        });
        if (automatic.isChecked() && !QSettings().value("offline").toBool())
            QTimer::singleShot(0, refresh, &QPushButton::click);
        publications.addLayout(row({refresh,
                                    button("全部已读",
                                           [&] {
                                               QSettings().setValue("notices/read", catalogue());
                                               render();
                                           }),
                                    &summary}));
        publications.addWidget(&updates, 1);
        publications.addWidget(label(uiText("点击条目在浏览器中查看 DJI 公开信息")));
        auto link = [&](QString name, QString url) {
            auto open = button(name, [url] {
                require(!QSettings().value("offline").toBool(), "请先关闭离线模式");
                require(QDesktopServices::openUrl(QUrl(url)), "未能打开浏览器");
            });
            open->setToolTip(url);
            publications.addWidget(open);
        };
        link("DJI Terra · " + uiText("版本公告"),
             "https://terra.dji.com/user-manual/cn/release-notes/release-notes-current.html");
        link("DJI Terra · " + uiText("下载中心"), "https://enterprise.dji.com/cn/dji-terra/downloads");
        link("DJI · " + uiText("新闻与活动"), "https://www.dji.com/cn/newsroom");

        for (auto entry : QSettings().value("localNotices").toList()) {
            auto data = entry.toMap();
            auto item = new QListWidgetItem(data["text"].toString(), &messages);
            item->setData(Qt::UserRole, data["project"]);
            if (data["state"].toString() == "失败")
                item->setForeground(QColor("#cc513b"));
        }
        if (!messages.count())
            notices.addWidget(label("本机尚无重建消息"));
        connect(&query, &QLineEdit::textChanged, &box, [&](QString q) {
            for (int i = 0; i < messages.count(); i++)
                messages.item(i)->setHidden(!messages.item(i)->text().contains(q, Qt::CaseInsensitive));
        });
        auto visit = [&] {
            auto item = messages.currentItem();
            require(item && !item->isHidden(), "请选择一条消息");
            QString project = item->data(Qt::UserRole).toString();
            require(QFileInfo::exists(path(project, "project.json")), "该项目已移动");
            open(project);
            box.accept();
        };
        connect(&messages, &QListWidget::itemDoubleClicked, &box, [&] { guarded(&box, visit); });
        notices.addWidget(button("打开项目", visit));
        body.addWidget(button("关闭", [&] { box.accept(); }));
        box.exec();
    };
    line->addWidget(glyph("messages", "消息中心", [messageCenter] { messageCenter(false); }));
    line->addWidget(glyph("server", "集群设备管理 Beta · 共享队列", [this] { shared(); }));
    line->addWidget(glyph("settings", "偏好设置", [this] { prefs(); }));
    auto showHelp = [this] {
        auto f = QCoreApplication::applicationDirPath() + "/../README.md";
        if (!QFileInfo::exists(f))
            f = QCoreApplication::applicationDirPath() + "/README.md";
        if (!QFileInfo::exists(f))
            f = QCoreApplication::applicationDirPath() + "/../share/doc/mapping-gs/README.md";
        if (!QFileInfo::exists(f))
            f = QDir::current().filePath("README.md");
        QDialog help(this);
        help.setWindowTitle(uiText("使用帮助与诊断"));
        help.resize(770, 600);
        QVBoxLayout layout(&help);
        QLineEdit query;
        query.setPlaceholderText(uiText("搜索问题、操作或设备信息"));
        query.setClearButtonEnabled(true);
        QListWidget list;
        layout.addWidget(&query);
        layout.addWidget(&list);
        QStringList entries{
            "关于 Mapping GS " + QCoreApplication::applicationVersion() + " · "
            "隐私说明\n测绘和训练在本地运行。联网底图会向所选服务发送瓦片坐标，偏好设置可关闭。不自"
            "动上传航片或模型。",
            "拍摄点近似共线？\n先核对 POS 和焦距，跨航带任务可选择 RootSIFT "
            "并打开联合平差。真正的单一直线航带需补充旁向覆盖或像控点。",
            "如何检查 CUDA "
            "加速？\n在重建参数中选择自动或指定显卡，核对报告的训练后端和三维图层左上角。",
            "找不到 CUDA 设备？\n选择下方「检查显卡和驱动」。系统识别失败时先检查驱动安装，"
            "能识别但内核加载失败时核对编译架构。可暂时选择仅 CPU。",
            "显存不足或瓦片列表过大？\n先完成空三，缩小兴趣区域，降低训练质量或保留率。",
            "如何恢复训练？\n保留项目的 "
            ".temp，使用相同的影像、空三、范围、训练分辨率和迭代次数重新提交。",
            "空三无法定位？\n检查连续影像重叠、视差、对焦和焦距与长边之比。可尝试高特征点密度。",
            "坐标单位是 u？\n使用三个不共线控制点、有效 POS，或刺两个端点并填入已知距离。",
            "点云怎么融合？\n在可见光任务选择与空三同投影、同高程基准的已解算 LAS。核对覆盖范围。",
            "怎样测温？\n导入 DJI R-JPEG 或标定单波段 "
            "TIFF，进入温度图层。点、折线和面积工具可生成读数并导出 "
            "PDF 或 XLSX。",
            "如何核对成果？\nF4 切换图层，在成果页查看质量报告或打开本次输出目录。Ctrl + Alt + L "
            "打开日志目录。"};
        entries << "本机设备\n" + deviceLabel(0) + "   " + QString::fromStdString(hardware().error);
        for (auto &entry : entries)
            list.addItem(entry);
        list.setWordWrap(true);
        list.setSpacing(5);
        connect(&query, &QLineEdit::textChanged, &help, [&](QString text) {
            for (int i = 0; i < list.count(); ++i)
                list.item(i)->setHidden(!list.item(i)->text().contains(text, Qt::CaseInsensitive));
        });
        layout.addWidget(button("检查显卡和驱动", [&] {
            QDialog diag(&help);
            diag.setWindowTitle(uiText("显卡和驱动检查"));
            diag.resize(640, 360);
            QVBoxLayout box(&diag);
            QPlainTextEdit details;
            details.setReadOnly(true);
            box.addWidget(&details);
            auto &probe = hardware();
            for (auto &c : probe.cards)
                details.appendPlainText(
                    QString("%1    %2 MiB    内核加载成功").arg(deviceLabel(c.id + 2)).arg(c.memoryMiB));
            if (!probe.error.empty())
                details.appendPlainText("CUDA 探测信息    " + QString::fromStdString(probe.error));
            QProcess smi;
            QString program = QStandardPaths::findExecutable("nvidia-smi");
            if (program.isEmpty()) {
                details.appendPlainText("找不到 nvidia-smi。请核对 NVIDIA 驱动工具和 PATH。");
            } else {
                details.appendPlainText("正在查询系统驱动…");
                connect(&smi, &QProcess::finished, &diag, [&](int code, QProcess::ExitStatus status) {
                    if (code || status != QProcess::NormalExit) {
                        details.appendPlainText("驱动查询失败。检查显卡权限和内核模块，重启后再检测。");
                        details.appendPlainText(QString::fromLocal8Bit(smi.readAllStandardError()));
                        return;
                    }
                    details.appendPlainText("显卡名称，驱动版本，显存总量，可用显存");
                    details.appendPlainText(QString::fromLocal8Bit(smi.readAllStandardOutput()));
                    if (probe.cards.empty())
                        details.appendPlainText("驱动可用，当前程序未加载 GPU。请核对 CUDA 构建选项、"
                                                "驱动兼容性和显卡架构。可先在设置中切换为仅 CPU。");
                });
                connect(&smi, &QProcess::errorOccurred, &diag, [&](QProcess::ProcessError) {
                    details.appendPlainText("驱动查询进程异常。请在终端运行 nvidia-smi 复核。");
                });
                smi.start(program, {"--query-gpu=name,driver_version,memory.total,memory.free",
                                    "--format=csv,noheader"});
            }
            box.addWidget(button("关闭", [&] { diag.accept(); }));
            diag.exec();
            if (smi.state() != QProcess::NotRunning) {
                smi.kill();
                smi.waitForFinished(1000);
            }
        }));
        layout.addWidget(button("打开完整使用说明", [f] {
            require(QFileInfo::exists(f) && QDesktopServices::openUrl(QUrl::fromLocalFile(f)),
                    "无法打开 README.md");
        }));
        layout.addWidget(button("异常报告与日志", [this] { reports(); }));
        layout.addWidget(button("大疆智图在线用户手册", [] {
            QDesktopServices::openUrl(
                QUrl("https://terra.dji.com/user-manual/cn/visible-light-reconstruction/"
                     "reconstruction-operation.html"));
        }));
        layout.addWidget(button("打开 DJI 在线技术支持", [&help] {
            require(QDesktopServices::openUrl(QUrl("https://www.dji.com/cn/support")),
                    "系统浏览器未能打开支持网页");
        }));
        help.exec();
    };
    line->addWidget(button("异常报告", [this] { reports(); }, "flat"));
    line->addWidget(glyph("help", "使用帮助", showHelp));
    line->addWidget(glyph("user", "用户中心", [this, messageCenter, showHelp] {
        QDialog panel(this, Qt::Popup);
        QVBoxLayout layout(&panel);
        layout.setContentsMargins(18, 20, 18, 20);
        layout.addWidget(label("用户中心", "h1"));
        layout.addWidget(label("Mapping GS  " + QCoreApplication::applicationVersion(), "fine"));
        int pending = 0;
        auto read = QSettings().value("notices/read").toStringList();
        for (const auto key : {"notices/catalogue", "notices/news"})
            for (auto item : QSettings().value(key).toStringList())
                if (!read.contains(item))
                    ++pending;
        layout.addWidget(
            button(uiText("消息中心") + (pending ? QString("  (%1)").arg(pending) : QString{}),
                   [&] { panel.done(1); }));
        layout.addWidget(button("偏好设置", [&] { panel.done(2); }));
        layout.addWidget(button("使用帮助与诊断", [&] { panel.done(3); }));
        layout.addStretch();
        layout.addWidget(button("关闭", [&] { panel.reject(); }));
        panel.resize(320, std::max(330, height() - 58));
        panel.move(mapToGlobal(QPoint(width() - panel.width(), 58)));
        switch (panel.exec()) {
        case 1:
            messageCenter(true);
            break;
        case 2:
            prefs();
            break;
        case 3:
            showHelp();
            break;
        }
    }));
    toggle = button(
        "◀",
        [this] {
            sidebar->setVisible(!sidebar->isVisible());
            toggle->setText(sidebar->isVisible() == dir.isEmpty() ? "«" : "»");
        },
        "flat");
    line->addWidget(toggle);
    split = new QSplitter;
    split->setHandleWidth(2);
    outer->addWidget(split, 1);
    panes = new QStackedWidget;
    sidebar = panes;
    panes->setMinimumWidth(354);
    panes->setMaximumWidth(485);
    homeBar = library();
    editBar = editor();
    panes->addWidget(homeBar);
    panes->addWidget(editBar);
    split->addWidget(panes);
    auto *right = new QSplitter(Qt::Vertical);
    right->setChildrenCollapsible(false);
    split->addWidget(right);
    stage = new QStackedWidget;
    map = new Map;
    stage->addWidget(map);
    stage->addWidget(viewport());
    auto canvas = new QWidget;
    auto stack = new QGridLayout(canvas);
    stack->setContentsMargins(0, 0, 0, 0);
    stack->addWidget(stage, 0, 0);
    right->addWidget(canvas);
    initNavigation();
    stack->addWidget(nav, 0, 0, Qt::AlignTop | Qt::AlignRight);
    logs = new QPlainTextEdit;
    logs->setReadOnly(true);
    logs->setMaximumBlockCount(4000);
    logs->setPlaceholderText("提交任务后显示预检、执行阶段和异常记录");
    logPanel = new QWidget;
    auto logLayout = new QVBoxLayout(logPanel);
    logLayout->setContentsMargins(0, 0, 0, 0);
    logSearch = new QLineEdit;
    logSearch->setClearButtonEnabled(true);
    logSearch->setPlaceholderText(uiText("查找项目、阶段、信息或错误码"));
    logState = choices({"全部状态", "进行中", "已完成", "已停止", "失败"});
    logLayout->addLayout(row(
        {logSearch, logState, button("问题详情", [this] {
             auto text = logs->textCursor().block().text();
             if (text.isEmpty())
                 text = logs->toPlainText().section('\n', -1);
             QString tip = "检查所选素材和目录写入权限，核对项目设置与质量报告。";
             if (text.contains("共线") || text.contains("重叠") || text.contains("空三"))
                 tip = "核对定位照片数量，打开 EXIF 焦距和联合平差。对多航带选择 "
                       "RootSIFT，检查相邻航带重叠与 POS 列。";
             if (text.contains("CUDA") || text.contains("显存"))
                 tip = "偏好设置查看可用显卡。降低质量、缩小 ROI 或选择自动后端后重试。";
             if (text.contains("PPK") || text.contains("MRK"))
                 tip = "核对基站与机载观测时间范围以及 MRK 照片名。先用检查模式查看每次曝光的解状态。";
             QMessageBox::information(this, "所选行与建议", text + "\n\n" + tip);
         })}));
    logLayout->addWidget(logs);
    right->addWidget(logPanel);
    logPanel->hide();
    connect(logSearch, &QLineEdit::textChanged, this, [this] { filterLogs(); });
    connect(logState, &QComboBox::currentIndexChanged, this, [this] { filterLogs(); });
    right->setStretchFactor(0, 5);
    right->setStretchFactor(1, 1);
    right->setSizes({600, 160});
    split->setChildrenCollapsible(false);
    split->setSizes({360, 1010});
    split->setStretchFactor(1, 1);
    auto *foot = new QWidget;
    foot->setObjectName("bottom");
    outer->addWidget(foot);
    auto *footer = new QHBoxLayout(foot);
    footer->setContentsMargins(12, 2, 8, 2);
    status = label("● 本机就绪", "status");
    hint = label("双击打开任务   ·   Ctrl + N 新建项目", "fine");
    footer->addWidget(button("重建管理", [this] { manager(); }, "flat"));
    footer->addWidget(
        button("执行记录  ⌃", [this] { logPanel->setVisible(logPanel->isHidden()); }, "flat"));
    footer->addWidget(status);
    footer->addSpacing(12);
    footer->addWidget(hint, 1);
    hint->setMinimumWidth(50);
    hint->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    progress = new QProgressBar;
    progress->setFixedWidth(160);
    progress->setTextVisible(false);
    progress->setValue(0);
    footer->addWidget(progress);
    halt = button(
        "停止当前",
        [this] {
            cancel = true;
            halt->setEnabled(false);
        },
        "flat");
    halt->hide();
    footer->addWidget(halt);
    coordinates = button(
        "坐标系",
        [this] {
            sections["坐标与采样"]->setChecked(true);
            sidebar->show();
            options->ensureWidgetVisible(controls["epsg"]);
        },
        "flat");
    coordinates->hide();
    footer->addWidget(coordinates);
    footer->addWidget(button(
        "使用咨询",
        [this, showHelp] {
            QDialog d(this);
            d.setWindowTitle("使用咨询 · 离线帮助与本机模型");
            d.resize(550, 475);
            QVBoxLayout layout(&d);
            QTextBrowser history;
            history.setPlainText("本机帮助 · 关闭窗口后仍可继续本次会话，退出程序时清除。");
            if (!helpHistory.isEmpty())
                history.setHtml(helpHistory);
            QCheckBox ai(uiText("本机模型"));
            QLineEdit model;
            model.setText(helpModel);
            model.setPlaceholderText(uiText("本机模型名"));
            model.setEnabled(false);
            connect(&ai, &QCheckBox::toggled, &model, &QWidget::setEnabled);
            ai.setToolTip("可选。需本机在 127.0.0.1 端口 11434 "
                          "提供对话接口。向本机发送当前问题及最近六轮本机模型对话。");
            QNetworkAccessManager local;
            local.setProxy(QNetworkProxy::NoProxy);
            QLineEdit question;
            question.setObjectName("helpQuestion");
            question.setText(helpDraft);
            ai.setChecked(helpUseModel);
            connect(&ai, &QCheckBox::toggled, &d, [this](bool value) { helpUseModel = value; });
            question.setPlaceholderText(uiText("输入问题，按回车发送"));
            QString root = dir.isEmpty() ? selected().value(0) : dir;
            auto reply = [&] {
                auto q = question.text().trimmed();
                if (q.isEmpty() || !question.isEnabled())
                    return;
                if (ai.isChecked()) {
                    require(!model.text().trimmed().isEmpty(), "请输入已在本机部署的模型名");
                    QNetworkRequest request(QUrl("http://127.0.0.1:11434/api/chat"));
                    request.setTransferTimeout(90000);
                    request.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                                         QNetworkRequest::ManualRedirectPolicy);
                    request.setHeader(QNetworkRequest::ContentTypeHeader, "application/json");
                    Json payload{
                        {"model", model.text().trimmed()},
                        {"stream", false},
                        {"messages",
                         Array{
                             Json{{"role", "system"},
                                  {"content",
                                   "你是 Mapping GS 测绘操作助手。请使用简体中文。左键平移，中键或 Alt "
                                   "加左键旋转。导入原片后先空三，再选择高斯泼溅并开始重建。不了解的功能"
                                   "应说明不确定。"}},
                             Json{{"role", "user"}, {"content", q}}}}};
                    auto queries = payload["messages"].toArray();
                    auto latest = queries.takeAt(1);
                    if (model.text().trimmed() != helpModel)
                        helpTurns = {};
                    helpModel = model.text().trimmed();
                    for (auto turn : helpTurns)
                        queries.append(turn);
                    queries.append(latest);
                    payload["messages"] = queries;
                    auto response =
                        local.post(request, QJsonDocument(payload).toJson(QJsonDocument::Compact));
                    history.append("<b>我</b>　" + q.toHtmlEscaped());
                    question.clear();
                    question.setEnabled(false);
                    connect(response, &QNetworkReply::finished, &question, [&, response, latest] {
                        auto reply = QJsonDocument::fromJson(response->readAll())
                                         .object()["message"]
                                         .toObject()["content"]
                                         .toString();
                        if (response->error() != QNetworkReply::NoError || reply.isEmpty())
                            reply = "未收到本机模型答复。请检查服务和模型名，或取消勾选后使用离线帮助。";
                        else {
                            helpTurns.append(latest);
                            helpTurns.append(Json{{"role", "assistant"}, {"content", reply.left(8192)}});
                            while (helpTurns.size() > 12)
                                helpTurns.removeFirst();
                        }
                        history.append("<b>本机模型</b>　" +
                                       reply.toHtmlEscaped().replace("\n", "<br>"));
                        question.setEnabled(true);
                        question.setFocus();
                        response->deleteLater();
                    });
                    return;
                }
                QString result;
                auto has = [&](QString pattern) {
                    return q.contains(
                        QRegularExpression(pattern, QRegularExpression::CaseInsensitiveOption));
                };
                if (has("旋转|拖动|平移|鼠标|LAS|LAZ"))
                    result =
                        "先选 LAS 或 LAZ 的三维图层。按住中键或 Alt "
                        "加左键拖动旋转。也可选「拖动旋转」后左键拖动，Shift 加左键平移，滚轮缩放。";
                else if (has("边缘|缺口|空洞|散点|模糊|航带"))
                    result = "在高斯泼溅中打开航带边缘优化，选高或极高。重建后打开航片视角的覆盖检查。红"
                             "区若缺少第二视角，补拍覆盖外围的交叉航带。黄区需检查对焦、曝光和空三。";
                else if (has("显卡|cuda|gpu|加速|驱动"))
                    result = deviceLabel(0) + "。选择预览可先检查几何，高和极高用于正式训练。质量报告中"
                                              "核对训练后端和回退原因。";
                else if (has("ppk|基站|MRK|浮点解|固定解"))
                    result = "在可见光项目进入照片 POS · 本地 PPK "
                             "设置。按照片目录选择基站文件、星历和机载数据目录，开始解算。存在浮点解或未"
                             "覆盖照片时保留原 POS。";
                else if (has("航点|朝向|巡检|变焦"))
                    result = "在精细化巡检中选择航点，勾选相机朝向目标点或关闭后设置偏航和俯仰。M300 "
                             "RTK 搭配 H20 时可在仿真中设定焦距。导出前检查间距和设备限制。";
                else if (has("处方|施药|植保|喷洒"))
                    result = "应用中圈定地块、标记障碍和缓冲带。按 F6 "
                             "切换处方图，检查各档用量和行距后生成航线并核对停喷接驳、绕行及单独分组。";
                else if (has("温度|测温|红外"))
                    result =
                        "热红外任务支持 DJI R-JPEG 和已标定的单波段 "
                        "TIFF。照片测温可载入同幅面可见光并保存多套材质。已补偿的温度不要重复修正。";
                else if (has("失败|报错|异常|状态|卡住|诊断")) {
                    result = root.isEmpty()
                                 ? "先单选任务。可在重建管理中查看最近状态。"
                                 : "所选项目  " + load(path(root, "project.json"))["name"].toString() +
                                       "  " + state.value(root, "无本次运行记录") + "  " +
                                       phase.value(root);
                    result += "。打开帮助与诊断里的异常报告与日志，查看失败阶段。可预览、另存摘要后离线"
                              "交给支持人员。";
                } else if (has("空三|定位|精度|pos|rtk"))
                    result = "新建可见光任务，导入照片或目录，核对照片 POS "
                             "和相机内参。先执行空三，查看重投影和检查点误差，再选择成果类型开始重建。";
                else if (has("任务|迁移|存储|目录|缓存|导出"))
                    result = "选择任务，更多 → 迁移项目，或在项目的处理面板更改存储位置。Ctrl+Alt+F "
                             "打开成果目录。迁移保留原项目，外部原片仍在原位置。";
                else if (has("重建|高斯|gs|三维|开始"))
                    result = "新建项目 → 可见光 → 选择照片文件夹 → 预处理（空三） → 高斯泼溅 → "
                             "选择质量与格式 → 开始重建。成果中选择高斯图层。";
                else
                    result = "本地帮助未匹配到问题。可换用空三、边缘缺口、显卡、测温等关键词，或打开帮助"
                             "与诊断。";
                history.append("<p><b>我</b>　" + q.toHtmlEscaped() + "</p><p><b>本机帮助</b>　" +
                               result.toHtmlEscaped() + "</p>");
                question.clear();
            };
            layout.addWidget(&history);
            layout.addLayout(row({&ai, &model}));
            layout.addLayout(row({&question, button("发送", reply, "primary"), button("清除对话", [&] {
                                      if (!question.isEnabled())
                                          return;
                                      history.clear();
                                      helpTurns = {};
                                      question.clear();
                                  })}));
            layout.addWidget(button("帮助与诊断 · 报告与日志", showHelp));
            for (auto *b : d.findChildren<QPushButton *>())
                b->setAutoDefault(false);
            connect(&question, &QLineEdit::returnPressed, &d, [&] { guarded(&d, reply); });
            question.setMaxLength(4096);
            question.setFocus();
            d.exec();
            helpHistory = history.toHtml();
            helpDraft = question.text();
        },
        "flat"));
    connect(&watcher, &QFutureWatcher<QString>::finished, this, [this] {
        auto done = active;
        QString err = watcher.result();
        active.clear();
        halt->hide();
        state[done] = err.isEmpty() ? "完成" : err == "已停止" ? "已停止" : "失败";
        phase[done] = err.isEmpty() ? "重建完成" : err;
        log(phase[done], done);
        if (!qApp->property("isolated").toBool()) {
            QSettings settings;
            auto notices = settings.value("localNotices").toList();
            notices.prepend(QVariantMap{
                {"project", done},
                {"state", state[done]},
                {"text", stamp() + "   " + activeName + "   " + state[done] + "\n" + phase[done]}});
            settings.setValue("localNotices", notices.mid(0, 200));
        }
        if (!err.isEmpty()) {
            logState->setCurrentIndex(0);
            logSearch->clear();
            logPanel->show();
        }
        status->setText(err.isEmpty() ? "● 已完成" : "● " + state[done]);
        progress->setValue(err.isEmpty() ? 100 : 0);
        if (dir == done && err.isEmpty())
            guarded(this, [this] { showResults(); });
        refresh();
        process();
    });
    refresh();
}
Window::~Window() {
    cancel = true;
    watcher.waitForFinished();
}
QWidget *Window::library() {
    auto w = new QWidget;
    w->setObjectName("panel");
    auto l = new QVBoxLayout(w);
    l->setContentsMargins(11, 6, 11, 12);
    l->setSpacing(10);
    tasks = new QTabBar;
    tasks->setObjectName("tasks");
    tasks->addTab(uiText("重建任务"));
    tasks->addTab(uiText("航线任务"));
    auto head = row({tasks});
    connect(tasks, &QTabBar::currentChanged, this, [this](int) { refresh(); });
    head->addStretch();
    head->addWidget(glyph("import", "导入任务", [this] { libraryAction("导入"); }));
    l->addLayout(head);
    filter = choices(uiItems(QStringList{"全部类型"} + kinds));
    order = choices(uiItems({"修改时间", "创建时间", "名称排序"}));
    l->addLayout(row({filter, order}));
    search = new QLineEdit;
    search->setPlaceholderText(uiText("搜索项目"));
    search->setClearButtonEnabled(true);
    l->addWidget(search);
    projects = new QListWidget;
    projects->setObjectName("projects");
    projects->setSpacing(4);
    projects->setSelectionMode(QAbstractItemView::ExtendedSelection);
    projects->setWordWrap(true);
    projects->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    l->addWidget(projects, 1);
    connect(search, &QLineEdit::textChanged, this, [this] { refresh(); });
    for (auto b : {filter, order})
        connect(b, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(projects, &QListWidget::itemDoubleClicked, this, [this](auto item) {
        QString folder = item->data(Qt::UserRole).toString();
        guarded(this, [&] {
            if (tasks->currentIndex())
                openPlan();
            else
                enter(folder);
        });
    });
    connect(projects, &QListWidget::currentItemChanged, this, [this](auto item) {
        if (!item || !map || !dir.isEmpty())
            return;
        map->pins.clear();
        auto data = load(path(item->data(Qt::UserRole).toString(), "project.json"));
        for (auto p : data["pos"].toObject()) {
            auto v = vec(p);
            map->pins.append(QPointF(v[0], v[1]));
        }
        if (!map->pins.isEmpty())
            map->home();
        else
            map->update();
    });
    auto more = new QPushButton(uiText("更多"));
    auto menu = new QMenu(more);
    more->setMenu(menu);
    for (auto name : {"重命名", "复制项目", "迁移项目", "导出任务包", "转交编辑", "打开目录",
                      "清理空三和训练缓存", "移入回收站"})
        menu->addAction(uiText(name), this,
                        [this, name] { guarded(this, [&] { libraryAction(name); }); });
    projects->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(projects, &QWidget::customContextMenuRequested, this,
            [=](QPoint p) { menu->exec(projects->mapToGlobal(p)); });
    auto actions = row({});
    for (auto pair : QList<QPair<QString, QString>>{{"folder", "打开目录"},
                                                    {"copy", "复制项目"},
                                                    {"bin", "移入回收站"},
                                                    {"export", "导出任务包"}})
        actions->addWidget(glyph(pair.first, pair.second, [this, pair] { libraryAction(pair.second); }));
    auto modify = button("大疆智模", [this] { libraryAction("转交编辑"); }, "flat");
    modify->setObjectName("modifyHome");
    actions->addWidget(modify);
    actions->addStretch();
    actions->addWidget(button("示例项目", [this] { sample(); }, "flat"));
    actions->addWidget(more);
    l->addLayout(actions);
    l->addWidget(button("＋  " + uiText("新建项目"), [this] { create(); }, "primary"));
    return w;
}
void Window::refresh() {
    QSignalBlocker block(projects);
    auto prev = selected();
    projects->clear();
    QStringList roots = QDir(workspace).entryList(QDir::Dirs | QDir::NoDotAndDotDot);
    for (auto &n : roots)
        n = path(workspace, n);
    if (!qApp->property("isolated").toBool())
        roots += QSettings().value("external").toStringList();
    roots.removeDuplicates();
    QList<QPair<QString, Json>> list;
    for (auto &folder : roots) {
        auto data = load(path(folder, "project.json"));
        if (data.isEmpty() || !data["name"].toString().contains(search->text(), Qt::CaseInsensitive))
            continue;
        if (filter->currentIndex() && filter->currentIndex() != 1 + data["type"].toInt())
            continue;
        list.append({folder, data});
    }
    int idx = order->currentIndex();
    QString key = QStringList{"modified", "created", "name"}[idx];
    std::sort(list.begin(), list.end(), [&](auto &x, auto &y) {
        return idx == 2 ? x.second[key].toString() < y.second[key].toString()
                        : x.second[key].toString() > y.second[key].toString();
    });
    bool plans = tasks->currentIndex() == 1;
    for (auto [folder, d] : list) {
        if (plans) {
            QDirIterator files(path(folder, "runs"), {"inspection-*.json", "draft.json"}, QDir::Files,
                               QDirIterator::Subdirectories);
            while (files.hasNext()) {
                QFileInfo info(files.next());
                auto item = new QListWidgetItem(
                    d["name"].toString() + "\n" +
                        (info.fileName() == "draft.json" ? "农业应用" : "精细化巡检") + "   ·   " +
                        info.lastModified().toString("yyyy-MM-dd hh:mm"),
                    projects);
                item->setData(Qt::UserRole, folder);
                item->setData(Qt::UserRole + 1, info.filePath());
                item->setSizeHint({240, 72});
            }
            continue;
        }
        auto last = load(path(folder, "latest.json"));
        QString status = state.value(folder, last.isEmpty() ? "待重建" : "完成");
        QString title = projects->fontMetrics().elidedText(d["name"].toString(), Qt::ElideRight, 182);
        auto item = new QListWidgetItem(
            title + "    " + status + "\n" + uiText(kinds.value(d["type"].toInt())) + "   ·   " +
                QString::number(d["photos"].toArray().size()) + " 个素材\n" + d["modified"].toString(),
            projects);
        auto name = new QWidget;
        auto line = new QHBoxLayout(name);
        line->setContentsMargins(2, 0, 2, 0);
        auto titleButton = button(
            title,
            [this, folder] {
                if (!dir.isEmpty())
                    return;
                for (int i = 0; i < projects->count(); ++i)
                    if (projects->item(i)->data(Qt::UserRole).toString() == folder)
                        projects->setCurrentRow(i, QItemSelectionModel::ClearAndSelect);
                libraryAction("重命名");
            },
            "flat");
        titleButton->setStyleSheet("font-size:14px;font-weight:bold;text-align:left;");
        titleButton->setToolTip(uiText("点击名称修改"));
        titleButton->setIcon(symbol("edit"));
        line->addWidget(titleButton);
        line->addStretch();
        line->addWidget(label(status, "fine"));
        auto card = new QWidget;
        auto dataLayout = new QVBoxLayout(card);
        dataLayout->setContentsMargins(3, 0, 3, 4);
        dataLayout->setSpacing(3);
        dataLayout->addWidget(name);
        dataLayout->addWidget(label("  创建时间    " + d["created"].toString(), "fine"));
        dataLayout->addWidget(label("  修改时间    " + d["modified"].toString(), "fine"));
        auto batch = path(folder, "runs/" + last["id"].toString());
        QStringList tags;
        auto addTag = [&](QString file, QString name) {
            if (QFileInfo::exists(path(batch, file)))
                tags << name;
        };
        addTag("sparse.ply", "AT");
        addTag("DOM.tif", "2D");
        addTag("NDVI.tif", "2DM");
        addTag("Temperature.tif", "IR");
        if (QFileInfo::exists(path(batch, "surface.obj")) ||
            QFileInfo::exists(path(batch, modelName(batch))))
            tags << "3D";
        addTag("surface.obj", "Mesh");
        addTag(modelName(batch), "GS");
        addTag("cloud.ply", d["type"].toInt() == 1 ? "LPC" : "PC");
        addTag("DEM.tif", "DEM");
        auto detail = row({label("  " + uiText(kinds.value(d["type"].toInt())), "fine")});
        for (auto tag : tags) {
            auto t = label(tag, "fine");
            t->setStyleSheet("background:#41444b;color:#dcdfe6;padding:1px 4px;border-radius:2px;");
            detail->addWidget(t);
        }
        detail->addStretch();
        dataLayout->addLayout(detail);
        item->setText("");
        projects->setItemWidget(item, card);
        item->setData(Qt::UserRole, folder);
        item->setToolTip(folder);
        item->setSizeHint({230, 130});
        if (prev.contains(folder))
            item->setSelected(true);
    }
    if (!projects->count()) {
        auto help = new QListWidgetItem(
            plans ? "尚无航线草稿\n在重建项目的「应用」中创建并保存"
                  : "还没有匹配的任务\n\n用「示例项目」体验影像重建\n或新建项目导入自己的素材",
            projects);
        help->setTextAlignment(Qt::AlignCenter);
        help->setForeground(QColor("#a0adbd"));
        help->setFlags(Qt::NoItemFlags);
        help->setSizeHint({220, 205});
    }
    badge->setVisible(dir.isEmpty());
    badge->setText(QString("本机 %1    ·    %2 个任务    ·    排队 %3")
                       .arg(hardware().cards.empty() ? "CPU" : "CUDA")
                       .arg(list.size())
                       .arg(queue.size()));
}
QStringList Window::selected() const {
    QStringList r;
    for (auto *item : projects->selectedItems())
        if (!item->data(Qt::UserRole).toString().isEmpty())
            r << item->data(Qt::UserRole).toString();
    return r;
}
class OutputSwitch final : public QCheckBox {
  public:
    OutputSwitch() {
        setFixedSize(36, 24);
        setCursor(Qt::PointingHandCursor);
    }
    bool hitButton(const QPoint &p) const override { return rect().contains(p); }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(isChecked() ? "#287aff" : "#666970"));
        p.drawRoundedRect(QRectF(1, 3, 34, 18), 9, 9);
        p.setBrush(Qt::white);
        p.drawEllipse(QPointF(isChecked() ? 26 : 10, 12), 7, 7);
        if (hasFocus()) {
            p.setPen(QColor("#99ccff"));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(QRectF(0, 1, 35, 22), 11, 11);
        }
    }
};
QWidget *Window::editor() {
    auto w = new QWidget;
    w->setObjectName("panel");
    auto l = new QVBoxLayout(w);
    l->setContentsMargins(10, 8, 10, 10);
    l->setSpacing(9);
    l->addWidget(label(" 设置", "h1"));
    options = new QScrollArea;
    options->setWidgetResizable(true);
    options->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto settings = new QWidget;
    settings->setObjectName("panel");
    options->setWidget(settings);
    l->addWidget(options, 1);
    auto form = new QVBoxLayout(settings);
    form->setContentsMargins(0, 0, 4, 0);
    form->setSpacing(6);
    auto group = [&](QString title, QString types, QString key = QString()) {
        auto box = new QWidget;
        box->setObjectName("card");
        box->setProperty("types", types);
        if (title == "素材")
            box->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
        auto col = new QVBoxLayout(box);
        col->setContentsMargins(9, 3, 9, 4);
        col->setSpacing(0);
        auto fold = button("›   " + uiText(title), [] {}, "fold");
        fold->setCheckable(true);
        sections[title] = fold;
        sectionBoxes[title] = box;
        auto head = row({fold});
        head->setStretch(0, 1);
        col->addLayout(head);
        auto body = new QWidget;
        col->addWidget(body);
        body->hide();
        connect(fold, &QPushButton::toggled, body, [body, fold, title](bool open) {
            body->setVisible(open);
            fold->setText((open ? "⌄   " : "›   ") + uiText(title));
        });
        if (!key.isEmpty()) {
            auto enabled = new OutputSwitch;
            enabled->setAccessibleName(uiText(title));
            enabled->setObjectName("switch");
            enabled->setProperty("init", false);
            controls[key] = enabled;
            head->addWidget(enabled);
            body->setEnabled(false);
            connect(enabled, &QCheckBox::toggled, body, [this, body, fold](bool on) {
                body->setEnabled(on);
                fold->setChecked(on);
                if (!loading)
                    updateActions();
            });
        }
        auto f = new QFormLayout(body);
        f->setContentsMargins(4, 5, 4, 9);
        f->setVerticalSpacing(8);
        f->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->addWidget(box);
        return f;
    };
    auto f = group("素材", "0123");
    imports = new QWidget;
    auto files = new QVBoxLayout(imports);
    files->setContentsMargins(0, 0, 0, 0);
    photoFolder = button(
        "选择照片文件夹",
        [this] {
            if (cfg["type"].toInt() == 1)
                return laserDirectories();
            auto folder = QFileDialog::getExistingDirectory(this, "选择文件夹");
            if (!folder.isEmpty())
                add({folder});
        },
        "choose");
    fileButton = button(
        "选择照片",
        [this] {
            int type = cfg["type"].toInt();
            QString filters = type == 0 ? "影像 (*.jpg *.JPG *.jpeg *.JPEG *.png *.PNG *.tif *.tiff "
                                          "*.TIF *.TIFF *.heic *.HEIC *.heif *.HEIF)"
                              : type == 3
                                  ? "热红外 (*.jpg *.jpeg *.JPG *.JPEG *.tif *.tiff *.TIF *.TIFF)"
                              : type == 1 ? "点云 (*.ply *.PLY *.las *.LAS *.laz *.LAZ *.mgs *.MGS)"
                                          : "影像 (*.tif *.TIF *.tiff *.TIFF)";
            QFileDialog picker(this, "添加素材");
            picker.setOption(QFileDialog::DontUseNativeDialog);
            picker.setNameFilters({filters, "所有文件 (*)"});
            picker.setFileMode(QFileDialog::ExistingFiles);
            picker.setViewMode(QFileDialog::Detail);
            // Apply Ctrl+A to the current directory's files, never recurse into highlighted folders.
            auto all = new QShortcut(QKeySequence::SelectAll, &picker);
            connect(all, &QShortcut::activated, &picker, [&] {
                for (auto view : picker.findChildren<QAbstractItemView *>()) {
                    auto model = qobject_cast<QFileSystemModel *>(view->model());
                    if (!view->isVisible() || !model || !view->selectionModel())
                        continue;
                    auto root = view->rootIndex();
                    QItemSelection selected;
                    for (int i = 0; i < model->rowCount(root); ++i) {
                        auto index = model->index(i, 0, root);
                        if (!model->isDir(index) && (index.flags() & Qt::ItemIsEnabled))
                            selected.select(index, index);
                    }
                    view->selectionModel()->select(selected, QItemSelectionModel::ClearAndSelect |
                                                                 QItemSelectionModel::Rows);
                    return;
                }
            });
            if (picker.exec() == QDialog::Accepted) {
                QStringList selected;
                for (auto &path : picker.selectedFiles())
                    if (QFileInfo(path).isFile())
                        selected << path;
                if (!selected.isEmpty())
                    add(selected);
            }
        },
        "choose");
    capture = button("选择视频", [this] { extract(); }, "choose");
    for (auto b : {fileButton, photoFolder, capture})
        files->addWidget(b);
    auto tips = label("", "tips");
    tips->setWordWrap(true);
    tips->setStyleSheet("color:#adb5c2;font-size:12px;");
    files->addWidget(tips);
    auto surveyRaster = new QCheckBox("航测序列 · 多次曝光空三与正射拼接");
    surveyRaster->setToolTip(
        "每次曝光一组多光谱四或五波段 TIFF 或热红外 R-JPEG / 单波段 TIFF，帧间须有重叠和视差");
    controls["surveyRaster"] = surveyRaster;
    f->addRow(surveyRaster);
    f->addRow(imports);
    photos = new QListWidget;
    photos->setMaximumHeight(154);
    photos->setSelectionMode(QAbstractItemView::ExtendedSelection);
    photos->setContextMenuPolicy(Qt::ActionsContextMenu);
    auto remove = new QAction("移除所选素材", photos);
    remove->setShortcut(QKeySequence::Delete);
    remove->setShortcutContext(Qt::WidgetShortcut);
    photos->addAction(remove);
    photoInfo = new QWidget;
    auto block = new QVBoxLayout(photoInfo);
    block->setContentsMargins(0, 0, 0, 0);
    countLabel = button(
        "",
        [this, remove] {
            if (cfg["type"].toInt() == 1)
                return laserDirectories(remove);
            if (cfg["type"].toInt() == 3)
                return thermalList();
            region(remove);
        },
        "choose");
    auto plus = new QPushButton("＋");
    plus->setFixedWidth(48);
    plus->setToolTip(uiText("追加素材"));
    auto addMenu = new QMenu(plus);
    plus->setMenu(addMenu);
    connect(addMenu, &QMenu::aboutToShow, this, [this, addMenu, remove] {
        addMenu->clear();
        for (auto b : {fileButton, photoFolder, capture})
            if (b != capture || !cfg["type"].toInt())
                addMenu->addAction(b->text(), b, &QPushButton::click);
        addMenu->addSeparator();
        addMenu->addAction(uiText("移除已选素材"), remove, &QAction::trigger);
    });
    block->addLayout(row({countLabel, plus}));
    block->addWidget(photos);
    posInfo = button("", [this] { region(photos->actions().first()); }, "flat");
    block->addLayout(row({posInfo, button("相机内参", [this] { intrinsics(); }, "flat")}));
    block->addLayout(row({button("导入 POS", [this] { importPos(false); }),
                          button("导出 POS", [this] { importPos(true); })}));
    f->addRow(photoInfo);
    connect(photos, &QListWidget::itemSelectionChanged, this, [this] {
        if (!map || loading)
            return;
        map->selectedPin = indexedPins.indexOf(photos->currentRow());
        map->update();
    });
    connect(remove, &QAction::triggered, this, [this] {
        guarded(this, [this] {
            if (photos->selectedItems().isEmpty())
                return;
            if (!cfg["gcp"].toArray().isEmpty() || cfg.contains("controlDraft")) {
                if (QMessageBox::question(this, "移除照片",
                                          "同时移除所选照片的刺点，保留其他照片上的标记。若剩余刺点不足"
                                          "，将停用约束并保留当前草稿。继续？") != QMessageBox::Yes)
                    return;
                QSet<int> removed;
                for (auto item : photos->selectedItems())
                    removed.insert(photos->row(item));
                removeGroundPhotos(cfg, photos->count(), removed);
            }
            auto pos = cfg["pos"].toObject();
            auto angles = cfg["angles"].toObject();
            for (auto item : photos->selectedItems()) {
                auto name = item->data(Qt::UserRole).toString();
                pos.remove(name);
                angles.remove(name);
                delete item;
            }
            cfg["pos"] = pos;
            cfg["angles"] = angles;
            cfg.remove("meshRoi");
            cfg.remove("roi");
            cfg.remove("water");
            store();
        });
    });
    connect(photos, &QListWidget::itemDoubleClicked, this, [this](auto item) {
        auto file = item->data(Qt::UserRole).toString();
        guarded(this, [&] {
            if (cfg["type"].toInt() == 1) {
                view->display(QFileInfo(file).absolutePath(), QFileInfo(file).fileName(), 0, NAN, NAN,
                              true);
            } else
                view->photo(file);
            mode->setCurrentIndex(0);
            layers->setCurrentIndex(-1);
            stage->setCurrentIndex(1);
            if (cfg["type"].toInt() == 1)
                hint->setText(
                    "点云预览 · 按住滚轮旋转，或选择「拖动旋转」后按左键拖动。Shift 加左键平移。");
            updateNavigation();
        });
    });
    f = group("处理", "0123");
    preset = new QComboBox;
    f->addRow(uiText("模板"), preset);
    f->addRow(uiText("存储位置"),
              button(
                  "迁移项目和缓存…",
                  [this] {
                      require(!dir.isEmpty() && active != dir && state[dir] != "排队",
                              "请先停止或取消排队");
                      auto base = QFileDialog::getExistingDirectory(
                          this, "选择新位置，当前项目与缓存将保留为备份", QFileInfo(dir).absolutePath());
                      if (base.isEmpty())
                          return;
                      store();
                      open(migrateProject(dir, base));
                  },
                  "link"));
    connect(preset, &QComboBox::textActivated, this,
            [this](QString name) { guarded(this, [&] { useTemplate(name); }); });
    auto computation = [&](QString key) {
        auto mode = choices(uiItems({"单机", "集群计算 · 共享队列"}));
        mode->setObjectName(key);
        mode->setProperty("init", 0);
        mode->setToolTip("按模块分配。混合模式下单机阶段由提交主机领取，共享阶段由已加入的节点领取。");
        controls[key] = mode;
        f->addRow(uiText("计算模式"), mode);
    };
    auto extent = [&](QString key) {
        auto reset = button("重置", [this, key] {
            cfg.remove(key);
            store();
            view->clear();
            hint->setText("已恢复完整范围");
        });
        f->addRow(row(
            {button(key == "water" ? "水面平整  ›" : "兴趣区域  ›", [this, key] { drawRegion(key); }),
             reset}));
    };
    f = group("预处理（空三）", "023");
    computation("computeAt");
    auto route = choices(uiItems({"普通航线", "环绕航线", "电力线"}));
    controls["route"] = route;
    f->addRow(uiText("航线类型"), route);
    auto density = choices(uiItems({"低", "高"}));
    controls["features"] = density;
    f->addRow(uiText("特征点密度"), density);
    auto controlButton = button("像控点和约束    ›", [this] { controlPoints(); });
    controlButton->setProperty("controlPointAction", true);
    f->addRow(controlButton);
    auto check = [&](QString key, QString title, bool on = false) {
        auto b = new QCheckBox(uiText(title));
        b->setProperty("init", on);
        controls[key] = b;
        f->addRow(b);
    };
    auto number = [&](QString key, QString title, double val, double low, double high, int decimals = 0,
                      QString note = "") {
        auto b = new QDoubleSpinBox;
        b->setDecimals(decimals);
        b->setRange(low, high);
        b->setValue(val);
        b->setSingleStep(decimals ? .01 : 1);
        b->setProperty("init", val);
        b->setSpecialValueText(note);
        b->setKeyboardTracking(false);
        controls[key] = b;
        f->addRow(uiText(title), b);
    };
    check("xml", "导出相机参数 XML");
    f = group("融合与基站", "0");
    auto laserInput = [this] {
        QDialog d(this);
        d.setWindowTitle(uiText("激光观测解算"));
        QFormLayout form(&d);
        form.addRow(label("选择组合 POS 解算输出的姿态表，以及按 GPST 秒排序的激光点。\n"
                          "激光表头 gpst,strip,x,y,z,r,g,b。坐标相对发射中心，以米计，RGB 为 0–255。\n"
                          "可加载自标定生成的安装角 JSON。跨航带与超过 250 ms 的插值将跳过。"));
        QLineEdit pos, points, correction;
        auto track = cfg["trajectory"].toString(), pose = cfg["poseFile"].toString();
        if (QRegularExpression("^track-[0-9-]+$").match(track).hasMatch() &&
            QRegularExpression("^pose[0-9-]*[.]csv$").match(pose).hasMatch() &&
            QFileInfo(path(dir, track + "/" + pose)).isFile())
            pos.setText(path(dir, track + "/" + pose));
        auto picker = [&](QLineEdit *box, QString title, QString filter) {
            form.addRow(title, row({box, button("选择", [&, box, title, filter] {
                                        auto name = QFileDialog::getOpenFileName(&d, title, dir, filter);
                                        if (!name.isEmpty())
                                            box->setText(name);
                                    })}));
        };
        picker(&pos, "组合姿态", "CSV (*.csv *.CSV)");
        picker(&points, "激光点", "CSV (*.csv *.CSV)");
        picker(&correction, "安装角（可选）", "JSON (*.json *.JSON)");
        bool merge = cfg["type"].toInt() == 0;
        form.addRow(button(
            merge ? "生成 LAS 并加入融合" : "生成 LAS 并添加素材",
            [&] {
                auto cal = correction.text().isEmpty() ? Json{} : load(correction.text());
                require(correction.text().isEmpty() || !cal.empty(), "无法读取标定文件");
                auto cloud = projectReturns(pos.text(), points.text(), cal);
                require(!cfg["epsg"].toInt() || cloud.epsg == cfg["epsg"].toInt(),
                        "请统一项目投影与轨迹 EPSG");
                QString name =
                    path(dir, "returns-" + QUuid::createUuid().toString(QUuid::Id128) + ".las");
                writeLas(name, cloud, true);
                if (merge) {
                    auto list = cfg["fusion"].toArray();
                    list.append(name);
                    cfg["fusion"] = list;
                    auto b = editBar->findChild<QPushButton *>("fusion");
                    b->setText(QString("融合 LAS · %1 个").arg(list.size()));
                    b->setToolTip(cfg["fusion"].toVariant().toStringList().join("\n"));
                    store();
                } else
                    add({name});
                QMessageBox::information(&d, "解算完成",
                                         QString("写入 %1 点，跳过 %2 点\n%3")
                                             .arg(cloud.points.size())
                                             .arg(cloud.stats["跨带或断档跳过"].toInteger())
                                             .arg(name));
                d.accept();
            },
            "primary"));
        d.exec();
    };
    f->addRow(button("激光观测解算与融合", laserInput));
    auto fusion = button("选择融合 LAS", [this] {
        auto list = QFileDialog::getOpenFileNames(this, "选择与影像同一投影、高程基准的 LAS", {},
                                                  "LAS / LAZ (*.las *.LAS *.laz *.LAZ)");
        if (list.isEmpty())
            return;
        cfg["fusion"] = Array::fromStringList(list);
        store();
        auto b = editBar->findChild<QPushButton *>("fusion");
        b->setText(QString("融合 LAS · %1 个").arg(list.size()));
        b->setToolTip(list.join("\n"));
    });
    fusion->setObjectName("fusion");
    f->addRow(row({fusion, button("清除", [this, fusion] {
                       cfg.remove("fusion");
                       store();
                       fusion->setText(uiText("选择融合 LAS"));
                       fusion->setToolTip({});
                   })}));
    auto source =
        choices({"EXIF / 已导入 POS", "改用 MRK", "PPK 检查 · 保留 POS", "PPK 全固定 · 加 NEU"});
    source->setToolTip("检查模式保留原位置。全固定模式仅适用于已确认 MRK 的 N、E、V "
                       "为相机减天线、向上为正的毫米偏移。");
    controls["ppk"] = source;
    f->addRow(uiText("定位数据"), source);
    auto gnss = button("选择基站与时间标记目录", [this] {
        auto folder = QFileDialog::getExistingDirectory(this, "包含 MRK、机载 RTCM3、OBS 和 NAV 的目录");
        if (folder.isEmpty())
            return;
        cfg.remove("ppkStations");
        cfg["gnssDir"] = folder;
        store();
        hint->setText(folder);
        editBar->findChild<QPushButton *>("gnssDir")->setToolTip(folder);
    });
    gnss->setObjectName("gnssDir");
    f->addRow(button("照片 POS · 本地 PPK 设置", [this, source] {
        Json data = values(), previous = data["ppkStations"].toObject();
        QStringList groups;
        for (auto photo : data["photos"].toArray())
            groups << QFileInfo(photo.toString()).absolutePath();
        groups.removeDuplicates();
        require(!groups.isEmpty(), "请先添加照片。每个架次的照片放在单独的文件夹。");
        QDialog dialog(this);
        dialog.setWindowTitle(uiText("本地 PPK"));
        dialog.resize(940, 410);
        QVBoxLayout body(&dialog);
        QTableWidget rows(groups.size(), 5);
        rows.setHorizontalHeaderLabels(
            {"架次 · 照片目录", "添加基站文件", "星历 NAV", "机载数据目录", "基站中心点坐标 (m)"});
        rows.setSelectionBehavior(QAbstractItemView::SelectRows);
        rows.horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        for (int i = 0; i < groups.size(); ++i) {
            auto last = previous.value(groups[i]).toObject();
            QStringList parts;
            for (auto n : last["xyz"].toArray())
                parts << QString::number(n.toDouble(), 'f', 6);
            QStringList cells{groups[i], last["base"].toString(), last["nav"].toString(),
                              last["roverDir"].toString(groups[i]), parts.join(", ")};
            for (int c = 0; c < cells.size(); ++c) {
                auto cell = new QTableWidgetItem(cells[c]);
                if (c == 0)
                    cell->setFlags(cell->flags() & ~Qt::ItemIsEditable);
                rows.setItem(i, c, cell);
            }
        }
        auto updateTip = [&](int r, int c) {
            QSignalBlocker hold(&rows);
            rows.item(r, c)->setToolTip(rows.item(r, c)->text());
        };
        for (int r = 0; r < groups.size(); ++r)
            for (int c = 0; c < 5; ++c)
                updateTip(r, c);
        rows.setCurrentCell(0, 1);
        auto pick = [&](int c) {
            auto i = rows.currentRow();
            require(i >= 0, "请选择架次");
            auto p =
                c == 3 ? QFileDialog::getExistingDirectory(&dialog, "选择 MRK 和机载观测目录", groups[i])
                       : QFileDialog::getOpenFileName(
                             &dialog, c == 1 ? "添加基站文件" : "选择星历", groups[i],
                             c == 1 ? "基站 (*.obs *.OBS *.??o *.??O *.rtcm3 *.rtcm *.rtb *.dat "
                                      "*.DAT);;所有文件 (*)"
                                    : "星历 (*.nav *.NAV *.??n *.??N *.??p *.??P);;所有文件 (*)");
            if (!p.isEmpty())
                rows.item(i, c)->setText(p);
        };
        body.addLayout(
            row({button(
                     "添加基站文件", [&] { pick(1); }, "primary"),
                 button("选择星历", [&] { pick(2); }), button("机载数据目录", [&] { pick(3); })}));
        body.addWidget(&rows);
        body.addWidget(
            label("每行对应一个架次。支持 RINEX 或 RTCM3 数据流。星历留空时自动匹配。双击可编辑路径。"));
        body.addWidget(
            label("坐标系为 WGS 84 地心地固坐标 (EPSG:4978)。填写 X, Y, Z 或留空使用基站记录。"));
        QLabel status;
        status.setWordWrap(true);
        status.setTextFormat(Qt::PlainText);
        body.addWidget(&status);
        auto read = [&] {
            Json stations;
            for (int i = 0; i < groups.size(); ++i) {
                auto get = [&](int c) { return rows.item(i, c)->text().trimmed(); };
                require(QFileInfo(get(1)).isFile() && (get(2).isEmpty() || QFileInfo(get(2)).isFile()) &&
                            QFileInfo(get(3)).isDir(),
                        QString("第 %1 行基站、星历或机载目录无效").arg(i + 1));
                Json conf{{"base", get(1)}, {"nav", get(2)}, {"roverDir", get(3)}};
                if (!get(4).isEmpty()) {
                    Array xyz;
                    for (auto part : get(4).split(QRegularExpression("[,，\\s]+"), Qt::SkipEmptyParts)) {
                        bool ok = false;
                        double x = part.toDouble(&ok);
                        require(ok && std::isfinite(x), "坐标包含无效数字");
                        xyz.append(x);
                    }
                    require(xyz.size() == 3, "请输入完整的 X, Y, Z");
                    conf["xyz"] = xyz;
                }
                stations[groups[i]] = conf;
            }
            return stations;
        };
        Json checked;
        connect(&rows, &QTableWidget::cellChanged, &dialog, [&](int r, int c) {
            updateTip(r, c);
            checked = {};
            status.clear();
        });
        body.addLayout(
            row({button(
                     "开始解算",
                     [&] {
                         auto input = read();
                         checked = {};
                         status.clear();
                         data["ppkStations"] = input;
                         data["ppk"] = 2;
                         QTemporaryDir tmp;
                         require(tmp.isValid(), "无法创建临时解算目录");
                         std::atomic_bool stopped{false};
                         QProgressDialog wait("正在检查架次和解算照片 POS…", "取消", 0, 0, &dialog);
                         wait.setWindowModality(Qt::WindowModal);
                         wait.setMinimumDuration(0);
                         QFutureWatcher<QString> task;
                         Json result;
                         connect(&wait, &QProgressDialog::canceled, &dialog, [&] { stopped = true; });
                         connect(&task, &QFutureWatcher<QString>::finished, &wait, &QDialog::accept);
                         task.setFuture(QtConcurrent::run([&]() -> QString {
                             try {
                                 Job job{tmp.path(), data, &stopped, {}};
                                 result = processGnss(job, tmp.path());
                                 return {};
                             } catch (const std::exception &e) {
                                 return QString::fromUtf8(e.what());
                             }
                         }));
                         wait.exec();
                         if (wait.wasCanceled())
                             stopped = true;
                         task.waitForFinished();
                         if (stopped)
                             return;
                         require(task.result().isEmpty(), task.result());
                         checked = input;
                         status.setText(QString("共 %1 个架次，匹配 %2 张 · 固定解 %3 · 浮点解 %4 · "
                                                "未覆盖 %5。保存后默认保留原 POS。")
                                            .arg(groups.size())
                                            .arg(result["MRK 匹配照片"].toInt())
                                            .arg(result["PPK 固定曝光"].toInt())
                                            .arg(result["PPK 浮点曝光"].toInt())
                                            .arg(result["PPK 未覆盖曝光"].toInt()));
                     },
                     "primary"),
                 button("保存",
                        [&] {
                            require(!checked.isEmpty() && checked == read(), "请先开始解算并检查结果");
                            cfg["ppkStations"] = checked;
                            cfg.remove("gnssDir");
                            source->setCurrentIndex(2);
                            store();
                            dialog.accept();
                        }),
                 button("取消", [&] { dialog.reject(); })}));
        dialog.exec();
    }));
    f->addRow(row({gnss, button("重置", [this, gnss, source] {
                       cfg.remove("gnssDir");
                       cfg.remove("ppkStations");
                       source->setCurrentIndex(0);
                       gnss->setToolTip(uiText("首张照片目录"));
                       store();
                   })}));

    f = group("定位与空三高级设置", "023");
    check("gps", "使用 EXIF / POS 约束", true);
    auto features = choices(uiItems({"自动", "RootSIFT", "AKAZE"}));
    controls["matching"] = features;
    f->addRow(uiText("特征算法"), features);
    check("autoFocal", "采用 EXIF 等效焦距", true);
    check("l3Optimize", "禅思 L3 素材优化", true);
    controls["l3Optimize"]->setToolTip("全组识别为 L3 时增加特征密度，扩展跨航带和时序匹配。");
    check("weakRtk", "弱 RTK 匹配增强");
    controls["weakRtk"]->setToolTip("适用于按拍摄顺序排列的航片。扩大邻片搜索。排除孤立跳点及两侧速度一"
                                    "致且短暂整体偏移的定位先验，保留影像。");
    check("rsOptimize", "RS 优化", true);
    controls["rsOptimize"]->setToolTip(
        "校正 M4T / M4TD 空三观测和后续立体、融合与训练影像的行偏移。留出样本无改善时保留原观测。");
    connect(route, &QComboBox::currentIndexChanged, this, [this, route] {
        auto rs = controls["rsOptimize"];
        rs->setVisible(rs->property("eligible").toBool() && route->currentIndex() != 1);
    });
    check("bundle", "POS 联合平差", true);
    check("refineFocal", "优化焦距", true);
    number("posSigma", "POS 水平标准差 (m)", .4, .01, 100, 3);
    number("posSigmaZ", "POS 高程标准差 (m)", 0, 0, 100, 3, "同水平");
    number("angleSigma", "姿态标准差 (°)", 0, 0, 180, 3, "不约束");
    controls["angleSigma"]->setToolTip(
        "仅 POS 联合平差。输入相机姿态，偏航从投影北顺时针，俯仰向下为负，横滚绕光轴。OPK 按相片到地面 "
        "Rx Ry Rz。");
    number("focal", "焦距 / 长边", 1, .01, 20, 5);
    number("dz", "高程偏移 (m)", 0, -50000, 50000, 3);
    number("scale", "相对单位转米", 0, 0, 1e6, 6, "未标定");
    f = group("坐标与采样", "01");
    auto referenceMode = choices(uiItems({"已知坐标系", "任意坐标系"}));
    controls["outputFrame"] = referenceMode;
    f->addRow(uiText("输出坐标系"), referenceMode);
    number("epsg", "水平 EPSG", 0, 0, 999999, 0, "自动 / 局部");
    number("verticalOut", "垂直 EPSG", 0, 0, 999999, 0, "保留输入高度");
    controls["verticalOut"]->setToolTip(
        "仅用于原始 POS 为 WGS84 椭球高的可见光任务。正高可用 "
        "EGM96（5773）。不可与已换算的正高重复使用。控制点高度应为目标基准。");
    number("localX", "原点目标 X", 0, -1e8, 1e8, 4);
    number("localY", "原点目标 Y", 0, -1e8, 1e8, 4);
    number("localZ", "原点目标 Z", 0, -1e8, 1e8, 4);
    number("localAngle", "逆时针角度 (°)", 0, -360, 360, 6);
    referenceMode->setToolTip("任意坐标系以模型原点为基准，设置原点在目标系内的坐标与旋转。沿用模型单位"
                              "。更改后需重新检查已绘制范围。");
    auto showLocal = [this, f](int kind) {
        for (auto name : {"localX", "localY", "localZ", "localAngle"})
            f->setRowVisible(controls[name], kind == 1);
    };
    connect(referenceMode, &QComboBox::currentIndexChanged, this, showLocal);
    showLocal(0);
    f->addRow(row({button("从 PRJ 识别",
                          [this] {
                              auto name = QFileDialog::getOpenFileName(this, "米制投影", {},
                                                                       "定义 (*.prj *.PRJ *.wkt)");
                              if (name.isEmpty())
                                  return;
                              static_cast<QDoubleSpinBox *>(controls["epsg"])->setValue(prjEpsg(name));
                              store();
                          }),
                   button("模型原点", [this] { modelOrigin(); })}));
    f->addRow(button("同名点拟合与坐标转换", [this] { conversion(); }));
    check("dense", "影像点云加密", true);
    check("cacheStereo", "保留立体匹配和双向光流像对", true);
    auto stereo = choices(uiItems({"自动", "双向立体匹配", "双向光流"}));
    controls["stereo"] = stereo;
    f->addRow(uiText("加密算法"), stereo);
    f = group("二维地图", "01", "dom");
    computation("computeDom");
    controls["mapScene"] = choices(uiItems({"测绘（城市）", "农田", "果树"}));
    controls["mapScene"]->setToolTip(
        "测绘同时输出 5 m DSM。农田放宽内部缺测限制，果树收紧跨行三角边阈值。自定义三角边长优先。");
    f->addRow(uiText("场景"), controls["mapScene"]);
    controls["resolution"] = choices(uiItems({"自动", "高", "中", "低", "自定义"}));
    f->addRow(uiText("分辨率"), controls["resolution"]);
    number("gsd", "分辨率 (cm/px)", 0, 0, 1000000, 4, "自动");
    connect(static_cast<QComboBox *>(controls["resolution"]), &QComboBox::currentIndexChanged, this,
            [this](int i) { controls["gsd"]->setEnabled(i == 4); });
    number("tileSize", "分幅边长 (px)", 0, 0, 8192, 0, "不分幅");
    check("smartFill", "智能补洞 · 仅内部连通孔洞");
    number("fill", "补洞半径 (px)", 0, 0, 512, 0, "自动");
    connect(static_cast<QCheckBox *>(controls["smartFill"]), &QCheckBox::toggled, this,
            [this](bool on) { controls["fill"]->setEnabled(on); });
    extent("roi");
    f->addRow(button("复制范围至三维网格", [this] {
        require(cfg["roi"].toArray().size() >= 3, "请先绘制兴趣区域");
        cfg["meshRoi"] = cfg["roi"];
        store();
        hint->setText("已复制至三维网格");
    }));
    f = group("三维网格", "01", "mesh");
    computation("computeMesh");
    controls["meshQuality"] = choices(uiItems({"高", "中", "低"}));
    f->addRow(uiText("质量"), controls["meshQuality"]);
    f->addRow(uiText("成果格式"), label("OBJ", "fine"));
    extent("meshRoi");
    check("meshS3m", "S3MB · 网格");
    check("i3s", "I3S · SLPK 集成网格");
    controls["i3s"]->setEnabled(i3sAvailable());
    check("osgb", "OSGB · 顶点色");
    if (!osgbAvailable()) {
        controls["osgb"]->setEnabled(false);
        controls["osgb"]->setToolTip("需要 OpenSceneGraph 的 osgconv 工具");
    }
    check("fbx", "FBX · 顶点色");
#ifndef MG_FBX
    controls["fbx"]->setEnabled(false);
    controls["fbx"]->setToolTip("请安装 Assimp 开发库并重新构建");
#endif
    check("meshPly", "同时导出网格 PLY");
    check("b3dm", "同时导出 B3DM · 本地坐标单瓦片");
    check("editorPackage", "成果适配大疆智模 · 准备交换文件");
    controls["editorPackage"]->setToolTip("启用网格时一并生成 B3DM、PLY、局部坐标空三 XML "
                                          "和空三分辨率照片副本。需在智模中新建项目，兼容性待核验。");
    check("meshBlocks", "同时导出分块 OBJ");
    auto blockMode = choices(uiItems({"自动", "自定义分块内存", "自定义分块边长"}));
    controls["meshMode"] = blockMode;
    f->addRow(uiText("分块方式"), blockMode);
    number("blockGiB", "单块内存限制 (G)", 1, .001, 1024, 5);
    number("meshEdge", "分块边长 (m)", 100, .001, 1e7, 3);
    number("meshShiftX", "起点偏移 X", 0, -1e7, 1e7, 3);
    number("meshShiftY", "起点偏移 Y", 0, -1e7, 1e7, 3);
    check("meshAbsolute", "按成果坐标指定网格起点");
    auto absolute = static_cast<QCheckBox *>(controls["meshAbsolute"]);
    number("meshAnchorX", "起点 X", 0, -1e9, 1e9, 4);
    number("meshAnchorY", "起点 Y", 0, -1e9, 1e9, 4);
    auto resetGrid = button("重置分块起点", [this, absolute] {
        absolute->setChecked(false);
        for (auto key : {"meshShiftX", "meshShiftY", "meshAnchorX", "meshAnchorY"})
            static_cast<QDoubleSpinBox *>(controls[key])->setValue(0);
    });
    f->addRow(resetGrid);
    auto estimate = label("打开空三或点云成果后估算分块", "fine");
    estimate->setWordWrap(true);
    f->addRow(estimate);
    auto refreshPlan = [this, blockMode, estimate, f, absolute, resetGrid] {
        int mode = blockMode->currentIndex();
        f->setRowVisible(resetGrid, mode == 2);
        for (auto key : {"meshEdge", "meshAbsolute"})
            f->setRowVisible(controls[key], mode == 2);
        for (auto key : {"meshAnchorX", "meshAnchorY"})
            f->setRowVisible(controls[key], mode == 2 && absolute->isChecked());
        for (auto key : {"meshShiftX", "meshShiftY"})
            f->setRowVisible(controls[key], mode == 2 && !absolute->isChecked());
        f->setRowVisible(controls["blockGiB"], mode == 1);
        if (!view || view->scene.points.empty()) {
            estimate->setText("打开空三或点云成果后估算分块");
            return;
        }
        try {
            auto p = meshPlan(view->scene, values());
            estimate->setText(QString("分块数量 %1   ·   预计每块 %2 MiB\n边长 %3 %4")
                                  .arg(p.rows * p.cols)
                                  .arg(p.estimateMiB, 0, 'f', 2)
                                  .arg(p.edge, 0, 'g', 6)
                                  .arg(view->scene.unit));
        } catch (const std::exception &e) {
            estimate->setText(QString::fromUtf8(e.what()));
        }
    };
    auto dirty = new QTimer(estimate);
    dirty->setInterval(150);
    dirty->setSingleShot(true);
    connect(dirty, &QTimer::timeout, estimate, refreshPlan);
    auto updatePlan = [dirty] { dirty->start(); };
    connect(blockMode, &QComboBox::currentIndexChanged, estimate, updatePlan);
    connect(absolute, &QCheckBox::toggled, estimate, updatePlan);
    QTimer::singleShot(0, estimate, [this, estimate, updatePlan] {
        connect(layers, &QComboBox::currentIndexChanged, estimate, updatePlan);
        updatePlan();
    });
    for (auto name : {"blockGiB", "meshEdge", "meshShiftX", "meshShiftY", "meshAnchorX", "meshAnchorY"})
        connect(static_cast<QDoubleSpinBox *>(controls[name]), &QDoubleSpinBox::valueChanged, estimate,
                updatePlan);
    f->addRow(button("展示分块", [this] {
        auto &s = view->scene;
        require(!s.points.empty(), "请先打开空三或点云成果");
        auto plan = meshPlan(s, values());
        QDialog d(this);
        d.setWindowTitle(uiText("网格分块方案"));
        d.resize(620, 520);
        QVBoxLayout layout(&d);
        layout.addWidget(label(QString("%1 × %2 格    边长 %3 %4    平均约 %5 MiB / 格")
                                   .arg(plan.cols)
                                   .arg(plan.rows)
                                   .arg(plan.edge, 0, 'g', 6)
                                   .arg(s.unit)
                                   .arg(plan.estimateMiB, 0, 'f', 2)));
        QGraphicsScene scene;
        QGraphicsView preview(&scene);
        preview.setBackgroundBrush(QColor("#15191f"));
        double step = 360. / std::max(plan.cols, plan.rows);
        for (size_t k = 0; k < s.points.size(); k += std::max<size_t>(1, s.points.size() / 16000)) {
            auto &p = s.points[k].p;
            scene.addRect((p[0] - plan.x) / plan.edge * step, -(p[1] - plan.y) / plan.edge * step, 1, 1,
                          QPen(Qt::NoPen), QColor("#608ac4"));
        }
        vector<int> cells(plan.cols * plan.rows);
        for (auto &v : s.points) {
            int x = std::clamp(int((v.p[0] - plan.x) / plan.edge), 0, plan.cols - 1);
            int y = std::clamp(int((v.p[1] - plan.y) / plan.edge), 0, plan.rows - 1);
            ++cells[y * plan.cols + x];
        }
        int populated = 0, subdivisions = 0;
        for (int i = 0; i < int(cells.size()); ++i) {
            if (!cells[i])
                continue;
            ++populated;
            // Use two triangles per input sample for a conservative preview.
            double mib = cells[i] * 768. / 1048576.;
            int parts = plan.limitMiB > 0 ? int(std::ceil(mib / plan.limitMiB)) : 1;
            subdivisions += parts;
            auto cell = scene.addRect((i % plan.cols) * step, -(i / plan.cols + 1) * step, step, step,
                                      QPen(Qt::NoPen),
                                      parts > 1 ? QColor(240, 117, 59, 76) : QColor(62, 137, 172, 45));
            cell->setToolTip(
                QString("约 %1 点 · %2 MiB · 预计 %3 份").arg(cells[i]).arg(mib, 0, 'f', 2).arg(parts));
        }
        layout.addWidget(label(QString("网格起点 %1, %2　有效格 %3　预计输出 %4 份")
                                   .arg(plan.x + s.origin[0], 0, 'f', 3)
                                   .arg(plan.y + s.origin[1], 0, 'f', 3)
                                   .arg(populated)
                                   .arg(subdivisions)));
        QPen pen(QColor("#f4d483"), .8);
        for (int i = 0; i <= plan.cols; ++i)
            scene.addLine(i * step, 0, i * step, -plan.rows * step, pen);
        for (int i = 0; i <= plan.rows; ++i)
            scene.addLine(0, -i * step, plan.cols * step, -i * step, pen);
        layout.addWidget(&preview, 1);
        layout.addWidget(
            label("按当前图层范围估算。输出按三角面重心归块，空块不写入。构网仍需全局内存。", "fine"));
        layout.addWidget(button("应用分块方案", [&] { d.accept(); }, "primary"));
        if (d.exec()) {
            for (auto name : {"mesh", "meshBlocks"})
                static_cast<QCheckBox *>(controls[name])->setChecked(true);
            store();
        }
    }));
    number("maxEdge", "最大三角边", 0, 0, 1e6, 4, "自动");
    number("retain", "三角面保留 (%)", 100, 1, 100);
    connect(static_cast<QDoubleSpinBox *>(controls["retain"]), &QDoubleSpinBox::valueChanged, estimate,
            updatePlan);
#ifndef MG_MESH_DECIMATION
    controls["retain"]->setEnabled(false);
    controls["retain"]->setToolTip("需安装 VTK 9 开发库并重新构建以使用网格简化");
#endif
    f = group("高斯泼溅", "01", "gs");
    computation("computeGs");
    auto laserPhotos = button("添加可见光照片", [this] {
        auto files = QFileDialog::getOpenFileNames(
            this, "激光融合 · 使用同一测区、同一椭球高基准的定位航片", {},
            "影像 (*.JPG *.JPEG *.HEIC *.HEIF *.jpg *.jpeg *.heic *.heif)");
        if (files.empty())
            return;
        files.sort(Qt::CaseInsensitive);
        require(files.size() >= 3, "至少选择三张有重叠的定位航片");
        cfg["fusion"] = Array::fromStringList(files);
        store();
        updateActions();
    });
    laserPhotos->setObjectName("laserPhotos");
    auto clearLaser = button("清除", [this] {
        cfg.remove("fusion");
        store();
        updateActions();
    });
    clearLaser->setObjectName("clearLaser");
    f->addRow(row({laserPhotos, clearLaser}));
    check("laserImageOptimize", "禅思 L3 素材优化", true);
    check("laserWeakRtk", "弱 RTK 匹配增强");
    laserPhotos->setToolTip(
        "选择测区原片，按 EXIF 定位。需米制投影的 LAS / LAZ "
        "和相同椭球高基准。启用边缘优化时可用相邻航片补充弱覆盖区域，测绘点云保持不变。");
    auto combo = choices(uiItems({"预览", "高", "极高"}));
    combo->setProperty("init", 1);
    controls["quality"] = combo;
    f->addRow(uiText("质量"), combo);
    auto usage = label("", "fine");
    usage->setWordWrap(true);
    f->addRow(usage);
    auto explain = [usage](int i) {
        usage->setText(uiText(QStringList{"用于外业覆盖检查，不能代表成品画质。", "适用于常规交付。",
                                          "提高训练分辨率和迭代次数，需要更多时间与显存。"}
                                  .value(i)));
    };
    connect(combo, &QComboBox::currentIndexChanged, usage, explain);
    explain(0);
    auto native = new QCheckBox(uiText("MGS · 本地模型"));
    native->setChecked(true);
    native->setEnabled(false);
    native->setToolTip("本程序用于快速浏览的高斯格式，不兼容 DJI TerraGS");
    f->addRow(uiText("成果格式"), native);
    check("gsPly", "PLY", true);
    check("gsTiles", "3D Tiles · 分层 GLB");
    check("gsDom", "生成 DOM");
    extent("roi");
    extent("water");
    check("edgeSupport", "航带边缘优化与孤立点过滤", true);
    check("edgePreview", "另存单视角边缘估计 · 仅预览");
    controls["edgePreview"]->setToolTip("仅用于已定向的低起伏航带。按邻近表面估计缺少第二视角处的高度，"
                                        "单独浏览，不写入测绘成果与主模型。");
    controls["edgeSupport"]->setToolTip(
        "已定向的低起伏航带在点云和地形输出前过滤明显高程异常。高、极高档用相邻影像补充弱覆盖"
        "区域。复杂地形或高耸构筑物请关闭。");
    f = group("点云", "01", "pc");
    computation("computeCloud");
    controls["cloudScene"] = choices(uiItems({"点云处理", "变电站"}));
    controls["cloudScene"]->setToolTip(
        "变电站保留连接的细杆件，平滑仅作用于小残差平面内部。支持已解算点云。");
    f->addRow(uiText("处理场景"), controls["cloudScene"]);
    auto level = choices(uiItems({"自定义", "高 · 100%", "中 · 50%", "低 · 25%"}));
    f->addRow(uiText("密度"), level);
    connect(level, &QComboBox::activated, this, [this](int i) {
        if (!i)
            return;
        static_cast<QDoubleSpinBox *>(controls["density"])->setValue(100 >> (i - 1));
        static_cast<QDoubleSpinBox *>(controls["spacing"])->setValue(0);
    });
    check("wire", "提取电线点云与候选点");
    number("wireSpan", "最短导线跨度 (m)", 8, 2, 2000, 1);
    number("lineHeight", "最低相对高度 (m)", 3, .1, 500, 2);
    number("density", "点云保留 (%)", 100, 1, 100);
    number("spacing", "体素边长", 0, 0, 1e5, 4, "按保留率");
    auto updateDensity = [this, level] {
        int n = static_cast<QDoubleSpinBox *>(controls["density"])->value();
        bool voxel = static_cast<QDoubleSpinBox *>(controls["spacing"])->value() > 0;
        level->setCurrentIndex(voxel ? 0 : n == 100 ? 1 : n == 50 ? 2 : n == 25 ? 3 : 0);
    };
    for (auto key : {"density", "spacing"})
        connect(static_cast<QDoubleSpinBox *>(controls[key]), &QDoubleSpinBox::valueChanged, level,
                updateDensity);
    check("denoise", "噪点优化 · 剔除孤立点");
    check("precision", "精度优化 · 局部平面拟合");
    number("smoothing", "局部平面平滑 (%)", 0, 0, 100, 0, "自动 · 45%");
    connect(static_cast<QCheckBox *>(controls["precision"]), &QCheckBox::toggled, controls["smoothing"],
            &QWidget::setEnabled);
    check("las", "导出 LAS 点云");
    check("laz", "导出 LAZ 点云");
    check("las14", "LAS / LAZ 1.4（默认 1.2）");
    check("ground", "地面点分类 · LAS 类别 2");
    number("groundCell", "分类网格边长", 0, 0, 1e4, 3, "自动");
    number("groundRadius", "邻域半径 (格)", 3, 1, 40);
    number("groundTolerance", "地面高差阈值", .30, .0001, 1e4, 4);
    check("pcd", "PCD");
    check("s3mb", "S3MB · 点云");
    check("tiles", "3D Tiles · 点云 PNTS");
    f = group("数字高程模型", "01", "dem");
    number("demGsd", "像元大小 (m)", 0, 0, 10000, 4, "自动");
    auto scales = choices({"手动或自动", "1:500 · 0.1 m", "1:1000 · 0.2 m", "1:2000 · 0.4 m",
                           "1:5000 · 1 m", "1:10000 · 2 m"});
    f->addRow(uiText("按图上 0.2 mm"), scales);
    connect(scales, &QComboBox::activated, this, [this, scales](int i) {
        if (i > 0)
            static_cast<QDoubleSpinBox *>(controls["demGsd"])
                ->setValue(QList<double>{0, .1, .2, .4, 1, 2}[i]);
        scales->setCurrentIndex(0);
    });
    f->addRow(label("GeoTIFF · 自动地面分类", "fine"));
    f = group("等高线", "01", "contours");
    number("contour", "等高距", 1, .001, 10000, 3);
    auto spacing = static_cast<QDoubleSpinBox *>(controls["contour"]);
    spacing->setSuffix(" m");
    spacing->setSingleStep(.1);
    auto spacingHint = label("", "fine");
    spacingHint->setWordWrap(true);
    f->addRow(spacingHint);
    auto explainSpacing = [spacingHint](double v) {
        spacingHint->setText(
            v < .05 ? QString("每米高差约生成 %1 级等高线，可能产生超大文件。").arg(qRound(1. / v))
                    : QString{});
        spacingHint->setVisible(v < .05);
    };
    connect(spacing, &QDoubleSpinBox::valueChanged, spacingHint, explainSpacing);
    explainSpacing(spacing->value());
    f = group("点网格和 TIN", "01", "tin");
    number("gridStep", "点网格间隔 (m)", 1, .01, 10000, 2);
    f->addRow(label("地面高程点 CSV · 三角网 OBJ", "fine"));
    f = group("训练与渲染高级设置", "01");
    auto backend = choices(uiItems({"自动 · 优先 CUDA", "仅 CPU"}));
    for (auto &card : hardware().cards) {
        while (backend->count() < card.id + 2)
            backend->addItem("CUDA 不可用");
        backend->addItem(QString("CUDA %1 · %2 MB").arg(card.id).arg(card.memoryMiB));
        backend->setItemData(backend->count() - 1, QString::fromStdString(card.name), Qt::ToolTipRole);
    }
    if (hardware().cards.size() > 1)
        backend->addItem("全部 CUDA · 并行分区", allGpus);
    controls["backend"] = backend;
    backend->setToolTip(hardware().cards.empty() ? QString::fromStdString(hardware().error)
                                                 : deviceLabel(0));
    f->addRow(uiText("训练与渲染"), backend);
    connect(backend, &QComboBox::currentIndexChanged, this, [this, backend](int i) {
        view->setBackend(backend->itemData(i).toInt() == allGpus ? allGpus : i);
    });
    check("resume", "保存并恢复训练断点", true);
    check("adaptive", "自适应高斯细分", true);
    check("quickPolish", "快速联合调色");
    controls["quickPolish"]->setToolTip(uiText("极高画质下减少自动训练步数和细分视角。最多 100 "
                                               "张航片时，CUDA 联合调色减至三轮，细节可能略有损失。"));
    check("shareDensity", "集群协作计算高斯细分视角");
    controls["shareDensity"]->setToolTip(
        "共享队列中由空闲节点分担高斯可见性与残差评分。建议高速共享存储。无返回时本机补算。");
    number("steps", "迭代次数", 0, 0, 20000, 0, "自动");
    number("tilePoints", "每块高斯上限", 0, 0, 500000, 0, "自动");
    f = group("点云控制与检查", "1");
    f->addRow(button("激光自标定 · 安装角", [this] {
        QDialog dialog(this);
        dialog.setWindowTitle(uiText("激光雷达自标定"));
        dialog.setMinimumWidth(580);
        QVBoxLayout body(&dialog);
        auto instructions = label(
            "导入交叉航带同名点 CSV。每行依次为点名、传感器坐标 XYZ、发射中心世界坐标 "
            "XYZ（米）、机体到世界的单位四元数 WXYZ。\n"
            "表头  target,x,y,z,sx,sy,sz,qw,qx,qy,qz\n"
            "每个点至少观测两次。每五个点留出一个检查。生成本地安装角改正矩阵，不能写入禅思设备。");
        instructions->setWordWrap(true);
        body.addWidget(instructions);
        auto result = new QPlainTextEdit;
        result->setReadOnly(true);
        body.addWidget(result);
        Json calibration;
        auto deliver = button("导出标定文件", [&] {
            auto out = QFileDialog::getSaveFileName(&dialog, "导出安装角改正矩阵",
                                                    path(dir, "boresight.json"), "JSON (*.json)");
            if (!out.isEmpty()) {
                require(out.endsWith(".json", Qt::CaseInsensitive) && !QFileInfo(out).exists(),
                        "本地安装角只能导出到新的 JSON 文件");
                save(out, calibration);
            }
        });
        deliver->setEnabled(false);
        body.addWidget(label("也可选择组合 POS 和带时间的同名点，表头 gpst,strip,x,y,z,target。"
                             "同名点应跨航带。也可选 gpst,strip,x,y,z,r,g,b 稀疏回波（最多 15 "
                             "万行），自动匹配至少三条航带的孤立特征。"));
        body.addWidget(button("从组合 POS 和回波自标定", [&] {
            auto track = QFileDialog::getOpenFileName(&dialog, "选择组合姿态", dir, "CSV (*.csv *.CSV)");
            if (track.isEmpty())
                return;
            auto targets = QFileDialog::getOpenFileName(&dialog, "选择稀疏回波或带时间的同名点", dir,
                                                        "CSV (*.csv *.CSV)");
            if (targets.isEmpty())
                return;
            deliver->setEnabled(false);
            result->clear();
            calibration = calibrateTrack(track, targets);
            result->setPlainText(QString::fromUtf8(QJsonDocument(calibration).toJson()));
            deliver->setEnabled(true);
        }));
        body.addLayout(row({button(
                                "导入观测并自标定",
                                [&] {
                                    auto fn = QFileDialog::getOpenFileName(&dialog, "选择同名点观测",
                                                                           dir, "CSV (*.csv *.CSV)");
                                    if (fn.isEmpty())
                                        return;
                                    deliver->setEnabled(false);
                                    result->clear();
                                    calibration = boresight(fn);
                                    result->setPlainText(
                                        QString("独立检查 RMS  %1 m → %2 m\n")
                                            .arg(calibration["checkBeforeMeters"].toDouble(), 0, 'f', 4)
                                            .arg(calibration["checkAfterMeters"].toDouble(), 0, 'f', 4) +
                                        QString::fromUtf8(QJsonDocument(calibration).toJson()));
                                    deliver->setEnabled(true);
                                },
                                "primary"),
                            deliver}));
        dialog.exec();
    }));

    f->addRow(row({button("POS 解算", [this] { flightTrack(true); }),
                   button("裁切航线", [this] { flightTrack(false); })}));
    f->addRow(button("激光观测解算", laserInput));
    check("timeCrop", "按点时间裁切航线区段");
    controls["timeCrop"]->setToolTip("按 LAS 原始 GPS 时间字段，含起止秒。各输入文件时间制必须相同。");
    number("timeFrom", "起点 (s)", 0, 0, 1.e10, 4);
    number("timeTo", "终点 (s)", 0, 0, 1.e10, 4);
    check("cloudBlocks", "兴趣区域与分块 · 每块单独保存");
    controls["cloudBlockMode"] = choices({"自动分块", "自定义内存分块", "自定义边长分块"});
    f->addRow(uiText("分块方式"), controls["cloudBlockMode"]);
    number("cloudGB", "分块内存 (G)", 1, .001, 1024, 3);
    number("cloudEdge", "分块边长 (m)", 100, .01, 1000000, 2);
    number("cloudShiftX", "起点偏移 X (m)", 0, -1.e7, 1.e7, 2);
    number("cloudShiftY", "起点偏移 Y (m)", 0, -1.e7, 1.e7, 2);
    auto forget = [this] {
        if (!loading)
            cfg.remove("gridPlan");
    };
    for (auto key : {"cloudGB", "cloudEdge", "cloudShiftX", "cloudShiftY"})
        connect(static_cast<QDoubleSpinBox *>(controls[key]), &QDoubleSpinBox::valueChanged, this,
                forget);
    connect(static_cast<QComboBox *>(controls["cloudBlockMode"]), &QComboBox::currentIndexChanged, this,
            forget);
    f->addRow(row(
        {button("分块选择",
                [this] {
                    auto &s = view->scene;
                    auto settings = values();
                    auto g = laserGrid(s, settings);
                    QDialog d(this);
                    d.setWindowTitle("兴趣区域与分块 · 选择输出范围");
                    d.resize(830, 650);
                    QVBoxLayout layout(&d);
                    QLabel summary;
                    layout.addWidget(&summary);
                    QMap<QString, QPoint> cells;
                    for (auto &p : s.points) {
                        auto a = p.p + s.origin;
                        auto key = g.key(a);
                        if (!cells.contains(key))
                            cells[key] = {int(std::floor((a[0] - g.x) / g.side)),
                                          int(std::floor((a[1] - g.y) / g.side))};
                        require(cells.size() <= 4096, "预览块数超过 4096，请增大边长");
                    }
                    QGraphicsScene scene;
                    QGraphicsView preview(&scene);
                    QSet<QString> active;
                    for (auto k : cfg["gridPlan"].toObject()["blocks"].toArray())
                        if (cells.contains(k.toString()))
                            active.insert(k.toString());
                    QMap<QString, QGraphicsRectItem *> boxes;
                    auto refresh = [&] {
                        summary.setText(QString("边长 %1 m   ·   已选 %2 / %3   ·   "
                                                "蓝框选中，未选择时输出全部。使用当前显示点云预览。")
                                            .arg(g.side, 0, 'f', 2)
                                            .arg(active.size())
                                            .arg(cells.size()));
                        for (auto i = boxes.begin(); i != boxes.end(); ++i) {
                            auto selected = active.contains(i.key());
                            i.value()->setPen(
                                QPen(QColor(selected ? "#339bff" : "#111319"), selected ? 3 : 1));
                            i.value()->setBrush(QColor(selected ? "#345789" : "#596469"));
                        }
                    };
                    for (auto it = cells.begin(); it != cells.end(); ++it) {
                        auto point = it.value();
                        auto tile = scene.addRect(50. * point.x(), -50. * (point.y() + 1.), 50., 50.);
                        boxes[it.key()] = tile;
                        tile->setToolTip(it.key());
                    }
                    QPainterPath shape;
                    for (size_t i = 0; i < s.points.size();
                         i += std::max<size_t>(1, s.points.size() / 60000)) {
                        auto p = s.points[i].p + s.origin;
                        shape.addRect(50. * (p[0] - g.x) / g.side, -50. * (p[1] - g.y) / g.side, .28,
                                      .28);
                    }
                    auto dots = scene.addPath(shape, QPen(QColor("#d2e5c4"), 0));
                    dots->setAcceptedMouseButtons(Qt::NoButton);

                    class TilePicker : public QObject {
                      public:
                        std::function<void(QPoint)> clicked;
                        bool eventFilter(QObject *, QEvent *event) override {
                            if (event->type() != QEvent::MouseButtonPress)
                                return false;
                            auto e = static_cast<QMouseEvent *>(event);
                            if (e->button() != Qt::LeftButton)
                                return false;
                            clicked(e->pos());
                            return true;
                        }
                    } picker;
                    picker.clicked = [&](QPoint pos) {
                        auto p = preview.mapToScene(pos);
                        for (auto it = boxes.begin(); it != boxes.end(); ++it)
                            if (it.value()->rect().contains(p)) {
                                if (!active.remove(it.key()))
                                    active.insert(it.key());
                                refresh();
                                return;
                            }
                    };
                    preview.viewport()->installEventFilter(&picker);
                    layout.addWidget(&preview, 1);
                    layout.addLayout(row({button("重置",
                                                 [&] {
                                                     active.clear();
                                                     refresh();
                                                 }),
                                          button("应用分块方案", [&] { d.accept(); }, "primary")}));
                    QTimer::singleShot(0, &d, [&] {
                        preview.fitInView(scene.itemsBoundingRect(), Qt::KeepAspectRatio);
                    });
                    refresh();
                    if (d.exec()) {
                        Array ids;
                        for (auto &k : cells.keys())
                            if (active.contains(k))
                                ids.append(k);
                        cfg["gridPlan"] = Json{
                            {"x", g.x}, {"y", g.y}, {"side", g.side}, {"epsg", s.epsg}, {"blocks", ids}};
                        for (auto key : {"cloudBlocks", "pc"})
                            static_cast<QCheckBox *>(controls[key])->setChecked(true);
                        store();
                        hint->setText(ids.isEmpty() ? "已应用全部分块"
                                                    : QString("已选 %1 个点云分块").arg(ids.size()));
                    }
                }),
         button("重置分块", [this] {
             cfg.remove("gridPlan");
             store();
             hint->setText("已重置分块范围");
         })}));
    check("rgbShift", "RGB 航带水平精度优化");
    controls["rgbShift"]->setToolTip(
        "已解算彩色 LAS / LAZ，按来源编号检查 40 cm 内的偏移，保留独立检查区。");
    check("stripFit", "精度优化 · 已解算航带高程平差");
    controls["stripFit"]->setToolTip(
        "需不同 Point Source "
        "ID。以覆盖最大的来源为参考，留出区域检验通过后才执行高程改正，不更改传感器内参。");
    check("stripReport", "航线精度报告");
    f->addRow(row({button("导入航线姿态",
                          [this] {
                              auto file = QFileDialog::getOpenFileName(
                                  this, "CSV · 航带编号、秒、东、北、高度(m)、横滚角和俯仰角(°)", {},
                                  "CSV (*.csv *.CSV)");
                              if (file.isEmpty())
                                  return;
                              auto rows = readFlightRows(file);
                              cfg["flightSamples"] = rows;
                              static_cast<QCheckBox *>(controls["stripReport"])->setChecked(true);
                              store();
                              hint->setText(QString("已导入 %1 个姿态记录").arg(rows.size()));
                          }),
                   button("移除姿态", [this] {
                       cfg.remove("flightSamples");
                       store();
                       hint->setText("已移除航线姿态");
                   })}));
    f->addRow(button("查看航线精度报告", [this] {
        auto folder = path(runDir, "report/flight_strip_accuracy");
        require(!runDir.isEmpty() && QFileInfo(folder).isDir(), "当前批次没有航线精度报告");
        require(QDesktopServices::openUrl(QUrl::fromLocalFile(folder)), "无法打开 " + folder);
    }));
    check("balanceStrips", "航带光照均衡 · 已解算 RGB");
    controls["balanceStrips"]->setToolTip(
        "需要不同 Point Source ID 表示不同航带。在重叠 0.5 m 体素计算亮度增益，需至少 16 个重叠体素。");
    check("laserFit", "以控制点拟合三维相似变换");
    f->addRow(row(
        {button(
             "导入同名点",
             [this] {
                 auto file = QFileDialog::getOpenFileName(
                     this, "实测 XYZ、已知 XYZ、角色 check 或 control", {}, "CSV (*.csv *.txt)");
                 if (file.isEmpty())
                     return;
                 QFile input(file);
                 require(input.open(QFile::ReadOnly), "无法读取点云控制点");
                 Array rows;
                 int checks = 0;
                 while (!input.atEnd()) {
                     auto line = QString::fromUtf8(input.readLine()).trimmed();
                     if (line.isEmpty() || line.startsWith("#"))
                         continue;
                     auto fields = line.split(QRegularExpression("[,;\\s]+"));
                     require(fields.size() >= 6, "需要实测 XYZ、已知 XYZ，最后一列可指定 check");
                     auto read = [&](int from) {
                         V v;
                         for (int k = 0; k < 3; k++) {
                             bool ok;
                             v[k] = fields[from + k].toDouble(&ok);
                             require(ok && std::isfinite(v[k]), "每行前六列必须是米制坐标");
                         }
                         return arr(v);
                     };
                     QString role = fields.value(6, "control").toLower();
                     require(role == "control" || role == "check", "角色须为 control 或 check");
                     rows.append(
                         Json{{"observed", read(0)}, {"known", read(3)}, {"check", role == "check"}});
                     if (role == "check")
                         checks++;
                 }
                 require(!rows.empty(), "没有有效点");
                 cfg["laserControl"] = rows;
                 cfg.remove("roi");
                 cfg.remove("water");
                 store();
                 hint->setText(
                     QString("已载入 %1 个控制点和 %2 个检查点").arg(rows.size() - checks).arg(checks));
             }),
         button("清除", [this] {
             cfg.remove("laserControl");
             cfg.remove("roi");
             cfg.remove("water");
             store();
         })}));
    f = group("栅格数值校正", "23");
    computation("computeRaster");
    number("orthoGsd", "航测像元大小", 0, 0, 1.e4, 5, "自动");
    extent("roi");
    number("rasterEpsg", "源 EPSG", 0, 0, 999999, 0, "读取文件");
    number("mapEpsg", "输出 EPSG", 0, 0, 999999, 0, "沿用 / 自动");
    controls["mapEpsg"]->setToolTip("米制投影坐标系。已定位栅格以最近邻重投影，航测序列在空三时应用。");
    number("rasterTile", "分幅边长 (px)", 0, 0, 8192, 0, "不分幅");
    number("gain", "乘数", 1, -100000, 100000, 7);
    number("bias", "偏移", 0, -100000, 100000, 5);
    f = group("多光谱输出", "2");
    check("fourBands", "四波段 · 绿、红、红边、近红外");
    controls["fourBands"]->setToolTip(
        "单波段文件按 G、R、RE、NIR 后缀分组。四波段不生成蓝光和真彩色图。关闭时使用含蓝光的五波段。");
    check("alignBands", "以绿波段为基准配准平移");
    controls["alignBands"]->setToolTip(
        "适用于同尺寸、小偏移的独立通道。纹理不足或匹配不可靠时停止，请检查配准。");
    check("calibrate", "使用标定板替代手工乘数和偏移");
    f->addRow(button("标定板与反射率", [this] { panels(); }));
    check("bandFiles", "输出各单波段 TIFF", true);
    check("rgb", "输出 RGB 真彩色", true);
    f = group("历史批次与成果", "0123");
    for (QString key : {"融合与基站", "定位与空三高级设置", "坐标与采样"}) {
        auto card = sectionBoxes[key];
        form->removeWidget(card);
        form->insertWidget(form->count() - 1, card);
    }
    auto output = new QWidget;
    auto list = new QVBoxLayout(output);
    list->setContentsMargins(0, 0, 0, 0);
    f->addRow(output);
    form->addStretch();
    history = new QComboBox;
    list->addWidget(label("历史批次", "blue"));
    list->addWidget(history);
    connect(history, &QComboBox::activated, this, [this] { guarded(this, [this] { changeRun(); }); });
    auto summary = label("", "summary");
    summary->setWordWrap(true);
    summary->setTextInteractionFlags(Qt::TextSelectableByMouse);
    list->addWidget(button("地块与处方图", [this] { field(); }, "fieldTool"));
    list->addWidget(button("照片测温与叠加", [this] { thermalPhoto(); }, "heatTool"));
    list->addWidget(button("巡检航点规划", [this] { inspection(); }, "inspectTool"));
    list->addWidget(summary);
    list->addWidget(button("质量报告 PDF", [this] {
        require(!runDir.isEmpty(), "尚无成果");
        QDesktopServices::openUrl(QUrl::fromLocalFile(path(runDir, "quality.pdf")));
    }));
    auto mapReport = button(
        "二维质量报告 PDF",
        [this] {
            auto root = layers->currentData().toString().startsWith("3dgs/") ? "3dgs/3dgs_dom_tif/" : "";
            auto file = path(runDir, QString(root) + "quality-2d.pdf");
            if (!QFileInfo::exists(file))
                file = path(runDir, "quality-2d.pdf");
            if (!QFileInfo::exists(file))
                file = path(runDir, "3dgs/3dgs_dom_tif/quality-2d.pdf");
            require(!runDir.isEmpty() && QFileInfo::exists(file) &&
                        QDesktopServices::openUrl(QUrl::fromLocalFile(file)),
                    "此批次没有二维报告或未安装 PDF 阅读器");
        },
        "mapReport");
    list->addWidget(mapReport);
    auto cameraRow =
        row({button("相机残差 CSV",
                    [this] {
                        auto f = path(runDir, "cameras.csv");
                        require(!runDir.isEmpty() && QFileInfo::exists(f), "此批次没有相机明细");
                        QDesktopServices::openUrl(QUrl::fromLocalFile(f));
                    }),
             button("曝光检查 CSV", [this] {
                 auto f = path(runDir, "gnss/exposures.csv");
                 require(!runDir.isEmpty() && QFileInfo::exists(f), "此批次没有定位明细");
                 QDesktopServices::openUrl(QUrl::fromLocalFile(f));
             })});
    auto reportLinks = new QWidget;
    reportLinks->setObjectName("cameraReports");
    reportLinks->setLayout(cameraRow);
    list->addWidget(reportLinks);
    list->addWidget(button(
        "像控点逐点误差 CSV",
        [this] {
            auto file = path(runDir, "control.csv");
            require(!runDir.isEmpty() && QFileInfo::exists(file), "没有像控点明细");
            QDesktopServices::openUrl(QUrl::fromLocalFile(file));
        },
        "controlReport"));
    list->addWidget(button("打开成果目录", [this] {
        QDesktopServices::openUrl(QUrl::fromLocalFile(runDir.isEmpty() ? dir : runDir));
    }));
    list->addWidget(button("标注与量算记录", [this] { measurements(); }));
    list->addWidget(button("重置兴趣区域 ROI", [this] {
        cfg.remove("roi");
        view->clear();
        store();
        hint->setText("已恢复完整范围");
    }));
    list->addWidget(button("清除水面平整区", [this] {
        cfg.remove("water");
        view->clear();
        store();
        hint->setText("已清除水面平整区");
    }));
    list->addStretch();
    at = button("单独空三", [this] { submit(true); }, "flat");
    start = button("开始重建", [this] { submit(start->property("atOnly").toBool()); }, "primary");
    l->addWidget(start);
    l->addLayout(row({button("处理参数存为模板", [this] { templates(true); }, "link"), at}));
    for (auto control : controls) {
        auto changed = [this] {
            if (loading || dir.isEmpty())
                return;
            preset->setCurrentIndex(0);
            cfg.remove("template");
            updateActions();
        };
        if (auto c = qobject_cast<QCheckBox *>(control))
            connect(c, &QCheckBox::toggled, this, changed);
        if (auto c = qobject_cast<QComboBox *>(control))
            connect(c, &QComboBox::currentIndexChanged, this, changed);
        if (auto c = qobject_cast<QDoubleSpinBox *>(control))
            connect(c, &QDoubleSpinBox::valueChanged, this, changed);
    }
    return w;
}
QWidget *Window::viewport() {
    auto w = new QWidget;
    auto l = new QVBoxLayout(w);
    l->setContentsMargins(0, 0, 0, 0);
    l->setSpacing(4);
    view = new View;
    view->info = [this](QString text) { hint->setText(text); };
    view->onMark = [this](Json m) { appendMark(m); };
    view->onThermal = [this](QPointF p) { thermalPhoto(p); };
    results = new QWidget;
    results->setObjectName("panel");
    layers = new QComboBox;
    layers->setMinimumWidth(145);
    layers->setPlaceholderText(uiText("素材预览"));
    layers->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    connect(layers, &QComboBox::activated, this, [this] { guarded(this, [this] { changeLayer(); }); });
    auto orbitButton = new QPushButton(uiText("拖动旋转"));
    orbitButton->setCheckable(true);
    orbitButton->setObjectName("dragOrbit");
    orbitButton->setStyleSheet("QPushButton:checked {background:#1567bf; color:white;}");
    orbitButton->setToolTip("浏览时左键拖动旋转，Shift 加左键平移。也可按住滚轮或 Alt 加左键旋转。");
    connect(orbitButton, &QPushButton::toggled, this, [this](bool on) {
        view->leftOrbit = on;
        if (on)
            mode->setCurrentIndex(0);
        hint->setText(on ? "左键旋转 · Shift 加左键平移 · 滚轮缩放"
                         : "左键平移 · 中键或 Alt 加左键旋转 · 滚轮缩放");
    });
    auto top = row({layers,
                    button(
                        "正视", [this] { view->front(); }, "flat"),
                    button(
                        "俯视", [this] { view->top(); }, "flat"),
                    orbitButton,
                    button(
                        "自动旋转", [this] { view->rotate(); }, "flat"),
                    button("适配", [this] { view->reset(); }, "flat")});
    top->addWidget(button(
        "航片视角",
        [this] {
            auto &s = view->visual();
            bool estimated = bool(view->estimated);
            require(s.splat && !s.cameras.empty(), "请先打开已训练的高斯图层");
            QDialog dlg(this);
            dlg.setWindowTitle(uiText("高斯模型 · 航片视角"));
            QVBoxLayout layout(&dlg);
            dlg.resize(1024, 700);
            QComboBox camera, edge, filter;
            camera.setObjectName("cameraChoice");
            camera.setMaximumWidth(300);
            filter.setObjectName("cameraFilter");
            auto scores = estimated ? Json{} : load(path(runDir, "benchmark.json"));
            auto review = load(path(runDir, "review.json"));
            auto measured = scores["training_views"].toArray();
            auto compared = review["rows"].toArray();
            QMap<int, Json> perView, baseline;
            int count = 0;
            if (measured.size() == qsizetype(s.cameras.size())) {
                for (int i = 0; i < measured.size(); ++i) {
                    auto score = measured.at(i).toObject();
                    if (score["photo"].toString() != QFileInfo(s.cameras[i].file).fileName())
                        continue;
                    perView[i] = score;
                    if (compared.size() != measured.size() || review["edge"] != scores["edge"])
                        continue;
                    auto r = compared.at(i).toObject();
                    if (r["i"].toInt() != i + 1 || r["photo"] != score["photo"] ||
                        !r["now"].isDouble() ||
                        std::abs(r["now"].toDouble() - score["outer_psnr_db"].toDouble()) > .00001)
                        continue;
                    baseline[i] = r;
                    count += r["weak"].toBool();
                }
            }
            filter.addItem("全部机位", 0);
            if (count > 0)
                filter.addItem(QString("重点机位 (%1)").arg(count), 1);
            if (perView.size() == qsizetype(s.cameras.size())) {
                filter.addItem("外圈背景从多到少", 2);
                filter.addItem("外圈画质从低到高", 3);
                if (baseline.size() == measured.size()) {
                    int loss = 0, gaps = 0;
                    for (auto r : baseline) {
                        loss += r["now"].toDouble() < r["old"].toDouble();
                        gaps += r["newbg"].toDouble() > r["oldbg"].toDouble();
                    }
                    if (loss)
                        filter.addItem(QString("外圈 PSNR 下降 (%1)").arg(loss), 4);
                    if (gaps)
                        filter.addItem(QString("外圈背景增加 (%1)").arg(gaps), 5);
                }
            }
            filter.setVisible(filter.count() > 1);
            auto populate = [&] {
                QSignalBlocker block(camera);
                int current = camera.count() ? camera.currentData().toInt() : -1;
                camera.clear();
                auto key = filter.currentData().toInt();
                QList<int> ids;
                for (int i = 0; i < int(s.cameras.size()); ++i) {
                    auto r = baseline.value(i);
                    if (key == 1 && !r["weak"].toBool())
                        continue;
                    if (key == 4 && r["now"].toDouble() >= r["old"].toDouble())
                        continue;
                    if (key == 5 && r["newbg"].toDouble() <= r["oldbg"].toDouble())
                        continue;
                    ids << i;
                }
                if (key >= 2)
                    std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
                        if (key == 4 || key == 5) {
                            auto delta = [&](int i) {
                                auto r = baseline.value(i);
                                return key == 4 ? r["now"].toDouble() - r["old"].toDouble()
                                                : r["oldbg"].toDouble() - r["newbg"].toDouble();
                            };
                            return delta(a) < delta(b);
                        }
                        auto x = perView.value(a), y = perView.value(b);
                        return key == 2
                                   ? x["outer_bg_percent"].toDouble() > y["outer_bg_percent"].toDouble()
                                   : x["outer_psnr_db"].toDouble() < y["outer_psnr_db"].toDouble();
                    });
                for (int i : ids)
                    camera.addItem(
                        QString("%1   %2").arg(i + 1).arg(QFileInfo(s.cameras[i].file).fileName()), i);
                camera.setCurrentIndex(key < 2 ? std::max(0, camera.findData(current)) : 0);
            };
            populate();
            edge.addItems({"960", "1280", "1600", "2560", "3840"});
            edge.setCurrentIndex(1);
            QSlider sweep(Qt::Horizontal);
            sweep.setObjectName("comparisonPosition");
            sweep.setRange(0, 100);
            sweep.setValue(50);
            QLabel left(uiText("原片")), right("渲染");
            QLabel metrics;

            QShortcut previous(QKeySequence(Qt::Key_Left), &dlg),
                next(QKeySequence(Qt::Key_Right), &dlg);
            connect(&previous, &QShortcut::activated, &dlg,
                    [&] { camera.setCurrentIndex(std::max(0, camera.currentIndex() - 1)); });
            connect(&next, &QShortcut::activated, &dlg, [&] {
                camera.setCurrentIndex(std::min(camera.count() - 1, camera.currentIndex() + 1));
            });
            PhotoCompare photo;
            QCheckBox original(uiText("对比原片")), inspect("覆盖检查");
            QLabel legend;
            inspect.setToolTip(
                "按背景色估算缺口。检查相对高程范围内是否存在其他相机视野，不判定遮挡和匹配质量。");
            Compute engine(s, values()["backend"].toInt());
            QImage output, shown;
            auto displayPair = [&] {
                photo.showPair(original.isChecked() ? output : shown,
                               original.isChecked() ? shown : QImage(), sweep.value() / 100.);
            };
            int rendered = -1, resolution = 0;
            auto draw = [&] {
                guarded(&dlg, [&] {
                    int index = camera.currentData().toInt();
                    int pixels = edge.currentText().toInt();
                    if (rendered != index || resolution != pixels) {
                        output = engine.perspective(s, index, pixels);
                        rendered = index;
                        resolution = pixels;
                    }
                    shown = output;
                    metrics.clear();
                    if (scores["edge"].toInt() == pixels && perView.contains(index)) {
                        auto score = perView.value(index);
                        QString note =
                            QString("训练视图   ·   整图 %1 dB    外圈 %2 dB    外圈背景 %3 %")
                                .arg(score["psnr"].toDouble(), 0, 'f', 2)
                                .arg(score["outer_psnr_db"].toDouble(), 0, 'f', 2)
                                .arg(score["outer_bg_percent"].toDouble(), 0, 'f', 3);
                        if (baseline.contains(index)) {
                            auto r = baseline.value(index);
                            auto db = score["outer_psnr_db"].toDouble() - r["old"].toDouble();
                            auto bg = score["outer_bg_percent"].toDouble() - r["oldbg"].toDouble();
                            note += QString("   ·   较上版外圈 %1%2 dB    背景 %3%4 个百分点")
                                        .arg(db >= 0 ? "+" : "")
                                        .arg(db, 0, 'f', 2)
                                        .arg(bg >= 0 ? "+" : "")
                                        .arg(bg, 0, 'f', 3);
                        }
                        metrics.setText(note);
                    }
                    if (estimated)
                        metrics.setText(view->layer == edgeFile
                                            ? "单视角区域为估计高程 · 仅供浏览，测绘与分数请切回主模型"
                                            : "散点抑制仅用于预览，测绘与分数请切回主模型");
                    metrics.setVisible(!metrics.text().isEmpty());
                    for (QWidget *w : QList<QWidget *>{&sweep, &left, &right})
                        w->setVisible(original.isChecked());
                    inspect.setEnabled(!original.isChecked());
                    legend.setVisible(inspect.isChecked() && !original.isChecked());
                    if (original.isChecked()) {
                        QImageReader reader(s.cameras[index].file);
                        reader.setAutoTransform(true);
                        reader.setScaledSize(output.size());
                        shown = reader.read();
                        if (shown.isNull())
                            shown = fallbackPhoto(s.cameras[index].file, 1600);
                    } else if (inspect.isChecked()) {
                        auto report = coverage(s, index, shown);
                        double pct = 100. / report["total_pixels"].toInt();
                        legend.setText(
                            QString("<b style='color:#ed5060'>红色</b> 高程范围内无其他视野 %1%　<b "
                                    "style='color:#ffb521'>黄色</b> 可能重叠 "
                                    "%2%　按整幅背景色估算，导出保留纯渲染图")
                                .arg(pct * report["outside_other_views_pixels"].toInt(), 0, 'f', 2)
                                .arg(pct * report["possible_overlap_pixels"].toInt(), 0, 'f', 2));
                    }
                    displayPair();
                    dlg.setWindowTitle("高斯模型 · " + engine.label + " · " + camera.currentText());
                });
            };
            layout.addLayout(
                row({&camera,
                     button("上一张",
                            [&] { camera.setCurrentIndex(std::max(0, camera.currentIndex() - 1)); }),
                     button("下一张",
                            [&] {
                                camera.setCurrentIndex(
                                    std::min(camera.count() - 1, camera.currentIndex() + 1));
                            }),
                     &edge, &original, &inspect, button("导出渲染图", [&] {
                         auto dest = QFileDialog::getSaveFileName(
                             &dlg, uiText("导出渲染图"),
                             QFileInfo(s.cameras[camera.currentData().toInt()].file).completeBaseName() +
                                 "_GS.png",
                             "PNG (*.png)");
                         if (!dest.isEmpty())
                             require(output.save(dest), "渲染图写入失败");
                     })}));
            layout.addLayout(row({&filter, button("适配", [&] { photo.zoom(0); }),
                                  button("原尺寸", [&] { photo.zoom(1); }),
                                  label("滚轮缩放，拖动平移，双击切换显示比例", "fine")}));
            connect(&filter, &QComboBox::currentIndexChanged, &dlg, [&] {
                populate();
                draw();
            });
            layout.addWidget(&photo, 1);
            layout.addLayout(row({&left, &sweep, &right}));
            layout.addWidget(&metrics);
            connect(&sweep, &QSlider::valueChanged, &dlg, displayPair);
            connect(&camera, &QComboBox::currentIndexChanged, &dlg, draw);
            connect(&edge, &QComboBox::currentIndexChanged, &dlg, draw);
            layout.addWidget(&legend);
            connect(&inspect, &QCheckBox::toggled, &dlg, draw);
            connect(&original, &QCheckBox::toggled, &dlg, draw);
            draw();
            dlg.exec();
        },
        "flat"));

    top->addStretch();
    top->addWidget(button(
        "截图",
        [this] {
            auto file = QFileDialog::getSaveFileName(this, "保存视图", "view.png", "PNG (*.png)");
            if (!file.isEmpty())
                require(view->grab().save(file), "截图失败");
        },
        "flat"));
    top->setContentsMargins(6, 5, 6, 5);
    results->setLayout(top);
    l->addWidget(view, 1);
    l->addWidget(results);
    tools = new QWidget;
    tools->setObjectName("panel");
    mode = choices({"浏览", "坐标点", "折线距离", "投影面积", "挖填体积", "兴趣区域 ROI", "水面平整"});
    connect(mode, &QComboBox::currentIndexChanged, this, [this](int i) {
        view->clear();
        view->tool = i;
        if (i)
            results->findChild<QPushButton *>("dragOrbit")->setChecked(false);
        if (!i)
            roiKey = "roi";
        hint->setText(i ? "左键添加，拖动修正，右键结束，Shift + 左键平移"
                        : "中键或 Alt 加左键旋转  ·  左键平移  ·  滚轮缩放");
        if (i >= 5)
            view->top();
    });
    auto bottom = row({mode,
                       button(
                           "撤销点", [this] { view->undo(); }, "flat"),
                       button(
                           "清空", [this] { view->clear(); }, "flat"),
                       button("量算记录", [this] { measurements(); }, "flat")});
    auto temp = new QCheckBox(uiText("临时量算"));
    auto ranges = new QPushButton(uiText("范围"));
    auto options = new QMenu(ranges);
    ranges->setMenu(options);
    options->addAction(uiText("自动范围"), view,
                       [this] { guarded(this, [this] { view->regionBounds(false); }); });
    options->addAction(uiText("最大范围"), view,
                       [this] { guarded(this, [this] { view->regionBounds(true); }); });
    options->addAction(uiText("清空边界"), view, &View::clear);
    options->addAction(uiText("重置已保存范围"), view, [this] {
        guarded(this, [this] {
            cfg.remove(roiKey);
            store();
            view->clear();
        });
    });
    auto apply = button(
        "应用",
        [this] {
            view->applyBoundary();
            mode->setCurrentIndex(0);
        },
        "primary");
    ranges->hide();
    apply->hide();
    bottom->addWidget(ranges);
    bottom->addWidget(apply);
    bottom->addWidget(temp);
    connect(mode, &QComboBox::currentIndexChanged, this, [=](int i) {
        ranges->setVisible(i == 5);
        apply->setVisible(i >= 5);
        temp->setVisible(i < 5);
    });
    connect(temp, &QCheckBox::toggled, view, [this](bool on) { view->temporary = on; });
    auto plane = choices({"最低点基准", "拟合平均面"});
    plane->setObjectName("volumePlane");
    plane->hide();
    bottom->addWidget(plane);
    connect(mode, &QComboBox::currentIndexChanged, plane, [plane](int i) { plane->setVisible(i == 4); });
    connect(plane, &QComboBox::currentIndexChanged, view, [this](int i) {
        view->fitPlane = i == 1;
        view->update();
    });
    bottom->addStretch();
    bottom->addWidget(button(
        "色带",
        [this] {
            auto layer = layers->currentData().toString();
            require(layer.endsWith(".tif"), "先选择单波段二维成果");
            QDialog d(this);
            d.setWindowTitle(uiText("栅格显示"));
            QFormLayout form(&d);
            auto color = choices(
                {"涡轮", "翠绿", "熔岩", "彩虹", "热度", "灰白", "海洋", "岩浆", "光谱", "蓝黄"});
            form.addRow(uiText("调色盘"), color);
            QLineEdit min, max;
            min.setPlaceholderText(uiText("自动"));
            max.setPlaceholderText(uiText("自动"));
            auto range = rasterRange(path(runDir, layer));
            QSlider a(Qt::Horizontal), b(Qt::Horizontal);
            for (auto slider : {&a, &b}) {
                auto editor = slider == &a ? &min : &max;
                slider->setRange(0, 1000);
                slider->setValue(slider == &a ? 0 : 1000);
                editor->setText(QString::number(slider == &a ? range.first : range.second, 'g', 8));
                connect(slider, &QSlider::valueChanged, &d, [=](int n) {
                    editor->setText(
                        QString::number(range.first + (range.second - range.first) * n / 1000., 'g', 8));
                });
            }
            form.addRow(uiText("下限"), &a);
            form.addRow(uiText("上限"), &b);
            form.addRow(uiText("最小值"), &min);
            form.addRow(uiText("最大值"), &max);
            form.addRow(button("应用", [&] { d.accept(); }, "primary"));
            if (d.exec()) {
                view->display(runDir, layer, color->currentIndex(), min.text().toDouble(),
                              max.text().toDouble());
                view->refreshPins(dir, history->currentText());
            }
        },
        "flat"));
    for (int i : {1, -1})
        bottom->addWidget(button(i > 0 ? "＋" : "－", [this, i] { view->zoom(i); }, "flat"));
    bottom->setContentsMargins(6, 5, 6, 5);
    tools->setLayout(bottom);
    l->addWidget(tools);
    return w;
}
} // namespace mg
