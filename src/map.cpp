#include "ui.h"
#include <QNetworkDiskCache>
#include <QUdpSocket>
#ifdef QT_DBUS_LIB
#include <QtDBus/QtDBus>
#include <QtConcurrent/QtConcurrentRun>
#endif
#include <gdal_priv.h>
#include <gdalwarper.h>
namespace mg {
static QPointF merc(QPointF p) {
    return {(p.x() + 180) / 360.,
            .5 - std::asinh(std::tan(std::clamp(p.y(), -85., 85.) * CV_PI / 180)) / (2 * CV_PI)};
}
static QPointF geo(QPointF p) {
    return {p.x() * 360 - 180, std::atan(std::sinh((.5 - p.y()) * 2 * CV_PI)) * 180 / CV_PI};
}
QPointF Map::screen(QPointF ll) const {
    return (merc(ll) - centre) * (256 << level) + QPointF(width() / 2., height() / 2.);
}
#ifdef QT_DBUS_LIB
// Request a single city-level fix through the OS. Never start a location client
// at launch, on project open, or during offline map browsing.
static QPointF systemPosition(std::atomic_bool &stop) {
    auto bus = QDBusConnection::systemBus();
    QString service = "org.freedesktop.GeoClue2";
    QDBusInterface manager(service, "/org/freedesktop/GeoClue2/Manager", service + ".Manager", bus);
    manager.setTimeout(6000);
    QDBusReply<QDBusObjectPath> path = manager.call("GetClient");
    require(path.isValid(), "无法连接 GeoClue，请检查系统定位服务");
    QDBusInterface client(service, path.value().path(), service + ".Client", bus);
    client.setTimeout(12000);
    require(client.setProperty("DesktopId", QString("mapping-gs")) &&
                client.setProperty("RequestedAccuracyLevel", uint(4)),
            "系统定位服务未接受请求");
    QDBusReply<void> started = client.call("Start");
    require(started.isValid(), "本机定位未获授权或服务不可用 " + started.error().message());
    auto close = qScopeGuard([&] { client.call(QDBus::NoBlock, "Stop"); });
    for (int n = 0; n < 40 && !stop; ++n) {
        auto key = client.property("Location").value<QDBusObjectPath>().path();
        if (key.startsWith("/org/freedesktop/GeoClue2/Location/")) {
            QDBusInterface loc(service, key, service + ".Location", bus);
            loc.setTimeout(2000);
            bool lon = false, lat = false;
            QPointF q(loc.property("Longitude").toDouble(&lon), loc.property("Latitude").toDouble(&lat));
            if (lon && lat && std::abs(q.x()) <= 180 && std::abs(q.y()) <= 85)
                return q;
        }
        QThread::msleep(250);
    }
    throw std::runtime_error("未获取到城市位置，请检查本机网络和定位权限");
}
#endif
// Only a local, explicitly connected receiver can supply a map position.
// No datum conversion or project POS updates are performed here.
std::optional<QPointF> aircraftGga(QByteArray row) {
    row = row.trimmed();
    if (row.size() > 160 || row.size() < 15 || !row.startsWith('$') || row[6] != ',' ||
        row.mid(3, 3) != "GGA" || row.indexOf('*') != row.size() - 3)
        return {};
    bool ok = false;
    int crc = row.right(2).toInt(&ok, 16);
    if (!ok)
        return {};
    for (auto c : row.mid(1, row.size() - 4))
        crc ^= quint8(c);
    if (crc)
        return {};
    auto cells = row.split(',');
    int quality = cells.value(6).toInt(&ok);
    if (!ok || quality < 1 || quality > 5)
        return {};
    auto angle = [&](int idx, int limit, char positive, char negative) {
        bool valid = false;
        double v = cells.value(idx).toDouble(&valid);
        auto side = cells.value(idx + 1);
        if (!valid || !std::isfinite(v) || v < 0 || v > limit * 100 || side.size() != 1 ||
            (side[0] != positive && side[0] != negative))
            return double(NAN);
        int degrees = int(v / 100);
        double minutes = v - 100 * degrees;
        if (minutes >= 60.)
            return double(NAN);
        return (degrees + minutes / 60.) * (side[0] == positive ? 1. : -1.);
    };
    QPointF p(angle(4, 180, 'E', 'W'), angle(2, 90, 'N', 'S'));
    if (!std::isfinite(p.x() + p.y()) || std::abs(p.y()) > 85.)
        return {};
    return p;
}
Map::Map() {
    static const unsigned char data[] = {
#include "land.inc"
    };
    for (auto feature : QJsonDocument::fromJson(QByteArray::fromRawData(reinterpret_cast<const char *>(data), sizeof(data)))
                            .object()["features"]
                            .toArray()) {
        auto geom = feature.toObject()["geometry"].toObject();
        for (auto a : geom["coordinates"].toArray()) {
            QPolygonF poly;
            for (auto c : a.toArray()) {
                auto xy = c.toArray();
                poly << merc({xy[0].toDouble(), xy[1].toDouble()});
            }
            land << poly;
        }
    }
    cities = {{"北京", {116.40, 39.90}},   {"上海", {121.47, 31.23}}, {"武汉", {114.30, 30.59}},
              {"深圳", {114.06, 22.55}},   {"广州", {113.26, 23.13}}, {"杭州", {120.15, 30.27}},
              {"南京", {118.79, 32.06}},   {"成都", {104.06, 30.57}}, {"重庆", {106.55, 29.56}},
              {"西安", {108.94, 34.34}},   {"郑州", {113.62, 34.75}}, {"长沙", {112.94, 28.23}},
              {"昆明", {102.83, 24.88}},   {"厦门", {118.09, 24.48}}, {"南宁", {108.37, 22.82}},
              {"海口", {110.19, 20.04}},   {"香港", {114.17, 22.31}}, {"台北", {121.56, 25.04}},
              {"青岛", {120.38, 36.07}},   {"济南", {117, 36.65}},    {"合肥", {117.27, 31.86}},
              {"福州", {119.30, 26.08}},   {"天津", {117.20, 39.08}}, {"沈阳", {123.43, 41.8}},
              {"哈尔滨", {126.63, 45.75}}, {"东京", {139.69, 35.68}}, {"首尔", {126.98, 37.57}},
              {"曼谷", {100.5, 13.75}},    {"河内", {105.83, 21.02}}, {"马尼拉", {120.98, 14.60}},
              {"兰州", {103.8, 36.05}},    {"拉萨", {91.1, 29.65}},   {"乌鲁木齐", {87.62, 43.83}}};
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(18, 18, 18, 26);
    search = new QLineEdit;
    search->setObjectName("paper");
    search->setPlaceholderText(uiText("搜索地名或输入经度, 纬度"));
    search->setFixedWidth(220);
    auto defaults = cities;
    auto model = new QStringListModel(cities.keys(), search);
    auto names = new QCompleter(model, search);
    names->setFilterMode(Qt::MatchContains);
    names->setCaseSensitivity(Qt::CaseInsensitive);
    search->setCompleter(names);
    auto loadNames = [this, defaults, model](QString file) {
        auto entries = defaults;
        if (!file.isEmpty()) {
            QFile data(file);
            require(data.size() <= 32 * 1024 * 1024 && data.open(QIODevice::ReadOnly),
                    "无法读取地名库或文件超过 32 MiB");
            QTextStream in(&data);
            int count = 0;
            while (!in.atEnd()) {
                auto line = in.readLine().trimmed();
                if (line.isEmpty() || line.startsWith("#"))
                    continue;
                auto fields = line.split(QRegularExpression("[,，\t]"));
                if (!count && (fields.first() == "地名" || fields.first() == "name"))
                    continue;
                bool a, b;
                double lon = fields.value(1).toDouble(&a), lat = fields.value(2).toDouble(&b);
                require(a && b && std::abs(lon) <= 180 && std::abs(lat) <= 85 &&
                            !fields.first().trimmed().isEmpty(),
                        "地名库格式应为 地名,经度,纬度。检查 " + line.left(60));
                entries[fields.first().trimmed()] = {lon, lat};
                ++count;
            }
            require(count, "文件没有地名");
        }
        cities = entries;
        model->setStringList(cities.keys());
        update();
    };
    try {
        loadNames(QSettings().value("gazetteer").toString());
    } catch (const std::exception &) {
        search->setToolTip("上次使用的地名库已失效，请重新选择");
    }
    auto gazetteer = search->addAction(symbol("folder", QColor("#2167bf")), QLineEdit::TrailingPosition);
    gazetteer->setToolTip("导入地名库 · UTF-8 CSV 地名,经度,纬度");
    connect(gazetteer, &QAction::triggered, this, [this, loadNames] {
        guarded(this, [&] {
            auto file = QFileDialog::getOpenFileName(this, "导入地名库 · 地名,经度,纬度", {},
                                                     "地名库 (*.csv *.tsv *.txt)");
            if (file.isEmpty())
                return;
            loadNames(file);
            QSettings().setValue("gazetteer", file);
            search->clear();
            search->setFocus();
        });
    });
    auto reset = search->addAction(symbol("back", QColor("#2167bf")), QLineEdit::LeadingPosition);
    reset->setToolTip(uiText("恢复内置地名库"));
    connect(reset, &QAction::triggered, this, [loadNames] {
        loadNames({});
        QSettings().remove("gazetteer");
    });
    QObject::connect(search, &QLineEdit::returnPressed, this,
                     [this] { guarded(this, [this] { locate(); }); });
    base = choices(uiItems({"离线地图", "标准地图 · 联网", "卫星地图", "路网地图", "自定义 XYZ",
                            "天地图 · 影像", "天地图 · 矢量", "天地图 · 地形", "Google Maps · 道路",
                            "Google Maps · 卫星", "按地区选择影像底图"}));
    base->setObjectName("paper");
    // Keep online maps opt-in. Reopening a project never requests a key.
    showZones = QSettings().value("showZones", true).toBool();
    connect(base, &QComboBox::activated, this, [this](int i) {
        if (i == 10) {
            i = regionalMap(QSettings().value("mapRegion", 0).toInt());
            base->setCurrentIndex(i);
        }
        clearGoogle();
        source.clear();
        errors.clear();
        if (i && QSettings().value("offline").toBool()) {
            base->setCurrentIndex(0);
            update();
            QMessageBox::information(this, "离线模式", "联网底图已在偏好设置中关闭。");
            return;
        }
        if (i == 1)
            source = "https://tile.openstreetmap.org/{z}/{x}/{y}.png";
        if (i == 8 || i == 9) {
            startGoogle(i);
            return;
        }
        if (i >= 5) {
            // Session only. No token in the settings file or persistent map cache.
            if (tdt.isEmpty() || (QApplication::keyboardModifiers() & Qt::ShiftModifier)) {
                auto value = QInputDialog::getText(this, "天地图", "输入天地图服务密钥，仅用于本次会话",
                                                   QLineEdit::Password)
                                 .trimmed();
                if (value.isEmpty()) {
                    base->setCurrentIndex(0);
                    update();
                    return;
                }
                tdt = QString::fromLatin1(QUrl::toPercentEncoding(value));
            }
            QString layer = QStringList{"img", "vec", "ter"}.at(i - 5);
            source = QString("https://t0.tianditu.gov.cn/%1_w/"
                             "wmts?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0&LAYER=%1&STYLE=default&"
                             "TILEMATRIXSET=w&FORMAT=tiles&TILEMATRIX={z}&TILEROW={y}&TILECOL={x}&tk=%2")
                         .arg(layer, tdt);
        } else if (i >= 2) {
            auto key = QStringList{"", "", "xyzSatellite", "xyzRoad", "xyz"}.at(i);
            auto url = QSettings().value(key).toString();
            if (url.isEmpty() || (QApplication::keyboardModifiers() & Qt::ShiftModifier))
                url = QInputDialog::getText(
                          this, base->currentText(),
                          "请输入有使用权限的 HTTPS 瓦片地址，使用 {z}、{x}、{y}。按 Shift 选择可修改。",
                          QLineEdit::Normal, url)
                          .trimmed();
            if (url.startsWith("https://") && url.contains("{z}") && url.contains("{x}") &&
                url.contains("{y}")) {
                source = url;
                QSettings().setValue(key, url);
            } else
                base->setCurrentIndex(0);
        }
        update();
    });
    auto disk = new QNetworkDiskCache(&net);
    disk->setCacheDirectory(QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + "/map");
    net.setCache(disk);
    base->hide();
    search->hide();
    auto layersButton =
        glyph("layers", "地图与图层", [this] { base->setVisible(base->isHidden()); }, true);
    auto top = row(
        {glyph(
             "north", "指北 · 恢复全图", [this] { home(); }, true),
         glyph(
             "locate", "定位 · 飞行器、本机或上次位置",
             [this] {
                 if (hasAircraft()) {
                     centre = merc(aircraft);
                     level = source.isEmpty() ? 10 : 16;
                     update();
                     return;
                 }
                 if (!pins.empty()) {
                     int i = selectedPin >= 0 && selectedPin < pins.size() ? selectedPin
                                                                           : int(pins.size() - 1);
                     centre = merc(pins[i]);
                     level = source.isEmpty() ? 10 : 16;
                     update();
                     return;
                 }
                 if (QSettings().value("offline").toBool()) {
                     auto last = QSettings().value("map/lastCentre");
                     if (last.isValid()) {
                         centre = last.toPointF();
                         level = std::clamp(QSettings().value("map/lastLevel").toInt(), 2, 19);
                         update();
                     } else
                         home();
                     return;
                 }
#ifdef QT_DBUS_LIB
                 if (QMessageBox::question(this, "本机定位",
                                           "通过系统定位服务获取本机所在城市？系统可能使用网络定位。") !=
                     QMessageBox::Yes)
                     return;
                 QProgressDialog progress("正在获取本机位置…", "取消", 0, 0, this);
                 progress.setWindowModality(Qt::ApplicationModal);
                 QFutureWatcher<QString> task;
                 std::atomic_bool stop = false;
                 QPointF fix;
                 connect(&progress, &QProgressDialog::canceled, &progress, [&] { stop = true; });
                 connect(&task, &QFutureWatcher<QString>::finished, &progress, &QDialog::accept);
                 task.setFuture(QtConcurrent::run([&]() -> QString {
                     try {
                         fix = systemPosition(stop);
                         return {};
                     } catch (const std::exception &e) {
                         return QString::fromUtf8(e.what());
                     }
                 }));
                 if (!task.isFinished())
                     progress.exec();
                 if (!task.isFinished())
                     stop = true;
                 task.waitForFinished();
                 if (stop)
                     return;
                 auto error = task.result();
                 require(error.isEmpty(), error);
                 centre = merc(fix);
                 level = 11;
                 update();
#else
                 require(false, "此版本未启用 Qt DBus，请按地名或经纬度定位");
#endif
             },
             true),
         glyph(
             "pin", "坐标与地名定位",
             [this] {
                 search->setVisible(search->isHidden());
                 search->setFocus();
             },
             true),
         layersButton,
         glyph(
             "search", "搜索",
             [this] {
                 search->show();
                 search->setFocus();
             },
             true)});
    top->addStretch();
    layout->addLayout(top);
    auto receiver = new QUdpSocket(this);
    receiver->setObjectName("aircraftReceiver");
    auto marker = new QTimer(this);
    marker->setSingleShot(true);
    connect(marker, &QTimer::timeout, this, [this] {
        received.invalidate();
        update();
    });
    connect(receiver, &QUdpSocket::readyRead, this, [this, receiver, marker] {
        while (receiver->hasPendingDatagrams()) {
            QByteArray msg(2048, 0);
            auto n = receiver->readDatagram(msg.data(), msg.size());
            if (n < 1)
                break;
            for (auto line : msg.left(n).split('\n')) {
                if (auto p = aircraftGga(line)) {
                    aircraft = *p;
                    received.start();
                    marker->start(5000);
                    update();
                }
            }
        }
    });
    auto link = new QPushButton(uiText("连接飞行器定位"));
    link->setObjectName("paper");
    connect(link, &QPushButton::clicked, this, [this, link, receiver, marker] {
        if (receiver->state() == QAbstractSocket::BoundState) {
            receiver->close();
            marker->stop();
            received.invalidate();
            link->setText("连接飞行器定位");
            update();
            return;
        }
        bool ok = false;
        int port = QInputDialog::getInt(
            this, "飞行器位置",
            "本机接收端口 · UDP 127.0.0.1 · NMEA GGA\n需已有飞行器定位转发服务，仅供地图显示。", 10110,
            1024, 65535, 1, &ok);
        if (!ok)
            return;
        if (!receiver->bind(QHostAddress::LocalHost, quint16(port), QAbstractSocket::DontShareAddress)) {
            QMessageBox::warning(this, "定位连接", receiver->errorString());
            return;
        }
        link->setText(QString("断开定位 · %1").arg(port));
    });
    link->hide();
    connect(layersButton, &QPushButton::clicked, this,
            [this, link] { link->setVisible(!base->isHidden()); });
    connect(qApp, &QCoreApplication::aboutToQuit, this, [this] {
        if (!qApp->property("isolated").toBool() && pins.isEmpty()) {
            QSettings().setValue("map/lastCentre", centre);
            QSettings().setValue("map/lastLevel", level);
        }
    });
    auto custom = button("自建图层", [this] { layers(); }, "paper");
    custom->hide();
    layout->addLayout(row({base, custom, link}));
    connect(layersButton, &QPushButton::clicked, custom,
            [this, custom] { custom->setVisible(!base->isHidden()); });
    layout->addWidget(search);
    layout->addStretch();
    for (int i : {1, -1})
        layout->addWidget(
            button(i == 1 ? "＋" : "－", [this, i] { zoom(i); }, "round"), 0, Qt::AlignRight);
    home();
}
void Map::testAircraft() {
    require(qApp->property("isolated").toBool(), "仅允许隔离测试");
    auto receiver = findChild<QUdpSocket *>("aircraftReceiver");
    require(receiver && receiver->bind(QHostAddress::LocalHost, 0, QAbstractSocket::DontShareAddress),
            "本机定位端口不可用");
    QUdpSocket sender;
    QByteArray msg = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    require(sender.writeDatagram(msg, QHostAddress::LocalHost, receiver->localPort()) == msg.size() &&
                receiver->waitForReadyRead(1200) && hasAircraft(),
            "未收到有效本机定位");
    auto original = centre;
    int zoom = level;
    bool found = false;
    for (auto b : findChildren<QPushButton *>())
        if (b->toolTip() == uiText("定位 · 飞行器、本机或上次位置")) {
            b->click();
            found = QLineF(centre, merc({11.5166666667, 48.1173})).length() < 1.e-6;
            break;
        }
    require(found, "飞行器位置回中失败");
    centre = original;
    level = zoom;
    received.invalidate();
    receiver->close();
}
void Map::layers() {
    QDialog d(this);
    d.setWindowTitle(uiText("地图与图层"));
    d.resize(630, 420);
    QVBoxLayout body(&d);
    QListWidget list;
    body.addWidget(&list);
    auto renderList = [&] {
        QSignalBlocker block(&list);
        list.clear();
        for (auto &o : overlays) {
            auto item = new QListWidgetItem((o.image.isNull() ? "限制范围  ·  " : "自建地图  ·  ") +
                                                QFileInfo(o.file).fileName(),
                                            &list);
            item->setToolTip(o.file);
            item->setCheckState(o.visible ? Qt::Checked : Qt::Unchecked);
        }
        update();
    };
    connect(&list, &QListWidget::itemChanged, &d, [&](auto item) {
        overlays[list.row(item)].visible = item->checkState() == Qt::Checked;
        update();
    });
    auto focus = [&] {
        int k = list.currentRow();
        if (k < 0)
            return;
        auto r = overlays[k].rect;
        centre = r.center();
        level = 19;
        while (level > 2 && (r.width() * (256 << level) > .8 * width() ||
                             r.height() * (256 << level) > .8 * height()))
            level--;
        update();
    };
    auto add = [&](bool polygon) {
        auto paths = QFileDialog::getOpenFileNames(
            &d, "叠加本地文件", {},
            polygon ? "KML / GeoJSON (*.kml *.KML *.geojson *.json *.GEOJSON)"
                    : "RGB 正射图 (*.tif *.tiff *.TIF)");
        for (auto name : paths) {
            Overlay layer;
            layer.file = name;
            if (polygon) {
                layer.boundaries = kmlAreas(name);
                QPolygonF world;
                for (const auto &area : layer.boundaries)
                    for (auto p : area.first())
                        world << merc(p);
                layer.rect = world.boundingRect();
            } else {
                GDALAllRegister();
                using GD = std::unique_ptr<GDALDataset, decltype(&GDALClose)>;
                GD src(static_cast<GDALDataset *>(GDALOpen(name.toUtf8(), GA_ReadOnly)), GDALClose);
                require(src && src->GetRasterCount() >= 3 && src->GetSpatialRef(),
                        "需要带投影信息的 RGB GeoTIFF");
                OGRSpatialReference projection;
                projection.importFromEPSG(3857);
                char *wkt = nullptr;
                projection.exportToWkt(&wkt);
                GD vrt(static_cast<GDALDataset *>(
                           GDALAutoCreateWarpedVRT(src.get(), nullptr, wkt, GRA_Bilinear, .05, nullptr)),
                       GDALClose);
                CPLFree(wkt);
                double gt[6];
                require(vrt && vrt->GetGeoTransform(gt) == CE_None, "地图重投影失败");
                int w = vrt->GetRasterXSize(), h = vrt->GetRasterYSize();
                double factor = std::min(1., 2500. / std::max(w, h));
                layer.image = QImage(std::max(1, qRound(w * factor)), std::max(1, qRound(h * factor)),
                                     QImage::Format_RGB888);
                auto &img = layer.image;
                require(vrt->RasterIO(GF_Read, 0, 0, w, h, img.bits(), img.width(), img.height(),
                                      GDT_Byte, 3, nullptr, 3, img.bytesPerLine(), 1,
                                      nullptr) == CE_None,
                        "读地图失败");
                constexpr double circumference = 2 * CV_PI * 6378137.;
                layer.rect = QRectF(.5 + gt[0] / circumference, .5 - gt[3] / circumference,
                                    gt[1] * w / circumference, -gt[5] * h / circumference);
            }
            overlays.push_back(layer);
            renderList();
            list.setCurrentRow(overlays.size() - 1);
            focus();
        }
    };
    renderList();
    body.addWidget(label("红色图层来自导入或订阅的 KML 或 "
                         "GeoJSON。显示时间为获取时间，不能作为飞行许可或实时空域依据。"));
    auto refresh = [&](QString address) {
        require(!QSettings().value("offline").toBool(), "离线模式已关闭联网图层。");
        QUrl url(address, QUrl::StrictMode);
        require(url.isValid() && url.scheme() == "https" && !url.host().isEmpty() &&
                    url.userInfo().isEmpty(),
                "请输入有效的 HTTPS KML 或 GeoJSON 地址");
        QNetworkAccessManager client;
        QNetworkRequest req(url);
        req.setTransferTimeout(15000);
        req.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                         QNetworkRequest::SameOriginRedirectPolicy);
        auto reply = client.get(req);
        constexpr qint64 maxBytes = 8 * 1024 * 1024;
        QProgressDialog wait("正在读取限制范围…", "取消", 0, 0, &d);
        QByteArray data;
        auto read = [&] {
            data += reply->read(maxBytes + 1 - data.size());
            if (data.size() > maxBytes)
                reply->abort();
        };
        reply->setReadBufferSize(128 * 1024);
        connect(reply, &QNetworkReply::readyRead, &wait, read);
        connect(reply, &QNetworkReply::finished, &wait, &QDialog::accept);
        connect(&wait, &QProgressDialog::canceled, reply, &QNetworkReply::abort);
        if (!reply->isFinished())
            wait.exec();
        if (!reply->isFinished()) {
            reply->abort();
            return;
        }
        if (wait.wasCanceled())
            return;
        require(data.size() <= maxBytes, "限制区文件超过 8 MiB");
        require(reply->error() == QNetworkReply::NoError &&
                    reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt() == 200,
                "限制区更新失败，已保留原图层");
        read();
        QTemporaryFile file;
        require(data.size() <= maxBytes && file.open() && file.write(data) == data.size() &&
                    file.flush(),
                "无法暂存限制范围");
        Overlay next;
        next.boundaries = kmlAreas(file.fileName());
        next.address = address;
        next.file = url.host() + " · " + QDateTime::currentDateTime().toString("MM-dd hh:mm");
        QPolygonF world;
        for (auto &shape : next.boundaries)
            for (auto point : shape.first())
                world << merc(point);
        next.rect = world.boundingRect();
        int k = 0;
        while (k < overlays.size() && overlays[k].address != address)
            ++k;
        if (k == overlays.size())
            overlays.append(next);
        else {
            next.visible = overlays[k].visible;
            overlays[k] = next;
        }
        renderList();
        list.setCurrentRow(k);
        focus();
    };
    auto zones = new QCheckBox(uiText("显示限飞区"));
    zones->setChecked(showZones);
    connect(zones, &QCheckBox::toggled, &d, [this](bool on) {
        showZones = on;
        QSettings().setValue("showZones", on);
        update();
    });
    body.addLayout(row({zones,
                        button("添加在线范围",
                               [&] {
                                   auto url = QInputDialog::getText(
                                                  &d, "添加在线限制范围",
                                                  "请输入数据源的 HTTPS 地址，仅在当前会话保留")
                                                  .trimmed();
                                   if (!url.isEmpty())
                                       refresh(url);
                               }),
                        button("刷新所选范围", [&] {
                            int i = list.currentRow();
                            require(i >= 0 && !overlays[i].address.isEmpty(), "请选择在线限制区");
                            refresh(overlays[i].address);
                        })}));
    body.addLayout(
        row({button("添加自建地图", [&] { add(false); }), button("添加限制区", [&] { add(true); }),
             button("定位", focus), button("移除图层", [&] {
                 if (list.currentRow() >= 0) {
                     overlays.removeAt(list.currentRow());
                     renderList();
                 }
             })}));
    d.exec();
}
void Map::home() {
    if (pins.empty()) {
        centre = merc({113, 30});
        level = 5;
    } else {
        QRectF r = QPolygonF(pins).boundingRect();
        centre = merc(r.center());
        level = 19;
        while (level > 2 &&
               (std::abs(merc(r.bottomRight()).x() - merc(r.topLeft()).x()) * (256 << level) >
                    std::max(300., width() * .76) ||
                std::abs(merc(r.bottomRight()).y() - merc(r.topLeft()).y()) * (256 << level) >
                    std::max(260., height() * .74)))
            --level;
    }
    update();
}
void Map::locate() {
    auto text = search->text().trimmed();
    QPointF point;
    if (cities.contains(text))
        point = cities[text];
    else {
        auto parts = text.split(QRegularExpression("[,，\\s]+"));
        bool ok1, ok2;
        point = {parts.value(0).toDouble(&ok1), parts.value(1).toDouble(&ok2)};
        require(ok1 && ok2 && std::abs(point.x()) <= 180 && std::abs(point.y()) <= 85,
                "请选择列表中的地名或输入经度, 纬度");
    }
    centre = merc(point);
    level = source.isEmpty() ? 10 : 13;
    update();
}
void Map::zoom(int step, QPointF cursor) {
    int next = std::clamp(level + step, 2, 19);
    if (cursor.isNull())
        cursor = rect().center();
    centre +=
        (cursor - QPointF(width() / 2., height() / 2.)) * (1. / (256 << level) - 1. / (256 << next));
    level = next;
    update();
}
void Map::wheelEvent(QWheelEvent *e) {
    zoom(e->angleDelta().y() > 0 ? 1 : -1, e->position());
}
void Map::mouseReleaseEvent(QMouseEvent *e) {
    if (!onPin || !cameras || e->button() != Qt::LeftButton ||
        (e->position() - press).manhattanLength() > 5)
        return;
    double best = 10;
    int id = -1;
    for (int i = 0; i < pins.size(); ++i) {
        double d = QLineF(screen(pins[i]), e->position()).length();
        if (d < best) {
            best = d;
            id = i;
        }
    }
    if (id >= 0) {
        selectedPin = id;
        onPin(id);
        update();
    }
}
void Map::mouseMoveEvent(QMouseEvent *e) {
    centre -= (e->position() - mouse) / (256 << level);
    mouse = e->position();
    centre.setX(clamp(centre.x()));
    centre.setY(clamp(centre.y()));
    update();
}
// Credentials, session and visible tiles are kept only while this layer is selected.
void Map::clearGoogle() {
    ++generation;
    googleKey.clear();
    googleSession.clear();
    viewportId.clear();
    attribution.clear();
    visibleTiles.clear();
    visibleUrls.clear();
}
static QNetworkRequest tileRequest(const QUrl &url) {
    QNetworkRequest req(url);
    req.setTransferTimeout(12000);
    req.setAttribute(QNetworkRequest::CacheSaveControlAttribute, false);
    req.setAttribute(QNetworkRequest::CacheLoadControlAttribute, QNetworkRequest::AlwaysNetwork);
    req.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::ManualRedirectPolicy);
    return req;
}
void Map::startGoogle(int mapIndex) {
    QString value = QInputDialog::getText(
                        this, "Google Maps · Map Tiles API",
                        "仅在服务可用地区使用。输入已开通 Map Tiles API "
                        "的密钥，仅用于当前图层。\n将请求当前视区的底图和版权信息，服务商可能计费。",
                        QLineEdit::Password)
                        .trimmed();
    if (value.isEmpty()) {
        offline();
        return;
    }
    googleKey = QString::fromLatin1(QUrl::toPercentEncoding(value));
    auto req = tileRequest(QUrl("https://tile.googleapis.com/v1/createSession?key=" + googleKey));
    req.setHeader(QNetworkRequest::ContentTypeHeader, "application/json");
    auto region = QLocale::system().name().section('_', 1, 1).toUpper();
    if (region.size() != 2)
        region = "US";
    Json data{
        {"mapType", mapIndex == 8 ? "roadmap" : "satellite"}, {"language", "zh-CN"}, {"region", region}};
    auto *reply = net.post(req, QJsonDocument(data).toJson(QJsonDocument::Compact));
    connect(reply, &QNetworkReply::finished, this, [this, reply, epoch = generation] {
        reply->deleteLater();
        if (epoch != generation)
            return;
        auto info = QJsonDocument::fromJson(reply->read(16384)).object();
        if (reply->error() != QNetworkReply::NoError || info["session"].toString().isEmpty() ||
            info["tileWidth"].toInt() != 256 || info["tileHeight"].toInt() != 256) {
            offline();
            QMessageBox::warning(this, "Google Maps",
                                 "会话创建失败。请核对 API 密钥、服务地区、计费状态和网络连接。");
            return;
        }
        googleSession = QString::fromLatin1(QUrl::toPercentEncoding(info["session"].toString()));
        source = "https://tile.googleapis.com/v1/2dtiles/{z}/{x}/{y}?session=" + googleSession +
                 "&key=" + googleKey;
        update();
    });
    update();
}
bool Map::checkViewport() {
    if (googleSession.isEmpty())
        return true;
    auto size = QPointF(width(), height()) / (2. * (256 << level));
    auto nw = geo(centre - size), se = geo(centre + size);
    auto angle = [](double x, double limit) {
        return QString::number(std::clamp(x, -limit, limit), 'f', 8);
    };
    QString id = QString("&zoom=%1&north=%2&south=%3&east=%4&west=%5")
                     .arg(level)
                     .arg(angle(nw.y(), 85.051129), angle(se.y(), 85.051129), angle(se.x(), 179.999999),
                          angle(nw.x(), 179.999999));
    if (viewportId == id)
        return !attribution.isEmpty();
    viewportId = id;
    attribution.clear();
    visibleUrls.clear();
    visibleTiles.clear();
    QTimer::singleShot(180, this, [this, id, epoch = generation] {
        if (id != viewportId || epoch != generation)
            return;
        auto req =
            tileRequest(QUrl("https://tile.googleapis.com/tile/v1/viewport?session=" + googleSession +
                             "&key=" + googleKey + id));
        auto reply = net.get(req);
        connect(reply, &QNetworkReply::finished, this, [this, id, reply, epoch] {
            reply->deleteLater();
            if (id != viewportId || epoch != generation)
                return;
            attribution = QJsonDocument::fromJson(reply->read(262144))
                              .object()["copyright"]
                              .toString()
                              .simplified();
            if (reply->error() != QNetworkReply::NoError || attribution.isEmpty()) {
                offline();
                QMessageBox::warning(this, "Google Maps",
                                     "无法获取当前视区的署名信息，已切回离线地图。");
                return;
            }
            update();
        });
    });
    return false;
}
void Map::tiles(QPainter &p) {
    if (!checkViewport())
        return;
    bool google = !googleSession.isEmpty();
    auto o = centre * (256 << level) - QPointF(width() / 2., height() / 2.);
    for (int x = std::max(0, int(o.x() / 256)); x < (1 << level) && 256 * x < o.x() + width(); ++x)
        for (int y = std::max(0, int(o.y() / 256)); y < (1 << level) && 256 * y < o.y() + height();
             ++y) {
            QString url = QString(source)
                              .replace("{x}", QString::number(x))
                              .replace("{y}", QString::number(y))
                              .replace("{z}", QString::number(level));
            if (google)
                visibleUrls.insert(url);
            auto it = visibleTiles.constFind(url);
            const QPixmap *img =
                google ? (it == visibleTiles.cend() ? nullptr : &it.value()) : cache.object(url);
            if (img) {
                p.drawPixmap(QRect(qRound(256 * x - o.x()), qRound(256 * y - o.y()), 256, 256), *img);
                continue;
            }
            if (pending.contains(url) || errors.contains(url) || pending.size() >= 6)
                continue;
            pending.insert(url);
            QNetworkRequest req{QUrl(url)};
            req.setRawHeader("User-Agent", "MappingGS/0.1 QtDesktop");
            req.setTransferTimeout(12000);
            if (base->currentIndex() >= 5) {
                req.setAttribute(QNetworkRequest::CacheSaveControlAttribute, false);
                req.setAttribute(QNetworkRequest::CacheLoadControlAttribute,
                                 QNetworkRequest::AlwaysNetwork);
                req.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                                 QNetworkRequest::SameOriginRedirectPolicy);
            } else
                req.setAttribute(QNetworkRequest::CacheLoadControlAttribute,
                                 QNetworkRequest::PreferCache);
            auto reply = net.get(google ? tileRequest(QUrl(url)) : req);
            connect(reply, &QNetworkReply::finished, this,
                    [this, reply, url, google, epoch = generation] {
                        pending.remove(url);
                        QPixmap img;
                        if (epoch == generation && (!google || visibleUrls.contains(url))) {
                            if (reply->error() == QNetworkReply::NoError &&
                                img.loadFromData(reply->readAll())) {
                                if (google)
                                    visibleTiles.insert(url, img);
                                else
                                    cache.insert(url, new QPixmap(img));
                            } else
                                errors.insert(url);
                        }
                        reply->deleteLater();
                        update();
                    });
        }
}
void Map::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor("#a9dcee"));
    double world = 256 << level;
    p.save();
    p.translate(width() / 2. - centre.x() * world, height() / 2. - centre.y() * world);
    p.scale(world, world);
    p.setPen(QPen(QColor("#81b9b6"), 1. / world));
    p.setBrush(QColor("#e1eddc"));
    for (auto &poly : land)
        p.drawPolygon(poly);
    p.restore();
    auto ll = geo(centre);
    double step = std::pow(10., std::floor(std::log10(80000. / world)));
    p.setPen(QPen(QColor(61, 109, 126, 38), 1, Qt::DashLine));
    for (int i = -32; i <= 32; ++i) {
        double lon = (std::round(ll.x() / step) + i) * step,
               lat = (std::round(ll.y() / step) + i) * step;
        auto pt = screen({lon, lat});
        p.drawLine(QPointF(pt.x(), 0), QPointF(pt.x(), height()));
        p.drawLine(QPointF(0, pt.y()), QPointF(width(), pt.y()));
    }
    if (source.isEmpty()) {
        QList<QRectF> boxes;
        for (auto it = cities.begin(); it != cities.end(); ++it) {
            auto pt = screen(it.value());
            QRectF r(pt + QPointF(-6, -11), QSizeF(78, 23));
            if (!r.intersects(rect()) ||
                std::any_of(boxes.begin(), boxes.end(), [&](auto a) { return r.intersects(a); }))
                continue;
            boxes << r;
            p.setPen(QPen(Qt::white, 2));
            p.setBrush(QColor("#537c89"));
            p.drawEllipse(pt, 4, 4);
            p.setPen(QColor("#435e66"));
            p.drawText(pt + QPointF(8, 5), it.key());
        }
    } else
        tiles(p);
    for (auto &layer : overlays)
        if (layer.visible && (showZones || !layer.image.isNull())) {
            if (!layer.image.isNull()) {
                p.save();
                p.setOpacity(.87);
                p.drawImage(QRectF(layer.rect.topLeft() * world - centre * world +
                                       QPointF(width() / 2., height() / 2.),
                                   layer.rect.size() * world),
                            layer.image);
                p.restore();
            } else {
                p.setPen(QPen(QColor("#ba3030"), 2));
                p.setBrush(QColor(255, 40, 40, 60));
                for (const auto &area : layer.boundaries) {
                    QPainterPath outline;
                    outline.setFillRule(Qt::OddEvenFill);
                    for (const auto &ring : area) {
                        QPolygonF poly;
                        for (auto ll : ring)
                            poly << screen(ll);
                        outline.addPolygon(poly);
                        outline.closeSubpath();
                    }
                    p.drawPath(outline);
                }
            }
        }
    double mpp = 40075016.686 * std::cos(ll.y() * CV_PI / 180) / world;
    double scale = std::pow(10., std::floor(std::log10(100 * mpp)));
    for (int k : {5, 2})
        if (k * scale < 100 * mpp) {
            scale *= k;
            break;
        }
    p.setPen(QPen(QColor("#344e60"), 2));
    p.drawLine(23, 76, 23 + int(scale / mpp), 76);
    p.drawText(23, 94,
               scale >= 1000 ? QString::number(scale / 1000) + " km" : QString::number(scale) + " m");
    if (cameras)
        for (int i = 0; i < pins.size(); ++i) {
            auto pt = screen(pins[i]);
            p.setPen(QPen(Qt::white, 2));
            p.setBrush(QColor(i == selectedPin ? "#f89020" : "#2d70f2"));
            p.drawEllipse(pt, 6, 6);
        }
    if (hasAircraft()) {
        auto at = screen(aircraft);
        p.setPen(QPen(Qt::white, 2));
        p.setBrush(QColor("#14785b"));
        p.drawEllipse(at, 8, 8);
        p.setPen(QColor("#16523f"));
        p.drawText(at + QPointF(11, -8), "飞行器");
    }
    auto center = rect().center();
    p.setPen(QPen(QColor("#324e62"), 1.5));
    p.drawLine(center - QPoint(7, 0), center + QPoint(7, 0));
    p.drawLine(center - QPoint(0, 7), center + QPoint(0, 7));
    p.fillRect(QRect(0, height() - 22, width(), 22), QColor(255, 255, 255, 207));
    p.setPen(QColor("#344e60"));
    if (!googleSession.isEmpty()) {
        auto text = QStringLiteral("Google Maps    ") +
                    (attribution.isEmpty() ? QStringLiteral("正在请求地图信息…") : attribution);
        if (!errors.isEmpty())
            text += "   ·   部分瓦片未载入";
        QFont font("Sans Serif");
        font.setPixelSize(14);
        p.setFont(font);
        auto flags = Qt::TextWordWrap | Qt::AlignLeft;
        auto h =
            p.fontMetrics().boundingRect(QRect(0, 0, width() - 24, height()), flags, text).height() + 12;
        p.fillRect(0, height() - h, width(), h, Qt::white);
        p.drawText(QRect(12, height() - h + 6, width() - 24, h - 12), flags, text);
        return;
    }
    QString credit = source.isEmpty()            ? "Natural Earth   ·   离线海岸线"
                     : base->currentIndex() == 1 ? "© OpenStreetMap contributors"
                                                 : base->currentText();
    if (!errors.isEmpty())
        credit += "   ·   部分瓦片未载入";
    p.drawText(12, height() - 6,
               QString("%1      %2°   %3°     Z%4")
                   .arg(credit)
                   .arg(ll.x(), 0, 'f', 6)
                   .arg(ll.y(), 0, 'f', 6)
                   .arg(level));
}
} // namespace mg
