#pragma once
#include "compute.h"
#include <QtWidgets>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QFutureWatcher>

namespace mg {
#ifdef MAPPING_GCP_TESTS
void checkGround(QString project, QString screenshot);
#endif
using Fn = std::function<void()>;
QString uiText(const QString &source);
void showQualityReport(QWidget *parent, QString folder);
QStringList uiLanguages();
QStringList publicNotices(const QByteArray &html, QVariantMap *articles = nullptr);
inline int regionalMap(int region, const QLocale &locale = QLocale::system()) {
    return (region == 1 || (!region && locale.territory() == QLocale::China)) ? 5 : 9;
}
QStringList uiItems(QStringList items);
bool editAtmosphere(QWidget *parent, Json &current);
inline void guarded(QWidget *w, const Fn &op) {
    try {
        op();
    } catch (std::exception &e) {
        QMessageBox::warning(w, "Mapping GS", QString::fromUtf8(e.what()));
    }
}
inline QPushButton *button(QString title, Fn fn, QString cls = "") {
    auto *b = new QPushButton(uiText(title));
    b->setObjectName(cls);
    b->setCursor(Qt::PointingHandCursor);
    QObject::connect(b, &QPushButton::clicked, b, [b, fn] { guarded(b, fn); });
    return b;
}
inline QHBoxLayout *row(std::initializer_list<QWidget *> items) {
    auto *l = new QHBoxLayout;
    l->setSpacing(6);
    for (auto w : items)
        l->addWidget(w);
    return l;
}
inline QLabel *label(QString title, QString cls = "") {
    auto *l = new QLabel(uiText(title));
    l->setObjectName(cls);
    return l;
}
inline QComboBox *choices(QStringList items) {
    auto b = new QComboBox;
    b->addItems(items);
    return b;
}
QIcon symbol(QString key, QColor color = Qt::white);
QPushButton *glyph(QString key, QString title, Fn action, bool light = false);
std::optional<QPointF> aircraftGga(QByteArray sentence);
class Map : public QWidget {
    QPointF aircraft;
    QElapsedTimer received;
    bool hasAircraft() const { return received.isValid() && received.elapsed() < 5000; }
    QPointF centre, mouse;
    int level = 5;
    QList<QPolygonF> land;
    QMap<QString, QPointF> cities;
    QCache<QString, QPixmap> cache{160};
    QSet<QString> pending, errors;
    QNetworkAccessManager net;
    QString source, tdt;
    QString googleKey, googleSession, viewportId, attribution;
    QMap<QString, QPixmap> visibleTiles;
    QSet<QString> visibleUrls;
    quint64 generation = 0;
    void clearGoogle();
    void startGoogle(int mapIndex);
    bool checkViewport();
    bool showZones = true;
    struct Overlay {
        QString address;
        QString file;
        QImage image;
        QRectF rect;
        KmlAreas boundaries;
        bool visible = true;
    };
    QList<Overlay> overlays;
    void layers();
    QLineEdit *search;
    QComboBox *base;
    QPointF screen(QPointF ll) const;
    void tiles(QPainter &);
    void locate();
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *e) override { mouse = press = e->position(); }
    void mouseMoveEvent(QMouseEvent *) override;
    void wheelEvent(QWheelEvent *) override;

  public:
    QList<QPointF> pins;
    bool cameras = true;
    int selectedPin = -1;
    std::function<void(int)> onPin;
    void mouseReleaseEvent(QMouseEvent *) override;
    QPointF press;

    Map();
    void testAircraft();
    void zoom(int step, QPointF cursor = {});
    void home();
    int currentSource() const { return base->currentIndex(); }
    QStringList sources() const {
        QStringList items;
        for (int i = 0; i < base->count(); ++i)
            items << base->itemText(i);
        return items;
    }
    void selectSource(int i) {
        if (i < 0 || i >= base->count() || i == base->currentIndex())
            return;
        base->setCurrentIndex(i);
        base->activated(i);
    }
    void offline() {
        base->setCurrentIndex(0);
        clearGoogle();
        source.clear();
        update();
    }
};
class View : public QWidget {
    QPointF prev, offset;
    V pivot{};
    double radius = 1, yaw = 0, pitch = 1.15, factor = 1;
    Frame camera, cachedCamera;
    QImage cachedFrame;
    std::unique_ptr<Compute> renderer;
    int backend = 0;
    QTimer spin, settle;
    QString raster;
    QImage bitmap;
    QRectF imageRect;
    vector<V> drawn;
    vector<cv::Vec3i> faces;
    int drag = -1, focusPoint = -1;
    bool translateRegion = false, orbiting = false;
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *) override;
    void mouseReleaseEvent(QMouseEvent *) override {
        drag = -1;
        translateRegion = false;
        orbiting = false;
        update();
    }
    void mouseMoveEvent(QMouseEvent *) override;
    void wheelEvent(QWheelEvent *e) override { zoom(e->angleDelta().y() > 0 ? 1 : -1); }
    std::optional<V> pick(QPointF pos) const;
    void finish();
    void angle(double p);

  public:
    View();
    const auto &meshFaces() const { return faces; }
    void setBackend(int mode) {
        backend = mode;
        renderer.reset();
        update();
    }
    Scene scene;
    std::unique_ptr<Scene> estimated;
    const Scene &visual() const { return estimated ? *estimated : scene; }
    std::function<void(QPainter &, const Frame &)> atOverlay;
    std::function<bool(QPointF, const Frame &)> atSelect;
    bool leftOrbit = false;
    bool cameras = true, temporary = false, fitPlane = false;
    int tool = 0;
    QString layer;
    std::function<void(QString)> info;
    std::function<void(Json)> onMark;
    std::function<void(QPointF)> onThermal;
    Json material;
    QList<QPointF> heatPins;
    void refreshPins(QString project, QString batch);
    void display(QString root, QString name, int palette = 0, double lo = NAN, double hi = NAN,
                 bool raw = false);
    void photo(QString file);
    void reset();
    void zoom(double k);
    void top() { angle(CV_PI / 2); }
    void front() { angle(0); }
    void rotate();
    void regionBounds(bool full);
    void applyBoundary() {
        require(tool >= 5, "请进入区域编辑");
        finish();
    }
    void deletePoint() {
        if (focusPoint >= 0 && focusPoint < int(drawn.size()))
            drawn.erase(drawn.begin() + focusPoint);
        else if (!drawn.empty())
            drawn.pop_back();
        focusPoint = drag = -1;
        update();
    }
    void undo() {
        focusPoint = drag = -1;
        if (!drawn.empty())
            drawn.pop_back();
        update();
    }
    void clear() {
        focusPoint = drag = -1;
        translateRegion = false;
        drawn.clear();
        update();
    }
    void showMark(Json mark);
    QString measurement() const;
};
class Window : public QMainWindow {
    struct Request {
        QString dir;
        Json cfg;
    };
    QQueue<Request> queue;
    QMap<QString, Json> requests;
    QMap<QString, QString> phase;
    QStringList recent;
    void manager();
    QFutureWatcher<QString> watcher;
    std::atomic_bool cancel{false};
    QString active, dir, workspace, runDir;
    Json cfg;
    QStackedWidget *panes, *stage;
    QWidget *homeBar, *editBar, *sidebar, *results, *tools;
    Map *map;
    View *view;
    QListWidget *projects, *photos;
    QPlainTextEdit *logs;
    QWidget *logPanel;
    QLineEdit *logSearch;
    QComboBox *logState;
    QList<QPair<int, QString>> logEntries;
    bool helpUseModel = false;
    QString helpHistory, helpDraft, helpModel;
    Array helpTurns;
    QString activeName;
    void filterLogs();
    QLineEdit *search;
    QLabel *heading, *hint, *status, *badge;
    QProgressBar *progress;
    QPushButton *start, *halt, *at, *back, *toggle;
    QComboBox *order, *filter, *layers, *mode, *history;
    QMap<QString, QWidget *> controls;
    QMap<QString, int> lastLayer;
    QMap<QString, QString> state;
    bool loading = false;
    QSplitter *split;
    QScrollArea *options;
    QWidget *imports, *photoInfo, *projectActions, *nav, *brand;
    QPushButton *countLabel, *photoFolder, *fileButton, *capture, *posInfo, *mapCamera, *report;
    QComboBox *preset;
    QTabBar *tasks;
    QList<QPushButton *> selectors;
    QList<int> indexedPins;
    QPushButton *coordinates;
    QMap<QString, QPushButton *> sections;
    QMap<QString, QWidget *> sectionBoxes;
    QString roiKey = "roi";
    int chooseProject();
    void layoutProject(bool editing);
    void updateMaterial(bool locate = false);
    void updateActions();
    void updateNavigation();
    void switchView(QString category);
    void initHeader(QHBoxLayout *);
    void initNavigation();
    void showMap();
    void renameActive();
    void drawRegion(QString key);
    void populateTemplates();
    void useTemplate(QString name);
    void openPlan();
    QWidget *library();
    QWidget *editor();
    QWidget *viewport();
    void refresh();
    QStringList selected() const;
    void reports();
    void reportDetail();
    void create();
    void enter(QString root);
    void leave();
    void store();
    void readFields();
    Json values();
    void add(QStringList files);
    void laserDirectories(QAction *remove = nullptr);
    void extract();
    void importPos(bool write);
    bool prefs(Json proposal = {});
    void flightTrack(bool recompute);
    void inspection(QString external = {});
    void shared(QString share = {}, bool autoJoin = false);
    void panels();
    void field();
    void thermalPhoto(std::optional<QPointF> location = {});
    void thermalList();
    void intrinsics();
    void region(QAction *);
    void modelOrigin();
    void conversion();
    void controlPoints();
    void measurements();
    void appendMark(Json item);
    void submit(bool atOnly);
    void process();
    void log(QString msg, QString project = {});
    void showResults();
    void changeRun();
    void changeLayer();
    void libraryAction(QString action, QString project = {}, QString currentBatch = {});
    void templates(bool saveAs);
    void keyPressEvent(QKeyEvent *) override;
    void closeEvent(QCloseEvent *) override;
    void dragEnterEvent(QDragEnterEvent *e) override;
    void dropEvent(QDropEvent *e) override;

  public:
    Window(QString root);
    ~Window() override;
    void open(QString folder);
    void sample();
    void test(QString dest = {});
    void verifyFolder(QString input);
    void verifyLas(QString root, QString dest);
};
} // namespace mg
