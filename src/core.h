#pragma once
#include <opencv2/core.hpp>
#include <opencv2/core/quaternion.hpp>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QImage>
#include <QPolygonF>
#include <QDir>
#include <QFile>
#include <QDateTime>
#include <map>
#include <atomic>
#include <functional>
#include <optional>
#include <vector>

namespace mg {
using V = cv::Vec3d;
using M = cv::Matx33d;
using Pixel = cv::Point2d;
using Json = QJsonObject;
using Array = QJsonArray;
using std::vector;
bool tryFileLock(QFile &file);
inline void require(bool ok, QString message) {
    if (!ok)
        throw std::runtime_error(message.toStdString());
}
inline QString path(const QString &root, const QString &name) {
    return QDir(root).filePath(name);
}
inline QString stamp() {
    return QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss");
}
inline Array arr(V a) {
    return {a[0], a[1], a[2]};
}
inline V vec(QJsonValue a) {
    auto b = a.toArray();
    return {b.at(0).toDouble(), b.at(1).toDouble(), b.at(2).toDouble()};
}
inline double clamp(double c) {
    return std::clamp(c, 0., 1.);
}
inline cv::Vec3b bgr(V c) {
    return {cv::saturate_cast<uchar>(c[2] * 255), cv::saturate_cast<uchar>(c[1] * 255),
            cv::saturate_cast<uchar>(c[0] * 255)};
}
struct Frame {
    QString file;
    M axes = M::eye(); // Rows are camera basis vectors, looking along positive z.
    V eye{};
    double focal = 1, cx = 0, cy = 0;
    int w = 0, h = 0;
    bool ortho = false;
    M K() const { return {focal, 0, cx, 0, focal, cy, 0, 0, 1}; }
    V project(V world) const {
        auto q = axes * (world - eye);
        double k = ortho ? focal : focal / (q[2] + 1e-20);
        return {cx + k * q[0], cy + k * q[1], q[2]};
    }
    V ray(Pixel p) const { return axes.t() * V((p.x - cx) / focal, (p.y - cy) / focal, 1); }
    Frame scaled(double k) const;
    Pixel rowDrift{};
    // k1,k2,p1,p2,k3 in the original calibrated camera. The bundle
    // focal length can subsequently change without changing this mapping.
    cv::Vec<double, 5> distortion{};
    double calibratedFocal = 0;
    Pixel rawPixel(Pixel corrected) const;
    Pixel correctedPixel(Pixel raw) const;
    cv::Mat rectify(const cv::Mat &image) const;
};
struct Ellipsoid {
    V p{}, rgb{0.65, 0.72, 0.8}, radius{};
    cv::Quatd orientation{1, 0, 0, 0};
    double opacity = .65;
    quint8 classification = 1;
    quint16 sourceId = 0;
    double gpsSeconds = NAN;
    // Linear RGB term in the world-space camera-to-point direction.
    cv::Matx33f slope = cv::Matx33f::zeros();
    V direction(const Frame &f) const {
        return f.ortho ? f.axes.t() * V(0, 0, 1) : cv::normalize(p - f.eye);
    }
    V radiance(const Frame &f) const {
        V c = rgb + M(slope) * direction(f);
        for (double &v : c.val)
            v = std::clamp(v, 0., 1.);
        return c;
    }
    M covariance() const;
};
struct Scene {
    vector<Frame> cameras;
    std::map<QString, cv::Mat> trainingPhotos;
    vector<Ellipsoid> points;
    bool splat = false;
    V origin{}; // Subtract before converting to float.
    int epsg = 0;
    QString unit = "u";
    Json stats;
    // A transient suffix of unmeasured single-view samples, always behind
    // survey geometry. It never contributes to the camera pivot or bounds.
    size_t previewBegin = 0;
    std::pair<V, V> bounds() const;
    void clip(QPolygonF polygon);
};
struct Job {
    QString dir;
    Json cfg;
    std::atomic_bool *stop = nullptr;
    std::function<void(int, QString)> notify;
    QString sourceAT = {};
    // Set only by the queue owner, never from project settings.
    QString pairDirectory = {}, pairBatch = {};
    // Only the local control editor can request a refinement of a selected batch.
    QString controlAT = {};
    void progress(int p, const QString &s) const {
        if (stop && stop->load())
            throw std::runtime_error("已停止");
        if (notify)
            notify(p, s);
    }
    int quality() const { return std::clamp(cfg["quality"].toInt(), 0, 2); }
    int workers() const { return std::clamp(cfg["workers"].toInt(6), 1, 64); }
    QStringList photos() const { return cfg["photos"].toVariant().toStringList(); }
};
struct Similarity {
    M rotation = M::eye();
    V translation{};
    double scale = 1, rms = 0;
    V operator()(V v) const { return scale * (rotation * v) + translation; }
};
QString cacheRoot(QString project);
QString migrateProject(QString source, QString parent);
Json load(const QString &name);
void save(const QString &name, Json obj);
Json metadata(const Scene &s);
void restore(Scene &s, Json data);
std::optional<V> gps(QString name);
cv::Mat photoBgr(QString file, int longEdge);
Json cameraExif(QString file);
M attitudeAxes(V degrees, int mode);
bool rollingCamera(QString model);
bool l3Camera(QString model);
bool osgbAvailable();
bool i3sAvailable();
void writeI3s(const Scene &, const Job &, const QString &, const vector<size_t> &,
              const vector<cv::Vec3i> &);
void writeS3m(const Scene &, const Job &, const QString &, const vector<size_t> &,
              const vector<cv::Vec3i> &);
int rejectPositionSpikes(vector<std::optional<V>> &centers);
Pixel rollingOffset(const vector<V> &observations);
V projectGPS(V llh, int epsg);
V unprojectGPS(V v, int code);
int prjEpsg(QString file);
Json posFromReference(const Json &source, int epsg, QString wkt, int vertical);
V cameraAim(const Json &waypoint);
Frame targetFrame(V eye, V target, double zoom, double ratio);
Frame inspectionFrame(const Json &waypoint, double zoom, double ratio);
Scene inspectionReference(QString file, vector<cv::Vec3i> &faces);
double clearance(const Scene &s, V a, V b, const vector<cv::Vec3i> &faces = {});
void routeKml(QString file, const Scene &s, Json plan);
void copyPilotPackage(const QString &source, const QString &destination);
void pilotPackage(QString file, const Scene &s, const Json &plan, double launchZ, double climb);
using KmlAreas = QList<QList<QPolygonF>>;
KmlAreas kmlAreas(QString file);
QPolygonF kmlBoundary(QString file);
void rebase(Scene &s, Json cfg);
void outputHeights(Job &j);
void outputFrame(Scene &s, const Json &cfg);
QString outputWkt(const Scene &s);
QString csvText(QString v);
void cameraReport(Scene &s, const Job &j, QString out);
Similarity fit(const vector<V> &from, const vector<V> &to);
void transform(Scene &s, Similarity transform);
void writePly(QString file, const Scene &s, bool splat);
Scene readCloud(QString file);
QString modelName(QString root);
void writeModel(QString file, const Scene &s);
Scene readModel(QFile &file);
Scene readLaz(QString file);
void writeLaz(QString file, const Scene &s, bool modern);
QImage fallbackPhoto(QString file, int longEdge);
void writeLas(QString file, const Scene &s, bool modern = false);
void cameraXml(QString file, const Scene &s);
QString prepareEditor(const QString &batch, const Job &job);
QString editingDirectory(const QString &batch);
QByteArray diagnosticArchive(const QByteArray &preview, const QString &root, const QStringList &logs,
                             const QStringList &pictures);
QString exportEditing(const QString &dir, const QString &parent, bool images);
void exchangeBundle(const Scene &s, const Job &job, QString folder);
int gaussianTiles(QString folder, const Scene &s, const Job &j);
void mergeClouds(Scene &s, QStringList files, const Job &j, bool fusion);
void adjustLaser(Scene &s, const Job &j, QString folder);
void lineCandidates(Scene &s, const Job &j, QString folder);
void filterAerialDepth(Scene &s, const Job &j);
void prepareCloud(Scene &s, const Job &j);
void flatten(Scene &s, const Job &j, double scale);
void writePcd(QString file, const Scene &s);
void tiles(QString folder, const Scene &s);
Scene solve(const Job &job, QByteArray *measurements = nullptr);
void refineControls(Scene &scene, const Job &job, const QByteArray &measurements);
bool stereoDense(Scene &s, const Job &j);
bool helpDensity(const QString &directory, const Json &item, std::atomic_bool *stop);
bool helpStereo(Scene &scene, QString directory, int quality, std::atomic_bool *stop);
QString flowCache(const Scene &s, const Job &j);
bool restoreFlow(const QString &file, Scene &s);
void saveFlow(const QString &file, const Scene &s, size_t first);
void densify(Scene &s, const Job &job);
void initShapes(Scene &s, int workers = 4);
cv::Mat render(const Scene &s, const Frame &f, int workers, V bg = {.055, .073, .105});
void optimize(Scene &s, const Job &j);
struct MeshPlan {
    double x = 0, y = 0, edge = 0, estimateMiB = 0, limitMiB = 0;
    int cols = 0, rows = 0;
};
MeshPlan meshPlan(const Scene &s, const Json &cfg);
void products(const Scene &s, const Scene &appearance, const Job &j, QString folder);
Json rasterFlight(const Job &job, QString folder);
void spectral(const Job &j, QString folder);
Array panelMeans(QString file, const QPolygonF &roi);
Array calibration(Array panels);
Array crowns(QString file, Json plan, bool seeded);
Json prescription(QString file, Json plan, QString folder);
QImage preview(QString file, int palette = 0, double lo = NAN, double hi = NAN, Json material = {});
double sampleRaster(QString file, QPointF relative);
Json geoidCorrection(const Json &positions, QString grid, int direction);
inline QString areaText(double area, QString unit, int choice) {
    if (unit == "m" || unit == "ft") {
        auto meters = unit == "ft" ? area * .3048 * .3048 : area;
        switch (choice) {
        case 1:
            return QString::number(meters, 'f', 3) + " m²";
        case 2:
            return QString::number(meters / 1.e6, 'f', 7) + " km²";
        case 3:
            return QString::number(meters * .0015, 'f', 4) + " 亩";
        case 4:
            return QString::number(meters / 1.e4, 'f', 5) + " ha";
        }
    }
    return QString::number(area, 'f', 3) + " " + unit + "²";
}
Json rasterMeasure(QString file, const vector<V> &normalized, int tool, bool fahrenheit, bool feet,
                   int areaChoice = 0, Json material = {});
void measurementWorkbook(QString file, Array marks);
std::pair<double, double> rasterRange(QString file);
bool isJpeg(QString file);
QSize checkThermal(QString file);
Array synchronizeTrack(const QString &track, const QString &attitude, double start, double end, V lever,
                       int &epsg, const QString &output = {});
Json solveTrajectory(QString input, QString dir, std::atomic_bool *stop = nullptr, Json station = {},
                     Array *flight = nullptr);
Json processGnss(Job &j, const QString &out);
Json run(Job job);
Array computationPlan(Json cfg, bool at);
QString enqueueShared(QString share, QString project, bool at, bool route = false);
QString verifyShared(QString share, QString project);
Json sharedNode();
bool sharedNext(QString share, QString node, std::atomic_bool *stop);
QString sampleProject(QString parent);
void pdfReport(QString file, Json report, QString title = "重建质量报告");
void pack(QString dir, QString out, bool media = true, bool batches = true);
QString unpack(QString zip, QString parent);
} // namespace mg
