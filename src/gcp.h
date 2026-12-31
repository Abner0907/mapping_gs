#pragma once
#include "core.h"
#include <QSet>
#include <QMap>

namespace mg {
struct GroundPoint {
    QString name;
    V xyz{};
    bool check = false;
    double xy = .005, z = .005;
    Json uv, automatic;
    std::optional<V> wgs;
    Json json() const;
    static GroundPoint read(Json point);
};
void removeGroundPhotos(Json &config, int originalCount, const QSet<int> &removed);
struct GroundProjection {
    QMap<int, QPointF> pixels; // normalized raw photo coordinates
    QMap<int, double> errors;
    std::optional<V> world; // scene-relative
    std::optional<double> rms, distance;
};
using Poses = QMap<int, Frame>;
GroundProjection predictGround(const GroundPoint &, const Scene &, const Poses &, int crs, bool scale);
std::optional<QPointF> diagonalTarget(const cv::Mat &gray, QPointF prediction, int search);
std::optional<QPointF> matchGround(const cv::Mat &gray, QPointF prediction,
                                   const vector<cv::Mat> &templates);
cv::Mat groundPatch(const cv::Mat &gray, QPointF position, int radius);
inline QPointF pinUV(const Json &obs, int id) {
    auto a = obs.value(QString::number(id)).toArray();
    return {a.at(0).toDouble(), a.at(1).toDouble()};
}
} // namespace mg

class QWidget;
namespace mg {
struct GroundImport {
    QList<GroundPoint> points;
    int epsg = 0;
    int vertical = 0;
};
GroundImport importControlFile(QWidget *parent, const QString &file, int project, int vertical,
                               bool fixed, const QSet<QString> &names);
} // namespace mg
