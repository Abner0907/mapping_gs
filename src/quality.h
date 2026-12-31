#pragma once
#include "core.h"

namespace mg {
Json qualitySystem();
Array laserNeighborhoods(const Scene &s, const Array &rows);
Json laserMetrics(const Scene &s, const Json &cfg);
Json photoInfo(const QString &file, const Json &exif, bool positioned);
Json flightMetrics(const Scene &scene, const vector<double> &heights, const vector<double> &ranges,
                   const Array &photos, const QStringList &files);
Json productMetrics(const QString &folder, const Scene &s, const Json &cfg);
void positionStatus(const QString &folder, Array &photos, Json &data);
QImage paletteImage(const QImage &values, bool height);
struct SensorStats {
    static constexpr int cols = 54, rows = 36;
    struct Bin {
        int n = 0;
        double u = 0, v = 0;
    };
    vector<Bin> bins = vector<Bin>(cols * rows);
    cv::Matx<double, 8, 8> normal = cv::Matx<double, 8, 8>::zeros();
    int n = 0;
    double squared = 0;
    void add(const Frame &f, V projected, double x, double y);
    Json result(double scale) const;
};
} // namespace mg
