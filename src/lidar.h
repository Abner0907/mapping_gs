#pragma once
#include "core.h"
namespace mg {
Scene projectReturns(const QString &poses, const QString &returns, const Json &calibration = {},
                     const Job &job = {});
Json boresight(const QString &file);
Json calibrateTrack(const QString &poses, const QString &targets);
struct Grid {
    double x, y, side;
    QString key(V p) const;
};
Grid laserGrid(const Scene &s, const Json &cfg);
void selectLaserGrid(Scene &s, const Job &job, Grid grid);
void saveLaserGrid(Scene &s, const Job &job, Grid grid, const QString &folder);
void stripReport(Scene &s, const Job &job, const QString &folder);
Array readFlightRows(const QString &file);
} // namespace mg
