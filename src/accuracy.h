#pragma once
#include "core.h"
#include <QPicture>

namespace mg {
// Residuals are always computed minus reference, in the survey frame and metres.
struct AccuracyLimits {
    double horizontal = 0, vertical = 0;
};
Json errorSummary(const Array &records);
Json accuracyData(const QString &folder, const Json &stats);
QString assessment(const Json &accuracy, AccuracyLimits limits = {});
void accuracyPdf(const QString &file, const Json &stats, const Json &accuracy,
                 AccuracyLimits limits = {}, const Json &map = {});
QList<QPicture> reportPreview(const Json &stats, const Json &data, AccuracyLimits limits = {});
V surveyPosition(V position, const Json &localFrame);
} // namespace mg
