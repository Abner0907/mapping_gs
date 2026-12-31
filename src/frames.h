#pragma once
#include "core.h"
#include <opencv2/videoio.hpp>
namespace mg {
struct Clip {
    cv::VideoCapture stream;
    int count = 0;
    double fps = 0;
    explicit Clip(QString file, std::function<bool(int)> advance = {});
    QStringList extract(QString folder, int first, int last, double interval,
                        std::function<bool(int)> advance = {});
};
} // namespace mg
