#include "core.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <QUuid>

namespace mg {
// A synthetic aerial block with known camera centres. No external photos or sample results.
QString sampleProject(QString parent) {
    QString dir = path(parent, "survey-" + QUuid::createUuid().toString(QUuid::Id128).left(8));
    require(QDir().mkpath(path(dir, "image")), "演示项目创建失败");
    cv::RNG rng(37);
    using namespace cv;
    const int size = 1440;
    Mat lawn(size, size, CV_8UC3, Scalar(81, 133, 106)), roofs = Mat::zeros(lawn.size(), lawn.type());
    Mat high = roofs.clone();
    for (int i = 0; i < 1200; ++i) {
        int x = rng.uniform(0, size), y = rng.uniform(0, size);
        ellipse(lawn, {x, y}, {rng.uniform(12, 120), rng.uniform(4, 20)}, -15, 0, 360,
                Scalar(70 + rng.uniform(0, 22), 119 + rng.uniform(0, 35), 89 + rng.uniform(0, 23)),
                FILLED);
    }
    for (auto lineSeg :
         std::vector<Vec4i>{{0, 320, size, 1210}, {0, 1100, size, 240}, {780, 0, 780, size}}) {
        Point a{lineSeg[0], lineSeg[1]}, b{lineSeg[2], lineSeg[3]};
        line(lawn, a, b, {173, 185, 180}, 83);
        line(lawn, a, b, {84, 83, 81}, 65);
        for (double t = 0; t < .99; t += .022)
            line(lawn, a + t * (b - a), a + (t + .012) * (b - a), {210, 220, 224}, 3);
    }
    for (int i = 0; i < 2800; ++i) {
        int x = rng.uniform(1, size - 1), y = rng.uniform(1, size - 1);
        if (lawn.at<Vec3b>(y, x)[1] < 110)
            continue;
        int r = rng.uniform(5, 24);
        circle(lawn, {x + 4, y + 4}, r, {37, 68, 44}, -1);
        circle(lawn, {x, y}, r, Scalar(rng.uniform(32, 77), rng.uniform(75, 138), rng.uniform(42, 85)),
               -1);
        circle(lawn, {x - r / 3, y - r / 4}, r / 2, {60, 145, 98}, -1);
    }
    int id = 0;
    for (Rect r : std::vector<Rect>{{345, 340, 220, 110},
                                    {860, 215, 180, 210},
                                    {925, 635, 210, 105},
                                    {425, 905, 205, 176},
                                    {210, 638, 167, 120},
                                    {844, 995, 190, 92},
                                    {580, 467, 121, 92}}) {
        ++id;
        Mat &m = id % 2 ? roofs : high;
        rectangle(lawn, r + Point(30, 35), {38, 58, 44}, -1);
        rectangle(lawn, r, {134, 142, 141}, -1);
        rectangle(m, r, id % 3 ? Scalar(188, 195, 193) : Scalar(72, 106, 188), -1);
        rectangle(m, r, {218, 228, 230}, 5);
        for (int x = r.x + 12; x < r.br().x - 8; x += 11)
            line(m, {x, r.y + 6}, {x, r.br().y - 7}, {125, 144, 159}, 2);
        for (int k = 0; k < 8; ++k) {
            int x = rng.uniform(r.x + 10, r.br().x - 35), y = rng.uniform(r.y + 10, r.br().y - 25);
            rectangle(m, {x, y, 22, 12}, {68, 65, 53}, -1);
            rectangle(m, {x - 3, y - 3, 21, 11}, {152, 117, 79}, -1);
        }
        putText(m, std::to_string(id), r.tl() + Point(18, 56), FONT_HERSHEY_SIMPLEX, 1.4, {50, 65, 71},
                4);
    }
    for (auto layer : {&lawn, &roofs, &high}) {
        Mat mask;
        inRange(*layer, Scalar(1, 1, 1), Scalar(255, 255, 255), mask);
        Mat noise(layer->size(), CV_16SC3);
        rng.fill(noise, RNG::NORMAL, Scalar::all(0), Scalar::all(32));
        GaussianBlur(noise, noise, {3, 3}, .6);
        add(*layer, noise, *layer, mask, CV_8U);
    }
    Array names;
    Json pos;
    for (int i = 0; i < 9; ++i) {
        int row = i / 3, col = (row % 2 ? 2 - i % 3 : i % 3);
        double x = (col - 1) * 9, y = (row - 1) * 8, z = 86 + (i % 2) * 3 + (i % 3);
        Mat photo = Mat::zeros(480, 640, CV_8UC3);
        for (auto [layer, h] : std::vector<std::pair<Mat, double>>{{lawn, 0}, {roofs, 11}, {high, 17}}) {
            double k = 600 / ((z - h) * 10);
            Mat rendered;
            warpAffine(layer, rendered,
                       Matx23d(k, 0, 319.5 - k * (720 + 10 * x), 0, k, 239.5 - k * (720 - 10 * y)),
                       photo.size());
            Mat mask;
            cvtColor(rendered, mask, COLOR_BGR2GRAY);
            rendered.copyTo(photo, mask);
        }
        QString file = path(dir, QString("image/IMG_%1.jpg").arg(i + 1, 3, 10, QChar('0')));
        require(imwrite(file.toStdString(), photo, {IMWRITE_JPEG_QUALITY, 97}), "演示图像写入失败");
        names.append(file);
        pos[file] = Array{114. + x / 102900., 22.55 + y / 110730., z};
    }
    save(path(dir, "project.json"), {{"name", "园区航测 · 合成样例"},
                                     {"type", 0},
                                     {"photos", names},
                                     {"pos", pos},
                                     {"focal", .9375},
                                     {"gps", true},
                                     {"fine", true},
                                     {"quality", 0},
                                     {"dense", true},
                                     {"gs", true},
                                     {"dom", true},
                                     {"mesh", true},
                                     {"las", true},
                                     {"xml", true},
                                     {"gsTiles", true},
                                     {"tilePoints", 8192},
                                     {"las14", true},
                                     {"created", stamp()},
                                     {"modified", stamp()},
                                     {"synthetic", true}});
    return dir;
}
} // namespace mg
