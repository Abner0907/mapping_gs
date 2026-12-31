#include "frames.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
namespace mg {
Clip::Clip(QString file, std::function<bool(int)> advance) : stream(file.toStdString()) {
    require(stream.isOpened(), "不能解码视频");
    fps = stream.get(cv::CAP_PROP_FPS);
    require(std::isfinite(fps) && fps > 0 && fps < 10000, "无法确定帧率");
    double n = stream.get(cv::CAP_PROP_FRAME_COUNT);
    if (file.endsWith(".ts", Qt::CaseInsensitive) || !std::isfinite(n) || n <= 0 || n > INT_MAX) {
        // Transport streams may have timestamp gaps. Count decodable frames
        // and reopen, without relying on seeking or the container duration.
        while (stream.grab()) {
            if (advance && count % 16 == 0 && !advance(count)) {
                count = 0;
                return;
            }
            require(count < INT_MAX, "视频太长，请先分段");
            ++count;
        }
        stream.release();
        require(stream.open(file.toStdString()), "无法重新打开视频");
    } else
        count = qRound(n);
    require(count > 0, "没有可解码的视频帧");
}
QStringList Clip::extract(QString folder, int first, int last, double interval,
                          std::function<bool(int)> advance) {
    require(first >= 0 && first < last && last <= count && interval >= 0 && interval * fps <= INT_MAX,
            "区间无效");
    require(QDir().mkpath(folder), "无法创建关键帧目录");
    QStringList files;
    cv::Mat previous, best, thumbnail;
    double score = -1.;
    int picked = -1;
    auto write = [&]() {
        if (best.empty())
            return;
        if (previous.empty() || interval > 0 ||
            cv::norm(thumbnail, previous, cv::NORM_L1) / thumbnail.total() >= 6.) {
            auto name = path(folder, QString("%1.jpg").arg(picked, 8, 10, QChar('0')));
            require(!QFileInfo::exists(name) && cv::imwrite(name.toStdString(), best), "关键帧写入失败");
            files << name;
            previous = thumbnail;
        }
        best.release();
        score = -1;
    };
    int stride = std::max(1, qRound(fps * (interval > 0 ? interval : .3)));
    for (int i = 0; i < last; ++i) {
        if (advance && !advance(i))
            return files;
        if (!stream.grab())
            break;
        if (i < first)
            continue;
        const int offset = (i - first) % stride;
        if (offset == 0)
            write();
        if (offset && (interval > 0 || offset % std::max(1, stride / 3)))
            continue;
        cv::Mat frame;
        if (!stream.retrieve(frame) || frame.empty())
            continue;
        if (interval > 0) {
            best = frame;
            picked = i;
            continue;
        }
        cv::Mat downsampled, gray, lap;
        cv::resize(frame, downsampled, {256, 144}, 0, 0, cv::INTER_AREA);
        cv::cvtColor(downsampled, gray, cv::COLOR_BGR2GRAY);
        cv::Laplacian(gray, lap, CV_32F);
        cv::Scalar mu, sd;
        cv::meanStdDev(lap, mu, sd);
        if (sd[0] > score) {
            score = sd[0];
            best = frame;
            picked = i;
            thumbnail = gray;
        }
    }
    write();
    require(!files.empty(), "所选区间没有可提取的影像");
    return files;
}
} // namespace mg
