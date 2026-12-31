#pragma once
#include "core.h"
#include "device.h"

namespace mg {
size_t isolatePreview(Scene &s, double distance);
constexpr int allGpus = 1024;
// 0 automatically selects the first supported CUDA card, 1 CPU, 2+i CUDA i.
const device::Probe &hardware();
QString deviceLabel(int choice);
// Paint only background-coloured pixels. A frustum intersection is necessary
// for stereo support, but does not establish visibility or a correspondence.
Json coverage(const Scene &s, int index, QImage &rendered);
class Compute {
    std::unique_ptr<device::Engine> engine;
    V reference{};
    int mode;
    int previewBegin = 0;
    bool emphasizeBorder = false;
    device::View camera(const Frame &f, V background) const;

  public:
    QString label = "CPU", fallback;
    Compute(const Scene &s, int choice, const vector<V> *initial = nullptr);
    bool gpu() const { return bool(engine); }
    cv::Mat image(const Scene &s, const Frame &f, int workers, V bg);
    void step(const Frame &f, V bg, const cv::Mat &target, int index, double rate);
    QImage display(const Scene &s, const Frame &f, V bg);
    cv::Mat1b transmission(const Scene &s, const Frame &view);
    QImage perspective(const Scene &s, int index, int longEdge);
    bool polish(const Frame &frame, V bg, const cv::Mat &photo, int index, bool first, bool last,
                bool quick = false);
    void sync(Scene &s);
};
inline constexpr auto edgeFile = "3dgs/estimated-edge.ply";
Scene estimateEdges(const Scene &s, const Job &j, Compute &renderer);
void appendEdges(Scene &s, QString root);
} // namespace mg
