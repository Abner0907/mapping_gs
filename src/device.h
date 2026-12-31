#pragma once
#include <memory>
#include <string>
#include <vector>

namespace mg::device {
struct Vec {
    float x, y, z;
};
struct Point {
    Vec position, rgb, radius, base, axis[3];
    float opacity;
    Vec slope[3]{};
};
struct View {
    Vec eye, axis[3], background;
    int w, h;
    float f, cx, cy;
    bool ortho;
    int fullHeight = 0;
    bool emphasizeBorder = false;
    bool quickPolish = false;
    bool transmissionOnly = false;
    int previewBegin = 0;
};
struct Card {
    int id;
    std::string name;
    size_t memoryMiB;
};
struct Probe {
    std::vector<Card> cards;
    std::string error;
};
class Engine {
  public:
    virtual ~Engine() = default;
    virtual void image(View view, float *pixels) = 0;
    virtual void rgba(View view, unsigned char *pixels) = 0;
    virtual void step(View view, const float *target, int index, float lr) = 0;
    // Fit the final DC term against all views with a frozen visibility order.
    virtual bool polish(View, const float *, int, bool, bool) { return false; }
    virtual void download(Point *result) = 0;
};
Probe probe();
long long freeMiB(int id);
std::unique_ptr<Engine> createGroup(const std::vector<int> &ids, const std::vector<Point> &points,
                                    const std::vector<double> &balance = {});
std::unique_ptr<Engine> create(int id, const std::vector<Point> &points);
} // namespace mg::device
