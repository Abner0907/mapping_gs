#include "device.h"
#include <cuda_runtime.h>
#include <cub/device/device_radix_sort.cuh>
#include <cub/device/device_scan.cuh>
#include <stdexcept>
#include <map>
#include <future>
#include <cmath>
#include <algorithm>
#include <limits>

namespace mg::device {
namespace {
constexpr int tile = 8, threads = 256;
using Key = unsigned long long;
// The scan need only distinguish valid offsets from values above the list
// limit. Saturate before overflow even for millions of screen-sized splats.
constexpr unsigned maxPairs = 64000000;
struct AddOffsets {
    __host__ __device__ unsigned operator()(unsigned a, unsigned b) const {
        const unsigned sum = a + b;
        return sum > maxPairs ? maxPairs + 1 : sum;
    }
};
void check(cudaError_t e, const char *where) {
    if (e != cudaSuccess)
        throw std::runtime_error(std::string("CUDA ") + where + ": " + cudaGetErrorString(e));
}
#define CUDA_TRY(expr) check((expr), #expr)
template <typename T> struct Buffer {
    T *p = nullptr;
    size_t capacity = 0;
    Buffer() = default;
    Buffer(const Buffer &) = delete;
    ~Buffer() {
        if (p)
            cudaFree(p);
    }
    void fit(size_t n) {
        if (n <= capacity)
            return;
        if (p) {
            CUDA_TRY(cudaFree(p));
            p = nullptr;
            capacity = 0;
        }
        CUDA_TRY(cudaMalloc(&p, n * sizeof(T)));
        capacity = n;
    }
};
struct Stream {
    cudaStream_t handle = nullptr;
    ~Stream() {
        if (handle)
            cudaStreamDestroy(handle);
    }
    operator cudaStream_t() const { return handle; }
};
// All visible pixels in a tile consume this compact record. Keep backward
// attributes and integer extents out of the display path.
struct alignas(16) Fragment {
    float u, v, a, b;
    float c, red, green, blue;
    float opacity;
    unsigned mask;
    unsigned depthKey;
    short2 rayXY;
};
struct Shape {
    int4 rect;
};
struct Grad {
    // Sum the two screen-space derivatives and the three independent
    // covariance entries. Lift to world space once per active Gaussian.
    Vec color, moment;
    float u, v;
    float alpha, weight;
};
__host__ __device__ inline Vec operator+(Vec a, Vec b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
__device__ inline Vec operator-(Vec a, Vec b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
__device__ inline Vec operator*(Vec a, float k) {
    return {a.x * k, a.y * k, a.z * k};
}
__device__ inline Vec operator*(Vec a, Vec b) {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}
__device__ inline float dot(Vec a, Vec b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
__device__ inline Vec rotate(const Vec *rows, Vec p) {
    return {dot(rows[0], p), dot(rows[1], p), dot(rows[2], p)};
}
__device__ inline Vec cross3(Vec u, Vec v) {
    return {u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
}
__device__ inline void accum(Vec *a, Vec x) {
    atomicAdd(&a->x, x.x);
    atomicAdd(&a->y, x.y);
    atomicAdd(&a->z, x.z);
}
__device__ inline Vec direction(const Point &p, const View &f) {
    Vec ray = p.position - f.eye;
    return f.ortho ? f.axis[2] : ray * rsqrtf(fmaxf(1.e-20f, dot(ray, ray)));
}
// Read one packed bound per point. Rejected points need no color, basis or covariance reads.
__device__ inline float4 bound(const Point &p) {
    return make_float4(p.position.x, p.position.y, p.position.z,
                       fmaxf(p.radius.x, fmaxf(p.radius.y, p.radius.z)));
}
__global__ void boundsOf(const Point *points, float4 *bounds, int n) {
    int id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id < n)
        bounds[id] = bound(points[id]);
}
__global__ void project(const Point *points, const float4 *bounds, int n, View f, Shape *shape,
                        Fragment *fragments, unsigned *count, Grad *clear, unsigned *wide,
                        bool polishing) {
    const int id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= n)
        return;
    count[id] = 0;
    const auto &e = points[id];
    float4 bnd = bounds[id];
    Vec camera = rotate(f.axis, Vec{bnd.x, bnd.y, bnd.z} - f.eye);
    if (!(camera.z > 1.e-7f))
        return;
    float k = f.ortho ? f.f : f.f / camera.z;
    Fragment s{};
    s.u = f.cx + k * camera.x;
    s.v = f.cy + k * camera.y;
    // Positive depths leave the sign bit free. Preserve exact float
    // order within each layer and blend estimates only after observations.
    s.depthKey = __float_as_uint(camera.z);
    if (f.previewBegin && id >= f.previewBegin)
        s.depthKey |= 0x80000000u;
    Vec dx = f.axis[0] * k - f.axis[2] * (f.ortho ? 0 : (s.u - f.cx) / camera.z);
    Vec dy = f.axis[1] * k - f.axis[2] * (f.ortho ? 0 : (s.v - f.cy) / camera.z);
    // Bound the projected covariance by the largest principal radius.
    if (s.u < 0 || s.v < 0 || s.u >= f.w || s.v >= f.h) {
        float r = bnd.w;
        float ex = fmaxf(-s.u, s.u - f.w), ey = fmaxf(-s.v, s.v - f.h);
        if ((ex > 0 && ex * ex > 9.01f * (dot(dx, dx) * r * r + .132f)) ||
            (ey > 0 && ey * ey > 9.01f * (dot(dy, dy) * r * r + .132f)))
            return;
    }
    Vec x = rotate(e.axis, dx) * e.radius, y = rotate(e.axis, dy) * e.radius;
    float a = dot(x, x) + .132f, b = dot(x, y), c = dot(y, y) + .132f;
    float det = a * c - b * b;
    if (!(det > 1.e-10f) || !isfinite(det) || !isfinite(s.u) || !isfinite(s.v))
        return;
    s.a = c / det;
    s.b = -b / det;
    s.c = a / det;
    float w = fminf(3 * sqrtf(a), 2.f * f.w),
          h = fminf(3 * sqrtf(c), 2.f * (f.fullHeight ? f.fullHeight : f.h));
    if (s.u + w < 0 || s.v + h < 0 || s.u - w >= f.w || s.v - h >= f.h)
        return;
    int x0 = max(0, __float2int_ru(s.u - w - .001f)) / tile,
        y0 = max(0, __float2int_ru(s.v - h - .001f)) / tile;
    int x1 = (min(f.w, int(s.u + w + 1)) + tile - 1) / tile,
        y1 = (min(f.h, int(s.v + h + 1)) + tile - 1) / tile;
    int area = (x1 - x0) * (y1 - y0);
    if (area <= 0)
        return;
    // Cull a tile if the tangent at the closest axis-aligned point separates
    // its full pixel rectangle from the ellipse. Use only a conservative test.
    unsigned mask = 0;
    if (area > 1 && area <= 32) {
        int bit = 0;
        for (int ty = y0; ty < y1; ty++)
            for (int tx = x0; tx < x1; tx++, bit++) {
                float x = tx * tile - s.u, y = ty * tile - s.v;
                float dx = fmaxf(x, 0.f) + fminf(x + tile - 1, 0.f);
                float dy = fmaxf(y, 0.f) + fminf(y + tile - 1, 0.f);
                float gx = dx * s.a + dy * s.b, gy = dx * s.b + dy * s.c;
                float lower = gx * (gx >= 0 ? x : x + tile - 1) + gy * (gy >= 0 ? y : y + tile - 1);
                if (lower <= 0 || lower * lower <= 9.015f * (gx * dx + gy * dy))
                    mask |= 1u << bit;
            }
        area = __popc(mask);
    }
    s.mask = mask;
    const Vec ray = direction(e, f);
    if (polishing)
        s.rayXY = make_short2(__float2int_rn(ray.x * 32767.f), __float2int_rn(ray.y * 32767.f));
    Vec color = e.rgb + rotate(e.slope, ray);
    s.red = __saturatef(color.x);
    s.green = __saturatef(color.y);
    s.blue = __saturatef(color.z);
    s.opacity = e.opacity;
    // Positive floats from 2 to 131072 span exactly 27 bits after
    // translation. Keep all mantissa bits. Outlying depths and preview
    // layers select the full key path for the entire frame.
    if (wide && s.depthKey - 0x40000000u >= (1u << 27))
        atomicExch(wide, 1u);
    fragments[id] = s;
    shape[id].rect = make_int4(x0, y0, x1, y1);
    // A single-device update skips invisible ids. Only initialize active
    // gradients here. Multi-device reduction still requires a full zero buffer.
    if (clear && area)
        clear[id] = {};
    count[id] = area;
}
// The upper 32 bits group the fragment list by tile. The lower bits order the
// positive camera-space depths. Stable sorting also preserves the point ID on ties.
__global__ void scatter(const Shape *shapes, const Fragment *fragments, const unsigned *offset, int n,
                        int cols, Key *keys, int *ids) {
    int id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= n)
        return;
    unsigned j = id ? offset[id - 1] : 0;
    if (j == offset[id])
        return;
    const Fragment &s = fragments[id];
    auto b = shapes[id].rect;
    unsigned mask = s.mask;
    int bit = 0;
    for (int y = b.y; y < b.w; ++y)
        for (int x = b.x; x < b.z; ++x) {
            if (mask && !(mask & (1u << bit++)))
                continue;
            if (ids) {
                keys[j] = (Key(y * cols + x) << 32) | s.depthKey;
                ids[j++] = id;
            } else {
                keys[j++] = (Key(y * cols + x) << 48) | (Key(s.depthKey - 0x40000000u) << 21) | id;
            }
        }
}
__global__ void boundaries(const Key *keys, int n, int2 *ranges, int *unpack) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
        return;
    if (unpack)
        unpack[i] = int(keys[i] & 0x1fffffu);
    int shift = unpack ? 48 : 32;
    unsigned int t = keys[i] >> shift;
    if (!i || (keys[i - 1] >> shift) != t)
        ranges[t].x = i;
    if (i == n - 1 || (keys[i + 1] >> shift) != t)
        ranges[t].y = i + 1;
}
// Forward and gradient replay share traversal, support and transmittance rules.
// During replay only the final RGB and the running prefix are needed.
template <bool backward, bool dcOnly = false, bool queued = false>
__global__ void blend(View f, const Fragment *fragments, const int2 *ranges, const int *ids, Vec *out,
                      const Vec *target, Grad *grads, uchar4 *display = nullptr) {
    int x = blockIdx.x * tile + threadIdx.x, y = blockIdx.y * tile + threadIdx.y;
    const bool valid = x < f.w && y < f.h;
    int slot = valid ? y * f.w + x : 0;
    auto range = ranges[blockIdx.y * gridDim.x + blockIdx.x];
    Vec sum{}, residual{}, final{};
    float through = valid ? 1.f : 0.f;
    if constexpr (backward) {
        final = out[slot];
        residual = final - target[slot];
        if (f.emphasizeBorder) {
            // Normalise in camera coordinates, also when a device renders a strip.
            float edge =
                fmaxf(fabsf(x - f.cx) / f.w, fabsf(y - f.cy) / (f.fullHeight ? f.fullHeight : f.h));
            residual = residual * (.84f + fminf(.62f, fmaxf(0.f, (edge - .30f) * 7.f)));
        }
    }
    // During stochastic updates, replay the same bounded prefix in both
    // directions. Full renders and final all-view correction keep the tail.
    const float cutoff = f.emphasizeBorder && target ? .022f : .008f;
    // Give each warp its own compact queue. Inactive lanes still load
    // fragments on partial edge tiles. Never read a partially written queue.
    static_assert(tile == 8);
    __shared__ Fragment queue[queued ? 64 : 1];
    int rank = threadIdx.y * tile + threadIdx.x;
    if constexpr (!queued) {
        if (!valid)
            return;
    }
    for (int base = range.x; base < range.y; base += queued ? 32 : range.y - range.x) {
        if constexpr (queued) {
            if (!__any_sync(0xffffffffu, through >= cutoff))
                break;
            int j = base + (rank & 31);
            if (j < range.y) {
                int id = ids[j];
                Fragment part = fragments[id];
                part.mask = id;
                queue[rank] = part;
            }
            __syncwarp();
        }
        const int batch = queued ? min(range.y - base, 32) : range.y - base;
        for (int k = 0; k < batch && through >= cutoff; ++k) {
            int id = queued ? int(queue[(rank & 32) + k].mask) : ids[base + k];
            const auto &s = queued ? queue[(rank & 32) + k] : fragments[id];
            float px = x - s.u, py = y - s.v, l = s.a * px + s.b * py, m = s.b * px + s.c * py;
            float r2 = l * px + m * py;
            if (r2 > 9)
                continue;
            Vec rgb{s.red, s.green, s.blue};
            float alpha = fminf(.998f, s.opacity * __expf(-.5f * r2)), weight = alpha * through;
            if constexpr (dcOnly) {
                Grad &d = grads[id];
                // The position/shape channels are idle during the angular pass.
                // Reuse them for the two horizontal first-order basis functions.
                const float u = s.rayXY.x * (1.f / 32767), v = s.rayXY.y * (1.f / 32767);
                Vec delta = residual * weight;
                accum(&d.color, delta);
                accum(&d.moment, delta * u);
                atomicAdd(&d.u, delta.x * v);
                atomicAdd(&d.v, delta.y * v);
                atomicAdd(&d.alpha, delta.z * v);
                atomicAdd(&d.weight, weight * (1.f + 2.f * (u * u + v * v)));
            } else if constexpr (backward) {
                Vec behind = (final - sum - rgb * weight) * (1.f / (through * (1 - alpha)));
                float g = dot(residual, rgb - behind) * weight;
                Grad &d = grads[id];
                accum(&d.color, residual * weight);
                atomicAdd(&d.u, g * l);
                atomicAdd(&d.v, g * m);
                accum(&d.moment, Vec{l * l, l * m, m * m} * g);
                atomicAdd(&d.alpha, g * (1 - s.opacity));
                atomicAdd(&d.weight, weight);
            }
            sum = sum + rgb * weight;
            through *= 1 - alpha;
        }
        if constexpr (queued)
            __syncwarp();
    }
    if (!valid)
        return;
    if constexpr (!backward) {
        Vec c = sum + f.background * through;
        if (display && f.transmissionOnly) {
            // Match the difference of two quantised green channels exactly.
            auto white = __float2uint_rn(255 * __saturatef(sum.y + through));
            auto black = __float2uint_rn(255 * __saturatef(sum.y));
            reinterpret_cast<unsigned char *>(display)[slot] = static_cast<unsigned char>(white - black);
        } else if (display) {
            // Write the display buffer directly. Training and raster products keep float RGB.
            display[slot] = make_uchar4(__float2uint_rn(255 * __saturatef(c.x)),
                                        __float2uint_rn(255 * __saturatef(c.y)),
                                        __float2uint_rn(255 * __saturatef(c.z)), 255);
        } else
            out[slot] = c;
    }
}
__device__ inline float clampF(float v, float lo, float hi) {
    return fminf(hi, fmaxf(lo, v));
}
__device__ inline float radius(float value, float base, float grad, float rate) {
    return clampF(value * expf(clampF(-.41f * rate * grad, -.08f, .08f)), .35f * base, 3.5f * base);
}
// For a screen derivative (l,m), the world-space ray gradient is
// h = l*dx + m*dy. C*h is linear in (l,m) too. Therefore the terms
// involving rotation, projected scale and perspective require only
// sum(g*l*l), sum(g*l*m) and sum(g*m*m), even across image partitions.
__device__ inline Vec worldBasis(const Point &p, Vec z) {
    return p.axis[0] * (z.x * p.radius.x) + p.axis[1] * (z.y * p.radius.y) +
           p.axis[2] * (z.z * p.radius.z);
}
__global__ void update(Point *points, float4 *bounds, const Grad *grads, const unsigned *active, int n,
                       float lr, View f) {
    int id = blockIdx.x * blockDim.x + threadIdx.x;
    if (id >= n)
        return;
    if (active && !active[id])
        return;
    const auto &d = grads[id];
    if (d.weight < 1.e-4f)
        return;
    Point &p = points[id];
    float rate = lr / (d.weight + .15f);
    Vec ray = direction(p, f);
    // Nadir strips have little vertical parallax. Keep the DC term identifiable
    // by fitting a vertical component centred near the average downward ray.
    if (f.emphasizeBorder)
        ray.z += .80f;
    Vec deltaC = d.color * (rate / (1.f + (f.emphasizeBorder ? 3.1f : 4.3f) * dot(ray, ray)));
    Vec color = p.rgb - deltaC * .74f;
    float channels[3]{deltaC.x, deltaC.y, deltaC.z};
    for (int j = 0; j < 3; ++j) {
        Vec v = p.slope[j] * .9995f - ray * (channels[j] * (f.emphasizeBorder ? 4.2f : 6.1f));
        Vec next = v * rsqrtf(fmaxf(1.f, 1.5376f * dot(v, v)));
        channels[j] = next.z - p.slope[j].z;
        p.slope[j] = next;
    }
    if (f.emphasizeBorder)
        color = color + Vec{channels[0], channels[1], channels[2]} * .8f;
    p.rgb = {clampF(color.x, 0, 1), clampF(color.y, 0, 1), clampF(color.z, 0, 1)};
    Vec camera = rotate(f.axis, p.position - f.eye);
    float k = f.ortho ? f.f : f.f / camera.z;
    float u = f.cx + k * camera.x, v0 = f.cy + k * camera.y;
    Vec dx = f.axis[0] * k - f.axis[2] * (f.ortho ? 0 : (u - f.cx) / camera.z);
    Vec dy = f.axis[1] * k - f.axis[2] * (f.ortho ? 0 : (v0 - f.cy) / camera.z);
    Vec ax = rotate(p.axis, dx) * p.radius, ay = rotate(p.axis, dy) * p.radius;
    Vec zx = ax * d.moment.x + ay * d.moment.y;
    Vec zy = ax * d.moment.y + ay * d.moment.z;
    Vec ux = worldBasis(p, zx), uy = worldBasis(p, zy);
    Vec angle = cross3(ux, dx) + cross3(uy, dy);
    Vec scale = ax * zx + ay * zy;
    Vec position = dx * d.u + dy * d.v;
    if (!f.ortho) {
        Vec nrm = f.axis[2];
        position =
            position - (dx * dot(ux, nrm) + dy * dot(uy, nrm) + nrm * (dot(dx, ux) + dot(dy, uy))) *
                           (1.f / camera.z);
    }
    float shapeRate = f.emphasizeBorder ? rate * (1.13f / .41f) : rate;
    p.radius = {radius(p.radius.x, p.base.x, scale.x, shapeRate),
                radius(p.radius.y, p.base.y, scale.y, shapeRate),
                radius(p.radius.z, p.base.z, scale.z, shapeRate)};
    p.opacity = clampF(p.opacity - (f.emphasizeBorder ? .84f : .61f) * rate * d.alpha, .03f, .995f);
    Vec v = angle * ((f.emphasizeBorder ? -.062f : -.04f) * rate);
    v = v * (1.f / fmaxf(1, sqrtf(dot(v, v)) / .035f));
    // Unit quaternion proportional to (1,v), applied to the three basis axes.
    float q = 2.f / (1 + dot(v, v));
    for (int i = 0; i < 3; ++i) {
        Vec t = cross3(v, p.axis[i]);
        p.axis[i] = p.axis[i] + (t + cross3(v, t)) * q;
    }
    float r = p.base.x;
    Vec delta = position * ((f.emphasizeBorder ? .38f : .19f) * rate * r * r);
    p.position =
        p.position -
        delta * (1.f / fmaxf(1, sqrtf(dot(delta, delta)) / ((f.emphasizeBorder ? .056f : .065f) * r)));
    bounds[id] = bound(p);
}

// Keep geometry and the near-vertical basis fixed. Normalise by the
// compositing weights times the squared norm of the scaled colour basis.
// Accumulate all views before updating to avoid favouring the last camera.
__global__ void correctColor(Point *points, const Grad *g, int n, Vec *velocity, bool reuse,
                             bool quick) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
        return;
    if (g[i].weight < .01f) {
        velocity[i] = {};
        return;
    }
    const Grad d = g[i];
    const float rate = (quick ? 1.78f : 1.61f) / (d.weight + .023f);
    const float du[] = {d.moment.x, d.moment.y, d.moment.z}, dv[] = {d.u, d.v, d.alpha};
    for (int k = 0; k < 3; k++) {
        auto a = points[i].slope[k];
        float x = a.x - 2.f * rate * du[k], y = a.y - 2.f * rate * dv[k];
        float room = fmaxf(0.f, 0.650364f - a.z * a.z);
        float scale = sqrtf(room / fmaxf(1.e-15f, fmaxf(room, x * x + y * y)));
        points[i].slope[k] = {x * scale, y * scale, a.z};
    }
    Vec delta = d.color * rate;
    if (reuse)
        delta = delta + velocity[i] * (quick ? .37f : .31f);
    velocity[i] = delta;
    Vec rgb = points[i].rgb - delta;
    points[i].rgb = {__saturatef(rgb.x), __saturatef(rgb.y), __saturatef(rgb.z)};
}
class Session final : public Engine {
    int id, n;
    Stream stream;
    Buffer<Point> model;
    Buffer<float4> bounds;
    Buffer<Shape> shape;
    Buffer<Fragment> fragments;
    Buffer<Grad> gradient;
    Buffer<unsigned> counts, offsets;
    Buffer<Key> unsorted, keys;
    Buffer<int> rawIds, ids;
    Buffer<int2> ranges;
    Buffer<Vec> result, staging, velocity;
    bool reuseColor = false;
    Buffer<uchar4> pixels8;
    Buffer<unsigned char> work;
    std::map<int, Buffer<Vec>> targets;
    size_t cacheLeft = 0;
    size_t largestImage = 0;

    void draw(View f, const Vec *target, bool collectAll = false, bool display = false,
              bool dcOnly = false) {
        if (f.w < 1 || f.h < 1 || size_t(f.w) * f.h > 64000000)
            throw std::runtime_error("CUDA 图像大小超限");
        const int cols = (f.w + tile - 1) / tile, rows = (f.h + tile - 1) / tile;
        const int blocks = (n + threads - 1) / threads;
        if (display)
            pixels8.fit(size_t(f.w) * f.h);
        else
            result.fit(size_t(f.w) * f.h);
        ranges.fit(cols * rows);
        if (target) {
            gradient.fit(n);
            if (collectAll)
                CUDA_TRY(cudaMemsetAsync(gradient.p, 0, n * sizeof(Grad), stream));
        }
        bool packed = n <= (1 << 21) && cols * rows <= 65536 && !f.previewBegin;
        CUDA_TRY(cudaMemsetAsync(offsets.p + n, 0, sizeof(unsigned), stream));
        project<<<blocks, threads, 0, stream>>>(model.p, bounds.p, n, f, shape.p, fragments.p, counts.p,
                                                target && !collectAll && !dcOnly ? gradient.p : nullptr,
                                                packed ? offsets.p + n : nullptr, dcOnly);
        CUDA_TRY(cudaGetLastError());
        size_t bytes = 0;
        CUDA_TRY(cub::DeviceScan::InclusiveScan(nullptr, bytes, counts.p, offsets.p, AddOffsets{}, n,
                                                stream.handle));
        work.fit(bytes);
        CUDA_TRY(cub::DeviceScan::InclusiveScan(work.p, bytes, counts.p, offsets.p, AddOffsets{}, n,
                                                stream.handle));
        unsigned info[2];
        CUDA_TRY(cudaMemcpyAsync(info, offsets.p + n - 1, sizeof(info), cudaMemcpyDeviceToHost, stream));
        CUDA_TRY(cudaStreamSynchronize(stream));
        unsigned pairs = info[0];
        packed = packed && !info[1];
        if (pairs > maxPairs)
            throw std::runtime_error("CUDA 瓦片列表过大，请缩小 ROI 或分辨率");
        CUDA_TRY(cudaMemsetAsync(ranges.p, 0, sizeof(int2) * cols * rows, stream));
        if (pairs) {
            // Reuse capacity across frames to avoid cudaMalloc during navigation.
            size_t capacity = std::min(maxPairs, pairs + pairs / 6);
            if (keys.capacity < pairs) {
                unsorted.fit(capacity);
                keys.fit(capacity);
                rawIds.fit(capacity);
                ids.fit(capacity);
            }
            scatter<<<blocks, threads, 0, stream>>>(shape.p, fragments.p, offsets.p, n, cols, unsorted.p,
                                                    packed ? nullptr : rawIds.p);
            CUDA_TRY(cudaGetLastError());
            int bits = 32;
            for (int i = cols * rows - 1; i; i >>= 1)
                ++bits;
            bytes = 0;
            Key *sorted = keys.p;
            if (packed) {
                // Input order is point ID order. The stable radix sort can ignore
                // the ID field and carries no separate value array.
                cub::DoubleBuffer<Key> buffers(unsorted.p, keys.p);
                CUDA_TRY(cub::DeviceRadixSort::SortKeys(nullptr, bytes, buffers, int(pairs), 21,
                                                        bits + 16, stream.handle));
                if (work.capacity < bytes)
                    work.fit(bytes + bytes / 6);
                CUDA_TRY(cub::DeviceRadixSort::SortKeys(work.p, bytes, buffers, int(pairs), 21,
                                                        bits + 16, stream.handle));
                sorted = buffers.Current();
            } else {
                CUDA_TRY(cub::DeviceRadixSort::SortPairs(nullptr, bytes, unsorted.p, keys.p, rawIds.p,
                                                         ids.p, int(pairs), 0, bits, stream.handle));
                if (work.capacity < bytes)
                    work.fit(bytes + bytes / 6);
                CUDA_TRY(cub::DeviceRadixSort::SortPairs(work.p, bytes, unsorted.p, keys.p, rawIds.p,
                                                         ids.p, int(pairs), 0, bits, stream.handle));
            }
            boundaries<<<(int(pairs) + threads - 1) / threads, threads, 0, stream>>>(
                sorted, int(pairs), ranges.p, packed ? ids.p : nullptr);
            CUDA_TRY(cudaGetLastError());
        }
        dim3 grid(cols, rows), block(tile, tile);
        blend<false, false, true><<<grid, block, 0, stream>>>(
            f, fragments.p, ranges.p, ids.p, result.p, target, nullptr, display ? pixels8.p : nullptr);
        CUDA_TRY(cudaGetLastError());
        if (dcOnly) {
            blend<true, true><<<grid, block, 0, stream>>>(f, fragments.p, ranges.p, ids.p, result.p,
                                                          target, gradient.p, nullptr);
            CUDA_TRY(cudaGetLastError());
        } else if (target) {
            blend<true><<<grid, block, 0, stream>>>(f, fragments.p, ranges.p, ids.p, result.p, target,
                                                    gradient.p, nullptr);
            CUDA_TRY(cudaGetLastError());
        }
    }

  public:
    Session(int gpu, const std::vector<Point> &data) : id(gpu), n(int(data.size())) {
        if (!n || data.size() > 5000000)
            throw std::runtime_error("CUDA 高斯数量无效");
        CUDA_TRY(cudaSetDevice(id));
        CUDA_TRY(cudaStreamCreateWithFlags(&stream.handle, cudaStreamNonBlocking));
        model.fit(n);
        bounds.fit(n);
        shape.fit(n);
        fragments.fit(n);
        counts.fit(n);
        offsets.fit(n + 1);
        CUDA_TRY(
            cudaMemcpyAsync(model.p, data.data(), sizeof(Point) * n, cudaMemcpyHostToDevice, stream));
        boundsOf<<<(n + threads - 1) / threads, threads, 0, stream>>>(model.p, bounds.p, n);
        CUDA_TRY(cudaGetLastError());
        CUDA_TRY(cudaStreamSynchronize(stream));
        size_t free, total;
        CUDA_TRY(cudaMemGetInfo(&free, &total));
        cacheLeft = std::min<size_t>(free / 5, 768ull << 20);
    }
    ~Session() override {
        cudaSetDevice(id);
        cudaStreamSynchronize(stream);
    }
    void image(View f, float *pixels) override {
        static_assert(sizeof(Vec) == sizeof(float) * 3);
        CUDA_TRY(cudaSetDevice(id));
        draw(f, nullptr);
        CUDA_TRY(
            cudaMemcpyAsync(pixels, result.p, sizeof(Vec) * f.w * f.h, cudaMemcpyDeviceToHost, stream));
        CUDA_TRY(cudaStreamSynchronize(stream));
    }
    void rgba(View f, unsigned char *dst) override {
        CUDA_TRY(cudaSetDevice(id));
        draw(f, nullptr, false, true);
        int n = f.w * f.h;
        CUDA_TRY(cudaMemcpyAsync(dst, pixels8.p, n * (f.transmissionOnly ? 1 : sizeof(uchar4)),
                                 cudaMemcpyDeviceToHost, stream));
        CUDA_TRY(cudaStreamSynchronize(stream));
    }
    void differentiate(View f, const float *target, int index, Grad *dst, bool dcOnly = false) {
        CUDA_TRY(cudaSetDevice(id));
        size_t len = size_t(f.w) * f.h;
        // A coarse-to-fine transition retires the lower resolution targets.
        // Keep the full-resolution block resident instead of re-uploading the
        // tail cameras on every epoch when both scales exceed the cache.
        if (largestImage && len > 2 * largestImage && f.emphasizeBorder) {
            CUDA_TRY(cudaStreamSynchronize(stream));
            for (auto &entry : targets)
                cacheLeft += sizeof(Vec) * entry.second.capacity;
            targets.clear();
        }
        largestImage = std::max(largestImage, len);
        auto it = targets.find(index);
        Vec *data;
        if (it != targets.end()) {
            if (it->second.capacity != len)
                throw std::runtime_error("训练影像尺寸变化");
            data = it->second.p;
        } else {
            auto *cache = &staging;
            if (len * sizeof(Vec) <= cacheLeft) {
                cache = &targets[index];
                cacheLeft -= len * sizeof(Vec);
            }
            cache->fit(len);
            data = cache->p;
            CUDA_TRY(cudaMemcpyAsync(data, target, len * sizeof(Vec), cudaMemcpyHostToDevice, stream));
        }
        draw(f, data, dst != nullptr, false, dcOnly);
        if (dst) {
            CUDA_TRY(cudaMemcpyAsync(dst, gradient.p, n * sizeof(Grad), cudaMemcpyDeviceToHost, stream));
            CUDA_TRY(cudaStreamSynchronize(stream));
        }
    }
    bool polish(View f, const float *target, int index, bool first, bool last) override {
        CUDA_TRY(cudaSetDevice(id));
        if (first) {
            gradient.fit(n);
            CUDA_TRY(cudaMemsetAsync(gradient.p, 0, n * sizeof(Grad), stream));
        }
        f.emphasizeBorder = false;
        differentiate(f, target, index, nullptr, true);
        if (last)
            adjust(nullptr, f.quickPolish);
        return true;
    }
    void readColor(Grad *out) {
        CUDA_TRY(cudaSetDevice(id));
        CUDA_TRY(cudaMemcpyAsync(out, gradient.p, n * sizeof(Grad), cudaMemcpyDeviceToHost, stream));
        CUDA_TRY(cudaStreamSynchronize(stream));
    }
    void adjust(const Grad *batch, bool quick) {
        CUDA_TRY(cudaSetDevice(id));
        if (batch) {
            gradient.fit(n);
            CUDA_TRY(
                cudaMemcpyAsync(gradient.p, batch, n * sizeof(Grad), cudaMemcpyHostToDevice, stream));
        }
        velocity.fit(n);
        correctColor<<<(n + threads - 1) / threads, threads, 0, stream>>>(model.p, gradient.p, n,
                                                                          velocity.p, reuseColor, quick);
        reuseColor = true;
        CUDA_TRY(cudaGetLastError());
        if (batch)
            CUDA_TRY(cudaStreamSynchronize(stream));
    }
    void apply(float lr, const Grad *src, View f) {
        reuseColor = false;
        if (src) {
            CUDA_TRY(cudaSetDevice(id));
            gradient.fit(n);
            CUDA_TRY(cudaMemcpyAsync(gradient.p, src, n * sizeof(Grad), cudaMemcpyHostToDevice, stream));
        }
        update<<<(n + threads - 1) / threads, threads, 0, stream>>>(model.p, bounds.p, gradient.p,
                                                                    src ? nullptr : counts.p, n, lr, f);
        CUDA_TRY(cudaGetLastError());
        if (src)
            CUDA_TRY(cudaStreamSynchronize(stream));
    }
    void step(View f, const float *target, int index, float lr) override {
        differentiate(f, target, index, nullptr);
        apply(lr, nullptr, f);
    }
    void download(Point *dst) override {
        CUDA_TRY(cudaSetDevice(id));
        CUDA_TRY(cudaMemcpyAsync(dst, model.p, sizeof(Point) * n, cudaMemcpyDeviceToHost, stream));
        CUDA_TRY(cudaStreamSynchronize(stream));
    }
};
// Replicated models with disjoint pixel bands. Each band traverses every
// contributing splat. Reduce raw derivatives BEFORE normalizing by weight,
// so a splat crossing the band boundary receives exactly one update.
class Group final : public Engine {
    std::vector<std::unique_ptr<Session>> sessions;
    std::vector<std::vector<Grad>> local;
    size_t points;
    std::vector<double> weights;
    template <class F> void parallel(int count, F fn) {
        std::vector<std::future<void>> futures;
        for (int i = 1; i < count; ++i)
            futures.push_back(std::async(std::launch::async, [&, i] { fn(i); }));
        fn(0);
        for (auto &f : futures)
            f.get();
    }
    template <class F> int bands(View v, F fn) {
        int count = std::min(int(sessions.size()), v.h);
        if (count <= 0)
            throw std::runtime_error("CUDA 分区高度无效");
        // Reserve one complete row per active session. Distribute the
        // remaining scanlines according to the device's compute capacity.
        double total = 0;
        for (int k = 0; k < count; ++k)
            total += weights[k];
        std::vector<int> boundaries(count + 1);
        double cumulative = 0;
        for (int k = 0; k < count; ++k) {
            cumulative += weights[k];
            boundaries[k + 1] = k == count - 1 ? v.h : k + 1 + int((v.h - count) * cumulative / total);
        }
        parallel(count, [&](int k) {
            int y = boundaries[k];
            auto slice = v;
            slice.fullHeight = v.h;
            slice.h = boundaries[k + 1] - y;
            slice.cy -= y;
            fn(k, slice, size_t(y) * v.w * 3);
        });
        return count;
    }

  public:
    Group(const std::vector<int> &ids, const std::vector<Point> &data,
          const std::vector<double> &balance)
        : local(ids.size()), points(data.size()) {
        if (ids.empty())
            throw std::runtime_error("未选择 CUDA 设备");
        if (!balance.empty() && balance.size() != ids.size())
            throw std::runtime_error("CUDA 分区参数数量不符");
        for (int i : ids) {
            cudaDeviceProp p{};
            CUDA_TRY(cudaGetDeviceProperties(&p, i));
            double weight =
                balance.empty() ? double(std::max(1, p.multiProcessorCount)) : balance[weights.size()];
            if (!(weight > 0 && weight <= 1.e6))
                throw std::runtime_error("CUDA 分区权重无效");
            weights.push_back(weight);
            sessions.push_back(std::make_unique<Session>(i, data));
        }
    }
    void image(View v, float *pixels) override {
        bands(v, [&](int k, View part, size_t offset) { sessions[k]->image(part, pixels + offset); });
    }
    void rgba(View v, unsigned char *dst) override {
        bands(v, [&](int k, View part, size_t offset) {
            sessions[k]->rgba(part, dst + (offset / 3) * (v.transmissionOnly ? 1 : 4));
        });
    }
    void step(View v, const float *target, int index, float lr) override {
        int count = bands(v, [&](int k, View part, size_t offset) {
            local[k].resize(points);
            sessions[k]->differentiate(part, target + offset, index, local[k].data());
        });
        for (int k = 1; k < count; ++k)
            for (size_t i = 0; i < points; ++i) {
                auto &a = local[0][i], &b = local[k][i];
                a.color = a.color + b.color;
                a.u += b.u;
                a.v += b.v;
                a.moment = a.moment + b.moment;
                a.alpha += b.alpha;
                a.weight += b.weight;
            }
        parallel(int(sessions.size()), [&](int k) { sessions[k]->apply(lr, local[0].data(), v); });
    }
    bool polish(View v, const float *target, int index, bool first, bool last) override {
        // Keep each strip's contributions resident across cameras. Reduce at
        // the epoch boundary so every replica receives one identical step.
        if (first) {
            active.assign(sessions.size(), 0);
        }
        bands(v, [&](int k, View part, size_t offset) {
            sessions[k]->polish(part, target + offset, index, !active[k], false);
            active[k] = 1;
        });
        if (!last)
            return true;
        parallel(int(sessions.size()), [&](int k) {
            if (!active[k])
                return;
            local[k].resize(points);
            sessions[k]->readColor(local[k].data());
        });
        for (size_t k = 1; k < local.size(); ++k)
            if (active[k])
                for (size_t i = 0; i < points; ++i) {
                    local[0][i].color = local[0][i].color + local[k][i].color;
                    auto &a = local[0][i], &b = local[k][i];
                    a.moment = a.moment + b.moment;
                    a.u += b.u;
                    a.v += b.v;
                    a.alpha += b.alpha;
                    a.weight += b.weight;
                }
        parallel(int(sessions.size()),
                 [&](int k) { sessions[k]->adjust(local[0].data(), v.quickPolish); });
        return true;
    }
    void download(Point *dst) override { sessions.front()->download(dst); }

  private:
    std::vector<unsigned char> active;
};
} // namespace
std::unique_ptr<Engine> createGroup(const std::vector<int> &ids, const std::vector<Point> &data,
                                    const std::vector<double> &balance) {
    return std::make_unique<Group>(ids, data, balance);
}

long long freeMiB(int id) {
    int previous;
    if (cudaGetDevice(&previous) != cudaSuccess || cudaSetDevice(id) != cudaSuccess)
        return -1;
    size_t available = 0, total = 0;
    auto rc = cudaMemGetInfo(&available, &total);
    cudaSetDevice(previous);
    return rc == cudaSuccess ? static_cast<long long>(available >> 20) : -1;
}
Probe probe() {
    Probe info;
    int count = 0;
    auto err = cudaGetDeviceCount(&count);
    if (err != cudaSuccess) {
        info.error = cudaGetErrorString(err);
        cudaGetLastError();
        return info;
    }
    for (int i = 0; i < count; ++i) {
        cudaDeviceProp prop{};
        cudaFuncAttributes attr{};
        if ((err = cudaGetDeviceProperties(&prop, i)) != cudaSuccess ||
            (err = cudaSetDevice(i)) != cudaSuccess ||
            (err = cudaFuncGetAttributes(&attr, project)) != cudaSuccess) {
            info.error = cudaGetErrorString(err);
            cudaGetLastError();
            continue;
        }
        info.cards.push_back({i, prop.name, prop.totalGlobalMem >> 20});
    }
    if (!count)
        info.error = "没有可用的 NVIDIA 设备";
    return info;
}
std::unique_ptr<Engine> create(int id, const std::vector<Point> &points) {
    return std::make_unique<Session>(id, points);
}
} // namespace mg::device
