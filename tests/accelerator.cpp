#include "compute.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QTemporaryDir>
#include <QDebug>
using namespace mg;
static double rmse(const cv::Mat &a, const cv::Mat &b) {
    return std::sqrt(cv::norm(a, b, cv::NORM_L2SQR) / (3 * a.total()));
}
// Exercise overlapping Gaussian footprints at a non-tile-aligned boundary.
// A second session on card zero also covers this path on single-GPU machines.
static void comparePartitions(int first, int second) {
    vector<device::Point> points;
    for (int i = 0; i < 30; ++i) {
        device::Point p{};
        p.position = {float(i % 6 - 3) * .18f, float(i / 6 - 2) * .19f, 3.f + float(i % 3) / 10.f};
        p.axis[0].x = p.axis[1].y = p.axis[2].z = 1;
        p.radius = p.base = {.2f, .3f, .15f};
        p.opacity = .65f;
        p.rgb = {.4f, float(i % 6) * .11f, .89f};
        points.push_back(p);
    }
    auto whole = device::create(first, points);
    auto split = device::createGroup({first, second}, points, {2., 3.});
    device::View view{};
    view.axis[0].x = view.axis[1].y = view.axis[2].z = 1;
    view.w = 151;
    view.h = 97;
    view.cx = 75;
    view.cy = 48;
    view.f = 112;
    cv::Mat a(view.h, view.w, CV_32FC3), b = a.clone(),
                                         target(view.h, view.w, CV_32FC3, cv::Scalar(.1, .65, .2));
    for (int i = 0; i < 8; ++i) {
        whole->image(view, a.ptr<float>());
        split->image(view, b.ptr<float>());
        require(rmse(a, b) < 1.e-4, "分区合成出现接缝或参数更新不一致");
        whole->step(view, target.ptr<float>(), 0, .45f);
        split->step(view, target.ptr<float>(), 0, .45f);
    }
    // Verify the full and compact keys on the same scene. A preview
    // boundary after the final point requests wide keys without changing order.
    auto full = view;
    full.previewBegin = int(points.size());
    whole->image(full, a.ptr<float>());
    whole->image(view, b.ptr<float>());
    require(rmse(a, b) < 1.e-7, "紧凑排序改变了遮挡顺序");
    auto mode = view;
    mode.transmissionOnly = true;
    cv::Mat1b t0(mode.h, mode.w), t1(mode.h, mode.w);
    whole->rgba(mode, t0.data);
    split->rgba(mode, t1.data);
    require(cv::norm(t0, t1, cv::NORM_INF) <= 1, "分区透射率不一致");
    auto before = points, after = points;
    whole->download(before.data());
    cv::Mat secondImage(view.h, view.w, CV_32FC3, cv::Scalar(.18, .4, .25));
    for (int epoch = 0; epoch < 3; ++epoch) {
        whole->image(view, a.ptr<float>());
        auto loss = [&](const cv::Mat &im) {
            return cv::norm(im, target, cv::NORM_L2SQR) + cv::norm(im, secondImage, cv::NORM_L2SQR);
        };
        double prev = loss(a);
        for (auto engine : {whole.get(), split.get()}) {
            require(engine->polish(view, target.ptr<float>(), 0, true, false), "调色累积失败");
            engine->image(view, b.ptr<float>());
            require(rmse(a, b) < 1.e-4, "整组观测之前修改了颜色");
            require(engine->polish(view, secondImage.ptr<float>(), 1, false, true), "调色更新失败");
        }
        whole->image(view, a.ptr<float>());
        split->image(view, b.ptr<float>());
        require(rmse(a, b) < 1.e-4 && loss(a) < prev, "分区联合调色误差异常");
    }
    whole->download(after.data());
    for (size_t i = 0; i < after.size(); ++i) {
        auto &p = before[i], &q = after[i];
        require(p.position.x == q.position.x && p.position.y == q.position.y &&
                    p.position.z == q.position.z && p.radius.x == q.radius.x &&
                    p.radius.y == q.radius.y && p.radius.z == q.radius.z && p.opacity == q.opacity,
                "联合调色修改了几何或不透明度");
    }
    auto hidden = view;
    hidden.eye.z = 100;
    whole->polish(hidden, target.ptr<float>(), 0, true, true);
    whole->image(view, b.ptr<float>());
    require(rmse(a, b) < 1.e-7, "未清理不可见点的上一轮梯度");
    qInfo() << "partition test CUDA devices" << first << second << "passed";
}
// Check the reduced screen-space derivatives independently by differencing
// a single Gaussian's image loss. All 63 pixels stay inside the footprint so
// clipping and discrete changes in visibility cannot affect the differences.
static void checkMoments(int card, bool ortho) {
    device::Point p{};
    p.position = {.13f, -.09f, 3.25f};
    p.radius = p.base = {.39f, .24f, .32f};
    p.opacity = .63f;
    p.rgb = {.78f, .56f, .29f};
    const M basis = cv::Quatd(1., .32, -.19, .23).normalize().toRotMat3x3();
    for (int i = 0; i < 3; ++i)
        p.axis[i] = {float(basis(0, i)), float(basis(1, i)), float(basis(2, i))};
    device::View f{};
    f.ortho = ortho;
    f.w = 9;
    f.h = 7;
    f.cx = 4;
    f.cy = 3;
    f.axis[0].x = f.axis[1].y = f.axis[2].z = 1;
    f.f = ortho ? 16 : 52;
    cv::Mat_<cv::Vec3f> target(f.h, f.w);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x)
            target(y, x) = cv::Vec3f(.055f * (x + 1), .08f * y, .09f);
    auto vec = [](device::Vec v) { return V(v.x, v.y, v.z); };
    V pos = vec(p.position), rad = vec(p.radius);
    auto rotation = [](V a) { return cv::Quatd(1., a[0], a[1], a[2]).normalize().toRotMat3x3(); };
    auto loss = [&](int param, double step, double *weight = nullptr) {
        V center = pos, extent = rad, turn{};
        if (param < 3)
            center[param] += step;
        else if (param < 6)
            extent[param - 3] *= std::exp(step);
        else
            turn[param - 6] = step * .5;
        M axes = (rotation(turn) * basis).t();
        double k = ortho ? f.f : f.f / center[2];
        V dx = (axes * V(k, 0, ortho ? 0 : -k * center[0] / center[2])).mul(extent);
        V dy = (axes * V(0, k, ortho ? 0 : -k * center[1] / center[2])).mul(extent);
        cv::Matx22d inverse =
            cv::Matx22d(dx.dot(dx) + .132, dx.dot(dy), dy.dot(dx), dy.dot(dy) + .132).inv();
        double total = 0;
        for (int y = 0; y < f.h; ++y)
            for (int x = 0; x < f.w; ++x) {
                cv::Vec2d delta(x - f.cx - k * center[0], y - f.cy - k * center[1]);
                double r2 = delta.dot(inverse * delta);
                require(r2 < 9, "微分测试超出投影范围");
                double alpha = p.opacity * std::exp(-.5 * r2);
                if (weight)
                    *weight += alpha;
                auto residual = vec(p.rgb) * alpha - V(target(y, x));
                total += .5 * residual.dot(residual);
            }
        return total;
    };
    double weight = 0, eps = 1.e-5;
    loss(0, 0, &weight);
    V grad[3]{};
    for (int j = 0; j < 9; ++j)
        grad[j / 3][j % 3] = (loss(j, eps) - loss(j, -eps)) / (2 * eps);
    float lr = .55f;
    auto engine = device::create(card, {p});
    engine->step(f, target.ptr<float>(), 0, lr);
    device::Point updated;
    engine->download(&updated);
    double rate = lr / (weight + .15);
    V expectedPos = pos - grad[0] * (.19 * rate * rad[0] * rad[0]);
    V expectedRadius = rad;
    for (int i = 0; i < 3; ++i)
        expectedRadius[i] *= std::exp(-.41 * rate * grad[1][i]);
    M expectedBasis = rotation(grad[2] * (-.04 * rate)) * basis;
    double posError = cv::norm(vec(updated.position) - expectedPos);
    double radiusError = cv::norm(vec(updated.radius) - expectedRadius);
    double axisError = 0;
    for (int i = 0; i < 3; ++i)
        axisError = std::max(axisError,
                             cv::norm(vec(updated.axis[i]) -
                                      V(expectedBasis(0, i), expectedBasis(1, i), expectedBasis(2, i))));
    qInfo() << "finite difference" << (ortho ? "orthographic" : "perspective") << posError << radiusError
            << axisError;
    require(std::max({posError, radiusError, axisError}) < 1.e-6,
            "高斯中心、长轴或旋转的导数与有限差分不符");
}
int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    try {
        const auto &hw = hardware();
        if (hw.cards.empty()) {
            qInfo() << "CUDA unavailable:" << hw.error.c_str();
            return app.arguments().contains("--require") ? 1 : 77;
        }
        const int gpu = hw.cards[0].id + 2;
        qInfo().noquote() << deviceLabel(gpu);
        checkMoments(gpu - 2, false);
        checkMoments(gpu - 2, true);
        {
            Scene scene;
            scene.splat = true;
            Ellipsoid p;
            p.p = {0, 0, 4};
            p.radius = {.2, .2, .2};
            p.opacity = .998;
            p.rgb = {1, 0, 0};
            scene.points.push_back(p);
            scene.previewBegin = scene.points.size();
            p.p = {0, 0, 1};
            p.radius = {.4, .4, .4};
            p.rgb = {0, 1, 0};
            scene.points.push_back(p);
            Frame view;
            view.w = view.h = 61;
            view.cx = view.cy = 30;
            view.focal = 50;
            view.axes = M::eye();
            view.eye = {0, 0, 0};
            require(scene.bounds().first[2] == 4, "估算点改变了主模型边界");
            for (int mode : {1, gpu}) {
                Compute renderer(scene, mode);
                auto image = renderer.display(scene, view, {});
                auto center = image.pixelColor(30, 30);
                require(center.red() > 250 && center.green() == 0 &&
                            image.pixelColor(48, 30).green() > 90,
                        "估算点遮挡实测表面或未填充空白");
            }
        }
        QTemporaryDir dir;
        require(dir.isValid(), "临时目录创建失败");
        QString root = sampleProject(dir.path());
        Job j{root, load(path(root, "project.json")), nullptr, {}};
        j.cfg["steps"] = 72;
        j.cfg["workers"] = 6;
        auto model = solve(j);
        densify(model, j);
        initShapes(model);
        auto f = model.cameras[0].scaled(1.5);
        V bg(.07, .075, .08);
        Compute a(model, 1), b(model, gpu);
        require(b.gpu() && !a.gpu(), "后端选择失败");
        for (int test = 0; test < 4; ++test) {
            auto view = f;
            if (test == 1) {
                view.ortho = true;
                view.focal = 8;
                view.w = 901;
                view.h = 733;
            }
            if (test == 2)
                view.eye += view.axes.t() * V(0, 0, 1000);
            if (test == 3) {
                view.w = 1;
                view.h = 1;
                view.cx = 0;
                view.cy = 0;
            }
            auto cpu = a.image(model, view, 6, bg), cuda = b.image(model, view, 6, bg);
            auto mask = b.transmission(model, view);
            auto black = b.display(model, view, {0, 0, 0}), white = b.display(model, view, {1, 1, 1});
            for (int y = 0; y < view.h; ++y)
                for (int x = 0; x < view.w; ++x)
                    require(mask(y, x) == qGreen(white.pixel(x, y)) - qGreen(black.pixel(x, y)),
                            "CUDA 透射率不一致");
            auto packed = b.display(model, view, bg);
            require(packed.size() == QSize(view.w, view.h), "显示尺寸错误");
            for (int y = 0; y < view.h; y += 13)
                for (int x = 0; x < view.w; x += 17) {
                    auto pixel = packed.pixelColor(x, y);
                    auto v = cuda.at<cv::Vec3f>(y, x);
                    require(std::abs(pixel.red() - v[0] * 255) <= 1 &&
                                std::abs(pixel.green() - v[1] * 255) <= 1 &&
                                std::abs(pixel.blue() - v[2] * 255) <= 1 && pixel.alpha() == 255,
                            "显卡输出通道错误");
                }
            double diff = rmse(cpu, cuda);
            qInfo() << "view" << test << "RMSE" << diff;
            require(diff < .001, "渲染误差超过阈值");
        }
        auto timing = [&](Compute &compute) {
            vector<double> samples;
            for (int k = -3; k < 21; ++k) {
                Frame v = f;
                v.cx += k * .47;
                QElapsedTimer timer;
                timer.start();
                auto rgb = compute.image(model, v, 6, bg);
                if (k >= 0)
                    samples.push_back(timer.nsecsElapsed() / 1e6);
            }
            std::sort(samples.begin(), samples.end());
            return samples[samples.size() / 2];
        };
        double cpuTime = timing(a), gpuTime = timing(b);
        qInfo() << "points" << model.points.size() << "resolution" << f.w << f.h
                << "render median ms CPU" << cpuTime << "GPU" << gpuTime << "speedup"
                << cpuTime / gpuTime;
        auto cpu = model, device = model;
        j.cfg["backend"] = 1;
        optimize(cpu, j);
        j.cfg["backend"] = gpu;
        optimize(device, j);
        auto duration = [](const Scene &s) { return s.stats["优化耗时 (ms)"].toDouble(); };
        qInfo() << "CPU" << cpu.stats << "CUDA" << device.stats;
        qInfo() << "training speedup" << duration(cpu) / duration(device);
        require(device.stats["训练后端"].toString().startsWith("CUDA") &&
                    device.stats["训练 PSNR (dB)"].toDouble() >
                        device.stats["初始 PSNR (dB)"].toDouble(),
                "GPU 训练失败");
        require(std::abs(device.stats["训练 PSNR (dB)"].toDouble() -
                         cpu.stats["训练 PSNR (dB)"].toDouble()) < .03,
                "训练 PSNR 差异过大");
        double diff = rmse(render(cpu, f, 6, bg), render(device, f, 6, bg));
        qInfo() << "trained view RMSE" << diff;
        require(diff < .003, "训练视图差异过大");
        {
            Scene stripCpu = model, stripGpu = model;
            stripCpu.stats["高斯合并重复采样"] = 0;
            stripGpu.stats = stripCpu.stats;
            Job edgeTest = j;
            edgeTest.cfg["steps"] = 18;
            edgeTest.cfg["backend"] = 1;
            optimize(stripCpu, edgeTest);
            edgeTest.cfg["backend"] = gpu;
            optimize(stripGpu, edgeTest);
            double delta = rmse(render(stripCpu, f, 6, bg), render(stripGpu, f, 6, bg));
            qInfo() << "edge weighted view RMSE" << delta;
            require(delta < .003, "航带边缘损失在 CPU 与 CUDA 间不一致");
        }
        j.cfg["adaptive"] = true;
        auto refined = model;
        optimize(refined, j);
        require(refined.points.size() > model.points.size(), "高斯细分未触发");
        std::atomic_bool cancel{false};
        j.stop = &cancel;
        j.notify = [&](int, QString msg) {
            if (msg.contains("高斯优化 36 /"))
                cancel = true;
        };
        bool stopped = false;
        auto interrupted = model;
        try {
            optimize(interrupted, j);
        } catch (const std::exception &e) {
            stopped = QString::fromUtf8(e.what()) == "已停止";
        }
        require(stopped, "未在第 36 步停止");
        j.stop = nullptr;
        j.notify = {};
        auto resumed = model;
        optimize(resumed, j);
        require(resumed.stats["续算起始步"].toInt() == 36 &&
                    resumed.points.size() == refined.points.size() &&
                    rmse(render(resumed, f, 6, bg), render(refined, f, 6, bg)) < .003,
                "GPU 断点续算失败");
        comparePartitions(hw.cards.front().id, hw.cards.back().id);
        qInfo() << "CUDA parity, training and resume passed";
        return 0;
    } catch (std::exception &ex) {
        qCritical() << ex.what();
        return 1;
    }
}
