#include "accuracy.h"
#include "quality.h"
#include <numeric>
#include <QPainter>
#include <QPdfWriter>
#include <QSaveFile>
#include <QPageSize>
#include <QFontMetricsF>
#include <algorithm>
#include <cmath>

namespace mg {
namespace {
const QColor ink("#232323"), muted("#63666b"), accent("#3277df"), amber("#965000"), blue("#538ef6"),
    tint("#e5f4f1"), light("#fafafa"), line("#e9eaec"), warm("#fff2d8");
const QString none = "—";
QString number(QJsonValue value, int places = 4) {
    if (!value.isDouble())
        return none;
    double n = value.toDouble();
    if (std::abs(n) < .5 * std::pow(10., -places))
        n = 0;
    return QString::number(n, 'f', places);
}
QString valueText(const QJsonValue &v) {
    if (v.isDouble())
        return QString::number(v.toDouble(), 'g', 9);
    if (v.isBool())
        return v.toBool() ? "是" : "否";
    if (v.isArray()) {
        QStringList list;
        for (auto item : v.toArray())
            list << valueText(item);
        return list.isEmpty() ? QString("无") : list.join("、");
    }
    if (v.isObject()) {
        auto obj = v.toObject();
        QStringList list;
        for (auto it = obj.constBegin(); it != obj.constEnd(); ++it)
            list << it.key() + "  " + valueText(it.value());
        return list.join("   /   ");
    }
    return v.toString().isEmpty() ? none : v.toString();
}
QString metric(const Json &s, QString key, int places = 4) {
    return number(s.value(key), places);
}
QString axis(const Json &s, QString key, int i, int places = 4) {
    return number(s.value(key).toArray().at(i), places);
}
QString pointType(const Json &p) {
    return p["check"].toBool() ? "检查点" : "控制点";
}
QString cameraName(const Json &p) {
    return p["name"].toString();
}
QString cameraState(const Json &p) {
    if (!p["located"].toBool())
        return "未定位";
    if (p["rejected"].toBool())
        return "已排除";
    return p.contains("delta") ? "参与统计" : "无残差";
}

class Report {
    QPdfWriter *writer;
    QList<QPicture> *screen;
    QPainter canvas;
    const Json &stats, &data;
    const AccuracyLimits limits;
    const Json control, check, pos, tie;
    const Array points, photos;
    int pageNo = 0;
    static constexpr int left = 47, width = 700;
    void box(double x, double y, double w, double h, QColor c) {
        canvas.fillRect(QRectF(x, y, w, h), c);
    }
    void text(double x, double y, double w, double h, QString str, double size = 14, QColor color = ink,
              bool bold = false, int align = Qt::AlignLeft) {
        QFont font;
        font.setFamilies({"DejaVu Sans", "Arial", "Noto Sans CJK SC", "Microsoft YaHei", "PingFang SC"});
        font.setWeight(bold ? QFont::DemiBold : QFont::Normal);
        int px = qRound(size);
        str = str.simplified();
        font.setPixelSize(px);
        while (px > 10 && QFontMetricsF(font).horizontalAdvance(str) > w)
            font.setPixelSize(--px);
        auto shortened = QFontMetricsF(font).elidedText(str, Qt::ElideMiddle, w);
        canvas.setFont(font);
        canvas.setPen(color);
        canvas.drawText(QRectF(x, y, w, h), align | Qt::AlignVCenter | Qt::TextSingleLine, shortened);
    }
    void dash(QPointF a, QPointF b, QColor color = line, double weight = 1) {
        canvas.setPen(QPen(color, weight));
        canvas.drawLine(a, b);
    }
    void page(QString title, QString subtitle) {
        if (screen) {
            if (canvas.isActive())
                canvas.end();
            screen->append(QPicture{});
            screen->last().setBoundingRect(QRect(0, 0, 794, 1123));
            require(canvas.begin(&screen->last()), "报告预览失败");
        } else if (pageNo)
            require(writer->newPage(), "无法添加报告页");
        ++pageNo;
        canvas.setWindow(0, 0, 794, 1123);
        canvas.setRenderHint(QPainter::Antialiasing);
        canvas.setRenderHint(QPainter::SmoothPixmapTransform);
        box(0, 0, 794, 1123, base);
        box(0, 0, 794, title == "总览" ? 237 : 155, head);
        text(left, 20, 345, 25, "MAPPING GS    /    重建质量报告", 13, Qt::white, true);
        text(389, 20, 358, 25, stats["任务标识"].toString(), 12, QColor("#c6c6c6"), false,
             Qt::AlignRight);
        box(left, 65, 4, 26, blue);
        text(left + 15, 54, width - 15, 47, title, 26, Qt::white, true);
        text(left, 102, width, 33, subtitle, 14, QColor("#e3e3e3"));
        dash({left, 1054}, {747, 1054});
        text(left, 1063, 520, 27, stats["项目"].toString() + "    /    " + stats["完成时间"].toString(),
             12, muted);
        text(570, 1063, 177, 27, QString("精度报告    /    %1").arg(pageNo, 2, 10, QChar('0')), 12,
             accent, true, Qt::AlignRight);
    }
    void section(int y, QString title, QString note = {}) {
        box(left, y + 7, 4, 16, accent);
        text(left + 12, y, 310, 30, title, 17, ink, true);
        text(377, y, 370, 30, note, 12, muted, false, Qt::AlignRight);
    }
    void row(int y, int h, const QList<int> &sizes, const QStringList &values, int index,
             int leading = 1, QColor emphasis = ink) {
        bool header = index < 0;
        box(left, y, width, h, header ? QColor("#efefef") : index % 2 == 0 ? Qt::white : light);
        int x = left;
        for (int i = 0; i < sizes.size(); ++i) {
            text(x + 6, y, sizes[i] - 12, h, values.value(i), header ? 12 : 13,
                 header        ? muted
                 : i < leading ? emphasis
                               : ink,
                 !header, i < leading ? Qt::AlignLeft : Qt::AlignRight);
            x += sizes[i];
        }
        dash({left, double(y + h)}, {747, double(y + h)}, line, .5);
    }
    void note(int y, QString a, QString b, bool warning = false) {
        box(left, y, width, 68, warning ? warm : tint);
        box(left, y, 4, 68, warning ? amber : accent);
        text(63, y + 6, 670, 27, a, 15, warning ? amber : accent, true);
        text(63, y + 33, 670, 26, b, 13, ink);
    }
    void tile(int x, int y, QString heading, QString value, QString unit) {
        box(x, y, 166, 88, light);
        text(x + 12, y + 8, 142, 25, heading, 13, muted);
        text(x + 12, y + 35, 103, 40, value, 23, ink, true);
        if (value != none)
            text(x + 118, y + 42, 36, 30, unit, 13, muted, false, Qt::AlignRight);
    }
    const Json products = data["products"].toObject(), flight = data["flight"].toObject(),
               context = data["context"].toObject(), sys = context["system"].toObject(),
               timing = context["stages"].toObject();
    const Array maps = products["maps"].toArray();
    using Pairs = QList<QPair<QString, QString>>;
    const QColor base{"#f8f8f8"}, green{"#5fc384"}, head{"#242424"};
    static QString qty(QJsonValue v, QString suffix = {}, int digits = 0) {
        return v.isDouble() ? number(v, digits) + suffix : none;
    }
    static QString duration(QJsonValue value) {
        if (!value.isDouble())
            return none;
        auto v = value.toDouble();
        if (v < 60)
            return qty(v, " s", v < 1 ? 2 : 1);
        int t = qRound(v);
        return (t >= 3600 ? QString::number(t / 3600) + " h " : "") + QString::number(t / 60 % 60) +
               " min " + QString::number(t % 60) + " s";
    }
    QString boolean(const QString &key, bool def = false) const {
        if (products.empty())
            return none;
        return products[key].toBool(def) ? "是" : "否";
    }
    void card(int x, int y, int w, int h, QString title = {}) {
        canvas.setPen(QPen(QColor("#eeeeee"), .8));
        canvas.setBrush(Qt::white);
        canvas.drawRoundedRect(QRectF(x, y, w, h), 6, 6);
        if (title.isEmpty())
            return;
        canvas.setBrush(Qt::NoBrush);
        canvas.setPen(QPen(ink, 1.2));
        if (title.contains("耗时") || title.contains("消耗时间")) {
            canvas.drawEllipse(QPointF(x + 21, y + 21), 6, 6);
            dash({x + 21., y + 17.}, {x + 21., y + 21.}, ink);
            dash({x + 21., y + 21.}, {x + 24., y + 23.}, ink);
        } else {
            canvas.drawRoundedRect(QRectF(x + 15, y + 15, 12, 11), 1, 1);
            dash({x + 15., y + 18.}, {x + 27., y + 18.}, ink);
            dash({x + 19., y + 18.}, {x + 19., y + 26.}, ink);
        }
        text(x + 34, y + 5, w - 44, 31, title, 14, ink, true);
    }
    void table(int x, int y, int w, QString title, const Pairs &items, int rh = 33, int labelW = 145) {
        card(x, y, w, 50 + rh * items.size(), title);
        int i = 0;
        for (auto &v : items) {
            int top = y + 40 + i * rh;
            if (!(i++ % 2))
                box(x + 12, top, w - 24, rh, QColor("#f9f9f9"));
            text(x + 19, top, labelW - 23, rh, v.first, 12, muted);
            text(x + labelW, top, w - labelW - 18, rh, v.second.isEmpty() ? none : v.second, 12, ink,
                 true);
        }
    }
    void ring(int x, int y, QString title, QString centre, const QList<double> &parts,
              const QList<QColor> &colors, const Pairs &legend) {
        card(x, y, 344, 184, title);
        QRectF rect(x + 22, y + 54, 104, 104);
        canvas.setBrush(Qt::NoBrush);
        canvas.setPen(QPen(QColor("#e8eaed"), 11));
        canvas.drawEllipse(rect);
        double total = std::accumulate(parts.begin(), parts.end(), 0.);
        int start = 90 * 16;
        if (total > 0)
            for (int i = 0; i < parts.size(); i++) {
                int angle = qRound(5760 * parts[i] / total);
                canvas.setPen(QPen(colors.value(i, blue), 11, Qt::SolidLine, Qt::FlatCap));
                if (angle)
                    canvas.drawArc(rect, start, -angle);
                start -= angle;
            }
        text(x + 30, y + 82, 88, 48, centre, 18, ink, true, Qt::AlignHCenter);
        int i = 0;
        for (auto &v : legend) {
            int top = y + 46 + i * 31;
            if (colors.size() > 2 && i < colors.size()) {
                canvas.setPen(Qt::NoPen);
                canvas.setBrush(colors.value(i));
                canvas.drawEllipse(QPointF(x + 150, top + 14), 3.5, 3.5);
            }
            text(x + 160, top, 84, 28, v.first, 11, muted);
            text(x + 245, top, 84, 28, v.second, 12, ink, true, Qt::AlignRight);
            i++;
        }
    }
    double mapSeconds() const {
        double t = 0;
        for (auto m : maps)
            t += m.toObject()["表面插值 (s)"].toDouble() + m.toObject()["正射与栅格输出 (s)"].toDouble();
        return t;
    }
    bool hasModel() const {
        for (auto item : products["outputs"].toArray()) {
            QString f = item.toObject()["file"].toString();
            if (f.startsWith("surface") || f.startsWith("cloud") || f.endsWith(".mgs") ||
                f.endsWith("tileset.json"))
                return true;
        }
        return false;
    }
    void overview() {
        page("总览", stats["项目"].toString() + "   /   " + stats["坐标系"].toString());
        auto total = stats["输入照片"].toInt(photos.size()), n = stats["已定位相机"].toInt();
        bool constrained = products["gps"].toBool(true) &&
                           (data["positioned"].toInt(stats["POS 数量"].toInt()) || pos["n"].toInt()) &&
                           (!control["n"].toInt() || stats["像控联合 POS 数量"].toInt() > 0);
        ring(47, 169, "已校准影像占比", total ? qty(100. * n / total, "%", 2) : none,
             {double(n), double(std::max(0, total - n))}, {blue, QColor("#e5edfc")},
             {{"影像数量", QString::number(total)},
              {"带位姿影像", data["positioned"].isDouble() ? metric(data, "positioned", 0)
                                                           : metric(stats, "POS 数量", 0)},
              {"已校准影像", QString::number(n)},
              {"影像 POS 约束", constrained ? "是" : "否"}});
        double all = stats["耗时 (s)"].toDouble(), at = timing["at"].toDouble();
        double tm = mapSeconds(), other = std::max(0., all - tm - at);
        if (!hasModel() && !maps.empty()) {
            tm += other;
            other = 0;
        }
        if (!hasModel() && maps.empty() && at > 0) {
            at += other;
            other = 0;
        }
        bool timed = timing["at"].isDouble();
        ring(403, 169, "总消耗时间", duration(stats["耗时 (s)"]),
             timed ? QList<double>{at, tm, other} : QList<double>{},
             {QColor("#ccf0da"), QColor("#91dfb5"), green},
             {{"空三", timed ? duration(at) : none},
              {"二维重建", timed && tm > 0 ? duration(tm) : none},
              {"三维重建", timed && other > 0 ? duration(other) : none},
              {"总计", duration(stats["耗时 (s)"])}});
        section(371, "任务参数", stats["完成时间"].toString());
        QStringList channels, gpus;
        for (auto v : photos) {
            auto desc = v.toObject()["color"].toString();
            if (!desc.isEmpty() && !channels.contains(desc))
                channels << desc;
        }
        for (auto v : sys["gpu"].toArray())
            gpus << v.toString();
        table(47, 413, 344, "飞行参数",
              {{"平均飞行高度", qty(flight["height"], " m", 2)},
               {"地面分辨率", qty(flight["gsd"], " cm/px", 3)},
               {"空三覆盖面积", qty(flight["area"], " km²", 5)},
               {"颜色", channels.join(" / ")},
               {"可估算足迹的影像", metric(flight, "footprints", 0) + " / " + QString::number(n)}},
              34, 138);
        table(403, 413, 344, "系统参数",
              {{"CPU", sys["cpu"].toString()},
               {"GPU 数量", sys["gpu"].isArray() ? QString::number(gpus.size()) : none},
               {"GPU", gpus.join("、")},
               {"内存", qty(sys["ram"], " MiB")},
               {"系统", sys["os"].toString()}},
              34, 82);
        section(655, "空三重建质量报告");
        table(47, 697, 344, "重建精度",
              {{"连通区域数量", metric(tie, "components", 0)},
               {"最大连通区域影像数量", metric(tie, "largest", 0)},
               {"连接点投影数量", metric(tie, "n", 0)},
               {"连接点", metric(stats, "空三稀疏点", 0)},
               {"重投影误差 RMS", qty(stats["重投影 RMS (px)"], " px", 4)},
               {"地理配准 RMS（POS）", qty(pos["xyz"], " m", 4)}},
              31, 174);
        table(403, 697, 344, "重建参数",
              {{"计算方式", stats.contains("共享空三批次") ? "共享空三" : "单机计算"},
               {"特征点密度", products["fine"].toBool() ? "高" : "低"},
               {"被摄地物距离", qty(flight["distance"], " m", 2)},
               {"XML 生成", boolean("xml")},
               {"特征算法", stats["特征算法"].toString()},
               {"软件版本", stats["软件版本"].toString()}},
              31, 138);
        text(left, 942, width, 24,
             "航高和物距取各机位可见连接点高差及斜距中位数的平均值。GSD 按原片尺寸和航高估算。", 12,
             muted);
        text(left, 966, width, 24,
             "空三面积按可闭合的影像投影足迹并集估算。共用的稠密处理时间只计入一次，三维含点云和写出。",
             12, muted);
        text(left, 999, width, 30, assessment(data, limits), 14, ink, true);
    }
    void groundStats() {
        page("像控点信息概览", "空三重建质量报告  /  " + data["frame"].toString());
        for (int group = 0; group < 2; group++) {
            const Json &s = group ? check : control;
            int y = 175 + group * 157;
            section(y, group ? "检查点误差" : "控制点误差",
                    QString("有效点数  %1").arg(metric(s, "n", 0)));
            QList<int> widths{82, 118, 100, 100, 100, 100, 100};
            row(y + 36, 30, widths,
                {"统计", "3D 误差 (m)", "水平 (m)", "垂直 (m)", "dx (m)", "dy (m)", "dz (m)"}, -1);
            row(y + 66, 31, widths,
                {"均方根", metric(s, "xyz"), metric(s, "h"), metric(s, "z"), metric(s, "x"),
                 metric(s, "y"), metric(s, "z")},
                0);
            row(y + 97, 31, widths,
                {"中位数", axis(s, "median", 5), axis(s, "median", 3), axis(s, "median", 4),
                 axis(s, "median", 0), axis(s, "median", 1), axis(s, "median", 2)},
                1);
        }
        section(494, "RTK 状态", "按影像记录统计，PPK 另列");
        const auto codes = data["codes"].toObject();
        int count = photos.size() - data["unknown"].toInt(), leftover = count;
        int i = 0;
        QList<int> widths{200, 240, 130, 130};
        row(532, 30, widths, {"状态", "原始标志", "影像数量", "占比"}, -1, 2);
        QStringList other;
        for (auto it = codes.constBegin(); it != codes.constEnd(); ++it)
            if (!QStringList{"50", "34", "16"}.contains(it.key()))
                other << it.key();
        for (QString label : {"固定解", "浮点解", "单点解", "其他", "未记录"}) {
            QString flag = QStringList{"50", "34", "16", other.join(" / "), none}.at(i);
            int n = i < 3 ? codes[flag].toInt() : i == 3 ? leftover : data["unknown"].toInt();
            leftover -= n;
            row(562 + 32 * i, 32, widths,
                {label, flag.isEmpty() ? none : flag, QString::number(n),
                 photos.size() ? qty(100. * n / photos.size(), "%", 2) : none},
                i, 2);
            ++i;
        }
        text(left, 731, width, 26,
             "优先读取照片 RTK 状态，再按文件名匹配 "
             "MRK。未识别代码归入其他，不用照片坐标或先验标准差推断固定解。",
             12, muted);
        table(47, 776, 344, "定位信息",
              {{"POS 来源", stats["POS 来源"].toString()},
               {"定位文件", stats["定位文件"].toString()},
               {"MRK 匹配照片", metric(stats, "MRK 匹配照片", 0)},
               {"参与统计的 POS", metric(pos, "n", 0)}},
              35);
        table(403, 776, 344, "PPK 曝光",
              {{"固定解", metric(stats, "PPK 固定曝光", 0)},
               {"浮点解", metric(stats, "PPK 浮点曝光", 0)},
               {"未覆盖", metric(stats, "PPK 未覆盖曝光", 0)},
               {"排除的定位先验", metric(data, "excluded", 0)}},
              35);
        text(left, 989, width, 41, assessment(data, limits), 14, ink, true);
    }
    void sensorPages() {
        const QStringList names{"F", "Cx", "Cy", "K1", "K2", "K3", "P1", "P2"};
        for (auto sensor : data["sensors"].toArray()) {
            const auto g = sensor.toObject(), field = g["field"].toObject();
            auto model = g["name"].toString();
            auto dims = metric(g, "w", 0) + " × " + metric(g, "h", 0);
            auto work = metric(g, "workW", 0) + " × " + metric(g, "workH", 0);
            page("相机校准信息",
                 model + "   /   " + g["lens"].toString() + "   /   " + metric(g, "count", 0) + " 张");
            card(left, 172, width, 434, "相机残差图");
            int nx = field["cols"].toInt(), ny = field["rows"].toInt();
            auto bins = field["bins"].toArray();
            if (!bins.isEmpty() && nx > 0 && ny > 0) {
                double ratio = std::min(605. / g["workW"].toDouble(), 330. / g["workH"].toDouble());
                double w = ratio * g["workW"].toDouble(), h = ratio * g["workH"].toDouble();
                double x = 397 - w / 2, y = 383 - h / 2;
                canvas.setPen(QPen(ink, 1.3));
                canvas.setBrush(Qt::NoBrush);
                canvas.drawRect(QRectF(x - 4, y - 4, w + 8, h + 8));
                canvas.drawRect(QRectF(x, y, w, h));
                double sum = 0;
                for (auto b : bins)
                    sum += std::hypot(b.toArray().at(2).toDouble(), b.toArray().at(3).toDouble());
                double scale = std::min(w / nx, h / ny) * .32 / std::max(.0001, sum / bins.size());
                for (auto b : bins) {
                    auto a = b.toArray();
                    int cell = a.at(0).toInt();
                    QPointF o(x + (cell % nx + .5) * w / nx, y + (cell / nx + .5) * h / ny);
                    QPointF v(a.at(2).toDouble(), a.at(3).toDouble());
                    double len = std::hypot(v.x(), v.y());
                    double z = std::min(1., len * scale / (w / nx));
                    QColor col = QColor::fromRgbF(.12 + .74 * z, .65 - .61 * z, .86);
                    dash(o, o + v * std::min(scale, 1.6 * w / nx / std::max(1e-14, len)), col, 1.05);
                }
                text(65, 557, 664, 37,
                     QString("%1 × %2 格   /   %3 条观测   /   蓝至紫表示均值向量增大，均长 %4 "
                             "px，长度上限 1.6 格")
                         .arg(nx)
                         .arg(ny)
                         .arg(metric(field, "n", 0), number(sum / bins.size(), 4)),
                     12, muted, false, Qt::AlignCenter);
            } else
                text(65, 335, 664, 50, "未保存完整的同名点观测，无法复算相机残差图。", 14, muted, false,
                     Qt::AlignCenter);
            table(47, 625, 700, "相机信息",
                  {{"相机型号", model},
                   {"相机序列号", g["serial"].toString()},
                   {"镜头型号", g["lens"].toString()},
                   {"镜头序列号", g["lensSerial"].toString()},
                   {"相机类型", "标准（针孔）"},
                   {"固定相机参数", products["refineFocal"].toBool(true) ? "仅允许优化焦距" : "固定"},
                   {"照片分辨率", g["raw"].toBool() ? dims : none},
                   {"空三解算分辨率", work},
                   {"预标定", g["precalibrated"].toBool() ? "是" : "否"},
                   {"已校准照片数量", metric(g, "count", 0)}},
                  35, 222);
            page("相机参数（分块 0）",
                 model + "   /   " + dims + "   /   " + (g["raw"].toBool() ? "原片像素" : "解算像素"));
            section(177, "内参数据", "F、Cx、Cy 单位为 px");
            QStringList heading{"参数"}, initial{"初始"}, finals{"优化"}, delta{"差值"};
            heading.append(names);
            auto original = g["initial"].toArray(), optimized = g["final"].toArray();
            for (int j = 0; j < 8; j++) {
                int dec = j < 3 ? 3 : 8;
                initial << number(original.at(j), dec);
                finals << number(optimized.at(j), dec);
                delta << (original.at(j).isDouble()
                              ? number(optimized.at(j).toDouble() - original.at(j).toDouble(), dec)
                              : none);
            }
            QList<int> widths{60, 80, 80, 80, 80, 80, 80, 80, 80};
            row(216, 36, widths, heading, -1);
            row(252, 40, widths, initial, 0);
            row(292, 40, widths, finals, 1);
            row(332, 40, widths, delta, 2);
            section(407, "协方差矩阵", "条件标准误差与内参相关系数");
            QStringList cols{"参数", "误差"};
            cols.append(names);
            widths = {58, 90, 69, 69, 69, 69, 69, 69, 69, 69};
            row(448, 35, widths, cols, -1);
            auto corr = field["correlation"].toArray();
            for (int j = 0; j < 8; j++) {
                auto sigma = field["sigma"].toArray().at(j);
                QStringList cols{names[j],
                                 sigma.isDouble() ? QString::number(sigma.toDouble(), 'g', 5) : none};
                for (int k = 0; k < 8; k++)
                    cols << number(corr.at(j).toArray().at(k), 3);
                row(483 + j * 43, 43, widths, cols, j);
            }
            text(left, 858, width, 28,
                 "差值为优化值减初始值。主点以左上角像素中心为原点。未提供的畸变系数按投影模型的零值显示"
                 "。",
                 13, muted);
            text(left, 897, width, 28,
                 "固定外方位与连接点坐标，以校正像面观测线性化八参数相机模型。误差列为条件标准差，其余列"
                 "为相关系数。",
                 13, muted);
            text(left, 935, width, 28,
                 "此矩阵用于检查参数耦合，未包含外方位和物点的不确定性，不能用作联合平差的后验精度。",
                 13, muted);
            if (corr.empty())
                text(left, 981, width, 28, "缺少足够的有效观测或矩阵秩不足，无法估算。", 13, amber);
        }
    }
    void picture(int x, int y, int w, int h, QJsonValue value) {
        auto img = QImage::fromData(QByteArray::fromBase64(value.toString().toLatin1()));
        if (img.isNull()) {
            text(x, y, w, h, "无可用图像", 14, muted, false, Qt::AlignCenter);
            return;
        }
        QSize size = img.size().scaled(w, h, Qt::KeepAspectRatio);
        canvas.drawImage(
            QRect(x + (w - size.width()) / 2, y + (h - size.height()) / 2, size.width(), size.height()),
            img);
    }
    void legend(int x, int y, int height, bool relief, double lo = 1, double hi = 10) {
        QImage bar(1, 255, QImage::Format_Grayscale8);
        for (int i = 0; i < 255; i++)
            bar.scanLine(i)[0] = uchar(relief ? 255 - i : 10 - qRound(9. * i / 254));
        canvas.drawImage(QRect(x, y, 16, height), paletteImage(bar, relief));
        int steps = relief ? 6 : 9;
        for (int i = 0; i <= steps; i++)
            text(x + 21, y - 12 + (height * i) / steps, 60, 24,
                 relief ? number(hi - (hi - lo) * i / steps, 1)
                 : i    ? QString::number(10 - i)
                        : "≥10",
                 12, muted);
    }
    void mapPages(const Json &m) {
        auto sub = m["gs"].toBool() ? "高斯正射" : "二维正射";
        page("二维重建质量报告", QString(sub) + "   /   " + m["坐标系"].toString() + "   /   " +
                                     m["size"].toString() + " px");
        auto grid = m["表面插值 (s)"], render = m["正射与栅格输出 (s)"];
        double dense = hasModel() || m["gs"].toBool() ? 0 : timing["dense"].toDouble();
        ring(47, 170, "二维重建消耗时间",
             grid.isDouble() ? duration(grid.toDouble() + render.toDouble() + dense) : none,
             {dense, grid.toDouble(), render.toDouble()}, {QColor("#cfefdc"), QColor("#90deb7"), green},
             {{"稠密化", dense                                    ? duration(dense)
                         : hasModel() && timing.contains("dense") ? "计入三维"
                                                                  : none},
              {"表面插值", duration(grid)},
              {"正射及输出", duration(render)},
              {"去畸变及匀色", "未单独计时"}});
        table(403, 170, 344, "重建参数",
              {{"重建场景", m["场景"].toString()},
               {"使用集群", "否"},
               {"光照均衡", "未单独执行"},
               {"薄雾优化", "未单独执行"},
               {"分辨率", QStringList{"自动", "高", "中", "低", "自定义"}.value(
                              products["resolution"].toInt(), none)}},
              27);
        section(376, "影像信息", m["DOM 着色"].toString());
        card(47, 419, 700, 492, "正射影像预览");
        picture(66, 461, 662, 426, m["ortho"]);
        auto area = m["有效投影面积 (m²)"];
        row(927, 34, {168, 186, 160, 186},
            {"地面采样距离", "有效投影面积", "有效覆盖率", "内部补洞像元"}, -1, 4);
        row(961, 39, {168, 186, 160, 186},
            {qty(m["gsd"], " m/px", 5), area.isDouble() ? qty(area.toDouble() / 1e6, " km²", 6) : none,
             qty(m["DSM 有效覆盖 (%)"], "%", 2), metric(m, "内部补洞像元", 0)},
            0, 4);
        text(left, 1010, width, 25,
             "影像去畸变随空三处理，未单独计时。有效面积取自成果对应的有效表面像元。", 12, muted);
        page("影像信息", QString(sub) + "   /   " + m["size"].toString() + " px  /  有效像元 " +
                             metric(m, "DSM 有效像元", 0) + "  /  无效像元 " +
                             metric(m, "范围内无效像元", 0));
        card(left, 170, width, 411, "场景重叠概览");
        if (m.contains("peak"))
            text(420, 175, 301, 30, "最高重叠数  " + metric(m, "peak", 0) + " 张", 12, muted, false,
                 Qt::AlignRight);
        picture(65, 213, 566, 344, m["overlap"]);
        if (m.contains("overlap"))
            legend(648, 230, 290, false);
        text(625, 526, 117, 33, "影像数量", 12, muted, false, Qt::AlignCenter);
        card(left, 596, width, 411, "数字表面模型预览");
        if (m.contains("平均高程 (m)"))
            text(280, 601, 441, 30,
                 "平均高程  " + qty(m["平均高程 (m)"], " m", 3) + "    /    高程标准差  " +
                     qty(m["高程标准差 (m)"], " m", 3),
                 12, muted, false, Qt::AlignRight);
        picture(65, 640, 566, 344, m["surface"]);
        if (m["min"].isDouble())
            legend(648, 656, 290, true, m["min"].toDouble(), m["max"].toDouble());
        text(625, 953, 117, 30, "高程 (" + stats["长度单位"].toString("u") + ")", 12, muted, false,
             Qt::AlignCenter);
        text(left, 1015, width, 28,
             "按采样 DSM 像元投影到已定位影像计算重叠数，不考虑地物遮挡。白色区域为无数据或无有效投影。",
             12, muted);
    }
    void laserPages() {
        auto cloud = context["laser"].toObject();
        page("点云重建质量报告", stats["项目"].toString() + "   /   " + stats["坐标系"].toString());
        table(47, 167, 344, "数据采集与处理",
              {{"POS 采集时间", duration(cloud["posSeconds"])},
               {"点云时间跨度合计", duration(cloud["cloudSeconds"])},
               {"软件处理消耗时间", duration(stats["耗时 (s)"])},
               {"读取与合并", duration(timing["load"])},
               {"航带及控制点处理", duration(timing["fit"])},
               {"点云处理与分类", duration(timing["filter"])},
               {"点云写出", duration(timing["write"])},
               {"地表及高程成果", duration(timing["products"])}},
              32);
        table(
            403, 167, 344, "重建参数",
            {{"使用场景", stats["点云处理场景"].toString()},
             {"点云采样", products["spacing"].toDouble() > 0 ? qty(products["spacing"], " m", 3)
                                                             : qty(products["density"].toInt(100), "%")},
             {"航带精度优化", boolean("stripFit")},
             {"局部平面平滑", qty(stats["局部平面平滑 (%)"].toDouble(), "%", 1)},
             {"精度控制与检查", points.empty()                  ? "未导入"
                                : products["laserFit"].toBool() ? "配准并检查"
                                                                : "仅检查"},
             {"地面点分类", stats.contains("地面点数") ? "是" : "否"},
             {"分类网格边长", qty(stats["分类网格边长"], " m", 3)},
             {"地面高差阈值", stats.contains("地面点数")
                                  ? qty(products["groundTolerance"].toDouble(.3), " m", 3)
                                  : none}},
            32);
        section(490, "任务参数");
        table(47, 539, 344, "航线与成果",
              {{"平均飞行速度", qty(cloud["speed"], " m/s", 2)},
               {"平均轨迹高度", qty(cloud["altitude"], " m", 2)},
               {"点云来源航带数", metric(stats, "点云来源航带数", 0)},
               {"输入点数", metric(cloud, "input", 0)},
               {"成果点数", metric(stats, "成果点数", 0)},
               {"输入文件数", metric(stats, "输入点云文件", 0)},
               {"点云分块数量", metric(stats, "点云分块数", 0)},
               {"地面点数", metric(stats, "地面点数", 0)},
               {"DEM 像元", stats["DEM 像素"].toString(none)}},
              34);
        QStringList names;
        for (auto v : sys["gpu"].toArray())
            names.append(v.toString());
        table(403, 539, 344, "系统参数",
              {{"CPU", sys["cpu"].toString()},
               {"可用 GPU", names.join(" / ")},
               {"内存", qty(sys["ram"], " MiB")},
               {"输出坐标系", stats["坐标系"].toString()},
               {"系统", sys["os"].toString()}},
              34, 86);
        text(408, 788, 334, 30, "警告信息", 14, ink, true);
        text(408, 824, 334, 25, "未提供传感器采集记录时，无法还原负载参数、", 12, muted);
        text(408, 852, 334, 25, "扫描模式、标定过程、反射率和原始 POS 固定率。", 12, muted);
        text(left, 928, width, 33,
             "点云时间按来源编号分别计算首末有效点时间差。轨迹高度使用导入值，未扣除地形。", 12, muted);
        text(left, 978, width, 32, assessment(data, limits), 14, ink, true);
        for (int g = 0; g < 2; g++) {
            Array rows;
            double high = 0, low = 0, abs = 0, mean = 0, sum = 0, z = 0;
            for (auto item : points) {
                auto r = item.toObject();
                if (r["check"].toBool() != bool(g) || !r.contains("estimated"))
                    continue;
                double diff = vec(r["delta"])[2];
                if (rows.empty())
                    high = low = diff;
                high = std::max(high, diff);
                low = std::min(low, diff);
                mean += diff;
                abs += std::abs(diff);
                sum += diff * diff;
                z += vec(r["reference"])[2];
                rows.append(r);
            }
            int n = rows.size();
            if (!n)
                continue;
            mean /= n;
            for (int i = 0; i < n; i += 18) {
                page(g ? "点云检查点误差" : "点云控制点误差",
                     QString("高程差 = 重建高度 − 参考高度（m） / %1–%2，共 %3 点")
                         .arg(i + 1)
                         .arg(std::min(n, i + 18))
                         .arg(n));
                table(47, 170, 344, "高度差",
                      {{"点数", QString::number(n)},
                       {"平均参考高程", number(z / n)},
                       {"最小高度差", number(low)},
                       {"最大高度差", number(high)}});
                table(403, 170, 344, "统计",
                      {{"平均高度差", number(mean)},
                       {"平均绝对高度差", number(abs / n)},
                       {"均方根误差", number(std::sqrt(sum / n))},
                       {"总体标准差", number(std::sqrt(std::max(0., sum / n - mean * mean)))}});
                QList<int> w{76, 129, 129, 99, 95, 86, 86};
                row(385, 33, w, {"ID", "X / E", "Y / N", "参考高度", "重建高度", "高度差", "3D 误差"},
                    -1);
                for (int j = i; j < std::min(n, i + 18); ++j) {
                    auto r = rows.at(j).toObject();
                    row(418 + 32 * (j - i), 32, w,
                        {r["name"].toString(), axis(r, "reference", 0), axis(r, "reference", 1),
                         axis(r, "reference", 2), axis(r, "estimated", 2), axis(r, "delta", 2),
                         metric(r, "error")},
                        j - i);
                }
                text(left, 1006, width, 28,
                     "按导入点对检核。邻域高程统计单独列出，不参与本页的控制点或检查点统计。", 12,
                     muted);
            }
        }
        const auto samples = cloud["samples"].toArray();
        if (samples.empty())
            return;
        for (int i = 0; i < points.size(); i += 21) {
            int end = std::min(int(points.size()), i + 21);
            page("点云高程邻域统计", QString("已配准点云  /  取样半径 %1 m  /  第 %2–%3 点")
                                         .arg(metric(samples.at(0).toObject(), "radius", 2))
                                         .arg(i + 1)
                                         .arg(end));
            section(178, "高度差与高程离散程度", "单位 m");
            const QList<int> w{108, 80, 68, 113, 106, 110, 115};
            row(223, 34, w,
                {"ID", "点类型", "样本数", "最大绝对差", "平均差", "高程标准差", "高度差 RMSE"}, -1, 2);
            for (int j = i; j < end; j++) {
                auto pt = points.at(j).toObject(), a = pt["sample"].toObject();
                row(257 + (j - i) * 32, 32, w,
                    {pt["name"].toString(), pointType(pt), metric(a, "n", 0), metric(a, "maxAbs"),
                     metric(a, "mean"), metric(a, "std"), metric(a, "rms")},
                    j - i, 2);
            }
            note(957, "取参考点水平圆域内的全部回波，高度差为点云高程减参考高程。",
                 "在采样、裁剪和输出坐标转换前统计。多层地物可能影响结果，少于两个样本时不显示标准差。");
        }
    }
    void modelPage() {
        const auto mesh = products["meshInfo"].toObject();
        Array out = products["outputs"].toArray();
        page(data["laser"].toBool() ? "点云成果列表" : "三维重建质量报告",
             stats["项目"].toString() + "  /  " + stats["坐标系"].toString());
        bool lidar = data["laser"].toBool();
        if (lidar) {
            table(47, 168, 344, "输出参数",
                  {{"点云块数", metric(stats, "点云分块数", 0)},
                   {"分块边长", qty(stats["点云分块边长 (m)"], " m", 2)},
                   {"地面点", metric(stats, "地面点数", 0)},
                   {"输出坐标系", stats["坐标系"].toString()},
                   {"点云来源数", metric(stats, "输入点云文件", 0)},
                   {"采样及去噪移除", metric(stats, "采样及去噪移除", 0)}},
                  31);
            table(403, 168, 344, "点云处理耗时",
                  {{"采样", duration(stats["点云采样 (s)"])},
                   {"平滑与去噪", duration(stats["点云平滑与去噪 (s)"])},
                   {"地面点分类", duration(stats["地面点分类 (s)"])},
                   {"保存点云", duration(timing["write"])},
                   {"地表及栅格", duration(timing["products"])},
                   {"总耗时", duration(stats["耗时 (s)"])}},
                  31);
        } else {
            table(47, 168, 344, "分块概览",
                  {{"MVS 分块模式", timing.contains("dense") ? "影像对处理" : none},
                   {"MVS 分块边长", none},
                   {"MVS 分块数量", none},
                   {"MVS 分块使用内存", none},
                   {"网格分块边长",
                    products["meshBlocks"].toBool() ? qty(products["meshEdge"], " m", 1) : none},
                   {"网格顶点", metric(mesh, "vertices", 0)},
                   {"网格三角面", metric(mesh, "faces", 0)}},
                  27);
            table(403, 168, 344, "重建参数",
                  {{"重建场景", products["orbit"].toBool() ? "环绕" : "普通"},
                   {"网格分辨率", mesh.empty() ? none
                                               : QStringList{"高", "中", "低"}.value(
                                                     products["meshQuality"].toInt(), none)},
                   {"使用集群", "否"},
                   {"水面平整", products["water"].toArray().empty() ? "否" : "是"},
                   {"模型简化至", qty(mesh["actualPercent"], "%", 2)},
                   {"线程数", metric(products, "workers", 0)}},
                  31);
        }
        section(424, "成果列表", "仅列出实际写入的成果和入口文件");
        int rows = int((out.size() + 1) / 2);
        int rowHeight = rows > 12 ? 26 : 29;
        for (int i = 0; i < out.size(); ++i) {
            auto rec = out.at(i).toObject();
            int x = i < rows ? 47 : 403, y = 465 + (i % rows) * rowHeight;
            box(x, y, 344, rowHeight - 1, (i % rows) % 2 ? Qt::white : QColor("#f2f2f2"));
            text(x + 6, y, 244, 28, rec["file"].toString(), 12, ink);
            text(x + 250, y, 88, 28, qty(rec["bytes"].toDouble() / 1048576, " MiB", 2), 11, muted, false,
                 Qt::AlignRight);
        }
        if (rows <= 6 && products.contains("gsPreview")) {
            card(47, 650, 344, 158, "3D GS 渲染预览");
            picture(58, 686, 322, 115, products["gsPreview"]);
            table(403, 650, 344, "3D GS 训练",
                  {{"训练后端", stats["训练后端"].toString().section(" · ", 0, 0)},
                   {"训练迭代", metric(stats, "训练迭代", 0)},
                   {"训练长边上限", qty(stats["训练长边上限 (px)"], " px", 0)},
                   {"初始 PSNR", qty(stats["初始 PSNR (dB)"], " dB", 2)}},
                  27);
        }
        if (lidar && !products.contains("gsPreview")) {
            note(901, "成果坐标系和分块设置仅适用于本次导出。",
                 stats["航线报告说明"].toString(
                     "检查点高度差按检核坐标系计算。未记录原始传感器标定信息。"));
            return;
        }
        table(47, 822, 344, "计算耗时",
              {{"稠密化", duration(timing["dense"])},
               {"高斯训练", duration(timing["gs"])},
               {"地表及栅格", duration(timing["products"])}},
              38);
        table(403, 822, 344, "重建信息",
              {{"成果点数", metric(stats, "成果点数", 0)},
               {"高斯质量", stats["高斯质量"].toString(none)},
               {"训练 PSNR", qty(stats["训练 PSNR (dB)"], " dB", 2)}},
              38);
        if (!lidar && timing.contains("dense"))
            text(left, 1002, width, 31,
                 "本批次按实际处理方式列出参数。影像对加密未采用空间 MVS 分块，网格输出分块独立统计。",
                 12, muted);
    }
    void summary() {
        page("精度统计与检查", stats["项目"].toString() + "    /    " + stats["坐标系"].toString() +
                                   "    /    " + stats["主成果"].toString());
        bool limited = limits.horizontal > 0 || limits.vertical > 0;
        bool caution = !check["n"].toInt() || data["incompleteChecks"].toBool() ||
                       (limits.horizontal > 0 && check["h"].toDouble() > limits.horizontal) ||
                       (limits.vertical > 0 && check["z"].toDouble() > limits.vertical);
        bool synthetic = stats["来源"].toString().contains("合成");
        note(177, assessment(data, limits),
             synthetic ? "合成航片与模拟观测，仅用于流程验证，不可用于项目验收。"
             : limited ? "仅按指定的 RMSE 限值比较。点数、分布及外业测量质量另行核查。"
                       : "控制点用于约束模型。相机 POS 偏差和影像像素误差均不能替代独立检查点。",
             caution || synthetic);
        tile(47, 262, "检查点 · 平面 RMSE", metric(check, "h"), "m");
        tile(225, 262, "检查点 · 高程 RMSE", metric(check, "z"), "m");
        tile(403, 262, "控制点 · 三维 RMSE", metric(control, "xyz"), "m");
        tile(581, 262, "同名点 · 重投影 RMS", metric(stats, "重投影 RMS (px)", 3), "px");
        section(372, "误差统计", "按有效样本计算    /    单位 m");
        QList<int> widths{120, 55, 105, 105, 105, 105, 105};
        row(412, 33, widths,
            {"统计对象", "样本", "X RMSE", "Y RMSE", "Z RMSE", "平面 RMSE", "三维 RMSE"}, -1);
        QStringList groups{"独立检查点", "控制点拟合", "相机 POS"};
        int i = 0;
        for (auto s : {check, control, pos}) {
            row(445 + i * 36, 36, widths,
                {groups[i], metric(s, "n", 0), metric(s, "x"), metric(s, "y"), metric(s, "z"),
                 metric(s, "h"), metric(s, "xyz")},
                i, 1, i ? ink : accent);
            ++i;
        }
        section(574, "系统偏差与最大误差", "均值保留正负号    /    单位 m");
        QList<int> biases{120, 92, 92, 92, 101, 101, 102};
        row(614, 32, biases,
            {"统计对象", "平均 ΔX", "平均 ΔY", "平均 ΔZ", "平面最大", "高程绝对最大", "三维最大"}, -1);
        i = 0;
        for (auto s : {check, control, pos}) {
            row(646 + i * 34, 34, biases,
                {groups[i], axis(s, "bias", 0), axis(s, "bias", 1), axis(s, "bias", 2),
                 metric(s, "maxH"), metric(s, "maxZ"), metric(s, "max3")},
                i);
            ++i;
        }
        section(769, "优先复核", "各组最大偏差的位置    /    非自动剔除清单");
        i = 0;
        for (auto s : {check, control, pos}) {
            auto detail = s["n"].toInt() ? QString("平面 %1 m  ·  %2    /    高程 %3 m  ·  %4")
                                               .arg(metric(s, "maxH"), s["nameH"].toString(),
                                                    metric(s, "maxZ"), s["nameZ"].toString())
                                         : QString("没有可计算的三轴残差");
            text(left, 810 + 31 * i, 112, 29, groups[i], 13, ink, true);
            text(159, 810 + 31 * i, 588, 29, detail, 13, muted);
            ++i;
        }
        dash({47, 914}, {747, 914});
        text(left, 922, width, 26,
             "Δ = 解算坐标 − 参考坐标。RMSE 按各项平方和除以样本数后开方，不扣除平均偏差。", 13, muted);
        text(left, 950, width, 26,
             "平面取 ΔX、ΔY 的合成距离，三维另计 ΔZ。未记录的项目以“—”表示，未按零值计算。", 13, muted);
        text(left, 978, width, 26,
             QString("照片 %1 张    /    已定位 %2 张    /    稀疏点 %3 个    /    刺点 RMS %4 px")
                 .arg(metric(stats, "输入照片", 0), metric(stats, "已定位相机", 0),
                      metric(stats, "空三稀疏点", 0), metric(stats, "刺点 RMS (px)", 3)),
             13, ink, true);
        if (!data["warnings"].toArray().empty())
            text(left, 1008, width, 27, data["warnings"].toArray().first().toString(), 13, amber, true);
    }
    void groundPages() {
        const int n = points.size();
        const int pages = (n + 5) / 6;
        const int chunk = pages ? (n + pages - 1) / pages : 1;
        for (int k = 0; k < n; k += chunk) {
            auto end = std::min(k + chunk, n);
            page("像控点与检查点", QString("误差基准    %1    /    第 %2–%3 点，共 %4 点")
                                       .arg(data["frame"].toString())
                                       .arg(k + 1)
                                       .arg(end)
                                       .arg(n));
            section(178, "逐点残差", "坐标误差 m    /    重投影 RMS 为 px");
            QList<int> w{76, 56, 42, 42, 65, 69, 70, 70, 70, 70, 70};
            row(218, 31, w,
                {"ID", "类型", "刺点", "可见", "RMS px", "交会 m", "水平", "垂直", "3D 误差", "dx",
                 "dy"},
                -1, 2);
            for (int i = k; i < end; ++i) {
                auto p = points[i].toObject();
                row(249 + 30 * (i - k), 30, w,
                    {p["name"].toString(), pointType(p),
                     metric(p, p.contains("marked") ? "marked" : "n", 0), metric(p, "visible", 0),
                     metric(p, "rms", 3), metric(p, "intersection"), metric(p, "h"), axis(p, "delta", 2),
                     metric(p, "error"), axis(p, "delta", 0), axis(p, "delta", 1)},
                    i - k, 2, p["check"].toBool() ? accent : ink);
            }
            int y = 265 + 30 * (end - k);
            text(left, y, width, 24,
                 "刺点、可见分别为标记和可投影的照片数。交会为交会点到各观测射线距离的均方根。垂直列保留"
                 " dz 的符号。",
                 12, muted);
            y += 35;
            section(y, "参考坐标与影像交会坐标", "单位 m    /    按同一基准逐项相减");
            QList<int> fields{100, 113, 113, 74, 113, 113, 74};
            row(y + 37, 30, fields, {"点名", "参考 X", "参考 Y", "参考 Z", "解算 X", "解算 Y", "解算 Z"},
                -1);
            for (int i = k; i < end; ++i) {
                auto p = points[i].toObject();
                QStringList v{p["name"].toString()};
                for (auto key : {"reference", "estimated"})
                    for (int a = 0; a < 3; ++a)
                        v << axis(p, key, a, 3);
                row(y + 67 + (i - k) * 28, 28, fields, v, i - k);
            }
            y += 80 + (end - k) * 28;
            section(y, "刺点复核", "单张重投影误差最大的影像");
            QList<int> cols{102, 102, 102, 282, 112};
            row(y + 36, 30, cols, {"点名", "水平先验 m", "高程先验 m", "影像", "最大值 px"}, -1);
            for (int i = k; i < end; ++i) {
                auto p = points[i].toObject(), worst = p["worst"].toObject();
                row(y + 66 + (i - k) * 28, 28, cols,
                    {p["name"].toString(), metric(p, "sigmaXY"), metric(p, "sigmaZ"),
                     worst["photo"].toString(none), metric(worst, "error", 3)},
                    i - k);
            }
        }
    }
    void plot(int x, int y, int w, int h) {
        struct Mark {
            QString label;
            QPointF point;
            int kind;
        };
        QVector<Mark> marks;
        for (auto value : photos) {
            auto p = value.toObject();
            if (p["position"].toArray().size() != 3)
                continue;
            auto pos = vec(p["position"]);
            marks.append({{}, {pos[0], pos[1]}, p["rejected"].toBool() ? 3 : 0});
        }
        for (auto value : points) {
            auto p = value.toObject();
            if (p["reference"].toArray().size() != 3)
                continue;
            auto pos = vec(p["reference"]);
            marks.append({p["name"].toString(), {pos[0], pos[1]}, p["check"].toBool() ? 2 : 1});
        }
        box(x, y, w, h, light);
        if (marks.empty()) {
            text(x + 20, y, w - 40, h, "缺少机位和地面参考坐标", 14, muted, false, Qt::AlignCenter);
            return;
        }
        double xmin = marks.first().point.x(), ymin = marks.first().point.y(), xmax = xmin, ymax = ymin;
        for (auto &m : marks) {
            xmin = std::min(xmin, m.point.x());
            xmax = std::max(xmax, m.point.x());
            ymin = std::min(ymin, m.point.y());
            ymax = std::max(ymax, m.point.y());
        }
        double scale =
            std::min((w - 112.) / std::max(1., xmax - xmin), (h - 64.) / std::max(1., ymax - ymin));
        for (int j = 1; j < 8; j++)
            dash({x + w * j / 8., double(y)}, {x + w * j / 8., double(y + h)}, line, .6);
        for (int j = 1; j < 5; j++)
            dash({double(x), y + h * j / 5.}, {double(x + w), y + h * j / 5.}, line, .6);
        for (auto &m : marks) {
            QPointF pt(x + w * .5 + (m.point.x() - (xmin + xmax) * .5) * scale,
                       y + h * .5 - (m.point.y() - (ymin + ymax) * .5) * scale);
            auto c = m.kind == 0 ? blue : m.kind == 1 ? accent : m.kind == 2 ? amber : QColor("#8795a3");
            canvas.setPen(QPen(Qt::white, 1));
            canvas.setBrush(c);
            if (m.kind == 1)
                canvas.drawRect(QRectF(pt - QPointF(5, 5), QSizeF(10, 10)));
            else
                canvas.drawEllipse(pt, m.kind == 2 ? 6. : 3.7, m.kind == 2 ? 6. : 3.7);
            if (!m.label.isEmpty())
                text(pt.x() + 7, pt.y() - 14, 45, 22, m.label, 12, c, true);
        }
        text(x + 10, y + 7, 90, 22, "+Y ↑", 12, muted, true);
        text(x + w - 81, y + h - 32, 70, 22, "+X →", 12, muted, true, Qt::AlignRight);
        if (stats["长度单位"].toString() == "m") {
            double step = std::pow(10., std::floor(std::log10(105. / scale)));
            if (step * scale < 20)
                step *= 5;
            else if (step * scale < 50)
                step *= 2;
            box(x + 16, y + h - 20, step * scale, 2, ink);
            text(x + 16, y + h - 45, 118, 22, QString::number(step, 'g', 4) + " m", 12, ink);
        }
    }
    void geometry() {
        page("影像覆盖与空三内符合精度",
             "相机中心与像控点采用测量基准。地面覆盖按各影像的同名点中位高程估算，未计算遮挡。");
        section(177, "机位与像控点分布", data["frame"].toString());
        if (flight["overlap"].isString()) {
            plot(47, 218, 344, 335);
            card(403, 218, 344, 335, "估算地面覆盖 · 影像数量");
            picture(415, 261, 251, 280, flight["overlap"]);
            legend(673, 275, 243, false);
        } else
            plot(47, 218, 700, 335);
        int x = 48;
        for (auto item : QList<QPair<QString, QColor>>{{"定位相机", blue},
                                                       {"控制点", accent},
                                                       {"检查点", amber},
                                                       {"排除的 POS", QColor("#8795a3")}}) {
            box(x, 570, 9, 9, item.second);
            text(x + 16, 560, 145, 27, item.first, 13, muted);
            x += 176;
        }
        section(607, "同名点重投影误差", "按观测统计，使用空三解算分辨率");
        tile(47, 650, "观测数", metric(tie, "n", 0), "条");
        tile(225, 650, "中位数", metric(tie, "p50", 3), "px");
        tile(403, 650, "P95", metric(tie, "p95", 3), "px");
        tile(581, 650, "最大值", metric(tie, "max", 3), "px");
        auto bands = tie["bands"].toArray();
        QStringList titles{"< 0.25", "0.25 至 < 0.5", "0.5 至 < 1", "1 至 < 2", "≥ 2"};
        for (int i = 0; i < bands.size() && i < 5; ++i) {
            int y = 762 + 38 * i;
            double f = bands.at(i).toDouble() / std::max(1, tie["n"].toInt());
            text(47, y, 129, 30, titles[i] + " px", 13);
            box(182, y + 9, 360, 12, light);
            box(182, y + 9, 360 * f, 12, i < 3 ? accent : amber);
            text(555, y, 95, 30, number(bands.at(i), 0), 13, ink, true, Qt::AlignRight);
            text(654, y, 93, 30, QString::number(100 * f, 'f', 2) + "%", 13, muted, false,
                 Qt::AlignRight);
        }
        if (bands.isEmpty()) {
            note(782, "此批次没有可用的逐观测误差分布。",
                 "保留原批次的重投影 RMS，不从汇总值反推分位数或单片精度。", true);
            text(left, 882, width, 36,
                 "原批次重投影 RMS    " + metric(stats, "重投影 RMS (px)", 4) + " px", 15, ink, true);
        }
        text(left, 968, width, 27,
             "P95 表示按误差升序排列后，累计达到 95% 的观测对应的误差。分段用于诊断，不代表验收阈值。",
             13, muted);
        text(left, 997, width, 27,
             "重投影误差反映像面一致性。即使像素残差较小，成果也可能存在整体坐标偏移。", 13, muted);
    }
    void cameraPages() {
        int n = photos.size();
        const int pages = std::max(1, (n + 23) / 24), chunk = std::max(1, (n + pages - 1) / pages);
        for (int k = 0; k < n; k += chunk) {
            int end = std::min(n, k + chunk);
            page("逐片定位与像面误差",
                 QString("相机中心相对 POS 的偏差，单位 m    /    第 %1–%2 张，共 %3 张")
                     .arg(k + 1)
                     .arg(end)
                     .arg(n));
            text(left, 175, width, 30,
                 QString(
                     "统计 %1 张    /    排除先验 %2 张    /    未定位 %3 张    /    无 POS 残差 %4 张")
                     .arg(metric(pos, "n", 0), metric(data, "excluded", 0), metric(data, "unlocated", 0),
                          metric(data, "missing", 0)),
                 14, accent, true);
            QList<int> sizes{134, 64, 32, 46, 58, 58, 58, 58, 58, 64, 70};
            row(220, 33, sizes,
                {"影像", "POS 状态", "Q", "PPK", "ΔX", "ΔY", "ΔZ", "平面", "三维", "观测数", "RMS px"},
                -1, 2);
            for (int i = k; i < end; ++i) {
                auto p = photos[i].toObject(), pixels = p["tie"].toObject();
                row(253 + 29 * (i - k), 29, sizes,
                    {cameraName(p), cameraState(p), metric(p, "rtk", 0),
                     p["ppk"] == "fixed"   ? "固定"
                     : p["ppk"] == "float" ? "浮点"
                                           : none,
                     axis(p, "delta", 0, 3), axis(p, "delta", 1, 3), axis(p, "delta", 2, 3),
                     metric(p, "h", 3), metric(p, "error", 3), metric(pixels, "n", 0),
                     metric(pixels, "rms", 3)},
                    i - k, 2, !p["located"].toBool() || p["rejected"].toBool() ? amber : ink);
            }
            int y = 267 + 29 * (end - k);
            text(left, y, width, 28,
                 "Q 为原始定位标志。PPK 单列解算结果。已排除、未定位或缺少残差的影像不参与 POS 统计。",
                 13, muted);
            text(
                left, y + 28, width, 28,
                "观测数和 RMS px 对应空三同名点。相机位置参与平差时，POS 偏差仅反映与定位先验的一致性。",
                13, muted);
        }
    }
    void markPages() {
        Array samples;
        for (auto entry : points) {
            auto p = entry.toObject();
            for (auto v : p["marks"].toArray()) {
                auto mark = v.toObject();
                mark["point"] = p["name"];
                mark["type"] = pointType(p);
                samples.append(mark);
            }
        }
        int n = samples.size(), pages = std::max(1, (n + 25) / 26),
            chunk = std::max(1, (n + pages - 1) / pages);
        for (int k = 0; k < n; k += chunk) {
            int end = std::min(n, k + chunk);
            page("刺点影像复核", QString("像面偏差为投影减去标记位置（px），交会距为交会点至该光线的垂距"
                                         "（m）    /    第 %1–%2 条，共 %3 条")
                                     .arg(k + 1)
                                     .arg(end)
                                     .arg(n));
            QList<int> widths{82, 68, 183, 59, 72, 72, 79, 85};
            row(183, 34, widths, {"点名", "类型", "照片", "标记", "Δu", "Δv", "距离 px", "交会距 m"}, -1,
                4);
            for (int i = k; i < end; ++i) {
                auto m = samples[i].toObject();
                row(217 + 29 * (i - k), 29, widths,
                    {m["point"].toString(), m["type"].toString(), m["photo"].toString(),
                     stats["来源"].toString().contains("合成") ? "模拟"
                     : m["auto"].toBool()                      ? "自动"
                                                               : "手动",
                     metric(m, "dx", 3), metric(m, "dy", 3), metric(m, "error", 3),
                     metric(m, "rayDistance", 4)},
                    i - k, 4);
            }
            text(left, 234 + 29 * (end - k), width, 31,
                 "按解算影像的校正像素计算，u 向右、v "
                 "向下。同一点某张照片的距离偏大时，请回到该原片复核刺点。",
                 13, muted);
        }
    }
    void details() {
        QList<QPair<QString, QString>> fields;
        for (auto warning : data["warnings"].toArray())
            fields.append({"数据提示", warning.toString()});
        fields.append({"残差参考系", data["frame"].toString()});
        const auto local = stats["任意坐标系基准"].toObject();
        if (!local.isEmpty()) {
            fields.append({"转换前原点 XYZ", valueText(local["sourceOrigin"])});
            fields.append({"局部原点 XYZ", valueText(local["localOrigin"])});
            fields.append({"局部坐标逆时针旋转 (°)", valueText(local["rotationCCW"])});
        }
        QMap<QString, int> models;
        for (auto entry : photos) {
            auto p = entry.toObject();
            if (!p["located"].toBool() || !p["width"].isDouble())
                continue;
            QString label = p["model"].toString() + "  ·  " + metric(p, "width", 0) + " × " +
                            metric(p, "height", 0) + "  ·  f = " + metric(p, "focal_px", 2) + " px";
            ++models[label];
        }
        for (auto it = models.constBegin(); it != models.constEnd(); ++it)
            fields.append(
                {"相机与解算分辨率", it.key() + "    /    " + QString::number(it.value()) + " 张"});
        for (auto it = stats.constBegin(); it != stats.constEnd(); ++it) {
            if (it.key() == "任意坐标系基准")
                continue;
            QString value = valueText(it.value());
            if (it.key() == "排除定位先验的影像" && it.value().isNull())
                value = "未记录排除项";
            while (value.size() > 47) {
                fields.append({it.key(), value.left(47)});
                value = value.mid(47);
            }
            fields.append({it.key(), value});
        }
        int n = fields.size(), pages = std::max(1, (n + 27) / 28), chunk = (n + pages - 1) / pages;
        for (int k = 0; k < n; k += chunk) {
            int end = std::min(n, k + chunk);
            page("批次参数与处理记录", QString("源自本次重建保存的数据    /    第 %1–%2 项，共 %3 项")
                                           .arg(k + 1)
                                           .arg(end)
                                           .arg(n));
            row(179, 31, {265, 435}, {"参数", "批次记录"}, -1, 2);
            int height = std::min(40, 798 / (end - k));
            for (int i = k; i < end; ++i)
                row(210 + height * (i - k), height, {265, 435}, {fields[i].first, fields[i].second},
                    i - k, 2);
            text(left, 1012, width, 25, "先验标准差是参与计算的输入权重。单位 u 表示模型未定标。", 12,
                 muted);
        }
    }

  public:
    Report(QPdfWriter *pdf, QList<QPicture> *pages, const Json &stats, const Json &data,
           AccuracyLimits limits)
        : writer(pdf), screen(pages), stats(stats), data(data), limits(limits),
          control(data["control"].toObject()), check(data["check"].toObject()),
          pos(data["pos"].toObject()), tie(data["tie"].toObject()), points(data["points"].toArray()),
          photos(data["cameras"].toArray()) {}
    void paint(const Json &map = {}) {
        if (writer)
            require(canvas.begin(writer), "无法创建报告画布");
        if (!map.isEmpty())
            mapPages(map);
        else if (data["laser"].toBool()) {
            laserPages();
            for (auto m : maps)
                mapPages(m.toObject());
            if (hasModel())
                modelPage();
            if (!screen)
                details();
        } else {
            overview();
            groundStats();
            groundPages();
            sensorPages();
            for (auto m : maps)
                mapPages(m.toObject());
            if (hasModel())
                modelPage();
            summary();
            geometry();
            if (!screen) {
                cameraPages();
                markPages();
                details();
            }
        }
        require(canvas.end(), "写入精度报告失败");
    }
};
} // namespace

QList<QPicture> reportPreview(const Json &stats, const Json &data, AccuracyLimits limits) {
    QList<QPicture> pages;
    Report(nullptr, &pages, stats, data, limits).paint();
    return pages;
}
void accuracyPdf(const QString &file, const Json &stats, const Json &accuracy, AccuracyLimits limits,
                 const Json &map) {
    require(!accuracy.empty(), "缺少可见光空三数据");
    QSaveFile dest(file);
    require(dest.open(QIODevice::WriteOnly), "无法创建精度报告，请检查路径和写入权限");
    {
        QPdfWriter pdf(&dest);
        pdf.setCreator("Mapping GS");
        pdf.setTitle(stats["项目"].toString() + (!map.isEmpty() ? " · 二维重建质量报告"
                                                 : accuracy["laser"].toBool()
                                                     ? " · 点云重建质量报告"
                                                     : " · 可见光重建质量报告"));
        pdf.setResolution(192);
        pdf.setPageSize(QPageSize(QPageSize::A4));
        pdf.setPageMargins(QMarginsF(0, 0, 0, 0));
        Report(&pdf, nullptr, stats, accuracy, limits).paint(map);
    }
    require(dest.size() > 1024 && dest.commit(), "精度报告保存失败");
}
} // namespace mg
