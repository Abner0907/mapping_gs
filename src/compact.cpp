#include "core.h"
#include <QCryptographicHash>
#include <QSaveFile>
#include <QtEndian>
namespace mg {
// Mapping GS local directional representation. Explicitly distinct from DJI TerraGS.
// MGS1/2 + metadata length + point count + JSON + 32/50 bytes per point + SHA-256.
QString modelName(QString root) {
    QString ply = "3dgs/3dgs_ply/model.ply";
    return QFileInfo::exists(path(root, ply)) ? ply : "3dgs/3dgs_mgs/model.mgs";
}
void writeModel(QString file, const Scene &s) {
    require(s.splat && !s.points.empty() && s.points.size() <= 5000000, "高斯点数无效");
    QSaveFile dest(file);
    require(dest.open(QIODevice::WriteOnly), "无法保存高斯模型");
    Json meta{{"origin", arr(s.origin)}, {"epsg", s.epsg}, {"unit", s.unit}};
    QByteArray header = QJsonDocument(meta).toJson(QJsonDocument::Compact);
    QByteArray bytes(12, 0);
    bool sh =
        std::any_of(s.points.begin(), s.points.end(), [](auto &p) { return cv::norm(p.slope) > 0; });
    std::memcpy(bytes.data(), sh ? "MGS2" : "MGS1", 4);
    qToLittleEndian<quint32>(header.size(), bytes.data() + 4);
    qToLittleEndian<quint32>(s.points.size(), bytes.data() + 8);
    bytes += header;
    QCryptographicHash checksum(QCryptographicHash::Sha256);
    auto flush = [&] {
        checksum.addData(bytes);
        if (dest.write(bytes) != bytes.size())
            throw std::runtime_error("高斯模型写入失败");
        bytes.resize(0);
    };
    bytes.reserve(262144);
    for (auto &p : s.points) {
        char row[50];
        for (int i = 0; i < 3; ++i) {
            qToLittleEndian<float>(float(p.p[i]), row + 4 * i);
            qToLittleEndian<qint16>(
                qRound(1024. * std::clamp(std::log(std::max(1.e-10, p.radius[i])), -23., 18.)),
                row + 12 + 2 * i);
            row[18 + i] = char(qRound(clamp(p.rgb[i]) * 255));
        }
        row[21] = char(qRound(clamp(p.opacity) * 255));
        auto q = p.orientation.normalize();
        for (int i = 0; i < 4; ++i)
            qToLittleEndian<qint16>(qRound(q[i] * 32767.), row + 22 + 2 * i);
        row[30] = char(p.classification);
        row[31] = 0;
        if (sh)
            for (int i = 0; i < 9; ++i)
                qToLittleEndian<qint16>(qRound(32767. * std::clamp(p.slope.val[i], -1.f, 1.f)),
                                        row + 32 + 2 * i);
        bytes.append(row, sh ? 50 : 32);
        if (bytes.size() >= 262144)
            flush();
    }
    flush();
    require(dest.write(checksum.result()) == 32 && dest.commit(), "高斯模型保存失败");
}
Scene readModel(QFile &file) {
    auto bytes = file.read(12);
    int stride = bytes.startsWith("MGS2") ? 50 : 32;
    require(bytes.size() == 12 && (stride == 50 || bytes.startsWith("MGS1")), "不是有效的 MGS 模型");
    int header = qFromLittleEndian<quint32>(bytes.constData() + 4);
    int n = qFromLittleEndian<quint32>(bytes.constData() + 8);
    require(n > 0 && n <= 5000000 && header > 0 && header <= 65536 &&
                file.size() == 44LL + header + qint64(stride) * n,
            "高斯模型长度或点数无效");
    QCryptographicHash checksum(QCryptographicHash::Sha256);
    checksum.addData(bytes);
    bytes = file.read(header);
    checksum.addData(bytes);
    auto meta = QJsonDocument::fromJson(bytes).object();
    require(meta["origin"].toArray().size() == 3, "高斯模型缺少坐标原点");
    Scene s;
    s.splat = true;
    s.origin = vec(meta["origin"]);
    s.unit = meta["unit"].toString("u");
    s.epsg = meta["epsg"].toInt();
    s.points.resize(n);
    for (int start = 0; start < n; start += 8192) {
        int count = std::min(8192, n - start);
        bytes = file.read(stride * count);
        require(bytes.size() == stride * count, "高斯模型数据截断");
        checksum.addData(bytes);
        for (int k = 0; k < count; ++k) {
            auto row = bytes.constData() + stride * k;
            auto &p = s.points[start + k];
            for (int i = 0; i < 3; ++i) {
                p.p[i] = qFromLittleEndian<float>(row + 4 * i);
                p.radius[i] = std::exp(qFromLittleEndian<qint16>(row + 12 + 2 * i) / 1024.);
                p.rgb[i] = uchar(row[18 + i]) / 255.;
            }
            p.opacity = uchar(row[21]) / 255.;
            for (int i = 0; i < 4; ++i)
                p.orientation[i] = qFromLittleEndian<qint16>(row + 22 + 2 * i) / 32767.;
            if (!std::isfinite(cv::norm(p.p)) || p.orientation.norm() < .99 ||
                p.orientation.norm() > 1.01)
                throw std::runtime_error("无效高斯姿态或坐标");
            p.orientation = p.orientation.normalize();
            p.classification = uchar(row[30]);
            if (stride == 50)
                for (int j = 0; j < 9; ++j)
                    p.slope.val[j] = qFromLittleEndian<qint16>(row + 32 + 2 * j) / 32767.f;
        }
    }
    require(file.read(32) == checksum.result(), "高斯模型校验失败");
    return s;
}
} // namespace mg
