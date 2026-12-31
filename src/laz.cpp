#include "core.h"
#include <laszip/laszip_api.h>
#include <QTemporaryDir>
namespace mg {
namespace {
struct Codec {
    laszip_POINTER handle = nullptr;
    bool read = false, write = false;
    Codec() { require(!laszip_create(&handle), "无法初始化 LASzip"); }
    ~Codec() {
        if (read)
            laszip_close_reader(handle);
        if (write)
            laszip_close_writer(handle);
        laszip_destroy(handle);
    }
};
void transcode(QString src, QString dst, bool compress) {
    Codec r, w;
    laszip_BOOL compressed;
    require(!laszip_open_reader(r.handle, src.toUtf8(), &compressed), "无法读取 LAS/LAZ");
    r.read = true;
    laszip_header_struct *header = nullptr;
    laszip_point_struct *point = nullptr;
    require(!laszip_get_header_pointer(r.handle, &header) && !laszip_get_point_pointer(r.handle, &point),
            "LASzip 数据头无效");
    quint64 count = header->number_of_point_records ? header->number_of_point_records
                                                    : header->extended_number_of_point_records;
    require(count > 0 && count <= 5000000 && header->point_data_record_length <= 4096 &&
                count * header->point_data_record_length <= 1024ull * 1024 * 1024,
            "点云过大或无有效点，请先分块");
    require(!laszip_set_header(w.handle, header), "LASzip 无法复制数据头");
    require(!laszip_open_writer(w.handle, dst.toUtf8(), compress), "无法创建 LAS/LAZ");
    w.write = true;
    for (quint64 i = 0; i < count; i++) {
        require(!laszip_read_point(r.handle) && !laszip_set_point(w.handle, point) &&
                    !laszip_write_point(w.handle),
                "点记录读写失败");
    }
    int code = laszip_close_writer(w.handle);
    w.write = false;
    require(code == 0, "无法写入 LAZ 索引");
}
} // namespace
void writeLaz(QString file, const Scene &s, bool modern) {
    QTemporaryDir d(QFileInfo(file).absolutePath() + "/.laszip-XXXXXX");
    require(d.isValid(), "不能创建 LAZ 工作目录");
    auto input = d.filePath("source.las"), temp = d.filePath("converted.laz");
    writeLas(input, s, modern);
    transcode(input, temp, true);
    require(QFile::rename(temp, file), "LAZ 已存在或创建失败");
}
Scene readLaz(QString file) {
    QTemporaryDir d;
    require(d.isValid(), "无法创建点云缓存");
    auto temp = d.filePath("decoded.las");
    transcode(file, temp, false);
    return readCloud(temp);
}
} // namespace mg
