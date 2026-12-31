#include "compute.h"
#include "fieldexport.h"
#include <QElapsedTimer>
#include <gdal_priv.h>
#include <gdal_alg.h>
#include <gdalwarper.h>
#include <ogrsf_frmts.h>
#include <opencv2/imgproc.hpp>
#include <QTextStream>
#include <QCryptographicHash>
#include <QScopeGuard>
#include <QCoreApplication>
#include <QProcess>
#include <QStandardPaths>
#include <QDataStream>
#include <QLineF>
#include <QPainter>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QRegularExpression>
#include <set>
#include <numeric>
#include <queue>
#include <unordered_map>
#ifdef MG_FBX
#include <assimp/Exporter.hpp>
#include <assimp/scene.h>
#endif
#ifdef MG_MESH_DECIMATION
#include <vtkCellArray.h>
#include <vtkDecimatePro.h>
#include <vtkIntArray.h>
#include <vtkPointData.h>
#include <vtkPolyData.h>
#endif

namespace mg {
static QString converter() {
    QString local = path(QCoreApplication::applicationDirPath(), "osg/usr/bin/osgconv");
    if (QFileInfo(local).isExecutable())
        return local;
    return QStandardPaths::findExecutable("osgconv", {"/usr/bin", "/usr/local/bin"});
}
bool osgbAvailable() {
    return !converter().isEmpty();
}
static void writeOsgb(const Job &job, const QString &scratch, QString dest) {
    auto program = converter();
    require(!program.isEmpty(), "OSGB 需要 OpenSceneGraph 转换工具");
    QProcess proc;
    auto env = QProcessEnvironment::systemEnvironment();
    if (program.startsWith(QCoreApplication::applicationDirPath() + "/osg/")) {
        QString libs = path(QCoreApplication::applicationDirPath(), "osg/usr/lib/x86_64-linux-gnu");
        env.insert("LD_LIBRARY_PATH", libs);
        env.insert("OSG_LIBRARY_PATH", path(libs, "osgPlugins-3.6.5"));
    }
    proc.setProcessEnvironment(env);
    proc.setWorkingDirectory(scratch);
    proc.start(program, {"surface.ply", "surface.osgb"});
    require(proc.waitForStarted(), "OSGB 转换器无法启动");
    while (!proc.waitForFinished(200) && proc.state() != QProcess::NotRunning) {
        if (job.stop && job.stop->load()) {
            proc.kill();
            proc.waitForFinished();
            throw std::runtime_error("已停止");
        }
    }
    QFile binary(path(scratch, "surface.osgb"));
    require(proc.exitStatus() == QProcess::NormalExit && proc.exitCode() == 0 &&
                binary.open(QIODevice::ReadOnly) && binary.size() > 64 &&
                binary.read(8).toHex() == "a10e916c4545fb1a",
            "OSGB 转换或文件校验失败 " + QString::fromLocal8Bit(proc.readAllStandardError()).left(300));
    binary.close();
    require(binary.rename(dest), "无法保存 OSGB 文件");
}
bool isJpeg(QString file) {
    auto ext = QFileInfo(file).suffix().toLower();
    return ext == "jpg" || ext == "jpeg";
}
namespace {
using DS = std::unique_ptr<GDALDataset, decltype(&GDALClose)>;
DS open(QString file) {
    GDALAllRegister();
    auto ptr = static_cast<GDALDataset *>(GDALOpen(file.toUtf8(), GA_ReadOnly));
    require(ptr && ptr->GetRasterCount(), "不能打开栅格 " + file);
    return DS(ptr, GDALClose);
}
// Keep the vendor-specific codec outside Qt's process. In particular do not
// load the SDK's private libexif into the GIS and image processing stack.
DS thermalInput(const QString &file) {
    if (!isJpeg(file)) {
        auto data = open(file);
        require(data->GetRasterCount() == 1, "测温需要单通道 TIFF " + file);
        return data;
    }
    auto home = path(QCoreApplication::applicationDirPath(), "thermal");
    auto binary = path(home, "dji_irp");
    require(QFileInfo(binary).isExecutable(), "未安装 DJI Thermal SDK 1.9 的 Linux 测温工具");
    QFileInfo info(file);
    require(info.isFile() && info.size() > 0 && info.size() < 128 * 1024 * 1024,
            "R-JPEG 文件无效或超过 128 MiB");
    QTemporaryDir scratch;
    require(scratch.isValid(), "无法创建测温临时目录");
    auto source = path(scratch.path(), "image.jpg");
    require(QFile::copy(file, source), "无法读取热红外原片");
    QFile raw(path(scratch.path(), "temp.raw"));
    QProcess codec;
    auto environment = QProcessEnvironment::systemEnvironment();
    environment.insert("LD_LIBRARY_PATH", home);
    environment.insert("LC_ALL", "C");
    codec.setProcessEnvironment(environment);
    codec.setWorkingDirectory(home);
    codec.setProcessChannelMode(QProcess::MergedChannels);
    codec.start(binary,
                {"-s", source, "-a", "measure", "--measurefmt", "float32", "-o", raw.fileName()});
    if (!codec.waitForFinished(30000)) {
        codec.kill();
        codec.waitForFinished();
        require(false, "热红外解码超时或启动失败 " + info.fileName());
    }
    auto message = QString::fromLocal8Bit(codec.readAll());
    require(codec.exitStatus() == QProcess::NormalExit && codec.exitCode() == 0 &&
                raw.open(QFile::ReadOnly),
            "非测温照片、机型不支持或 R-JPEG 数据损坏 " + info.fileName());
    // The JPEG preview and the sensor can have different resolutions.
    static const QRegularExpression resolution(
        R"(image\s+width\s*:\s*(\d+)\s+image\s+height\s*:\s*(\d+))");
    auto match = resolution.match(message);
    int w = match.captured(1).toInt(), h = match.captured(2).toInt();
    require(w > 0 && h > 0 && qint64(w) * h <= 36000000 && raw.size() == qint64(w) * h * 4,
            "热红外温度数据长度错误 " + file);
    cv::Mat pixels(h, w, CV_32F);
    require(raw.read(reinterpret_cast<char *>(pixels.data), raw.size()) == raw.size() &&
                cv::checkRange(pixels),
            "温度数据缺失或无效 " + file);
    GDALAllRegister();
    auto *driver = GetGDALDriverManager()->GetDriverByName("MEM");
    require(driver, "GDAL 内存驱动缺失");
    DS data(driver->Create("", w, h, 1, GDT_Float32, nullptr), GDALClose);
    require(data && data->GetRasterBand(1)->RasterIO(GF_Write, 0, 0, w, h, pixels.data, w, h,
                                                     GDT_Float32, 0, 0) == CE_None,
            "温度影像转换失败");
    data->GetRasterBand(1)->SetUnitType("degC");
    return data;
}
void check(CPLErr error) {
    if (error != CE_None)
        throw std::runtime_error(
            (QString("GDAL 栅格处理失败 · ") + QString::fromUtf8(CPLGetLastErrorMsg())).toStdString());
}
DS output(QString file, const cv::Mat &img, double *gt, const OGRSpatialReference *ref) {
    auto driver = GetGDALDriverManager()->GetDriverByName("GTiff");
    char *params[] = {const_cast<char *>("COMPRESS=DEFLATE"), nullptr};
    bool rgb = img.type() == CV_8UC3;
    DS out(driver->Create(file.toUtf8(), img.cols, img.rows, rgb ? 3 : 1, rgb ? GDT_Byte : GDT_Float32,
                          params),
           GDALClose);
    require(bool(out), "无法创建 " + file);
    if (gt)
        check(out->SetGeoTransform(gt));
    if (ref)
        check(out->SetSpatialRef(ref));
    if (!rgb)
        out->GetRasterBand(1)->SetNoDataValue(-9999);
    check(out->RasterIO(GF_Write, 0, 0, img.cols, img.rows, img.data, img.cols, img.rows,
                        rgb ? GDT_Byte : GDT_Float32, img.channels(), nullptr, img.elemSize(), img.step,
                        1, nullptr));
    return out;
}
cv::Mat read(GDALRasterBand *b, int w, int h) {
    cv::Mat m(h, w, CV_32F);
    check(b->RasterIO(GF_Read, 0, 0, b->GetXSize(), b->GetYSize(), m.data, w, h, GDT_Float32, 0, 0));
    int has = 0;
    float no = b->GetNoDataValue(&has);
    if (has)
        m.setTo(NAN, m == no);
    return m;
}
void fillGaps(cv::Mat &height, cv::Mat &rgb, int radius) {
    if (radius <= 0)
        return;
    cv::Mat valid = height != -9999;
    cv::Mat outside;
    cv::copyMakeBorder(valid, outside, 1, 1, 1, 1, cv::BORDER_CONSTANT, 0);
    cv::floodFill(outside, {0, 0}, cv::Scalar(127));
    outside = outside(cv::Rect(1, 1, height.cols, height.rows));
    if (!cv::countNonZero(outside == 0))
        return;
    auto driver = GetGDALDriverManager()->GetDriverByName("MEM");
    int w = valid.cols, h = valid.rows;
    DS mask(driver->Create("", w, h, 1, GDT_Byte, nullptr), GDALClose);
    DS values(driver->Create("", w, h, 1, GDT_Float32, nullptr), GDALClose);
    require(mask && values, "补洞内存不足");
    auto m = mask->GetRasterBand(1), b = values->GetRasterBand(1);
    check(m->RasterIO(GF_Write, 0, 0, w, h, valid.data, w, h, GDT_Byte, 0, 0));
    vector<cv::Mat> channels;
    if (!rgb.empty())
        cv::split(rgb, channels);
    channels.push_back(height);
    for (auto &img : channels) {
        auto type = img.type() == CV_32F ? GDT_Float32 : GDT_Byte;
        check(b->RasterIO(GF_Write, 0, 0, w, h, img.data, w, h, type, 0, 0));
        char *opts[] = {const_cast<char *>("TEMP_FILE_DRIVER=MEM"), nullptr};
        check(GDALFillNodata(b, m, radius, 0, 0, opts, nullptr, nullptr));
        cv::Mat result(h, w, img.type());
        check(b->RasterIO(GF_Read, 0, 0, w, h, result.data, w, h, type, 0, 0));
        result.copyTo(img, outside == 0);
    }
    channels.pop_back();
    if (!channels.empty())
        cv::merge(channels, rgb);
}
void splitTiff(QString folder, QString name, const cv::Mat &img, const double *gt,
               const OGRSpatialReference *crs, int edge) {
    if (!edge)
        return;
    edge = std::clamp(edge, 64, 8192);
    auto dir = path(folder, "tiles/" + name);
    require(QDir().mkpath(dir), "不能创建分幅目录");
    for (int y = 0; y < img.rows; y += edge)
        for (int x = 0; x < img.cols; x += edge) {
            double tile[6] = {gt[0] + x * gt[1] + y * gt[2], gt[1], gt[2],
                              gt[3] + x * gt[4] + y * gt[5], gt[4], gt[5]};
            auto area = cv::Rect(x, y, std::min(edge, img.cols - x), std::min(edge, img.rows - y));
            output(path(dir, QString("%1_%2_%3.tif").arg(name).arg(y / edge).arg(x / edge)), img(area),
                   tile, crs);
        }
}
} // namespace
MeshPlan meshPlan(const Scene &s, const Json &cfg) {
    auto [lo, hi] = s.bounds();
    double dx = hi[0] - lo[0], dy = hi[1] - lo[1];
    require(dx > 0 && dy > 0, "网格范围无效");
    double samples = s.points.size() * std::clamp(cfg["retain"].toInt(100), 1, 100) / 100.;
    // Approximate working set for a local copy of vertices, indices and adjacency.
    double total = samples * 256. / 1048576.;
    int mode = cfg["meshMode"].toInt(cfg["meshEdge"].toDouble() > 0 ? 2 : 1);
    double target =
        std::max(1., cfg["blockGiB"].toDouble(cfg["meshBudget"].toDouble(32.) / 1024.) * 1024.);
    if (mode == 0) {
        // Leave headroom for triangulation and other in-flight products.
        QFile memory("/proc/meminfo");
        target = 256.;
        if (memory.open(QFile::ReadOnly))
            for (auto row : memory.readAll().split('\n'))
                if (row.startsWith("MemAvailable:"))
                    target = std::max(1., row.simplified().split(' ').value(1).toDouble() / 4096.);
    }
    double edge = mode == 2 ? cfg["meshEdge"].toDouble() : 0;
    require(mode != 2 || edge > 0, "请输入正的分块边长");
    if (edge <= 0)
        edge = total <= target ? std::max(dx, dy) : std::sqrt(dx * dy * target / total);
    require(std::isfinite(edge) && edge > 0 && std::max(dx, dy) / edge < 4096, "分块过密，请增大边长");
    auto origin = [&](int k, QString key) {
        if (mode != 2)
            return lo[k];
        double shift = cfg[key].toDouble();
        if (cfg["meshAbsolute"].toBool()) {
            double anchor = cfg[k ? "meshAnchorY" : "meshAnchorX"].toDouble();
            shift = anchor - s.origin[k] - lo[k];
        }
        require(std::isfinite(shift), "请输入有效的网格起点");
        // Extend the same grid backwards as necessary so the first cell
        // includes the minimum bound, even when the anchor lies inside the scene.
        shift = std::fmod(shift, edge);
        if (std::abs(shift) < edge * 1e-10)
            shift = 0;
        return lo[k] + shift - (shift > 0 ? edge : 0);
    };
    MeshPlan p;
    p.x = origin(0, "meshShiftX");
    p.y = origin(1, "meshShiftY");
    p.edge = edge;
    p.cols = std::max(1, int(std::ceil((hi[0] - p.x) / edge)));
    p.rows = std::max(1, int(std::ceil((hi[1] - p.y) / edge)));
    require(p.cols * p.rows <= 4096, "预计超过 4096 块，请增大边长");
    p.limitMiB = mode == 2 ? 0 : target;
    p.estimateMiB = total / (p.cols * p.rows);
    return p;
}
// Preserve the input vertex ids so OBJ, tiled OBJ and PLY share positions and colors.
static void reduceMesh(const Scene &s, vector<size_t> &indices, vector<cv::Vec3i> &faces, int keep) {
    if (keep >= 100 || faces.size() <= 2)
        return;
#ifdef MG_MESH_DECIMATION
    vtkNew<vtkPoints> vertices;
    vertices->SetDataTypeToDouble();
    vertices->SetNumberOfPoints(indices.size());
    vtkNew<vtkIntArray> source;
    source->SetName("source");
    source->SetNumberOfTuples(indices.size());
    for (size_t i = 0; i < indices.size(); ++i) {
        vertices->SetPoint(i, s.points[indices[i]].p.val);
        source->SetValue(i, int(i));
    }
    vtkNew<vtkCellArray> triangles;
    triangles->AllocateEstimate(faces.size(), 3);
    for (auto &face : faces) {
        vtkIdType ids[3] = {face[0], face[1], face[2]};
        triangles->InsertNextCell(3, ids);
    }
    vtkNew<vtkPolyData> data;
    data->SetPoints(vertices);
    data->SetPolys(triangles);
    data->GetPointData()->AddArray(source);
    vtkNew<vtkDecimatePro> reduce;
    reduce->SetInputData(data);
    reduce->SetTargetReduction(1. - std::max(keep / 100., 2. / faces.size()));
    reduce->SetFeatureAngle(40);
    reduce->SetMaximumError(VTK_DOUBLE_MAX);
    reduce->BoundaryVertexDeletionOn();
    reduce->SplittingOn();
    reduce->PreserveTopologyOff();
    reduce->Update();
    auto out = reduce->GetOutput();
    auto ids = vtkIntArray::SafeDownCast(out->GetPointData()->GetArray("source"));
    require(ids && out->GetNumberOfPolys() > 0 && out->GetNumberOfPoints() == ids->GetNumberOfTuples(),
            "网格简化失败，请提高三角面保留比例");
    vector<size_t> retained;
    retained.reserve(out->GetNumberOfPoints());
    for (vtkIdType i = 0; i < out->GetNumberOfPoints(); ++i) {
        auto id = ids->GetValue(i);
        require(id >= 0 && size_t(id) < indices.size(), "网格顶点索引无效");
        retained.push_back(indices[id]);
    }
    faces.clear();
    auto cells = out->GetPolys();
    cells->InitTraversal();
    const vtkIdType *v;
    vtkIdType n;
    while (cells->GetNextCell(n, v)) {
        require(n == 3 && size_t(v[0]) < retained.size() && size_t(v[1]) < retained.size() &&
                    size_t(v[2]) < retained.size(),
                "网格简化后存在无效三角面");
        faces.emplace_back(v[0], v[1], v[2]);
    }
    indices.swap(retained);
#else
    (void)s;
    (void)indices;
    require(false, "此版本缺少 VTK 网格简化模块，请将三角面保留设为 100%");
#endif
}
static void exportFbx(const Scene &s, const QString &file, const vector<size_t> &ids,
                      const vector<cv::Vec3i> &faces) {
#ifdef MG_FBX
    aiScene scene;
    scene.mRootNode = new aiNode("Mapping GS");
    scene.mNumMaterials = 1;
    scene.mMaterials = new aiMaterial *[1]{new aiMaterial};
    scene.mNumMeshes = 1;
    scene.mMeshes = new aiMesh *[1]{new aiMesh};
    scene.mRootNode->mNumMeshes = 1;
    scene.mRootNode->mMeshes = new unsigned[1]{0};
    auto &mesh = *scene.mMeshes[0];
    mesh.mPrimitiveTypes = aiPrimitiveType_TRIANGLE;
    mesh.mName = aiString("surface");
    mesh.mNumVertices = unsigned(ids.size());
    mesh.mVertices = new aiVector3D[ids.size()];
    mesh.mColors[0] = new aiColor4D[ids.size()];
    // FBX default units are centimetres with Y up. Preserve the local origin.
    for (size_t i = 0; i < ids.size(); ++i) {
        auto &p = s.points[ids[i]];
        double scale = s.unit == "m" ? 100. : 1.;
        mesh.mVertices[i] = aiVector3D(scale * p.p[0], scale * p.p[2], -scale * p.p[1]);
        mesh.mColors[0][i] = aiColor4D(clamp(p.rgb[0]), clamp(p.rgb[1]), clamp(p.rgb[2]), 1);
    }
    mesh.mNumFaces = unsigned(faces.size());
    mesh.mFaces = new aiFace[faces.size()];
    for (size_t i = 0; i < faces.size(); ++i) {
        auto &face = mesh.mFaces[i];
        face.mNumIndices = 3;
        face.mIndices = new unsigned[3];
        for (int a = 0; a < 3; ++a)
            face.mIndices[a] = unsigned(faces[i][a]);
    }
    Assimp::Exporter exporter;
    auto blob = exporter.ExportToBlob(&scene, "fbxa");
    require(blob && blob->size && !blob->next,
            "FBX 导出失败 " + QString::fromUtf8(exporter.GetErrorString()));
    QSaveFile dest(file);
    require(dest.open(QFile::WriteOnly) &&
                dest.write(static_cast<const char *>(blob->data), blob->size) == qint64(blob->size) &&
                dest.commit(),
            "无法保存 FBX");
    save(file + ".json", {{"origin", arr(s.origin)},
                          {"epsg", s.epsg},
                          {"unit", s.unit},
                          {"axes", "X,Z,-Y"},
                          {"scale", s.unit == "m" ? 100 : 1}});
#else
    require(false, "导出 FBX 需要带 Assimp 的构建");
#endif
}
static void meshBlocks(const Scene &s, const Job &j, QString folder, const vector<cv::Vec3i> &faces,
                       const vector<size_t> &indices) {
    auto plan = meshPlan(s, j.cfg);
    require(QDir().mkpath(folder), "无法创建网格分块目录");
    auto vertex = [&](int id) -> const Ellipsoid & { return s.points[indices[id]]; };
    // Assign a triangle once by centroid and copy its boundary vertices verbatim.
    vector<vector<int>> blocks(plan.cols * plan.rows);
    for (int id = 0; id < int(faces.size()); ++id) {
        auto &face = faces[id];
        V center = (vertex(face[0]).p + vertex(face[1]).p + vertex(face[2]).p) / 3.;
        int x = std::clamp(int((center[0] - plan.x) / plan.edge), 0, plan.cols - 1);
        int y = std::clamp(int((center[1] - plan.y) / plan.edge), 0, plan.rows - 1);
        blocks[y * plan.cols + x].push_back(id);
    }
    Array tiles;
    for (int i = 0; i < int(blocks.size()); ++i) {
        if (blocks[i].empty())
            continue;
        // A triangle introduces at most three vertices. Cap remapping scratch
        // independently of scene density. Front-end triangulation is shared.
        auto &block = blocks[i];
        size_t cap = plan.limitMiB > 0 ? std::max<size_t>(1, size_t(plan.limitMiB * 1048576 / 384.))
                                       : block.size();
        for (size_t begin = 0; begin < block.size(); begin += cap) {
            if (j.stop && j.stop->load())
                throw std::runtime_error("已停止");
            int x = i % plan.cols, y = i / plan.cols;
            QString stem = QString("mesh_%1_%2").arg(y).arg(x);
            if (block.size() > cap)
                stem += QString("_%1").arg(begin / cap);
            QString file = stem + ".obj";
            size_t end = std::min(begin + cap, block.size());
            vector<cv::Vec3i> part;
            part.reserve(end - begin);
            for (size_t k = begin; k < end; ++k)
                part.push_back(faces[block[k]]);
            QSaveFile f(path(folder, file));
            require(f.open(QIODevice::WriteOnly), "网格分块写入失败");
            QTextStream writer(&f);
            writer.setRealNumberPrecision(10);
            QHash<int, int> ids;
            for (auto &face : part)
                for (int &v : face.val) {
                    if (!ids.contains(v)) {
                        ids.insert(v, ids.size() + 1);
                        auto &p = vertex(v);
                        writer << "v " << p.p[0] << " " << p.p[1] << " " << p.p[2] << " " << p.rgb[0]
                               << " " << p.rgb[1] << " " << p.rgb[2] << "\n";
                    }
                    v = ids.value(v);
                }
            for (auto &face : part)
                writer << "f " << face[0] << " " << face[1] << " " << face[2] << "\n";
            writer.flush();
            require(writer.status() == QTextStream::Ok && f.commit(), "网格分块保存失败");
            tiles.append(Json{{"x", x},
                              {"y", y},
                              {"file", file},
                              {"vertices", ids.size()},
                              {"part", qint64(begin / cap)},
                              {"faces", qint64(part.size())}});
        }
    }
    save(path(folder, "index.json"),
         {{"origin", arr(s.origin)},
          {"epsg", s.epsg},
          {"limitMiB", plan.limitMiB},
          {"gridStart", Array{plan.x, plan.y}},
          {"gridStartWorld", Array{plan.x + s.origin[0], plan.y + s.origin[1]}},
          {"edge", plan.edge},
          {"tiles", tiles},
          {"faces", qint64(faces.size())}});
}
// 3D Tiles 1.0 single-content mesh, in the project's local frame. Keep the
// source CRS and origin in extras; do not assume orthometric heights are ECEF.
static Json meshLeaf(const Scene &s, const QString &folder, const QString &name,
                     const vector<size_t> &ids, const vector<cv::Vec3i> &faces) {
    require(!ids.empty() && !faces.empty() && QDir().mkpath(folder), "没有可输出的三角面或目录不可写");
    QByteArray bin;
    QDataStream data(&bin, QIODevice::WriteOnly);
    data.setByteOrder(QDataStream::LittleEndian);
    data.setFloatingPointPrecision(QDataStream::SinglePrecision);
    V lo = V::all(INFINITY), hi = V::all(-INFINITY);
    for (auto i : ids) {
        auto &p = s.points.at(i);
        V pos(p.p[0], p.p[2], -p.p[1]); // glTF y-up, tiles z-up
        for (int k = 0; k < 3; k++) {
            float value = float(pos[k]);
            data << value;
            lo[k] = std::min(lo[k], double(value));
            hi[k] = std::max(hi[k], double(value));
        }
        for (auto channel : p.rgb.val) {
            double v = clamp(channel);
            double linear = v <= .04045 ? v / 12.92 : std::pow((v + .055) / 1.055, 2.4);
            data << quint8(qRound(linear * 255));
        }
        data << quint8(255);
    }
    auto vbytes = bin.size();
    for (auto &face : faces)
        for (int v : face.val) {
            require(v >= 0 && size_t(v) < ids.size(), "网格索引越界");
            data << quint32(v);
        }
    require(data.status() == QDataStream::Ok, "B3DM 缓冲区写入失败");
    int n = int(ids.size());
    Json prim{{"attributes", Json{{"POSITION", 0}, {"COLOR_0", 1}}},
              {"indices", 2},
              {"material", 0},
              {"mode", 4}};
    Json gltf{{"asset", Json{{"version", "2.0"}}},
              {"scene", 0},
              {"scenes", Array{Json{{"nodes", Array{0}}}}},
              {"nodes", Array{Json{{"mesh", 0}}}},
              {"meshes", Array{Json{{"primitives", Array{prim}}}}},
              {"materials", Array{Json{{"doubleSided", true},
                                       {"pbrMetallicRoughness",
                                        Json{{"metallicFactor", 0}, {"roughnessFactor", 1}}}}}},
              {"accessors", Array{Json{{"bufferView", 0},
                                       {"componentType", 5126},
                                       {"count", n},
                                       {"type", "VEC3"},
                                       {"min", arr(lo)},
                                       {"max", arr(hi)}},
                                  Json{{"bufferView", 0},
                                       {"componentType", 5121},
                                       {"byteOffset", 12},
                                       {"normalized", true},
                                       {"count", n},
                                       {"type", "VEC4"}},
                                  Json{{"bufferView", 1},
                                       {"componentType", 5125},
                                       {"count", int(faces.size() * 3)},
                                       {"type", "SCALAR"}}}},
              {"buffers", Array{Json{{"byteLength", bin.size()}}}},
              {"bufferViews",
               Array{Json{{"buffer", 0}, {"byteLength", vbytes}, {"byteStride", 16}, {"target", 34962}},
                     Json{{"buffer", 0},
                          {"byteOffset", vbytes},
                          {"byteLength", bin.size() - vbytes},
                          {"target", 34963}}}}};
    auto json = QJsonDocument(gltf).toJson(QJsonDocument::Compact);
    while ((28 + json.size() + bin.size()) % 8)
        json.append(' ');
    QByteArray features = R"({"BATCH_LENGTH":0})";
    while ((28 + features.size()) % 8)
        features.append(' ');
    quint32 glbSize = quint32(28 + json.size() + bin.size());
    QSaveFile f(path(folder, name));
    require(f.open(QIODevice::WriteOnly), "不能创建 B3DM");
    QDataStream out(&f);
    out.setByteOrder(QDataStream::LittleEndian);
    out << quint32(0x6d643362) << quint32(1) << quint32(28 + features.size() + glbSize)
        << quint32(features.size()) << quint32(0) << quint32(0) << quint32(0);
    out.writeRawData(features.constData(), features.size());
    out << quint32(0x46546c67) << quint32(2) << glbSize << quint32(json.size()) << quint32(0x4e4f534a);
    out.writeRawData(json.constData(), json.size());
    out << quint32(bin.size()) << quint32(0x004e4942);
    out.writeRawData(bin.constData(), bin.size());
    require(out.status() == QDataStream::Ok && f.commit(), "写入 B3DM 失败");
    V mid = (lo + hi) * .5;
    Json root{
        {"boundingVolume", Json{{"sphere", Array{mid[0], -mid[2], mid[1], cv::norm(hi - lo) * .501}}}},
        {"geometricError", 0},
        {"refine", "REPLACE"},
        {"content", Json{{"uri", name}}}};
    return root;
}
// The editor receives a single coordinate frame with disjoint face sets.
// Cut on face centroids, not vertices: triangles crossing a seam occur once,
// and adjacent tiles share the original float coordinates along that seam.
static void meshTile(const Scene &s, const QString &folder, const vector<size_t> &ids,
                     const vector<cv::Vec3i> &faces, const Job &job, bool editing) {
    constexpr size_t limit = 220000;
    Json root;
    if (!editing || faces.size() <= limit)
        root = meshLeaf(s, folder, "surface.b3dm", ids, faces);
    else {
        vector<int> order(faces.size()), remap(ids.size(), -1);
        std::iota(order.begin(), order.end(), 0);
        vector<cv::Vec2d> centers;
        centers.reserve(order.size());
        for (auto &f : faces) {
            V centroid{};
            for (int v : f.val)
                centroid += s.points.at(ids.at(v)).p;
            centers.emplace_back(centroid[0] / 3., centroid[1] / 3.);
        }
        Array tiles;
        auto split = [&](auto &&self, size_t lo, size_t hi) -> void {
            if (job.stop && job.stop->load())
                throw std::runtime_error("已停止");
            if (hi - lo > limit) {
                cv::Vec2d lower = centers[order[lo]], upper = lower;
                for (size_t j = lo + 1; j < hi; ++j)
                    for (int k = 0; k < 2; k++) {
                        auto p = centers[order[j]][k];
                        lower[k] = std::min(lower[k], p);
                        upper[k] = std::max(upper[k], p);
                    }
                int k = upper[0] - lower[0] >= upper[1] - lower[1] ? 0 : 1;
                auto mid = (hi + lo) / 2;
                std::nth_element(order.begin() + lo, order.begin() + mid, order.begin() + hi,
                                 [&](int a, int b) {
                                     double x = centers[a][k], y = centers[b][k];
                                     return x == y ? a < b : x < y;
                                 });
                self(self, lo, mid);
                self(self, mid, hi);
                return;
            }
            vector<cv::Vec3i> local;
            vector<size_t> used;
            local.reserve(hi - lo);
            for (auto i = lo; i < hi; i++) {
                auto f = faces[order[i]];
                for (int &v : f.val) {
                    auto &idx = remap.at(v);
                    if (idx < 0) {
                        idx = int(used.size());
                        used.push_back(ids[v]);
                    }
                    v = idx;
                }
                local.push_back(f);
            }
            QString name = QString("block-%1.b3dm").arg(tiles.size() + 1, 5, 10, QChar('0'));
            auto tile = meshLeaf(s, folder, name, used, local);
            tile["extras"] =
                Json{{"triangles", qint64(local.size())}, {"vertices", qint64(used.size())}};
            tiles.append(tile);
            for (auto i = lo; i < hi; i++)
                for (auto v : faces[order[i]].val)
                    remap[v] = -1;
        };
        split(split, 0, order.size());
        auto [a, b] = s.bounds();
        auto mid = (a + b) * .5;
        double radius = 0;
        for (auto tile : tiles) {
            auto sphere = tile.toObject()["boundingVolume"].toObject()["sphere"].toArray();
            V center(sphere[0].toDouble(), sphere[1].toDouble(), sphere[2].toDouble());
            radius = std::max(radius, cv::norm(center - mid) + sphere[3].toDouble());
        }
        root = {{"boundingVolume", Json{{"sphere", Array{mid[0], mid[1], mid[2], radius}}}},
                {"geometricError", 0},
                {"refine", "ADD"},
                {"children", tiles}};
    }
    save(path(folder, "tileset.json"),
         {{"asset", Json{{"version", "1.0"}}},
          {"root", root},
          {"geometricError", 0},
          {"extras", Json{{"origin", arr(s.origin)}, {"epsg", s.epsg}, {"unit", s.unit}}}});
}
// A surface checkpoint contains only interpolation state. It never contains a
// destination path. Validate the ordered vertices, triangulation and dimensions
// before restoring face indices or pixel values into a different run directory.
class SurfaceProgress {
    QString file;
    QByteArray key;
    bool keepFaces;
    int total;
    cv::Mat &dsm, &color;
    vector<cv::Vec3i> &faces;
    int &accepted;

  public:
    int cursor = 0;
    SurfaceProgress(const Job &job, const Scene &s, const vector<size_t> &indices,
                    const GDALTriangulation &tri, double gsd, double limit, bool mesh, bool ground,
                    bool tin, cv::Mat &z, cv::Mat &rgb, vector<cv::Vec3i> &f, int &n)
        : keepFaces(mesh || tin), total(tri.nFacets), dsm(z), color(rgb), faces(f), accepted(n) {
        if (job.dir.isEmpty() || !job.stop)
            return;
        QString name = mesh                               ? "mesh"
                       : ground                           ? "ground"
                       : job.cfg["gsProjection"].toBool() ? "gs-dom"
                                                          : "dom";
        auto root = path(cacheRoot(job.dir), "surfaces");
        if (!QDir().mkpath(root))
            return;
        file = path(root, name + ".partial");
        QCryptographicHash h(QCryptographicHash::Sha256);
        h.addData(QByteArrayView("TIN-1"));
        auto append = [&](const auto &v) {
            h.addData(QByteArrayView(reinterpret_cast<const char *>(&v), sizeof(v)));
        };
        append(keepFaces);
        append(gsd);
        append(limit);
        append(s.origin.val);
        append(dsm.rows);
        append(dsm.cols);
        append(total);
        append(color.rows);
        for (auto i : indices) {
            append(s.points[i].p.val);
            if (!color.empty())
                append(s.points[i].rgb.val);
        }
        for (int i = 0; i < total; i++)
            append(tri.pasFacets[i].anVertexIdx);
        key = h.result();
        QFile in(file);
        if (QFileInfo(file).isSymLink() || !in.open(QIODevice::ReadOnly) || in.read(32) != key)
            return;
        int pos = 0, count = 0;
        if (in.read(reinterpret_cast<char *>(&pos), 4) != 4 ||
            in.read(reinterpret_cast<char *>(&count), 4) != 4 || pos <= 0 || pos > total || count < 0 ||
            count > pos)
            return;
        qint64 faceSize = keepFaces ? qint64(count) * sizeof(cv::Vec3i) : 0;
        if (in.size() !=
            72 + faceSize + qint64(dsm.total() * dsm.elemSize() + color.total() * color.elemSize()))
            return;
        QCryptographicHash check(QCryptographicHash::Sha256);
        check.addData(QByteArrayView(reinterpret_cast<const char *>(&pos), 4));
        check.addData(QByteArrayView(reinterpret_cast<const char *>(&count), 4));
        auto read = [&](void *p, qint64 size) {
            if (size == 0)
                return true;
            if (in.read(static_cast<char *>(p), size) != size)
                return false;
            check.addData(QByteArrayView(static_cast<const char *>(p), size));
            return true;
        };
        if (keepFaces)
            faces.resize(count);
        if (!read(faces.data(), faceSize) || !read(dsm.data, dsm.total() * dsm.elemSize()) ||
            !read(color.data, color.total() * color.elemSize()) || in.read(32) != check.result() ||
            std::any_of(faces.begin(), faces.end(), [&](const auto &tri) {
                for (int id : tri.val)
                    if (id < 0 || size_t(id) >= indices.size())
                        return true;
                return false;
            })) {
            faces.clear();
            if (!dsm.empty())
                dsm.setTo(-9999);
            if (!color.empty())
                color.setTo(cv::Scalar::all(0));
            return;
        }
        cursor = pos;
        accepted = count;
        job.progress(mesh     ? 92
                     : ground ? 96
                              : 94,
                     QString("续算%1 · 已完成 %2 / %3 个三角形")
                         .arg(mesh     ? "网格"
                              : ground ? "地面"
                                       : "栅格")
                         .arg(pos)
                         .arg(total));
    }
    void saveState() const {
        if (file.isEmpty() || !cursor)
            return;
        QSaveFile dst(file);
        QCryptographicHash digest(QCryptographicHash::Sha256);
        auto write = [&](const void *p, qint64 size) {
            if (!size)
                return true;
            digest.addData(QByteArrayView(static_cast<const char *>(p), size));
            return dst.write(static_cast<const char *>(p), size) == size;
        };
        require(dst.open(QIODevice::WriteOnly) && dst.write(key) == 32 && write(&cursor, 4) &&
                    write(&accepted, 4) && write(faces.data(), faces.size() * sizeof(cv::Vec3i)) &&
                    write(dsm.data, dsm.total() * dsm.elemSize()) &&
                    write(color.data, color.total() * color.elemSize()) &&
                    dst.write(digest.result()) == 32 && dst.commit(),
                "无法写入三角网断点");
    }
    void finished() const {
        if (!file.isEmpty())
            QFile::remove(file);
    }
};

static void exportMeshPly(const Scene &s, const QString &source, const vector<size_t> &indices,
                          const vector<cv::Vec3i> &faces) {
    auto point = [&](size_t i) -> const Ellipsoid & { return s.points[indices[i]]; };
    QSaveFile ply(source);
    require(ply.open(QFile::WriteOnly), "无法创建网格 PLY");
    auto header = QString("ply\nformat binary_little_endian 1.0\nelement vertex %1\nproperty "
                          "float x\nproperty float y\nproperty float z\nproperty uchar "
                          "red\nproperty uchar green\nproperty uchar blue\nelement face "
                          "%2\nproperty list uchar int vertex_indices\nend_header\n")
                      .arg(indices.size())
                      .arg(faces.size())
                      .toLatin1();
    require(ply.write(header) == header.size(), "网格文件头写入失败");
    QDataStream d(&ply);
    d.setByteOrder(QDataStream::LittleEndian);
    d.setFloatingPointPrecision(QDataStream::SinglePrecision);
    for (size_t i = 0; i < indices.size(); ++i) {
        auto &p = point(i);
        for (double v : p.p.val)
            d << float(v);
        for (double v : p.rgb.val)
            d << quint8(qRound(255 * clamp(v)));
    }
    for (auto &f : faces)
        d << quint8(3) << qint32(f[0]) << qint32(f[1]) << qint32(f[2]);
    require(d.status() == QDataStream::Ok && ply.commit(), "网格 PLY 写入失败");
}
QString prepareEditor(const QString &batch, const Job &job) {
    QFileInfo obj(path(batch, "surface.obj"));
    require(obj.isFile() && !obj.isSymLink(), "该批次没有可转换的地表网格");
    vector<cv::Vec3i> faces;
    auto mesh = inspectionReference(obj.absoluteFilePath(), faces);
    restore(mesh, load(path(batch, "scene.json")));
    require(mesh.unit == "m" && mesh.epsg > 0 && !mesh.cameras.empty() &&
                !mesh.stats.contains("任意坐标系基准"),
            "智模交接需要米制投影及有定位数据的可见光网格");
    auto photos =
        job.cfg["type"].toInt() == 1 ? job.cfg["fusion"].toVariant().toStringList() : job.photos();
    for (auto &camera : mesh.cameras)
        require(photos.contains(camera.file) && QFileInfo(camera.file).isFile(),
                "交接影像不在当前项目，请重新关联原片");
    QTemporaryDir staging(path(batch, ".editor-XXXXXX"));
    require(staging.isValid(), "无法创建交接暂存目录");
    vector<size_t> ids(mesh.points.size());
    std::iota(ids.begin(), ids.end(), 0);
    job.progress(10, "从历史网格生成 B3DM");
    meshTile(mesh, staging.filePath("mesh_b3dm"), ids, faces, job, true);
    exportMeshPly(mesh, staging.filePath("surface.ply"), ids, faces);
    exchangeBundle(mesh, job, staging.path());
    Array artifacts{"surface.ply", "mesh_b3dm/tileset.json", "exchange/AT.xml", "exchange/images"};
    for (auto &leaf : QDir(staging.filePath("mesh_b3dm")).entryList({"*.b3dm"}, QDir::Files))
        artifacts.append("mesh_b3dm/" + leaf);
    save(staging.filePath("editing.json"), {{"name", job.cfg["name"]},
                                            {"localOrigin", arr(mesh.origin)},
                                            {"epsg", mesh.epsg},
                                            {"unit", mesh.unit},
                                            {"files", artifacts},
                                            {"vertices", qint64(ids.size())},
                                            {"faces", qint64(faces.size())},
                                            {"photos", int(mesh.cameras.size())}});
    auto dest = path(batch, "editor-" + QDateTime::currentDateTime().toString("yyyyMMdd-hhmmss-zzz"));
    require(QDir().rename(staging.path(), dest), "无法保存交接目录");
    staging.setAutoRemove(false);
    return dest;
}
static void surface(const Scene &s, const Scene &appearance, const Job &j, QString folder, bool ground) {
    GDALAllRegister();
    auto [lo, hi] = s.bounds();
    QElapsedTimer drawing;
    drawing.start();
    bool raster = ground || j.cfg["dom"].toBool(), mesh = !ground && j.cfg["mesh"].toBool();
    if (!raster && !mesh)
        return;
    double span = std::max(hi[0] - lo[0], hi[1] - lo[1]);
    require(span > 0, "二维范围为零");
    int res = j.cfg["resolution"].toInt();
    double gsd = ground ? j.cfg["demGsd"].toDouble(j.cfg["gsd"].toDouble()) : j.cfg["gsd"].toDouble();
    if (!ground && res >= 1 && res <= 3)
        gsd = span / (2560 >> (res - 1));
    if (gsd <= 0)
        gsd = span / (640 << j.quality());
    require(span / gsd < 6000 && span / gsd >= 1, "栅格长边需为 1 到 6000 像素。请调整像元大小或 ROI。");
    int w = 2 + int((hi[0] - lo[0]) / gsd), h = 2 + int((hi[1] - lo[1]) / gsd);
    double gt[] = {lo[0] + s.origin[0] - gsd * .5, gsd, 0, hi[1] + s.origin[1] + gsd * .5, 0, -gsd};
    OGRSpatialReference ref;
    if (s.epsg)
        require(ref.importFromWkt(outputWkt(s).toUtf8().constData()) == OGRERR_NONE, "无法创建成果投影");
    auto crs = s.epsg ? &ref : nullptr;
    double stride = 1.;
    if (mesh)
        stride *= 1 << std::clamp(j.cfg["meshQuality"].toInt(), 0, 2);
    stride = std::max(stride, double(s.points.size()) / 1400000.);
    vector<double> x, y;
    vector<size_t> indices;
    auto point = [&](int i) -> const Ellipsoid & { return s.points[indices[i]]; };
    QSaveFile obj(path(folder, "surface.obj"));
    QTextStream writer(&obj);
    if (mesh) {
        require(obj.open(QFile::WriteOnly), "无法创建 OBJ");
        writer.setRealNumberPrecision(10);
    }
    for (size_t sample = 0; sample * stride < s.points.size(); ++sample) {
        size_t i = size_t(sample * stride);
        auto &e = s.points[i];
        x.push_back((e.p[0] - lo[0]) / gsd);
        y.push_back((hi[1] - e.p[1]) / gsd);
        indices.push_back(i);
    }
    require(x.size() >= 3 && x.size() < 1500000, "TIN 需要至少 3 个点，超过 150 万请降低保留率");
    std::unique_ptr<GDALTriangulation, decltype(&GDALTriangulationFree)> tri(
        GDALTriangulationCreateDelaunay(x.size(), x.data(), y.data()), GDALTriangulationFree);
    require(tri && tri->nFacets > 0, "无法构建三角网，请检查点云范围");
    cv::Mat dsm, color;
    if (raster) {
        dsm = cv::Mat(h, w, CV_32F, cv::Scalar(-9999));
        if (!ground)
            color = cv::Mat::zeros(h, w, CV_8UC3);
        require(GDALTriangulationComputeBarycentricCoefficients(tri.get(), x.data(), y.data()),
                "计算重心坐标失败");
    }
    // Avoid spanning large holes and unrelated flight strips along the convex hull.
    auto length = [&](int a, int b) { return std::hypot(x[a] - x[b], y[a] - y[b]); };
    vector<double> edges;
    for (int i = 0; i < tri->nFacets; ++i) {
        auto v = tri->pasFacets[i].anVertexIdx;
        edges.push_back(length(v[0], v[1]));
    }
    auto middle = edges.begin() + edges.size() / 2;
    std::nth_element(edges.begin(), middle, edges.end());
    bool visibleMap = raster && !ground && !j.cfg["gsProjection"].toBool() && j.cfg["type"].toInt() < 2;
    int scene = visibleMap ? std::clamp(j.cfg["mapScene"].toInt(), 0, 2) : 0;
    const auto sceneName = QStringList{"测绘（城市）", "农田", "果树"}[scene];
    // Dense, flat crops tolerate longer triangles. Keep canopy gaps between rows.
    double limit = j.cfg["maxEdge"].toDouble() / gsd;
    if (limit <= 0)
        limit = std::max(1.e-8, *middle * (scene == 1 ? 14. : scene == 2 ? 5. : 10.));
    bool tin = ground && j.cfg["tin"].toBool();
    QSaveFile terrain(path(folder, "terrain.obj"));
    QTextStream tinOut(&terrain);
    if (tin) {
        require(terrain.open(QFile::WriteOnly), "无法写入 TIN");
        tinOut.setRealNumberPrecision(14);
        for (size_t i = 0; i < x.size(); ++i) {
            auto v = point(i).p + s.origin;
            tinOut << "v " << v[0] << " " << v[1] << " " << v[2] << "\n";
        }
    }
    int accepted = 0;
    vector<cv::Vec3i> faces;
    SurfaceProgress progress(j, s, indices, *tri, gsd, limit, mesh, ground, tin, dsm, color, faces,
                             accepted);
    for (int &i = progress.cursor; i < tri->nFacets; ++i) {
        if (i % 8192 == 0) {
            if (j.notify)
                j.notify(mesh     ? 92
                         : ground ? 96
                                  : 94,
                         QString("插值%1 · %2 / %3")
                             .arg(mesh     ? "网格"
                                  : ground ? "地面"
                                           : "栅格")
                             .arg(i)
                             .arg(tri->nFacets));
            if (j.stop && j.stop->load()) {
                progress.saveState();
                throw std::runtime_error("已停止");
            }
        }
        auto *v = tri->pasFacets[i].anVertexIdx;
        int a = v[0], b = v[1], c = v[2];
        if (std::max({length(a, b), length(a, c), length(b, c)}) > limit)
            continue;
        ++accepted;
        if (mesh || tin)
            faces.emplace_back(a, c, b);
        if (!raster)
            continue;
        int u0 = int(std::min({x[a], x[b], x[c]})), u1 = int(std::max({x[a], x[b], x[c]}));
        int v0 = int(std::min({y[a], y[b], y[c]})), v1 = int(std::max({y[a], y[b], y[c]}));
        for (int row = v0; row <= v1; ++row)
            for (int col = u0; col <= u1; ++col) {
                double l, m, n;
                if (!GDALTriangulationComputeBarycentricCoordinates(tri.get(), i, col, row, &l, &m,
                                                                    &n) ||
                    std::min({l, m, n}) < -1.e-6)
                    continue;
                dsm.at<float>(row, col) =
                    l * point(a).p[2] + m * point(b).p[2] + n * point(c).p[2] + s.origin[2];
                if (ground)
                    continue;
                V rgb = l * point(a).rgb + m * point(b).rgb + n * point(c).rgb;
                color.at<cv::Vec3b>(row, col) =
                    cv::Vec3b(clamp(rgb[0]) * 255, clamp(rgb[1]) * 255, clamp(rgb[2]) * 255);
            }
    }
    require(accepted > 0, "当前三角边阈值过小");
    if (tin)
        for (auto v : faces)
            tinOut << "f " << v[0] + 1 << " " << v[1] + 1 << " " << v[2] + 1 << "\n";
    // Preserve the input to decimation, gap filling and file conversion until
    // this stage has returned successfully. Never publish an incomplete output.
    progress.saveState();
    auto onComplete = qScopeGuard([&, level = std::uncaught_exceptions()] {
        if (level == std::uncaught_exceptions() && !(j.stop && j.stop->load()))
            progress.finished();
    });
    auto checkStop = [&]() {
        if (j.stop && j.stop->load())
            throw std::runtime_error("已停止");
    };
    checkStop();
    if (mesh) {
        int keep = std::clamp(j.cfg["retain"].toInt(100), 1, 100);
        tri.reset();
        reduceMesh(s, indices, faces, keep);
        checkStop();
        save(path(folder, "mesh.json"), {{"sourceFaces", accepted},
                                         {"targetPercent", keep},
                                         {"faces", qint64(faces.size())},
                                         {"actualPercent", 100. * faces.size() / accepted},
                                         {"vertices", qint64(indices.size())}});
        size_t written = 0;
        for (auto i : indices) {
            if (!(written++ % 8192))
                checkStop();
            auto &e = s.points[i];
            writer << "v " << e.p[0] << " " << e.p[1] << " " << e.p[2] << " " << e.rgb[0] << " "
                   << e.rgb[1] << " " << e.rgb[2] << "\n";
        }
        for (auto &face : faces)
            writer << "f " << face[0] + 1 << " " << face[1] + 1 << " " << face[2] + 1 << "\n";
        writer.flush();
        require(writer.status() == QTextStream::Ok && obj.commit(), "OBJ 写入失败");
        if (j.cfg["meshBlocks"].toBool())
            meshBlocks(s, j, path(folder, "mesh_tiles"), faces, indices);
        if (j.cfg["fbx"].toBool())
            exportFbx(s, path(folder, "surface.fbx"), indices, faces);
        if (j.cfg["b3dm"].toBool() || j.cfg["editorPackage"].toBool())
            meshTile(s, path(folder, "mesh_b3dm"), indices, faces, j, j.cfg["editorPackage"].toBool());
        if (j.cfg["meshS3m"].toBool())
            writeS3m(s, j, folder, indices, faces);
        if (j.cfg["i3s"].toBool())
            writeI3s(s, j, folder, indices, faces);
        bool osgb = j.cfg["osgb"].toBool();
        bool keepPly = j.cfg["meshPly"].toBool() || j.cfg["editorPackage"].toBool();
        if (keepPly || osgb) {
            QTemporaryDir scratch(path(folder, ".mesh-XXXXXX"));
            require(scratch.isValid(), "网格临时目录创建失败");
            QString source = path(scratch.path(), "surface.ply");
            exportMeshPly(s, source, indices, faces);
            if (osgb)
                writeOsgb(j, scratch.path(), path(folder, "surface.osgb"));
            if (keepPly)
                require(QFile::rename(source, path(folder, "surface.ply")), "保存网格 PLY 失败");
        }
    }
    if (!raster)
        return;
    int edge = j.cfg["tileSize"].toInt();
    auto name = ground ? QString("DEM") : QString("DSM");
    // Reapply concave ROI at pixel centres. Triangulation and gap filling
    // alone may bridge a concavity, even if all sampled points were inside.
    QImage coverage;
    cv::Mat1b outside;
    auto boundary = j.cfg["roi"].toArray();
    if (!ground && boundary.size() >= 3) {
        coverage = QImage(w, h, QImage::Format_Grayscale8);
        require(!coverage.isNull(), "无法创建范围掩膜");
        coverage.fill(0);
        QPolygonF polygon;
        for (auto value : boundary) {
            auto v = vec(value) * s.stats["手动缩放"].toDouble(1.);
            polygon << QPointF((v[0] + s.origin[0] - gt[0]) / gsd, (gt[3] - v[1] - s.origin[1]) / gsd);
        }
        QPainter mask(&coverage);
        mask.setBrush(Qt::white);
        mask.setPen(Qt::NoPen);
        mask.drawPolygon(polygon, Qt::OddEvenFill);
        mask.end();
        outside = cv::Mat(h, w, CV_8U, coverage.bits(), coverage.bytesPerLine()) == 0;
        dsm.setTo(-9999, outside);
    }
    checkStop();
    auto before = ground ? 0 : cv::countNonZero(dsm != -9999);
    fillGaps(dsm, color, std::clamp(j.cfg["fill"].toInt(), 0, 512));
    if (!outside.empty())
        dsm.setTo(-9999, outside);
    if (tin) {
        tinOut.flush();
        require(terrain.commit(), "TIN 写入失败");
        QSaveFile points(path(folder, "grid.csv"));
        require(points.open(QFile::WriteOnly), "无法创建点网格");
        QTextStream csv(&points);
        csv.setRealNumberPrecision(14);
        csv << "X,Y,Z\n";
        double interval = j.cfg["gridStep"].toDouble(1);
        require(interval > 0, "网格间隔须大于零");
        int step = std::clamp(int(std::min(6000., std::round(interval / gsd))), 1, 6000);
        for (int y = 0; y < h; y += step)
            for (int x = 0; x < w; x += step) {
                float z = dsm.at<float>(y, x);
                if (z != -9999)
                    csv << gt[0] + (x + .5) * gsd << "," << gt[3] - (y + .5) * gsd << "," << z << "\n";
            }
        csv.flush();
        require(points.commit(), "点网格保存失败");
    }
    checkStop();
    double gridTime = drawing.nsecsElapsed() * 1e-9;
    auto heights = output(path(folder, name + ".tif"), dsm, gt, crs);
    splitTiff(folder, name, dsm, gt, crs, edge);
    bool overview = visibleMap && scene == 0 && s.unit == "m" && gsd <= 5.;
    if (overview) {
        // Bin valid cell centres in the same projected coordinate system. Do
        // not rescale to an integer image size and change the physical pitch.
        int nx = int(std::ceil(w * gsd / 5.)), ny = int(std::ceil(h * gsd / 5.));
        cv::Mat1f avg(ny, nx, 0.f);
        cv::Mat1i samples(ny, nx, 0);
        for (int y = 0; y < h; y++) {
            int v = std::min(ny - 1, int((y + .5) * gsd / 5.));
            for (int x = 0; x < w; x++) {
                float z = dsm.at<float>(y, x);
                if (z == -9999 || !std::isfinite(z))
                    continue;
                int u = std::min(nx - 1, int((x + .5) * gsd / 5.));
                avg(v, u) += (z - avg(v, u)) / ++samples(v, u);
            }
        }
        avg.setTo(-9999, samples == 0);
        double transform[] = {gt[0], 5., 0., gt[3], 0., -5.};
        output(path(folder, "DSM_5m.tif"), avg, transform, crs);
    }
    if ((ground || !j.cfg["dem"].toBool()) && j.cfg["contour"].toDouble() > 0) {
        QTemporaryDir stage(path(folder, ".contours-XXXXXX"));
        require(stage.isValid(), "无法暂存等高线");
        auto tmp = stage.filePath("contours.geojson");
        auto driver = GetGDALDriverManager()->GetDriverByName("GeoJSON");
        require(driver, "未安装 GeoJSON 驱动");
        DS layerFile(driver->Create(tmp.toUtf8(), 0, 0, 0, GDT_Unknown, nullptr), GDALClose);
        require(bool(layerFile), "无法创建等高线");
        // Millimetre precision in a projected metric CRS, sub-mm in degrees.
        char projected[] = "COORDINATE_PRECISION=4", geographic[] = "COORDINATE_PRECISION=9";
        char *options[] = {crs && crs->IsGeographic() ? geographic : projected, nullptr};
        auto layer = layerFile->CreateLayer("contours", crs, wkbLineString, options);
        OGRFieldDefn z("height", OFTReal);
        require(layer && layer->CreateField(&z) == OGRERR_NONE, "无法创建高程字段");
        const double interval = j.cfg["contour"].toDouble();
        // A single cell with a gross height discontinuity can exceed the
        // contour generator's level limit. Diagnose it before writing gigabytes.
        double maxJump = 0.;
        for (int y = 0; y < dsm.rows; ++y) {
            if (y % 64 == 0)
                checkStop();
            auto a = dsm.ptr<float>(y), b = dsm.ptr<float>(std::max(0, y - 1));
            for (int x = 0; x < dsm.cols; ++x) {
                if (a[x] == -9999)
                    continue;
                for (int k = std::max(0, x - 1); k <= std::min(dsm.cols - 1, x + 1); ++k)
                    if (b[k] != -9999)
                        maxJump = std::max(maxJump, std::abs(double(a[x]) - b[k]));
                if (x && a[x - 1] != -9999)
                    maxJump = std::max(maxJump, std::abs(double(a[x]) - a[x - 1]));
            }
        }
        require(maxJump / interval < 100000.,
                QString("单格高差 %1，等高距 %2，等高线级数过多。请检查异常高程或增大等高距。")
                    .arg(maxJump)
                    .arg(interval));
        struct Context {
            const Job &job;
            double interval;
            int last = -1;
            std::exception_ptr error;
        } context{j, interval, -1, {}};
        // Do not unwind a C++ exception through a GDAL C callback.
        auto report = [](double fraction, const char *, void *data) -> int {
            auto &c = *static_cast<Context *>(data);
            if (c.error || (c.job.stop && c.job.stop->load()))
                return 0;
            int percent = std::clamp(int(100 * fraction), 0, 100);
            if (percent != c.last) {
                c.last = percent;
                try {
                    c.job.progress(97, QString("生成等高线 · %1 m · %2%").arg(c.interval).arg(percent));
                } catch (...) {
                    c.error = std::current_exception();
                    return 0;
                }
            }
            return !(c.job.stop && c.job.stop->load());
        };
        j.progress(97, QString("生成等高线 · %1 m").arg(interval));
        CPLErrorReset();
        auto rc = GDALContourGenerate(heights->GetRasterBand(1), interval, 0, 0, nullptr, 1, -9999,
                                      layer, -1, 0, report, &context);
        layerFile.reset();
        if (context.error)
            std::rethrow_exception(context.error);
        checkStop();
        check(rc);
        require(CPLGetLastErrorType() < CE_Failure && QFileInfo(tmp).size() > 0,
                "等高线写入失败，请检查磁盘空间");
        require(QFile::rename(tmp, path(folder, "contours.geojson")), "无法发布等高线文件");
    }
    if (ground)
        return;
    if (appearance.splat && (!j.cfg.contains("gsDom") || j.cfg["gsProjection"].toBool())) {
        Frame f;
        f.w = w;
        f.h = h;
        f.ortho = true;
        f.axes = M::diag(V(1, -1, -1));
        f.eye = {lo[0], hi[1], hi[2] + span};
        f.focal = 1 / gsd;
        Compute backend(appearance, j.cfg["backend"].toInt());
        auto image = backend.image(appearance, f, j.workers(), V());
        j.progress(95, "DOM 投影 · " + backend.label);
        image.convertTo(color, CV_8U, 255.);
    }
    if (!outside.empty())
        color.setTo(cv::Scalar::all(0), outside);
    if (!j.cfg["projectionSurface"].toBool()) {
        auto valid = dsm != -9999;
        int count = cv::countNonZero(valid),
            total = w * h - (outside.empty() ? 0 : cv::countNonZero(outside));
        QString unit = s.unit;
        Json report{
            {"项目", j.cfg["name"]},
            {"坐标系", s.epsg ? QString("EPSG:%1").arg(s.epsg) +
                                    (s.stats.contains("输出垂直 EPSG")
                                         ? QString(" + %1").arg(s.stats["输出垂直 EPSG"].toInt())
                                         : QString{})
                              : (s.stats.contains("任意坐标系基准") ? QString("任意坐标系")
                                                                    : QString("局部坐标"))},
            {"栅格尺寸 (px)", QString("%1 × %2").arg(w).arg(h)},
            {"分辨率 (" + unit + "/px)", gsd},
            {"场景", visibleMap ? sceneName : QString("正射投影")},
            {"5 m DSM", overview ? "DSM_5m.tif" : "未生成"},
            {"DSM 有效像元", count},
            {"范围内无效像元", total - count},
            {"内部补洞像元", count - before},
            {"DSM 有效覆盖 (%)", 100. * count / std::max(total, 1)},
            {"有效投影面积 (" + unit + "²)", count * gsd * gsd},
            {"最大三角边 (" + unit + ")", limit * gsd},
            {"分幅边长 (px)", edge},
            {"DOM 着色", appearance.splat && (!j.cfg.contains("gsDom") || j.cfg["gsProjection"].toBool())
                             ? "高斯正射"
                             : "三角网插值"}};
        if (count) {
            double min, max;
            cv::minMaxLoc(dsm, &min, &max, nullptr, nullptr, valid);
            report["高程范围 (" + unit + ")"] =
                QString("%1 – %2").arg(min, 0, 'f', 3).arg(max, 0, 'f', 3);
            cv::Scalar mean, sd;
            cv::meanStdDev(dsm, mean, sd, valid);
            report["平均高程 (" + unit + ")"] = mean[0];
            report["高程标准差 (" + unit + ")"] = sd[0];
        }
        for (auto key :
             {"已定位相机", "未定位相机", "重投影 RMS (px)", "检查点 RMS (m)", "控制点 RMS (m)"})
            if (s.stats.contains(key))
                report[key] = s.stats[key];
        report["表面插值 (s)"] = gridTime;
        save(path(folder, "quality-2d.json"), report);
        if (j.cfg["type"].toInt())
            pdfReport(path(folder, "quality-2d.pdf"), report, "二维地图质量报告");
    }
    checkStop();
    output(path(folder, "DOM.tif"), color, gt, crs);
    splitTiff(folder, "DOM", color, gt, crs, edge);
    if (!j.cfg["projectionSurface"].toBool()) {
        auto file = path(folder, "quality-2d.json");
        auto info = load(file);
        info["正射与栅格输出 (s)"] = drawing.nsecsElapsed() * 1e-9 - gridTime;
        save(file, info);
    }
}
void products(const Scene &s, const Scene &appearance, const Job &j, QString folder) {
    if (j.cfg["mesh"].toBool() && j.cfg["dom"].toBool()) {
        Job meshOnly = j;
        meshOnly.cfg["dom"] = false;
        surface(s, appearance, meshOnly, folder, false);
        Job mapOnly = j;
        mapOnly.cfg["mesh"] = false;
        mapOnly.cfg["retain"] = 100;
        surface(s, appearance, mapOnly, folder, false);
    } else
        surface(s, appearance, j, folder, false);
    if (appearance.splat && j.cfg["gsDom"].toBool()) {
        auto sub = path(folder, "3dgs/3dgs_dom_tif");
        require(QDir().mkpath(sub), "高斯正射目录创建失败");
        auto gs = j;
        gs.cfg["dom"] = true;
        gs.cfg["gsProjection"] = true;
        gs.cfg["mesh"] = false;
        gs.cfg["contour"] = 0;
        // The GS orthomosaic must have the same extent with and without
        // other geometry products, including when outliers were discarded.
        surface(appearance, appearance, gs, sub, false);
    }
    if (j.cfg["dem"].toBool()) {
        j.progress(96, "从地面点生成 DEM");
        Scene land;
        land.origin = s.origin;
        land.epsg = s.epsg;
        land.stats = s.stats;
        land.unit = s.unit;
        for (auto &p : s.points)
            if (p.classification == 2)
                land.points.push_back(p);
        require(land.points.size() >= 3, "地面点不足，请修改分类参数");
        surface(land, land, j, folder, true);
    }
}

// Values in each calibration target are measured after the band scale/offset,
// before any user gain. One panel constrains a zero intercept, 2–3 fit an affine map.
Array panelMeans(QString file, const QPolygonF &roi) {
    auto ds = open(file);
    int w = ds->GetRasterXSize(), h = ds->GetRasterYSize();
    require(ds->GetRasterCount() >= 5 && qint64(w) * h <= 36000000, "需要已对齐五波段标定图");
    require(roi.size() >= 3, "请在标定图框选板面");
    vector<cv::Point> boundary;
    for (auto p : roi)
        boundary.emplace_back(qRound(clamp(p.x()) * (w - 1)), qRound(clamp(p.y()) * (h - 1)));
    cv::Mat1b mask(h, w, uchar(0));
    cv::fillPoly(mask, vector<vector<cv::Point>>{boundary}, 255);
    Array out;
    for (int i = 1; i <= 5; i++) {
        auto b = ds->GetRasterBand(i);
        auto values = read(b, w, h);
        auto valid = mask & (values == values);
        require(cv::countNonZero(valid) >= 4, "标定板有效像元不足");
        values.setTo(0, values != values);
        auto v = cv::mean(values, valid)[0] * b->GetScale() + b->GetOffset();
        require(std::isfinite(v) && v > 0, "板面像元均值应为正数");
        out.append(v);
    }
    return out;
}
Array calibration(Array panels) {
    require(!panels.isEmpty() && panels.size() <= 3, "请添加 1–3 组标定板");
    Array result;
    for (int b = 0; b < 5; b++) {
        double sx = 0, sy = 0, sxy = 0, sxx = 0, n = panels.size();
        for (auto item : panels) {
            auto p = item.toObject();
            double x = p["measured"].toArray().at(b).toDouble(),
                   y = p["reflectance"].toArray().at(b).toDouble(-1);
            require(x > 0 && y > 0 && y <= 1, "标定均值须为正，反射率须大于 0 且不超过 1");
            sx += x;
            sy += y;
            sxy += x * y;
            sxx += x * x;
        }
        double det = n * sxx - sx * sx;
        require(n == 1 || det > 1.e-10 * sxx, "多组标定板亮度过于接近");
        double gain = n == 1 ? sy / sx : (n * sxy - sx * sy) / det, bias = (sy - gain * sx) / n;
        require(gain > 0 && std::isfinite(gain + bias), "标定结果无效，请检查波段顺序和反射率");
        result.append(Array{gain, bias});
    }
    return result;
}
// Locate candidate crowns on a projected vegetation index. Non-maximum
// suppression uses map metres, even for rotated or non-square pixels.
Array crowns(QString file, Json plan, bool seeded) {
    auto ds = open(file);
    auto crs = ds->GetSpatialRef();
    double gt[6];
    require(ds->GetRasterCount() == 1 && ds->GetGeoTransform(gt) == CE_None && crs && crs->IsProjected(),
            "请使用已投影的植被指数图");
    int w = ds->GetRasterXSize(), h = ds->GetRasterYSize();
    require(qint64(w) * h <= 36000000, "指数图过大");
    double m = crs->GetLinearUnits(), pixel = m * std::sqrt(std::abs(gt[1] * gt[5] - gt[2] * gt[4]));
    double spacing = plan["treeSpacing"].toDouble(3.), threshold = plan["high"].toDouble(.6);
    require(pixel > 0 && spacing >= pixel && spacing <= 1000, "株距须大于等于像元大小");
    auto edge = plan["field"].toArray();
    require(edge.size() >= 3, "请先画地块");
    vector<cv::Point> poly;
    for (auto a : edge) {
        auto v = vec(a);
        poly.emplace_back(qRound(clamp(v[0]) * (w - 1)), qRound(clamp(v[1]) * (h - 1)));
    }
    cv::Mat1b mask(h, w, uchar(0));
    cv::fillPoly(mask, vector<vector<cv::Point>>{poly}, 255);
    auto world = [&](double x, double y) {
        return QPointF((x * gt[1] + y * gt[2]) * m, (x * gt[4] + y * gt[5]) * m);
    };
    vector<QPointF> seeds;
    for (auto v : plan["marks"].toArray()) {
        auto a = v.toArray();
        int type = a[2].toInt();
        int x = qRound(clamp(a[0].toDouble()) * (w - 1)), y = qRound(clamp(a[1].toDouble()) * (h - 1));
        if (type == 8 && !a.at(4).toBool())
            seeds.push_back(world(x, y));
        if (type == 4 || type == 5 || type == 9 || type == 10 || type == 11)
            cv::circle(mask, {x, y}, std::clamp(qRound(a[3].toDouble() / pixel), 1, 8192), cv::Scalar(0),
                       -1);
    }
    require(!seeded || !seeds.empty(), "半自动模式请先用 Ctrl 加左键在树冠附近标出候选点");
    auto data = read(ds->GetRasterBand(1), w, h);
    mask.setTo(0, (data != data) | (data < threshold));
    if (!cv::countNonZero(mask))
        return {};
    cv::Mat1f dist;
    cv::distanceTransform(mask, dist, cv::DIST_L2, 5);
    cv::Mat1f maximum;
    int radius = std::clamp(int(.25 * spacing / pixel), 1, 64);
    cv::dilate(dist, maximum,
               cv::getStructuringElement(cv::MORPH_RECT, {2 * radius + 1, 2 * radius + 1}));
    vector<std::pair<float, int>> peaks;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            float d = dist(y, x);
            if (!mask(y, x) || d < 1.3 || d < maximum(y, x) || d * pixel > spacing * 1.35)
                continue;
            require(peaks.size() < 250000, "候选范围过大，请缩小地块或提高阈值");
            peaks.emplace_back(-d, y * w + x);
        }
    std::sort(peaks.begin(), peaks.end());
    using Cell = std::pair<qint64, qint64>;
    std::map<Cell, vector<QPointF>> occupied;
    Array result;
    for (auto [d, index] : peaks) {
        int x = index % w, y = index / w;
        auto pos = world(x, y);
        auto i = qint64(std::floor(pos.x() / spacing)), j = qint64(std::floor(pos.y() / spacing));
        bool tooClose = false;
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy) {
                auto it = occupied.find({i + dx, j + dy});
                if (it != occupied.end())
                    for (auto &p : it->second)
                        tooClose |= QLineF(p, pos).length() < spacing;
            }
        if (tooClose)
            continue;
        if (seeded) {
            auto found = std::find_if(seeds.begin(), seeds.end(), [&](QPointF p) {
                return QLineF(p, pos).length() <= spacing * .65;
            });
            if (found == seeds.end())
                continue;
            seeds.erase(found);
        }
        occupied[{i, j}].push_back(pos);
        require(result.size() < 20000, "单次识别过多，请分地块处理");
        result.append(
            Array{double(x) / std::max(1, w - 1), double(y) / std::max(1, h - 1), 8, -d * pixel, true});
    }
    return result;
}
QImage coverPreview(const QString &folder) {
    auto ds = open(path(folder, "landcover.tif"));
    double scale = std::min(1., 2000. / std::max(ds->GetRasterXSize(), ds->GetRasterYSize()));
    int w = std::max(1, qRound(scale * ds->GetRasterXSize())),
        h = std::max(1, qRound(scale * ds->GetRasterYSize()));
    cv::Mat1f land = read(ds->GetRasterBand(1), w, h);
    QImage image(w, h, QImage::Format_ARGB32);
    const QRgb palette[] = {0, 0xffe4e089, 0xff419b58, 0xffd64a35, 0xffa28064, 0xff237feb, 0xffe24926};
    for (int y = 0; y < h; ++y) {
        auto out = reinterpret_cast<QRgb *>(image.scanLine(y));
        for (int x = 0; x < w; ++x) {
            auto v = land(y, x);
            out[x] = v >= 1 && v <= 6 ? palette[int(v)] : 0;
        }
    }
    return image;
}

// A* on the permitted dose grid, bounded by a physical diversion budget.
// Connect centres only through traversable cells. Recheck the continuous
// endpoints and each shortcut with the same supercover as straight transfers.
template <class Inside, class Clear, class Metric>
static vector<QPointF> bypass(QPointF a, QPointF b, int width, double limit, Inside inside, Clear clear,
                              Metric distance, int &remaining) {
    if (distance(b - a) > limit || remaining <= 0)
        return {};
    auto code = [width](QPointF p) { return int(std::floor(p.y())) * width + int(std::floor(p.x())); };
    auto centre = [width](int i) { return QPointF(i % width + .5, i / width + .5); };
    const int first = code(a), last = code(b);
    if (!clear(a, centre(first)) || !clear(centre(last), b))
        return {};
    struct State {
        double cost;
        int prev;
        bool used;
    };
    std::unordered_map<int, State> states;
    using Key = std::pair<double, int>;
    std::priority_queue<Key, vector<Key>, std::greater<Key>> queue;
    states[first] = {0, -1, false};
    queue.emplace(0., first);
    while (!queue.empty() && remaining > 0 && states.size() < 120000) {
        int i = queue.top().second;
        queue.pop();
        if (states.at(i).used)
            continue;
        states.at(i).used = true;
        --remaining;
        double cost = states.at(i).cost;
        if (i == last) {
            vector<QPointF> raw{b};
            for (int id = last; id >= 0; id = states.at(id).prev)
                raw.push_back(centre(id));
            raw.push_back(a);
            std::reverse(raw.begin(), raw.end());
            vector<QPointF> path{a};
            double length = 0;
            for (size_t from = 0; from + 1 < raw.size();) {
                size_t to = std::min(from + 96, raw.size() - 1);
                while (to > from && !clear(raw[from], raw[to]))
                    --to;
                if (to == from)
                    return {};
                length += distance(raw[to] - raw[from]);
                if (length > limit)
                    return {};
                if (path.back() != raw[to])
                    path.push_back(raw[to]);
                from = to;
            }
            return path;
        }
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                int x = i % width + dx, y = i / width + dy;
                if ((!dx && !dy) || !inside(x, y))
                    continue;
                if (dx && dy && (!inside(x - dx, y) || !inside(x, y - dy)))
                    continue;
                int j = y * width + x;
                double g = cost + distance(QPointF(dx, dy));
                double f = g + distance(centre(last) - centre(j));
                if (f > limit)
                    continue;
                auto it = states.find(j);
                if (it != states.end() && (it->second.used || it->second.cost <= g))
                    continue;
                states[j] = {g, i, false};
                queue.emplace(f, j);
            }
    }
    return {};
}
Json prescription(QString file, Json plan, QString folder) {
    auto ds = open(file);
    auto crs = ds->GetSpatialRef();
    double gt[6];
    require(ds->GetRasterCount() == 1 && ds->GetGeoTransform(gt) == CE_None && crs && crs->IsProjected(),
            "请使用投影坐标系的单波段指数图");
    double m = crs->GetLinearUnits(), area = std::abs(gt[1] * gt[5] - gt[2] * gt[4]) * m * m;
    require(area > 0, "地理变换无效");
    int w = ds->GetRasterXSize(), h = ds->GetRasterYSize();
    require(qint64(w) * h <= 36000000, "处方图输入过大");
    cv::Mat1f data = read(ds->GetRasterBand(1), w, h), rates(h, w, -9999.f);
    cv::Mat1b mask(h, w, uchar(0));
    auto edge = plan["field"].toArray();
    require(edge.size() >= 3, "请先绘制地块边界");
    vector<cv::Point> polygon;
    for (auto v : edge) {
        V p = vec(v);
        polygon.emplace_back(qRound(clamp(p[0]) * (w - 1)), qRound(clamp(p[1]) * (h - 1)));
    }
    cv::fillPoly(mask, vector<vector<cv::Point>>{polygon}, 255);
    cv::Mat1b group(h, w, uchar(0));
    double lo = plan["low"].toDouble(), hi = plan["high"].toDouble(), span = plan["width"].toDouble();
    require(lo < hi && span > 0, "阈值或行距无效");
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            float v = data(y, x);
            if (!mask(y, x) || !std::isfinite(v))
                continue;
            group(y, x) = v < lo ? 1 : v > hi ? 3 : 2;
        }
    // Keep the original growth classes separate from the operator's land-cover edits.
    cv::Mat1b cover(h, w, uchar(0));
    cover.setTo(1, group > 0);
    // Candidate labels are opt-in. NDWI (green, NIR) is the negative
    // of GNDVI. An optional nDSM is height above ground, not raw elevation.
    bool detect = plan["detectCover"].toBool();
    if (detect) {
        auto sameGrid = [&](QString file) {
            auto src = open(file);
            double tr[6];
            require(src->GetRasterCount() == 1 && src->GetRasterXSize() == w &&
                        src->GetRasterYSize() == h && src->GetSpatialRef() &&
                        crs->IsSame(src->GetSpatialRef()) && src->GetGeoTransform(tr) == CE_None,
                    "地物识别需要与指数图同网格、同投影的单波段文件");
            for (int k = 0; k < 6; ++k)
                require(std::abs(tr[k] - gt[k]) < 1.e-7, "地物识别输入像元不对齐");
            return read(src->GetRasterBand(1), w, h);
        };
        cv::Mat1f ndvi = sameGrid(path(QFileInfo(file).absolutePath(), "NDVI.tif"));
        cv::Mat1f gndvi = sameGrid(path(QFileInfo(file).absolutePath(), "GNDVI.tif"));
        cv::Mat1f height;
        auto surface = plan["aboveGround"].toString();
        if (!surface.isEmpty())
            height = sameGrid(surface);
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                if (!cover(y, x))
                    continue;
                auto veg = ndvi(y, x), green = gndvi(y, x);
                if (!std::isfinite(veg) || !std::isfinite(green) || std::abs(veg) > 1 ||
                    std::abs(green) > 1 || (!height.empty() && !std::isfinite(height(y, x)))) {
                    cover(y, x) = group(y, x) = 0;
                } else if (!height.empty() && height(y, x) >= 2) {
                    if (veg >= .35)
                        cover(y, x) = 2;
                    else {
                        cover(y, x) = 3;
                        group(y, x) = 5;
                    }
                } else if (veg <= 0 && green < -.15) {
                    cover(y, x) = 5;
                    group(y, x) = 4;
                }
            }
    }
    auto automatic = group.clone();
    auto initialCover = cover.clone();
    for (auto mark : plan["marks"].toArray()) {
        auto a = mark.toArray();
        int code = a.at(2).toInt();
        require(code >= 1 && code <= 11, "地物类型无效");
        int x = qRound(clamp(a.at(0).toDouble()) * (w - 1)),
            y = qRound(clamp(a.at(1).toDouble()) * (h - 1));
        int radius = std::clamp(qRound(a.at(3).toDouble() / std::sqrt(area)), 1, 8192);
        if (code == 6)
            continue; // calibration only
        // 1..3 are legacy manual growth values. 4/5 water/buildings, 7 farm,
        // 8 fruit, 9 bare ground, 10 poles, 11 erase correction.
        int coverCode = code <= 3 || code == 7 ? 1
                        : code == 8            ? 2
                        : code == 5            ? 3
                        : code == 9            ? 4
                        : code == 4            ? 5
                        : code == 10           ? 6
                                               : 1;
        for (int py = std::max(0, y - radius); py <= std::min(h - 1, y + radius); ++py)
            for (int px = std::max(0, x - radius); px <= std::min(w - 1, x + radius); ++px) {
                if ((px - x) * (px - x) + (py - y) * (py - y) > radius * radius || !automatic(py, px))
                    continue;
                if (code == 11) {
                    group(py, px) = automatic(py, px);
                    cover(py, px) = initialCover(py, px);
                    continue;
                }
                cover(py, px) = coverCode;
                group(py, px) = code <= 3        ? code
                                : coverCode <= 2 ? (data(py, px) < lo   ? 1
                                                    : data(py, px) > hi ? 3
                                                                        : 2)
                                : coverCode == 5 ? 4
                                                 : 5;
            }
    }
    int counts[6] = {};
    double total = 0;
    auto doses = plan["doses"].toArray();
    require(doses.size() == 3, "请配置三档用量");
    for (auto d : doses)
        require(d.toDouble(-1) >= 0, "用量不能为负");
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            int k = group(y, x);
            if (!mask(y, x) || !std::isfinite(data(y, x)) || k < 1) {
                group(y, x) = 0;
                continue;
            }
            if (k > 3)
                continue;
            rates(y, x) = float(doses[k - 1].toDouble());
            total += rates(y, x) * area / 10000.;
            counts[k]++;
        }
    int valid = counts[1] + counts[2] + counts[3];
    require(valid > 0, "地块内没有有效像元");
    bool kg = plan["unit"].toString() == "kg";
    Json report{{"有效面积 (m²)", valid * area},
                {kg ? "估算总量 (kg)" : "估算总量 (L)", total},
                {"弱长势 (m²)", counts[1] * area},
                {"一般 (m²)", counts[2] * area},
                {"优长势 (m²)", counts[3] * area}};
    if (detect) {
        report["水面面积 (m²)"] = cv::countNonZero(cover == 5) * area;
        report["树冠面积 (m²)"] = cv::countNonZero(cover == 2) * area;
        report["障碍面积 (m²)"] = cv::countNonZero((cover == 3) | (cover == 6)) * area;
    }
    if (folder.isEmpty())
        return report;
    require(QDir().mkpath(folder), "无法创建处方目录");
    output(path(folder, kg ? "dose_kg_per_ha.tif" : "dose_L_per_ha.tif"), rates, gt, crs);
    cv::Mat land;
    cover.convertTo(land, CV_32F);
    land.setTo(-9999, cover == 0);
    output(path(folder, "landcover.tif"), land, gt, crs);
    cv::Mat classes;
    group.convertTo(classes, CV_32F);
    classes.setTo(-9999, group == 0);
    output(path(folder, "zones.tif"), classes, gt, crs);
    if (plan["routes"].toBool(true)) {
        if (plan["orchard"].toInt() > 0) {
            QSaveFile dest(path(folder, "tree-centres.csv"));
            require(dest.open(QIODevice::WriteOnly), "不能保存树心");
            QTextStream rows(&dest);
            rows.setRealNumberPrecision(16);
            rows << "id,x,y,crown_radius_m,index,rate_per_ha,relative_height_m\n";
            int count = 0;
            Array centers;
            std::set<std::pair<int, int>> taken;
            for (auto item : plan["marks"].toArray()) {
                auto a = item.toArray();
                if (a[2].toInt() != 8)
                    continue;
                int x = qRound(clamp(a[0].toDouble()) * (w - 1)),
                    y = qRound(clamp(a[1].toDouble()) * (h - 1));
                if (cover(y, x) != 2 || rates(y, x) <= 0 || !taken.emplace(x, y).second)
                    continue;
                rows << ++count << ',' << gt[0] + gt[1] * (x + .5) + gt[2] * (y + .5) << ','
                     << gt[3] + gt[4] * (x + .5) + gt[5] * (y + .5) << ',' << a[3].toDouble() << ','
                     << data(y, x) << ',' << rates(y, x) << ',' << plan["height"].toDouble() << '\n';
                centers.append(a);
            }
            require(count > 0, "没有可用树心，请检查标注及用量");
            rows.flush();
            require(rows.status() == QTextStream::Ok && dest.commit(), "树心保存失败");
            report["有效作业树心"] = count;
            Array segments;
            int mode = plan["orchard"].toInt();
            if (mode >= 4) {
                require(centers.size() >= 2, "连续作业至少需要两个树心");
                double rad = plan["angle"].toDouble() * CV_PI / 180., cs = std::cos(rad),
                       sn = std::sin(rad);
                double spacing = plan["width"].toDouble(5);
                require(spacing > 0 && spacing <= 10000, "航线宽度无效");
                struct Tree {
                    cv::Point pixel;
                    double u, v;
                    long long row;
                };
                vector<Tree> trees;
                double vMin = INFINITY;
                for (auto item : centers) {
                    auto a = item.toArray();
                    int x = qRound(a[0].toDouble() * (w - 1)), y = qRound(a[1].toDouble() * (h - 1));
                    double dx = m * (x * gt[1] + y * gt[2]), dy = m * (x * gt[4] + y * gt[5]);
                    trees.push_back({{x, y}, dx * cs + dy * sn, -dx * sn + dy * cs, 0});
                    vMin = std::min(vMin, trees.back().v);
                }
                // In manual mode the sequence is the marking order. In automatic
                // and assisted modes alternate along parallel rows in map metres.
                if (mode != 6) {
                    for (auto &tree : trees)
                        tree.row = std::llround((tree.v - vMin) / spacing);
                    std::stable_sort(trees.begin(), trees.end(), [](auto &a, auto &b) {
                        if (a.row != b.row)
                            return a.row < b.row;
                        return (a.row % 2) ? a.u > b.u : a.u < b.u;
                    });
                }
                cv::Mat1b forbidden = rates <= 0;
                if (plan["avoid"].toBool()) {
                    cv::Mat1b obstacles = (cover == 3) | (cover == 6);
                    int r = std::clamp(qRound(spacing * .5 / std::sqrt(area)), 1, 512);
                    cv::dilate(obstacles, obstacles,
                               cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * r + 1, 2 * r + 1}));
                    forbidden |= obstacles;
                }
                auto dem = plan["heightMap"].toString();
                cv::Mat1f elevation;
                double inv[6] = {};
                if (!dem.isEmpty()) {
                    auto src = open(dem);
                    double tr[6];
                    require(src->GetRasterCount() == 1 && src->GetSpatialRef() &&
                                crs->IsSame(src->GetSpatialRef()) &&
                                src->GetGeoTransform(tr) == CE_None && GDALInvGeoTransform(tr, inv) &&
                                qint64(src->GetRasterXSize()) * src->GetRasterYSize() <= 36000000,
                            "需要同水平坐标系的单波段 DSM，单位米，最多 3600 万像素");
                    elevation =
                        read(src->GetRasterBand(1), src->GetRasterXSize(), src->GetRasterYSize());
                }
                QSaveFile routes(path(folder, "orchard-draft.csv"));
                require(routes.open(QIODevice::WriteOnly), "无法创建果树规划草稿");
                QTextStream out(&routes);
                out.setRealNumberPrecision(16);
                out << "part,order,x,y,relative_m,surface_m,draft_z_m,rate_per_ha,unit\n";
                double relative = plan["height"].toDouble(3.);
                require(relative > 0, "相对高度须大于零");
                int part = 0, order = 0, nodes = 0;
                auto emitVertex = [&](cv::Point p) {
                    double x = gt[0] + gt[1] * (p.x + .5) + gt[2] * (p.y + .5),
                           y = gt[3] + gt[4] * (p.x + .5) + gt[5] * (p.y + .5);
                    require(++nodes <= 2000000, "草稿节点过多，缩小地块范围");
                    out << part << ',' << ++order << ',' << x << ',' << y << ',' << relative << ',';
                    if (!elevation.empty()) {
                        double col = inv[0] + inv[1] * x + inv[2] * y,
                               row = inv[3] + inv[4] * x + inv[5] * y;
                        require(col >= 0 && row >= 0 && col < elevation.cols && row < elevation.rows &&
                                    std::isfinite(elevation(int(row), int(col))),
                                "DSM 未覆盖路径，无法生成三维草稿");
                        double z = elevation(int(row), int(col));
                        out << z << ',' << z + relative;
                    } else
                        out << ',';
                    out << ',' << rates(p) << ',' << (kg ? "kg" : "L") << "\n";
                };
                for (size_t i = 0; i < trees.size(); i++) {
                    auto end = trees[i].pixel;
                    require(!forbidden(end), "树心落入障碍物缓冲范围，请修正");
                    auto start = i ? trees[i - 1].pixel : end;
                    bool connected = i && (mode == 6 || trees[i - 1].row == trees[i].row);
                    cv::LineIterator line(forbidden, start, end, 4);
                    for (int k = 0; k < line.count && connected; k++, ++line)
                        if (forbidden(line.pos()))
                            connected = false;
                    if (!connected) {
                        ++part;
                        order = 0;
                        emitVertex(end);
                        continue;
                    }
                    cv::LineIterator samples(forbidden, start, end, 4);
                    ++samples;
                    for (int k = 1; k < samples.count; k++, ++samples)
                        emitVertex(samples.pos());
                    segments.append(Array{(start.x + .5) / w, (start.y + .5) / h, (end.x + .5) / w,
                                          (end.y + .5) / h});
                }
                out.flush();
                require(out.status() == QTextStream::Ok && routes.commit(), "果树草稿写入失败");
                report["果树规划分段"] = part;
                report["树心连接段"] = segments.size();
                report["果树草稿节点"] = nodes;
                report["三维草稿"] = !elevation.empty();
                report["草稿说明"] =
                    "按栅格检查地块与掩膜，分段之间不连线。未校核飞行器、净空或转弯，不用于直接执行。";
            }
            save(path(folder, "overlay.json"), {{"trees", centers}, {"segments", segments}});
        } else {
            // Lay out parallel passes in projected metres. Invert the full affine
            // transform for sampling, including rotated grids and unequal pixel axes.
            double inverse[6];
            require(GDALInvGeoTransform(gt, inverse), "栅格变换不可逆");
            const bool north = plan["northBearing"].toBool();
            double azimuth = plan["angle"].toDouble();
            double a = (north ? 90. - azimuth : azimuth) * CV_PI / 180., cs = std::cos(a),
                   sn = std::sin(a);
            report["北向顺时针角度"] = north ? azimuth : 90. - azimuth;
            double x0 = INFINITY, x1 = -INFINITY, y0 = INFINITY, y1 = -INFINITY;
            for (double x : {0., double(w)})
                for (double y : {0., double(h)}) {
                    double X = (x * gt[1] + y * gt[2]) * m, Y = (x * gt[4] + y * gt[5]) * m;
                    double u = X * cs + Y * sn, v = Y * cs - X * sn;
                    x0 = std::min(x0, u);
                    x1 = std::max(x1, u);
                    y0 = std::min(y0, v);
                    y1 = std::max(y1, v);
                }
            cv::Mat1b blocked;
            if (plan["avoid"].toBool()) {
                cv::Mat1b obstacles = (cover == 3) | (cover == 6);
                int r = std::clamp(qRound(span * .5 / std::sqrt(area)), 1, 512);
                cv::dilate(obstacles, blocked,
                           cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * r + 1, 2 * r + 1}));
            }
            double step =
                .48 * m /
                std::max(std::hypot(inverse[1], inverse[2]), std::hypot(inverse[4], inverse[5]));
            int linesCount = int(std::clamp(std::ceil((y1 - y0) / span), 1., 100001.));
            require(linesCount <= 100000 && linesCount * (x1 - x0) / step < 1.e8,
                    "航线过密，请增大航线宽度或缩小范围");
            QSaveFile lines(path(folder, "strips.csv"));
            require(lines.open(QFile::WriteOnly), "无法保存作业条带");
            QTextStream t(&lines);
            t.setRealNumberPrecision(15);
            t << "segment,from_x,from_y,to_x,to_y," << (kg ? "kg" : "litres")
              << "_per_hectare,relative_height_m,pass_id,part\n";
            int id = 0, part = 0;
            Array segments;
            const bool join = plan["joinPasses"].toBool();
            QSaveFile links(path(folder, "transfers.csv"));
            if (join)
                require(links.open(QFile::WriteOnly), "无法创建接驳明细");
            QTextStream transfer(&links);
            transfer.setRealNumberPrecision(15);
            if (join)
                transfer << "from_part,to_part,from_x,from_y,to_x,to_y,relative_height_m,rate_ha\n";
            int linked = 0, legs = 0, detours = 0, remaining = 2000000, previousLine = -2;
            bool reroute = plan["detour"].toBool(false) && plan["avoid"].toBool();
            auto distance = [&](QPointF p) {
                return m * std::hypot(gt[1] * p.x() + gt[2] * p.y(), gt[4] * p.x() + gt[5] * p.y());
            };
            QSaveFile pathFile(path(folder, "flight-path.csv"));
            require(pathFile.open(QIODevice::WriteOnly), "无法保存作业路径");
            QTextStream route(&pathFile);
            route.setRealNumberPrecision(15);
            route << "group,leg,from_x,from_y,to_x,to_y,relative_m,rate_ha,metres,mode\n";
            int ordinal = 0;
            double work = 0, transit = 0;
            auto addLeg = [&](QPointF a, QPointF b, int group, double amount) {
                double length = distance(b - a);
                if (length < 1.e-8)
                    return;
                require(ordinal < 2000000, "作业路径过长，请缩小范围");
                route << group << ',' << ++ordinal;
                for (auto p : {a, b})
                    route << ',' << gt[0] + gt[1] * p.x() + gt[2] * p.y() << ','
                          << gt[3] + gt[4] * p.x() + gt[5] * p.y();
                route << ',' << plan["height"].toDouble(3) << ',' << amount << ',' << length << ','
                      << (amount > 0 ? "apply" : "off") << "\n";
                if (amount > 0)
                    work += length;
                else
                    transit += length;
            };
            QPointF previousEnd;
            int previousPart = 0;
            auto inside = [&](int x, int y) {
                return x >= 0 && x < w && y >= 0 && y < h && rates(y, x) > 0 &&
                       (blocked.empty() || !blocked(y, x));
            };
            // Supercover traversal: test every cell crossed by a transfer,
            // including both neighbours when the line crosses a corner.
            auto canConnect = [&](QPointF a, QPointF b) {
                auto diff = b - a;
                double dx = diff.x(), dy = diff.y();
                if (!std::isfinite(dx + dy))
                    return false;
                int x = int(std::floor(a.x())), y = int(std::floor(a.y()));
                const int ex = int(std::floor(b.x())), ey = int(std::floor(b.y()));
                int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
                while (inside(x, y)) {
                    if (x == ex && y == ey)
                        return true;
                    double tx = x == ex ? INFINITY : (x + (sx > 0) - a.x()) / dx;
                    double ty = y == ey ? INFINITY : (y + (sy > 0) - a.y()) / dy;
                    if (std::abs(tx - ty) < 1e-10) {
                        if (!inside(x + sx, y) || !inside(x, y + sy))
                            return false;
                        x += sx;
                        y += sy;
                    } else if (tx < ty)
                        x += sx;
                    else
                        y += sy;
                }
                return false;
            };
            double height = plan["height"].toDouble(3);
            require(height > 0, "相对作物高度须为正数");
            for (int line = 0; line < linesCount; ++line) {
                double v = (y0 + y1) * .5 + (line - (linesCount - 1) * .5) * span;
                float active = 0;
                QPointF first, last;
                auto finish = [&] {
                    if (active <= 0)
                        return;
                    require(id < 2000000, "用量分段过多，请缩小地块或降低处方分辨率");
                    if (join && previousLine >= 0 && previousPart != part) {
                        vector<QPointF> via;
                        if (previousLine == line - 1 && distance(first - previousEnd) <= 1.5 * span &&
                            canConnect(previousEnd, first))
                            via = {previousEnd, first};
                        else if (reroute && line - previousLine <= 2)
                            via = bypass(previousEnd, first, w, 10 * span, inside, canConnect, distance,
                                         remaining);
                        if (via.size() > 1) {
                            ++linked;
                            if (via.size() > 2)
                                ++detours;
                            for (size_t k = 1; k < via.size(); ++k) {
                                ++legs;
                                transfer << part - 1 << ',' << part;
                                Array link;
                                for (auto p : {via[k - 1], via[k]}) {
                                    transfer << ',' << gt[0] + gt[1] * p.x() + gt[2] * p.y() << ','
                                             << gt[3] + gt[4] * p.x() + gt[5] * p.y();
                                    link.append(p.x() / w);
                                    link.append(p.y() / h);
                                }
                                transfer << ',' << height << ",0\n";
                                addLeg(via[k - 1], via[k], part - linked, 0);
                                link.append(true);
                                if (segments.size() < 50000)
                                    segments.append(link);
                            }
                        }
                    }
                    addLeg(first, last, part - linked, active);
                    previousPart = part;
                    previousLine = line;
                    previousEnd = last;
                    t << ++id;
                    Array segment;
                    for (auto p : {first, last}) {
                        t << ',' << gt[0] + gt[1] * p.x() + gt[2] * p.y() << ','
                          << gt[3] + gt[4] * p.x() + gt[5] * p.y();
                        segment.append(p.x() / w);
                        segment.append(p.y() / h);
                    }
                    t << ',' << active << ',' << height << ',' << line + 1 << ',' << part << "\n";
                    if (id <= 50000)
                        segments.append(segment);
                };
                for (double offset = step * .5; offset < x1 - x0; offset += step) {
                    double u = line % 2 ? x1 - offset : x0 + offset;
                    double X = (u * cs - v * sn) / m, Y = (u * sn + v * cs) / m;
                    QPointF pos(inverse[1] * X + inverse[2] * Y, inverse[4] * X + inverse[5] * Y);
                    int x = int(std::floor(pos.x())), y = int(std::floor(pos.y()));
                    float rate =
                        x >= 0 && x < w && y >= 0 && y < h && (blocked.empty() || !blocked(y, x))
                            ? rates(y, x)
                            : 0;
                    if (rate <= 0)
                        rate = 0;
                    if (active > 0 && rate > 0 && !canConnect(last, pos)) {
                        finish();
                        active = 0;
                    }
                    if (rate != active) {
                        // Keep adjacent dose classes on the same pass connected.
                        // Never bridge excluded areas or connect different passes.
                        QPointF boundary = pos;
                        if (active > 0 && rate > 0) {
                            boundary = (last + pos) * .5;
                            last = boundary;
                        }
                        if (active <= 0 && rate > 0)
                            ++part;
                        finish();
                        active = rate;
                        first = boundary;
                    }
                    last = pos;
                }
                finish();
            }
            t.flush();
            require(t.status() == QTextStream::Ok && lines.commit(), "条带文件写入失败");
            route.flush();
            require(route.status() == QTextStream::Ok && pathFile.commit(), "作业路径写入失败");
            report["独立作业条带"] = id;
            report["喷洒长度 (m)"] = work;
            report["停喷长度 (m)"] = transit;
            report["绕行次数"] = detours;
            report["作业路径段"] = ordinal;
            report["作业分段"] = part;
            if (join) {
                transfer.flush();
                require(transfer.status() == QTextStream::Ok && links.commit(), "接驳明细写入失败");
                report["停喷接驳段"] = legs;
                report["已接通分段"] = linked;
                report["未连接区段组"] = part - linked;
            }
            report["草稿说明"] =
                join ? "转移期间停喷并逐格检查。不同组之间不连接，未核查转弯动力学与净空。"
                     : "同一作业分段内用量可变。不同分段不连接，未检查转弯、净空或设备约束。";
            save(path(folder, "overlay.json"), {{"segments", segments}});
        }
    }
    save(path(folder, "plan.json"), plan);
    save(path(folder, "summary.json"), report);
    return report;
}

// Multiple overlapping radiometric exposures. Only the feature-matching
// proxies are normalized to 8 bits. All radiometry comes from the source TIFFs.
// Group already co-registered, single-band images by exposure. The green
// filename is the stable reference across the AT and orthomosaic stages.
static QMap<QString, QStringList> exposureSets(const QStringList &files, bool four) {
    QMap<QString, QStringList> groups;
    QRegularExpression tail("^(.+?)[_-](?:MS[_-])?(BLUE|B|GREEN|G|RED|R|RE|RED[_-]?EDGE|NIR)$",
                            QRegularExpression::CaseInsensitiveOption);
    for (auto &file : files) {
        QFileInfo info(file);
        auto match = tail.match(info.completeBaseName());
        require(match.hasMatch(),
                "多次曝光的单波段影像需以 _B、_G、_R、_RE、_NIR 命名，检查 " + info.fileName());
        QString key = path(info.absolutePath(), match.captured(1));
        auto suffix = match.captured(2).toUpper();
        int k = suffix == "B" || suffix == "BLUE"    ? 0
                : suffix == "G" || suffix == "GREEN" ? 1
                : suffix == "RED" || suffix == "R"   ? 2
                : suffix == "NIR"                    ? 4
                                                     : 3;
        auto &set = groups[key];
        if (set.isEmpty())
            set = QStringList{"", "", "", "", ""};
        require(set[k].isEmpty(), "同一曝光存在重复波段 " + key);
        set[k] = file;
    }
    QMap<QString, QStringList> result;
    for (auto it = groups.cbegin(); it != groups.cend(); ++it) {
        auto &set = it.value();
        require(!four || set[0].isEmpty(), "四波段模式不应混入蓝波段，请核对相机配置");
        for (int k = four ? 1 : 0; k < 5; ++k)
            require(!set[k].isEmpty(),
                    it.key() + " 缺少 " + QStringList{"蓝", "绿", "红", "红边", "近红外"}[k] + " 波段");
        auto ref = open(set[1]);
        double gt[6];
        bool geo = ref->GetGeoTransform(gt) == CE_None;
        for (auto &name : set) {
            if (name.isEmpty())
                continue;
            auto ds = open(name);
            require(ds->GetRasterCount() == 1 && ds->GetRasterXSize() == ref->GetRasterXSize() &&
                        ds->GetRasterYSize() == ref->GetRasterYSize(),
                    "单波段影像尺寸或通道不一致 " + name);
            auto s = ds->GetSpatialRef(), r = ref->GetSpatialRef();
            double other[6];
            require((s && r ? s->IsSame(r) : s == r) && (ds->GetGeoTransform(other) == CE_None) == geo,
                    "曝光坐标系或仿射信息不同 " + name);
            if (geo)
                for (int i = 0; i < 6; i++)
                    require(std::abs(other[i] - gt[i]) < 1.e-8, "曝光像素网格不同 " + name);
        }
        result[set[1]] = four ? set.mid(1) : set;
    }
    return result;
}
// Use gradient magnitude so reversed reflectance contrast between red and
// infrared does not reverse the correlation peak. Never modify source rasters.
static cv::Mat spectralEdges(cv::Mat pixels) {
    double scale = std::min(1., 1600. / std::max(pixels.cols, pixels.rows));
    cv::Mat f;
    if (scale < 1)
        cv::resize(pixels, f, {}, scale, scale, cv::INTER_AREA);
    else
        f = pixels.clone();
    require(std::min(f.cols, f.rows) >= 48, "通道配准至少需要 48 像素的短边");
    cv::patchNaNs(f, float(cv::mean(f, f == f)[0]));
    cv::Mat dx, dy;
    cv::Sobel(f, dx, CV_32F, 1, 0);
    cv::Sobel(f, dy, CV_32F, 0, 1);
    cv::magnitude(dx, dy, f);
    cv::Scalar mean, sigma;
    cv::meanStdDev(f, mean, sigma);
    require(std::isfinite(sigma[0]) && sigma[0] > 1.e-9, "波段纹理过少，无法可靠配准");
    return (f - mean[0]) / sigma[0];
}
static void alignChannel(cv::Mat &pixels, const cv::Mat &reference, Array &report, int index) {
    auto edges = spectralEdges(pixels);
    cv::Mat window;
    cv::createHanningWindow(window, edges.size(), CV_32F);
    double confidence;
    auto d = cv::phaseCorrelate(reference.clone(), edges.clone(), window, &confidence);
    require(confidence > .12 && std::abs(d.x) < edges.cols * .1 && std::abs(d.y) < edges.rows * .1,
            QString("第 %1 波段配准不可靠，请检查通道匹配与拍摄重叠").arg(index));
    auto transform = [](cv::Point2d p) { return cv::Matx23d(1, 0, p.x, 0, 1, p.y); };
    cv::Mat warped;
    cv::warpAffine(edges, warped, transform(d), edges.size(), cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
    double score = reference.dot(warped) / edges.total();
    double before = reference.dot(edges) / edges.total();
    require(score > .15 && score + .02 >= before, "平移后通道相关性不足，请检查波段配准");
    d.x *= double(pixels.cols) / edges.cols;
    d.y *= double(pixels.rows) / edges.rows;
    if (std::hypot(d.x, d.y) < .12 || before > score)
        d = {};
    if (d.x != 0 || d.y != 0) {
        cv::warpAffine(pixels, warped, transform(d), pixels.size(),
                       cv::INTER_LINEAR | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT, cv::Scalar(NAN));
        pixels = warped;
    }
    report.append(Json{{"band", index},
                       {"dx", d.x},
                       {"dy", d.y},
                       {"response", confidence},
                       {"before", before},
                       {"after", d.x == 0 && d.y == 0 ? before : score}});
}
// The pair must already be pixel-registered by the operator. Never rescale an
// arbitrary visible image to match IR. Use precisely the IR projection and mask.
static cv::Mat pairedRgb(const Json &cfg, const QString &ir, int w, int h) {
    auto file = cfg["visiblePairs"].toObject().value(ir).toString();
    if (file.isEmpty())
        return {};
    auto ds = open(file);
    require(ds->GetRasterXSize() == w && ds->GetRasterYSize() == h && ds->GetRasterCount() >= 3 &&
                ds->GetRasterBand(1)->GetRasterDataType() == GDT_Byte,
            "可见光配对需要原始同尺寸的 8 位 RGB 文件，请重新配对 " + file);
    cv::Mat img(h, w, CV_8UC3);
    check(ds->RasterIO(GF_Read, 0, 0, w, h, img.data, w, h, GDT_Byte, 3, nullptr, 3, img.step, 1,
                       nullptr));
    return img;
}
QSize checkThermal(QString file) {
    auto ds = thermalInput(file);
    return {ds->GetRasterXSize(), ds->GetRasterYSize()};
}
Json rasterFlight(const Job &job, QString folder) {
    auto files = job.photos();
    int bands = job.cfg["type"].toInt() == 2 ? (job.cfg["fourBands"].toBool() ? 4 : 5) : 1;
    QMap<QString, QStringList> sets;
    if (bands >= 4 && !files.isEmpty() && open(files.front())->GetRasterCount() == 1) {
        sets = exposureSets(files, bands == 4);
        files = sets.keys();
        Json manifest;
        for (auto f : files)
            manifest[f] = Array::fromStringList(sets[f]);
        save(path(folder, "spectral-groups.json"), manifest);
    }
    require(files.size() >= 2, "航测序列至少需要两张重叠影像");
    QTemporaryDir scratch(path(folder, "projection-XXXXXX"));
    require(scratch.isValid(), "无法创建投影临时目录");
    Scene scene;
    if (!job.sourceAT.isEmpty()) {
        job.progress(44, "接收共享航测空三");
        scene = readCloud(path(job.sourceAT, "sparse.ply"));
        restore(scene, load(path(job.sourceAT, "at.json")));
        require(!scene.cameras.empty(), "共享航测空三缺少相机");
        scene.stats["共享空三批次"] = QFileInfo(job.sourceAT).fileName();
    } else {
        Job at = job;
        Array proxies;
        Json pos;
        QMap<QString, QString> original;
        auto inputPos = job.cfg["pos"].toObject();
        for (int i = 0; i < files.size(); ++i) {
            job.progress(1, "检查航测影像 " + QString::number(i + 1));
            auto ds = bands == 1 ? thermalInput(files[i]) : open(files[i]);
            require(ds->GetRasterCount() == (sets.isEmpty() ? bands : 1),
                    QString("每次曝光需要 %1 个波段，检查 %2").arg(bands).arg(files[i]));
            int w = ds->GetRasterXSize(), h = ds->GetRasterYSize();
            require(qint64(w) * h <= 36000000, "航测 TIFF 单帧上限为 3600 万像素");
            double scale = std::min(1., 2400. / std::max(w, h));
            auto gray = read(ds->GetRasterBand(bands == 5 && sets.isEmpty() ? 2 : 1), qRound(w * scale),
                             qRound(h * scale));
            double lo, hi;
            cv::minMaxLoc(gray, &lo, &hi, nullptr, nullptr, gray == gray);
            require(hi > lo, "缺少可用影像纹理 " + files[i]);
            cv::Mat proxy;
            gray.convertTo(proxy, CV_8U, 255 / (hi - lo), -lo * 255 / (hi - lo));
            QString file = path(scratch.path(), QString("view-%1.png").arg(i));
            require(QImage(proxy.data, proxy.cols, proxy.rows, proxy.step, QImage::Format_Grayscale8)
                        .save(file),
                    "特征影像保存失败");
            original[file] = files[i];
            proxies.append(file);
            if (inputPos.contains(files[i]))
                pos[file] = inputPos[files[i]];
            else
                for (auto &src : sets.value(files[i]))
                    if (inputPos.contains(src)) {
                        pos[file] = inputPos[src];
                        break;
                    }
        }
        at.cfg["photos"] = proxies;
        at.cfg["pos"] = pos;
        at.cfg["type"] = 0;
        at.cfg["autoFocal"] = false;
        at.cfg.remove("lenses");
        at.cfg.remove("gcp");
        int target = job.cfg["mapEpsg"].toInt();
        at.cfg["epsg"] = target ? target : job.cfg["rasterEpsg"].toInt();
        scene = solve(at);
        rebase(scene, at.cfg);
        for (auto &c : scene.cameras)
            c.file = original.value(c.file);
    }
    cameraReport(scene, job, folder);
    auto stats = scene.stats;
    stats["成果点数"] = int(scene.points.size());
    stats["坐标系"] = scene.epsg ? QString("EPSG:%1").arg(scene.epsg) : "局部坐标";
    stats["长度单位"] = scene.unit;
    stats["每帧波段"] = bands;
    stats["输入曝光组"] = files.size();
    if (!sets.isEmpty())
        stats["分波段文件"] = job.photos().size();
    if (bands == 1) {
        auto pairs = job.cfg["visiblePairs"].toObject();
        int paired = 0;
        for (auto &name : files)
            if (QFileInfo(pairs.value(name).toString()).isFile())
                ++paired;
        stats["已关联可见光"] = paired;
        stats["未关联可见光"] = files.size() - paired;
    }
    save(path(folder, "at.json"), metadata(scene));
    save(path(folder, "scene.json"), metadata(scene));
    writePly(path(folder, "sparse.ply"), scene, false);
    if (job.cfg["xml"].toBool())
        cameraXml(path(folder, "at.xml"), scene);
    if (job.cfg["atOnly"].toBool())
        return stats;
    QPolygonF boundary;
    for (auto corner : job.cfg["roi"].toArray()) {
        auto v = vec(corner);
        boundary << QPointF(v[0], v[1]);
    }
    scene.clip(boundary);
    Job grid = job;
    grid.cfg["dom"] = true;
    grid.cfg["mesh"] = false;
    grid.cfg["dem"] = false;
    grid.cfg["contour"] = 0;
    grid.cfg["tileSize"] = 0;
    grid.cfg["retain"] = 100;
    grid.cfg["projectionSurface"] = true;
    grid.cfg["resolution"] = 0;
    grid.cfg["gsd"] = job.cfg["orthoGsd"].toDouble();
    job.progress(55, "空三点三角网与投影面");
    surface(scene, scene, grid, scratch.path(), false);
    auto ds = open(path(scratch.path(), "DSM.tif"));
    int w = ds->GetRasterXSize(), h = ds->GetRasterYSize();
    auto z = read(ds->GetRasterBand(1), w, h);
    double gt[6];
    check(ds->GetGeoTransform(gt));
    vector<cv::Mat1f> sums;
    for (int k = 0; k < bands; ++k)
        sums.emplace_back(h, w, 0.f);
    cv::Mat1f weights(h, w, 0.f), fx(h, w), fy(h, w), factor(h, w);
    cv::Mat1f strongest, source, xpos, ypos;
    cv::Mat registered;
    Json alignment;
    if (bands == 1) {
        strongest = cv::Mat1f(h, w, 0.f);
        source = cv::Mat1f(h, w, -9999.f);
        xpos = source.clone();
        ypos = source.clone();
    }
    int index = 0;
    for (auto &c : scene.cameras) {
        job.progress(56 + 37 * index / int(scene.cameras.size()),
                     QString("多视图正射投影 %1 / %2").arg(index + 1).arg(scene.cameras.size()));
        ++index;
        auto src = bands == 1 ? thermalInput(c.file) : open(c.file);
        int sw = src->GetRasterXSize(), sh = src->GetRasterYSize();
        auto frame = c.scaled(double(sw) / c.w);
#pragma omp parallel for num_threads(job.workers())
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                fx(y, x) = fy(y, x) = -1;
                factor(y, x) = 0;
                if (!std::isfinite(z.at<float>(y, x)))
                    continue;
                V world(gt[0] + (x + .5) * gt[1], gt[3] + (y + .5) * gt[5], z.at<float>(y, x));
                auto uv = frame.project(world - scene.origin);
                if (uv[2] <= 0 || uv[0] < 0 || uv[1] < 0 || uv[0] >= sw - 1 || uv[1] >= sh - 1)
                    continue;
                fx(y, x) = uv[0];
                fy(y, x) = uv[1];
                double u = 2 * uv[0] / sw - 1, v = 2 * uv[1] / sh - 1;
                factor(y, x) = std::max(.001, (1 - u * u) * (1 - v * v));
            }
        }
        vector<cv::Mat> stack(bands);
        Array shifts;
        cv::Mat edges;
        int ref = bands == 5 ? 1 : 0;
        for (int channel = 0; channel < bands; ++channel) {
            int k = (ref + channel) % bands;
            DS bandFile(nullptr, GDALClose);
            if (!sets.isEmpty()) {
                require(sets.contains(c.file), "空三对应的光谱组已变更");
                bandFile = open(sets[c.file][k]);
            }
            auto b = bandFile ? bandFile->GetRasterBand(1) : src->GetRasterBand(k + 1);
            require(b != nullptr, "正射输入波段缺失");
            auto pixels = read(b, sw, sh);
            int ok = 0;
            double scale = b->GetScale(&ok);
            if (!ok)
                scale = 1;
            double offset = b->GetOffset(&ok);
            if (!ok)
                offset = 0;
            pixels.convertTo(pixels, CV_32F, scale, offset);
            if (bands > 1 && job.cfg["alignBands"].toBool()) {
                if (!channel)
                    edges = spectralEdges(pixels);
                else
                    alignChannel(pixels, edges, shifts, k + 1);
            }
            cv::remap(pixels, stack[k], fx, fy, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
            factor.setTo(0, stack[k] != stack[k]);
        }
        if (!shifts.isEmpty())
            alignment[QFileInfo(c.file).fileName()] = shifts;
        if (bands == 1) {
            // Preserve the strongest actual contributor, using its raw pixel coordinates.
            auto better = factor > strongest;
            auto id = files.indexOf(c.file);
            require(id >= 0, "热红外相机与素材不匹配");
            source.setTo(float(id), better);
            auto visible = pairedRgb(job.cfg, c.file, sw, sh);
            if (!visible.empty()) {
                if (registered.empty())
                    registered = cv::Mat::zeros(h, w, CV_8UC3);
                cv::Mat warped;
                cv::remap(visible, warped, fx, fy, cv::INTER_LINEAR);
                warped.copyTo(registered, better);
            } else if (!registered.empty())
                registered.setTo(cv::Scalar(0, 0, 0), better);
            cv::Mat1f u = (fx + .5f) / float(sw), v = (fy + .5f) / float(sh);
            u.copyTo(xpos, better);
            v.copyTo(ypos, better);
            factor.copyTo(strongest, better);
        }
        weights += factor;
        for (int k = 0; k < bands; ++k) {
            stack[k].setTo(0, factor == 0);
            cv::multiply(stack[k], factor, stack[k]);
            sums[k] += stack[k];
        }
    }
    auto valid = weights > 0;
    stats["正射有效像元"] = cv::countNonZero(valid);
    require(stats["正射有效像元"].toInt() > 0, "没有有效正射像元");
    if (bands == 1) {
        auto dir = path(folder, "thermal-source");
        require(QDir().mkpath(dir), "无法保存热红外原片索引");
        output(path(dir, "index.tif"), source, gt, ds->GetSpatialRef());
        output(path(dir, "x.tif"), xpos, gt, ds->GetSpatialRef());
        output(path(dir, "y.tif"), ypos, gt, ds->GetSpatialRef());
        if (!registered.empty())
            output(path(folder, "Visible.tif"), registered, gt, ds->GetSpatialRef());
        stats["测温溯源"] = "各像元最大投影权重的原片";
    }
    Array rasters;
    for (int k = 0; k < bands; ++k) {
        cv::divide(sums[k], weights, sums[k]);
        sums[k].setTo(-9999, weights == 0);
        auto file = path(scratch.path(), QString("band%1.tif").arg(k));
        output(file, sums[k], gt, ds->GetSpatialRef());
        rasters.append(file);
    }
    Job mosaic = job;
    mosaic.cfg["photos"] = rasters;
    mosaic.cfg["alignBands"] = false;
    if (!alignment.isEmpty()) {
        stats["通道配准曝光组"] = alignment.size();
        save(path(folder, "band-alignment.json"), alignment);
    }
    mosaic.cfg["rasterEpsg"] = 0;
    mosaic.cfg["mapEpsg"] = 0;
    spectral(mosaic, folder);
    stats["投影面"] = "空三稀疏点三角网";
    return stats;
}
void spectral(const Job &j, QString folder) {
    auto list = j.photos();
    require(!list.isEmpty(), "请添加栅格");
    bool four = j.cfg["type"].toInt() == 2 && j.cfg["fourBands"].toBool();
    int totalBands = four ? 4 : 5;
    if (j.cfg["type"].toInt() == 2 && list.size() == totalBands) {
        QRegularExpression suffix("[_-](?:MS[_-])?(BLUE|B|GREEN|G|RED|R|RE|RED[_-]?EDGE|NIR)$",
                                  QRegularExpression::CaseInsensitiveOption);
        if (std::all_of(list.begin(), list.end(), [&](QString f) {
                return suffix.match(QFileInfo(f).completeBaseName()).hasMatch();
            }))
            list = exposureSets(list, four).first();
    }
    auto src = j.cfg["type"].toInt() == 3 ? thermalInput(list.front()) : open(list.front());
    OGRSpatialReference overrideCrs;
    auto crs = src->GetSpatialRef();
    int epsg = j.cfg["rasterEpsg"].toInt();
    if (epsg) {
        require(overrideCrs.importFromEPSG(epsg) == OGRERR_NONE, "无效 EPSG");
        if (crs)
            require(crs->IsSame(&overrideCrs), "与现有投影不符，请先重投影");
        crs = &overrideCrs;
    }
    int w = src->GetRasterXSize(), h = src->GetRasterYSize();
    require(qint64(w) * h <= 36000000, "单次至多 3600 万像素，请分幅导入");
    double gt[6];
    auto transform = src->GetGeoTransform(gt) == CE_None ? gt : nullptr;
    require(!epsg || transform, "缺少地理变换，不能仅凭 EPSG 定位");
    // Transform the output grid once. Sample all calibrated bands at the
    // same source pixel so ratios and radiometric readings are preserved.
    OGRSpatialReference destination;
    double warped[6];
    cv::Mat1i lookup;
    int target = j.cfg["mapEpsg"].toInt();
    if (target) {
        require(crs && transform, "输出坐标转换需要已定位的源栅格");
        require(destination.importFromEPSG(target) == OGRERR_NONE && destination.IsProjected() &&
                    std::abs(destination.GetLinearUnits() - 1) < 1.e-8,
                "输出需使用米制投影 EPSG");
        if (!crs->IsSame(&destination)) {
            char *aw = nullptr, *bw = nullptr;
            crs->exportToWkt(&aw);
            destination.exportToWkt(&bw);
            std::unique_ptr<char, decltype(&CPLFree)> a(aw, CPLFree), b(bw, CPLFree);
            require(a && b, "导出投影定义失败");
            std::unique_ptr<void, decltype(&GDALDestroyGenImgProjTransformer)> converter(
                GDALCreateGenImgProjTransformer3(a.get(), gt, b.get(), nullptr),
                GDALDestroyGenImgProjTransformer);
            require(bool(converter), "无法建立投影转换");
            int nx, ny;
            check(GDALSuggestedWarpOutput(src.get(), GDALGenImgProjTransform, converter.get(), warped,
                                          &nx, &ny));
            require(nx > 0 && ny > 0 && qint64(nx) * ny <= 36000000, "重投影栅格尺寸无效或过大");
            GDALSetGenImgProjTransformerDstGeoTransform(converter.get(), warped);
            lookup = cv::Mat1i(ny, nx, -1);
            vector<double> x(nx), y(nx), z(nx);
            vector<int> ok(nx);
            for (int row = 0; row < ny; ++row) {
                for (int i = 0; i < nx; i++) {
                    x[i] = i + .5;
                    y[i] = row + .5;
                    z[i] = 0;
                }
                require(GDALGenImgProjTransform(converter.get(), TRUE, nx, x.data(), y.data(), z.data(),
                                                ok.data()),
                        "投影逆转换失败");
                for (int i = 0; i < nx; i++)
                    if (ok[i] && x[i] >= 0 && y[i] >= 0 && x[i] < w && y[i] < h)
                        lookup(row, i) = int(y[i]) * w + int(x[i]);
            }
            transform = warped;
            crs = &destination;
        }
    }
    int tile = j.cfg["rasterTile"].toInt();
    bool multi = j.cfg["type"].toInt() == 2;
    require(list.size() == 1 || (multi && list.size() == totalBands),
            "请核对四或五波段模式及 TIFF 数量");
    bool separate = list.size() == totalBands;
    require(!multi || separate || src->GetRasterCount() == totalBands, "TIFF 通道数与波段配置不一致");
    if (four && !separate)
        require(src->GetRasterBand(4)->GetColorInterpretation() != GCI_AlphaBand,
                "RGBA 图像不能作为四波段输入");
    Array correction;
    if (multi && j.cfg["calibrate"].toBool()) {
        correction = calibration(j.cfg["panels"].toArray());
        save(path(folder, "radiometry.json"), {{"gain_bias", correction}});
    }
    cv::Mat reference;
    Array shifts;
    auto band = [&](int i) {
        DS single(nullptr, GDALClose);
        if (separate) {
            single = open(list[i - 1]);
            double pos[6];
            bool located = single->GetGeoTransform(pos) == CE_None;
            require(single->GetRasterCount() == 1 && single->GetRasterXSize() == w &&
                        single->GetRasterYSize() == h && located == bool(transform),
                    "单波段尺寸或地理变换不一致");
            auto ref = single->GetSpatialRef();
            auto base = src->GetSpatialRef();
            require((!ref && !base) || (ref && base && ref->IsSame(base)), "单波段投影不一致");
            if (located)
                for (int k = 0; k < 6; k++)
                    require(std::abs(pos[k] - gt[k]) < 1e-8, "单波段像元未对齐");
        }
        auto b = separate ? single->GetRasterBand(1) : src->GetRasterBand(i);
        require(b, "缺少波段");
        auto img = read(b, w, h);
        int ok;
        double scale = b->GetScale(&ok);
        if (!ok)
            scale = 1;
        double offset = b->GetOffset(&ok);
        if (!ok)
            offset = 0;
        double gain = j.cfg["gain"].toDouble(1), bias = j.cfg["bias"].toDouble();
        if (!correction.isEmpty()) {
            auto ab = correction[i - 1 + (four ? 1 : 0)].toArray();
            gain = ab[0].toDouble();
            bias = ab[1].toDouble();
        }
        img.convertTo(img, CV_32F, scale * gain, offset * gain + bias);
        if (multi && j.cfg["alignBands"].toBool()) {
            if (reference.empty())
                reference = spectralEdges(img);
            else
                alignChannel(img, reference, shifts, i);
        }
        if (!lookup.empty()) {
            cv::Mat1f projected(lookup.rows, lookup.cols, float(NAN));
            for (int y = 0; y < lookup.rows; y++)
                for (int x = 0; x < lookup.cols; x++)
                    if (int k = lookup(y, x); k >= 0)
                        projected(y, x) = img.ptr<float>()[k];
            img = projected;
        }
        return img;
    };
    auto write = [&](QString name, cv::Mat m) {
        for (auto &v : cv::Mat_<float>(m))
            if (!std::isfinite(v))
                v = -9999;
        output(path(folder, name + ".tif"), m, transform, crs);
        double pixelSpace[6] = {0, 1, 0, 0, 0, 1};
        if (tile)
            splitTiff(folder, name, m, transform ? transform : pixelSpace, crs, tile);
    };
    if (j.cfg["type"].toInt() == 3) {
        require(!isJpeg(list.first()) ||
                    (j.cfg["gain"].toDouble(1) == 1 && j.cfg["bias"].toDouble() == 0),
                "R-JPEG 不应重复换算温度");
        auto heat = band(1);
        auto rgb = pairedRgb(j.cfg, list.first(), w, h);
        if (!rgb.empty()) {
            if (!lookup.empty()) {
                cv::Mat dst = cv::Mat::zeros(lookup.rows, lookup.cols, CV_8UC3);
                for (int y = 0; y < lookup.rows; ++y)
                    for (int x = 0; x < lookup.cols; ++x)
                        if (int i = lookup(y, x); i >= 0)
                            dst.at<cv::Vec3b>(y, x) = rgb.ptr<cv::Vec3b>()[i];
                rgb = dst;
            }
            rgb.setTo(cv::Scalar::all(0), heat != heat);
            output(path(folder, "Visible.tif"), rgb, transform, crs);
        }
        write("Temperature", heat);
        if (!lookup.empty()) {
            auto dir = path(folder, "thermal-source");
            require(QDir().mkpath(dir), "无法保存热红外原片索引");
            cv::Mat1f pos(lookup.rows, lookup.cols, -9999.f);
            for (QString axis : {"x", "y"}) {
                for (int row = 0; row < lookup.rows; row++)
                    for (int col = 0; col < lookup.cols; col++)
                        if (int k = lookup(row, col); k >= 0)
                            pos(row, col) = axis == "x" ? (k % w + .5f) / w : (k / w + .5f) / h;
                output(path(dir, axis + ".tif"), pos, transform, crs);
            }
        }
        return;
    }
    int green = four ? 1 : 2;
    auto g = band(green), r = band(green + 1), e = band(green + 2), nir = band(green + 3);
    auto b = four ? cv::Mat() : band(1);
    if (!shifts.isEmpty())
        save(path(folder, "band-alignment.json"), Json{{"channels", shifts}});
    if (j.cfg["bandFiles"].toBool(true)) {
        if (!four)
            write("Blue", b.clone());
        write("Green", g.clone());
        write("Red", r.clone());
        write("RedEdge", e.clone());
        write("NIR", nir.clone());
    }
    if (!four && j.cfg["rgb"].toBool(true)) {
        cv::Mat rgb;
        vector<cv::Mat> channels;
        for (auto &m : {r, g, b}) {
            cv::Mat ch;
            m.convertTo(ch, CV_8U, 255.);
            channels.push_back(ch);
        }
        cv::merge(channels, rgb);
        output(path(folder, "RGB.tif"), rgb, transform, crs);
        if (tile) {
            double pixelSpace[6] = {0, 1, 0, 0, 0, 1};
            splitTiff(folder, "RGB", rgb, transform ? transform : pixelSpace, crs, tile);
        }
    }
    write("NDVI", (nir - r) / (nir + r));
    write("GNDVI", (nir - g) / (nir + g));
    write("LCI", (nir - e) / (nir + r));
    write("NDRE", (nir - e) / (nir + e));
    write("OSAVI", 1.16 * (nir - r) / (nir + r + .16));
}
// Broadband grey-body approximation for uncompensated brightness temperature.
// Interpolate two user-calibrated extinction coefficients at the supplied RH.
// No camera-specific response or unreported atmospheric defaults are assumed.
struct ThermalModel {
    double e, reflected, distance, humidity, air, dry, wet, tau;
    explicit ThermalModel(Json m)
        : e(m["emissivity"].toDouble(1)), reflected(m["reflectedC"].toDouble(20)),
          distance(m["distanceM"].toDouble()), humidity(m["humidityPct"].toDouble(50)),
          air(m["airC"].toDouble(20)), dry(m["dryPerKm"].toDouble()), wet(m["wetPerKm"].toDouble()) {
        require(e > 0 && e <= 1 && reflected > -273.15 && air > -273.15 && humidity >= 0 &&
                    humidity <= 100 && distance >= 0 && dry >= 0 && wet >= dry,
                "发射率、温度、湿度、距离或消光系数无效");
        double k = dry + (wet - dry) * humidity / 100.;
        require(distance == 0 || k > 0, "测距大于零时请填写经标定的大气消光系数");
        tau = std::exp(-distance * k / 1000.);
        require(tau >= .05, "大气透过率过低，无法可靠估算温度");
    }
    double correct(double c) const {
        if (e == 1 && tau == 1)
            return c;
        if (!(c > -273.15))
            return NAN;
        auto radiance = [](double v) {
            double q = v + 273.15;
            return (q * q) * (q * q);
        };
        double value =
            ((radiance(c) - (1. - tau) * radiance(air)) / tau - (1. - e) * radiance(reflected)) / e;
        return value > 0 ? std::sqrt(std::sqrt(value)) - 273.15 : NAN;
    }
};
QImage preview(QString file, int palette, double lo, double hi, Json material) {
    auto ds = open(file);
    double k = std::min(1., 2000. / std::max(ds->GetRasterXSize(), ds->GetRasterYSize()));
    int w = std::max(1, qRound(ds->GetRasterXSize() * k)),
        h = std::max(1, qRound(ds->GetRasterYSize() * k));
    cv::Mat rgb;
    if (ds->GetRasterCount() >= 3 && ds->GetRasterBand(1)->GetRasterDataType() == GDT_Byte) {
        rgb.create(h, w, CV_8UC3);
        check(ds->RasterIO(GF_Read, 0, 0, ds->GetRasterXSize(), ds->GetRasterYSize(), rgb.data, w, h,
                           GDT_Byte, 3, nullptr, 3, rgb.step, 1, nullptr));
    } else {
        auto values = read(ds->GetRasterBand(1), w, h);
        if (!material.empty() && QFileInfo(file).fileName() == "Temperature.tif") {
            ThermalModel model(material);
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) {
                    auto &v = values.at<float>(y, x);
                    v = model.correct(v);
                }
        }
        auto valid = values == values;
        if (!std::isfinite(lo) || !std::isfinite(hi) || hi <= lo)
            cv::minMaxLoc(values, &lo, &hi, nullptr, nullptr, valid);
        double a = 255 / std::max(.000001, hi - lo);
        cv::Mat levels;
        values.convertTo(levels, CV_8U, a, -lo * a);
        int tables[] = {cv::COLORMAP_TURBO, cv::COLORMAP_VIRIDIS, cv::COLORMAP_INFERNO,
                        cv::COLORMAP_JET,   cv::COLORMAP_HOT,     cv::COLORMAP_BONE,
                        cv::COLORMAP_OCEAN, cv::COLORMAP_MAGMA,   cv::COLORMAP_RAINBOW,
                        cv::COLORMAP_PARULA};
        cv::applyColorMap(levels, rgb, tables[std::clamp(palette, 0, 9)]);
        cv::cvtColor(rgb, rgb, cv::COLOR_BGR2RGB);
        rgb.setTo(0, ~valid);
    }
    return QImage(rgb.data, w, h, rgb.step, QImage::Format_RGB888).copy();
}
Json geoidCorrection(const Json &positions, QString grid, int direction) {
    require(direction == 1 || direction == -1, "请选择高程换算方向");
    auto src = open(grid);
    double gt[6], inverse[6];
    require(src->GetSpatialRef() && src->GetGeoTransform(gt) == CE_None &&
                GDALInvGeoTransform(gt, inverse),
            "网格缺少坐标系或仿射变换");
    auto to = *src->GetSpatialRef();
    OGRSpatialReference from;
    from.importFromEPSG(4326);
    from.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    to.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    std::unique_ptr<OGRCoordinateTransformation, decltype(&OCTDestroyCoordinateTransformation)>
        transform(OGRCreateCoordinateTransformation(&from, &to), OCTDestroyCoordinateTransformation);
    require(bool(transform), "不能转换到大地水准面网格");
    auto band = src->GetRasterBand(1);
    int valid = 0;
    auto nodata = band->GetNoDataValue(&valid);
    Json result;
    for (auto it = positions.begin(); it != positions.end(); ++it) {
        auto llh = vec(it.value());
        double x = llh[0], y = llh[1];
        require(transform->Transform(1, &x, &y), "转换拍摄点失败");
        double u = inverse[0] + inverse[1] * x + inverse[2] * y - .5,
               v = inverse[3] + inverse[4] * x + inverse[5] * y - .5;
        require(u >= 0 && v >= 0 && u < band->GetXSize() - 1 && v < band->GetYSize() - 1,
                "网格覆盖不足 " + QFileInfo(it.key()).fileName());
        double samples[4];
        check(band->RasterIO(GF_Read, int(u), int(v), 2, 2, samples, 2, 2, GDT_Float64, 0, 0));
        for (double s : samples)
            require(std::isfinite(s) && (!valid || s != nodata), "网格包含无效高程");
        u -= int(u);
        v -= int(v);
        double offset = (samples[0] * (1 - u) + samples[1] * u) * (1 - v) +
                        (samples[2] * (1 - u) + samples[3] * u) * v;
        llh[2] += direction * offset;
        result[it.key()] = arr(llh);
    }
    return result;
}
double sampleRaster(QString file, QPointF p) {
    auto ds = open(file);
    auto b = ds->GetRasterBand(1);
    double v;
    check(b->RasterIO(GF_Read, std::clamp(int(p.x() * b->GetXSize()), 0, b->GetXSize() - 1),
                      std::clamp(int(p.y() * b->GetYSize()), 0, b->GetYSize() - 1), 1, 1, &v, 1, 1,
                      GDT_Float64, 0, 0));
    int ok = 0;
    double no = b->GetNoDataValue(&ok);
    return ok && v == no ? NAN : v;
}
Json rasterMeasure(QString file, const vector<V> &normalized, int tool, bool fahrenheit, bool feet,
                   int areaChoice, Json material) {
    auto ds = open(file);
    int w = ds->GetRasterXSize(), h = ds->GetRasterYSize();
    require(ds->GetRasterCount() == 1 && tool >= 1 && tool <= 3 && int(normalized.size()) >= tool,
            "请在单波段栅格上绘制点、线或面");
    require(qint64(w) * h <= 36000000, "栅格过大，请在分幅上量算");
    auto ref = ds->GetSpatialRef();
    double gt[6];
    bool located = ds->GetGeoTransform(gt) == CE_None;
    bool metric = located && ref && ref->IsProjected();
    double scale = metric ? ref->GetLinearUnits() * (feet ? 1 / .3048 : 1) : 1;
    vector<cv::Point> poly;
    QPolygonF outline;
    Array coords;
    double length = 0, area = 0;
    for (auto &q : normalized) {
        int x = std::clamp(int(q[0] * w), 0, w - 1), y = std::clamp(int(q[1] * h), 0, h - 1);
        poly.emplace_back(x, y);
        QPointF p(x + .5, y + .5);
        if (located)
            p = {gt[0] + (x + .5) * gt[1] + (y + .5) * gt[2],
                 gt[3] + (x + .5) * gt[4] + (y + .5) * gt[5]};
        coords.append(Array{p.x(), p.y()});
        outline << (metric ? p * scale : QPointF(x, y));
    }
    for (int i = 0; i < outline.size(); ++i) {
        auto p = outline[i] - outline[0], q = outline[(i + 1) % outline.size()] - outline[0];
        if (i + 1 < outline.size())
            length += QLineF(p, q).length();
        area += p.x() * q.y() - q.x() * p.y();
    }
    area = std::abs(area) * .5;
    auto rect = cv::boundingRect(poly);
    cv::Mat1b mask(rect.height, rect.width, uchar(0));
    for (auto &p : poly)
        p -= rect.tl();
    if (tool == 1)
        mask(poly[0]) = 255;
    else if (tool == 2)
        cv::polylines(mask, poly, false, cv::Scalar(255), 1);
    else
        cv::fillPoly(mask, vector<vector<cv::Point>>{poly}, cv::Scalar(255));
    auto b = ds->GetRasterBand(1);
    cv::Mat1f img(rect.height, rect.width);
    check(b->RasterIO(GF_Read, rect.x, rect.y, rect.width, rect.height, img.data, rect.width,
                      rect.height, GDT_Float32, 0, 0));
    int has = 0;
    float missing = b->GetNoDataValue(&has);
    bool thermal = QFileInfo(file).fileName() == "Temperature.tif";
    ThermalModel model(material);
    int n = 0;
    double sum = 0, low = INFINITY, high = -INFINITY;
    for (int y = 0; y < img.rows; ++y)
        for (int x = 0; x < img.cols; ++x) {
            double value = img(y, x);
            if (!mask(y, x) || !std::isfinite(value) || (has && value == missing))
                continue;
            if (thermal) {
                value = model.correct(value);
                if (!std::isfinite(value))
                    continue;
            }
            if (thermal && fahrenheit)
                value = value * 1.8 + 32;
            ++n;
            sum += value;
            low = std::min(low, value);
            high = std::max(high, value);
        }
    require(n > 0, "所选范围没有有效像元");
    QString unit = metric ? (feet ? "ft" : "m") : "px";
    QString degrees = thermal ? (fahrenheit ? " °F" : " °C") : "";
    QString text;
    if (tool == 1)
        text = QString("X %1   Y %2   数值 %3%4")
                   .arg(coords[0].toArray()[0].toDouble(), 0, 'f', 5)
                   .arg(coords[0].toArray()[1].toDouble(), 0, 'f', 5)
                   .arg(low, 0, 'f', 4)
                   .arg(degrees);
    else
        text = QString("%1   最低 %2   最高 %3   均值 %4%5")
                   .arg(tool == 2 ? QString("距离 %1 %2").arg(length, 0, 'f', 3).arg(unit)
                                  : "面积 " + areaText(area, unit, areaChoice))
                   .arg(low, 0, 'f', 3)
                   .arg(high, 0, 'f', 3)
                   .arg(sum / n, 0, 'f', 3)
                   .arg(degrees);
    Json out{{"text", text},
             {"coordinates", coords},
             {"validPixels", n},
             {"min", low},
             {"max", high},
             {"mean", sum / n},
             {"temperatureUnit", degrees},
             {"unit", unit},
             {"georeferenced", located}};
    if (thermal && !material.empty()) {
        out["material"] = material["material"];
        out["emissivity"] = model.e;
        out["reflectedC"] = model.reflected;
        out["airC"] = model.air;
        out["humidityPct"] = model.humidity;
        out["distanceM"] = model.distance;
        out["dryPerKm"] = model.dry;
        out["wetPerKm"] = model.wet;
        out["transmittance"] = model.tau;
        out["text"] = text + QString(" · %1 ε=%2").arg(material["material"].toString()).arg(model.e);
    }
    if (tool == 2)
        out["length"] = length;
    if (tool == 3)
        out["area"] = area;
    if (ref && ref->GetAuthorityCode(nullptr))
        out["epsg"] = QString(ref->GetAuthorityCode(nullptr)).toInt();
    return out;
}

void measurementWorkbook(QString file, Array marks) {
    require(!marks.empty(), "没有量算记录");
    GDALAllRegister();
    auto driver = GetGDALDriverManager()->GetDriverByName("XLSX");
    require(driver, "此 GDAL 未启用 XLSX 支持");
    QTemporaryDir tmp;
    require(tmp.isValid(), "表格临时目录不可用");
    QString name = tmp.filePath("measurements.xlsx");
    {
        DS book(driver->Create(name.toUtf8(), 0, 0, 0, GDT_Unknown, nullptr), GDALClose);
        require(bool(book), "无法创建工作簿");
        auto layer = book->CreateLayer("Measurements", nullptr, wkbNone, nullptr);
        require(layer, "无法创建工作表");
        QStringList headers{"name",       "run",          "layer",       "text",      "temperatureUnit",
                            "unit",       "material",     "min",         "max",       "mean",
                            "length",     "area",         "validPixels", "epsg",      "emissivity",
                            "reflectedC", "airC",         "humidityPct", "distanceM", "dryPerKm",
                            "wetPerKm",   "transmittance"};
        for (int i = 0; i < headers.size(); ++i) {
            OGRFieldDefn field(headers[i].toUtf8(), i < 7 ? OFTString : OFTReal);
            require(layer->CreateField(&field) == OGRERR_NONE, "创建工作表字段失败");
        }
        for (auto item : marks) {
            auto value = item.toObject(), extra = value["raster"].toObject();
            OGRFeature row(layer->GetLayerDefn());
            for (int i = 0; i < headers.size(); i++) {
                auto data = i < 4 ? value.value(headers[i]) : extra.value(headers[i]);
                if (data.isString())
                    row.SetField(i, data.toString().toUtf8().constData());
                if (data.isDouble())
                    row.SetField(i, data.toDouble());
            }
            require(layer->CreateFeature(&row) == OGRERR_NONE, "写入量算行失败");
        }
    }
    QFile f(name);
    QSaveFile target(file);
    require(f.open(QFile::ReadOnly) && f.size() > 0 && target.open(QFile::WriteOnly) &&
                target.write(f.readAll()) == f.size() && target.commit(),
            "保存 Excel 失败");
}
std::pair<double, double> rasterRange(QString file) {
    auto ds = open(file);
    require(ds->GetRasterCount() == 1, "请选择单波段图层");
    double limits[2];
    check(ds->GetRasterBand(1)->ComputeRasterMinMax(false, limits));
    return {limits[0], limits[1]};
}

} // namespace mg
