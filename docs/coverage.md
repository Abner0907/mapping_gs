# 5.3.5 功能核对

最新核对见[手册流程和 RTK 联合重建](validation-workflow.md)。本次逐条检查的是清单与 HTML 的对应关系。实机回归集中在可见光、地形、高斯和点云交互。

[364 行明细](features.csv) 已与本地 HTML 的编号、模块、分组、名称和链接逐行比对。原有账号、授权和权限等 9 项，以及指定的 TerraGS 原生格式、禅思云 PPK 和 DJI 云端失败重建回传共 12 项排除。其余 352 项中，344 项已有本地能力，8 项仍为部分实现。已有仅指能在列出的输入和环境下运行，不能据此推断所有设备、精度与商业软件完全一致。

| 上轮状态 | 本轮已有 | 本轮部分 | 本轮未实现 | 本轮不纳入 |
|---|---:|---:|---:|---:|
| 已有 343 | 343 | 0 | 0 | 0 |
| 部分 9 | 1 | 8 | 0 | 0 |
| 未实现 0 | 0 | 0 | 0 | 0 |
| 不纳入 12 | 0 | 0 | 0 | 12 |

上一轮按原编号核对 22、31、41、127、128、167、174、288、324。31 的本机及公开消息流程可用，账号专属通知不在公开渠道内。其他八项保留限制，见[逐项验证与 RTK 对照](validation-rtk.md)和[未完成内容](remaining.md)。

上一轮按限定输入和可运行环节验收 13、37、53、101、102、143、146、177、184、315、328、329、330。部分条目是同一功能的更新说明。L3 相关验证采用标准点云、转码文件和模拟观测，未验收真实 L3 设备。详见[上一轮实测与逐项边界](validation-fusion.md)。

[任务包导入说明](https://support.dji.com/help/content?customId=01700005058&lang=en&paperDocType=ARTICLE&re=US&spaceId=17)用于核对索引入口。[智模使用说明](https://terra.dji.com/user-manual/modify/cn/before-using/before-using.html)描述了配套文件要求。本机能打开已有 DMEP 的系统关联，不能生成该项目。

入口和字段另参照 [DJI 可见光导入](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/importing-data.html)、[航点规划](https://terra.dji.com/user-manual/cn/detailed-inspection/route-planning.html)、[地块](https://terra.dji.com/user-manual/cn/agricultural-applications/farmland.html)、[问答](https://terra.dji.com/user-manual/cn/more-features/ai.html)、[异常报告](https://terra.dji.com/user-manual/cn/more-features/report.html)及 [智模项目](https://terra.dji.com/user-manual/modify/cn/projects/3d-mesh-model.html)。相机交换文件按 [BlocksExchange 2.1](https://docs.bentley.com/LiveContent/web/ContextCapture%20Help-v18/en/GUID-59E6CC36-F349-4DE0-A563-FFC47296A624.html) 的局部坐标、像素焦距和姿态矩阵字段编写。尚未做第三方导入验收。

按[偏好设置](https://terra.dji.com/user-manual/cn/more-features/settings.html)、[输出坐标系](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/coordinate-system.html)、[雷达数据导入](https://terra.dji.com/user-manual/cn/lidar/importing-data.html)、[热红外导入](https://terra.dji.com/user-manual/cn/thermal/importing-data.html)核对入口和操作顺序。本机格式、第三方互通和功能范围以明细为准。

操作依据包括官方[高斯泼溅](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/gaussian-splatting.html)、[激光雷达参数](https://terra.dji.com/user-manual/cn/lidar/basic-parameters.html)、[航线精度报告](https://terra.dji.com/user-manual/cn/lidar/output-view.html)、[三维网格](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/3D-mesh.html)、[热红外成果](https://terra.dji.com/user-manual/cn/thermal/output.html)及[农业处方图](https://terra.dji.com/user-manual/cn/agricultural-applications/multispectral.html)。主要差异仍在专用格式、语言、设备接入、原始负载算法和作业航线。

| 模块 | 已提供 | 主要边界 |
|---|---|---|
| 1–25 首页与任务库 | 本地 GGA、航片或系统位置、地名库、坐标搜索及底图切换，RGB GeoTIFF 叠加，本地或 HTTPS KML 与 GeoJSON 限制范围，多选，复制，迁移，选择性任务包 | 未接入实时空域服务，飞行器需转发 GGA。自有任务包以及大疆公开示例包标准数据恢复。迁移保留原项目备份 |
| 26–48 账号与偏好 | 版本与隐私说明，地区底图切换、版本和新闻缓存，线程和显卡，缓存，电源选项，桌面登录启动，联网开关，单位 | 九种语言仅覆盖主要操作。电源与启动取决于系统环境，未修改本机设置进行实测 |
| 49–72 影像与定位 | 导入 YPR / OPK、位置与角度标准差、内参、视频抽帧、MRK、PPK、项目迁移和缓存 | 姿态须为相机姿态，注意坐标轴定义。厂商 HEIC、不同基站的时标和杆臂仍需检核 |
| 73–95 坐标与像控 | POS 输入直接读取自定义 PRJ，水平与垂直 EPSG，起伏网格、刺点和相似变换 | 依赖本地转换及网格，未验证所有垂直基准。可选米制投影或任意坐标系，已实测 EGM96 |
| 96–116 空三与二维 | 空三平差、RS 特征偏移修正、城市农田果树场景、DSM 和 DOM、分幅与质量报告 | 支持已知镜头参数与线性行偏移近似，缺少实拍 RS 设备检验，缺少真实 L3 素材验证 |
| 117–128 三维网格 | TIN、按面数简化、OBJ、PLY、B3DM、OSGB、FBX、S3MB、I3S 集成网格、分块、水面平整、B3DM、PLY、交换影像和相机 XML | 网格为地表面片，无封闭模型和专有格式，未与智模联调 |
| 129–149 高斯泼溅 | CUDA 与 CPU、主轴旋转更新、自适应细分、断点、三个质量档、已解算点云与航片融合、航带边缘优化、散点抑制预览、航片视角、MGS、可选 PLY、GLB 分层瓦片、DOM | 一阶颜色。不解码 L3 私有原始负载，未做多机同步梯度训练。只验证了一张物理卡 |
| 150–163 点云与地形 | 双向立体和光流、电线点云及候选点、LAS/LAZ 1.2 和 1.4、PLY、PCD、PNTS、S3MB、地形与分类 | S3MB 单瓦片，候选线可能误检。TIN 基于平面投影 |
| 164–189 激光雷达 | 负载目录清点，交叉航带同名点安装角估计，已解算 LAS、LAZ、PLY，GNSS 轨迹、带姿态锚点 IMU 积分、激光观测表生成 LAS、外部姿态同步和交互时间裁切、变电站处理、亮度均衡、控制点拟合、地面分类、分块、航带平差与精度报告 | 不解码禅思私有雷达和惯导文件，不能写回设备。亮度均衡要求有效航带编号与足够的重叠 |
| 190–204 多光谱 | 四或五通道 TIFF、曝光自动分组与平移校正，板面校正，RGB 和指数图 | 不能处理复杂通道视差或完整传感器标定 |
| 205–226 热红外 | DJI R-JPEG、温度 TIFF，配对可见光，原片联动，材质、大气与测距，量算与表格 | R-JPEG 需官方 Thermal SDK。用户需提供消光标定，叠加须确认配准 |
| 227–244 运行与报告 | 内置和自定义模板、预检、排队、日志详情、断点、相机残差、曝光检查、质量报告 | 在阶段检查点响应停止。支持空三、像对、训练、面和栅格插值恢复。剖分、格式转换可能重做 |
| 245–267 浏览与量算 | 相机、空三、栅格、网格、高斯、点云、点线面、格网体积、记录管理 | 三维拾取吸附到点。投影面积及体积不外推到未采样区域 |
| 268–288 精细化巡检 | 航点、目标、目标跟踪或手动转向的模拟图传、变焦和俯仰限制、航段间距、外部 LAS / LAZ 或分块 OBJ、KML、KMZ 草稿和挂载介质写入复核 | 无专有 Terra 模型，未在 Pilot 2 导入，不含飞行安全校验 |
| 289–303 农业应用 | 分级、手动修正、树心识别、连续和定点草稿、停喷接驳、栅格绕行和有序作业段、DSM 高程采样 | 可选水面、树冠及障碍候选，导出 GIS 草稿。分段未经转弯、飞行器和净空校核 |
| 304–318 集群管理 | 命名集群、邀请、节点核对设置、读写汇总、失败重分派、退出和解散 | 已实测同一任务内两个进程分担立体匹配或高斯细分视角评分。未实测跨主机共享锁、断电恢复，按本轮约定排除授权核验 |
| 319–330 支持与诊断 | 关键词或本机模型问答、六列记录、共享节点重建、报告预览和按确认提交、自有 HTTPS 服务的回执查询与定时刷新 | 未对接厂商在线 AI、云端重建或工单服务 |
| 331–364 键盘与鼠标 | 首页、素材、重建、量算、巡检、地块快捷键 | Ctrl 加左键可修正果树区域，未覆盖设备专用动作 |

## 上一轮可见光回归测试

- 使用 51 张 RTK 航片重跑空三、高和极高质量。极高档 51 个机位全图 PSNR 均提高，50 个外圈提高，45 号下降 0.127 dB。10 个重点机位的外圈均提高，其中 30 号变化只有 +0.006 dB。见 [CUDA 验证](cuda.md)。
- 用原片模拟转弯后连续三个 POS 偏移，排除三个错误先验，仍定位全部航片。用真实 GNSS 轨迹和模拟单位姿态检查 2327 行同步。带已知姿态的合成用例复核杆臂、时间边界和断档。
- 用 RTK 第 2 张照片生成 HEIC，核对型号、35 mm 等效焦距与 GPS。自建 ZIP 放入 51 张原片、1 张转码照片及上版高斯 PLY。回读 1,873,133 个高斯，Qt 能直接显示。此处记录的是自建 ZIP，本轮新增官方样包验证。测试也覆盖不安全路径回滚和 GeoJSON 多面、内环。
- CUDA 和无 CUDA 构建分别通过 4 项和 3 项测试。未向外部服务发送报告或原片。

## 已有测试记录

- 直接使用 OBS、DAT 基站分别解算，并以同一组数据分成两架次做流程测试。桌面自动测试模拟定位报文、关闭再打开问答、检查首页报告列表及进入项目后的创建入口。交换 XML、行偏移影像副本、巡检俯拍方位和农田绕障均有自动回归。未向外部提交日志或任务。
- 上版单独复用同一批原片的立体匹配缓存测试输出。用 [SuperMap 公开解析器](https://github.com/SuperMap/s3m-spec) 回读 S3MB 3.01 点云 1,383,242 点和网格 615,609 面。用 [Esri I3S 库](https://github.com/Esri/i3s-lib) 生成 SLPK，检查压缩包完整性、图层、节点和几何，32 个几何节点共 615,609 面、1,846,827 个带颜色的三角形角点。未在桌面 GIS 软件中验收显示。样例和回读记录在RTK-20261230-191913 项目 validation/formats 下。
- 网格与栅格在 8,192 个三角形处停止，继续后 OBJ 和 GeoTIFF 与从头执行逐字节相同。合成数据检查激光安装角、巡检外部模型和 [WPML](https://github.com/dji-sdk/Cloud-API-Doc/blob/master/docs/cn/60.api-reference/00.dji-wpml/30.waylines-wpml.md) 草稿的高度、动作和非法输入。未接入设备，不能直接执行飞行。
- 回归通过 CUDA 构建的 4 项和 CPU 构建的 3 项自动测试。安装版另通过强制显卡数值测试、透视与正交视图的参数更新有限差分检验及无显示器模式的桌面测试。LAS 和 LAZ 的原始素材和批次图层均测试了平移、旋转和世界坐标读取。

## 此前独立检查

- 同一组原片分别输出 EPSG 32651 与垂直 EPSG 5773 的复合投影、旋转 14 度的局部坐标。GDAL 读取 DOM 的复合基准。LAS 1.4 读回两个 EPSG。未用独立地面控制点校核高程真值。
- 可信共享目录下用两个进程处理 51 张照片，一个辅助进程贡献 4 对，合计 50 对。合并 864,212 个稠密成果点，PLY 与单独运行逐字节相同。各节点的工作量随运行时序变化。
- [DJI Thermal SDK 1.9](https://www.dji.com/downloads/softwares/dji-thermal-sdk) 的十组样片中，54 张 R-JPEG 各自重建的温度 TIFF 与 SDK 浮点结果逐像素相同。普通 RTK 照片和非单通道温度 TIFF 拒收。没有使用温标进行现场精度验收，也没有把不同地点的 SDK 样片拼成一条航带。
- 合成与桌面测试覆盖九种语言的项目入口、停止后像对复用、滚动快门影像缩放、网格网线起点、巡检航段穿越和悬停距离。农业测试检查六条航带的五次零用量接驳、掩膜断开和 GeoPackage 回读。仿真检查不能替代设备联调。

## 验证依据

- [CUDA 与实拍航片实测](cuda.md) 记录 51 张原片、两个质量档、同一输出分辨率对照和 PLY 回读。未在源码、单元测试或文档截图中放入用户航片。POS 拟合误差和训练图像相似度均不能替代独立检查点。
- 纯 CPU 构建通过测绘、桌面和语言三项测试。CUDA 构建使用单张 RTX 5070 Laptop GPU，另执行 cuda_numeric 和强制 GPU 数值检查。
- 测绘测试覆盖合成航片空三、定标、高斯训练与续算、投影往返、原点、分块、融合点云、LAS/LAZ、点云控制检查、合成架空线、模拟视角和 KML、任务包、波段校正、处方估算、测温、XLSX、共享任务接续和避免重复领取。
- Qt 离屏测试实际创建临时项目，执行空三及重建，加载高斯、网格和 DOM，打开相机、拍摄范围、坐标变换和巡检窗口。检查日志筛选和跨项目停止排队。测试未替代完整交互验收。
