# 尚待补齐的功能

编号保留本地 HTML 的顺序。按[可见光刺点操作复核](ground-control.md)重新列入 84、89 和 92。当前列出 11 项已知限制和 12 项不纳入内容，其他模块仍需逐项进行操作验收。

## 部分

| 编号 | 模块 | 手册条目 | 说明 |
|---:|---|---|---|
| 22 | 首页与任务库 | [转交已安装的大疆智模编辑](https://terra.dji.com/user-manual/cn/interface-introduction/main-screen.html) | 任务库和项目内可分别选择编辑三维网格或点云，打开关联 DMEP、导出可迁移网格目录或用本机程序打开点云。无法新建智模原生工程，未在安装智模的 Windows 端验收 |
| 41 | 账号与偏好 | [选择界面语言，共九种](https://terra.dji.com/user-manual/cn/more-features/settings.html) | 九种界面语言可选并保存，581 行九列词条覆盖主页、项目、交接、导出和常用对话框，逐语言检查通过。部分译文由本地模型辅助，部分专业词条有待校订，动态错误、报告和说明仍有中文 |
| 84 | 坐标与控制点 | [导入 TXT 或 CSV 点文件并匹配坐标系和数据列](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/GCP.html) | TXT、CSV、TSV 格式预览，跳行、列名、分隔符、精度、已知 EPSG、任意坐标及对应 WGS 84。未支持在像控点导入框直接读自定义 PRJ |
| 89 | 坐标与控制点 | [按素材使用自动像控辅助](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/GCP.html) | 已有空三后支持单片参考的辅助匹配及黑白对角靶标检测。真实 RTK 纹理匹配与合成靶标通过，缺少外业靶标真值和自动识别率验证 |
| 92 | 坐标与控制点 | [切换是否使用影像 POS 约束](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/GCP.html) | 按点精度和可选 POS 加权。新批次不超过 240 个机位且保存了观测时联合平差，其余采用加权配准。POS 精度沿用项目设置 |
| 127 | 三维网格 | [开启成果适配大疆智模以预生成交接文件](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/3D-mesh.html) | 按空间切分 B3DM，单块不超过 22 万三角面。可导出 PLY、清单、AT XML 和校正照片。实测 8 块合计 1708028 面，51 张照片引用及 62 份摘要回读一致。仍缺少原生 DMEP 和智模兼容性验收 |
| 128 | 三维网格 | [将网格或点云转交智模，实际编辑在独立应用中完成](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/3D-mesh.html) | 任务库和项目内可分别选择编辑三维网格或点云，打开关联 DMEP、导出可迁移网格目录或用本机程序打开点云。无法新建智模原生工程，未在安装智模的 Windows 端验收 |
| 167 | 激光雷达 | [进行 POS 解算](https://terra.dji.com/user-manual/cn/lidar/importing-data.html) | 原始基站 RTCM3 与本地 OBS、DAT，支持 MRK 或手动 GPST、姿态或带锚点惯导、杆臂和投影。实采 GNSS 2327 历元，用模拟惯导完成联合轨迹。未经实机 RTB、IMU、LDR 验证，未实现完整设备组合导航 |
| 174 | 激光雷达 | [运行自标定并按需导出标定文件](https://terra.dji.com/user-manual/cn/lidar/basic-parameters.html) | 用组合姿态与三条以上交叉航带的孤立回波自动配对，或导入带编号同名点。安装角拟合通过独立留点检查后导出本地 JSON，限本机投影使用，不能写入禅思雷达 |
| 288 | 精细化巡检 | [传至遥控器，在 DJI Pilot 2 航线库导入，执行端另行核查](https://terra.dji.com/user-manual/cn/detailed-inspection/route-export-and-execution.html) | 右上导出可视化 KML。M3E 或 M3T 广角可另导出 KMZ 草稿。支持选择挂载介质、回读比对、坐标和双文档核对，拒绝损坏文件与覆盖。未接遥控器，未经 Pilot 2 实机导入或执行验证 |
| 324 | 支持与诊断 | [为异常任务提交报告及辅助日志，先确认数据上传范围](https://terra.dji.com/user-manual/cn/more-features/report.html) | 预览文本、可选原始记录及截图经确认后可向自有 HTTPS 提交，支持 ZIP 本地导出、回读、取消和回执。已测附件范围和表单。未接入 DJI 官方反馈服务，未上传数据 |

## 不纳入

| 编号 | 模块 | 手册条目 | 说明 |
|---:|---|---|---|
| 26 | 账号与偏好 | [在线登录后激活并绑定设备](https://terra.dji.com/user-manual/cn/overview/activation-and-binding.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 27 | 账号与偏好 | [离线环境按许可证流程激活](https://terra.dji.com/user-manual/cn/overview/activation-and-binding.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 28 | 账号与偏好 | [检查账号与登录状态](https://terra.dji.com/user-manual/cn/more-features/user-center.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 29 | 账号与偏好 | [管理许可证、查看购买和绑定信息](https://terra.dji.com/user-manual/cn/more-features/user-center.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 30 | 账号与偏好 | [按证书资格申请解绑，试用证书不支持](https://terra.dji.com/user-manual/cn/more-features/user-center.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 33 | 账号与偏好 | [退出账号](https://terra.dji.com/user-manual/cn/more-features/user-center.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 34 | 账号与偏好 | [查看解禁证书列表](https://terra.dji.com/user-manual/cn/interface-introduction/main-screen.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 36 | 账号与偏好 | [通过官网申请或核查设备附带试用资格](https://terra.dji.com/user-manual/cn/overview/software-trial.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 136 | 高斯泼溅 3DGS | [TerraGS 为必选原生格式](https://terra.dji.com/user-manual/cn/visible-light-reconstruction/gaussian-splatting.html) | 本轮按用户要求排除，保留原编号供查阅 |
| 169 | 激光雷达 | [禅思激光雷达云 PPK 有地区和在线许可限制](https://terra.dji.com/user-manual/cn/overview/software-version.html) | 本轮按用户要求排除，保留原编号供查阅 |
| 318 | 集群管理 | [概览和详细授权表对集群的表述有差异，按实际证书核验](https://terra.dji.com/user-manual/cn/cluster-reconstruction/function-overview.html) | 本轮排除账号登录、证书、授权、试用及解禁权限核验 |
| 326 | 支持与诊断 | [部分证书的失败任务上报后可由云端尝试重建并返回结果](https://terra.dji.com/user-manual/cn/interface-introduction/main-screen.html) | 本轮按用户要求排除，保留原编号供查阅 |
