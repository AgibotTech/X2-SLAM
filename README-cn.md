# AgiBot X2 SLAM

**简体中文** | [English](README.md)

[![灵犀 X2 SLAM 建图演示](docs/assets/mapping-cover.png)](docs/assets/mapping.mp4)

## 1. 项目简介

SLAM 指同时定位与建图。本项目让灵犀 X2 用雷达、惯性测量单元（IMU）和双目相机建立环境地图，并在已有地图里找回自己的位置。建图可保存地图数据库和二维栅格图，也可以从数据库导出 PCD 点云文件；二维栅格图可供导航使用。

本项目复用 FAST-LIO2 的雷达里程计、RTAB-Map 的建图能力和 3D-BBS 的全局定位能力，并针对 X2 增加了传感器接入、地图导出和启动时的定位流程。

**第一次使用：**从[上手指南](docs/cn/getting-started.md)开始。首次建图需要 X2 的实时传感器数据，仓库不附带离线示例数据。

## 2. 运行平台与版本

| 项目 | 要求 |
| --- | --- |
| 机器人 | 灵犀 X2，PC2（Jetson Orin NX，ARM64） |
| 版本 | 基于 **AimDK 1.2**，固件与 SDK 须同代 |
| 系统 | Ubuntu 22.04、ROS 2 Humble、CUDA |
| 容器 | rootless Podman，需 NVIDIA CDI 与设备组 GID 映射 |
| 账号 | `agi` |

## 3. 安全声明

**本模块是参考实现，按现状提供，不构成对机器人导航安全性、定位精度或建图质量的任何保证。**
使用者需自行完成场地评估、参数标定和运行验收，并自行承担使用本模块产生的一切后果。

使用前必须确认以下事项：

1. **启动前确认厂商侧运行状态。** 原生导航和可能冲突的 SLAM 任务不能发布竞争性的坐标变换，但雷达、相机和机器人 TF 发布端必须继续可用。本仓库不配置固件模式，也没有已核实的公开流程用于停止、切换、回读或恢复厂商任务。不要根据本 README 猜测服务名或停止进程；请由现场维护方确认当前固件的准确流程。只读检查见[上手指南](docs/cn/getting-started.md#5-只读检查实时传感器)。

2. **下游集成需要单独验证。** 本模块只负责定位和建图，不控制导航。它提供 `map → body_zup` 坐标变换链和地图文件；这些输出不代表已经验证与特定导航或感知栈的兼容性。
3. **运动风险。** 定位入口默认会驱动腰部摆扫，机器人可能产生实际动作。必须由现场人员确认场地清空、
   无遥操冲突、硬件急停可用并全程可触达后，由现场人员亲自执行。
4. **急停优先。** 紧急情况一律优先使用硬件急停，本模块不提供任何软件急停替代方案。

本模块的定位、建图结果不替代机器人原生的安全保护和避障机制，也不作为碰撞风险的唯一依据。
集成到感知、PnC 或整机自主导航前，须在隔离环境完成充分验证。

## 4. 获取 SDK

SDK 与版本信息从灵犀 X2 官网获取：

<https://x2-aimdk.agibot.com/>

将 SDK 放在 `/home/agi/aimdk`，确认 `src/aimdk_msgs` 存在；并预先导入 ARM64 基础镜像 `agi/aimdk-dev:dev`。

上面的 SDK 路径是脚本要求；仓库路径可自行选择，`~/projects/slam` 仅作示例。见[挂载规则](docs/cn/getting-started.md#1-准备环境)。

## 5. 上游项目与改编说明

本模块在多个开源项目基础上适配灵犀 X2，主要改动集中在传感器接入（E1R 点云、双目 DMA-BUF 桥接）、
RTAB-Map 双目同步与 ICP 参数、以及 PCD / 3D-BBS 冷启动定位链路。各组件的许可与完整来源见
[THIRD_PARTY_NOTICES-cn.md](THIRD_PARTY_NOTICES-cn.md)。

| 上游项目 | 许可 | 在本模块中的位置 | 主要改编 |
| --- | --- | --- | --- |
| [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) | GPL-2.0 | `src/fast_lio/` | 增加 RoboSense E1R 点云解析、TF 桥、栅格保存器、PCD 导出器；保留 Livox 与 LOAM 原始声明 |
| [ikd-Tree](https://github.com/hku-mars/ikd-Tree) | GPL-2.0 | `src/fast_lio/include/ikd-Tree/` | 原样引入，未改动核心算法 |
| [IKFoM](https://github.com/hku-mars/IKFoM) | BSD-3-Clause | `src/fast_lio/include/IKFoM_toolkit/` | 原样引入，保留香港大学版权头 |
| [RTAB-Map](https://github.com/introlab/rtabmap) | BSD-3-Clause | `third_party/rtabmap`（构建时下载）、`patches/rtabmap/` | 新增 `Icp/MaxCorrespondenceAngle` 法向夹角筛选与 `RGBD/LocalIcpFallback` 局部雷达补充验证 |
| [rtabmap_ros](https://github.com/introlab/rtabmap_ros) | BSD-3-Clause | `third_party/rtabmap_ros`（构建时下载）、`patches/rtabmap_sync/` | 重写 `stereo_sync`：camera_info 独立缓存、双目二路同步、可选 δR 二次校正 |
| [3D-BBS](https://github.com/KOKIAOKI/3d_bbs) | MIT | `src/3d_bbs/`、`src/fastlio_bbs_localization/` | 增加 ROS 2 服务触发的重定位适配层，供冷启动全局搜索使用 |
| [Scan Context](https://github.com/gisbi-kim/scancontext) | 待核实（`package.xml` 声明 Apache-2.0） | `src/fastlio_scancontext/` | 移除 OpenCV/cv_bridge 依赖，参数改为可配置成员，适配 E1R 室内约 20 m 量程；当前不参与默认构建 |
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | MIT | `third_party/Livox-SDK2`（构建时下载） | 仅作编译依赖；E1R 点云由机器人固件提供 |
| [vision_opencv](https://github.com/ros-perception/vision_opencv) | Apache-2.0 | `third_party/vision_opencv`（构建时下载） | 原样使用 `cv_bridge`、`image_geometry` |

另外，`deploy_deps/` 中随 Git 保存了 OpenCV 4.8.0 与 Livox-SDK2 的 ARM64 头文件和二进制快照，
以及 MiniZip 安全回补包；来源提交、逐文件 SHA-256 和许可材料见 [deploy_deps/LICENSES.md](deploy_deps/LICENSES.md)。

## 6. 文档

首次部署从上手指南开始，依次完成环境准备、镜像构建、容器启动和编译：

- [上手指南](docs/cn/getting-started.md) — 环境准备、依赖来源、传感器只读检查、首次建图
- [使用示例](docs/cn/usage-examples.md) — 导出 PCD、静态定位、启动参数
- [接口参考](docs/cn/interfaces.md) — 传感器、输入与输出接口
- [架构说明](docs/cn/architecture.md) — 建图与定位时序
- [常见问题](docs/cn/faq.md) — 构建、挂载、双目与定位排查

## 7. 许可证

根目录 [LICENSE](LICENSE) 存放木兰宽松许可证第 2 版文本，拟仅用于本项目原创成果；版权归属、对外授权范围和发布批准仍待审核。
第三方组件（FAST-LIO、RTAB-Map、3D-BBS、Scan Context、Livox、OpenCV 等）适用各自的许可证，
清单见[第三方组件声明](THIRD_PARTY_NOTICES-cn.md)。

各组件授权、依赖快照说明及发布检查见 [LICENSES-cn.md](LICENSES-cn.md)。
该文件同时记录了尚未关闭的许可材料缺口，公开发布前仍需完成审核；本仓库当前不应被整体标记为
GPL、MIT 或 Apache-2.0 中的任何一种。
