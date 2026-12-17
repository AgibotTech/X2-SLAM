# AgiBot X2 SLAM

**简体中文** | [English](README.md)

[![灵犀 X2 SLAM 建图演示](docs/assets/mapping-cover.png)](docs/assets/mapping.mp4)

## 1. 功能说明

为灵犀 X2 提供建图与定位能力：

- **建图**：RTAB-Map 双目 + 激光，输出 `.db`、二维栅格与 PCD。
- **定位**：基于同一张地图进行冷启动定位，支持 PCD / 3D-BBS 全局重定位。

建图与定位的启动方式见[使用示例](docs/cn/usage-examples.md)。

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

1. **关闭原生 SLAM。** 原生导航由 `slam`、`map_manager`、`pnc`、`perception` 等多个程序组成，
   各自独立启停，只关闭其中与本模块冲突的 `slam` 即可，其余保持运行。
   现场操作步骤见[使用示例](docs/cn/usage-examples.md#1-准备)。

2. **可与闭源 PnC、感知搭配使用。** 本模块只提供定位与建图，输出 `map → body_zup` TF 和地图文件，
   下游导航可用机器人闭源 PnC 或其他导航栈。
3. **运动风险。** 定位入口默认会驱动腰部摆扫，机器人可能产生实际动作。必须由现场人员确认场地清空、
   无遥操冲突、硬件急停可用并全程可触达后，由现场人员亲自执行。
4. **急停优先。** 紧急情况一律优先使用硬件急停，本模块不提供任何软件急停替代方案。

本模块的定位、建图结果不替代机器人原生的安全保护和避障机制，也不作为碰撞风险的唯一依据。
集成到感知、PnC 或整机自主导航前，须在隔离环境完成充分验证。

## 4. 获取 SDK

SDK 与版本信息从灵犀 X2 官网获取：

<https://x2-aimdk.agibot.com/>

将 SDK 放在 `/home/agi/aimdk`，确认 `src/aimdk_msgs` 存在；并预先导入 ARM64 基础镜像 `agi/aimdk-dev:dev`。

本仓库需放在 `/home/agi` 下的非隐藏一级目录，例如 `/home/agi/projects/slam`，启动脚本按此路径挂载。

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

- [上手指南](docs/cn/getting-started.md) — 环境准备、容器构建、依赖换源、编译验证
- [使用示例](docs/cn/usage-examples.md) — 建图、导出 PCD、定位、启动参数
- [接口参考](docs/cn/interfaces.md) — 传感器、输入与输出接口
- [架构说明](docs/cn/architecture.md) — 建图与定位时序
- [常见问题](docs/cn/faq.md) — 构建、挂载、双目与定位排查

## 7. 许可证

本仓库原创代码与文档采用[木兰宽松许可证第 2 版](LICENSE)。
第三方组件（FAST-LIO、RTAB-Map、3D-BBS、Scan Context、Livox、OpenCV 等）适用各自的许可证，
清单见[第三方组件声明](THIRD_PARTY_NOTICES-cn.md)。

各组件授权、依赖快照说明及发布检查见 [LICENSES-cn.md](LICENSES-cn.md)。
该文件同时记录了尚未关闭的许可材料缺口，公开发布前仍需完成审核；本仓库当前不应被整体标记为
GPL、MIT 或 Apache-2.0 中的任何一种。
