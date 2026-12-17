# 第三方组件声明

**简体中文** | [English](THIRD_PARTY_NOTICES.md)

本仓库中由 AgiBot 原创的代码和文档以根目录 [LICENSE](LICENSE) 的木兰宽松许可证第 2 版授权。
该许可证的版权归属与对外授权范围仍须由公司最终确认，详见 [LICENSES-cn.md](LICENSES-cn.md#公开前待办)。
本文件列出随仓库包含的第三方代码、随 Git 保存的二进制快照，以及构建时由脚本另行下载的外部依赖。

**本文件不改变任何第三方组件的许可，也不替代各组件目录内的 LICENSE/NOTICE 原文。**
各组件许可的完整核查记录、待办事项和已知缺口见 [LICENSES-cn.md](LICENSES-cn.md)。

## 1. 随仓库包含的第三方源码

| 组件 | 位置 | 许可类型 | 上游地址 |
| --- | --- | --- | --- |
| FAST-LIO / FAST-LIO2（Livox 版衍生） | `src/fast_lio/` | GPL-2.0（`package.xml` 与目录内 LICENSE）；其中 LOAM 派生的部分文件保留 BSD-3-Clause 文件头 | <https://github.com/hku-mars/FAST_LIO> |
| ikd-Tree | `src/fast_lio/include/ikd-Tree/` | GPL-2.0 | <https://github.com/hku-mars/ikd-Tree> |
| IKFoM toolkit | `src/fast_lio/include/IKFoM_toolkit/` | BSD-3-Clause（文件头保留香港大学版权声明） | <https://github.com/hku-mars/IKFoM> |
| matplotlibcpp | `src/fast_lio/include/matplotlibcpp.h` | 文件内无许可声明，上游许可待核实 | <https://github.com/lava/matplotlib-cpp> |
| 3D-BBS | `src/3d_bbs/` | MIT（Copyright (c) 2023 KokiAoki） | <https://github.com/KOKIAOKI/3d_bbs> |
| Scan Context（E1R 适配版） | `src/fastlio_scancontext/include/scancontext/Scancontext.{h,cpp}` | 源自 gisbi-kim/scancontext；上游许可待核实，`package.xml` 声明 Apache-2.0 | <https://github.com/gisbi-kim/scancontext> |
| nanoflann | `src/fastlio_scancontext/include/scancontext/nanoflann.hpp` | BSD-3-Clause（Muja、Lowe、Blanco 版权） | <https://github.com/jlblancoc/nanoflann> |
| KDTreeVectorOfVectorsAdaptor | `src/fastlio_scancontext/include/scancontext/KDTreeVectorOfVectorsAdaptor.h` | BSD-3-Clause（Jose Luis Blanco） | <https://github.com/jlblancoc/nanoflann> |
| rtabmap_sync / stereo_sync（改造后源码） | `patches/rtabmap_sync/` | BSD-3-Clause（IntRoLab / Université de Sherbrooke 版权） | <https://github.com/introlab/rtabmap_ros> |
| RTAB-Map ICP 补丁 | `patches/rtabmap/*.patch` | 对 BSD-3-Clause 代码的修改，遵循 RTAB-Map 原许可 | <https://github.com/introlab/rtabmap> |

自研的 `src/fastlio_pcd_localization/`、`src/fastlio_bbs_localization/`、`src/fastlio_scancontext/` 三个包的
目录内暂无独立 LICENSE 文件，`package.xml` 的许可字段尚未经权利人确认，详见 [LICENSES-cn.md](LICENSES-cn.md#已有声明)。

## 2. 随 Git 保存的依赖快照

| 组件 | 位置 | 许可类型 | 上游地址 |
| --- | --- | --- | --- |
| OpenCV 4.8.0（ARM64 头文件与二进制） | `deploy_deps/host_usr_local_opencv_livox.tar.gz` | Apache-2.0，部分文件保留历史 BSD 声明 | <https://github.com/opencv/opencv> |
| Livox-SDK2 v1.3.1（头文件与共享库） | 同上 | MIT，内嵌 FastCRC / RapidJSON / spdlog / fmt | <https://github.com/Livox-SDK/Livox-SDK2> |
| Eigen 3.4.0 | `deploy_deps/licenses/eigen-3.4.0/` | 主要为 MPL-2.0，部分文件另有 BSD/LGPL 条款 | <https://gitlab.com/libeigen/eigen> |
| ADE v0.1.2a | `deploy_deps/licenses/ade-v0.1.2a/` | Apache-2.0 | <https://github.com/opencv/ade> |
| FLANN | `deploy_deps/licenses/archive-evidence/` | BSD-3-Clause | <https://github.com/flann-lib/flann> |
| MiniZip（CVE-2023-45853 回补包） | `deploy_deps/minizip/` | zlib 许可，沿用 Debian `minizip` 打包 | <https://github.com/madler/zlib> |

快照的来源提交、文件级 SHA-256 和逐文件来源见 [deploy_deps/LICENSES.md](deploy_deps/LICENSES.md) 与
[deploy_deps/licenses/UPSTREAM_FILES.json](deploy_deps/licenses/UPSTREAM_FILES.json)。
快照中的许可材料随镜像一并安装到 `/usr/local/share/licenses/aimdk-slam-deps/`。

## 3. 构建时另行下载的依赖（不随仓库分发）

`container/build.sh` 会按固定标签克隆到 `third_party/`，由使用者自行取得并遵循其实际版本的许可：

| 组件 | 固定版本 | 许可类型 | 上游地址 |
| --- | --- | --- | --- |
| Livox-SDK2 | `v1.3.1` | MIT | <https://github.com/Livox-SDK/Livox-SDK2> |
| livox_ros_driver2 | `1.2.6` | MIT | <https://github.com/Livox-SDK/livox_ros_driver2> |
| RTAB-Map | `0.23.7` | BSD-3-Clause | <https://github.com/introlab/rtabmap> |
| rtabmap_ros | `0.23.7-humble` | BSD-3-Clause | <https://github.com/introlab/rtabmap_ros> |
| vision_opencv（cv_bridge、image_geometry） | `3.2.1` | Apache-2.0（部分文件 BSD） | <https://github.com/ros-perception/vision_opencv> |
| GTSAM（仅 `fastlio_scancontext` 需要） | 随系统安装 | BSD-3-Clause | <https://github.com/borglab/gtsam> |

## 4. 运行环境依赖

ROS 2 Humble、CUDA、NVIDIA 驱动与 CDI、Ubuntu 系统库，以及 AimDK SDK 与 `agi/aimdk-dev:dev` 基础镜像，
均由使用者从其官方渠道取得，遵循各自条款；本仓库不重新授权、也不随仓库分发这些内容。

## 5. 修改说明

对上游代码的改动位置、改动内容和适用条款见：

- FAST-LIO 系列改动：`src/fast_lio/` 内文件头保留原始版权声明；新增文件（TF 桥、栅格保存器、PCD 导出器等）属于自研贡献，其权利人、授权范围与是否随根 LICENSE 发布仍待公司确认
- RTAB-Map 改动：[patches/rtabmap/README.md](patches/rtabmap/README.md)
- rtabmap_sync 改动：[patches/rtabmap_sync/README.md](patches/rtabmap_sync/README.md)

分发包含 GPL-2.0 代码的二进制时，应按 GPL v2 第 1–3、9 条履行对应源码与构建脚本的交付义务。
本文件及仓库内的链接不视为已满足该义务，具体安排见 [LICENSES-cn.md](LICENSES-cn.md#公开前待办)。
