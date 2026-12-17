# SLAM 上手指南

## 目录

1. [准备环境](#1-准备环境)
2. [创建并进入容器](#2-创建并进入容器)
3. [依赖与下载源](#3-依赖与下载源)
4. [编译和验证](#4-编译和验证)
5. [运行入口](#5-运行入口)

## 1. 准备环境

在 X2 PC2（Jetson Orin NX、ARM64）宿主机用 `agi` 账号准备以下内容：

| 项目 | 要求 |
| --- | --- |
| 系统 | Ubuntu 22.04、ROS 2 Humble、CUDA |
| 容器 | rootless Podman、NVIDIA CDI、`agi` 的设备组 GID 映射 |
| 版本 | 面向 AimDK 1.2，固件与 SDK 同代 |
| SDK | 放在 `/home/agi/aimdk`，确认 `src/aimdk_msgs` 存在 |
| 基础镜像 | 预先导入 ARM64 的 `agi/aimdk-dev:dev` |

SDK 与版本信息从 [X2 AimDK 官网](https://x2-aimdk.agibot.com/)获取。
基础镜像 `agi/aimdk-dev:dev` 按官网 **快速开始 → 在容器中开发** 章节构建，该章节同时说明镜像源与容器运行方式。

把仓库放在 `/home/agi` 的非隐藏一级目录内，例如 `/home/agi/projects/slam`。启动脚本按原路径读写挂载这些一级目录，并将仓库绝对路径传给容器的 `SLAM_WS`。仓库和自定义配置使用的地图、标定文件都须在容器内可见。该自动挂载规则不覆盖 `/home/agi` 下的隐藏一级目录或散放文件。

## 2. 创建并进入容器

在 **PC2 宿主机的仓库根目录**执行。先进入仓库根目录（即包含 `container/` 的目录，且在 `/home/agi` 的非隐藏一级目录内），否则相对路径找不到脚本、也不会被自动挂载：

```bash
cd /home/agi/projects/slam   # 换成你实际放置本仓库的路径
pwd                          # 确认当前目录下有 container/
ls container/
```

执行前确认上一节的 SDK 与基础镜像 `agi/aimdk-dev:dev` 已就位，否则镜像构建会直接失败。确认 `pwd` 与 `container/` 存在后，再执行。镜像构建需要访问 apt 源，使用仓库内的 OpenCV 4.8.0 和 Livox 快照。镜像默认标记为 `agi/aimdk-slam:v1`。

```bash
bash container/build_image.sh
bash container/run.sh
podman exec -it aimdk-slam bash
```

默认镜像构建会校验并安装仓库内的 MiniZip 回补包 `1.1-8build1+aimdk1`，同时保留对应源码和校验材料，便于后续重建。

启动脚本配置挂载、GPU 和 DDS，并创建或复用 `aimdk-slam` 容器。默认内存上限为 12 GiB，可用 `MEMORY_LIMIT=16g bash container/run.sh` 调整。变更已有容器的配置或挂载时，先查看[容器重建说明](faq.md#4-容器配置冲突或看不到新目录)。

容器中的交互 Bash 和 `podman exec aimdk-slam bash -c '…'` 都会自动加载 `slam_env.sh`，依次加载 ROS、SDK 和 SLAM 环境（后两项只加载已有安装）。

## 3. 依赖与下载源

构建需要联网：`container/build_image.sh` 用 apt 安装系统包（清单见 [Dockerfile.slim](../../tools/podman_container/Dockerfile.slim)），`container/build.sh` 从 GitHub 克隆下表源码。

| 源码依赖 | Git 标签 |
| --- | --- |
| Livox-SDK2 | `v1.3.1` |
| livox_ros_driver2 | `1.2.6` |
| RTAB-Map | `0.23.7` |
| rtabmap_ros | `0.23.7-humble` |
| vision_opencv（cv_bridge、image_geometry） | `3.2.1` |

这些源码不随仓库分发，构建时下载到 `third_party/`。**网络超时或无法访问 GitHub 时，请自行更换下载源**，仓库不内置镜像站：

```bash
# GitHub 源码镜像
SLAM_GIT_MIRROR=https://ghfast.top/https://github.com/ bash container/build.sh
# 基础镜像离线导入
podman save agi/aimdk-dev:dev -o aimdk-dev-dev.tar   # 有网的机器
podman load -i aimdk-dev-dev.tar                      # PC2
```

apt 换源直接改基础镜像的 `/etc/apt/sources.list`，或修改 `Dockerfile.slim` 中 `apt-get update` 之前的位置。

## 4. 编译和验证

在 **SLAM 容器内**执行。完整编译需要容器可写 `/usr/local` 和 `/etc/ld.so.conf.d`。脚本会构建并检查 SDK 消息，下载上一节的外部源码或复用 `third_party/` 中的已有源码，并应用双目同步和 ICP 补丁。外部依赖构建完成后，再构建 CUDA 版 3D-BBS 与三个 SLAM ROS 包。RTAB-Map 须针对机器人系统的 ROS 和 Fast-CDR 从源码构建。Livox 用于编译依赖，E1R 点云由机器人固件提供。

MiniZip 回补源码单独随 `deploy_deps/minizip/` 提供。

```bash
cd "$SLAM_WS"
bash container/build.sh
```

默认编译并行度为 2，可用 `JOBS=1 bash container/build.sh` 降低内存占用。缺失的外部源码会通过 HTTP/1.1 浅克隆，每项最多尝试 3 次，每次限时 120 秒。完整构建成功后，可用 `bash tools/build_slam.sh --slam-only` 重编 3D-BBS 和三个 SLAM 包。请在容器内维护构建缓存，避免与宿主机混用。

克隆超时按上一节设置 `SLAM_GIT_MIRROR` 重试；该变量只在 `container/build.sh` 生效，`--slam-only` 不会下载源码。

看到 `Done.` 后，退出当前 Bash 并从宿主机重新进入容器，让新 Bash 自动加载产物。以下检查应显示 SLAM 工作区中的包路径和 `/usr/local/bin/rtabmap-export`。

```bash
ros2 pkg prefix fast_lio
ros2 pkg prefix fastlio_bbs_localization
ros2 pkg prefix fastlio_pcd_localization
command -v rtabmap-export
```

## 5. 运行入口

建图和定位共用 `fast_lio` 的 `fastlio_rtabmap_rgb.launch.py`。可先在容器内查看参数。

```bash
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py --show-args
```

定位默认可能驱动腰部运动。由现场人员在确认场地安全、急停可用后亲自执行。建图、地图导出、定位及与感知、PnC 的衔接见[使用示例](usage-examples.md)，排查见[常见问题](faq.md)。
