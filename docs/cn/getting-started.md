# SLAM 上手指南

## 目录

1. [准备环境](#1-准备环境)
2. [创建并进入容器](#2-创建并进入容器)
3. [依赖与下载源](#3-依赖与下载源)
4. [编译和验证](#4-编译和验证)
5. [只读检查实时传感器](#5-只读检查实时传感器)
6. [首次建图和保存](#6-首次建图和保存)

[English](../en/getting-started.md) · [仓库首页](../../README-cn.md)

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
按对应 SDK 版本的厂商说明取得 ARM64 的 `agi/aimdk-dev:dev`（如官网提供 **快速开始 → 在容器中开发** 章节，可从该处查找）。本仓库不提供 SDK 或基础镜像。构建不会自动拉取基础镜像（`--pull=never`）；若无法取得所需 SDK 或构建、导入兼容镜像，请停在这里。本次未重新核实这些资源的公开可访问性。

部署脚本要求将 SDK 放在 `/home/agi/aimdk`。仓库则放在你选择的路径，推荐使用 PC2 用户目录中非隐藏路径，例如 `~/projects/slam`，以便访问工作区和地图。启动脚本按原路径挂载 `/home/agi` 下非隐藏的一级目录，把实际仓库路径传给容器的 `SLAM_WS`（不在这些挂载内时会单独挂载仓库）。其他用户文件（如自定义标定）要放到已挂载目录；`/home/agi` 下的散放文件和隐藏目录通常不会自动挂载。

## 2. 创建并进入容器

**执行位置：PC2 宿主机，以 `agi` 身份在 Bash 中进入实际仓库根目录**（含 `container/`）。下列检查应列出启动脚本和 SDK 包目录，镜像检查应成功退出。

```bash
pwd
ls container/
ls -d /home/agi/aimdk/src/aimdk_msgs
podman image exists agi/aimdk-dev:dev
```

执行前确认上一节的 SDK 与基础镜像 `agi/aimdk-dev:dev` 已就位，否则后续构建或启动可能失败。确认 `pwd` 与 `container/` 存在后，再执行。镜像构建需要访问 apt 源，使用仓库内的 OpenCV 4.8.0 和 Livox 快照。镜像默认标记为 `agi/aimdk-slam:v1`。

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

这些源码不随仓库分发，构建时下载到 `third_party/`。仓库没有配置或背书第三方镜像。若 GitHub 或 apt 源不可访问，请使用组织批准的下载源，并在编译前核对得到的标签、提交和校验值。基础镜像可以离线传输，但仍必须是所需的 ARM64 `agi/aimdk-dev:dev` 镜像：

**执行位置：已取得镜像的 ARM64 联网构建机，存放传输归档的目录。**

```bash
podman save agi/aimdk-dev:dev -o aimdk-dev-dev.tar
```

**执行位置：PC2 宿主机，以 `agi` 身份进入传入归档所在目录。**

```bash
podman load -i aimdk-dev-dev.tar
```

apt 换源直接改基础镜像的 `/etc/apt/sources.list`，或修改 `Dockerfile.slim` 中 `apt-get update` 之前的位置。由于本项目尚未核实公开镜像，文档不提供镜像 URL。

## 4. 编译和验证

在 **SLAM 容器内**执行。完整编译需要容器可写 `/usr/local` 和 `/etc/ld.so.conf.d`。脚本会构建并检查 SDK 消息，下载上一节的外部源码或复用 `third_party/` 中的已有源码，并应用双目同步和 ICP 补丁。外部依赖构建完成后，再构建 CUDA 版 3D-BBS 与三个 SLAM ROS 包。RTAB-Map 须针对机器人系统的 ROS 和 Fast-CDR 从源码构建。Livox 用于编译依赖，E1R 点云由机器人固件提供。

MiniZip 回补源码单独随 `deploy_deps/minizip/` 提供。

```bash
cd "$SLAM_WS"
bash container/build.sh
```

默认编译并行度为 2，可用 `JOBS=1 bash container/build.sh` 降低内存占用。缺失的外部源码会通过 HTTP/1.1 浅克隆，每项最多尝试 3 次，每次限时 120 秒。完整构建成功后，可用 `bash tools/build_slam.sh --slam-only` 重编 3D-BBS 和三个 SLAM 包。请在容器内维护构建缓存，避免与宿主机混用。

克隆超时见[依赖下载排查](faq.md#2-外部依赖下载或编译失败)。`--slam-only` 不会下载源码。

看到 `Done.` 后，退出当前 Bash 并从宿主机重新进入容器，让新 Bash 自动加载产物。以下检查应显示 SLAM 工作区中的包路径和 `/usr/local/bin/rtabmap-export`。

```bash
ros2 pkg prefix fast_lio
ros2 pkg prefix fastlio_bbs_localization
ros2 pkg prefix fastlio_pcd_localization
command -v rtabmap-export
```

## 5. 只读检查实时传感器

首次示例使用 X2 的实时雷达、IMU 和双目相机数据。仓库未附带离线示例数据；没有实机时，不要把编译和包路径检查当作建图验证。以下流程经过源码静态核对，本次未在实机复跑。

1. **请厂商或现场维护方确认固件侧前置条件。** 启动本仓库 SLAM 前，原生 SLAM 和导航任务应处于非活动状态，不能发布冲突的坐标变换；雷达、双目相机和机器人坐标变换发布端必须继续可用。本仓库不会配置固件导航模式。这里没有已核实的公开流程用于切换、回读和恢复该模式，或单独停止原生 SLAM；不要猜测服务名，也不要用本仓库启动参数代替固件切换。若不能确认对应固件的所需状态及安全恢复方式，请勿启动。
2. **只读检查现场输入，不下发运动指令。** 在 `aimdk-slam` 容器 Bash 的仓库根目录（`cd "$SLAM_WS"`）逐项执行。`timeout` 避免无数据时一直等待。

   ```bash
   timeout 10s ros2 topic echo /aima/hal/sensor/lidar_chest_front/lidar_pointcloud --field header --once --qos-reliability best_effort
   timeout 10s ros2 topic echo /aima/hal/sensor/lidar_chest_front/imu --field header --once --qos-reliability best_effort
   timeout 10s ros2 topic echo /aima/hal/sensor/stereo_head_front_left/camera_info --field header --once
   timeout 10s ros2 topic echo /aima/hal/sensor/stereo_head_front_right/camera_info --field header --once
   test -S /tmp/aimrt_dmabuf_aima_hal_sensor_stereo_head_front_left_rgb_image.sock
   test -S /tmp/aimrt_dmabuf_aima_hal_sensor_stereo_head_front_right_rgb_image.sock
   timeout 10s ros2 run tf2_ros tf2_echo base_link lidar_chest_front
   ```

   每条话题应返回含有效时间戳和坐标帧的消息头。两次 socket 检查都应成功；这只确认 DMA-BUF 套接字存在，不证明有图像帧。TF 是 ROS 2 的坐标变换系统，应能看到 `base_link` 到雷达的变换；再将命令中的 `lidar_chest_front` 分别替换为 `CameraInfo` 打印的左右相机帧，核对相机安装链。没有输出就超时、或找不到套接字，都不算通过，见 [DDS 和传感器排查](faq.md#3-找不到包或收不到话题)。

3. **确认标定。** 示例默认读取容器中的 `/home/agi/open_perception/config/stereo_extrinsic.json`（`stereo_extrinsic_file`）。本机有其他实测标定文件时，启动时将容器内可读的文件路径传给该参数。文件不可用时桥接尝试 `CameraInfo` 和左右相机相对 TF。名义 TF 兜底只适合联通检查，不能证明标定或地图质量。

## 6. 首次建图和保存

1. 核对以下设置。使用未用过的地图名，启动入口会拒绝覆盖已有数据库。工作区必须可写且有足够磁盘空间。默认启动入口在收到电量不高于 15% 或目标目录中已有 20 张地图时拒绝启动。收不到电量数据时请现场确认；告警后继续启动不等于电量检查通过。

   | 参数 | 首跑设置 | 用途 |
   | --- | --- | --- |
   | `mode` | `mapping` | 本仓库的建图模式，不切换固件模式。 |
   | `database_path` | `$SLAM_WS/rtabmap_maps/site.db` | 仓库内的新数据库；`site` 为示例名。 |
   | `stereo_extrinsic_file` | 默认或上一节第 3 步的实测文件 | 左右相机标定。 |
   | `grid_map_saver_enabled` | 保持 `true` | 正常退出时保存最后一帧二维栅格。 |

2. **执行位置：`aimdk-slam` 容器 Bash，仓库根目录。** 首次只运行建图入口，它不会启动定位用的自动摆腰辅助节点。此示例不下发运动指令。

   ```bash
   cd "$SLAM_WS"
   MAP_NAME=site
   mkdir -p rtabmap_maps
   ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
     mode:=mapping \
     database_path:="$SLAM_WS/rtabmap_maps/$MAP_NAME.db"
   ```

3. **执行位置：另一个 `aimdk-slam` 容器 Bash，仓库根目录。** 确认左右校正图像都有数据、栅格宽度非零。这些命令只订阅；若无输出，先排查输入链路，不要据此判断地图质量。静态检查仅覆盖传感器当前看得到的区域。

   ```bash
   timeout 15s ros2 topic echo /stereo_bridge/left/image_rect --field header --once
   timeout 15s ros2 topic echo /stereo_bridge/right/image_rect --field header --once
   timeout 30s ros2 topic echo /rtabmap/map --field info.width --once --qos-durability volatile
   ```

4. **执行位置：原启动终端，退出后仍在容器 Bash 的仓库根目录。** 按一次 **Ctrl+C**，等待正常退出。保存器收到栅格才写盘，查看 `grid_map_saver: saved map to` 日志。检查三个文件均非空、YAML 的 `image:` 字段指向配套的 PGM。使用第 2 步同一个地图名。

   ```bash
   test -s "rtabmap_maps/$MAP_NAME.db" &&
     test -s "rtabmap_maps/map2d/$MAP_NAME.yaml" &&
     test -s "rtabmap_maps/map2d/$MAP_NAME.pgm" &&
     grep '^image:' "rtabmap_maps/map2d/$MAP_NAME.yaml"
   ```

5. 栅格文件缺失时，先查 `/rtabmap/map` 和保存器退出日志，不要把单独的数据库当作完整地图。若现场维护方调整过厂商侧状态，请由其恢复并回读确认。下一步见 [PCD 导出和定位](usage-examples.md)。不能仅凭文件检查通过便接入下游导航。
