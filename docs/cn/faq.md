# SLAM 常见问题

## 目录

1. [镜像构建或设备访问失败](#1-镜像构建或设备访问失败)
2. [外部依赖下载或编译失败](#2-外部依赖下载或编译失败)
3. [找不到包或收不到话题](#3-找不到包或收不到话题)
4. [容器配置冲突或看不到新目录](#4-容器配置冲突或看不到新目录)
5. [双目桥接退出或定位未交接](#5-双目桥接退出或定位未交接)

## 1. 镜像构建或设备访问失败

- 找不到基础镜像时，在 PC2 宿主机用 `agi` 运行 `podman image exists agi/aimdk-dev:dev` 并检查退出状态。构建脚本使用 `--pull=never`，需提前导入基础镜像；导入方式见[依赖与下载源](getting-started.md#3-依赖与下载源)。若 apt 下载或快照校验失败，分别检查 apt 源连通性或仓库内的 `deploy_deps/host_usr_local_opencv_livox.tar.gz`。
- GPU 不可见或脚本提示设备 GID 未映射时，在 PC2 宿主机检查 NVIDIA CDI、rootless Podman 和 `agi` 的 `/etc/subgid` 映射。

## 2. 外部依赖下载或编译失败

- HTTP/1.1 浅克隆重试耗尽时，可在联网机器按脚本报出的地址和标签浅克隆，连同 `.git` 复制到报错指定的 `third_party/` 子目录。脚本核对 `origin` 和 `HEAD`。若已有目录的来源、版本或补丁不符，先检查并保留本地改动。
- 缺少 `rtabmap/utilite/UPlot.h` 时，检查 Qt 开发依赖是否齐全、CMake 是否找到 Qt，再用干净构建目录和 `WITH_QT=ON` 重新配置。
- 编译因内存不足中断时，在容器内使用 `JOBS=1 bash container/build.sh`。若 `--slam-only` 报已安装依赖缺失，先完成完整构建。固定版本和命令见[上手指南](getting-started.md#4-编译和验证)。
- apt 源超时或 GitHub 无法访问时，仅使用经批准并核验的来源，方法见[依赖与下载源](getting-started.md#3-依赖与下载源)；不推荐未经核实的镜像。

## 3. 找不到包或收不到话题

- `aimdk_msgs` 缺失时，确认容器内可读 `/home/agi/aimdk/src/aimdk_msgs`，SDK 与固件同代。构建后重开容器 Bash，并用 `ros2 pkg prefix aimdk_msgs` 核对解析路径。若提示旧 `third_party/aimdk_msgs` 覆盖层，先移除加载它的环境配置。
- 容器提示 `no system DDS profile` 时，在宿主机检查 `/home/agi/.aima/env/super_client.xml` 或 `/home/agi/.aima/env/ros_dds_configuration.xml` 是否对 `agi` 可读。脚本选用第一个可读文件，挂载到 `/etc/ros_dds_configuration.xml`。两份都不可读时使用 Fast DDS 默认配置，可能发现不了机器人话题。

- 能找到包但收不到数据时，按[只读检查](getting-started.md#5-只读检查实时传感器)逐项验证，并请现场维护方确认固件状态。仅看到话题名或相机套接字存在不代表有数据。

## 4. 容器配置冲突或看不到新目录

配置相同可复用容器。镜像 ID、环境或核心挂载变化会报错并保留旧容器。只增删 `/home/agi` 下的非隐藏一级目录时会告警，容器仍沿用原挂载列表。迁移旧版宿主 `/var/log` 挂载只需重建容器，新版将其只读挂到 `/host-var-log`。

确认无任务运行并备份容器内需要保留的数据后，在宿主机仓库根目录执行 `FORCE_RECREATE=1 bash container/run.sh`。重建会丢弃旧容器可写层，包括其中的日志、临时安装和完整构建安装到 `/usr/local` 的产物。挂载的工作区、地图和 SDK 会保留。重建后重新执行完整构建，恢复容器内依赖。

## 5. 双目桥接退出或定位未交接

- 双目桥接退出时，检查容器内的 `/home/agi/open_perception/config/stereo_extrinsic.json`，或用 `stereo_extrinsic_file` 指定可读的本机标定文件。缺少有效标定时，桥接以 CameraInfo 内参和 TF 中的相机相对位姿兜底。该 TF 是名义值，仅用于联通检查。标定和 TF 兜底都不可用时，桥接会退出并停止 launch。视觉链路还需要 nav/MC 服务提供动态 TF。
- 定位停在 BBS 候选或单帧 ICP 成功时，继续检查冷启动交接日志和 `map → base_link`。关闭自动摆腰后，冷启动可能因朝向覆盖不足而停住。交接确认和模块启动顺序见[使用示例](usage-examples.md)。
