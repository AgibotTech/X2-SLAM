# SLAM 使用示例

## 目录

1. [准备](#1-准备)
2. [建图](#2-建图)
3. [导出 PCD](#3-导出-pcd)
4. [定位](#4-定位)
5. [其他入口与检查](#5-其他入口与检查)
6. [启动参数](#6-启动参数)

[English](../en/usage-examples.md) · [仓库首页](../../README-cn.md) · [接口参考](interfaces.md)

## 1. 准备

先按[上手指南](getting-started.md)完成容器部署和构建。以下命令都在 `aimdk-slam` 容器的 Bash 中执行。

容器把 `tools/env/slam_env.sh` 挂为 `.bashrc` 并设置了 `BASH_ENV`，新终端通常已自动加载 ROS 2、AimDK SDK 和工作区。刚构建完，或 `ros2 pkg prefix fast_lio` 解析不到本仓库时，手动加载一次：

```bash
cd /home/agi/projects/slam   # 换成你实际放置本仓库的路径
pwd                          # 确认当前目录下有 container/
source tools/env/slam_env.sh
```

`SLAM_WS` 由容器指向仓库根目录，下面的示例直接使用。

现场先结束固件的建图和导航任务，记录原 `nav` 模式，切到 `Self_Navigation_SLAM` 并回读确认，联调结束后恢复。确认胸前雷达、内置 IMU、双目相机和机器人动态 TF 已就绪。定位入口默认会摆腰，机器人必须先确认场地清空、无遥操冲突且急停可用。

示例用 `site` 作为地图名，三个文件必须来自同一张地图：

| 文件 | 示例路径 | 用途 |
| --- | --- | --- |
| RTAB-Map 数据库 | `rtabmap_maps/site.db` | 建图产物，定位时复用 |
| 二维栅格 | `rtabmap_maps/map2d/site.yaml` 和 `.pgm` | PnC 静态底图，两个文件一起保留 |
| PCD 点云 | `pcd/site/site.pcd` | 点云冷启动定位 |

## 2. 建图

把 `site` 换成未使用的地图名。路径已存在时启动会被拒绝。

```bash
MAP_NAME=site
mkdir -p "./rtabmap_maps"
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=mapping \
  database_path:="./rtabmap_maps/$MAP_NAME.db"
```

另开一个容器终端，用 `ros2 topic hz /rtabmap/map` 确认收到栅格。建图完成后在启动终端按 **Ctrl+C** 并等待正常退出，再检查 `.db`、`.yaml` 和 `.pgm` 是否齐全。栅格保存器收到过至少一帧才会写盘；缺文件就先查该话题和保存器退出日志。

## 3. 导出 PCD

建图退出后，从同一份 `.db` 导出。`--voxel-size` 单位是米，成功时日志会打印输出路径和点数。

```bash
MAP_NAME=site
ros2 run fast_lio rtabmap_export_pcd \
  --database "./rtabmap_maps/$MAP_NAME.db" \
  --voxel-size 0.05
```

默认写到 `.db` 所在目录的上一级 `pcd/$MAP_NAME/$MAP_NAME.pcd`，例如 `./rtabmap_maps/site.db` 导出到 `./pcd/site/site.pcd`。可用 `--output` 改目录（例如 `--output ./pcd` 得到 `./pcd/site.pcd`），同名文件会被替换。

## 4. 定位

保持机器人静止，使用同一张地图的 `.db` 和 `.pcd`。相对路径以当前终端目录为基准，建议先 `cd /home/agi/lingxi_opensources/slam`。

```bash
MAP_NAME=site
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=localization \
  pcd_map_path:="./pcd/$MAP_NAME/$MAP_NAME.pcd" \
  database_path:="./rtabmap_maps/$MAP_NAME.db"
```

确认定位成立，按顺序看两个状态提示：

1. `[localization] Initial pose published, waiting for RTAB-Map takeover`：冷启动位姿已发出。
2. `[localization] RTAB-Map took over continuous localization, FAST-LIO provides odometry`：RTAB-Map 已接管持续定位。

若反复出现 `[localization] Waiting for yaw coverage to complete initial localization: observations without waist scan did not reach the default ~90° yaw coverage`，说明观测累计不到默认约 90° 的朝向覆盖。先在启动终端按 **Ctrl+C** 结束，再按下面任一种方式重试。

**方式一：放宽摆腰覆盖门槛（推荐，保留自动摆腰）**

```bash
MAP_NAME=site
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=localization \
  pcd_map_path:="./pcd/$MAP_NAME/$MAP_NAME.pcd" \
  database_path:="./rtabmap_maps/$MAP_NAME.db" \
  waist_scan_enabled:=true \
  pcd_initial_required_yaw_deg:=60 \
  pcd_initial_frame_yaw_step_deg:=5
```

默认要求累计 `90°`、容差 `5°`，实际需累计约 `85°`；而摆腰单侧只有 `±45°`，中间帧又会因 `10°` 间隔被判为重复朝向丢弃，容易卡在差一点的位置。改为 `60°` 目标、`5°` 间隔后，摆腰一圈即可稳定达标。

**方式二：关闭摆腰与多帧拼接（单帧冷启动）**

```bash
MAP_NAME=site
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=localization \
  pcd_map_path:="./pcd/$MAP_NAME/$MAP_NAME.pcd" \
  database_path:="./rtabmap_maps/$MAP_NAME.db" \
  waist_scan_enabled:=false \
  pcd_initial_assembly_enabled:=false
```

适合只想快速验证定位链路、不需要摆腰的情况；要求 BBS 候选命中率足够高。

排查时另开容器终端观察累计覆盖角，摆腰过程中它应持续增长：

```bash
ros2 topic echo /pcd_localizer/status --field yaw_coverage_deg
```

另开容器终端，确认 TF 持续更新且位姿与现场一致，用 **Ctrl+C** 结束检查：

```bash
ros2 run tf2_ros tf2_echo map body_zup
```

定位成立后下游才能接入：

- **感知**：确认 `map → base_link` 持续可查、相机安装 TF 存在。
- **PnC**：用同一张地图的 `.yaml` 和 `.pgm` 作底图，要求新鲜的 `map → body_zup`；静态联调时关闭速度桥且不发送导航目标。

## 5. 其他入口与检查

日常只需上面的建图和定位。以下入口用于实验和单独排查，不参与标准流程。

| 入口或命令 | 用途 |
| --- | --- |
| `bbs_relocalization.launch.py` | 单独调试 3D-BBS 全局重定位 |
| `pcd_localizer_skeleton.launch.py` | 只启动 PCD 定位节点，读取 `pcd_localizer.yaml` |
| `mapping.launch.py` | 只启动 FAST-LIO 本体，不含 RTAB-Map 和双目 |
| `ros2 topic hz /rtabmap/map` | 检查定位时是否持续发布二维栅格 |
| `ros2 topic echo /initialpose --once` | 检查冷启动位姿是否已发布 |
| `ros2 topic echo /pcd_localizer/status` | 查看冷启动定位状态 |

## 6. 启动参数

参数以 `名称:=值` 传给主启动入口，下表为源码默认值。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `mode` | `mapping` | `mapping` 建图，`localization` 定位 |
| `database_path` | `~/.ros/rtabmap.db` | 建图输出或定位输入；建图使用新文件名 |
| `pcd_map_path` | 空 | 定位所需的同源 PCD |
| `stereo_extrinsic_file` | `/home/agi/open_perception/config/stereo_extrinsic.json` | 含 `R`、`T` 的外参 JSON。文件不可用时用 `CameraInfo` 内参加左右目 TF 兜底，实测该兜底可用，通常无需另行标定；两者都取不到才退出 |
| `waist_scan_enabled` | `true` | 冷启动自动摆腰，静止检查设为 `false` |
| `waist_scan_posture_zero_tolerance_rad` | `0.0349`（2°） | 摆腰启动时俯仰/侧倾允许的零位偏差 |
| `pcd_initial_assembly_enabled` | `true` | 多帧冷启动拼接；设 `false` 走单帧冷启动，不需要累计朝向覆盖 |
| `pcd_initial_required_yaw_deg` | `90` | 冷启动要求的累计 yaw 覆盖；摆腰单侧约 45°，可降到 `60` |
| `pcd_initial_frame_yaw_step_deg` | `10` | 相邻保留视角的最小 yaw 间隔；调小到 `5` 可保留更多中间视角 |
| `bbs_enabled` | `true` | 定位时启用 BBS 全局候选 |
| `grid_map_saver_enabled` | `true` | 建图正常退出时保存最后一帧栅格 |
| `grid_map_saver_output_path` | 空 | 栅格路径前缀，留空写入数据库同目录的 `map2d/<地图名>` |
| `rtabmap_detection_rate` / `rtabmap_localization_detection_rate` | `0.5` / `0.3` Hz | 建图与定位的 RTAB-Map 处理频率 |
| `config_file` | `e1r_lidar_imu.yaml` | FAST-LIO 的传感器话题和外参配置 |
| `use_sim_time` | `false` | 使用 ROS 仿真时钟 |
| `battery_gate_enabled` / `battery_min_percentage` | `true` / `15` | 电量小于或等于 15% 拒绝启动，读不到时告警放行 |
| `max_map_count` | `20` | 建图目录 `.db` 数量上限，非正值取消限制 |
| `console_mode` | `summary` | 终端只显示关键阶段与错误；排障时设为 `full` 显示各进程完整输出。两种模式都写入本次启动目录的 `launch.log` |
