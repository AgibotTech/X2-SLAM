# SLAM 接口参考

## 目录

1. [使用的传感器](#1-使用的传感器)
2. [输入接口](#2-输入接口)
3. [输出接口](#3-输出接口)
4. [地图清单](#4-地图清单)

[English](../en/interfaces.md) · [使用示例](usage-examples.md) · [架构说明](architecture.md)

以下基于 AimDK 1.2 的主启动入口和默认接线，经源码静态核对。本次未在实机上复查 ROS 图谱。TF 箭头表示父帧到子帧或沿链路可达，直接广播的边在表中单独注明。[主启动入口](../../src/fast_lio/launch/fastlio_rtabmap_rgb.launch.py)

## 1. 使用的传感器

| 传感器 | 来源与用途 |
| --- | --- |
| X2 胸前 RoboSense E1R 雷达 | HAL 点云进入 FAST-LIO，默认使用 `lidar_chest_front` 对应的安装 TF。建图和定位共用 |
| E1R 内置 IMU | HAL IMU 数据与雷达刚性关联，用于 FAST-LIO 里程计。定位交接桥也订阅此输入 |
| X2 头部前向双目相机 | HAL 通过 Unix socket 传送左右目原始 NV12 DMA-BUF 帧，另通过 ROS 提供各自内参。双目桥校正并配对，供建图和定位使用 |

## 2. 输入接口

| 接口 | 类型或格式 | 提供方、消费者与条件 |
| --- | --- | --- |
| `/aima/hal/sensor/lidar_chest_front/lidar_pointcloud` | `sensor_msgs/msg/PointCloud2` | HAL → FAST-LIO。默认 `common.lid_topic`，订阅使用 SensorDataQoS |
| `/aima/hal/sensor/lidar_chest_front/imu` | `sensor_msgs/msg/Imu` | HAL → FAST-LIO 和定位交接桥，两者订阅均使用 SensorDataQoS。`common.imu_topic` 只覆盖 FAST-LIO 的输入，主入口为交接桥单独接线 |
| `/tmp/aimrt_dmabuf_aima_hal_sensor_stereo_head_front_{left,right}_rgb_image.sock` | Unix socket，DMA-BUF 文件描述符 | HAL → 双目桥，`{left,right}` 分别展开为左右目，不是 ROS 图像话题 |
| `/aima/hal/sensor/stereo_head_front_{left,right}/camera_info` | `sensor_msgs/msg/CameraInfo` | HAL → 双目桥，提供内参和相机帧名 |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 机器人的 TF 提供者 → FAST-LIO TF 桥与视觉链路。桥在里程计时间戳查 `base_link → lidar_chest_front`，相机安装链需要接到 `base_link`。外参文件不可用时还需左右相机帧之间的相对 TF |
| `stereo_extrinsic_file` | 含 `R`、`T` 的 JSON | 本机实测文件 → 双目桥。文件不可用时尝试 CameraInfo 与左右相机相对 TF |
| `/aima/hal/pmu/state` | `aimdk_msgs/msg/PmuState` | HAL → 默认启用的启动电量检查，读取剩余电量百分比。可通过 `battery_gate_topic` 修改 |
| `database_path`、`pcd_map_path` | RTAB-Map `.db`、XYZ `.pcd` | 定位模式下由使用者提供同源文件。RTAB-Map 打开 `.db`，PCD/BBS 读取点云 |

源码依据见 [E1R 配置](../../src/fast_lio/config/e1r_lidar_imu.yaml) · [FAST-LIO 节点](../../src/fast_lio/src/laserMapping.cpp) · [双目桥](../../tools/stereo_bridge/stereo_dmabuf_bridge.py) · [FAST-LIO TF 桥](../../src/fast_lio/src/fastlio_tf_bridge.cpp)。

## 3. 输出接口

| 接口 | 类型或格式 | 发布者、用途与条件 |
| --- | --- | --- |
| `/Odometry`、`/path` | `nav_msgs/msg/Odometry`、`nav_msgs/msg/Path` | FAST-LIO，两种模式。里程计父帧 `camera_init`、子帧 `body`，供 TF 桥及 PnC 使用。轨迹位于 `camera_init`，默认启用 |
| `/cloud_registered_body_zup` | `sensor_msgs/msg/PointCloud2` | FAST-LIO 在 `body_zup` 发布的当前去畸变点云，供 RTAB-Map、冷启动定位和可视化使用 |
| `/rtabmap/map` | `nav_msgs/msg/OccupancyGrid` | RTAB-Map 在 `map` 帧发布，两种模式使用同名话题。默认栅格保存只用于建图 |
| `/rtabmap/cloud_map` | `sensor_msgs/msg/PointCloud2` | 建图 RTAB-Map 的全局点云，用于可视化，有订阅者时计算 |
| TF `camera_init → body`、`camera_init → body_zup`、`camera_init → base_link` | `/tf` | FAST-LIO 广播前两条边，FAST-LIO TF 桥用里程计和雷达安装位姿广播第三条边。两种模式均启用 |
| TF `map → camera_init`、`map → base_footprint` | `/tf` | RTAB-Map 提供全局校正 `map → camera_init`。定位交接桥收到初始位姿后提供过渡校正，接管后使用 RTAB-Map 校正。定位桥直接广播 `map → base_footprint`，使用新鲜 FAST-LIO 样本。`map → body_zup` 和 `map → base_link` 均经 `camera_init` 可达 |
| `.db`、`.yaml` + `.pgm`、`.pcd` | 地图文件 | 建图写入数据库，启用保存且收到栅格时在正常退出中写出二维底图。PCD 由导出工具从同源数据库生成 |

模块内部配线包括 `/stereo_bridge/{left,right}/image_rect`（`sensor_msgs/msg/Image`）、`/stereo_bridge/{left,right}/camera_info`（`sensor_msgs/msg/CameraInfo`，Reliable、Transient Local）及 `/rgbd_image`（`rtabmap_msgs/msg/RGBDImage`）。在定位模式，BBS 的 `/fastlio_bbs_relocalizer/global_pose`（`geometry_msgs/msg/PoseStamped`）提供候选，确认后 PCD 节点向 RTAB-Map 和交接桥发布 `/initialpose`（`geometry_msgs/msg/PoseWithCovarianceStamped`，`map` 帧）。确认交接日志和持续更新的 TF 后再用于下游。[定位交接桥](../../src/fast_lio/src/fastlio_pcd_handoff_bridge.cpp) · [PCD 定位节点](../../src/fastlio_pcd_localization/src/fastlio_pcd_localizer_node.cpp) · [栅格保存器](../../src/fast_lio/src/grid_map_saver.cpp) · [PCD 导出器](../../src/fast_lio/src/rtabmap_export_pcd.cpp)

## 4. 地图清单

`pcd_map_manifest` 指向可选审计信息，并非地图输入。留空时，定位节点会在 `pcd_map_path` 同目录找 `map_manifest.yaml`。PCD 导出器不会生成它，首跑不需要创建。若自行保存审计信息，请使用容器内可访问的路径，只记录有依据的值。

| 字段 | 运行时如何处理 |
| --- | --- |
| `map_frame` | 显式填写非 `map` 值会阻止 PCD 加载；缺少该字段只告警。 |
| `pcd_path`、`voxel_layers`、`point_count`、`bounds_min` / `bounds_max` | 存在时核对（边界需上下限都有）。几何元数据过期或无效会产生审计告警。 |
| 数据库路径、PCD/DB 哈希字段 | 不用于选择数据库或校验文件完整性。`pcd_allow_unverified_map` 仅为兼容保留，不改变这些行为。 |

定位节点仍检查所选 PCD 能否读取、是否有足够的有限坐标点和有效 XY 范围。主 `localization` 入口另用 `database_path` 为 RTAB-Map 打开数据库。请选用同一次建图的 DB 和 PCD；可选清单不会强制验证这两个文件是否配对。参见[地图加载器](../../src/fastlio_pcd_localization/src/map_manager.cpp)和[历史集成记录](../../src/fastlio_pcd_localization/docs/integration.md)。
