# SLAM Interface Reference

## Contents

1. [Sensors](#1-sensors)
2. [Inputs](#2-inputs)
3. [Outputs](#3-outputs)
4. [Map manifest](#4-map-manifest)

[简体中文](../cn/interfaces.md) · [Usage examples](usage-examples.md) · [Architecture](architecture.md)

Names and wiring follow the main launch defaults for AimDK 1.2 and were checked against the source. The ROS graph was not rechecked on hardware for this update. TF arrows denote a parent-to-child edge or a reachable chain. The tables identify direct broadcasts. [Main launch file](../../src/fast_lio/launch/fastlio_rtabmap_rgb.launch.py)

## 1. Sensors

| Sensor | Source and use |
| --- | --- |
| X2 chest-mounted RoboSense E1R lidar | HAL cloud feeds FAST-LIO, with the mounting TF for `lidar_chest_front` by default. Used in mapping and localization |
| E1R built-in IMU | HAL supplies IMU data from the sensor rigidly attached to the lidar. FAST-LIO uses it for odometry, and the localization handoff bridge also subscribes |
| X2 head-mounted front stereo cameras | HAL sends raw left/right NV12 DMA-BUF frames over Unix sockets and supplies intrinsics over ROS. The stereo bridge rectifies and pairs frames for both modes |

## 2. Inputs

| Interface | Type or format | Provider, consumer, and conditions |
| --- | --- | --- |
| `/aima/hal/sensor/lidar_chest_front/lidar_pointcloud` | `sensor_msgs/msg/PointCloud2` | HAL → FAST-LIO. Default `common.lid_topic`, subscribed with SensorDataQoS |
| `/aima/hal/sensor/lidar_chest_front/imu` | `sensor_msgs/msg/Imu` | HAL → FAST-LIO and localization handoff bridge. Both use SensorDataQoS. `common.imu_topic` overrides the FAST-LIO input only. The main launch wires the handoff bridge separately |
| `/tmp/aimrt_dmabuf_aima_hal_sensor_stereo_head_front_{left,right}_rgb_image.sock` | Unix socket with DMA-BUF file descriptors | HAL → stereo bridge. `{left,right}` expands to the two camera socket names |
| `/aima/hal/sensor/stereo_head_front_{left,right}/camera_info` | `sensor_msgs/msg/CameraInfo` | HAL → stereo bridge, supplying camera intrinsics and frame names |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Robot TF publishers → FAST-LIO TF bridge and vision pipeline. The bridge looks up `base_link → lidar_chest_front` at the odometry timestamp. The camera mounting chain must connect to `base_link`. Stereo fallback also needs relative TF between the camera frames |
| `stereo_extrinsic_file` | JSON with `R` and `T` | Robot-specific measured calibration → stereo bridge. If the file is unusable, the bridge tries CameraInfo and relative left/right camera TF |
| `/aima/hal/pmu/state` | `aimdk_msgs/msg/PmuState` | HAL → startup battery check, enabled by default. Reads remaining battery percentage. Override via `battery_gate_topic` |
| `database_path`, `pcd_map_path` | RTAB-Map `.db`, XYZ `.pcd` | In localization mode, supply files from the same map. RTAB-Map opens the `.db`, and PCD/BBS reads the point cloud |

[E1R configuration](../../src/fast_lio/config/e1r_lidar_imu.yaml) · [FAST-LIO node](../../src/fast_lio/src/laserMapping.cpp) · [Stereo bridge](../../tools/stereo_bridge/stereo_dmabuf_bridge.py) · [FAST-LIO TF bridge](../../src/fast_lio/src/fastlio_tf_bridge.cpp)

## 3. Outputs

| Interface | Type or format | Publisher, use, and conditions |
| --- | --- | --- |
| `/Odometry`, `/path` | `nav_msgs/msg/Odometry`, `nav_msgs/msg/Path` | FAST-LIO in both modes. Odometry has parent `camera_init` and child `body` and is used by the TF bridge and PnC. The path is in `camera_init` and enabled by default |
| `/cloud_registered_body_zup` | `sensor_msgs/msg/PointCloud2` | Current undistorted FAST-LIO cloud in `body_zup`, used by RTAB-Map, cold-start localization, and visualization |
| `/rtabmap/map` | `nav_msgs/msg/OccupancyGrid` | RTAB-Map grid in the `map` frame. Both modes use this topic name. Grid saving runs only in mapping mode by default |
| `/rtabmap/cloud_map` | `sensor_msgs/msg/PointCloud2` | Global cloud from mapping RTAB-Map for visualization, computed when subscribed |
| TF `camera_init → body`, `camera_init → body_zup`, `camera_init → base_link` | `/tf` | FAST-LIO directly broadcasts the first two edges. The FAST-LIO TF bridge uses odometry and the lidar mounting pose to broadcast the third. Both modes enable these outputs |
| TF `map → camera_init`, `map → base_footprint` | `/tf` | RTAB-Map provides the global correction `map → camera_init`. In localization, the handoff bridge provides a temporary correction after receiving the initial pose, then uses RTAB-Map's correction once it takes over. The handoff bridge directly broadcasts `map → base_footprint` using fresh FAST-LIO samples. `map → body_zup` and `map → base_link` are reachable through `camera_init` |
| `.db`, `.yaml` + `.pgm`, `.pcd` | Map files | Mapping writes the database. With grid saving enabled and a grid received, the 2D map is written on normal exit. The export tool generates the PCD from the same database |

Internal topics include `/stereo_bridge/{left,right}/image_rect` (`sensor_msgs/msg/Image`), `/stereo_bridge/{left,right}/camera_info` (`sensor_msgs/msg/CameraInfo`, Reliable and Transient Local), and `/rgbd_image` (`rtabmap_msgs/msg/RGBDImage`). In localization, BBS supplies a candidate on `/fastlio_bbs_relocalizer/global_pose` (`geometry_msgs/msg/PoseStamped`). After confirmation, the PCD node publishes `/initialpose` (`geometry_msgs/msg/PoseWithCovarianceStamped`, frame `map`) to RTAB-Map and the handoff bridge. Confirm the handoff log and fresh TF before connecting downstream modules. [Localization handoff bridge](../../src/fast_lio/src/fastlio_pcd_handoff_bridge.cpp) · [PCD localization node](../../src/fastlio_pcd_localization/src/fastlio_pcd_localizer_node.cpp) · [Grid saver](../../src/fast_lio/src/grid_map_saver.cpp) · [PCD exporter](../../src/fast_lio/src/rtabmap_export_pcd.cpp)

## 4. Map manifest

`pcd_map_manifest` points to optional audit metadata, not to an input map. If blank, the localizer looks for `map_manifest.yaml` beside `pcd_map_path`. The PCD exporter does not write it and it is not required for first use. If you keep your own audit metadata, use the container-visible paths and only record measured values.

| Field | How the runtime uses it |
| --- | --- |
| `map_frame` | An explicit frame other than `map` stops PCD map loading. A missing field produces a warning. |
| `pcd_path`, `voxel_layers`, `point_count`, `bounds_min` / `bounds_max` | Compared when present (both bounds are needed). Stale or invalid geometry metadata yields audit warnings. |
| Database path and PCD/DB hash fields | Not used to select a DB or verify file integrity. `pcd_allow_unverified_map` is retained for compatibility and does not change this behavior. |

The localizer still checks that the selected PCD is readable and has enough finite points and valid XY bounds. The main `localization` launch separately opens `database_path` for RTAB-Map. Supply the DB and PCD from the same mapping run; the optional manifest does not enforce that pairing. See the [map loader](../../src/fastlio_pcd_localization/src/map_manager.cpp) and [integration history](../../src/fastlio_pcd_localization/docs/integration.md).
