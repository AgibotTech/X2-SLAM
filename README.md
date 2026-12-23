# AgiBot X2 SLAM

**English** | [简体中文](README-cn.md)

[![AgiBot X2 SLAM mapping demo](docs/assets/mapping-cover.png)](docs/assets/mapping.mp4)

## 1. Overview

SLAM stands for simultaneous localization and mapping. This project lets the AgiBot X2 use lidar, an inertial measurement unit (IMU), and stereo cameras to build a map and find its position on an existing map. Mapping saves a database and a 2D grid that navigation can use. You can also export a point cloud (PCD) from the database.

The project uses FAST-LIO2 for lidar odometry, RTAB-Map for mapping, and 3D-BBS for global localization. It adds X2 sensor integration, map export, and a startup localization workflow.

**First run:** Start with [Getting started](docs/en/getting-started.md). The first mapping example needs live X2 sensor data; no offline sample dataset is included.

## 2. Platform and versions

| Item | Requirement |
| --- | --- |
| Robot | AgiBot X2, PC2 (Jetson Orin NX, ARM64) |
| Version | Based on **AimDK 1.2**; firmware and SDK must match |
| System | Ubuntu 22.04, ROS 2 Humble, CUDA |
| Container | Rootless Podman with NVIDIA CDI and device GID mapping |
| Account | `agi` |

## 3. Safety notice

**This module is a reference implementation provided as is. It makes no guarantee about navigation safety,
localization accuracy, or map quality.** Users must perform their own site assessment, calibration, and acceptance
testing, and bear all consequences of using this module.

Confirm the following before use:

1. **Confirm the vendor-side operating state before launch.** Native navigation and any competing SLAM task must not publish conflicting transforms, while the lidar, cameras, and robot TF publishers must remain available. This repository does not configure firmware modes and does not include a verified public procedure for stopping, switching, reading back, or restoring vendor tasks. Do not guess service names or stop processes based on this README; have the site maintainer confirm the exact procedure for the installed firmware. See [Getting started](docs/en/getting-started.md#5-check-the-live-sensor-inputs) for the read-only checks.

2. **Validate downstream integration separately.** This is a mapping and localization module, not a navigation controller. It provides a `map → body_zup` transform chain and map files; neither proves compatibility with a particular navigation or perception stack.
3. **Motion risk.** Localization scans the waist by default, so the robot may move physically. An on-site operator must
   confirm that the area is clear, that no teleoperation is conflicting, and that the hardware emergency stop is
   reachable at all times, and must run it personally.
4. **Emergency stop first.** Always use the hardware emergency stop in an emergency. This module does not provide any
   software substitute for it.

Localization and mapping output from this module does not replace the robot's native safety protection or obstacle
avoidance, and must not be the sole basis for collision risk. Validate thoroughly in an isolated environment before
integrating it with perception, PnC, or whole-robot autonomous navigation.

## 4. Get the SDK

Download the SDK and version information from the AgiBot X2 site:

<https://x2-aimdk.agibot.com/>

Place the SDK at `/home/agi/aimdk` and confirm `src/aimdk_msgs` exists. Import the ARM64 base image `agi/aimdk-dev:dev` in advance.

The SDK path above is required by the scripts. Your checkout path is a choice; `~/projects/slam` is only an example. See [mount rules](docs/en/getting-started.md#1-prepare-the-environment).

## 5. Upstream projects and modifications

This module adapts several open-source projects to the AgiBot X2. The main changes are sensor integration
(E1R point cloud, stereo DMA-BUF bridge), RTAB-Map stereo synchronization and ICP parameters, and the
PCD / 3D-BBS cold-start localization pipeline. Licenses and complete provenance are listed in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

| Upstream | License | Location in this module | Main modifications |
| --- | --- | --- | --- |
| [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) | GPL-2.0 | `src/fast_lio/` | Added RoboSense E1R point cloud decoding, TF bridge, grid saver, and PCD exporter; original Livox and LOAM notices kept |
| [ikd-Tree](https://github.com/hku-mars/ikd-Tree) | GPL-2.0 | `src/fast_lio/include/ikd-Tree/` | Imported unchanged; no core algorithm change |
| [IKFoM](https://github.com/hku-mars/IKFoM) | BSD-3-Clause | `src/fast_lio/include/IKFoM_toolkit/` | Imported unchanged; University of Hong Kong copyright headers kept |
| [RTAB-Map](https://github.com/introlab/rtabmap) | BSD-3-Clause | `third_party/rtabmap` (fetched at build time), `patches/rtabmap/` | Added the `Icp/MaxCorrespondenceAngle` normal-angle filter and the `RGBD/LocalIcpFallback` local lidar fallback |
| [rtabmap_ros](https://github.com/introlab/rtabmap_ros) | BSD-3-Clause | `third_party/rtabmap_ros` (fetched at build time), `patches/rtabmap_sync/` | Rewrote `stereo_sync`: independent camera_info caching, two-way stereo sync, optional δR re-rectification |
| [3D-BBS](https://github.com/KOKIAOKI/3d_bbs) | MIT | `src/3d_bbs/`, `src/fastlio_bbs_localization/` | Added a ROS 2 service-triggered relocalization adapter for cold-start global search |
| [Scan Context](https://github.com/gisbi-kim/scancontext) | To verify (`package.xml` declares Apache-2.0) | `src/fastlio_scancontext/` | Dropped the OpenCV/cv_bridge dependency, made parameters overridable, tuned for the E1R indoor ~20 m range; not part of the default build |
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | MIT | `third_party/Livox-SDK2` (fetched at build time) | Build dependency only; the firmware supplies the E1R point cloud |
| [vision_opencv](https://github.com/ros-perception/vision_opencv) | Apache-2.0 | `third_party/vision_opencv` (fetched at build time) | `cv_bridge` and `image_geometry` used unchanged |

In addition, `deploy_deps/` keeps ARM64 header and binary snapshots of OpenCV 4.8.0 and Livox-SDK2 together with the
MiniZip security backport. Source commits, per-file SHA-256 values, and license materials are recorded in
[deploy_deps/LICENSES.md](deploy_deps/LICENSES.md).

## 6. Documentation

For a first deployment, start with Getting started and complete the environment setup, image build, container start, and build:

- [Getting started](docs/en/getting-started.md) — Setup, dependency sources, read-only sensor checks, and first map
- [Usage examples](docs/en/usage-examples.md) — PCD export, stationary localization, and launch arguments
- [Interfaces](docs/en/interfaces.md) — Sensors, inputs, and outputs
- [Architecture](docs/en/architecture.md) — Mapping and localization sequences
- [FAQ](docs/en/faq.md) — Build, mount, stereo, and localization troubleshooting

## 7. Licenses

The root [LICENSE](LICENSE) contains the Mulan PSL v2 text. Its intended scope is original project work only; copyright ownership, external authorization, and release approval are still under review.
Third-party components (FAST-LIO, RTAB-Map, 3D-BBS, Scan Context, Livox, OpenCV, and others) follow their own
licenses; see [Third-party notices](THIRD_PARTY_NOTICES.md).

Component licenses, dependency snapshot notes, and release checks are in [LICENSES.md](LICENSES.md).
That file also records license gaps that are still open; the release review is not complete, and this repository
must not be labeled as a whole under GPL, MIT, or Apache-2.0.
