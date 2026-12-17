# SLAM getting started

## Contents

1. [Prepare the environment](#1-prepare-the-environment)
2. [Create and enter the container](#2-create-and-enter-the-container)
3. [Dependencies and download sources](#3-dependencies-and-download-sources)
4. [Build and verify](#4-build-and-verify)
5. [Runtime entry point](#5-runtime-entry-point)

## 1. Prepare the environment

Use the `agi` account on the X2 PC2 host (Jetson Orin NX, ARM64) and prepare the following:

| Item | Requirement |
| --- | --- |
| System | Ubuntu 22.04, ROS 2 Humble, CUDA |
| Container | rootless Podman, NVIDIA CDI, device group GID mappings for `agi` |
| Version | Targets AimDK 1.2; firmware and SDK from the same generation |
| SDK | Placed at `/home/agi/aimdk`, with `src/aimdk_msgs` present |
| Base image | Import the ARM64 image `agi/aimdk-dev:dev` beforehand |

Download the SDK and version information from the [X2 AimDK site](https://x2-aimdk.agibot.com/).
Build the `agi/aimdk-dev:dev` base image by following **Quick start → Develop in a container** on the site; that chapter also covers image mirrors and how to run the container.

Put the repository under a non-hidden direct child directory of `/home/agi`, for example at `/home/agi/projects/slam`. The startup script mounts these direct child directories read-write at their original paths and passes the repository's absolute path to the container as `SLAM_WS`. The repository and any map or calibration files referenced by custom configurations must be visible in the container. This automatic mount rule excludes hidden direct child directories and loose files directly under `/home/agi`.

## 2. Create and enter the container

Run these commands at the **repository root on the PC2 host**. Change into the repository root first (the directory containing `container/`, under a non-hidden direct child of `/home/agi`); otherwise the relative paths will not resolve and the directory will not be auto-mounted:

```bash
cd /home/agi/projects/slam   # replace with the path where you placed this repository
pwd                          # confirm container/ exists in this directory
ls container/
```

Before running, confirm the SDK and the `agi/aimdk-dev:dev` base image from the previous section are in place; otherwise the image build fails immediately. After `pwd` matches and `container/` is present, run the commands below. The image build needs access to apt repositories and uses the bundled OpenCV 4.8.0 and Livox snapshots. The default image tag is `agi/aimdk-slam:v1`.

```bash
bash container/build_image.sh
bash container/run.sh
podman exec -it aimdk-slam bash
```

The default image build verifies and installs the bundled MiniZip security backport (`1.1-8build1+aimdk1`) and keeps its source and checksums for later rebuilds.

The startup script configures mounts, GPU access, and DDS, then creates or reuses the `aimdk-slam` container. The default memory limit is 12 GiB. To change it, use `MEMORY_LIMIT=16g bash container/run.sh`. Before changing an existing container's configuration or mounts, see [container recreation](faq.md#4-container-configuration-conflict-or-new-directory-missing).

An interactive Bash shell and `podman exec aimdk-slam bash -c '…'` both load `slam_env.sh` automatically. It loads ROS, the SDK, and the SLAM environment in that order; the last two are loaded only where an installation exists.

## 3. Dependencies and download sources

The build needs network access: `container/build_image.sh` installs system packages via apt (list in [Dockerfile.slim](../../tools/podman_container/Dockerfile.slim)), and `container/build.sh` clones the sources below from GitHub.

| Source dependency | Git tag |
| --- | --- |
| Livox-SDK2 | `v1.3.1` |
| livox_ros_driver2 | `1.2.6` |
| RTAB-Map | `0.23.7` |
| rtabmap_ros | `0.23.7-humble` |
| vision_opencv (cv_bridge, image_geometry) | `3.2.1` |

These sources are not shipped with the repository; the build downloads them into `third_party/`. **If downloads time out or GitHub is unreachable, switch the download sources yourself**; no mirror is configured here:

```bash
# GitHub source mirror
SLAM_GIT_MIRROR=https://ghfast.top/https://github.com/ bash container/build.sh
# Offline base image import
podman save agi/aimdk-dev:dev -o aimdk-dev-dev.tar   # on a networked machine
podman load -i aimdk-dev-dev.tar                      # on the PC2
```

For apt, edit `/etc/apt/sources.list` in the base image, or modify `Dockerfile.slim` before `apt-get update`.

## 4. Build and verify

Run the build **inside the SLAM container**. A full build needs write access to `/usr/local` and `/etc/ld.so.conf.d`. The scripts build and check the SDK messages, download the sources from the previous section (or reuse existing checkouts in `third_party/`), and apply stereo synchronization and ICP patches. After building the external dependencies, the scripts build CUDA 3D-BBS and the three SLAM ROS packages. Build RTAB-Map from source against the robot system's ROS and Fast-CDR. Livox is a build dependency. The robot firmware supplies the E1R point cloud.

The MiniZip backport sources are supplied separately under `deploy_deps/minizip/`.

```bash
cd "$SLAM_WS"
bash container/build.sh
```

Builds default to two jobs. Use `JOBS=1 bash container/build.sh` to reduce memory use. Missing external sources are shallow-cloned over HTTP/1.1, with up to three attempts per dependency and a 120-second limit per attempt. After a successful full build, use `bash tools/build_slam.sh --slam-only` to rebuild 3D-BBS and the three SLAM packages. Keep build caches inside the container workflow and avoid sharing them with host builds.

If clones time out, set `SLAM_GIT_MIRROR` as described in the previous section and retry. The variable only applies to `container/build.sh`; `--slam-only` does not download sources.

After `Done.` appears, exit the current Bash shell and re-enter the container from the host. The new Bash shell loads the build outputs automatically. These checks should show package paths in the SLAM workspace and `/usr/local/bin/rtabmap-export`.

```bash
ros2 pkg prefix fast_lio
ros2 pkg prefix fastlio_bbs_localization
ros2 pkg prefix fastlio_pcd_localization
command -v rtabmap-export
```

## 5. Runtime entry point

Mapping and localization share `fastlio_rtabmap_rgb.launch.py` in the `fast_lio` package. Inspect its arguments inside the container.

```bash
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py --show-args
```

Localization can move the waist with its default settings. The on-site operator must confirm that the area is clear and the emergency stop is ready before running it. For mapping, map export, localization, and integration with perception and PnC, see the [usage examples](usage-examples.md). For troubleshooting, see the [FAQ](faq.md).
