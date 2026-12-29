# Getting started with X2 SLAM

## Contents

1. [Prepare the environment](#1-prepare-the-environment)
2. [Create and enter the container](#2-create-and-enter-the-container)
3. [Dependencies and download sources](#3-dependencies-and-download-sources)
4. [Build and verify](#4-build-and-verify)
5. [Check the live sensor inputs](#5-check-the-live-sensor-inputs)
6. [Build and save the first map](#6-build-and-save-the-first-map)

[简体中文](../cn/getting-started.md) · [Repository home](../../README.md)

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
Acquire the ARM64 `agi/aimdk-dev:dev` image through the vendor instructions for your SDK version (**Quick start → Develop in a container**, if available). This repository supplies neither the SDK nor the base image. The build uses `--pull=never`; if you cannot obtain the required SDK or build/import the compatible image, stop here. Public access to these resources was not reverified.

The deployment scripts expect `/home/agi/aimdk` for the SDK. By contrast, choose your own checkout path; a non-hidden directory under your PC2 home, such as `~/projects/slam`, keeps the workspace and map files accessible. The startup script mounts non-hidden direct subdirectories of `/home/agi` at their original paths and passes the actual checkout path as `SLAM_WS` (it also binds the checkout itself when outside those mounts). Other user files, including custom calibration files, must be in a mounted directory; loose files and hidden directories under `/home/agi` are not generally auto-mounted.

## 2. Create and enter the container

**Where: PC2 host, as `agi`.** Open Bash at your checkout root (the directory containing `container/`). These checks should list the scripts and SDK package directory and return success for the locally imported image.

```bash
pwd
ls container/
ls -d /home/agi/aimdk/src/aimdk_msgs
podman image exists agi/aimdk-dev:dev
```

Before running, confirm the SDK and the `agi/aimdk-dev:dev` base image from the previous section are in place; otherwise a later build or startup step can fail. After `pwd` matches and `container/` is present, run the commands below. The image build needs access to apt repositories and uses the bundled OpenCV 4.8.0 and Livox snapshots. The default image tag is `agi/aimdk-slam:v1`.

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

These sources are not shipped with the repository; the build downloads them into `third_party/`. The repository does not configure or endorse a third-party mirror. If GitHub or an apt repository is unavailable, use a source approved by your organization and verify the resulting tag, commit, and checksum before building. An offline base-image transfer is possible, but the image must still be the required ARM64 `agi/aimdk-dev:dev` image:

**Where: networked ARM64 build host, in the directory for the transfer archive.**

```bash
podman save agi/aimdk-dev:dev -o aimdk-dev-dev.tar
```

**Where: PC2 host, as `agi`, in the directory containing the transferred archive.**

```bash
podman load -i aimdk-dev-dev.tar
```

For apt, edit `/etc/apt/sources.list` in the base image, or modify `Dockerfile.slim` before `apt-get update`. No mirror URL is provided here because no public mirror has been verified for this project.

## 4. Build and verify

Run the build **inside the SLAM container**. A full build needs write access to `/usr/local` and `/etc/ld.so.conf.d`. The scripts build and check the SDK messages, download the sources from the previous section (or reuse existing checkouts in `third_party/`), and apply stereo synchronization and ICP patches. After building the external dependencies, the scripts build CUDA 3D-BBS and the three SLAM ROS packages. Build RTAB-Map from source against the robot system's ROS and Fast-CDR. Livox is a build dependency. The robot firmware supplies the E1R point cloud.

The MiniZip backport sources are supplied separately under `deploy_deps/minizip/`.

```bash
cd "$SLAM_WS"
bash container/build.sh
```

Builds default to two jobs. Use `JOBS=1 bash container/build.sh` to reduce memory use. Missing external sources are shallow-cloned over HTTP/1.1, with up to three attempts per dependency and a 120-second limit per attempt. After a successful full build, use `bash tools/build_slam.sh --slam-only` to rebuild 3D-BBS and the three SLAM packages. Keep build caches inside the container workflow and avoid sharing them with host builds.

If cloning times out, see [dependency troubleshooting](faq.md#2-dependency-download-or-build-fails). `--slam-only` does not download sources.

After `Done.` appears, exit the current Bash shell and re-enter the container from the host. The new Bash shell loads the build outputs automatically. These checks should show package paths in the SLAM workspace and `/usr/local/bin/rtabmap-export`.

```bash
ros2 pkg prefix fast_lio
ros2 pkg prefix fastlio_bbs_localization
ros2 pkg prefix fastlio_pcd_localization
command -v rtabmap-export
```

## 5. Check the live sensor inputs

The first example uses live data from the X2 lidar, IMU, and stereo cameras. The repository does not ship an offline sample dataset; successful build and package checks do not verify mapping. The workflow below was checked against the source, not rerun on hardware.

1. **Confirm the firmware prerequisites with the vendor or site maintainer.** Before running this SLAM, no native SLAM or navigation task should be active or provide competing transforms; the lidar, stereo camera and robot transform publishers must remain available. This repository does not configure the firmware navigation mode. There is no verified public procedure here for changing, reading back or restoring it, or for stopping the native SLAM separately. Do not guess service names or use a launch argument as a firmware mode switch. If the required state and safe restoration cannot be confirmed for your firmware, stop before launching.
2. **Check live inputs without commanding motion.** In `aimdk-slam` Bash at the repository root (`cd "$SLAM_WS"`), run these checks one at a time. `timeout` limits how long a missing stream blocks the shell.

   ```bash
   timeout 10s ros2 topic echo /aima/hal/sensor/lidar_chest_front/lidar_pointcloud --field header --once --qos-reliability best_effort
   timeout 10s ros2 topic echo /aima/hal/sensor/lidar_chest_front/imu --field header --once --qos-reliability best_effort
   timeout 10s ros2 topic echo /aima/hal/sensor/stereo_head_front_left/camera_info --field header --once
   timeout 10s ros2 topic echo /aima/hal/sensor/stereo_head_front_right/camera_info --field header --once
   test -S /tmp/aimrt_dmabuf_aima_hal_sensor_stereo_head_front_left_rgb_image.sock
   test -S /tmp/aimrt_dmabuf_aima_hal_sensor_stereo_head_front_right_rgb_image.sock
   timeout 10s ros2 run tf2_ros tf2_echo base_link lidar_chest_front
   ```

   Each topic should return a header with a valid timestamp and frame. Each socket check should exit successfully; that confirms the DMA-BUF socket exists, not that video frames arrive. TF, ROS 2's coordinate transform system, should show a transform from `base_link` to the lidar; also check reachability from `base_link` to each camera frame printed by `CameraInfo` (substitute that frame for `lidar_chest_front`). A timeout without output or an absent socket is not a pass; check [DDS and sensor troubleshooting](faq.md#3-packages-or-topics-are-missing).

3. **Confirm calibration.** The example uses the default `stereo_extrinsic_file` at `/home/agi/open_perception/config/stereo_extrinsic.json` inside the container. If your X2 uses a different measured calibration, pass its readable container path as `stereo_extrinsic_file` when launching. If the file is unavailable, the bridge tries `CameraInfo` and relative left/right TF. Treat nominal TF fallback as a connectivity check only, not as proof of calibration or map quality.

## 6. Build and save the first map

1. Check the following settings. Use a new map name; the launch refuses to overwrite an existing database. Use a writable workspace with free disk space. The default launch refuses to start when the reported battery is at or below 15%, or the destination directory already contains 20 maps. If battery data is missing, verify the charge on site; a warning and continued launch are not a battery check.

   | Argument | First run | Purpose |
   | --- | --- | --- |
   | `mode` | `mapping` | This launch mode builds a map; it does not change firmware mode. |
   | `database_path` | `$SLAM_WS/rtabmap_maps/site.db` | New database under your checkout. `site` is an example name. |
   | `stereo_extrinsic_file` | Default or your measured file from step 3 above | Left/right camera calibration. |
   | `grid_map_saver_enabled` | Leave at `true` | Save the last 2D grid on clean shutdown. |

2. **Where: `aimdk-slam` Bash, checkout root.** Run only the mapping launch for this first test. It does not start the localization waist-scan helper. This example does not issue movement commands.

   ```bash
   cd "$SLAM_WS"
   MAP_NAME=site
   mkdir -p rtabmap_maps
   ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
     mode:=mapping \
     database_path:="$SLAM_WS/rtabmap_maps/$MAP_NAME.db"
   ```

3. **Where: a second `aimdk-slam` Bash, checkout root.** Check for both rectified image streams and a nonzero grid size. These are passive subscriptions; if any check has no output, diagnose the input chain before judging map quality. A stationary check covers only the area visible to the sensors.

   ```bash
   timeout 15s ros2 topic echo /stereo_bridge/left/image_rect --field header --once
   timeout 15s ros2 topic echo /stereo_bridge/right/image_rect --field header --once
   timeout 30s ros2 topic echo /rtabmap/map --field info.width --once --qos-durability volatile
   ```

4. **Where: original launch terminal, then the same container Bash at the checkout root.** Press **Ctrl+C** once and wait for clean shutdown. The saver writes only if it received a grid frame; look for `grid_map_saver: saved map to`. Check that all three files are nonempty and that the YAML `image:` field names the matching PGM. Use the same map name as in step 2.

   ```bash
   test -s "rtabmap_maps/$MAP_NAME.db" &&
     test -s "rtabmap_maps/map2d/$MAP_NAME.yaml" &&
     test -s "rtabmap_maps/map2d/$MAP_NAME.pgm" &&
     grep '^image:' "rtabmap_maps/map2d/$MAP_NAME.yaml"
   ```

5. If the grid files are missing, check `/rtabmap/map` and the saver shutdown log rather than assuming the database is a complete map. Have the site maintainer restore and verify any vendor-side state they changed. For the next steps, see [PCD export and localization](usage-examples.md). Do not connect downstream navigation on the basis of these file checks alone.
