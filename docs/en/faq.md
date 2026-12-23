# SLAM FAQ

## Contents

1. [Image build or device access fails](#1-image-build-or-device-access-fails)
2. [Dependency download or build fails](#2-dependency-download-or-build-fails)
3. [Packages or topics are missing](#3-packages-or-topics-are-missing)
4. [Container configuration conflict or new directory missing](#4-container-configuration-conflict-or-new-directory-missing)
5. [Stereo bridge exits or localization handoff stalls](#5-stereo-bridge-exits-or-localization-handoff-stalls)

## 1. Image build or device access fails

- If the base image is missing, run `podman image exists agi/aimdk-dev:dev` as `agi` on the PC2 host and check its exit status. The build script uses `--pull=never`, so import the base image first; see [dependencies and download sources](getting-started.md#3-dependencies-and-download-sources). For apt download or snapshot verification failures, check apt repository access or the bundled `deploy_deps/host_usr_local_opencv_livox.tar.gz`, respectively.
- If the GPU is unavailable or the script warns about an unmapped device GID, check NVIDIA CDI, rootless Podman, and the `/etc/subgid` mappings for `agi` on the PC2 host.

## 2. Dependency download or build fails

- If HTTP/1.1 shallow-clone attempts are exhausted, shallow-clone the reported URL and tag on a machine with network access. Copy the checkout, including `.git`, to the `third_party/` subdirectory named in the error. The script checks `origin` and `HEAD`. If an existing checkout has a different origin, version, or incompatible patches, review and preserve local changes first.
- For a missing `rtabmap/utilite/UPlot.h`, check that the Qt development dependencies are installed and CMake can find Qt. Reconfigure in a clean build directory with `WITH_QT=ON`.
- If the build runs out of memory, run `JOBS=1 bash container/build.sh` inside the container. If `--slam-only` reports missing installed dependencies, complete a full build first. See the [build steps and pinned versions](getting-started.md#4-build-and-verify).
- If apt times out or GitHub is unreachable, use only an approved source and verify the dependency as described in [dependencies and download sources](getting-started.md#3-dependencies-and-download-sources); the repository ships no mirror configuration.

## 3. Packages or topics are missing

- If `aimdk_msgs` is missing, check that `/home/agi/aimdk/src/aimdk_msgs` is readable inside the container and the SDK matches the firmware generation. Open a new container Bash after building and check the resolved path with `ros2 pkg prefix aimdk_msgs`. If the script reports a legacy `third_party/aimdk_msgs` overlay, remove it from the environment setup.
- If container startup warns `no system DDS profile`, check that `agi` can read `/home/agi/.aima/env/super_client.xml` or `/home/agi/.aima/env/ros_dds_configuration.xml` on the host. The script mounts the first readable file at `/etc/ros_dds_configuration.xml`. If neither is readable, Fast DDS uses its defaults and may fail to discover robot topics.

- If the packages resolve but sensor data is missing, repeat the [read-only checks](getting-started.md#5-check-the-live-sensor-inputs) and confirm the firmware state with the site maintainer. A listed topic or existing camera socket alone does not prove data arrives.

## 4. Container configuration conflict or new directory missing

An unchanged configuration reuses the container. A change in image ID, environment, or core mounts raises an error and preserves the existing container. Adding or removing only non-hidden direct child directories under `/home/agi` produces a warning and keeps the original mount list. To migrate from the old host `/var/log` mount, recreate the container. The current script mounts it read-only at `/host-var-log`.

When no tasks are running, back up any container-local data you need, then run `FORCE_RECREATE=1 bash container/run.sh` at the repository root on the host. Recreation discards the old writable layer, including its logs, temporary installs, and full-build outputs installed under `/usr/local`. The mounted workspace, maps, and SDK are preserved. Run the full build again to restore container-local dependencies.

## 5. Stereo bridge exits or localization handoff stalls

- If the stereo bridge exits, check `/home/agi/open_perception/config/stereo_extrinsic.json` inside the container or point `stereo_extrinsic_file` to a readable calibration file for this robot. Without valid calibration, the bridge falls back to CameraInfo intrinsics and the relative camera pose from TF. That TF is nominal and suitable for bring-up checks only. When neither source is usable, the bridge exits and stops the launch. The visual pipeline also needs dynamic TF from the nav/MC services.
- If localization stalls at a BBS candidate or a successful single-frame ICP match, check the cold-start handoff logs and `map → base_link`. With automatic waist scanning disabled, cold start may stall when heading coverage is insufficient. See the [usage examples](usage-examples.md) for handoff checks and module startup order.
