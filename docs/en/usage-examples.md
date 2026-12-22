# SLAM Usage Examples

## Contents

1. [Prepare](#1-prepare)
2. [Build a map](#2-build-a-map)
3. [Export a PCD](#3-export-a-pcd)
4. [Localize](#4-localize)
5. [Other entry points and checks](#5-other-entry-points-and-checks)
6. [Launch arguments](#6-launch-arguments)

[简体中文](../cn/usage-examples.md) · [Repository home](../../README.md) · [Interface reference](interfaces.md)

## 1. Prepare

First complete the container deployment and build described in [Getting started](getting-started.md). Run every command below in a Bash shell inside `aimdk-slam`.

The container mounts `tools/env/slam_env.sh` as `.bashrc` and sets `BASH_ENV`, so a new shell usually has ROS 2, the AimDK SDK, and the workspace loaded. If you just finished building, or `ros2 pkg prefix fast_lio` cannot resolve this repository, load it once by hand:

```bash
cd /home/agi/projects/slam   # replace with the path where you placed this repository
pwd                          # confirm the directory contains container/
source tools/env/slam_env.sh
```

The container sets `SLAM_WS` to the repository root; the examples below use it directly.

On site, end any firmware mapping and navigation task, record the original `nav` mode, switch to `Self_Navigation_SLAM`, and verify the active mode. Restore it after testing. Confirm that the chest lidar, its IMU, the stereo cameras, and the robot's dynamic TF are available. Localization scans the waist by default, so clear the area, rule out conflicting teleoperation, and have the emergency stop ready first.

The examples use `site` as the map name. All three files must come from the same map:

| File | Example path | Purpose |
| --- | --- | --- |
| RTAB-Map database | `rtabmap_maps/site.db` | Mapping output reused during localization |
| 2D grid | `rtabmap_maps/map2d/site.yaml` and `.pgm` | PnC static base map; keep both files together |
| PCD cloud | `pcd/site/site.pcd` | Point-cloud cold-start localization |

## 2. Build a map

Replace `site` with an unused map name. The launch refuses to start if the path already exists.

```bash
MAP_NAME=site
mkdir -p "./rtabmap_maps"
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=mapping \
  database_path:="./rtabmap_maps/$MAP_NAME.db"
```

In another container terminal, run `ros2 topic hz /rtabmap/map` to confirm grid data arrives. When mapping finishes, press **Ctrl+C** in the launch terminal, wait for a normal exit, and check that `.db`, `.yaml`, and `.pgm` are all present. The saver writes the grid only if it received at least one frame; if files are missing, check that topic and the saver's shutdown log first.

## 3. Export a PCD

After mapping exits, export from the same `.db`. `--voxel-size` is in meters. On success the log prints the output path and point count.

```bash
MAP_NAME=site
ros2 run fast_lio rtabmap_export_pcd \
  --database "./rtabmap_maps/$MAP_NAME.db" \
  --voxel-size 0.05
```

The default output is `pcd/$MAP_NAME/$MAP_NAME.pcd` beside the `.db`'s parent directory; for example, `./rtabmap_maps/site.db` exports to `./pcd/site/site.pcd`. Use `--output` to change the directory (for example, `--output ./pcd` writes `./pcd/site.pcd`). An existing file with the same name is replaced.

## 4. Localize

Keep the robot stationary and use the `.db` and `.pcd` from the same map. Relative paths resolve against the current terminal directory; run `cd /home/agi/lingxi_opensources/slam` first.

```bash
MAP_NAME=site
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=localization \
  pcd_map_path:="./pcd/$MAP_NAME/$MAP_NAME.pcd" \
  database_path:="./rtabmap_maps/$MAP_NAME.db"
```

Confirm localization in this order:

1. `[localization] Initial pose published, waiting for RTAB-Map takeover`: the cold-start pose has been sent.
2. `[localization] RTAB-Map took over continuous localization, FAST-LIO provides odometry`: RTAB-Map has taken over continuous localization.

If `[localization] Waiting for yaw coverage to complete initial localization: observations without waist scan did not reach the default ~90° yaw coverage` repeats, the observations never accumulate the default ~90° of yaw coverage. Stop the launch with **Ctrl+C**, then retry with either option below.

**Option 1: relax the waist-scan coverage gate (recommended, keeps automatic waist scanning)**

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

The default requires 90° of coverage with a 5° tolerance, so about 85° must actually accumulate. A single waist sweep only reaches ±45°, and intermediate frames spaced closer than 10° are rejected as repeated orientations, so the total tends to stall just short. Lowering the target to 60° with a 5° step lets one sweep pass reliably.

**Option 2: disable waist scanning and multi-view assembly (single-frame cold start)**

```bash
MAP_NAME=site
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=localization \
  pcd_map_path:="./pcd/$MAP_NAME/$MAP_NAME.pcd" \
  database_path:="./rtabmap_maps/$MAP_NAME.db" \
  waist_scan_enabled:=false \
  pcd_initial_assembly_enabled:=false
```

Use this to validate the localization pipeline quickly without waist scanning; it relies on a high-quality BBS candidate.

For debugging, watch the accumulated coverage in another container terminal; it should keep growing while the waist moves:

```bash
ros2 topic echo /pcd_localizer/status --field yaw_coverage_deg
```

In another container terminal, confirm that TF keeps updating and the pose matches the site, then press **Ctrl+C**:

```bash
ros2 run tf2_ros tf2_echo map body_zup
```

Only after localization holds may downstream modules connect:

- **Perception**: confirm `map → base_link` stays available and the camera mounting TF exists.
- **PnC**: use the `.yaml` and `.pgm` from the same map as the base map, and require a fresh `map → body_zup`. During stationary integration checks, keep the velocity bridge off and send no navigation goal.

## 5. Other entry points and checks

Day-to-day work needs only the mapping and localization steps above. The entries below are for experiments and isolated troubleshooting.

| Entry point or command | Purpose |
| --- | --- |
| `bbs_relocalization.launch.py` | Run 3D-BBS global relocalization in isolation |
| `pcd_localizer_skeleton.launch.py` | Start only the PCD localizer with `pcd_localizer.yaml` |
| `mapping.launch.py` | Start FAST-LIO alone, without RTAB-Map or stereo |
| `ros2 topic hz /rtabmap/map` | Check that the 2D grid keeps publishing during localization |
| `ros2 topic echo /initialpose --once` | Check whether the cold-start pose was published |
| `ros2 topic echo /pcd_localizer/status` | Inspect cold-start localization status |

## 6. Launch arguments

Pass arguments as `name:=value` to the main launch file. The defaults below come from source.

| Argument | Default | Purpose |
| --- | --- | --- |
| `mode` | `mapping` | `mapping` builds a map, `localization` localizes against one |
| `database_path` | `~/.ros/rtabmap.db` | Mapping output or localization input; mapping needs a new file name |
| `pcd_map_path` | Empty | PCD from the same map, required for localization |
| `stereo_extrinsic_file` | `/home/agi/open_perception/config/stereo_extrinsic.json` | Extrinsics JSON with `R` and `T`. When the file is unusable, the bridge falls back to `CameraInfo` intrinsics plus the left/right TF; this fallback worked on hardware, so separate calibration is usually unnecessary. The launch stops only if neither source works |
| `waist_scan_enabled` | `true` | Automatic waist scanning on cold start; set `false` for stationary checks |
| `waist_scan_posture_zero_tolerance_rad` | `0.0349` (2°) | Allowed pitch/roll offset from neutral before waist scanning starts |
| `pcd_initial_assembly_enabled` | `true` | Multi-view cold-start assembly; `false` uses single-frame cold start with no yaw-coverage gate |
| `pcd_initial_required_yaw_deg` | `90` | Yaw coverage required for cold start; one waist sweep is about 45° per side, so `60` is a practical value |
| `pcd_initial_frame_yaw_step_deg` | `10` | Minimum yaw separation between retained views; `5` keeps more intermediate views |
| `bbs_enabled` | `true` | Generate BBS global candidates during localization |
| `grid_map_saver_enabled` | `true` | Save the last grid frame on a normal mapping exit |
| `grid_map_saver_output_path` | Empty | Grid path prefix; empty writes to `map2d/<map-name>` beside the database |
| `rtabmap_detection_rate` / `rtabmap_localization_detection_rate` | `0.5` / `0.3` Hz | RTAB-Map processing rates for mapping and localization |
| `config_file` | `e1r_lidar_imu.yaml` | FAST-LIO sensor topics and extrinsics |
| `use_sim_time` | `false` | Use the ROS simulation clock |
| `battery_gate_enabled` / `battery_min_percentage` | `true` / `15` | Refuse startup at or below 15% battery; warn and continue if the reading is unavailable |
| `max_map_count` | `20` | Maximum `.db` count in the mapping directory; nonpositive disables the limit |
| `console_mode` | `summary` | Terminal shows key stages and errors only; set `full` for complete process output while troubleshooting. Both modes write to `launch.log` in the per-run log directory |
