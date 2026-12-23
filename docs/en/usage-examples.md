# SLAM Usage Examples

## Contents

1. [Prepare](#1-prepare)
2. [Build another map](#2-build-another-map)
3. [Export a PCD](#3-export-a-pcd)
4. [Localize](#4-localize)
5. [Standalone entry points and diagnostics](#5-standalone-entry-points-and-diagnostics)
6. [Launch arguments](#6-launch-arguments)

[简体中文](../cn/usage-examples.md) · [Repository home](../../README.md) · [Interface reference](interfaces.md)

## 1. Prepare

Complete [the first mapping run](getting-started.md#6-build-and-save-the-first-map) before changing scenarios. Recheck the [firmware and live inputs](getting-started.md#5-check-the-live-sensor-inputs) before localization; the launch does not switch or restore vendor firmware modes.

**Where for all commands below: `aimdk-slam` container Bash, checkout root.** `SLAM_WS` points to the checkout chosen on the host. Run `cd "$SLAM_WS"` in each new shell; if the workspace overlay is missing, run `source tools/env/slam_env.sh` there.

The examples use `site` as the map name. All three files must come from the same map:

| File | Example path | Purpose |
| --- | --- | --- |
| RTAB-Map database | `rtabmap_maps/site.db` | Mapping output reused during localization |
| 2D grid | `rtabmap_maps/map2d/site.yaml` and `.pgm` | PnC static base map; keep both files together |
| PCD cloud | `pcd/site/site.pcd` | Point-cloud cold-start localization |

## 2. Build another map

Repeat the [mapping and shutdown steps](getting-started.md#6-build-and-save-the-first-map) with a new `MAP_NAME`. Do not delete or overwrite the map you want to keep.

## 3. Export a PCD

After mapping exits, export from the same `.db`. `--voxel-size` is in meters. On success the log prints the output path and point count.

```bash
MAP_NAME=site
ros2 run fast_lio rtabmap_export_pcd \
  --database "./rtabmap_maps/$MAP_NAME.db" \
  --voxel-size 0.05 &&
  test -s "pcd/$MAP_NAME/$MAP_NAME.pcd"
```

The default output is `pcd/$MAP_NAME/$MAP_NAME.pcd` beside the `.db`'s parent directory. Check that the exporter reports a positive point count and the file is nonempty. `--output` changes the directory (for example, `--output ./pcd` writes `./pcd/site.pcd`); update the file check accordingly. An existing PCD with the same name is replaced. The exporter does not generate `map_manifest.yaml`; see [Map manifest](interfaces.md#4-map-manifest).

## 4. Localize

Use the `.db` and `.pcd` from the same map. The main launch opens the DB directly; work on a copy if the original must be preserved. Before starting, enter your actual checkout root:

```bash
cd "$SLAM_WS"
```

The launch defaults can command waist motion. For this stationary check, keep navigation and teleoperation inactive and use only the command below, which disables both the automatic waist scan and multi-view assembly. It still requires a good 3D-BBS candidate and a successful local match, and may not yield a pose. Do not enable motion or relax thresholds just to pass a stalled check.

```bash
MAP_NAME=site
ros2 launch fast_lio fastlio_rtabmap_rgb.launch.py \
  mode:=localization \
  pcd_map_path:="$SLAM_WS/pcd/$MAP_NAME/$MAP_NAME.pcd" \
  database_path:="$SLAM_WS/rtabmap_maps/$MAP_NAME.db" \
  waist_scan_enabled:=false \
  pcd_initial_assembly_enabled:=false
```

In summary mode, look for the initial-pose log followed by RTAB-Map takeover. A BBS candidate or single successful ICP match alone is not continuous localization. If it stalls, stop with **Ctrl+C** and use the [FAQ](faq.md#5-stereo-bridge-exits-or-localization-handoff-stalls).

In another container terminal, confirm that TF keeps updating and the pose matches the site, then press **Ctrl+C**:

```bash
ros2 run tf2_ros tf2_echo map body_zup
```

Stop the check with **Ctrl+C** in the launch terminal. If the site maintainer changed any vendor-side state, have them restore and verify it. This stationary test does not clear the robot for navigation. For separate downstream validation:

- **Perception**: confirm `map → base_link` stays available and the camera mounting TF exists.
- **PnC**: use the `.yaml` and `.pgm` from the same map as the base map, and require a fresh `map → body_zup`. During stationary integration checks, keep the velocity bridge off and send no navigation goal.

## 5. Standalone entry points and diagnostics

Day-to-day work needs only the mapping and localization steps above. The entries below are for experiments and isolated troubleshooting.

| Entry point or command | Purpose |
| --- | --- |
| `bbs_relocalization.launch.py` | Run 3D-BBS global relocalization in isolation |
| `pcd_localizer_skeleton.launch.py` | Start only the PCD localizer with `pcd_localizer.yaml`; this standalone YAML defaults `publish_tf` to `true`, unlike the main launch |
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
| `pcd_map_manifest` | Empty | Optional audit sidecar; see [Map manifest](interfaces.md#4-map-manifest) |
| `stereo_extrinsic_file` | `/home/agi/open_perception/config/stereo_extrinsic.json` | Extrinsics JSON with `R` and `T`. When the file is unusable, the bridge falls back to `CameraInfo` intrinsics plus the left/right TF; use nominal TF fallback only to check connectivity |
| `waist_scan_enabled` | `true` | Automatic waist scanning on cold start; set `false` for stationary checks |
| `waist_scan_posture_zero_tolerance_rad` | `0.0349` (2°) | Allowed pitch/roll offset from neutral before waist scanning starts |
| `pcd_initial_assembly_enabled` | `true` | Multi-view cold-start assembly; `false` uses single-frame cold start with no yaw-coverage gate |
| `pcd_initial_required_yaw_deg` | `90` | Required heading coverage for multi-view cold start |
| `pcd_initial_frame_yaw_step_deg` | `10` | Minimum yaw separation between retained views |
| `bbs_enabled` | `true` | Generate BBS global candidates during localization |
| `grid_map_saver_enabled` | `true` | Save the last grid frame on a normal mapping exit |
| `grid_map_saver_output_path` | Empty | Grid path prefix; empty writes to `map2d/<map-name>` beside the database |
| `rtabmap_detection_rate` / `rtabmap_localization_detection_rate` | `0.5` / `0.3` Hz | RTAB-Map processing rates for mapping and localization |
| `config_file` | `e1r_lidar_imu.yaml` | FAST-LIO sensor topics and extrinsics |
| `use_sim_time` | `false` | Use the ROS simulation clock |
| `battery_gate_enabled` / `battery_min_percentage` | `true` / `15` | Refuse startup at or below 15% battery; warn and continue if the reading is unavailable |
| `max_map_count` | `20` | Maximum `.db` count in the mapping directory; nonpositive disables the limit |
| `console_mode` | `summary` | Terminal shows key stages and errors only; set `full` for complete process output while troubleshooting. Both modes write to `launch.log` in the per-run log directory |
