# fastlio_pcd_localization production design

The source cloud is the current scan in `body_zup`; the target cloud is an immutable
local crop in `map`. Initial and result poses are `T_map_body`. Every transform follows
`T_A_B`: it transforms coordinates expressed in B into A. At the scan's actual timestamp:

```text
T_map_body_prediction = T_map_camera_init * T_camera_init_body
T_map_camera_init = T_map_body * inverse(T_camera_init_body_at_scan_stamp)
```

Latest TF is never substituted. The node keeps 30 seconds of TF history for a BBS search
that finishes after its source scan, and rejects missing or expired timestamped TF.

The state path is `WAITING_FOR_MAP -> WAITING_FOR_SCAN -> GLOBAL_RELOCALIZING ->
PROVISIONAL -> LOCAL_REFINING -> TRACKING -> DEGRADED -> GLOBAL_RELOCALIZING`.
A BBS candidate is retained with its timestamped `T_map_body_bbs` and
`T_camera_init_body_bbs`. The internal provisional correction is
`T_map_body_bbs * inverse(T_camera_init_body_bbs)` and predicts later body poses.
It is not published as `map -> camera_init` before independent confirmation.
Timestamped `body_zup` scans are selected by yaw change and transformed into the
latest body frame with `inverse(T_camera_init_body_latest) * T_camera_init_body_i`
before concatenation, range filtering, and final 0.1 m voxelization.
Refinement is constrained point-to-plane SE(2): only x/y/yaw change; z/roll/pitch stay
at the gravity-aligned initial values. Planar diagnostics use `q=[tx,ty,5*yaw]` and
`J3=[nx,ny,(p cross n)_z/5]`; full-6 condition is diagnostic only.

The original design separated PCD localization TF from a DB-backed occupancy provider.
That wiring is historical. For the current main launch, see the [integration notes](integration.md):
RTAB-Map takes over continuous localization after the confirmed `/initialpose` and publishes
`/rtabmap/map`. The main launch sets `pcd_publish_tf=false` by default; the standalone node/YAML
has a different default (`publish_tf=true`).

