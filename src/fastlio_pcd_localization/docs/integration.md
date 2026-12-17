# Session A/B/C integration

The production package owns one public contract in `interfaces.hpp`: `RegistrationBackend`,
`MapManager`, `RegistrationResult`, `LocalMapResult`, `Pose`, and
`mapCameraInitCorrection()`. There are no copied A/B public namespaces in production.

Session A maps to `PclRegistrationBackend`: A's PCL `Cloud`/`Matrix4f` boundary is adapted
inside the implementation from C's ROS `PointCloud2`/`Isometry3d` boundary. Production
registration is constrained point-to-plane SE(2): only x/y/yaw are optimized, while
z/roll/pitch stay fixed at the gravity-aligned initial pose. Planar and full-6 spectra,
residuals, inliers, corrections, and correspondence counts are reported diagnostically.

Session B maps to `XyGridMapManager`: it loads the global PCD once, builds immutable 0.1 m
and 0.2 m layers, indexes the active layer in 2 m XY cells, and returns crop metadata.
Outside occupied coverage and fewer than the configured local-point count are hard rejects.
The raw PCD is archival input and is never scanned per registration frame.

Session C remains the coordinating state machine and timestamp/TF owner. The integration
adds `PROVISIONAL` after BBS. First-frame planar degeneracy keeps the candidate and waits
for yaw-separated scans assembled in the latest `body_zup` frame. Three accepted results
must come from distinct timestamps and distinct assembled-window revisions, and agree as
`map -> camera_init` before the correction becomes trusted and eligible for TF publication.
Repeated-yaw scans are ignored before assembly, so they do not change frame or point
counters. Initialization uses a rolling window; accepted registration does not clear it.

Planar geometry has two levels: lambda_min below 0.02 is strong degeneracy and waits for a
new view without incrementing failures; 0.02 through 0.07 remains PROVISIONAL and may count
toward temporal confirmation; 0.07 and above is strong geometry. Fitness, inlier ratio,
correction limits and planar condition remain mandatory. Required 90 degree yaw coverage
has a five degree tolerance. Provisional expiry is at least 30 seconds and is extended while
the window gains yaw coverage. Any explicit window clear is logged with its reason.

PCD localization depends only on the selected PCD snapshot. A manifest beside the PCD is
optional metadata and audit history. PCD and DB hash fields are ignored and cannot block
a legitimate map replacement. Stale geometry metadata emits an audit warning, while a
conflicting `map_frame` remains a hard frame-contract error. RTAB-Map DB is not a required
input to the PCD localization algorithm.
`allow_unverified_map` remains only as a deprecated launch/API compatibility parameter.

Runtime hard checks are deliberately local to the selected PCD: it must exist and be
readable, use the `map` frame contract, contain enough finite points, and have reasonable
non-empty finite XY bounds. Every crop must remain inside occupied coverage and contain
enough target points. Startup does not calculate or compare DB/PCD SHA-256 values.

Map updates use immutable version directories (for example
`maps/map_v1/global.pcd` and `maps/map_v2/global.pcd`) and switch the configured path
atomically between runs. The current node takes the restart option: it does not hot-reload
a changed PCD. RTAB-Map database growth does not grow the localization PCD. A future
incremental path must explicitly optimize, export a new global PCD snapshot, build its
0.1/0.2 m indices, and then atomically switch versions.

The optional RTAB-Map DB is used only by the occupancy-map provider. When present, launch
copies it to a private `/tmp/fastlio_pcd_map_provider_*` path; that process has
`publish_tf=false` and does not participate in localization. If no DB is available, PCD
localization still starts and launch prints that it will not provide `/map`. In that
case an independent map server must be supplied for Nav2. The robot base stack also
advertises `/map` from `/costmap_ros_node`, but it produced no cached grid during the
integration check. Do not enable a second active map source.

In PCD mode BBS and the map provider cannot publish localization TF. The PCD localizer
is the only configured owner of `map -> camera_init`, and `pcd_publish_tf` remains false
by default until a live three-frame confirmation and TF authority check are completed.

Inputs: `/cloud_registered_body_zup`, `/fastlio_bbs_relocalizer/global_pose`, and TF
`camera_init -> body_zup`. Outputs: `/pcd_localizer/pose`, `/pcd_localizer/status`,
`/pcd_localizer/fitness`, `/pcd_localizer/inlier_ratio`, `/pcd_localizer/local_map`, and
optionally TF `map -> camera_init`. Recovery calls `/fastlio_bbs_relocalizer/localize`;
`/pcd_localizer/request_bbs` remains an observable notification, not a second BBS.
