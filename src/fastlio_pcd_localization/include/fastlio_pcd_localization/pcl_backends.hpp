#pragma once

#include <memory>

#include "fastlio_pcd_localization/interfaces.hpp"

namespace fastlio_pcd_localization {

struct RegistrationConfig {
  double source_voxel_size{0.1};
  double target_voxel_size{0.2};
  double normal_radius{0.5};
  double max_correspondence_distance{0.5};
  int maximum_iterations{50};
  std::size_t minimum_correspondences{50};
  double rotation_scale_m{5.0};
  // Drop source points that lie outside the local target's cylinder (plus one
  // max_correspondence_distance of margin) before registering. Speeds up ICP
  // and, more importantly, keeps inlier_ratio from counting points the map was
  // never asked to cover. Points INSIDE the volume with no map point nearby are
  // kept and still counted as misses -- that is the stale-map signal.
  bool crop_source_to_local_map{true};
  // Cost-plateau exit. An iteration counts as stalled when the mean squared
  // point-to-plane residual fails to drop by at least this fraction; the loop
  // exits after cost_plateau_patience consecutive stalls, and align() returns
  // the lowest-cost iterate rather than the last one.
  //
  // Defaults chosen by replaying robot data (2026-08-10, 27 refines / 437
  // iterations) through the exact stopping rule below. 0.0/2 was the only
  // setting that never returned a pose worse than the old last-iterate:
  //
  //   thr / patience | iterations | worse than old | returned global best
  //   0.005 / 1      |  97 (-78%) |         12/27  |  7/27
  //   0.0005 / 3     | 292 (-33%) |          1/27  | 26/27
  //   0.0    / 2     | 281 (-36%) |          0/27  | 27/27   <-- default
  //
  // 0.0 means "only a cost that stops falling counts as a stall". Raising it
  // trades pose quality for speed; the sweep above shows that trade is bad well
  // before it is profitable. Set to a negative value to disable the exit.
  double min_relative_cost_improvement{0.0};
  int cost_plateau_patience{2};
  // TEMP-ICP-TRACE: record a per-iteration trace into
  // RegistrationResult::iteration_trace. Costs a handful of doubles and one 3x3
  // eigen solve per iteration, and changes nothing about the solution.
  bool collect_iteration_trace{false};
};

class PclRegistrationBackend final : public RegistrationBackend {
 public:
  explicit PclRegistrationBackend(RegistrationConfig config = {});
  ~PclRegistrationBackend() override;
  RegistrationResult align(const sensor_msgs::msg::PointCloud2& source_body_zup,
                           const sensor_msgs::msg::PointCloud2& target_map,
                           const Pose& initial_map_body) const override;

 private:
  RegistrationConfig config_;
};

struct MapManagerConfig {
  double fine_voxel_size{0.1};
  double coarse_voxel_size{0.2};
  double query_voxel_size{0.2};
  double grid_cell_size{2.0};
  std::size_t minimum_local_points{1000};
  std::string map_frame{"map"};
};

class XyGridMapManager final : public MapManager {
 public:
  explicit XyGridMapManager(MapManagerConfig config = {});
  ~XyGridMapManager() override;
  XyGridMapManager(XyGridMapManager&&) noexcept;
  XyGridMapManager& operator=(XyGridMapManager&&) noexcept;
  XyGridMapManager(const XyGridMapManager&) = delete;
  XyGridMapManager& operator=(const XyGridMapManager&) = delete;

  MapLoadStatus load(const std::string& pcd_path,
                     const std::string& manifest_path,
                     const std::string& database_path,
                     bool allow_unverified) override;
  LocalMapResult getLocalMap(const Eigen::Vector3d& center_map,
                            double xy_radius,
                            double z_min_map,
                            double z_max_map) const override;
  MapBounds getMapBounds() const override;
  std::string getVersionOrHash() const override;
  std::size_t pointCount() const override;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace fastlio_pcd_localization
