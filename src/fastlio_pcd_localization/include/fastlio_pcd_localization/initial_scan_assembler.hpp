#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include "fastlio_pcd_localization/interfaces.hpp"

namespace fastlio_pcd_localization {

struct InitialAssemblyConfig {
  bool enabled{true};
  std::size_t max_frames{30};
  double timeout_sec{5.0};
  double required_yaw_rad{1.5707963267948966};
  double yaw_tolerance_rad{0.08726646259971647};
  double frame_yaw_step_rad{0.17453292519943295};
  double max_translation_m{0.5};
  double voxel_size{0.1};
  std::size_t min_points{1000};
  double min_range_m{0.5};
  double max_range_m{100.0};
  std::string body_frame{"body_zup"};
};

enum class AssemblyAddResult : std::uint8_t {
  ADDED = 0,
  SKIPPED_DUPLICATE_YAW = 1,
  REBUILT_EXCESSIVE_TRANSLATION = 2,
  REBUILT_TIMEOUT = 3,
  TF_MISSING = 4,
  STAMP_MISMATCH = 5,
  INVALID_FRAME = 6,
  INSUFFICIENT_POINTS = 7
};

struct InitialAssemblyStatus {
  std::size_t accumulated_frames{0};
  std::size_t accumulated_points{0};
  double yaw_coverage_rad{0.0};
  bool ready{false};
  bool waiting_for_new_view{true};
  AssemblyAddResult last_result{AssemblyAddResult::INSUFFICIENT_POINTS};
  std::string detail;
  std::uint64_t window_revision{0};
};

class InitialScanAssembler {
 public:
  explicit InitialScanAssembler(InitialAssemblyConfig config = {});
  ~InitialScanAssembler();
  InitialScanAssembler(InitialScanAssembler&&) noexcept;
  InitialScanAssembler& operator=(InitialScanAssembler&&) noexcept;
  InitialScanAssembler(const InitialScanAssembler&) = delete;
  InitialScanAssembler& operator=(const InitialScanAssembler&) = delete;

  AssemblyAddResult add(const sensor_msgs::msg::PointCloud2& scan_body_zup,
                        const std::optional<Pose>& camera_init_to_body,
                        std::int64_t pose_stamp_ns);
  sensor_msgs::msg::PointCloud2 assembleLatest(
      const Pose& camera_init_to_body_latest, std::int64_t latest_stamp_ns);
  void reset();
  const InitialAssemblyStatus& status() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

std::int64_t stampNanoseconds(const builtin_interfaces::msg::Time& stamp);

}  // namespace fastlio_pcd_localization
