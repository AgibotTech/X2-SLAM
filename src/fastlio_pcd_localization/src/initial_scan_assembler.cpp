#include "fastlio_pcd_localization/initial_scan_assembler.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <utility>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "fastlio_pcd_localization/localization_core.hpp"

namespace fastlio_pcd_localization {
namespace {

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

Cloud::Ptr filterScan(const sensor_msgs::msg::PointCloud2& message,
                      const InitialAssemblyConfig& config) {
  Cloud input;
  pcl::fromROSMsg(message, input);
  Cloud::Ptr finite(new Cloud);
  finite->reserve(input.size());
  for (const auto& point : input) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
    const double range = std::sqrt(
        static_cast<double>(point.x) * point.x +
        static_cast<double>(point.y) * point.y +
        static_cast<double>(point.z) * point.z);
    if (range < config.min_range_m || range > config.max_range_m) continue;
    finite->push_back(point);
  }
  Cloud::Ptr output(new Cloud);
  pcl::VoxelGrid<Point> voxel;
  voxel.setInputCloud(finite);
  const float leaf = static_cast<float>(config.voxel_size);
  voxel.setLeafSize(leaf, leaf, leaf);
  voxel.filter(*output);
  return output;
}

builtin_interfaces::msg::Time toStamp(std::int64_t stamp_ns) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(stamp_ns / 1000000000LL);
  stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000LL);
  return stamp;
}

}  // namespace

std::int64_t stampNanoseconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

class InitialScanAssembler::Impl {
 public:
  struct Frame {
    Cloud::Ptr cloud;
    std::int64_t stamp_ns{0};
    Pose camera_init_to_body{Pose::Identity()};
    double unwrapped_yaw{0.0};
    double relative_yaw{0.0};
    double relative_translation{0.0};
    bool quality_ok{false};
  };

  explicit Impl(InitialAssemblyConfig value) : config(std::move(value)) {
    if (config.max_frames == 0 || config.timeout_sec <= 0.0 ||
        config.required_yaw_rad < 0.0 || config.frame_yaw_step_rad < 0.0 ||
        config.max_translation_m <= 0.0 || config.voxel_size <= 0.0 ||
        config.min_points == 0 || config.min_range_m < 0.0 ||
        config.max_range_m <= config.min_range_m || config.body_frame.empty()) {
      throw std::invalid_argument("invalid initial assembly configuration");
    }
  }

  void clear(const std::string& reason = "window reset") {
    frames.clear();
    last_input_yaw_.reset();
    last_unwrapped_yaw_.reset();
    current = {};
    current.detail = "initial assembly window cleared: " + reason;
  }

  void updateStatus(AssemblyAddResult result, const std::string& detail) {
    current.last_result = result;
    current.detail = detail;
    current.accumulated_frames = frames.size();
    current.accumulated_points = 0;
    double min_yaw = std::numeric_limits<double>::infinity();
    double max_yaw = -std::numeric_limits<double>::infinity();
    for (const auto& frame : frames) {
      current.accumulated_points += frame.cloud->size();
      min_yaw = std::min(min_yaw, frame.unwrapped_yaw);
      max_yaw = std::max(max_yaw, frame.unwrapped_yaw);
    }
    current.yaw_coverage_rad =
        frames.empty() ? 0.0 : std::max(0.0, max_yaw - min_yaw);
    current.ready = current.accumulated_points >= config.min_points &&
                    current.yaw_coverage_rad + config.yaw_tolerance_rad >=
                        config.required_yaw_rad;
    current.waiting_for_new_view = !current.ready;
  }

  AssemblyAddResult append(const sensor_msgs::msg::PointCloud2& scan,
                           const Pose& pose, std::int64_t stamp_ns,
                           AssemblyAddResult reset_result =
                               AssemblyAddResult::ADDED) {
    Cloud::Ptr cloud = filterScan(scan, config);
    if (cloud->empty()) {
      updateStatus(AssemblyAddResult::INSUFFICIENT_POINTS,
                   "scan has no finite in-range points after voxel filtering");
      return AssemblyAddResult::INSUFFICIENT_POINTS;
    }

    const double raw_yaw = yawOf(pose);
    const double unwrapped_yaw = last_input_yaw_
        ? *last_unwrapped_yaw_ + normalizedAngle(raw_yaw - *last_input_yaw_)
        : raw_yaw;
    last_input_yaw_ = raw_yaw;
    last_unwrapped_yaw_ = unwrapped_yaw;

    if (!frames.empty() &&
        std::abs(unwrapped_yaw - frames.back().unwrapped_yaw) <
            config.frame_yaw_step_rad) {
      updateStatus(AssemblyAddResult::SKIPPED_DUPLICATE_YAW,
                   "scan yaw is too close to the last retained view");
      return AssemblyAddResult::SKIPPED_DUPLICATE_YAW;
    }

    Frame frame;
    frame.cloud = std::move(cloud);
    frame.stamp_ns = stamp_ns;
    frame.camera_init_to_body = pose;
    frame.unwrapped_yaw = unwrapped_yaw;
    if (!frames.empty()) {
      frame.relative_yaw = unwrapped_yaw - frames.front().unwrapped_yaw;
      const Pose relative = frames.front().camera_init_to_body.inverse() * pose;
      frame.relative_translation =
          std::hypot(relative.translation().x(), relative.translation().y());
    }
    frame.quality_ok = true;
    frames.push_back(std::move(frame));
    while (frames.size() > config.max_frames) frames.pop_front();
    ++current.window_revision;
    updateStatus(reset_result,
                 reset_result == AssemblyAddResult::ADDED
                     ? "retained new yaw view in rolling window"
                     : "assembly window rebuilt from latest scan");
    return reset_result;
  }

  InitialAssemblyConfig config;
  std::deque<Frame> frames;
  std::optional<double> last_input_yaw_;
  std::optional<double> last_unwrapped_yaw_;
  InitialAssemblyStatus current;
};

InitialScanAssembler::InitialScanAssembler(InitialAssemblyConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

InitialScanAssembler::~InitialScanAssembler() = default;
InitialScanAssembler::InitialScanAssembler(InitialScanAssembler&&) noexcept = default;
InitialScanAssembler& InitialScanAssembler::operator=(InitialScanAssembler&&) noexcept =
    default;

AssemblyAddResult InitialScanAssembler::add(
    const sensor_msgs::msg::PointCloud2& scan_body_zup,
    const std::optional<Pose>& camera_init_to_body,
    std::int64_t pose_stamp_ns) {
  const std::int64_t scan_stamp_ns = stampNanoseconds(scan_body_zup.header.stamp);
  if (scan_body_zup.header.frame_id != impl_->config.body_frame) {
    impl_->updateStatus(AssemblyAddResult::INVALID_FRAME,
                        "assembly source frame is not body_zup");
    return AssemblyAddResult::INVALID_FRAME;
  }
  if (!camera_init_to_body) {
    impl_->updateStatus(AssemblyAddResult::TF_MISSING,
                        "timestamped camera_init-to-body transform is missing");
    return AssemblyAddResult::TF_MISSING;
  }
  if (scan_stamp_ns != pose_stamp_ns) {
    impl_->updateStatus(AssemblyAddResult::STAMP_MISMATCH,
                        "scan and transform timestamps differ");
    return AssemblyAddResult::STAMP_MISMATCH;
  }
  if (!impl_->frames.empty()) {
    const double age =
        static_cast<double>(scan_stamp_ns - impl_->frames.front().stamp_ns) * 1e-9;
    if (age > impl_->config.timeout_sec) {
      while (!impl_->frames.empty() &&
             static_cast<double>(scan_stamp_ns - impl_->frames.front().stamp_ns) * 1e-9 >
                 impl_->config.timeout_sec) {
        impl_->frames.pop_front();
      }
      impl_->updateStatus(AssemblyAddResult::REBUILT_TIMEOUT,
                          "rolling window pruned expired frames; retained newer views");
    }
    const Pose relative =
        impl_->frames.front().camera_init_to_body.inverse() * *camera_init_to_body;
    if (std::hypot(relative.translation().x(), relative.translation().y()) >
        impl_->config.max_translation_m) {
      impl_->clear("translation exceeded max_translation_m");
      return impl_->append(scan_body_zup, *camera_init_to_body, scan_stamp_ns,
                           AssemblyAddResult::REBUILT_EXCESSIVE_TRANSLATION);
    }
  }
  return impl_->append(scan_body_zup, *camera_init_to_body, scan_stamp_ns);
}

sensor_msgs::msg::PointCloud2 InitialScanAssembler::assembleLatest(
    const Pose& camera_init_to_body_latest, std::int64_t latest_stamp_ns) {
  Cloud::Ptr accumulated(new Cloud);
  for (const auto& frame : impl_->frames) {
    Cloud transformed;
    const Pose body_latest_to_body_i =
        camera_init_to_body_latest.inverse() * frame.camera_init_to_body;
    pcl::transformPointCloud(*frame.cloud, transformed,
                             body_latest_to_body_i.matrix().cast<float>());
    *accumulated += transformed;
  }
  Cloud filtered;
  if (!accumulated->empty()) {
    pcl::VoxelGrid<Point> voxel;
    voxel.setInputCloud(accumulated);
    const float leaf = static_cast<float>(impl_->config.voxel_size);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(filtered);
  }
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(filtered, message);
  message.header.frame_id = impl_->config.body_frame;
  message.header.stamp = toStamp(latest_stamp_ns);
  impl_->current.accumulated_points = filtered.size();
  impl_->current.ready =
      filtered.size() >= impl_->config.min_points &&
      impl_->current.yaw_coverage_rad + impl_->config.yaw_tolerance_rad >=
          impl_->config.required_yaw_rad;
  impl_->current.waiting_for_new_view = !impl_->current.ready;
  return message;
}

void InitialScanAssembler::reset() { impl_->clear("explicit reset requested"); }

const InitialAssemblyStatus& InitialScanAssembler::status() const {
  return impl_->current;
}

}  // namespace fastlio_pcd_localization
