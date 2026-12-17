#include "fastlio_pcd_localization/pcl_backends.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <pcl/common/transforms.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace fastlio_pcd_localization {
namespace {

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using NormalCloud = pcl::PointCloud<pcl::PointNormal>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

Cloud::Ptr downsample(const sensor_msgs::msg::PointCloud2& message, double leaf_size) {
  Cloud::Ptr input(new Cloud);
  pcl::fromROSMsg(message, *input);
  Cloud::Ptr finite(new Cloud);
  finite->reserve(input->size());
  for (const auto& point : *input) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
      finite->push_back(point);
    }
  }
  if (leaf_size <= 0.0) return finite;
  Cloud::Ptr output(new Cloud);
  pcl::VoxelGrid<Point> filter;
  filter.setInputCloud(finite);
  const float leaf = static_cast<float>(leaf_size);
  filter.setLeafSize(leaf, leaf, leaf);
  filter.filter(*output);
  return output;
}

NormalCloud::Ptr addNormals(const Cloud::ConstPtr& cloud, double radius) {
  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
  pcl::NormalEstimationOMP<Point, pcl::Normal> estimator;
  estimator.setInputCloud(cloud);
  estimator.setRadiusSearch(radius);
  estimator.compute(*normals);
  NormalCloud::Ptr output(new NormalCloud);
  pcl::concatenateFields(*cloud, *normals, *output);
  return output;
}

double conditionNumber(const Eigen::VectorXd& eigenvalues) {
  if (eigenvalues.size() == 0 || !eigenvalues.allFinite() ||
      eigenvalues(0) <= 1e-12) {
    return std::numeric_limits<double>::infinity();
  }
  return eigenvalues(eigenvalues.size() - 1) / eigenvalues(0);
}

double wrap(double value) { return std::atan2(std::sin(value), std::cos(value)); }

// The volume the local target actually occupies. MapManager carves the target
// out of the global PCD as a cylinder (xy radius about the query centre) sliced
// by an absolute z band, so that is the shape reconstructed here rather than an
// axis-aligned box -- a box would over-include by up to (sqrt(2)-1)*radius in
// the corners.
struct LocalMapVolume {
  double center_x{0.0};
  double center_y{0.0};
  double radius{0.0};
  double z_min{0.0};
  double z_max{0.0};
  bool valid{false};
};

LocalMapVolume measureLocalMapVolume(const Cloud::ConstPtr& target,
                                     const Eigen::Matrix4f& initial) {
  LocalMapVolume volume;
  if (target->empty()) return volume;
  volume.center_x = static_cast<double>(initial(0, 3));
  volume.center_y = static_cast<double>(initial(1, 3));
  volume.z_min = std::numeric_limits<double>::infinity();
  volume.z_max = -std::numeric_limits<double>::infinity();
  double radius_squared = 0.0;
  for (const auto& point : *target) {
    const double dx = point.x - volume.center_x;
    const double dy = point.y - volume.center_y;
    radius_squared = std::max(radius_squared, dx * dx + dy * dy);
    volume.z_min = std::min(volume.z_min, static_cast<double>(point.z));
    volume.z_max = std::max(volume.z_max, static_cast<double>(point.z));
  }
  volume.radius = std::sqrt(radius_squared);
  volume.valid = volume.z_min <= volume.z_max;
  return volume;
}

// Drop source points that provably cannot have a correspondence because the
// local target simply does not extend that far -- the LiDAR reaches several
// times further than local_map_xy_radius, so a long-sightline scan is mostly
// points the map was never asked to supply.
//
// Why this matters beyond speed: inlier_ratio is inliers/source_points, so
// those points sat in the denominator and dragged the ratio down for a reason
// that has nothing to do with pose quality. Robot data (2026-08-10) shows the
// ratio tracking room size rather than alignment -- 0.999 in a closed space
// with 1547 source points, 0.74 in a corridor with 3500 -- which made
// min_inlier_ratio effectively a gate on sightline length.
//
// The margin is deliberate and load-bearing: only points that cannot match at
// ANY correspondence distance are removed. Points inside the volume with no
// map point nearby are KEPT and still counted as misses, because that is
// exactly the stale-map evidence RejectionReason::MAP_MISMATCH_SUSPECTED reads.
Cloud::Ptr cropToLocalMapVolume(const Cloud::Ptr& source,
                                const Eigen::Matrix4f& initial,
                                const LocalMapVolume& volume, double margin,
                                std::size_t* dropped) {
  if (!volume.valid) return source;
  Cloud::Ptr output(new Cloud);
  output->reserve(source->size());
  const double reach = volume.radius + margin;
  const double reach_squared = reach * reach;
  const double z_low = volume.z_min - margin;
  const double z_high = volume.z_max + margin;
  for (const auto& point : *source) {
    const Eigen::Vector4f mapped =
        initial * Eigen::Vector4f(point.x, point.y, point.z, 1.0F);
    const double dx = mapped.x() - volume.center_x;
    const double dy = mapped.y() - volume.center_y;
    if (dx * dx + dy * dy > reach_squared) continue;
    if (mapped.z() < z_low || mapped.z() > z_high) continue;
    output->push_back(point);
  }
  *dropped = source->size() - output->size();
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = source->is_dense;
  return output;
}

struct CorrespondenceMetrics {
  Matrix6d hessian6{Matrix6d::Zero()};
  Eigen::Matrix3d hessian3{Eigen::Matrix3d::Zero()};
  double squared_error{0.0};
  std::size_t count{0};
};

CorrespondenceMetrics evaluate(const Cloud::ConstPtr& source,
                               const NormalCloud::ConstPtr& target,
                               const Eigen::Matrix4f& pose,
                               double max_correspondence_distance,
                               double rotation_scale_m) {
  pcl::KdTreeFLANN<pcl::PointNormal> tree;
  tree.setInputCloud(target);
  CorrespondenceMetrics metrics;
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  const double max_distance_squared =
      max_correspondence_distance * max_correspondence_distance;
  for (const auto& source_point : *source) {
    const Eigen::Vector4f homogeneous(
        source_point.x, source_point.y, source_point.z, 1.0F);
    const Eigen::Vector4f transformed = pose * homogeneous;
    pcl::PointNormal query;
    query.x = transformed.x();
    query.y = transformed.y();
    query.z = transformed.z();
    if (tree.nearestKSearch(query, 1, indices, distances) <= 0 ||
        distances[0] > max_distance_squared) {
      continue;
    }
    const auto& match = target->points[indices[0]];
    Eigen::Vector3d normal(match.normal_x, match.normal_y, match.normal_z);
    if (!normal.allFinite() || normal.squaredNorm() < 0.5) continue;
    normal.normalize();
    const Eigen::Vector3d position(
        transformed.x(), transformed.y(), transformed.z());
    Eigen::Matrix<double, 1, 6> jacobian6;
    jacobian6 << normal.transpose(), position.cross(normal).transpose();
    metrics.hessian6.noalias() += jacobian6.transpose() * jacobian6;
    const Eigen::Vector3d jacobian3(
        normal.x(), normal.y(), position.cross(normal).z() / rotation_scale_m);
    metrics.hessian3.noalias() += jacobian3 * jacobian3.transpose();
    metrics.squared_error += distances[0];
    ++metrics.count;
  }
  return metrics;
}

}  // namespace

PclRegistrationBackend::PclRegistrationBackend(RegistrationConfig config)
    : config_(std::move(config)) {
  if (config_.source_voxel_size <= 0.0 || config_.target_voxel_size <= 0.0 ||
      config_.normal_radius <= 0.0 || config_.max_correspondence_distance <= 0.0 ||
      config_.maximum_iterations <= 0 || config_.minimum_correspondences < 3 ||
      config_.rotation_scale_m <= 0.0) {
    throw std::invalid_argument("registration configuration values must be positive");
  }
  // A negative value disables the plateau exit; >= 1.0 would stop after the
  // first stalled iteration regardless of progress, which the robot-data sweep
  // shows returns worse poses than not stopping at all.
  if (config_.min_relative_cost_improvement >= 1.0) {
    throw std::invalid_argument("min_relative_cost_improvement must be < 1.0");
  }
  if (config_.cost_plateau_patience < 1) {
    throw std::invalid_argument("cost_plateau_patience must be at least 1");
  }
}

PclRegistrationBackend::~PclRegistrationBackend() = default;

RegistrationResult PclRegistrationBackend::align(
    const sensor_msgs::msg::PointCloud2& source_body_zup,
    const sensor_msgs::msg::PointCloud2& target_map,
    const Pose& initial_map_body) const {
  using Clock = std::chrono::steady_clock;
  const auto ms_since = [](const Clock::time_point& from) {
    return std::chrono::duration<double, std::milli>(Clock::now() - from).count();
  };
  RegistrationResult result;
  result.pose_map_body = initial_map_body;
  const auto source_prep_started = Clock::now();
  Cloud::Ptr source = downsample(source_body_zup, config_.source_voxel_size);
  result.source_prep_ms = ms_since(source_prep_started);
  const auto target_prep_started = Clock::now();
  const Cloud::Ptr target = downsample(target_map, config_.target_voxel_size);
  result.target_prep_ms = ms_since(target_prep_started);
  result.target_points = target->size();
  if (source->empty() || target->empty()) {
    result.source_points = source->size();
    result.rejection_reason = RejectionReason::REGISTRATION_REJECTED;
    result.detail = "empty source or local target after voxel filtering";
    return result;
  }

  const Eigen::Matrix4f initial = initial_map_body.matrix().cast<float>();
  if (config_.crop_source_to_local_map) {
    const auto crop_started = Clock::now();
    const LocalMapVolume volume = measureLocalMapVolume(target, initial);
    std::size_t dropped = 0;
    source = cropToLocalMapVolume(source, initial, volume,
                                  config_.max_correspondence_distance, &dropped);
    result.source_points_outside_local_map = dropped;
    result.local_map_radius_m = volume.radius;
    result.source_prep_ms += ms_since(crop_started);
    if (source->empty()) {
      result.source_points = 0;
      result.rejection_reason = RejectionReason::REGISTRATION_REJECTED;
      result.detail =
          "every source point falls outside the local target volume";
      return result;
    }
  }
  // Set after cropping on purpose: this is the denominator of inlier_ratio, and
  // points that cannot possibly match do not belong in it.
  result.source_points = source->size();

  const auto started = std::chrono::steady_clock::now();
  const auto normals_started = Clock::now();
  const NormalCloud::Ptr target_normals = addNormals(target, config_.normal_radius);
  result.normals_ms = ms_since(normals_started);
  Eigen::Matrix4f final = initial;
  bool valid_iteration = false;
  // The local target cloud does not change across ICP iterations, so the
  // KdTree is built exactly once here instead of being rebuilt (and the whole
  // cloud re-indexed) on every iteration of the loop below.
  const auto kdtree_started = Clock::now();
  pcl::KdTreeFLANN<pcl::PointNormal> tree;
  tree.setInputCloud(target_normals);
  result.kdtree_ms = ms_since(kdtree_started);
  const auto icp_started = Clock::now();
  // TEMP-ICP-TRACE
  if (config_.collect_iteration_trace) {
    result.iteration_trace.reserve(
        static_cast<std::size_t>(config_.maximum_iterations));
  }
  // Overwritten by whichever break below fires; staying put means the loop ran
  // out of iterations.
  result.exit_reason = IcpExitReason::ITERATION_LIMIT;
  // The iterate with the lowest cost, which is NOT generally the last one: with
  // nearest neighbours re-associated every iteration, a weakly constrained pose
  // creeps and drives the cost back up after passing through its minimum. Seed
  // with the initial guess so a loop that learns nothing returns no correction
  // rather than a random walk away from the prediction.
  Eigen::Matrix4f best_pose = initial;
  double best_mean_squared_error = std::numeric_limits<double>::infinity();
  double previous_mean_squared_error = std::numeric_limits<double>::infinity();
  int consecutive_stalls = 0;
  for (int iteration = 0; iteration < config_.maximum_iterations; ++iteration) {
    ++result.iterations_run;
    Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
    Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
    std::size_t correspondences = 0;
    // Drives the cost-plateau exit below; also reported in the trace row.
    double squared_residual_sum = 0.0;
    std::vector<int> indices(1);
    std::vector<float> distances(1);
    const double maximum_squared = config_.max_correspondence_distance *
                                   config_.max_correspondence_distance;
    for (const auto& source_point : *source) {
      const Eigen::Vector4f homogeneous(
          source_point.x, source_point.y, source_point.z, 1.0F);
      const Eigen::Vector4f transformed = final * homogeneous;
      pcl::PointNormal query;
      query.x = transformed.x();
      query.y = transformed.y();
      query.z = transformed.z();
      if (tree.nearestKSearch(query, 1, indices, distances) <= 0 ||
          distances[0] > maximum_squared) {
        continue;
      }
      const auto& match = target_normals->points[indices[0]];
      Eigen::Vector3d normal(match.normal_x, match.normal_y, match.normal_z);
      if (!normal.allFinite() || normal.squaredNorm() < 0.5) continue;
      normal.normalize();
      const Eigen::Vector3d position(
          transformed.x(), transformed.y(), transformed.z());
      const Eigen::Vector3d target_position(match.x, match.y, match.z);
      const double residual = normal.dot(position - target_position);
      const Eigen::Vector3d jacobian(
          normal.x(), normal.y(), position.cross(normal).z());
      hessian.noalias() += jacobian * jacobian.transpose();
      gradient.noalias() += jacobian * residual;
      squared_residual_sum += residual * residual;
      ++correspondences;
    }
    if (correspondences < config_.minimum_correspondences) {
      result.exit_reason = IcpExitReason::TOO_FEW_CORRESPONDENCES;
      break;
    }
    // The sweep above ran at the pose this iteration STARTED from, so this cost
    // belongs to `final` as it stands right now -- before the update below
    // moves it. That is what makes it valid to remember `final` as the best
    // iterate here.
    const double mean_squared_error =
        squared_residual_sum / static_cast<double>(correspondences);
    if (mean_squared_error < best_mean_squared_error) {
      best_mean_squared_error = mean_squared_error;
      best_pose = final;
    }
    // Evaluated here but acted on after the trace row is recorded, so the step
    // we decline to take still shows up in the diagnostics. Patience matters:
    // a single stalled iteration is often followed by real progress, and
    // exiting on the first one measurably returned worse poses (see the sweep
    // table on RegistrationConfig::min_relative_cost_improvement).
    if (iteration > 0 && config_.min_relative_cost_improvement >= 0.0) {
      const bool stalled =
          previous_mean_squared_error - mean_squared_error <
          config_.min_relative_cost_improvement * previous_mean_squared_error;
      consecutive_stalls = stalled ? consecutive_stalls + 1 : 0;
    }
    const bool cost_plateaued =
        config_.min_relative_cost_improvement >= 0.0 &&
        consecutive_stalls >= config_.cost_plateau_patience;
    previous_mean_squared_error = mean_squared_error;
    const Eigen::LDLT<Eigen::Matrix3d> decomposition(hessian);
    if (decomposition.info() != Eigen::Success) {
      result.exit_reason = IcpExitReason::SOLVER_FAILED;
      break;
    }
    Eigen::Vector3d delta = -decomposition.solve(gradient);
    if (!delta.allFinite()) {
      result.exit_reason = IcpExitReason::NON_FINITE_DELTA;
      break;
    }
    const Eigen::Vector3d raw_delta = delta;  // TEMP-ICP-TRACE
    const double xy_step = delta.head<2>().norm();
    const double yaw_step = std::abs(delta.z());
    const double scale = std::max(
        {1.0, xy_step / 0.2, yaw_step / (5.0 * M_PI / 180.0)});
    delta /= scale;
    // TEMP-ICP-TRACE: begin
    if (config_.collect_iteration_trace) {
      IcpIterationTrace row;
      row.iteration = iteration;
      row.raw_dx = raw_delta.x();
      row.raw_dy = raw_delta.y();
      row.raw_dyaw = raw_delta.z();
      row.clamp_scale = scale;
      row.applied_dx = delta.x();
      row.applied_dy = delta.y();
      row.applied_dyaw = delta.z();
      row.correspondences = correspondences;
      row.mean_squared_error =
          squared_residual_sum / static_cast<double>(correspondences);
      // Averaged so the value is comparable across iterations even when the
      // correspondence count moves, and across source voxel sizes.
      const Eigen::Matrix3d averaged_hessian =
          hessian / static_cast<double>(correspondences);
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(averaged_hessian);
      row.hessian_lambda_min = solver.info() == Eigen::Success
                                   ? solver.eigenvalues()(0)
                                   : std::numeric_limits<double>::quiet_NaN();
      result.iteration_trace.push_back(row);
    }
    // TEMP-ICP-TRACE: end
    if (cost_plateaued) {
      result.exit_reason = IcpExitReason::COST_PLATEAU;
      break;
    }
    Eigen::Matrix4f update = Eigen::Matrix4f::Identity();
    update.block<3, 3>(0, 0) =
        Eigen::AngleAxisf(static_cast<float>(delta.z()),
                          Eigen::Vector3f::UnitZ()).toRotationMatrix();
    update(0, 3) = static_cast<float>(delta.x());
    update(1, 3) = static_cast<float>(delta.y());
    final = update * final;
    valid_iteration = true;
    if (delta.head<2>().norm() < 1e-4 && std::abs(delta.z()) < 1e-5) {
      result.exit_reason = IcpExitReason::CONVERGED;
      break;
    }
  }
  // Hand back the best iterate rather than the last one. Everything below --
  // the yaw correction, the correction magnitudes, and evaluate()'s fitness /
  // inlier / eigenvalue metrics -- is therefore computed at the pose actually
  // returned, so the gates judge what the caller receives.
  final = best_pose;
  result.converged = valid_iteration;
  const double yaw_correction = wrap(
      std::atan2(static_cast<double>(final(1, 0)),
                 static_cast<double>(final(0, 0))) -
      std::atan2(static_cast<double>(initial(1, 0)),
                 static_cast<double>(initial(0, 0))));
  result.pose_map_body = initial_map_body;
  result.pose_map_body.translation().x() = static_cast<double>(final(0, 3));
  result.pose_map_body.translation().y() = static_cast<double>(final(1, 3));
  result.pose_map_body.linear() =
      Eigen::AngleAxisd(yaw_correction, Eigen::Vector3d::UnitZ()) *
      initial_map_body.linear();
  result.icp_ms = ms_since(icp_started);
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();

  const CorrespondenceMetrics metrics = evaluate(
      source, target_normals, final, config_.max_correspondence_distance,
      config_.rotation_scale_m);
  result.inliers = metrics.count;
  result.correspondences = metrics.count;
  result.inlier_ratio = static_cast<double>(result.inliers) /
                        static_cast<double>(result.source_points);
  result.fitness = result.inliers > 0
      ? metrics.squared_error / static_cast<double>(result.inliers)
      : std::numeric_limits<double>::infinity();
  if (metrics.count > 0) {
    const Matrix6d hessian6 =
        metrics.hessian6 / static_cast<double>(metrics.count);
    const Eigen::Matrix3d hessian3 =
        metrics.hessian3 / static_cast<double>(metrics.count);
    Eigen::SelfAdjointEigenSolver<Matrix6d> solver6(hessian6);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver3(hessian3);
    if (solver6.info() == Eigen::Success) {
      for (int index = 0; index < 6; ++index) {
        result.full6_eigenvalues[index] = solver6.eigenvalues()(index);
      }
      result.full6_condition_score = conditionNumber(solver6.eigenvalues());
    } else {
      result.full6_condition_score = std::numeric_limits<double>::infinity();
    }
    if (solver3.info() == Eigen::Success) {
      for (int index = 0; index < 3; ++index) {
        result.planar_eigenvalues[index] = solver3.eigenvalues()(index);
      }
      result.planar_lambda_min = solver3.eigenvalues()(0);
      result.planar_condition_score = conditionNumber(solver3.eigenvalues());
    } else {
      result.planar_condition_score = std::numeric_limits<double>::infinity();
      result.planar_lambda_min = 0.0;
    }
  } else {
    result.full6_condition_score = std::numeric_limits<double>::infinity();
    result.planar_condition_score = std::numeric_limits<double>::infinity();
    result.planar_lambda_min = 0.0;
  }
  result.degeneracy_score = result.planar_condition_score;

  const Eigen::Matrix4f delta = initial.inverse() * final;
  result.correction_xy_m = std::hypot(static_cast<double>(delta(0, 3)),
                                      static_cast<double>(delta(1, 3)));
  result.correction_yaw_rad = std::abs(yaw_correction);
  if (!result.converged) {
    result.rejection_reason = RejectionReason::REGISTRATION_REJECTED;
    result.detail = "SE(2) point-to-plane solver did not converge";
  }
  return result;
}

}  // namespace fastlio_pcd_localization
