// fastlio_scancontext_backend.cpp
//
// Scan Context loop-closure detector + GTSAM pose-graph backend for the AgiBot
// X2. This node REPLACES RTAB-Map's continuous scan-to-map localization: it
// receives the cold-start anchor from /initialpose (published by
// fastlio_pcd_localizer after 3D-BBS + ICP confirmation) and, instead of
// feeding it into RTAB-Map, uses it directly as the map-frame prior. It then
// runs Scan Context detection + ICP refinement on FAST-LIO's keyframes and
// optimizes a pose graph, and it is the SOLE authority for
//   map -> camera_init      (correction, updated on loop closure)
//   map -> base_footprint   (dead-reckoned at odometry rate for Nav2)
//
// Single-authority rule: in the scancontext launch nothing else publishes
// these two edges (the legacy fastlio_pcd_handoff_bridge and the RTAB-Map
// localization instance are both left out of that launch file).

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include "scancontext/Scancontext.h"

namespace {

using Pose = Eigen::Isometry3d;
using SCPointType = pcl::PointXYZI;

Pose toPose(const Eigen::Matrix4d& m) {
  Pose p;
  p.matrix() = m;
  return p;
}

gtsam::Pose3 toGtsam(const Pose& p) {
  return gtsam::Pose3(p.matrix());
}

Pose fromGtsam(const gtsam::Pose3& p) {
  return toPose(p.matrix());
}

gtsam::noiseModel::Diagonal::shared_ptr noiseFromVector(
    const std::vector<double>& v) {
  Eigen::Matrix<double, 6, 1> s;
  s.setConstant(0.1);
  for (int i = 0; i < 6 && i < static_cast<int>(v.size()); ++i) {
    s[i] = v[i];
  }
  return gtsam::noiseModel::Diagonal::Sigmas(s);
}

double yawDeg(const Eigen::Matrix3d& r) {
  return std::atan2(r(1, 0), r(0, 0)) * 180.0 / M_PI;
}

}  // namespace

class FastlioScanContextBackend : public rclcpp::Node {
 public:
  FastlioScanContextBackend()
      : Node("fastlio_scancontext_backend"),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        tf_broadcaster_(this) {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "camera_init");
    body_frame_ = declare_parameter<std::string>("body_frame", "body");
    body_zup_frame_ = declare_parameter<std::string>("body_zup_frame", "body_zup");
    base_footprint_frame_ =
        declare_parameter<std::string>("base_footprint_frame", "base_footprint");
    scan_topic_ = declare_parameter<std::string>(
        "scan_topic", "/cloud_registered_body_zup");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
    initialpose_topic_ =
        declare_parameter<std::string>("initialpose_topic", "/initialpose");

    keyframe_distance_m_ = declare_parameter<double>("keyframe_distance_m", 1.0);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.2);

    sc_pc_max_radius_ = declare_parameter<double>("sc_pc_max_radius", 25.0);
    sc_num_ring_ = declare_parameter<int>("sc_num_ring", 20);
    sc_num_sector_ = declare_parameter<int>("sc_num_sector", 60);
    sc_dist_thres_ = declare_parameter<double>("sc_dist_thres", 0.13);
    sc_exclude_recent_ = declare_parameter<int>("sc_exclude_recent", 50);

    icp_max_correspondence_ = declare_parameter<double>("icp_max_correspondence", 2.0);
    icp_max_iterations_ = declare_parameter<int>("icp_max_iterations", 50);
    icp_fitness_thres_ = declare_parameter<double>("icp_fitness_thres", 0.15);

    prior_noise_ = declare_parameter<std::vector<double>>(
        "prior_noise", {0.15, 0.15, 0.10, 0.20, 0.20, 0.20});
    odom_noise_ = declare_parameter<std::vector<double>>(
        "odom_noise", {0.05, 0.05, 0.03, 0.005, 0.005, 0.01});
    loop_noise_ = declare_parameter<std::vector<double>>(
        "loop_noise", {0.10, 0.10, 0.05, 0.01, 0.01, 0.05});

    sc_manager_.PC_MAX_RADIUS = sc_pc_max_radius_;
    sc_manager_.PC_NUM_RING = sc_num_ring_;
    sc_manager_.PC_NUM_SECTOR = sc_num_sector_;
    sc_manager_.PC_UNIT_SECTORANGLE = 360.0 / double(sc_num_sector_);
    sc_manager_.PC_UNIT_RINGGAP = sc_pc_max_radius_ / double(sc_num_ring_);
    sc_manager_.SC_DIST_THRES = sc_dist_thres_;
    sc_manager_.NUM_EXCLUDE_RECENT = sc_exclude_recent_;

    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&FastlioScanContextBackend::onScan, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(20),
        std::bind(&FastlioScanContextBackend::onOdom, this, std::placeholders::_1));
    initialpose_sub_ =
        create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            initialpose_topic_, rclcpp::QoS(1).transient_local(),
            std::bind(&FastlioScanContextBackend::onInitialpose, this,
                      std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "Scan Context backend ready. Sole TF authority for %s->%s and "
                "%s->%s. Waiting for /initialpose anchor.",
                map_frame_.c_str(), odom_frame_.c_str(),
                map_frame_.c_str(), base_footprint_frame_.c_str());
  }

 private:
  void onInitialpose(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    auto T_ci_body = lookupTf(odom_frame_, body_frame_, msg->header.stamp);
    auto T_ci_zup = lookupTf(odom_frame_, body_zup_frame_, msg->header.stamp);
    if (!T_ci_body || !T_ci_zup) {
      RCLCPP_WARN(get_logger(),
                  "initialpose: cannot resolve %s->%s / %s->%s; skipping",
                  odom_frame_.c_str(), body_frame_.c_str(),
                  odom_frame_.c_str(), body_zup_frame_.c_str());
      return;
    }
    const Pose T_map_body = poseFromMsg(msg->pose.pose);
    const Pose T_body_zup = T_ci_body->inverse() * (*T_ci_zup);
    const Pose T_map_zup = T_map_body * T_body_zup;
    const Pose T_map_ci = T_map_zup * T_ci_zup->inverse();

    {
      std::lock_guard<std::mutex> lock(mutex_);
      T_map_camera_init_ = T_map_ci;
      anchor_received_ = true;
      if (!keyframes_.empty()) {
        reseedAfterAnchorLocked();
      }
    }
    RCLCPP_INFO(get_logger(),
                "Anchor received: map->camera_init = [%.3f %.3f %.3f] yaw=%.2fdeg",
                T_map_ci.translation().x(), T_map_ci.translation().y(),
                T_map_ci.translation().z(), yawDeg(T_map_ci.rotation()));
    broadcastMapCameraInit(this->now());
    optimizeNow();
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_odom_ = msg;
    if (!anchor_received_ || !T_map_camera_init_) {
      return;
    }
    const Pose T_ci_body = poseFromMsg(msg->pose.pose);
    const Pose T_map_body = (*T_map_camera_init_) * T_ci_body;
    broadcastTransform(map_frame_, base_footprint_frame_, T_map_body,
                       msg->header.stamp);
  }

  void onScan(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (msg->header.frame_id != body_zup_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Scan frame '%s' != expected '%s'",
                           msg->header.frame_id.c_str(), body_zup_frame_.c_str());
      return;
    }
    const rclcpp::Time stamp = msg->header.stamp;
    const auto T_ci_zup = lookupTf(odom_frame_, body_zup_frame_, stamp);
    if (!T_ci_zup) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "no %s->%s at scan stamp; skipping keyframe",
                           odom_frame_.c_str(), body_zup_frame_.c_str());
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!keyframes_.empty()) {
        const Eigen::Vector3d delta =
            T_ci_zup->translation() - last_keyframe_ci_pos_;
        if (delta.norm() < keyframe_distance_m_) {
          return;
        }
      }
    }

    pcl::PointCloud<SCPointType>::Ptr cloud(new pcl::PointCloud<SCPointType>());
    pcl::fromROSMsg(*msg, *cloud);
    if (cloud->empty()) {
      return;
    }
    pcl::VoxelGrid<SCPointType> voxel;
    voxel.setLeafSize(static_cast<float>(voxel_size_),
                      static_cast<float>(voxel_size_),
                      static_cast<float>(voxel_size_));
    voxel.setInputCloud(cloud);
    pcl::PointCloud<SCPointType>::Ptr cloud_ds(new pcl::PointCloud<SCPointType>());
    voxel.filter(*cloud_ds);
    if (cloud_ds->size() < 20) {
      return;
    }

    const int keyframe_id = addKeyframe(cloud_ds, *T_ci_zup, stamp);

    sc_manager_.makeAndSaveScancontextAndKeys(*cloud_ds);
    const auto loop = sc_manager_.detectLoopClosureID();
    const int loop_id = loop.first;
    if (loop_id < 0) {
      return;
    }
    RCLCPP_INFO(get_logger(),
                "[SC] loop candidate: frame %d <-> %d, yaw_diff=%.1fdeg",
                keyframe_id, loop_id, loop.second * 180.0 / M_PI);

    Keyframe loop_kf;
    Keyframe cur_kf;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      loop_kf = keyframes_[loop_id];
      cur_kf = keyframes_[keyframe_id];
    }

    const Pose T_loop_current_guess =
        loop_kf.T_cameraInit_bodyZup.inverse() * cur_kf.T_cameraInit_bodyZup;

    pcl::IterativeClosestPoint<SCPointType, SCPointType> icp;
    icp.setInputSource(cur_kf.cloud);
    icp.setInputTarget(loop_kf.cloud);
    icp.setMaxCorrespondenceDistance(static_cast<float>(icp_max_correspondence_));
    icp.setMaximumIterations(icp_max_iterations_);
    pcl::PointCloud<SCPointType> aligned;
    icp.align(aligned, T_loop_current_guess.matrix().cast<float>());

    if (!icp.hasConverged()) {
      RCLCPP_WARN(get_logger(), "[SC] ICP did not converge; rejecting loop");
      return;
    }
    const double fitness = icp.getFitnessScore();
    if (fitness > icp_fitness_thres_) {
      RCLCPP_WARN(get_logger(), "[SC] ICP fitness %.4f > %.4f; rejecting loop",
                  fitness, icp_fitness_thres_);
      return;
    }
    const Pose T_loop_current = toPose(icp.getFinalTransformation().cast<double>());

    {
      std::lock_guard<std::mutex> lock(mutex_);
      graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          loop_id, keyframe_id, toGtsam(T_loop_current), noiseFromVector(loop_noise_));
    }
    RCLCPP_INFO(get_logger(),
                "[SC] loop ACCEPTED %d<->%d fitness=%.4f; optimizing",
                keyframe_id, loop_id, fitness);
    optimizeNow();
    broadcastMapCameraInit(this->now());
  }

  int addKeyframe(const pcl::PointCloud<SCPointType>::Ptr cloud,
                  const Pose& T_ci_zup, const rclcpp::Time& stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    const int id = static_cast<int>(keyframes_.size());
    Keyframe kf;
    kf.cloud = cloud;
    kf.T_cameraInit_bodyZup = T_ci_zup;
    kf.stamp = stamp;
    keyframes_.push_back(kf);
    last_keyframe_ci_pos_ = T_ci_zup.translation();

    const gtsam::Key key = id;
    if (id == 0) {
      if (anchor_received_ && T_map_camera_init_) {
        const Pose X0 = (*T_map_camera_init_) * T_ci_zup;
        initial_.insert(key, toGtsam(X0));
        graph_.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
            key, toGtsam(X0), noiseFromVector(prior_noise_));
      } else {
        // Anchor not yet available: seed temporarily in the camera_init frame.
        initial_.insert(key, toGtsam(T_ci_zup));
      }
      return id;
    }

    const Keyframe& prev = keyframes_[id - 1];
    const Pose T_prev_cur = prev.T_cameraInit_bodyZup.inverse() * T_ci_zup;
    const gtsam::Key key_prev = id - 1;

    Pose X_cur;
    if (T_map_camera_init_) {
      X_cur = (*T_map_camera_init_) * T_ci_zup;
    } else {
      const Pose X_prev = fromGtsam(initial_.at<gtsam::Pose3>(key_prev));
      X_cur = X_prev * T_prev_cur;
    }
    initial_.insert(key, toGtsam(X_cur));
    graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key_prev, key, toGtsam(T_prev_cur), noiseFromVector(odom_noise_));
    return id;
  }

  // Called (with mutex held) when the anchor arrives after some keyframes were
  // already added: re-seed every node from the now-known map->camera_init and
  // attach the prior to the first keyframe.
  void reseedAfterAnchorLocked() {
    const Pose T_map_ci = *T_map_camera_init_;
    for (std::size_t i = 0; i < keyframes_.size(); ++i) {
      const Pose X_i = T_map_ci * keyframes_[i].T_cameraInit_bodyZup;
      if (initial_.exists(static_cast<gtsam::Key>(i))) {
        initial_.update(static_cast<gtsam::Key>(i), toGtsam(X_i));
      } else {
        initial_.insert(static_cast<gtsam::Key>(i), toGtsam(X_i));
      }
    }
    if (!prior_added_ && !keyframes_.empty()) {
      const Pose X0 = T_map_ci * keyframes_[0].T_cameraInit_bodyZup;
      graph_.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
          0, toGtsam(X0), noiseFromVector(prior_noise_));
      prior_added_ = true;
    }
  }

  void optimizeNow() {
    if (keyframes_.empty() || !anchor_received_) {
      return;
    }
    gtsam::LevenbergMarquardtOptimizer optimizer(graph_, initial_);
    const gtsam::Values result = optimizer.optimize();

    std::lock_guard<std::mutex> lock(mutex_);
    initial_ = result;
    const gtsam::Key latest_key = static_cast<gtsam::Key>(keyframes_.size() - 1);
    const Pose X_latest = fromGtsam(result.at<gtsam::Pose3>(latest_key));
    const Pose T_ci_zup_latest = keyframes_.back().T_cameraInit_bodyZup;
    T_map_camera_init_ = X_latest * T_ci_zup_latest.inverse();
  }

  void broadcastMapCameraInit(const rclcpp::Time& stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!T_map_camera_init_) {
      return;
    }
    broadcastTransform(map_frame_, odom_frame_, *T_map_camera_init_, stamp);
  }

  void broadcastTransform(const std::string& parent, const std::string& child,
                          const Pose& pose, const rclcpp::Time& stamp) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = pose.translation().x();
    transform.transform.translation.y = pose.translation().y();
    transform.transform.translation.z = pose.translation().z();
    const Eigen::Quaterniond q(pose.linear());
    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    transform.transform.rotation.w = q.w();
    tf_broadcaster_.sendTransform(transform);
  }

  std::optional<Pose> lookupTf(const std::string& from, const std::string& to,
                               const rclcpp::Time& stamp) {
    try {
      const geometry_msgs::msg::TransformStamped tf =
          tf_buffer_.lookupTransform(from, to, stamp, tf2::durationFromSec(0.1));
      Pose T = Pose::Identity();
      T.translation() = Eigen::Vector3d(tf.transform.translation.x,
                                        tf.transform.translation.y,
                                        tf.transform.translation.z);
      const Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                                 tf.transform.rotation.y, tf.transform.rotation.z);
      if (q.norm() < 1e-9) {
        return std::nullopt;
      }
      T.linear() = q.normalized().toRotationMatrix();
      return T;
    } catch (const tf2::TransformException& e) {
      return std::nullopt;
    }
  }

  static Pose poseFromMsg(const geometry_msgs::msg::Pose& p) {
    const Eigen::Quaterniond q(p.orientation.w, p.orientation.x,
                               p.orientation.y, p.orientation.z);
    Pose pose = Pose::Identity();
    pose.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    pose.linear() = q.normalized().toRotationMatrix();
    return pose;
  }

  struct Keyframe {
    pcl::PointCloud<SCPointType>::Ptr cloud;
    Pose T_cameraInit_bodyZup;
    rclcpp::Time stamp;
  };

  std::string map_frame_, odom_frame_, body_frame_, body_zup_frame_,
      base_footprint_frame_, scan_topic_, odom_topic_, initialpose_topic_;
  double keyframe_distance_m_, voxel_size_;
  double sc_pc_max_radius_, sc_dist_thres_;
  int sc_num_ring_, sc_num_sector_, sc_exclude_recent_;
  double icp_max_correspondence_, icp_fitness_thres_;
  int icp_max_iterations_;
  std::vector<double> prior_noise_, odom_noise_, loop_noise_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initialpose_sub_;

  std::mutex mutex_;
  SCManager sc_manager_;
  std::vector<Keyframe> keyframes_;
  Eigen::Vector3d last_keyframe_ci_pos_ = Eigen::Vector3d::Zero();
  bool anchor_received_ = false;
  bool prior_added_ = false;
  std::optional<Pose> T_map_camera_init_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;

  gtsam::NonlinearFactorGraph graph_;
  gtsam::Values initial_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioScanContextBackend>());
  rclcpp::shutdown();
  return 0;
}