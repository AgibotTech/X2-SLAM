// Phase 1 (2026-08-12) of the "hand continuous tracking back to RTAB-Map"
// restructure: fastlio_pcd_localizer_node.cpp now stops publishing TF once it
// confirms a cold-start pose and instead sends it to RTAB-Map's `initialpose`
// topic. This node fills the gap that leaves: Nav2 needs a single-hop
// map->base_footprint at IMU rate, but RTAB-Map only ever publishes
// map->camera_init (its odom_frame_id), at scan rate, and does not know the
// base_footprint frame name.
//
// Three-stage handoff (see the plan doc for the full rationale):
//  1. Before any initialpose has arrived: nothing is published (matches the
//     pre-handoff state where nothing published map->base_footprint either).
//  2. The instant initialpose arrives: this node derives its own
//     map->camera_init correction from that same confirmed pose (already
//     validated by 3D-BBS + multi-frame confirmation) and starts publishing
//     map->base_footprint AND map->camera_init immediately, without waiting
//     for RTAB-Map to process anything.
//  3. Once RTAB-Map's own map->camera_init TF is observed to have moved off
//     identity (its next process() cycle after the initialpose, expected
//     within one scan period), this node switches to reading that TF live
//     every tick and stops re-publishing map->camera_init itself -- RTAB-Map
//     is the sole authority for that edge from then on.
//
// 2026-08-18 fix: the stage-3 check used to run unconditionally on every IMU
// tick, even before this node had ever received an initialpose (stage 1).
// RTAB-Map in localization mode (Mem/IncrementalMemory=false) runs its own
// ICP against the loaded db and can make map->camera_init non-identity on
// its own, with no initialpose involved -- and a stale TF left by a prior
// process can do the same. Either one used to be accepted as "handoff
// succeeded" even though this session's pcd_localizer never confirmed
// anything (field-reproduced 2026-08-17: the switch log fired 8-15s before
// 3D-BBS produced its first candidate). The check now only runs once anchor_
// is set (this node's own stage-2 has actually started) and min_settle_sec_
// has elapsed since, so it cannot fire before a real handoff could have
// happened.
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace {

using Pose = Eigen::Isometry3d;

Pose poseToEigen(const geometry_msgs::msg::Pose& pose) {
  Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x,
                                pose.orientation.y, pose.orientation.z);
  Pose result = Pose::Identity();
  result.linear() = quaternion.normalized().toRotationMatrix();
  result.translation() =
      Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  return result;
}

// Same composition fastlio_pcd_localization/localization_core.cpp uses: the
// slow map->camera_init correction times the fast, live camera_init->body.
Pose predictMapToBody(const Pose& map_to_camera_init,
                      const Pose& camera_init_to_body) {
  return map_to_camera_init * camera_init_to_body;
}

// Inverse of predictMapToBody: the map->camera_init correction consistent
// with a measured map->body pose and the camera_init->body transform sampled
// at that same instant.
Pose measureMapToCameraInit(const Pose& map_to_body,
                            const Pose& camera_init_to_body_at_stamp) {
  return map_to_body * camera_init_to_body_at_stamp.inverse();
}

bool isIdentity(const geometry_msgs::msg::Transform& transform, double eps) {
  return std::abs(transform.translation.x) < eps &&
         std::abs(transform.translation.y) < eps &&
         std::abs(transform.translation.z) < eps &&
         std::abs(transform.rotation.x) < eps &&
         std::abs(transform.rotation.y) < eps &&
         std::abs(transform.rotation.z) < eps &&
         std::abs(transform.rotation.w - 1.0) < eps;
}

}  // namespace

class FastlioPcdHandoffBridge : public rclcpp::Node {
 public:
  static constexpr const char* kBuildTag = "20260818-handoff-requires-own-anchor";

  FastlioPcdHandoffBridge()
      : Node("fastlio_pcd_handoff_bridge"),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        tf_broadcaster_(this) {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "camera_init");
    body_frame_ = declare_parameter<std::string>("body_frame", "body_zup");
    base_footprint_frame_ =
        declare_parameter<std::string>("base_footprint_frame", "base_footprint");
    // Same IMU fastlio_pcd_localizer_node.cpp integrates -- must stay on the
    // same clock as the anchor stamp and the camera_init->body transform.
    imu_topic_ = declare_parameter<std::string>(
        "imu_topic", "/aima/hal/sensor/lidar_chest_front/imu");
    tf_lookup_timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.1);
    identity_epsilon_ = declare_parameter<double>("identity_epsilon", 1e-6);
    // Guards against a stale/pre-existing non-identity map->camera_init TF
    // being mistaken for RTAB-Map having just processed THIS session's
    // initialpose: require at least one Rtabmap/DetectionRate cycle (1 Hz in
    // the current launch config) plus margin to have elapsed since anchor_
    // was established before the off-identity check is even consulted.
    min_settle_sec_ = declare_parameter<double>("min_settle_sec", 1.5);

    initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "initialpose", rclcpp::QoS(1),
        std::bind(&FastlioPcdHandoffBridge::onInitialPose, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        std::bind(&FastlioPcdHandoffBridge::onImu, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "fastlio_pcd_handoff_bridge started (BUILD_TAG=%s): waiting "
                "for initialpose as the handoff anchor, will switch to "
                "reading %s->%s once RTAB-Map moves it off identity and "
                "min_settle_sec=%.2fs has elapsed since anchor established",
                kBuildTag, map_frame_.c_str(), odom_frame_.c_str(),
                min_settle_sec_);
  }

 private:
  void onInitialPose(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message) {
    // Look up camera_init->body AT THE MESSAGE'S OWN STAMP, not the latest
    // sample: pcd_localizer composed this pose from a specific instant, and
    // deriving the correction requires the exact same instant on the other
    // side of the composition, or the two halves disagree by however far the
    // robot moved between them.
    geometry_msgs::msg::TransformStamped camera_init_to_body_msg;
    try {
      camera_init_to_body_msg = tf_buffer_.lookupTransform(
          odom_frame_, body_frame_, message->header.stamp,
          tf2::durationFromSec(tf_lookup_timeout_sec_));
    } catch (const tf2::TransformException& error) {
      RCLCPP_WARN(get_logger(),
                  "handoff: received initialpose but could not look up "
                  "%s->%s at its stamp (%s); dropping this anchor candidate",
                  odom_frame_.c_str(), body_frame_.c_str(), error.what());
      return;
    }
    const Pose map_to_body = poseToEigen(message->pose.pose);
    const Pose camera_init_to_body =
        tf2::transformToEigen(camera_init_to_body_msg.transform);
    std::lock_guard<std::mutex> lock(anchor_mutex_);
    anchor_ = measureMapToCameraInit(map_to_body, camera_init_to_body);
    anchor_established_sec_ = now().seconds();
    using_rtabmap_tf_ = false;
    RCLCPP_INFO(get_logger(),
                "handoff anchor established from initialpose; publishing "
                "map->%s directly until RTAB-Map's %s->%s TF moves off "
                "identity",
                base_footprint_frame_.c_str(), map_frame_.c_str(),
                odom_frame_.c_str());
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr /*message*/) {
    Pose anchor;
    bool have_anchor = false;
    bool publish_camera_init_ourselves = false;
    {
      std::lock_guard<std::mutex> lock(anchor_mutex_);
      // Only consider "has RTAB-Map taken the edge over" once THIS node has
      // actually received an initialpose of its own (anchor_ set) and enough
      // time has passed for RTAB-Map to have processed it (min_settle_sec_,
      // roughly one Rtabmap/DetectionRate cycle). Without this gate, RTAB-Map
      // localizing on its own against the loaded db (it does its own ICP in
      // Mem/IncrementalMemory=false mode, no initialpose required) -- or a
      // stale map->camera_init TF left by a prior process -- makes
      // map->camera_init non-identity for reasons that have nothing to do
      // with this session's BBS-confirmed handoff, and used to be accepted
      // as "handoff succeeded" regardless (2026-08-17 field report: this
      // switch fired 8-15s before 3D-BBS even produced a candidate, while
      // pcd_localizer_node's own log never showed a confirmed anchor at
      // all).
      if (!using_rtabmap_tf_ && anchor_ &&
          now().seconds() - anchor_established_sec_ >= min_settle_sec_) {
        // Best-effort, every-tick check for RTAB-Map having taken the edge
        // over. Must never block: a missing TF here just means "not yet".
        try {
          const auto rtabmap_tf =
              tf_buffer_.lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
          if (!isIdentity(rtabmap_tf.transform, identity_epsilon_)) {
            using_rtabmap_tf_ = true;
            RCLCPP_INFO(get_logger(),
                        "%s->%s is no longer identity; switching anchor "
                        "source to RTAB-Map's own TF",
                        map_frame_.c_str(), odom_frame_.c_str());
          }
        } catch (const tf2::TransformException&) {
          // Not published yet -- stay on the initialpose-derived anchor.
        }
      }
      if (using_rtabmap_tf_) {
        // Re-read every tick: RTAB-Map keeps correcting this edge (proximity
        // detection, loop closure), unlike the handoff-instant anchor, which
        // is frozen until RTAB-Map takes over.
        try {
          const auto latest =
              tf_buffer_.lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
          anchor = tf2::transformToEigen(latest.transform);
          have_anchor = true;
        } catch (const tf2::TransformException&) {
          have_anchor = false;
        }
      } else if (anchor_) {
        anchor = *anchor_;
        have_anchor = true;
        publish_camera_init_ourselves = true;
      }
    }
    if (!have_anchor) return;

    geometry_msgs::msg::TransformStamped camera_init_to_body_msg;
    try {
      // TimePointZero: whichever camera_init->body sample is freshest, same
      // as fastlio_pcd_localizer_node.cpp's onImu().
      camera_init_to_body_msg =
          tf_buffer_.lookupTransform(odom_frame_, body_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException&) {
      return;
    }
    const double sample_sec =
        rclcpp::Time(camera_init_to_body_msg.header.stamp).seconds();
    // Only publish once per new FAST-LIO sample, not once per IMU tick:
    // FAST-LIO's own stamps jitter (E1R clock), so re-asking "latest" on
    // every IMU tick without this gate bounces between samples and turns
    // into spurious yaw jitter on the published edge (the exact bug fixed in
    // fastlio_pcd_localizer_node.cpp on 2026-08-05/08-12).
    if (sample_sec <= last_published_sample_sec_) return;
    last_published_sample_sec_ = sample_sec;

    const Pose camera_init_to_body =
        tf2::transformToEigen(camera_init_to_body_msg.transform);
    const Pose map_to_body = predictMapToBody(anchor, camera_init_to_body);
    const auto& stamp = camera_init_to_body_msg.header.stamp;

    geometry_msgs::msg::TransformStamped base_footprint_tf =
        tf2::eigenToTransform(map_to_body);
    base_footprint_tf.header.stamp = stamp;
    base_footprint_tf.header.frame_id = map_frame_;
    base_footprint_tf.child_frame_id = base_footprint_frame_;
    tf_broadcaster_.sendTransform(base_footprint_tf);

    if (publish_camera_init_ourselves) {
      // Only during the handoff window (stage 2 above): once RTAB-Map is
      // observed publishing this edge itself, this branch stops running, so
      // there is never more than one authority for map->camera_init at once.
      geometry_msgs::msg::TransformStamped camera_init_tf =
          tf2::eigenToTransform(anchor);
      camera_init_tf.header.stamp = stamp;
      camera_init_tf.header.frame_id = map_frame_;
      camera_init_tf.child_frame_id = odom_frame_;
      tf_broadcaster_.sendTransform(camera_init_tf);
    }
  }

  std::string map_frame_, odom_frame_, body_frame_, base_footprint_frame_, imu_topic_;
  double tf_lookup_timeout_sec_{0.1};
  double identity_epsilon_{1e-6};
  double min_settle_sec_{1.5};
  double last_published_sample_sec_{0.0};
  double anchor_established_sec_{0.0};

  std::mutex anchor_mutex_;
  std::optional<Pose> anchor_;
  bool using_rtabmap_tf_{false};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initialpose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioPcdHandoffBridge>());
  rclcpp::shutdown();
  return 0;
}
