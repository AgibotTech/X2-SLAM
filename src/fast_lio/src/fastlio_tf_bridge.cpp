#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/SVD>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

class FastlioTfBridge : public rclcpp::Node {
 public:
  FastlioTfBridge()
      : Node("fastlio_tf_bridge"),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        tf_broadcaster_(this) {
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
    world_frame_ = declare_parameter<std::string>("world_frame", "camera_init");
    body_frame_ = declare_parameter<std::string>("body_frame", "body");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "lidar_chest_front");
    timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.25);
    const auto translation = declare_parameter<std::vector<double>>(
        "lidar_to_body_translation", {0.004, -0.016, -0.011});
    const auto rotation = declare_parameter<std::vector<double>>(
        "lidar_to_body_rotation",
        {0.009, -1.000, 0.003, -0.008, 0.003, 1.000, -1.000, -0.009, -0.007});
    if (translation.size() != 3 || rotation.size() != 9) {
      throw std::runtime_error("LiDAR-to-body extrinsic must contain 3 translation and 9 rotation values");
    }
    t_body_lidar_ = Eigen::Vector3d(translation[0], translation[1], translation[2]);
    Eigen::Matrix3d raw_rotation;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        raw_rotation(row, col) = rotation[row * 3 + col];
      }
    }
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(
        raw_rotation, Eigen::ComputeFullU | Eigen::ComputeFullV);
    r_body_lidar_ = svd.matrixU() * svd.matrixV().transpose();
    if (r_body_lidar_.determinant() < 0.0) {
      Eigen::Matrix3d u = svd.matrixU();
      u.col(2) *= -1.0;
      r_body_lidar_ = u * svd.matrixV().transpose();
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(20),
        std::bind(&FastlioTfBridge::on_odometry, this, std::placeholders::_1));
    RCLCPP_INFO(
        get_logger(), "Publishing %s -> %s from %s with %s -> %s calibration",
        world_frame_.c_str(), base_frame_.c_str(), odom_topic_.c_str(),
        body_frame_.c_str(), lidar_frame_.c_str());
  }

 private:
  void on_odometry(const nav_msgs::msg::Odometry::SharedPtr odom) {
    if (odom->header.frame_id != world_frame_ || odom->child_frame_id != body_frame_) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Ignoring Odometry '%s' -> '%s'; expected '%s' -> '%s'",
          odom->header.frame_id.c_str(), odom->child_frame_id.c_str(),
          world_frame_.c_str(), body_frame_.c_str());
      return;
    }
    geometry_msgs::msg::TransformStamped base_to_lidar;
    try {
      base_to_lidar = tf_buffer_.lookupTransform(
          base_frame_, lidar_frame_, odom->header.stamp, tf2::durationFromSec(timeout_sec_));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "No %s -> %s at Odometry stamp: %s",
          base_frame_.c_str(), lidar_frame_.c_str(), ex.what());
      return;
    }
    const auto & pose = odom->pose.pose;
    Eigen::Quaterniond q_world_body(
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const auto & q_msg = base_to_lidar.transform.rotation;
    Eigen::Quaterniond q_base_lidar(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
    if (q_world_body.norm() < 1e-9 || q_base_lidar.norm() < 1e-9) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring zero-norm orientation");
      return;
    }
    q_world_body.normalize();
    q_base_lidar.normalize();
    const Eigen::Matrix3d r_world_body = q_world_body.toRotationMatrix();
    const Eigen::Matrix3d r_base_lidar = q_base_lidar.toRotationMatrix();
    const Eigen::Matrix3d r_world_base =
        r_world_body * r_body_lidar_ * r_base_lidar.transpose();
    const Eigen::Vector3d t_world_body(pose.position.x, pose.position.y, pose.position.z);
    const auto & t_msg = base_to_lidar.transform.translation;
    const Eigen::Vector3d t_base_lidar(t_msg.x, t_msg.y, t_msg.z);
    const Eigen::Vector3d t_world_base =
        t_world_body + r_world_body * t_body_lidar_ - r_world_base * t_base_lidar;
    geometry_msgs::msg::TransformStamped bridge;
    bridge.header.stamp = odom->header.stamp;
    bridge.header.frame_id = world_frame_;
    bridge.child_frame_id = base_frame_;
    bridge.transform.translation.x = t_world_base.x();
    bridge.transform.translation.y = t_world_base.y();
    bridge.transform.translation.z = t_world_base.z();
    const Eigen::Quaterniond q_world_base(r_world_base);
    bridge.transform.rotation.x = q_world_base.x();
    bridge.transform.rotation.y = q_world_base.y();
    bridge.transform.rotation.z = q_world_base.z();
    bridge.transform.rotation.w = q_world_base.w();
    tf_broadcaster_.sendTransform(bridge);
  }

  std::string odom_topic_, world_frame_, body_frame_, base_frame_, lidar_frame_;
  double timeout_sec_{0.05};
  Eigen::Vector3d t_body_lidar_;
  Eigen::Matrix3d r_body_lidar_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioTfBridge>());
  rclcpp::shutdown();
  return 0;
}
