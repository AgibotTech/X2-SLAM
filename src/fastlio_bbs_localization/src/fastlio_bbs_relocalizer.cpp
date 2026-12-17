#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <gpu_bbs3d/bbs3d.cuh>
#include <pointcloud_iof/pcd_loader.hpp>
#include <pointcloud_iof/pcl_eigen_converter.hpp>

namespace fs = std::filesystem;

class FastlioBbsRelocalizer : public rclcpp::Node {
 public:
  FastlioBbsRelocalizer() : Node("fastlio_bbs_relocalizer") {
    target_path_ = declare_parameter<std::string>("target_clouds_path", "");
    const std::string target_pcd_path =
        declare_parameter<std::string>("target_pcd_path", "");
    database_path_ = declare_parameter<std::string>("database_path", "");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/cloud_registered_body_zup");
    gated_scan_topic_ =
        declare_parameter<std::string>("gated_scan_topic", "/rtabmap_scan_cloud_gated");
    initialpose_topic_ = declare_parameter<std::string>("initialpose_topic", "/rtabmap/initialpose");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    min_level_res_ = declare_parameter<double>("min_level_res", 0.5);
    max_level_ = declare_parameter<int>("max_level", 6);
    target_leaf_size_ = declare_parameter<double>("target_leaf_size", 0.1);
    source_leaf_size_ = declare_parameter<double>("source_leaf_size", 0.2);
    min_range_ = declare_parameter<double>("min_scan_range", 0.5);
    max_range_ = declare_parameter<double>("max_scan_range", 20.0);
    score_threshold_ = declare_parameter<double>("score_threshold_percentage", 0.55);
    timeout_msec_ = declare_parameter<int>("timeout_msec", 1000);
    min_yaw_ = declare_parameter<double>("min_yaw", -M_PI);
    max_yaw_ = declare_parameter<double>("max_yaw", M_PI);
    auto_localize_ = declare_parameter<bool>("auto_localize", false);
    publish_initialpose_ = declare_parameter<bool>("publish_initialpose", true);
    release_scan_gate_ = declare_parameter<bool>("release_scan_gate", true);
    output_global_pose_only_ = declare_parameter<bool>("output_global_pose_only", false);
    if (output_global_pose_only_) {
      publish_initialpose_ = false;
      release_scan_gate_ = false;
    }
    auto_localize_delay_msec_ = declare_parameter<int>("auto_localize_delay_msec", 2000);
    scan_release_delay_msec_ = declare_parameter<int>("scan_release_delay_msec", 500);

    if (target_path_.empty() && !target_pcd_path.empty()) {
      target_path_ = fs::path(target_pcd_path).parent_path().string();
      RCLCPP_INFO(get_logger(), "3D-BBS target derived from explicit PCD: %s",
                  target_path_.c_str());
    } else if (target_path_.empty()) {
      target_path_ = target_path_from_database(database_path_);
      RCLCPP_INFO(get_logger(), "3D-BBS target derived from database: %s", target_path_.c_str());
    }
    initialize_bbs();

    if (publish_initialpose_) {
      initialpose_pub_ =
          create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(initialpose_topic_, 10);
    }
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/global_pose", 10);
    score_pub_ = create_publisher<std_msgs::msg::Int32>("~/score", 10);
    score_ratio_pub_ = create_publisher<std_msgs::msg::Float32>("~/score_percentage", 10);
    elapsed_pub_ = create_publisher<std_msgs::msg::Float32>("~/elapsed_msec", 10);
    if (release_scan_gate_) {
      gated_scan_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          gated_scan_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    }

    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        scan_topic_, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          {
            std::lock_guard<std::mutex> lock(scan_mutex_);
            latest_scan_ = msg;
            if (!scan_seen_) {
              scan_seen_ = true;
              auto_ready_time_ = std::chrono::steady_clock::now() +
                                 std::chrono::milliseconds(
                                     std::max(0, auto_localize_delay_msec_));
            }
          }
          if (release_scan_gate_ && scan_released_ &&
              std::chrono::steady_clock::now() >= scan_release_time_) {
            gated_scan_pub_->publish(*msg);
          }
        });
    localize_service_ = create_service<std_srvs::srv::Trigger>(
        "~/localize", std::bind(&FastlioBbsRelocalizer::localize, this,
                                 std::placeholders::_1, std::placeholders::_2));

    if (auto_localize_) {
      auto_timer_ = create_wall_timer(std::chrono::milliseconds(200),
                                      std::bind(&FastlioBbsRelocalizer::auto_localize_once, this));
      RCLCPP_INFO(get_logger(),
                  "3D-BBS ready; waiting for one stationary scan, then localization runs once automatically");
    } else {
      RCLCPP_INFO(get_logger(), "3D-BBS ready; cache a stationary scan, then call ~/localize");
    }
  }

 private:
  static fs::path expand_user_path(const std::string& value) {
    if (value == "~" || value.rfind("~/", 0) == 0) {
      const char* home = std::getenv("HOME");
      if (home == nullptr || *home == '\0') {
        throw std::runtime_error("HOME is not set; cannot expand database path");
      }
      return value == "~" ? fs::path(home) : fs::path(home) / value.substr(2);
    }
    return fs::path(value);
  }

  static std::string target_path_from_database(const std::string& database_value) {
    if (database_value.empty()) {
      throw std::runtime_error("target_clouds_path or database_path is required");
    }
    const fs::path database = expand_user_path(database_value);
    if (database.extension() != ".db") {
      throw std::runtime_error("database_path must end in .db: " + database.string());
    }
    return (database.parent_path().parent_path() / "pcd" / database.stem())
        .lexically_normal()
        .string();
  }

  void initialize_bbs() {
    pcl::PointCloud<pcl::PointXYZ>::Ptr target(new pcl::PointCloud<pcl::PointXYZ>());
    if (!pciof::load_tar_clouds(target_path_, static_cast<float>(target_leaf_size_), target)) {
      throw std::runtime_error("failed to load target cloud(s): " + target_path_);
    }
    std::vector<Eigen::Vector3f> target_points;
    pciof::pcl_to_eigen(target, target_points);
    if (target_points.empty()) throw std::runtime_error("target cloud is empty");
    if (!bbs_.set_voxelmaps_coords(target_path_)) {
      bbs_.set_tar_points(target_points, static_cast<float>(min_level_res_), max_level_);
      bbs_.set_trans_search_range(target_points);
    }
    bbs_.set_angular_search_range(Eigen::Vector3f(0, 0, static_cast<float>(min_yaw_)),
                                  Eigen::Vector3f(0, 0, static_cast<float>(max_yaw_)));
    bbs_.set_score_threshold_percentage(static_cast<float>(score_threshold_));
    if (timeout_msec_ > 0) {
      bbs_.enable_timeout();
      bbs_.set_timeout_duration_in_msec(timeout_msec_);
    } else {
      bbs_.disable_timeout();
    }
  }

  bool prepare_source(const sensor_msgs::msg::PointCloud2::SharedPtr& scan,
                      std::vector<Eigen::Vector3f>& points, std::string& error) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr input(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*scan, *input);
    pcl::PointCloud<pcl::PointXYZ> filtered;
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(static_cast<float>(source_leaf_size_), static_cast<float>(source_leaf_size_),
                      static_cast<float>(source_leaf_size_));
    voxel.filter(filtered);
    for (const auto& point : filtered.points) {
      const double range = std::hypot(point.x, point.y, point.z);
      if (range >= min_range_ && (max_range_ <= 0.0 || range <= max_range_)) {
        points.emplace_back(point.x, point.y, point.z);
      }
    }
    if (points.empty()) {
      error = "source scan has no retained points";
      return false;
    }
    return true;
  }

  static double yaw_from_matrix(const Eigen::Matrix4f& matrix) {
    return std::atan2(static_cast<double>(matrix(1, 0)), static_cast<double>(matrix(0, 0)));
  }

  static std::string format_result(double x, double y, double yaw, int score, float ratio,
                                   float elapsed_msec) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(3)
           << "3D-BBS pose[x=" << x << " m, y=" << y << " m, yaw="
           << yaw * 180.0 / M_PI << " deg], score=" << score << std::setprecision(2)
           << ", hit_rate=" << ratio * 100.0F << "%, elapsed=" << elapsed_msec << " ms";
    return stream.str();
  }

  void publish_metrics(int score_value, float ratio_value, float elapsed_value) {
    std_msgs::msg::Int32 score;
    score.data = score_value;
    score_pub_->publish(score);
    std_msgs::msg::Float32 ratio;
    ratio.data = ratio_value;
    score_ratio_pub_->publish(ratio);
    std_msgs::msg::Float32 elapsed;
    elapsed.data = elapsed_value;
    elapsed_pub_->publish(elapsed);
  }

  bool run_localization(std::string& message) {
    sensor_msgs::msg::PointCloud2::SharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = latest_scan_;
    }
    if (!scan) {
      message = "no body_zup scan received";
      return false;
    }

    std::vector<Eigen::Vector3f> source;
    if (!prepare_source(scan, source, message)) return false;

    bbs_.set_src_points(source);
    bbs_.localize();
    const int score = bbs_.get_best_score();
    const float ratio = bbs_.get_best_score_percentage();
    const float elapsed_msec = static_cast<float>(bbs_.get_elapsed_time());
    publish_metrics(score, ratio, elapsed_msec);

    if (!bbs_.has_localized()) {
      const std::string reason =
          bbs_.has_timed_out() ? "search timed out" : "score below threshold";
      std::ostringstream failure;
      failure << std::fixed << std::setprecision(2)
              << "3D-BBS localization rejected: " << reason << ", score=" << score
              << ", hit_rate=" << ratio * 100.0F << "% (required >= "
              << score_threshold_ * 100.0 << "%), elapsed=" << elapsed_msec
              << " ms; initialpose NOT published, scan gate remains CLOSED";
      message = failure.str();
      RCLCPP_ERROR(get_logger(), "%s", message.c_str());
      return false;
    }

    const Eigen::Matrix4f matrix = bbs_.get_global_pose();
    const double x = matrix(0, 3);
    const double y = matrix(1, 3);
    const double yaw = yaw_from_matrix(matrix);
    message = format_result(x, y, yaw, score, ratio, elapsed_msec);
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
    publish_planar_pose(scan->header.stamp, x, y, yaw);
    if (release_scan_gate_) {
      scan_release_time_ = std::chrono::steady_clock::now() +
                           std::chrono::milliseconds(std::max(0, scan_release_delay_msec_));
      scan_released_ = true;
    }
    if (output_global_pose_only_) {
      message += "; global pose only, PCD ICP must verify it";
    } else if (publish_initialpose_) {
      message += "; published planar initialpose, RTAB-Map ICP must verify it";
    }
    return true;
  }

  void auto_localize_once() {
    if (auto_attempted_) return;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      if (!latest_scan_ || std::chrono::steady_clock::now() < auto_ready_time_) return;
    }
    auto_attempted_ = true;
    auto_timer_->cancel();
    std::string result;
    if (!run_localization(result)) {
      RCLCPP_ERROR(get_logger(), "automatic 3D-BBS localization failed: %s", result.c_str());
    }
  }

  void localize(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    response->success = run_localization(response->message);
  }

  void publish_planar_pose(const builtin_interfaces::msg::Time& stamp, double x, double y,
                           double yaw) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = std::sin(yaw / 2.0);
    pose.pose.orientation.w = std::cos(yaw / 2.0);
    pose_pub_->publish(pose);

    if (publish_initialpose_) {
      geometry_msgs::msg::PoseWithCovarianceStamped initialpose;
      initialpose.header = pose.header;
      initialpose.pose.pose = pose.pose;
      initialpose.pose.covariance[0] = initialpose.pose.covariance[7] = 0.25;
      initialpose.pose.covariance[14] = 0.01;
      initialpose.pose.covariance[21] = initialpose.pose.covariance[28] = 0.01;
      initialpose.pose.covariance[35] = 0.25;
      initialpose_pub_->publish(initialpose);
    }
  }

  std::string target_path_, database_path_, scan_topic_, gated_scan_topic_, initialpose_topic_,
      map_frame_;
  double min_level_res_, target_leaf_size_, source_leaf_size_, min_range_, max_range_,
      score_threshold_, min_yaw_, max_yaw_;
  int max_level_, timeout_msec_, auto_localize_delay_msec_, scan_release_delay_msec_;
  bool auto_localize_{false}, publish_initialpose_{true}, release_scan_gate_{true},
      output_global_pose_only_{false}, auto_attempted_{false}, scan_seen_{false},
      scan_released_{false};
  std::chrono::steady_clock::time_point auto_ready_time_, scan_release_time_;
  gpu::BBS3D bbs_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr latest_scan_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr localize_service_;
  rclcpp::TimerBase::SharedPtr auto_timer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gated_scan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr score_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr score_ratio_pub_, elapsed_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioBbsRelocalizer>());
  rclcpp::shutdown();
  return 0;
}
