#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "fastlio_pcd_localization/pcl_backends.hpp"

int main(int argc, char** argv) {
  if (argc != 9) {
    std::cerr << "usage: pcd_backend_smoke SOURCE.pcd MAP.pcd MANIFEST DB X Y Z YAW_DEG\n";
    return 2;
  }
  fastlio_pcd_localization::XyGridMapManager map;
  const auto loaded = map.load(argv[2], argv[3], argv[4], false);
  if (!loaded.loaded) {
    std::cerr << "map rejected: " << loaded.detail << '\n';
    return 3;
  }
  pcl::PointCloud<pcl::PointXYZ> source;
  if (pcl::io::loadPCDFile(argv[1], source) != 0 || source.empty()) {
    std::cerr << "source PCD is empty or unreadable\n";
    return 4;
  }
  sensor_msgs::msg::PointCloud2 source_message;
  pcl::toROSMsg(source, source_message);
  source_message.header.frame_id = "body_zup";
  fastlio_pcd_localization::Pose initial = fastlio_pcd_localization::Pose::Identity();
  initial.translation() = Eigen::Vector3d(
      std::atof(argv[5]), std::atof(argv[6]), std::atof(argv[7]));
  initial.linear() = Eigen::AngleAxisd(
      std::atof(argv[8]) * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto local = map.getLocalMap(initial.translation(), 10.0, -3.0, 3.2);
  if (!local.center_inside_coverage || !local.enough_points || !local.cloud) {
    std::cerr << "local map rejected: coverage=" << local.center_inside_coverage
              << " points=" << local.retained_points << '\n';
    return 5;
  }
  fastlio_pcd_localization::PclRegistrationBackend backend;
  const auto result = backend.align(source_message, *local.cloud, initial);
  std::cout << std::fixed << std::setprecision(6)
            << "converged=" << result.converged
            << " fitness=" << result.fitness
            << " inlier_ratio=" << result.inlier_ratio
            << " degeneracy_score=" << result.degeneracy_score
            << " correction_xy=" << result.correction_xy_m
            << " correction_yaw_deg=" << result.correction_yaw_rad * 180.0 / M_PI
            << " elapsed_ms=" << result.elapsed_ms << '\n'
            << result.pose_map_body.matrix() << '\n';
  return result.converged ? 0 : 6;
}
