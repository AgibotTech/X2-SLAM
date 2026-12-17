#include "preprocess.h"
#include <cassert>
#include <iostream>

template<class Point, class SetLayer>
size_t run(int type, int scans, const std::vector<int> & layers, SetLayer set_layer) {
  Preprocess preprocess;
  preprocess.set(false, type, 0.01, 1);
  preprocess.N_SCANS = scans;
  preprocess.SCAN_RATE = 10;
  preprocess.time_unit = MS;
  pcl::PointCloud<Point> cloud;
  for (size_t i = 0; i < layers.size(); ++i) {
    Point p{};
    p.x = 2.0f; p.y = 0.1f * i; p.z = 0.2f; p.intensity = 10;
    set_layer(p, layers[i]);
    cloud.push_back(p);
  }
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  sensor_msgs::msg::PointCloud2::ConstSharedPtr input = msg;
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  preprocess.process(input, output);
  return output->size();
}

int main() {
  auto mid = [](livox_ros::LivoxPointXyzitl & p, int layer) { p.line = layer; };
  auto velo = [](velodyne_ros::Point & p, int layer) { p.ring = layer; p.time = 0; };
  assert((run<livox_ros::LivoxPointXyzitl>(MID360, 6, {6,255,6,255}, mid) == 0));
  assert((run<velodyne_ros::Point>(VELO16, 16, {16,65535,16,65535}, velo) == 0));
  assert((run<livox_ros::LivoxPointXyzitl>(MID360, 6, {0,0,5,5}, mid) > 0));
  assert((run<velodyne_ros::Point>(VELO16, 16, {0,0,15,15}, velo) > 0));
  assert((run<livox_ros::LivoxPointXyzitl>(MID360, 6, {255,0,0,6,5,5}, mid) > 0));
  assert((run<velodyne_ros::Point>(VELO16, 16, {65535,0,0,16,15,15}, velo) > 0));
  std::cout << "PASS: real PointCloud2 deserialization and MID360/Velodyne handlers\n";
}
