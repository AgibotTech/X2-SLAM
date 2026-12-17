#define main grid_map_saver_main
#include "grid_map_saver.cpp"
#undef main
#include <cassert>
#include <chrono>
#include <thread>

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string prefix = argv[1];
  const char * ros_argv[] = {argv[0], "--ros-args", "-p", nullptr};
  const std::string param = "output_path:=" + prefix;
  ros_argv[3] = param.c_str();
  rclcpp::init(4, ros_argv);
  auto node = std::make_shared<GridMapSaver>();
  auto publisher = node->create_publisher<nav_msgs::msg::OccupancyGrid>("grid_map", 1);
  auto send = [&](nav_msgs::msg::OccupancyGrid msg) {
    for (int i = 0; i < 20; ++i) {
      publisher->publish(msg);
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  };
  auto file = std::string(argv[1]) + ".pgm";
  nav_msgs::msg::OccupancyGrid msg;
  msg.info.width = 2; msg.info.height = 2; msg.info.resolution = 0.05;
  msg.data = {0,100,-1,50};
  send(msg);
  node->save_on_shutdown();
  auto read = [&]() { std::ifstream f(file, std::ios::binary); return std::string(std::istreambuf_iterator<char>(f), {}); };
  const auto valid = read();
  assert(valid.size() == 15);
  msg.data = {100}; send(msg); node->save_on_shutdown(); assert(read() == valid);
  msg.info.width = UINT32_MAX; msg.info.height = UINT32_MAX;
  send(msg); node->save_on_shutdown(); assert(read() == valid);
  msg.info.width = 0; send(msg); node->save_on_shutdown(); assert(read() == valid);
  publisher.reset(); node.reset(); rclcpp::shutdown();
  std::cout << "PASS: ROS OccupancyGrid delivery, malformed-frame rejection and saved map preservation\n";
}
