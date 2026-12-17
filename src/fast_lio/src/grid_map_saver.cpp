#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <limits>
#include <cmath>
#include <string>
#include <sys/stat.h>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {

constexpr int8_t kFreeThresh = 25;      // < 25 -> free
constexpr int8_t kOccupiedThresh = 65;  // >= 65 -> occupied
constexpr uint8_t kPgmFree = 254;
constexpr uint8_t kPgmOccupied = 0;
constexpr uint8_t kPgmUnknown = 205;

// ROS 2 launch parameters are passed through verbatim -- unlike
// `VAR=value` shell assignments, `key:=~/foo` on the ros2 launch command
// line is never tilde-expanded by the shell. Expand it ourselves so a
// leading "~/" resolves the same way rtabmap's own database_path handling
// does, instead of silently trying to write into a literal "~" directory.
std::string expand_leading_tilde(const std::string & path) {
  if (path.empty() || path[0] != '~') {
    return path;
  }
  if (path.size() > 1 && path[1] != '/') {
    // "~user/..." is not handled; leave as-is rather than guess.
    return path;
  }
  const char * home = std::getenv("HOME");
  if (home == nullptr || home[0] == '\0') {
    return path;
  }
  return std::string(home) + path.substr(1);
}

}  // namespace

// Subscribes to the live 2D occupancy grid and, on shutdown (mapping ends),
// saves the last received frame as a map_server pgm+yaml. Pure passthrough:
// no per-cell filtering/locking, just a snapshot of whatever RTAB-Map last
// published.
class GridMapSaver : public rclcpp::Node {
 public:
  GridMapSaver() : Node("grid_map_saver") {
    output_path_ = expand_leading_tilde(declare_parameter<std::string>("output_path", ""));
    database_path_ = expand_leading_tilde(declare_parameter<std::string>("database_path", ""));

    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "grid_map", rclcpp::QoS(1).reliable().durability_volatile(),
        std::bind(&GridMapSaver::on_grid_map, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "grid_map_saver starting: will save last frame on shutdown");
  }

  // Flush the last received frame to disk. Called from main() on shutdown
  // rather than a destructor, since rclcpp::Node members (e.g. the logger)
  // are unsafe to use once destruction has started.
  void save_on_shutdown() {
    if (!have_last_frame_) {
      RCLCPP_INFO(get_logger(), "grid_map_saver: no frame received, skipping save");
      return;
    }
    const std::string prefix = resolve_output_prefix();
    if (prefix.empty()) {
      RCLCPP_WARN(
          get_logger(),
          "grid_map_saver: could not resolve an output path (no output_path or "
          "database_path parameter set); skipping save");
      return;
    }
    const bool pgm_ok = write_pgm(prefix, last_width_, last_height_, last_data_);
    const bool yaml_ok = write_yaml(prefix, last_resolution_, last_origin_x_, last_origin_y_);
    if (!pgm_ok || !yaml_ok) {
      RCLCPP_ERROR(
          get_logger(), "grid_map_saver: failed to write %s.pgm/.yaml (check that the "
          "parent directory exists and is writable)", prefix.c_str());
      return;
    }
    RCLCPP_INFO(
        get_logger(), "grid_map_saver: saved map to %s.pgm / %s.yaml",
        prefix.c_str(), prefix.c_str());
  }

 private:
  void on_grid_map(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    const uint64_t cells = uint64_t(msg->info.width) * msg->info.height;
    if (!msg->info.width || !msg->info.height ||
        msg->info.width > INT32_MAX || msg->info.height > INT32_MAX ||
        cells != msg->data.size() ||
        !std::isfinite(msg->info.resolution) || msg->info.resolution <= 0) {
      RCLCPP_WARN(get_logger(), "Rejecting invalid occupancy grid dimensions/data/resolution");
      return;
    }
    last_data_.assign(msg->data.begin(), msg->data.end());
    last_width_ = static_cast<int32_t>(msg->info.width);
    last_height_ = static_cast<int32_t>(msg->info.height);
    last_resolution_ = msg->info.resolution;
    last_origin_x_ = msg->info.origin.position.x;
    last_origin_y_ = msg->info.origin.position.y;
    have_last_frame_ = true;
  }

  std::string resolve_output_prefix() const {
    if (!output_path_.empty()) {
      return output_path_;
    }
    if (database_path_.empty()) {
      return "";
    }
    const size_t slash = database_path_.find_last_of('/');
    const std::string dir = slash == std::string::npos ? "." : database_path_.substr(0, slash);
    std::string base = slash == std::string::npos ? database_path_ : database_path_.substr(slash + 1);
    const size_t dot = base.find_last_of('.');
    if (dot != std::string::npos && base.substr(dot) == ".db") {
      base = base.substr(0, dot);
    }
    const std::string out_dir = dir + "/map2d";
    mkdir(out_dir.c_str(), 0775);
    return out_dir + "/" + base;
  }

  static bool write_pgm(
      const std::string & prefix, int32_t width, int32_t height,
      const std::vector<int8_t> & data) {
    if (width <= 0 || height <= 0 ||
        static_cast<size_t>(width) > std::numeric_limits<size_t>::max() / static_cast<size_t>(height) ||
        static_cast<size_t>(width) * static_cast<size_t>(height) != data.size()) return false;
    std::vector<uint8_t> img(data.size());
    for (int32_t row = 0; row < height; ++row) {
      for (int32_t col = 0; col < width; ++col) {
        const size_t src_idx =
            static_cast<size_t>(row) * static_cast<size_t>(width) + static_cast<size_t>(col);
        const int8_t val = data[src_idx];
        uint8_t pixel = kPgmUnknown;
        if (val >= 0 && val < kFreeThresh) {
          pixel = kPgmFree;
        } else if (val >= kOccupiedThresh) {
          pixel = kPgmOccupied;
        }
        // map_server convention: row 0 = top = max y; OccupancyGrid row 0 = min y.
        const int32_t flipped_row = height - 1 - row;
        const size_t dst_idx =
            static_cast<size_t>(flipped_row) * static_cast<size_t>(width) +
            static_cast<size_t>(col);
        img[dst_idx] = pixel;
      }
    }
    const std::string final_path = prefix + ".pgm";
    const std::string tmp_path = final_path + ".tmp";
    {
      std::ofstream f(tmp_path, std::ios::binary);
      if (!f) {
        return false;
      }
      f << "P5\n" << width << " " << height << "\n255\n";
      f.write(reinterpret_cast<const char *>(img.data()), static_cast<std::streamsize>(img.size()));
      if (!f) {
        return false;
      }
    }
    if (std::rename(tmp_path.c_str(), final_path.c_str()) != 0) {
      return false;
    }
    return true;
  }

  static bool write_yaml(
      const std::string & prefix, float resolution, double origin_x, double origin_y) {
    const std::string final_path = prefix + ".yaml";
    const std::string tmp_path = final_path + ".tmp";
    const size_t slash = prefix.find_last_of('/');
    const std::string name = slash == std::string::npos ? prefix : prefix.substr(slash + 1);
    {
      std::ofstream f(tmp_path);
      if (!f) {
        return false;
      }
      f << "image: " << name << ".pgm\n";
      f << "resolution: " << resolution << "\n";
      f << "origin: [" << origin_x << ", " << origin_y << ", 0.0]\n";
      f << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n";
      if (!f) {
        return false;
      }
    }
    if (std::rename(tmp_path.c_str(), final_path.c_str()) != 0) {
      return false;
    }
    return true;
  }

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;

  std::string output_path_;
  std::string database_path_;

  bool have_last_frame_{false};
  std::vector<int8_t> last_data_;
  int32_t last_width_{0};
  int32_t last_height_{0};
  float last_resolution_{0.0f};
  double last_origin_x_{0.0};
  double last_origin_y_{0.0};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GridMapSaver>();
  rclcpp::spin(node);
  node->save_on_shutdown();
  rclcpp::shutdown();
  return 0;
}
