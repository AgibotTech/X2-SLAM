#include "fastlio_pcd_localization/pcl_backends.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace fastlio_pcd_localization {
namespace {

namespace fs = std::filesystem;
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

struct CellKey {
  std::int32_t x{0};
  std::int32_t y{0};
  bool operator==(const CellKey& other) const { return x == other.x && y == other.y; }
};

struct CellHash {
  std::size_t operator()(const CellKey& key) const {
    const auto x = static_cast<std::uint32_t>(key.x);
    const auto y = static_cast<std::uint32_t>(key.y);
    return (static_cast<std::size_t>(x) << 32U) ^ static_cast<std::size_t>(y);
  }
};

CellKey cellFor(double x, double y, double size) {
  return {static_cast<std::int32_t>(std::floor(x / size)),
          static_cast<std::int32_t>(std::floor(y / size))};
}

std::string trim(std::string value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = value.find_last_not_of(" \t\r\n");
  value = value.substr(first, last - first + 1);
  if (value.size() >= 2 && ((value.front() == '"' && value.back() == '"') ||
                            (value.front() == '\'' && value.back() == '\''))) {
    value = value.substr(1, value.size() - 2);
  }
  return value;
}

std::unordered_map<std::string, std::string> readManifest(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("manifest is missing or unreadable: " + path);
  std::unordered_map<std::string, std::string> values;
  std::string line;
  while (std::getline(input, line)) {
    const auto comment = line.find('#');
    if (comment != std::string::npos) line.erase(comment);
    const auto separator = line.find(':');
    if (separator == std::string::npos) continue;
    const std::string key = trim(line.substr(0, separator));
    if (!key.empty()) values[key] = trim(line.substr(separator + 1));
  }
  return values;
}

std::string canonicalPath(const std::string& path) {
  return fs::weakly_canonical(fs::path(path)).string();
}

Eigen::Vector3d parseVector(const std::string& value) {
  std::string normalized = value;
  std::replace(normalized.begin(), normalized.end(), ',', ' ');
  std::istringstream stream(normalized);
  Eigen::Vector3d vector;
  if (!(stream >> vector.x() >> vector.y() >> vector.z())) {
    throw std::runtime_error("expected three numeric values, got: " + value);
  }
  return vector;
}

bool containsVoxel(const std::string& value, double requested) {
  std::string normalized = value;
  std::replace(normalized.begin(), normalized.end(), ',', ' ');
  std::istringstream stream(normalized);
  double candidate = 0.0;
  while (stream >> candidate) {
    if (std::abs(candidate - requested) < 1e-6) return true;
  }
  return false;
}

Cloud::Ptr voxelize(const Cloud::ConstPtr& input, double leaf_size) {
  Cloud::Ptr output(new Cloud);
  pcl::VoxelGrid<Point> filter;
  filter.setInputCloud(input);
  const float leaf = static_cast<float>(leaf_size);
  filter.setLeafSize(leaf, leaf, leaf);
  filter.filter(*output);
  return output;
}

std::string joinWarnings(const std::vector<std::string>& warnings) {
  std::ostringstream output;
  for (std::size_t index = 0; index < warnings.size(); ++index) {
    if (index != 0) output << "; ";
    output << warnings[index];
  }
  return output.str();
}

}  // namespace

class XyGridMapManager::Impl {
 public:
  explicit Impl(MapManagerConfig value) : config(std::move(value)) {
    if (config.fine_voxel_size <= 0.0 || config.coarse_voxel_size <= 0.0 ||
        config.grid_cell_size <= 0.0 || config.minimum_local_points == 0) {
      throw std::invalid_argument("map manager configuration values must be positive");
    }
  }

  MapLoadStatus load(const std::string& pcd_path, const std::string& manifest_path,
                     const std::string& database_path, bool allow_unverified) {
    MapLoadStatus status;
    try {
      (void)allow_unverified;  // Retained for launch/API compatibility.
      (void)database_path;  // RTAB-Map DB is not an input to PCD localization.
      if (config.map_frame != "map") {
        throw std::runtime_error("PCD localization requires map_frame=map");
      }
      if (!fs::is_regular_file(pcd_path)) {
        throw std::runtime_error("PCD path is not a regular file: " + pcd_path);
      }
      Cloud::Ptr loaded(new Cloud);
      if (pcl::io::loadPCDFile<Point>(pcd_path, *loaded) != 0 || loaded->empty()) {
        throw std::runtime_error("failed to load non-empty XYZ PCD: " + pcd_path);
      }
      Cloud::Ptr finite(new Cloud);
      finite->reserve(loaded->size());
      MapBounds next_bounds;
      next_bounds.min.setConstant(std::numeric_limits<double>::max());
      next_bounds.max.setConstant(std::numeric_limits<double>::lowest());
      for (const auto& point : *loaded) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
        finite->push_back(point);
        const Eigen::Vector3d value(point.x, point.y, point.z);
        next_bounds.min = next_bounds.min.cwiseMin(value);
        next_bounds.max = next_bounds.max.cwiseMax(value);
      }
      if (finite->empty()) throw std::runtime_error("PCD has no finite XYZ points");
      if (finite->size() < config.minimum_local_points) {
        throw std::runtime_error("PCD has fewer finite points than minimum_local_points");
      }
      const Eigen::Vector3d extent = next_bounds.max - next_bounds.min;
      if (!next_bounds.min.allFinite() || !next_bounds.max.allFinite() ||
          extent.x() <= 0.0 || extent.y() <= 0.0) {
        throw std::runtime_error("PCD bounds are not a reasonable non-empty XY map");
      }
      bool verified = false;
      std::vector<std::string> audit_warnings;
      if (!manifest_path.empty() && fs::is_regular_file(manifest_path)) {
        const auto manifest = readManifest(manifest_path);
        const auto value = [&](const std::string& key) -> std::string {
          const auto found = manifest.find(key);
          return found == manifest.end() ? std::string{} : found->second;
        };
        if (!value("map_frame").empty() && value("map_frame") != "map") {
          throw std::runtime_error("manifest conflicts with required map_frame=map");
        }
        if (value("map_frame").empty()) audit_warnings.emplace_back("manifest has no map_frame");
        if (!value("pcd_path").empty() &&
            canonicalPath(value("pcd_path")) != canonicalPath(pcd_path)) {
          audit_warnings.emplace_back("manifest PCD path differs from configured PCD");
        }
        if (!value("voxel_layers").empty() &&
            (!containsVoxel(value("voxel_layers"), config.fine_voxel_size) ||
             !containsVoxel(value("voxel_layers"), config.coarse_voxel_size))) {
          audit_warnings.emplace_back("manifest voxel layer audit differs from runtime index");
        }
        if (!value("point_count").empty()) {
          try {
            if (static_cast<std::size_t>(std::stoull(value("point_count"))) != finite->size()) {
              audit_warnings.emplace_back("manifest point count is stale");
            }
          } catch (const std::exception&) {
            audit_warnings.emplace_back("manifest point count is invalid");
          }
        }
        if (!value("bounds_min").empty() && !value("bounds_max").empty()) {
          try {
            const Eigen::Vector3d expected_min = parseVector(value("bounds_min"));
            const Eigen::Vector3d expected_max = parseVector(value("bounds_max"));
            if (!expected_min.isApprox(next_bounds.min, 0.002) ||
                !expected_max.isApprox(next_bounds.max, 0.002)) {
              audit_warnings.emplace_back("manifest map bounds are stale");
            }
          } catch (const std::exception&) {
            audit_warnings.emplace_back("manifest map bounds are invalid");
          }
        }

        verified = audit_warnings.empty();
      } else {
        audit_warnings.emplace_back("optional manifest is absent");
      }

      Cloud::Ptr next_fine = voxelize(finite, config.fine_voxel_size);
      Cloud::Ptr next_coarse = voxelize(finite, config.coarse_voxel_size);
      const Cloud::ConstPtr indexed =
          std::abs(config.query_voxel_size - config.fine_voxel_size) < 1e-6
              ? Cloud::ConstPtr(next_fine) : Cloud::ConstPtr(next_coarse);
      std::unordered_map<CellKey, std::vector<std::uint32_t>, CellHash> next_grid;
      for (std::uint32_t index = 0; index < indexed->size(); ++index) {
        const auto& point = indexed->points[index];
        next_grid[cellFor(point.x, point.y, config.grid_cell_size)].push_back(index);
      }

      std::unique_lock lock(mutex);
      fine = std::move(next_fine);
      coarse = std::move(next_coarse);
      query_cloud = indexed;
      grid = std::move(next_grid);
      bounds = next_bounds;
      raw_point_count = finite->size();
      version = "runtime:" + canonicalPath(pcd_path) + ":" +
                std::to_string(finite->size());
      is_verified = verified;
      status.loaded = true;
      status.verified = verified;
      status.version = version;
      status.detail =
          "PCD runtime geometry checks passed; DB/PCD hash is not a startup gate";
      if (verified) {
        status.detail += "; optional manifest audit matches";
      } else {
        status.detail += "; audit warnings: " + joinWarnings(audit_warnings);
      }
      return status;
    } catch (const std::exception& error) {
      status.detail = error.what();
      return status;
    }
  }

  LocalMapResult query(const Eigen::Vector3d& center, double radius,
                       double z_min, double z_max) const {
    LocalMapResult result;
    if (radius <= 0.0 || z_min > z_max) return result;
    std::shared_lock lock(mutex);
    if (!query_cloud) return result;
    result.center_inside_bounds =
        center.x() >= bounds.min.x() && center.x() <= bounds.max.x() &&
        center.y() >= bounds.min.y() && center.y() <= bounds.max.y();
    result.center_inside_coverage =
        grid.find(cellFor(center.x(), center.y(), config.grid_cell_size)) != grid.end();
    result.touches_map_edge = center.x() - radius < bounds.min.x() ||
                              center.x() + radius > bounds.max.x() ||
                              center.y() - radius < bounds.min.y() ||
                              center.y() + radius > bounds.max.y();
    result.map_version = version;
    Cloud::Ptr output(new Cloud);
    const double radius_squared = radius * radius;
    const CellKey minimum = cellFor(center.x() - radius, center.y() - radius,
                                    config.grid_cell_size);
    const CellKey maximum = cellFor(center.x() + radius, center.y() + radius,
                                    config.grid_cell_size);
    for (std::int32_t x = minimum.x; x <= maximum.x; ++x) {
      for (std::int32_t y = minimum.y; y <= maximum.y; ++y) {
        const auto cell = grid.find({x, y});
        if (cell == grid.end()) continue;
        for (const auto index : cell->second) {
          ++result.candidate_points;
          const auto& point = query_cloud->points[index];
          const double dx = point.x - center.x();
          const double dy = point.y - center.y();
          if (dx * dx + dy * dy <= radius_squared && point.z >= z_min && point.z <= z_max) {
            output->push_back(point);
          }
        }
      }
    }
    output->width = static_cast<std::uint32_t>(output->size());
    output->height = 1;
    output->is_dense = true;
    result.retained_points = output->size();
    result.enough_points = output->size() >= config.minimum_local_points;
    auto message = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(*output, *message);
    message->header.frame_id = config.map_frame;
    result.cloud = message;
    return result;
  }

  MapManagerConfig config;
  mutable std::shared_mutex mutex;
  Cloud::ConstPtr fine;
  Cloud::ConstPtr coarse;
  Cloud::ConstPtr query_cloud;
  std::unordered_map<CellKey, std::vector<std::uint32_t>, CellHash> grid;
  MapBounds bounds;
  std::size_t raw_point_count{0};
  std::string version;
  bool is_verified{false};
};

XyGridMapManager::XyGridMapManager(MapManagerConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}
XyGridMapManager::~XyGridMapManager() = default;
XyGridMapManager::XyGridMapManager(XyGridMapManager&&) noexcept = default;
XyGridMapManager& XyGridMapManager::operator=(XyGridMapManager&&) noexcept = default;

MapLoadStatus XyGridMapManager::load(const std::string& pcd_path,
                                     const std::string& manifest_path,
                                     const std::string& database_path,
                                     bool allow_unverified) {
  return impl_->load(pcd_path, manifest_path, database_path, allow_unverified);
}

LocalMapResult XyGridMapManager::getLocalMap(const Eigen::Vector3d& center_map,
                                             double xy_radius,
                                             double z_min_map,
                                             double z_max_map) const {
  return impl_->query(center_map, xy_radius, z_min_map, z_max_map);
}

MapBounds XyGridMapManager::getMapBounds() const {
  std::shared_lock lock(impl_->mutex);
  return impl_->bounds;
}

std::string XyGridMapManager::getVersionOrHash() const {
  std::shared_lock lock(impl_->mutex);
  return impl_->version;
}

std::size_t XyGridMapManager::pointCount() const {
  std::shared_lock lock(impl_->mutex);
  return impl_->raw_point_count;
}

}  // namespace fastlio_pcd_localization
