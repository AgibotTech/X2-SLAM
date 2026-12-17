#pragma once

#include <iostream>
#include <fstream>
#include <Eigen/Core>
#include <vector>
#include <sstream>
#include <array>
#include <limits>
#include <type_traits>
#include <stdexcept>

namespace pciof {
template <typename T>
using Vector3 = Eigen::Matrix<T, 3, 1>;

template <typename T>
std::vector<Vector3<T>> read_pcd(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    std::cout << "Failed to open file: " << path << std::endl;
    return {};
  }

  // Only uncompressed binary PCD is supported. Bound metadata and allocation
  // before reserving, and cross-check the declared records against the file.
  constexpr size_t max_points = 10000000;
  constexpr size_t max_bytes = 512 * 1024 * 1024;
  try {
    std::vector<std::string> fields, types;
    std::vector<size_t> sizes, counts;
    size_t points = 0, width = 0, height = 0, header_bytes = 0;
    bool have_points = false, have_width = false, have_height = false, binary = false;
    auto number = [](const std::string & token) -> size_t {
      if (token.empty() || token.find_first_not_of("0123456789") != std::string::npos)
        throw std::runtime_error("invalid unsigned PCD number");
      size_t end = 0;
      auto value = std::stoull(token, &end);
      if (end != token.size() || value > std::numeric_limits<size_t>::max())
        throw std::runtime_error("PCD number overflow");
      return static_cast<size_t>(value);
    };
    std::string line;
    // Read a bounded line without letting getline allocate an unbounded header.
    while (file && header_bytes < 65536) {
      line.clear();
      char ch;
      while (file.get(ch)) {
        if (++header_bytes > 65536) return {};
        if (ch == '\n') break;
        line += ch;
      }
      std::istringstream row(line);
      std::string key, token;
      if (!(row >> key) || key[0] == '#') continue;
      std::vector<std::string> values;
      while (row >> token) values.push_back(token);
      if (key == "DATA") {
        if (values.size() != 1 || values[0] != "binary") return {};
        binary = true;
        break;
      }
      if (key == "FIELDS" || key == "TYPE") {
        auto & out = key == "FIELDS" ? fields : types;
        if (!out.empty()) return {};
        out = values;
      } else if (key == "SIZE" || key == "COUNT") {
        auto & out = key == "SIZE" ? sizes : counts;
        if (!out.empty()) return {};
        for (const auto & v : values) out.push_back(number(v));
      } else if (key == "POINTS" || key == "WIDTH" || key == "HEIGHT") {
        if (values.size() != 1) return {};
        bool & seen = key == "POINTS" ? have_points : (key == "WIDTH" ? have_width : have_height);
        if (seen) return {};
        seen = true;
        (key == "POINTS" ? points : (key == "WIDTH" ? width : height)) = number(values[0]);
      }
    }
    if (!binary || !have_points || !have_width || !have_height ||
        !points || points > max_points || !width || !height ||
        width > max_points / height || width * height != points || fields.empty() ||
        fields.size() != sizes.size() || fields.size() != types.size()) return {};
    if (counts.empty()) counts.assign(fields.size(), 1); // PCD default
    if (counts.size() != fields.size()) return {};
    std::array<size_t, 3> offsets{};
    std::array<bool, 3> found{{false, false, false}};
    size_t stride = 0;
    const std::string expected_type = std::is_floating_point<T>::value ? "F" :
        (std::is_signed<T>::value ? "I" : "U");
    for (size_t i = 0; i < fields.size(); ++i) {
      if (!sizes[i] || !counts[i] || sizes[i] > max_bytes / counts[i] ||
          (types[i] != "F" && types[i] != "I" && types[i] != "U")) return {};
      const size_t bytes = sizes[i] * counts[i];
      if (stride > max_bytes - bytes) return {};
      for (size_t axis = 0; axis < 3; ++axis) {
        if (fields[i] == std::string(1, "xyz"[axis])) {
          if (found[axis] || counts[i] != 1 || sizes[i] != sizeof(T) ||
              types[i] != expected_type) return {};
          offsets[axis] = stride;
          found[axis] = true;
        }
      }
      stride += bytes;
    }
    if (!found[0] || !found[1] || !found[2] || !stride ||
        points > max_bytes / stride || points > max_bytes / sizeof(Vector3<T>)) return {};
    const auto start = file.tellg();
    if (start < 0) return {};
    file.seekg(0, std::ios::end);
    const auto end = file.tellg();
    if (end < start || static_cast<uint64_t>(end - start) != points * stride) return {};
    std::vector<Vector3<T>> cloud;
    cloud.reserve(points);
    for (size_t i = 0; i < points; ++i) {
      Vector3<T> point;
      for (size_t axis = 0; axis < 3; ++axis) {
        file.seekg(start + static_cast<std::streamoff>(i * stride + offsets[axis]));
        T value;
        if (!file.read(reinterpret_cast<char *>(&value), sizeof(T))) return {};
        point[axis] = value;
      }
      if (!point.allFinite()) return {};
      cloud.push_back(point);
    }
    return cloud;
  } catch (const std::exception & e) {
    std::cerr << "Invalid PCD " << path << ": " << e.what() << '\n';
    return {};
  }
}

template <typename T>
bool save_pcd(const std::string& path, const std::vector<Vector3<T>>& point_cloud) {
  std::ofstream file(path, std::ios::binary);
  if (!file.is_open()) {
    std::cout << "Failed to create file: " << path << std::endl;
    return false;
  }

  // Write PCD header
  file << "# .PCD v.7 - Point Cloud Data file format\n";
  file << "VERSION .7\n";
  file << "FIELDS x y z\n";
  file << "SIZE " << sizeof(T) << " " << sizeof(T) << " " << sizeof(T) << "\n";

  if (std::is_floating_point<T>::value) {
    file << "TYPE F F F\n";
  } else if (std::is_signed<T>::value) {
    file << "TYPE I I I\n";
  } else if (std::is_same<T, double>::value) {
    file << "TYPE D D D\n";
  } else {
    file << "TYPE U U U\n";
  }

  file << "COUNT 1 1 1\n";
  file << "WIDTH " << point_cloud.size() << "\n";
  file << "HEIGHT 1\n";
  file << "VIEWPOINT 0 0 0 1 0 0 0\n";
  file << "POINTS " << point_cloud.size() << "\n";
  file << "DATA binary\n";

  for (const auto& point : point_cloud) {
    file.write(reinterpret_cast<const char*>(&point[0]), sizeof(T));
    file.write(reinterpret_cast<const char*>(&point[1]), sizeof(T));
    file.write(reinterpret_cast<const char*>(&point[2]), sizeof(T));
  }

  file.close();

  return true;
}

}  // namespace pciof
