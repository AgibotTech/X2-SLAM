#include "pointcloud_iof/pcd_io.hpp"
#include <cassert>
#include <cstdio>

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string path = argv[1];
  auto check = [&](const std::string & header, const std::vector<float> & data, bool valid) {
    { std::ofstream f(path, std::ios::binary); f << header;
      f.write(reinterpret_cast<const char *>(data.data()), data.size() * sizeof(float)); }
    const auto points = pciof::read_pcd<float>(path);
    assert(points.empty() != valid);
    if (valid) { assert(points.size() == 1); assert(points[0][0] == 1 && points[0][1] == 2 && points[0][2] == 3); }
  };
  const std::string h = "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n";
  check(h, {1,2,3}, true);
  for (const auto & replacement : std::vector<std::pair<std::string,std::string>>{
      {"POINTS 1", "POINTS -1"}, {"POINTS 1", "POINTS 99999999999999999999999"},
      {"POINTS 1", "POINTS 10000001"}, {"SIZE 4 4 4", "SIZE 4"},
      {"FIELDS x y z", "FIELDS x y q"}, {"COUNT 1 1 1", "COUNT 1 1"},
      {"COUNT 1 1 1", "COUNT 1 1 18446744073709551615"},
      {"SIZE 4 4 4", "SIZE 4 4 0"}, {"TYPE F F F", "TYPE F I F"},
      {"WIDTH 1", "WIDTH 2"}, {"DATA binary", "DATA ascii"}}) {
    auto malformed = h; malformed.replace(malformed.find(replacement.first), replacement.first.size(), replacement.second);
    check(malformed, {1,2,3}, false);
  }
  check(h, {1,2}, false);
  check("#" + std::string(70000,'a'), {}, false);
  check("FIELDS intensity z x y\nSIZE 4 4 4 4\nTYPE F F F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n", {9,3,1,2}, true);
  std::vector<pciof::Vector3<int>> input{pciof::Vector3<int>(1,2,3)};
  assert(pciof::save_pcd(path, input));
  auto output = pciof::read_pcd<int>(path);
  assert(output.size() == 1 && output[0] == input[0]);
  std::remove(path.c_str());
}
