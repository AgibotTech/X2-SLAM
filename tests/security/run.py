#!/usr/bin/env python3
"""Standalone input regression tests; requires g++, Eigen, no ROS runtime."""
import os
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix='slam-security-') as tmp:
    tmp = Path(tmp)
    grid = (root/'src/fast_lio/src/grid_map_saver.cpp').read_text()
    function = grid[grid.index('  static bool write_pgm('):grid.index('  static bool write_yaml(')]
    constants = grid[grid.index('constexpr int8_t kFreeThresh'):grid.index('// ROS 2 launch')]
    program = '''#include <cstdint>
#include <limits>
#include <vector>
#include <string>
#include <fstream>
#include <cstdio>
#include <cassert>
''' + constants + function + '''
int main(int argc, char **argv) {
  assert(argc == 2);
  std::string p = argv[1];
  assert(!write_pgm(p, 2, 2, {0}));
  assert(!write_pgm(p, -1, 2, {}));
  assert(!write_pgm(p, 0, 2, {}));
  assert(!write_pgm(p, INT32_MAX, INT32_MAX, {}));
  assert(write_pgm(p, 2, 2, {0,100,-1,50}));
  std::ifstream f(p + ".pgm", std::ios::binary);
  std::string data((std::istreambuf_iterator<char>(f)), {});
  assert(data.substr(0,11) == "P5\\n2 2\\n255\\n");
  assert(data.size() == 15);
  assert((unsigned char)data[11] == 205 && (unsigned char)data[12] == 205);
  assert((unsigned char)data[13] == 254 && (unsigned char)data[14] == 0);
}
'''
    (tmp/'grid.cpp').write_text(program)
    # Compile the actual guards at each reported index site with adversarial
    # indices; this does not replace an integration test of ROS deserialization.
    preprocess = (root/'src/fast_lio/src/preprocess.cpp').read_text()
    guards = []
    for field in ('ring', 'line'):
        start = preprocess.index('int layer = pl_orig.points[i].'+field+';',
                                 preprocess.index('if (!given_offset_time)') if field == 'ring' else 0)
        begin = preprocess.index('if (layer', start)
        end = preprocess.index('continue;', begin) + len('continue;')
        guards.append(preprocess[begin:end])
    body = ''
    for guard in guards:
        body += 'for (int N_SCANS : {0,6,16}) { std::vector<int> values(N_SCANS); int accepted=0; for (int layer : {-1,0,N_SCANS-1,N_SCANS,255}) { ' + guard + ' values[layer]++; accepted++; } assert(accepted == (N_SCANS ? 2 : 0)); }'
    (tmp/'lidar.cpp').write_text('#include <vector>\n#include <cassert>\nint main() { '+body+' }')
    env = dict(os.environ, ASAN_OPTIONS='detect_leaks=0')
    for source, name, includes in [
        (root/'tests/security/test_pcd.cpp', 'pcd', ['-I/usr/include/eigen3', '-I'+str(root/'src/3d_bbs/bbs3d/include')]),
        (tmp/'grid.cpp', 'grid', []),
        (tmp/'lidar.cpp', 'lidar', [])]:
        binary = tmp/name
        subprocess.run(['g++','-std=c++14','-g','-fsanitize=address,undefined','-static-libasan','-fno-omit-frame-pointer',*includes,str(source),'-o',str(binary)],check=True)
        subprocess.run([str(binary),str(tmp/(name+'-input'))],env=env,check=True)
        print('PASS:', name, '(ASan + UBSan; leak detection disabled)')
