# 输入安全回归测试

本地独立测试（需要 g++、Eigen）：

```bash
python3 tests/security/run.py
```

ROS 集成测试在具有完整 SLAM 构建依赖的隔离工作区执行：

```bash
colcon build --packages-select fast_lio --executor sequential --cmake-args \
  -DBUILD_TESTING=OFF -DFAST_LIO_SECURITY_TESTS=ON
mkdir -p /tmp/slam-security-output
ASAN_OPTIONS=detect_leaks=0 ./build/fast_lio/security_preprocess
ROS_DOMAIN_ID=218 ROS_LOCALHOST_ONLY=1 ASAN_OPTIONS=detect_leaks=0 \
  ./build/fast_lio/security_grid /tmp/slam-security-output/map
```

需要先加载 vendor ROS 和 Livox 消息环境。隔离运行，不向机器人现有 ROS 域注入异常消息。
`security_preprocess` 实际执行 PointCloud2 序列化/反序列化和两个雷达处理函数。
`security_grid` 实际发布 OccupancyGrid、执行回调和保存流程，并确认异常帧不会覆盖有效地图。
集成测试目标只在 `FAST_LIO_SECURITY_TESTS=ON` 时编译，不安装到运行包。
测试启用 ASan/UBSan；受沙箱 ptrace 限制，关闭泄漏检测。

MiniZip 修复回归（目标镜像需已安装回补包）：

```bash
python3 tests/security/test_minizip.py
```

检查 ZIP 头四类字段的长度边界及正常读写；不启动 ROS 或机器人节点。
