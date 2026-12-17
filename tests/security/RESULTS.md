# 回归测试记录（2026-12-03）

环境：172.22.167.16，ARM64，隔离容器 `slam-security-test-20261202`。

- 已核对先前完整 `fast_lio` 构建日志：1 package finished。
- 已核对独立 PCD、栅格、雷达索引测试日志：ASan/UBSan 均通过，关闭泄漏检测。
- 真实 PointCloud2 反序列化及 MID360/Velodyne 处理集成测试通过。
- ROS OccupancyGrid 发布、回调、保存集成测试通过：有效 2×2 地图可保存；数据长度不足、超大尺寸和零宽度帧被拒绝，原有效地图内容保持一致。

栅格集成测试限制：默认 ASan 在 ROS 初始化参数发布器时报告
`new-delete-type-mismatch`，调用栈涉及 `rcutils_string_map_fini` 和
`rclcpp::allocator::retyped_deallocate<char>`（分配 72 字节，释放尺寸 1 字节），
发生在栅格输入处理之前。该依赖问题尚未修复。
为完成行为回归，本次栅格测试使用
`ASAN_OPTIONS=detect_leaks=0:new_delete_type_mismatch=0` 和
`UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`，其余 ASan 检查保持启用。
因此不能声称默认全部 sanitizer 检查通过。

测试使用 `ROS_DOMAIN_ID=218 ROS_LOCALHOST_ONLY=1`，未启动机器人运动链路。
容器中证据：`/security/build.log`、`/security/standalone-tests.log`、
`/security/grid-ros-test.log`（原始失败）、
`/security/grid-ros-test-continued.log`（上述配置下通过）。

## MiniZip 重建后的隔离回归

2026-12-03：两个新镜像的 MiniZip 边界与读写测试通过，prebuilt 镜像中 fast_lio 构建、独立输入测试、ROS 点云和栅格行为测试通过。栅格 sanitizer 例外配置保持上述限制。完整日志和镜像 ID 保存在合规内部存档，不随仓库分发。
