# rtabmap_sync（stereo_sync）补丁

本目录保存我们对 **rtabmap_ros**（introlab）里 `rtabmap_sync` 包 `stereo_sync` 节点的**改造后源码**，
用于让双目视觉回环在 X2 上可工作。rtabmap_ros 本身是外部依赖、不进本仓库，这里只收我们改动的两个文件。

- 基准版本：`rtabmap_ros` 包内 `rtabmap_sync`，`<version>0.23.7</version>`
- 改动文件：
  - `stereo_sync.hpp`（`rtabmap_ros/rtabmap_sync/include/rtabmap_sync/stereo_sync.hpp`）
  - `stereo_sync.cpp`（`rtabmap_ros/rtabmap_sync/src/nodelets/stereo_sync.cpp`）

## 改动内容

### ① camera_info 拆出四路同步（2026-08-24）

原来的 `stereo_sync` 是「左图 + 右图 + 左 info + 右 info」四路 `ApproximateTime` 同步，而
`camera_info` 只发 ~0.7Hz、缺帧/时间戳回跳，把同步卡死 → `/rgbd_image` 掉到 ~1Hz。

改成：`camera_info` 用独立订阅器「收到一次即缓存」（`cameraInfoMutex_` + `TRANSIENT_LOCAL` latch），
左右图只走**二路** `ApproximateTime` 同步。`approx_sync_max_interval` 由较大值缩到 **0.02s**
（左右图硬件同步差 ~4ms，桥接节点已配 20ms 容差）。

### ② δR 二次 rectify（2026-08-25/26，1.1 时代用）

新增启动参数 `delta_R_file`、`rectify_scale`。从自标定脚本 `tools/calib/stereo_self_calib.py`
生成的 `stereo_delta_R.yaml`（`delta_R_rvec: [ωx, ωy, ωz]`，rad）轻量解析出 δR，对 HAL 已 rectify
的左右图做二次小量 remap：

```
H_L = K_p · Rodrigues(ω/2) · K_p⁻¹
H_R = K_p · Rodrigues(−ω/2) · K_p⁻¹      （K_p = rectify 后 P 矩阵 3×3 部分）
```

并更新输出 camera_info 的 `R_new = R_δ @ R_o`。`rectify_scale`（0<scale<=1）控制 remap 输出分辨率倍率。

> 固件 1.2 下 δR 已关闭（`delta_R_file:''`）：改为 `stereo_dmabuf_bridge` 用实时 camera_info +
> `stereo_extrinsic.json` 做**完整** `cv2.fisheye.stereoRectify`，不再需要二次 rectify。

## 如何应用到 rtabmap_ros

编译 rtabmap_ros 前，把本目录两个文件覆盖到对应位置即可：

```bash
cp patches/rtabmap_sync/stereo_sync.hpp \
   <rtabmap_ros>/rtabmap_sync/include/rtabmap_sync/stereo_sync.hpp
cp patches/rtabmap_sync/stereo_sync.cpp \
   <rtabmap_ros>/rtabmap_sync/src/nodelets/stereo_sync.cpp

# 然后正常 colcon build rtabmap_sync（会沿依赖链重链 rtabmap_util/slam/odom/viz）
colcon build --packages-select rtabmap_sync
```

与上游任意版本对改动，可自行 `diff -u <新上游>/.../stereo_sync.cpp patches/rtabmap_sync/stereo_sync.cpp`
审阅后重新移植。