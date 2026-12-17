#!/usr/bin/env python3
"""stereo_dmabuf_bridge — 固件 1.2 双目 dmabuf → ROS2 桥接节点

固件 1.2 把双目 stereo_head_front_{left,right} 的 raw 图从 DDS(rgb_image) 改成了
aimrt dmabuf 通道（unix socket + fd 传递 NvDmaBuffer，NV12 未 rectify 鱼眼原图）。
本节点绕开 aimrt，直连 hal_camera 的 dmabuf socket 拿图，做完
NV12→BGR + fisheye 立体校正，发布成 rectified sensor_msgs/Image + CameraInfo，
供 rtabmap 的 stereo_sync 直接订阅（等价固件 1.1 时代 HAL 输出的"已 rectify 图"）。

依赖：python3 + numpy + opencv(cv2) + rclpy(sensor_msgs)
运行：source /opt/ros/humble/setup.bash 后
  python3 stereo_dmabuf_bridge.py

协议（已实测钉死）：
  - connect /tmp/aimrt_dmabuf_aima_hal_sensor_<cam>_rgb_image.sock
  - 每帧: recvmsg() -> 12字节头 [type=1][index][len=268] + SCM_RIGHTS 1 个 fd
          recv(268)   -> NvDmaBuffer 元数据(CDR)
          mmap(fd)    -> NV12 (Y 2064x1552 pitch=2304, UV@3670016 pitch=2304)
          sendall(struct.pack("<III",2,0,0))  # RELEASE, 否则单 buffer 池会卡
  - 元数据关键字段: timestamp@60(uint64 ns), buffer_size@48, total_size@84, color@100
"""
import socket
import struct
import mmap
import threading
import json
import os
from collections import deque

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
try:
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
except ImportError:          # 没有 tf2_ros 时只能靠外参文件
    Buffer = TransformListener = Time = None

# ---- NV12 布局（receiver 实测固定值）----
W, H = 2064, 1552
Y_PITCH = 2304
UV_OFF = 3670016
UV_PITCH = 2304
TOTAL_SIZE = 5505024
RECT_W, RECT_H = 722, 543

SOCK_DIR = "/tmp"
LEFT_CAM = "stereo_head_front_left"
RIGHT_CAM = "stereo_head_front_right"

# meta 关键字段偏移（ROS2 CDR，含 4 字节 encapsulation）
OFF_STAMP_SEC = 4
OFF_STAMP_NSEC = 8


def parse_meta(meta: bytes) -> dict:
    """解析 NvDmaBuffer 元数据(ROS2 CDR)。帧的 frame_id 长度不同(左 18 / 右 24)，
    故所有后续字段偏移都不一样，必须动态按 string 长度跳过，不能硬编码 offset。"""
    o = 4  # CDR encapsulation header
    stamp_sec = struct.unpack_from("<i", meta, o)[0]; o += 4
    stamp_nsec = struct.unpack_from("<I", meta, o)[0]; o += 4
    flen = struct.unpack_from("<I", meta, o)[0]; o += 4
    frame_id = meta[o:o + flen].decode("utf-8", "replace"); o += flen + 1  # + null
    o = (o + 3) & ~3  # 4 字节对齐
    sequence = struct.unpack_from("<I", meta, o)[0]; o += 4
    o += 8  # meas_stamp (sec + nsec)
    buffer_size = struct.unpack_from("<I", meta, o)[0]; o += 4
    seq = struct.unpack_from("<Q", meta, o)[0]; o += 8
    timestamp = struct.unpack_from("<Q", meta, o)[0]; o += 8
    send_ts = struct.unpack_from("<Q", meta, o)[0]; o += 8
    num_planes = struct.unpack_from("<I", meta, o)[0]; o += 4
    o += 4  # gpu_id
    total_size = struct.unpack_from("<I", meta, o)[0]; o += 8  # total_size + mem_type
    return dict(frame_id=frame_id, timestamp=timestamp, seq=seq, send_ts=send_ts,
                buffer_size=buffer_size, total_size=total_size,
                stamp_sec=stamp_sec, stamp_nsec=stamp_nsec,
                stamp_ns=stamp_sec * 1_000_000_000 + stamp_nsec)


def nv12_y(buf: bytes) -> np.ndarray:
    """从 NV12 裸数据提取 Y 平面(2064x1552 单通道)，供 rect 单通道 remap 用，省掉全分辨率 RGB 转换。"""
    flat = np.frombuffer(buf, dtype=np.uint8)
    y = flat[0:H * Y_PITCH].reshape(H, Y_PITCH)[:, :W]
    return np.ascontiguousarray(y)


class CamReceiver:
    """单路相机 dmabuf socket 接收线程：收帧 -> NV12 -> (BGR, ts_ns) 放入队列。"""

    def __init__(self, cam: str):
        self.cam = cam
        self.sock_path = os.path.join(SOCK_DIR, f"aimrt_dmabuf_aima_hal_sensor_{cam}_rgb_image.sock")
        self.queue = deque(maxlen=8)  # (capture_stamp_ns, Y image, sequence)
        self.lock = threading.Lock()
        self.running = False
        self.thread = threading.Thread(target=self._run, daemon=True, name=cam)
        self.n_recv = 0

    def start(self):
        self.running = True
        self.thread.start()

    def stop(self):
        self.running = False

    def latest(self):
        with self.lock:
            return list(self.queue)

    def pop_older_than(self, ts_ns):
        """丢弃早于 ts_ns 的老帧，返回最新一帧 (ts, bgr) 或 None。"""
        with self.lock:
            while len(self.queue) > 1 and self.queue[0][0] < ts_ns - 50_000_000:
                self.queue.popleft()
            return self.queue[-1] if self.queue else None

    def _run(self):
        while self.running:
            s = None
            try:
                s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                s.settimeout(2)
                if not os.path.exists(self.sock_path):
                    raise RuntimeError(f"socket 不存在: {self.sock_path}")
                s.connect(self.sock_path)
                print(f"[{self.cam}] connected {self.sock_path}", flush=True)
                while self.running:
                    ts_ns, buf, seq = self._recv_one(s, self.cam)
                    with self.lock:
                        self.queue.append((ts_ns, buf, seq))
            except Exception as e:
                import traceback
                print(f"[{self.cam}] recv error: {e}", flush=True)
                traceback.print_exc()
            finally:
                if s is not None:
                    try:
                        s.close()
                    except Exception:
                        pass
                # 断线重连
                import time as _t
                _t.sleep(0.5)

    def _recv_one(self, s, tag=""):
        msg, anc, _flags, _addr = s.recvmsg(4096, socket.CMSG_SPACE(64))
        fds = []
        for lvl, typ, data in anc:
            if lvl == socket.SOL_SOCKET and typ == socket.SCM_RIGHTS:
                fds.extend(struct.unpack("i" * (len(data) // 4), data))
        # ⚠️ 从拿到 fd 的这一刻起，无论后续哪一步失败（bad head / meta 收不全 /
        # recv 超时 / mmap 失败），都必须 ① 回 RELEASE ② close(fd)。
        # 否则 sender 侧那一帧永远算"还被消费者占着"，攒到 max_pending=2 就
        # **永久 skip 所有新帧**——此时重启 bridge 也救不回来（pending 状态在
        # hal_camera 里，不在 bridge 里），只能重启 hal_camera。
        # 这就是"跑一段时间后 recv error: timed out 永久复发"的机制。
        idx = None
        try:
            if len(msg) < 12:
                raise RuntimeError("bad head")
            _t, idx, ln = struct.unpack("<III", msg[:12])
            meta = b""
            while len(meta) < ln:
                ch = s.recv(ln - len(meta))
                if not ch:
                    raise RuntimeError("meta short")
                meta += ch
            if not fds:
                raise RuntimeError("no fd")
            pm = parse_meta(meta)
            ts_ns = pm["stamp_ns"]
            # Retain both eyes at camera rate. Independent time-based decimation
            # can retain different frame numbers even for synchronized cameras.
            m = mmap.mmap(fds[0], TOTAL_SIZE, prot=mmap.PROT_READ, flags=mmap.MAP_SHARED)
            # 只拷 Y 平面(2064x1552)，一次拷贝成连续 numpy 数组(避免二次 tobytes)
            y_flat = np.frombuffer(m, dtype=np.uint8, count=H * Y_PITCH)
            buf = np.ascontiguousarray(y_flat.reshape(H, Y_PITCH)[:, :W])
            del y_flat  # 释放 numpy 对 mmap buffer 的引用，否则 m.close() 抛 BufferError
            m.close()
            return ts_ns, buf, pm["seq"]
        finally:
            # RELEASE：type=2, index=收到帧的 index, len=0。index 必须回传本帧的
            # idx(0/1/2 循环)，否则 sender 同样 pending full 后 skip 新帧。
            if idx is not None:
                try:
                    s.sendall(struct.pack("<III", 2, idx, 0))
                except Exception as e:
                    print(f"[{tag}] RELEASE 发送失败(idx={idx}): {e}", flush=True)
            # fd 必须在这里关：之前放在 _run() 里，异常路径下会漏 fd，
            # 而 ulimit -n 只有 1024，长跑反复重连会撞上限。
            for fd in fds:
                try:
                    os.close(fd)
                except Exception:
                    pass


def take_stereo_pair(left, right, max_delta_ns):
    """Consume the freshest valid pair. Caller holds both receiver locks.

    Keep unmatched newer frames for the next tick; never reuse consumed frames.
    With a gate below half the camera period there is at most one matching
    exposure per eye. Prefer the nearest timestamp if candidates share a stamp.
    """
    candidates = [
        (max(l[0], r[0]), -abs(l[0] - r[0]), li, ri)
        for li, l in enumerate(left) for ri, r in enumerate(right)
        if abs(l[0] - r[0]) <= max_delta_ns
    ]
    if not candidates:
        return None
    _, _, li, ri = max(candidates)
    pair = left[li], right[ri]
    for _ in range(li + 1):
        left.popleft()
    for _ in range(ri + 1):
        right.popleft()
    return pair


def build_img(gray: np.ndarray, ts_ns: int, frame_id: str) -> Image:
    img = Image()
    img.header.stamp.sec = int(ts_ns // 1_000_000_000)
    img.header.stamp.nanosec = int(ts_ns % 1_000_000_000)
    img.header.frame_id = frame_id
    img.height, img.width = gray.shape[0], gray.shape[1]
    img.encoding = "mono8"
    img.step = gray.shape[1]
    img.data = gray.tobytes()
    return img


class StereoDmabufBridge(Node):
    def __init__(self):
        super().__init__("stereo_dmabuf_bridge")
        self.declare_parameter("extrinsic_file", "/home/agi/open_perception/config/stereo_extrinsic.json")
        self.declare_parameter("rect_size", [RECT_W, RECT_H])
        self.declare_parameter("max_pair_delta_ms", 5.0)
        delta_ms = float(self.get_parameter("max_pair_delta_ms").value)
        if not 0 < delta_ms <= 10:
            raise ValueError("max_pair_delta_ms must be in (0, 10] for the 30 Hz stereo cameras")
        self.max_pair_delta_ns = int(delta_ms * 1_000_000)

        self.left_recv = CamReceiver(LEFT_CAM)
        self.right_recv = CamReceiver(RIGHT_CAM)

        self.left_info = None
        self.right_info = None
        self.rectify = None  # dict(maps, ...) 两路 camera_info + 外参齐了才建

        self.extr_source = None
        self._tf_attempts = 0
        self.extr = self._load_extrinsic(self.get_parameter("extrinsic_file").value)
        if Buffer is not None:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        else:
            self.tf_buffer = None

        self.left_info_sub = self.create_subscription(
            CameraInfo, f"/aima/hal/sensor/{LEFT_CAM}/camera_info", self._left_info_cb, 1)
        self.right_info_sub = self.create_subscription(
            CameraInfo, f"/aima/hal/sensor/{RIGHT_CAM}/camera_info", self._right_info_cb, 1)

        self.left_img_pub = self.create_publisher(Image, "/stereo_bridge/left/image_rect", 5)
        self.right_img_pub = self.create_publisher(Image, "/stereo_bridge/right/image_rect", 5)
        qos_latch = rclpy.qos.QoSProfile(
            depth=1, durability=rclpy.qos.QoSDurabilityPolicy.TRANSIENT_LOCAL)
        # camera_info 用 transient_local(latch)，保证 stereo_sync 后启动也能收到
        self.left_info_pub = self.create_publisher(CameraInfo, "/stereo_bridge/left/camera_info", qos_latch)
        self.right_info_pub = self.create_publisher(CameraInfo, "/stereo_bridge/right/camera_info", qos_latch)

        self._n_pub = 0
        self._pair_misses = 0
        self.timer = self.create_timer(0.5, self._tick)  # 2Hz 输出
        self.wait_info = self.create_timer(1.0, self._maybe_build_rectify)

        self.left_recv.start()
        self.right_recv.start()
        self.get_logger().info("stereo_dmabuf_bridge 启动，等待 camera_info 与左右帧...")

    def _load_extrinsic(self, path):
        """优先用实测外参文件；不可用时返回 None，由 TF 兜底。"""
        if not path or not os.path.exists(path):
            self.get_logger().warning(
                f"外参文件不存在: {path}；改用 CameraInfo 的内参 + TF 的左右目外参")
            return None
        try:
            with open(path) as f:
                d = json.load(f)
            R = np.asarray(d["R"], dtype=np.float64).reshape(3, 3)
            T = np.asarray(d["T"], dtype=np.float64).reshape(3)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f"外参文件不可用: {path} ({exc})；改用 TF 兜底")
            return None
        if not np.isfinite(R).all() or not np.isfinite(T).all() or not np.linalg.norm(T) > 0:
            self.get_logger().warning(f"外参文件数值无效: {path}；改用 TF 兜底")
            return None
        self.extr_source = f"文件 {path}"
        self.get_logger().info(f"加载外参 {path}: 基线={np.linalg.norm(T)*1000:.3f}mm")
        return R, T

    def _tf_extrinsic(self):
        """兜底：用 TF 中左右目相机帧的相对位姿。

        OpenCV 约定 right_xyz = R*left_xyz + T，所以查 lookup_transform(target=右目帧, source=左目帧)：
        其平移是左目光心在右目坐标系里的位置（x 为负），旋转即 R。
        TF 通常是名义值，与实测标定会差 1-3%，仅作兜底。
        """
        if self.tf_buffer is None or self.left_info is None or self.right_info is None:
            return None
        left_frame = self.left_info.header.frame_id
        right_frame = self.right_info.header.frame_id
        if not left_frame or not right_frame or left_frame == right_frame:
            self.get_logger().error(f"相机帧名无效: left={left_frame!r} right={right_frame!r}")
            return None
        try:
            tf = self.tf_buffer.lookup_transform(right_frame, left_frame, Time())
        except Exception as exc:      # tf2 会抛多种异常
            self.get_logger().warning(f"TF 取不到 {right_frame} <- {left_frame}: {exc}")
            return None
        q = tf.transform.rotation
        t = tf.transform.translation
        R = np.array([
            [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)],
        ], np.float64)
        T = np.array([t.x, t.y, t.z], np.float64)
        baseline = float(np.linalg.norm(T))
        if not 0.005 < baseline < 1.0:
            self.get_logger().error(f"TF 外参基线异常: {baseline * 1000:.2f}mm")
            return None
        if T[0] >= 0:
            self.get_logger().error(
                f"TF 外参方向异常: T={np.round(T, 5).tolist()}（x 应为负；检查左右目帧是否弄反）")
            return None
        self.extr_source = f"TF {left_frame} <- {right_frame}（名义值，非实测）"
        self.get_logger().warning(
            f"未使用标定文件，改用 TF 外参: 基线={baseline * 1000:.3f}mm（名义值）。"
            "精度取决于 TF，建议用实测标定替换")
        return R, T

    def _left_info_cb(self, msg):
        self.left_info = msg

    def _right_info_cb(self, msg):
        self.right_info = msg

    def _maybe_build_rectify(self):
        if getattr(self, "_rect_built", False) or self.rectify is not None:
            return
        if self.left_info is None or self.right_info is None:
            return
        if self.extr is None:
            self.extr = self._tf_extrinsic()
            if self.extr is None:
                self._tf_attempts += 1
                if self._tf_attempts >= 15:
                    self.get_logger().fatal(
                        "既没有外参文件，也无法从 TF 取得左右目外参；立体校正无法建立，"
                        "继续运行只会建出空地图，退出")
                    raise SystemExit(2)
                return
        R, T = self.extr
        rect_w, rect_h = self.get_parameter("rect_size").value
        rect_w, rect_h = int(rect_w), int(rect_h)

        Kl = np.array(self.left_info.k, np.float64).reshape(3, 3)
        Dl = np.array(self.left_info.d, np.float64)[:4].reshape(4, 1)
        Kr = np.array(self.right_info.k, np.float64).reshape(3, 3)
        Dr = np.array(self.right_info.d, np.float64)[:4].reshape(4, 1)
        img_size = (int(self.left_info.width), int(self.left_info.height))

        R1, R2, P1, P2, Q = cv2.fisheye.stereoRectify(
            Kl, Dl, Kr, Dr, img_size, R, T,
            cv2.CALIB_ZERO_DISPARITY, newImageSize=(rect_w, rect_h),
            balance=0.0, fov_scale=0.7)
        m1l, m2l = cv2.fisheye.initUndistortRectifyMap(Kl, Dl, R1, P1, (rect_w, rect_h), cv2.CV_16SC2)
        m1r, m2r = cv2.fisheye.initUndistortRectifyMap(Kr, Dr, R2, P2, (rect_w, rect_h), cv2.CV_16SC2)

        self.rectify = dict(maps=(m1l, m2l, m1r, m2r), R1=R1, R2=R2, P1=P1, P2=P2,
                            left_frame=self.left_info.header.frame_id,
                            right_frame=self.right_info.header.frame_id,
                            size=(rect_w, rect_h))
        f_rect = P1[0, 0]
        self.get_logger().info(f"立体校正建立: f_rect={f_rect:.2f}px 基线={np.linalg.norm(T)*1000:.2f}mm "
                               f"输出 {rect_w}x{rect_h} 外参来源={self.extr_source} "
                               f"内参来源=CameraInfo({self.left_info.header.frame_id})")
        self._publish_rect_info()
        self._rect_built = True
        # 不再 destroy_timer，避免在 timer 回调里 destroy 自己导致 executor 状态异常

    def _publish_rect_info(self):
        def mk_info(src_info, Rr, Pr, frame, rect_w, rect_h):
            ci = CameraInfo()
            ci.header.frame_id = frame
            ci.height, ci.width = rect_h, rect_w
            ci.distortion_model = "plumb_bob"
            ci.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            ci.k = [float(x) for x in Pr[:3, :3].flatten()]
            ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]  # 图已 rectify，R 必须单位阵，否则 rtabmap 双重 rectify
            ci.p = [float(x) for x in Pr.flatten()]
            # 保留原标定时间戳
            ci.header.stamp = src_info.header.stamp
            return ci
        m = self.rectify
        try:
            self.left_info_pub.publish(mk_info(self.left_info, m["R1"], m["P1"], m["left_frame"], *m["size"]))
            self.right_info_pub.publish(mk_info(self.right_info, m["R2"], m["P2"], m["right_frame"], *m["size"]))
            self.get_logger().info("已发布 rectified camera_info (latch)")
        except Exception as e:
            self.get_logger().error(f"camera_info 发布失败: {e}")
            import traceback
            traceback.print_exc()

    def _tick(self):
        self._tc = getattr(self, "_tc", 0) + 1
        if self.rectify is None:
            return
        lq = self.left_recv.queue
        rq = self.right_recv.queue
        # The timer limits output to 2 Hz only after both full-rate queues
        # have been considered together. A missed match is skipped, never relaxed.
        with self.left_recv.lock, self.right_recv.lock:
            pair = take_stereo_pair(lq, rq, self.max_pair_delta_ns)
        if pair is None:
            self._pair_misses += 1
            if self._pair_misses == 1 or self._tc % 30 == 0:
                self.get_logger().warn(
                    f"No stereo pair within {self.max_pair_delta_ns / 1e6:.1f}ms; "
                    f"skipped ticks={self._pair_misses}")
            return
        (l_ts, l_bgr, l_seq), (r_ts, r_bgr, r_seq) = pair
        m1l, m2l, m1r, m2r = self.rectify["maps"]
        # Remap the selected Y planes directly to the configured rectified size.
        L = cv2.remap(l_bgr, m1l, m2l, cv2.INTER_LINEAR)
        R = cv2.remap(r_bgr, m1r, m2r, cv2.INTER_LINEAR)
        try:
            self.left_img_pub.publish(build_img(L, l_ts, self.rectify["left_frame"]))
            self.right_img_pub.publish(build_img(R, r_ts, self.rectify["right_frame"]))
        except Exception as e:
            self.get_logger().warn(f"publish 失败: {e}")
            return
        self._n_pub += 1
        if self._n_pub == 1 or self._n_pub % 90 == 0:
            self.get_logger().info(f"已发布 {self._n_pub} 对 rectified 帧, l_ts={l_ts} r_ts={r_ts} dt_ms={(l_ts-r_ts)/1e6:.3f} "
                                   f"l_seq={l_seq} r_seq={r_seq} skipped_ticks={self._pair_misses}")


def main():
    rclpy.init()
    node = StereoDmabufBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.left_recv.stop()
        node.right_recv.stop()
        node.destroy_node()
        node.left_recv.thread.join(timeout=3.0)
        node.right_recv.thread.join(timeout=3.0)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
