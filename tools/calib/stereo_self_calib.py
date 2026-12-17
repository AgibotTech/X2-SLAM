#!/usr/bin/env python3
"""双目在线自标定节点：估计左右相机相对旋转修正量 δR 并持久化。

背景：HAL 发的是「已 rectify 图」(image_rect)，出厂外参 R 不准 → rectify 垂直
视差 ~4px（理想 <1px）。本脚本在已 rectify 图上做二次校正，估计「相对出厂 R_o
的 δR 修正量」，只修外参旋转、绝不动内参 K/D。

算法（与 ~/bin/stereo_rgbd_calib_check.py --mode deltaR 的 spike 一致）：
  - 方案 B（主力）：极线对齐线性最小二乘，δR 用 so(3) 三参数 ω 参数化；
    二次 rectify 单应平分到左右：H_L = K_p·Rodrigues(ω/2)·K_p⁻¹，
    H_R = K_p·Rodrigues(−ω/2)·K_p⁻¹（K_p = rectify 后 P 矩阵 3×3，fx=452）。
  - 方案 A（交叉验证）：本质矩阵 findEssentialMat + recoverPose。
  多帧采集（近景纹理 ≤1m）→ 每帧估 ω → 中值/剔除离群帧求稳 → 持久化。

输出：默认写到脚本同目录的 stereo_delta_R.yaml（格式 delta_R_rvec: [ωx, ωy, ωz]，rad）。

纯 rclpy + numpy + cv2，不依赖 cv_bridge。
"""

import argparse
import os
import sys
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo

import cv2

STEREO_L_CAM = "/aima/hal/sensor/stereo_head_front_left/camera_info"
STEREO_R_CAM = "/aima/hal/sensor/stereo_head_front_right/camera_info"
STEREO_L_IMG = "/aima/hal/sensor/stereo_head_front_left/rgb_image"
STEREO_R_IMG = "/aima/hal/sensor/stereo_head_front_right/rgb_image"

CAM_QOS = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)
IMG_QOS = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST)

# 默认输出到脚本同目录（与 stereo_sync 的 delta_R_file 指向同一份 yaml）。
DEFAULT_OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stereo_delta_R.yaml")


def cam_to_dict(msg):
    return {
        "frame": msg.header.frame_id,
        "w": msg.width,
        "h": msg.height,
        "model": msg.distortion_model,
        "k": np.array(msg.k).reshape(3, 3),
        "p": np.array(msg.p).reshape(3, 4),
        "d": list(msg.d),
        "r": np.array(msg.r).reshape(3, 3),
    }


def img_to_gray(msg):
    if msg.encoding in ("rgb8", "bgr8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            arr = arr[:, :, ::-1].copy()  # -> BGR
        else:
            arr = arr.copy()
        return cv2.cvtColor(arr, cv2.COLOR_BGR2GRAY)
    if msg.encoding == "mono8":
        return np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width).copy()
    raise ValueError("unsupported encoding: %s" % msg.encoding)


def match_points(gL, gR, nfeatures=4000, max_matches=1200):
    orb = cv2.ORB_create(nfeatures=nfeatures)
    kpL, desL = orb.detectAndCompute(gL, None)
    kpR, desR = orb.detectAndCompute(gR, None)
    if desL is None or desR is None or len(kpL) < 8 or len(kpR) < 8:
        return None, None
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    matches = sorted(bf.match(desL, desR), key=lambda m: m.distance)[:max_matches]
    ptsL = np.float32([kpL[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
    ptsR = np.float32([kpR[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)
    return ptsL, ptsR


def homography_pair(P, omega):
    Rh, _ = cv2.Rodrigues(np.asarray(omega, dtype=np.float64).reshape(3, 1) / 2.0)
    Rmh, _ = cv2.Rodrigues(np.asarray(omega, dtype=np.float64).reshape(3, 1) / -2.0)
    Pinv = np.linalg.inv(P)
    return P @ Rh @ Pinv, P @ Rmh @ Pinv


def apply_h(pts, H):
    n = pts.shape[0]
    ones = np.ones((n, 1))
    ph = np.hstack([pts.reshape(-1, 2), ones]) @ H.T
    return ph[:, :2] / ph[:, 2:3]


def rot_angle_deg(a, b):
    R1, _ = cv2.Rodrigues(np.asarray(a, dtype=np.float64).reshape(3, 1))
    R2, _ = cv2.Rodrigues(np.asarray(b, dtype=np.float64).reshape(3, 1))
    Rd = R1.T @ R2
    tr = np.clip((np.trace(Rd) - 1.0) / 2.0, -1.0, 1.0)
    return np.degrees(np.arccos(tr))


def est_deltaR_methodB(P, ptsL, ptsR, iters=3, delta=1e-3):
    """方案 B：极线对齐线性最小二乘。返回 ω(3,) 与收敛前后垂直视差中位数。"""

    def residual(omega):
        HL, HR = homography_pair(P, omega)
        pL2 = apply_h(ptsL, HL)
        pR2 = apply_h(ptsR, HR)
        return pL2[:, 1] - pR2[:, 1]

    omega = np.zeros(3)
    for _ in range(iters):
        e = residual(omega)
        J = np.zeros((len(e), 3))
        for j in range(3):
            pert = omega.copy()
            pert[j] += delta
            J[:, j] = (residual(pert) - e) / delta
        domega, _, _, _ = np.linalg.lstsq(J, -e, rcond=None)
        omega = omega + domega
    e = residual(omega)
    return omega, float(np.median(np.abs(e)))


def est_deltaR_methodA(P, ptsL, ptsR):
    """方案 A：本质矩阵。返回 ω(3,)，失败返回 None。"""
    E, mask = cv2.findEssentialMat(ptsL, ptsR, cameraMatrix=P,
                                   method=cv2.RANSAC, prob=0.999, threshold=1.0)
    if E is None:
        return None
    n_inl, R, t, _ = cv2.recoverPose(E, ptsL, ptsR, cameraMatrix=P)
    rv, _ = cv2.Rodrigues(R)
    return rv.ravel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=8, help="采集帧数（近景纹理，≤1m）")
    ap.add_argument("--out", default=DEFAULT_OUT, help="δR yaml 输出路径")
    ap.add_argument("--timeout", type=float, default=90.0, help="采集超时(秒)")
    ap.add_argument("--min-matches", type=int, default=40, help="每帧最少匹配点，低于弃帧")
    ap.add_argument("--outlier-deg", type=float, default=0.3,
                    help="帧 ω 偏离中位数超过此角度(度)判为离群帧")
    ap.add_argument("--dry-run", action="store_true",
                    help="只估计/打印 δR，不写文件")
    args = ap.parse_args()

    rclpy.init()
    node = Node("stereo_self_calib")

    cams = {}
    latest = {"left": None, "right": None}
    pairs = []

    def make_cam_cb(tag):
        def cb(msg):
            cams[tag] = cam_to_dict(msg)
        return cb

    def make_img_cb(tag):
        def cb(msg):
            try:
                latest[tag] = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                               img_to_gray(msg))
            except ValueError:
                pass
        return cb

    node.create_subscription(CameraInfo, STEREO_L_CAM, make_cam_cb("left"), CAM_QOS)
    node.create_subscription(CameraInfo, STEREO_R_CAM, make_cam_cb("right"), CAM_QOS)
    node.create_subscription(Image, STEREO_L_IMG, make_img_cb("left"), IMG_QOS)
    node.create_subscription(Image, STEREO_R_IMG, make_img_cb("right"), IMG_QOS)

    print("=" * 72)
    print("双目在线自标定：请把相机对准近景纹理(≤1m，如墙/桌面/标定纸)，")
    print("缓慢小幅扫动，等待采集 %d 帧 ..." % args.frames)
    print("=" * 72)

    # 先等 camera_info 到位（P 矩阵的 K_p 依赖它）
    deadline = time.time() + args.timeout
    while time.time() < deadline and ("left" not in cams or "right" not in cams):
        rclpy.spin_once(node, timeout_sec=0.1)
    if "left" not in cams or "right" not in cams:
        print("[ERROR] 收不到 camera_info，确认相机 HAL 在跑。")
        rclpy.shutdown()
        sys.exit(1)

    # 采集成对帧：左右时间戳接近(<0.05s)且各自比上一帧更近才视为新的一对
    last_pair_stamp = -1.0
    while time.time() < deadline and len(pairs) < args.frames:
        rclpy.spin_once(node, timeout_sec=0.1)
        l = latest["left"]
        r = latest["right"]
        if l is None or r is None:
            continue
        tl, gL = l
        tr, gR = r
        if abs(tl - tr) < 0.05 and tl > last_pair_stamp:
            pairs.append((gL, gR))
            last_pair_stamp = tl
            print("  采集第 %d/%d 帧 (t=%.3f)" % (len(pairs), args.frames, tl))

    if len(pairs) < 2:
        print("[ERROR] 采集帧不足，相机是否在发图？是否纹理太弱？")
        rclpy.shutdown()
        sys.exit(1)

    P = cams["left"]["p"][:, :3].astype(np.float64)
    fx = float(P[0, 0])
    print("\nK_p (rectify 后 P 矩阵 3x3): fx=%.2f cx=%.2f cy=%.2f"
          % (fx, P[0, 2], P[1, 2]))

    results = []
    for i, (gL, gR) in enumerate(pairs):
        ptsL, ptsR = match_points(gL, gR)
        if ptsL is None or len(ptsL) < args.min_matches:
            print("  [帧%d] 特征匹配不足，跳过" % i)
            continue
        vdisp0 = float(np.median(np.abs(ptsL[:, 0, 1] - ptsR[:, 0, 1])))
        omegaB, vdispB = est_deltaR_methodB(P, ptsL, ptsR)
        omegaA = None
        try:
            omegaA = est_deltaR_methodA(P, ptsL, ptsR)
        except Exception:
            pass
        results.append({"i": i, "n": len(ptsL), "vdisp0": vdisp0,
                        "omegaB": omegaB, "vdispB": vdispB, "omegaA": omegaA})
        print("  [帧%d] n=%d vdisp_before=%.2fpx -> after=%.3fpx  ωB=%s"
              % (i, len(ptsL), vdisp0, vdispB, np.array2string(np.round(omegaB, 5))))

    if not results:
        print("[ERROR] 无可用帧，换纹理更丰富的近景重试。")
        rclpy.shutdown()
        sys.exit(1)

    omega_all = np.array([r["omegaB"] for r in results])

    # 中值 + 迭代剔除离群帧
    def median_omega(arr):
        return np.median(np.asarray(arr), axis=0)

    keep = list(range(len(results)))
    med = median_omega(omega_all)
    for _ in range(2):
        keep = [k for k in keep
                if rot_angle_deg(results[k]["omegaB"], med) <= args.outlier_deg]
        if len(keep) < 2:
            break
        med = median_omega([results[k]["omegaB"] for k in keep])
    omega = med

    print("\n" + "=" * 72)
    print("δR 估计结果（方案B 取中值，剔除偏离>%.2f°的离群帧）" % args.outlier_deg)
    print("=" * 72)
    print("保留帧: %d/%d" % (len(keep), len(results)))
    print("方案B ω = %s  (%.4f°)" % (np.array2string(np.round(omega, 6)),
                                      float(np.linalg.norm(omega) * 180.0 / np.pi)))
    # 方案A 交叉验证（方向一致性）
    a_ok = [results[k] for k in keep if results[k]["omegaA"] is not None]
    if a_ok:
        omegaA_med = median_omega([r["omegaA"] for r in a_ok])
        d_forward = rot_angle_deg(omegaA_med, omega)
        d_flip = rot_angle_deg(-omegaA_med, omega)
        print("方案A ω = %s" % np.array2string(np.round(omegaA_med, 6)))
        print("A ⊖ B 旋转差 = %.4f° (A反向 %.4f°)，方向一致取小者" % (d_forward, d_flip))
        if min(d_forward, d_flip) > 0.5:
            print("  [WARN] A/B 旋转差 >0.5°，可能匹配噪声/短基线退化，建议多吃几帧重试")
    else:
        print("方案A 未产出可用结果，仅用方案B")

    # 用最终 ω 验证所有保留帧的残余垂直视差
    HL, HR = homography_pair(P, omega)
    vbefore, vafter = [], []
    for k in keep:
        r = results[k]
        ptsL, ptsR = match_points(pairs[r["i"]][0], pairs[r["i"]][1])
        if ptsL is None:
            continue
        pL2 = apply_h(ptsL, HL)
        pR2 = apply_h(ptsR, HR)
        vbefore.append(float(np.median(np.abs(ptsL[:, 0, 1] - ptsR[:, 0, 1]))))
        vafter.append(float(np.median(np.abs(pL2[:, 1] - pR2[:, 1]))))
    if vafter:
        print("\n二次 rectify 效果（保留帧逐帧验证）")
        print("  修正前垂直视差 median = %.2f px" % float(np.median(vbefore)))
        print("  修正后垂直视差 median = %.2f px" % float(np.median(vafter)))
        if float(np.median(vafter)) < 1.0:
            print("  => OK(<1px)，δR 修正有效")
        elif float(np.median(vafter)) < 2.0:
            print("  => 改善但仍 >1px，可能含内参畸变残差或匹配噪声")
        else:
            print("  => 无明显改善，排查 ω 方向/场景退化")

    out_path = os.path.expanduser(args.out)
    print("\n输出文件: %s" % out_path)
    rclpy.shutdown()

    if args.dry_run:
        print("[dry-run] 不写文件。")
        return

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    lines = [
        "# stereo_delta_R.yaml — 双目左右相机相对旋转修正量 (δR)",
        "# 相对出厂 R_o 的小旋转；单位 rad；与 cv::Rodrigues 一致的旋转向量。",
        "# 由 stereo_self_calib.py 自动生成，请勿手改。",
        "delta_R_rvec: [%.6f, %.6f, %.6f]" % (omega[0], omega[1], omega[2]),
    ]
    with open(out_path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("已写入 δR: %s" % np.array2string(np.round(omega, 6)))


if __name__ == "__main__":
    main()