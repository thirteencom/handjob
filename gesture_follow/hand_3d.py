# -*- coding: utf-8 -*-
"""
M2：MediaPipe 21 点 + 深度 → 3D 关键点

流程：
    彩色/深度同步镜像 → MediaPipe 21 个 (u,v)
    → 每点邻域取有效深度中值 → 用彩色内参反投影 (X,Y,Z)
    → 无效点用掌心平面投影兜底

用法：
    python hand_3d.py                 # 实时探针
    python hand_3d.py --headless 60   # 不开窗，跑 60 帧统计
"""
import argparse
import os
import time

import cv2
import mediapipe as mp
import numpy as np

from camera_rgbd import Gemini2Camera

DEPTH_MIN, DEPTH_MAX = 200, 3000   # mm，有效深度范围
MP_MAX_HANDS = 1

mp_hands = mp.solutions.hands
mp_draw = mp.solutions.drawing_utils
mp_style = mp.solutions.drawing_styles


def sample_depth(depth, u, v):
    """邻域取有效深度中值；返回 (mm, 是否直接采样到)"""
    h, w = depth.shape
    for r, need in ((3, 5), (7, 3), (10, 1)):
        x0, x1 = max(0, u - r), min(w, u + r + 1)
        y0, y1 = max(0, v - r), min(h, v + r + 1)
        patch = depth[y0:y1, x0:x1]
        vals = patch[(patch >= DEPTH_MIN) & (patch <= DEPTH_MAX)]
        if vals.size >= need:
            return float(np.median(vals)), True
    return 0.0, False


def backproject(u, v, z_mm, intr):
    z = z_mm / 1000.0
    return np.array([
        (u - intr["cx"]) * z / intr["fx"],
        (v - intr["cy"]) * z / intr["fy"],
        z,
    ], dtype=np.float32)


def fit_plane(points):
    """最小二乘平面：返回 (单位法向量 n, 平面上一点 c)"""
    c = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - c)
    n = vt[2]
    return n / np.linalg.norm(n), c


def ray_plane(u, v, intr, n, c):
    """像素射线与平面交点"""
    d = np.array([(u - intr["cx"]) / intr["fx"],
                  (v - intr["cy"]) / intr["fy"], 1.0], dtype=np.float32)
    denom = float(n @ d)
    if abs(denom) < 1e-6:
        return None
    t = float(n @ c) / denom
    if t <= 0:
        return None
    return d * t


# 相邻关节：指尖采不到深度时，借上一节关节的 Z（比掌心平面更贴近弯向镜头的指尖）
NEIGHBOR = {
    4: 3, 8: 7, 12: 11, 16: 15, 20: 19,
    3: 2, 7: 6, 11: 10, 15: 14, 19: 18,
    2: 1, 6: 5, 10: 9, 14: 13, 18: 17,
}


FINGER_CHAINS = [
    [1, 2, 3, 4],
    [5, 6, 7, 8],
    [9, 10, 11, 12],
    [13, 14, 15, 16],
    [17, 18, 19, 20],
]

FINGERS = {
    "index": (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring": (13, 14, 15, 16),
    "pinky": (17, 18, 19, 20),
}

# 每根手指的指尖编号（MediaPipe 21 点）
FINGER_TIPS = {name: chain[3] for name, chain in FINGERS.items()}


def lift_landmarks(pts2d, depth, intr):
    """21 个像素点 → (21,3) 米；返回 3D 点、直接采样掩码"""
    n = len(pts2d)
    pts3 = np.zeros((n, 3), dtype=np.float32)
    direct = np.zeros(n, dtype=bool)
    zs = np.zeros(n, dtype=np.float32)

    for i, (u, v) in enumerate(pts2d):
        z, ok = sample_depth(depth, u, v)
        if ok:
            zs[i] = z
            direct[i] = True

    # 深度连续性检查：同一根手指相邻关节 Z 差不应超过 100 mm，
    # 超过说明边缘采样到了背景，作废该点
    for chain in FINGER_CHAINS:
        prev = chain[0]
        for cur in chain[1:]:
            if direct[cur] and direct[prev] and abs(zs[cur] - zs[prev]) > 100:
                direct[cur] = False
                zs[cur] = 0.0
            if direct[cur]:
                prev = cur

    # 第二层兜底：借相邻关节深度（指尖/指节自身的深度往往最先丢）
    for i in range(n):
        if direct[i]:
            continue
        j = NEIGHBOR.get(i)
        if j is not None and direct[j]:
            zs[i] = zs[j]

    # 第三层兜底：掌心平面
    if direct.sum() >= 8:
        plane = fit_plane(np.array([backproject(pts2d[i][0], pts2d[i][1], zs[i], intr)
                                    for i in range(n) if direct[i]]))
        for i in range(n):
            if zs[i] > 0:
                continue
            p = ray_plane(pts2d[i][0], pts2d[i][1], intr, *plane)
            if p is not None and 0.1 < p[2] < 3.0:
                zs[i] = p[2] * 1000.0

    # 第四层：掌心 Z
    palm_z = float(np.median(zs[direct])) if direct.any() else 0.0
    for i in range(n):
        if zs[i] <= 0:
            zs[i] = palm_z

    for i in range(n):
        pts3[i] = backproject(pts2d[i][0], pts2d[i][1], zs[i], intr)
    return pts3, direct


def angle_between(a, b):
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    c = float(np.clip(a @ b / (na * nb), -1.0, 1.0))
    return float(np.degrees(np.arccos(c)))


def curl3(pts, a, b, c, d):
    """3D 弯曲度：两段方向夹角 / 180°"""
    return angle_between(pts[b] - pts[a], pts[d] - pts[c]) / 180.0


def curl2(pts2, a, b, c, d):
    """2D 弯曲度，与现有程序口径一致（归一化坐标）"""
    p = np.asarray(pts2, dtype=np.float32)
    return angle_between(p[b] - p[a], p[d] - p[c]) / 180.0


def compute_features(pts3, pts2, img_w, direct):
    p2 = np.asarray(pts2, dtype=np.float32)
    palm_w3 = float(np.linalg.norm(pts3[5] - pts3[17]) * 1000)
    palm2_px = float(np.linalg.norm(p2[5] - p2[17]))

    # 拇指尖到四指指尖的 pinch 距离（3D 和 2D），供多指捏合使用
    pinch3_mm = {}
    pinch2_px = {}
    pinch_ratio3 = {}
    pinch_ratio2 = {}
    pinch_valid = {}
    for name, tip in FINGER_TIPS.items():
        d3 = float(np.linalg.norm(pts3[4] - pts3[tip]) * 1000)
        d2 = float(np.linalg.norm(p2[4] - p2[tip]))
        pinch3_mm[name] = d3
        pinch2_px[name] = d2
        pinch_ratio3[name] = d3 / palm_w3 if palm_w3 > 1e-6 else 0.0
        pinch_ratio2[name] = d2 / palm2_px if palm2_px > 1e-6 else 0.0
        pinch_valid[name] = bool(
            direct[4] and direct[tip] and
            d3 <= max(220.0, 2.2 * palm_w3))

    xs = p2[:, 0]
    cropped = bool(xs.min() < 4 or xs.max() > img_w - 5)
    return {
        "palm_w3_mm": palm_w3,
        "palm2_px": palm2_px,
        # 旧字段仍指向食指，保持兼容
        "pinch3_mm": pinch3_mm["index"],
        "pinch2_px": pinch2_px["index"],
        "pinch_ratio2": pinch_ratio2["index"],
        "pinch_ratio3": pinch_ratio3["index"],
        "pinch_direct": bool(direct[4] and direct[8]),
        "pinch_valid": pinch_valid["index"],
        # 新增：四指各自的 pinch 距离/比值/有效性
        "pinch3_mm_by_finger": pinch3_mm,
        "pinch2_px_by_finger": pinch2_px,
        "pinch_ratio3_by_finger": pinch_ratio3,
        "pinch_ratio2_by_finger": pinch_ratio2,
        "pinch_valid_by_finger": pinch_valid,
        "index_curl2": curl2(pts2, 5, 6, 7, 8),
        "index_curl3": curl3(pts3, 5, 6, 7, 8),
        "curl2": {k: curl2(pts2, *v) for k, v in FINGERS.items()},
        "curl3": {k: curl3(pts3, *v) for k, v in FINGERS.items()},
        "cropped": cropped,
    }


def process(color, depth, hands, intr):
    """返回 (landmarks3d, landmarks2d_px, features, 显示用图像)"""
    h, w = color.shape[:2]
    rgb = cv2.cvtColor(color, cv2.COLOR_BGR2RGB)
    rgb.flags.writeable = False
    res = hands.process(rgb)
    if not res.multi_hand_landmarks:
        return None, None, None, color

    lm = res.multi_hand_landmarks[0]
    pts2 = [(min(max(int(p.x * w), 0), w - 1),
             min(max(int(p.y * h), 0), h - 1)) for p in lm.landmark]
    pts3, direct = lift_landmarks(pts2, depth, intr)
    feats = compute_features(pts3, pts2, w, direct)
    feats["direct"] = int(direct.sum())

    vis = color.copy()
    mp_draw.draw_landmarks(
        vis, lm, mp_hands.HAND_CONNECTIONS,
        mp_style.get_default_hand_landmarks_style(),
        mp_style.get_default_hand_connections_style())
    for i, (u, v) in enumerate(pts2):
        color_dot = (0, 255, 0) if direct[i] else (0, 0, 255)
        cv2.circle(vis, (u, v), 3, color_dot, -1)
    return pts3, pts2, feats, vis


def draw_info(img, feats, intr):
    if feats is None:
        cv2.putText(img, "no hand", (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                    1.0, (0, 0, 255), 2)
        return img
    lines = [
        "palm 3D %.1f mm | 2D %.0f px" % (feats["palm_w3_mm"], feats["palm2_px"]),
        "pinch 3D %.1f mm | ratio3 %.2f | ratio2 %.2f%s" % (
            feats["pinch3_mm"], feats["pinch_ratio3"], feats["pinch_ratio2"],
            "" if feats["pinch_valid"] else
            ("  [approx]" if not feats["pinch_direct"] else "  [INVALID]")),
        "index curl 3D %.2f | 2D %.2f" % (feats["index_curl3"], feats["index_curl2"]),
        "direct depth %d/21" % feats["direct"],
    ]
    if feats["cropped"]:
        cv2.putText(img, "! hand cropped by image edge", (20, 40 + 32 * 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    for k, t in enumerate(lines):
        cv2.putText(img, t, (20, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (0, 255, 255), 2)
    return img


def headless(cam, n_frames):
    hands = mp_hands.Hands(static_image_mode=False, max_num_hands=MP_MAX_HANDS,
                           model_complexity=1,
                           min_detection_confidence=0.5,
                           min_tracking_confidence=0.5)
    seen = 0
    t0 = time.time()
    last = None
    for _ in range(n_frames):
        r = cam.get_frames(1000)
        if r is None:
            continue
        color, depth = r
        color = cv2.flip(color, 1)
        depth = cv2.flip(depth, 1)
        pts3, pts2, feats, _ = process(color, depth, hands, cam.intrinsics)
        if feats is not None:
            seen += 1
            last = feats
    dt = time.time() - t0
    hands.close()
    if last is None:
        print("跑了 %d 帧，未检测到手（请把手放进画面再试）" % n_frames)
    else:
        print("检测到手 %d/%d 帧，耗时 %.1f s (%.1f fps)" % (seen, n_frames, dt, n_frames / dt))
        print("palm 3D=%.1f mm | pinch 3D=%.1f mm | index curl 3D=%.2f | direct=%d/21" % (
            last["palm_w3_mm"], last["pinch3_mm"], last["index_curl3"], last["direct"]))
    cam.stop()


def preview(cam):
    hands = mp_hands.Hands(static_image_mode=False, max_num_hands=MP_MAX_HANDS,
                           model_complexity=1,
                           min_detection_confidence=0.5,
                           min_tracking_confidence=0.5)
    win = "Hand 3D (q=quit, s=snapshot)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)

    fps_t, fps_n, fps_show = time.time(), 0, 0.0
    last_print = 0.0
    while True:
        r = cam.get_frames(1000)
        if r is None:
            continue
        color, depth = r
        color = cv2.flip(color, 1)
        depth = cv2.flip(depth, 1)
        pts3, pts2, feats, vis = process(color, depth, hands, cam.intrinsics)
        vis = draw_info(vis, feats, cam.intrinsics)

        fps_n += 1
        if fps_n >= 10:
            now = time.time()
            fps_show = fps_n / (now - fps_t)
            fps_t, fps_n = now, 0
        cv2.putText(vis, "%.1f fps" % fps_show, (1100, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.imshow(win, vis)

        if feats is not None and time.time() - last_print > 1.0:
            print("palm3D %5.1f mm | pinch3D %6.1f mm | curl3D %.2f/curl2D %.2f | direct %d/21" % (
                feats["palm_w3_mm"], feats["pinch3_mm"],
                feats["index_curl3"], feats["index_curl2"], feats["direct"]))
            last_print = time.time()

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s") and pts3 is not None:
            out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "rgbd_snapshots", time.strftime("%Y%m%d_%H%M%S_3d"))
            os.makedirs(out, exist_ok=True)
            cv2.imwrite(os.path.join(out, "color.png"), color)
            cv2.imwrite(os.path.join(out, "vis.png"), vis)
            np.save(os.path.join(out, "depth_mm.npy"), depth)
            np.save(os.path.join(out, "landmarks3d_m.npy"), pts3)
            np.save(os.path.join(out, "landmarks2d_px.npy"), np.asarray(pts2))
            print("已保存:", out)
    cv2.destroyAllWindows()
    hands.close()
    cam.stop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", type=int, default=0, help="无窗口跑 N 帧")
    args = ap.parse_args()

    if os.name == "nt":
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(2)
        except Exception:
            pass

    cam = Gemini2Camera()
    cam.start()
    if args.headless:
        headless(cam, args.headless)
    else:
        preview(cam)


if __name__ == "__main__":
    main()
