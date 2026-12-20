# gesture_follow_3d.py — 在 gesture_follow_angle.py 基础上，用 RGB-D 的 3D 捏合替换 2D 比例
#
# 改动只有一处：
#   pinch 的原始量从 |P4-P8|/|P5-P17|（2D 像素）换成 3D 距离/3D 掌宽（ratio3）
#   3D 捏合无效时自动退回 2D 比例
# 四指弯曲、拇指 4/5/6 映射、One Euro、absall 协议全部不变。
#
# 用法：
#   python gesture_follow_3d.py                  # 正常跟随（串口 + 相机）
#   python gesture_follow_3d.py --dry-run        # 不连串口，只打印 pinch2/pinch3
#   python gesture_follow_3d.py --pinch-source 2d  # 强制用旧 2D 比例做 A/B

import argparse
import math
import time
from collections import deque

# 可复用的映射函数保持纯 Python；相机 / MediaPipe 依赖在运行入口加载。

SERIAL_PORT = "COM14"
SEND_INTERVAL = 0.03
ONE_EURO_MIN_CUTOFF = 1.0
ONE_EURO_BETA = 0.01
PINCH_OPEN = 1.2
PINCH_CLOSED = 0.2
PINCH_DEADZONE = 0.12   # 张开时 ratio3 在 1.3~1.5 会残留 0.1 左右，先压掉再重标定
# 每指 pinch 阈值：实测张开 ratio3 都 >1.8、捏合 <0.4，
# OPEN 取 1.2 可避免捏中指时食指被拇指靠近误触发（之前 1.5 时食指 pinch 会到 0.2）
PINCH_OPEN_BY_FINGER = {
    "index": 1.2,
    "middle": 1.2,
    "ring": 1.2,
    "pinky": 1.2,
}
PINCH_CLOSED_BY_FINGER = {
    "index": 0.2,
    "middle": 0.2,
    "ring": 0.2,
    "pinky": 0.2,
}
# 捏合时对应手指目标弯曲度的下限（与自身弯曲度取 max）
PINCH_GAIN_BY_FINGER = {
    "index": 0.75,
    "middle": 0.75,
    "ring": 0.75,
    "pinky": 0.75,
}
# 尾指 2D 弯曲度实测：张开 ~0.05，握拳最高只到 ~0.90，直接映射会永远少给约 10%
PINKY_CURL_MIN = 0.05
PINKY_CURL_MAX = 0.90
# 握拳到底时 2D 弯曲度在 0.9~1.0 间抖动，用迟滞把它吸附到 1，避免目标在终点附近来回跳
CURL_SNAP_ON = 0.88
CURL_SNAP_OFF = 0.55   # 关键点偶尔掉到 0.7 是遮挡噪声，只有明显张手才解除吸附
# 目标死区：变化小于 40 counts（约 3.5°）就不重新下发，相机噪声不会让舵机来回追
TARGET_DEADBAND = 40
FOLLOW_TORQUE = 300     # 跟随时力矩上限（200 时尾指顶不到标定终点，300 可到位）
FOLLOW_SPEED = 800      # 跟随转速（固件默认 1200）
USE_PINCH_FOR_TENDON = True
USE_PINCH_FOR_ABD = True
# 实测捏合时拇指 ID4/ID5 各给 0.5 行程；ID6 按生效手指区分（食指 0.5 / 中指 0.7）
PINCH_FLEX_GAIN = 0.5
PINCH_ABD_GAIN = 0.5
PINCH_TENDON_GAIN = 0.7
PINCH_TENDON_GAIN_BY_FINGER = {
    "index": 0.5,
    "middle": 0.7,
    "ring": 1.0,
    "pinky": 1.0,
}

SERVO_INDEX = 0
SERVO_MIDDLE = 1
SERVO_RING = 2
SERVO_PINKY = 3
SERVO_THUMB_FLEX = 4
SERVO_THUMB_ABD = 5
SERVO_THUMB_TENDON = 6

INVERT_THUMB_FLEX = False
INVERT_THUMB_ABD = False
INVERT_THUMB_TENDON = False
TEST_THUMB_FLEX = True
TEST_THUMB_ABD = True
TEST_THUMB_TENDON = True

DEBUG = {}
ser = None
saved = {}


class OneEuroFilter:
    def __init__(self, min_cutoff=1.0, beta=0.005, d_cutoff=1.0):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x_prev = None
        self.dx_prev = 0.0
        self.t_prev = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x):
        t = time.time()
        if self.x_prev is None:
            self.x_prev, self.t_prev = x, t
            return x
        dt = max(1e-6, t - self.t_prev)
        dx = (x - self.x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        self.x_prev = a * x + (1.0 - a) * self.x_prev
        self.dx_prev = dx_hat
        self.t_prev = t
        return self.x_prev


def finger_curl(pts, a, b, c, d):
    v1 = (pts[b][0] - pts[a][0], pts[b][1] - pts[a][1])
    v2 = (pts[d][0] - pts[c][0], pts[d][1] - pts[c][1])
    n1 = math.hypot(*v1) or 1e-6
    n2 = math.hypot(*v2) or 1e-6
    cosang = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
    cosang = max(-1.0, min(1.0, cosang))
    ang = math.degrees(math.acos(cosang))
    return max(0.0, min(1.0, ang / 180.0))


def joint_angle(pts, a, b, c):
    v1 = (pts[b][0] - pts[a][0], pts[b][1] - pts[a][1])
    v2 = (pts[c][0] - pts[b][0], pts[c][1] - pts[b][1])
    n1 = math.hypot(*v1) or 1e-6
    n2 = math.hypot(*v2) or 1e-6
    cosang = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
    cosang = max(-1.0, min(1.0, cosang))
    return math.degrees(math.acos(cosang))


def norm_angle(deg, full):
    return max(0.0, min(1.0, deg / full))


FINGERS = {
    "index": (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring": (13, 14, 15, 16),
    "pinky": (17, 18, 19, 20),
}
THUMB = (1, 2, 3, 4)
FINGER_TIPS = {name: chain[3] for name, chain in FINGERS.items()}

# 握拳端点吸附状态：超过 ON 阈值吸到 1.0，低于 OFF 阈值才松开
SNAP_STATE = {name: False for name in FINGERS}
# 每根手指最近 5 帧的弯曲度，中值滤波能丢掉单帧误判（指尖被遮挡时最容易跳）
CURL_HIST = {name: deque(maxlen=5) for name in FINGERS}
# 每根手指最近 5 帧的 pinch 值，同样做中值滤波
PINCH_HIST = {name: deque(maxlen=5) for name in FINGERS}


def median_curl(name, v):
    CURL_HIST[name].append(v)
    vals = sorted(CURL_HIST[name])
    return vals[len(vals) // 2]


def median_pinch(name, v):
    PINCH_HIST[name].append(v)
    vals = sorted(PINCH_HIST[name])
    return vals[len(vals) // 2]


def snap_curl(name, v):
    on = SNAP_STATE[name]
    if on:
        if v < CURL_SNAP_OFF:
            on = False
    elif v > CURL_SNAP_ON:
        on = True
    SNAP_STATE[name] = on
    return 1.0 if on else v


def send_cmd(text):
    if ser is not None:
        ser.write((text + "\n").encode())


def read_saved():
    ser.reset_input_buffer()
    send_cmd("list")
    out = {}
    t0 = time.time()
    while time.time() - t0 < 3:
        line = ser.readline().decode(errors="ignore").strip()
        if line.startswith("ID") and "start=" in line:
            parts = line.replace(":", "").split()
            ident = int(parts[1])
            vals = {}
            for p in parts[2:]:
                if "=" not in p:
                    continue
                k, v = p.split("=")
                vals[k] = int(v)
            out[ident] = vals
        if len(out) >= 7 and time.time() - t0 > 0.5:
            break
    return out


def start_pos(ident):
    return saved.get(ident, {}).get("start", 2048)


def end_pos(ident):
    return saved.get(ident, {}).get("end", 2048)


def landmarks_to_targets(pts, pinches):
    """pts 为归一化 2D 点；pinches 为每指 0..1 捏合量（来源由调用方决定）"""
    ci = finger_curl(pts, *FINGERS["index"])
    cm = finger_curl(pts, *FINGERS["middle"])
    cr = finger_curl(pts, *FINGERS["ring"])
    cp = finger_curl(pts, *FINGERS["pinky"])
    # 尾指归一化：把相机实测的 0.05~0.90 拉伸到 0~1，握拳时才能给到标定终点
    cp = max(0.0, min(1.0, (cp - PINKY_CURL_MIN) /
                        max(1e-6, PINKY_CURL_MAX - PINKY_CURL_MIN)))

    # 先用最近 5 帧中值滤掉单帧跳变，再做端点吸附
    ci = median_curl("index", ci)
    cm = median_curl("middle", cm)
    cr = median_curl("ring", cr)
    cp = median_curl("pinky", cp)

    # 握拳到底时把弯曲度吸附到 1，消除末端抖动；明显松开后自动恢复
    ci = snap_curl("index", ci)
    cm = snap_curl("middle", cm)
    cr = snap_curl("ring", cr)
    cp = snap_curl("pinky", cp)
    ct = finger_curl(pts, *THUMB)
    ip = norm_angle(joint_angle(pts, 2, 3, 4), 90.0)
    mcp = norm_angle(joint_angle(pts, 1, 2, 3), 70.0)

    def inv(v, flag):
        return 1.0 - v if flag else v

    def mix(ident, curl):
        s, e = start_pos(ident), end_pos(ident)
        return round(s + (e - s) * curl)

    # 每指：自身弯曲度和“拇指-该指捏合”取较大值
    pi = pinches.get("index", 0.0)
    pm = pinches.get("middle", 0.0)
    pr = pinches.get("ring", 0.0)
    pp = pinches.get("pinky", 0.0)
    ci_eff = max(ci, pi * PINCH_GAIN_BY_FINGER["index"])
    cm_eff = max(cm, pm * PINCH_GAIN_BY_FINGER["middle"])
    cr_eff = max(cr, pr * PINCH_GAIN_BY_FINGER["ring"])
    cp_eff = max(cp, pp * PINCH_GAIN_BY_FINGER["pinky"])

    # 拇指只有一套舵机：取四指里最大的捏合量，ID6 增益按生效手指选
    pinch_by_finger = {"index": pi, "middle": pm, "ring": pr, "pinky": pp}
    active_finger = max(pinch_by_finger, key=pinch_by_finger.get)
    pinch_any = pinch_by_finger[active_finger]
    tendon_gain = PINCH_TENDON_GAIN_BY_FINGER.get(active_finger, PINCH_TENDON_GAIN)
    sig4 = inv(max(ip, pinch_any * PINCH_FLEX_GAIN), INVERT_THUMB_FLEX)
    sig5 = inv(max(mcp, pinch_any * PINCH_ABD_GAIN) if USE_PINCH_FOR_ABD else mcp,
               INVERT_THUMB_ABD)
    tendon_sig = (max(ct, pinch_any * tendon_gain)
                  if USE_PINCH_FOR_TENDON else ct)
    sig6 = inv(tendon_sig, INVERT_THUMB_TENDON)

    DEBUG.update(ip=ip, mcp=mcp, ct=ct, pinch=pinch_any,
                 pinches={"index": pi, "middle": pm, "ring": pr, "pinky": pp},
                 ci=ci, cm=cm, cr=cr, cp=cp,
                 ci_eff=ci_eff, cm_eff=cm_eff, cr_eff=cr_eff, cp_eff=cp_eff)

    return {
        SERVO_THUMB_ABD: (mix(SERVO_THUMB_ABD, sig5) if TEST_THUMB_ABD
                          else start_pos(SERVO_THUMB_ABD)),
        SERVO_THUMB_FLEX: (mix(SERVO_THUMB_FLEX, sig4) if TEST_THUMB_FLEX
                           else start_pos(SERVO_THUMB_FLEX)),
        6: (mix(6, sig6) if (TEST_THUMB_TENDON and SERVO_THUMB_TENDON is not None)
            else start_pos(6)),
        SERVO_INDEX: mix(SERVO_INDEX, ci_eff),
        SERVO_MIDDLE: mix(SERVO_MIDDLE, cm_eff),
        SERVO_RING: mix(SERVO_RING, cr_eff),
        SERVO_PINKY: mix(SERVO_PINKY, cp_eff),
    }


def pinch_from_ratio(ratio, open_v=None, closed_v=None):
    if open_v is None:
        open_v = PINCH_OPEN
    if closed_v is None:
        closed_v = PINCH_CLOSED
    p = max(0.0, min(1.0, (open_v - ratio) / max(1e-6, open_v - closed_v)))
    # 死区：张开姿态 ratio3 在近距离会残留 0.05~0.15，压到 0 再线性放大
    return max(0.0, (p - PINCH_DEADZONE) / (1.0 - PINCH_DEADZONE))


def reset_mapping():
    """重新开始视觉/跟随时清除历史信号，不保留上一只手的吸附状态。"""
    DEBUG.clear()
    for name in FINGERS:
        SNAP_STATE[name] = False
        CURL_HIST[name].clear()
        PINCH_HIST[name].clear()


def main():
    global ser, saved
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true", help="不连串口，只打印信号")
    ap.add_argument("--port", default=SERIAL_PORT)
    ap.add_argument("--pinch-source", choices=("3d", "2d"), default="3d",
                    help="3d=优先用 ratio3，无效回退 2d；2d=强制旧逻辑")
    ap.add_argument("--headless", type=int, default=0,
                    help="无窗口跑 N 帧，自动 dry-run")
    ap.add_argument("--torque", type=int, default=FOLLOW_TORQUE)
    ap.add_argument("--speed", type=int, default=FOLLOW_SPEED)
    args = ap.parse_args()
    import cv2
    import mediapipe as mp
    import serial
    from camera_rgbd import Gemini2Camera
    from hand_3d import lift_landmarks, compute_features

    if args.headless:
        args.dry_run = True

    if not args.dry_run:
        ser = serial.Serial(args.port, 921600, timeout=0.05)
        time.sleep(2)
        ser.reset_input_buffer()
        saved = read_saved()
        print("读取到已保存的位置:")
        for ident in sorted(saved):
            v = saved[ident]
            print("  ID %d: start=%d middle=%d end=%d" % (
                ident, v.get("start", 0), v.get("middle", 0), v.get("end", 0)))
        send_cmd("tor %d" % args.torque)
        send_cmd("spd %d" % args.speed)
        print("已下发 tor=%d spd=%d" % (args.torque, args.speed))
    else:
        print("dry-run：不连串口，仅打印 pinch 信号")

    cam = Gemini2Camera()
    cam.start()
    intr = cam.intrinsics

    hands = mp.solutions.hands.Hands(max_num_hands=1,
                                     min_detection_confidence=0.6,
                                     min_tracking_confidence=0.5)
    mp_draw = mp.solutions.drawing_utils

    smooth = [None] * 7
    last_target_sent = [None] * 7
    filters = [OneEuroFilter(ONE_EURO_MIN_CUTOFF, ONE_EURO_BETA) for _ in range(7)]
    last_send = 0.0
    last_print = 0.0
    frame_count = 0
    stats2, stats3 = [], []

    try:
        while True:
            r = cam.get_frames(1000)
            if r is None:
                continue
            color, depth = r
            color = cv2.flip(color, 1)
            depth = cv2.flip(depth, 1)
            h, w = color.shape[:2]
            rgb = cv2.cvtColor(color, cv2.COLOR_BGR2RGB)
            res = hands.process(rgb)

            pinch = 0.0
            src = "-"
            if res.multi_hand_landmarks:
                lm = res.multi_hand_landmarks[0].landmark
                pts = [(p.x, p.y) for p in lm]
                pts_px = [(min(max(int(p.x * w), 0), w - 1),
                           min(max(int(p.y * h), 0), h - 1)) for p in lm]

                # 2D 口径：用归一化坐标，保持和旧版食指阈值一致
                palm_w2 = math.hypot(pts[5][0] - pts[17][0],
                                     pts[5][1] - pts[17][1]) or 1e-6
                ratio2_by = {
                    name: math.hypot(pts[4][0] - pts[tip][0],
                                     pts[4][1] - pts[tip][1]) / palm_w2
                    for name, tip in FINGER_TIPS.items()
                }
                pinch2_by = {
                    name: pinch_from_ratio(ratio2_by[name],
                                           PINCH_OPEN_BY_FINGER[name],
                                           PINCH_CLOSED_BY_FINGER[name])
                    for name in FINGERS
                }

                # 3D 口径：四指各自算
                pts3, direct = lift_landmarks(pts_px, depth, intr)
                feats = compute_features(pts3, pts_px, w, direct)
                ratio3_by = feats["pinch_ratio3_by_finger"]
                pinch3_by = {
                    name: pinch_from_ratio(ratio3_by[name],
                                           PINCH_OPEN_BY_FINGER[name],
                                           PINCH_CLOSED_BY_FINGER[name])
                    for name in FINGERS
                }

                pinches = {}
                srcs = {}
                for name in FINGERS:
                    if (args.pinch_source == "3d"
                            and feats["pinch_valid_by_finger"][name]):
                        p, s = pinch3_by[name], "3d"
                    else:
                        p, s = pinch2_by[name], "2d"
                        if args.pinch_source == "3d":
                            s = "2d(fallback)"
                    pinches[name] = median_pinch(name, p)
                    srcs[name] = s

                # 兼容旧的单个 pinch 显示/统计（取食指）
                pinch = pinches["index"]
                src = srcs["index"]
                ratio2 = ratio2_by["index"]
                ratio3 = ratio3_by["index"]
                pinch2 = pinch2_by["index"]
                pinch3 = pinch3_by["index"]

                DEBUG.update(ratio2=ratio2, ratio3=ratio3, pinch2=pinch2,
                             pinch3=pinch3, src=src, direct=int(direct.sum()),
                             palm3=feats["palm_w3_mm"],
                             ratio2_by=ratio2_by, ratio3_by=ratio3_by,
                             pinch2_by=pinch2_by, pinch3_by=pinch3_by,
                             pinches=pinches, srcs=srcs,
                             curl2=feats["curl2"], curl3=feats["curl3"])
                stats2.append(pinch2)
                stats3.append(pinch3)

                target = landmarks_to_targets(pts, pinches)
                for ident in range(7):
                    v = round(filters[ident](target[ident]))
                    # 握拳终点：滤波值接近终点时直接下发终点，避免被死区卡在终点前几十 counts
                    if (target[ident] == end_pos(ident)
                            and abs(v - target[ident]) < TARGET_DEADBAND):
                        v = target[ident]
                        if last_target_sent[ident] != v:
                            smooth[ident] = v
                            last_target_sent[ident] = v
                        continue
                    # 死区：变化太小就不更新，舵机保持在原位，不会被相机噪声带着抖
                    if (last_target_sent[ident] is None
                            or abs(v - last_target_sent[ident]) >= TARGET_DEADBAND):
                        smooth[ident] = v
                        last_target_sent[ident] = v
                DEBUG["targets"] = [smooth[i] for i in range(7)]
                mp_draw.draw_landmarks(color, res.multi_hand_landmarks[0],
                                       mp.solutions.hands.HAND_CONNECTIONS)

                if not args.dry_run and time.time() - last_send > SEND_INTERVAL:
                    send_cmd("absall " + ",".join(str(smooth[i]) for i in range(7)))
                    last_send = time.time()

            if DEBUG and time.time() - last_print > 0.5:
                c2 = DEBUG.get("curl2", {})
                c3 = DEBUG.get("curl3", {})
                r2 = DEBUG.get("ratio2_by", {})
                r3 = DEBUG.get("ratio3_by", {})
                pb = DEBUG.get("pinches", {})
                sb = DEBUG.get("srcs", {})
                names = ("index", "middle", "ring", "pinky")
                print("ratio2 i/m/r/p %.2f %.2f %.2f %.2f | ratio3 %.2f %.2f %.2f %.2f | "
                      "pinch %.2f %.2f %.2f %.2f [%s] | direct %d/21 | "
                      "2D %.2f %.2f %.2f %.2f | 3D %.2f %.2f %.2f %.2f | "
                      "thumb ip/mcp/ct %.2f %.2f %.2f | targets %s" % (
                          r2.get("index", 0), r2.get("middle", 0),
                          r2.get("ring", 0), r2.get("pinky", 0),
                          r3.get("index", 0), r3.get("middle", 0),
                          r3.get("ring", 0), r3.get("pinky", 0),
                          pb.get("index", 0), pb.get("middle", 0),
                          pb.get("ring", 0), pb.get("pinky", 0),
                          "/".join(sb.get(n, "-")[:2] for n in names),
                          DEBUG.get("direct", 0),
                          c2.get("index", 0), c2.get("middle", 0),
                          c2.get("ring", 0), c2.get("pinky", 0),
                          c3.get("index", 0), c3.get("middle", 0),
                          c3.get("ring", 0), c3.get("pinky", 0),
                          DEBUG.get("ip", 0), DEBUG.get("mcp", 0),
                          DEBUG.get("ct", 0),
                          DEBUG.get("targets", [])))
                last_print = time.time()

            cv2.putText(color,
                        "following 3D pinch" if res.multi_hand_landmarks else "no hand",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            pb = DEBUG.get("pinches", {})
            cv2.putText(color,
                        "IP %.2f MCP %.2f CT %.2f PINCH %.2f %.2f %.2f %.2f" % (
                            DEBUG.get("ip", 0), DEBUG.get("mcp", 0),
                            DEBUG.get("ct", 0),
                            pb.get("index", 0), pb.get("middle", 0),
                            pb.get("ring", 0), pb.get("pinky", 0)),
                        (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            if args.headless:
                frame_count += 1
                if frame_count >= args.headless:
                    break
                continue
            cv2.imshow("hand follow 3D (press q to quit)", color)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cv2.destroyAllWindows()
        hands.close()
        cam.stop()
        if ser is not None:
            ser.close()
        if stats2:
            print("summary: frames=%d  pinch2[%.2f..%.2f]  pinch3[%.2f..%.2f]" % (
                len(stats2), min(stats2), max(stats2),
                min(stats3), max(stats3)))


if __name__ == "__main__":
    main()
