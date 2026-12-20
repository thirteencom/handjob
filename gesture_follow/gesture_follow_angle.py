# gesture_follow_angle.py — 手指实时跟随（使用你在 angle_test 里标定的起点/终点坐标）
#
# 和 gesture_follow.py 的区别：这个版本不依赖官方 Homing 坐标，
# 板子上烧 angle_test 即可，舵机在你标定的起点和终点之间跟随你的手指。
#
# 需要：Python 3.12，已装 opencv-python、mediapipe、pyserial
# 板子上必须烧 angle_test（不是主固件！），串口 921600
# 运行前：关掉 GUI 和其他占用串口的程序；手通电（USB + 6V）
# 停止：视频窗口按 q，或 Ctrl+C

import cv2
import math
import time
import serial
import mediapipe as mp

CAMERA_INDEX = 1        # Gemini 2 的 RGB（本机枚举为 1 号；0=笔记本摄像头，4=深度端点黑屏）
SERIAL_PORT  = "COM14"  # 板子的串口（本机 ESP32-S3 原生 USB 枚举为 COM14）
SEND_INTERVAL = 0.03    # 每次发送的间隔（秒），0.03 = 每秒 33 次
# One Euro 滤波参数（替代固定权重平滑）
ONE_EURO_MIN_CUTOFF = 1.0    # 越小越稳、越迟钝；1.0~1.5 起步
ONE_EURO_BETA       = 0.01  # 越大快速动作越跟手；0.005~0.01
# 捏合度归一化：张开时 PINCH ≈ PINCH_OPEN，捏合时 ≈ PINCH_CLOSED（按自己的手微调）
PINCH_OPEN   = 1.5      # 手掌完全张开时的原始 PINCH 读数
PINCH_CLOSED = 0.2      # 拇指食指捏合时的原始 PINCH 读数
USE_PINCH_FOR_TENDON = True   # 6 号肌腱是否跟随捏合
USE_PINCH_FOR_ABD    = True   # 5 号是否参与捏合（横向内收，靠向食指）
# 捏合时各通道的参与强度（参照官方捏食指配比：外展为主，肌腱只给少量）
PINCH_FLEX_GAIN   = 0.35   # 4 号远端关节参与
PINCH_TENDON_GAIN = 0.25   # 6 号肌腱参与（不要拉满，拉满反而把拇指拉离食指）
PINCH_INDEX_GAIN  = 0.75   # 0 号食指配合弯曲
DEBUG = {}              # 窗口上显示的实时信号

# ---------- One Euro 自适应滤波 ----------
class OneEuroFilter:
    """静止时强平滑、快速动作时自动变跟手。参数单位与信号量级相关。"""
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

# ---------- 和 angle_test 相同的手指弯曲计算 ----------
def finger_curl(pts, a, b, c, d):
    v1 = (pts[b][0] - pts[a][0], pts[b][1] - pts[a][1])
    v2 = (pts[d][0] - pts[c][0], pts[d][1] - pts[c][1])
    n1 = math.hypot(*v1) or 1e-6
    n2 = math.hypot(*v2) or 1e-6
    cosang = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
    cosang = max(-1.0, min(1.0, cosang))
    ang = math.degrees(math.acos(cosang))
    return max(0.0, min(1.0, ang / 180.0))   # 伸直≈0，弯死≈1

def joint_angle(pts, a, b, c):
    """关节 b 处的弯曲角（度）：伸直≈0，弯死≈150。
    a-b 段和 b-c 段的夹角（2D 投影）。"""
    v1 = (pts[b][0] - pts[a][0], pts[b][1] - pts[a][1])
    v2 = (pts[c][0] - pts[b][0], pts[c][1] - pts[b][1])
    n1 = math.hypot(*v1) or 1e-6
    n2 = math.hypot(*v2) or 1e-6
    cosang = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
    cosang = max(-1.0, min(1.0, cosang))
    return math.degrees(math.acos(cosang))

def norm_angle(deg, full):
    """角度 → 0..1；full = 认为"完全弯曲"对应的角度"""
    return max(0.0, min(1.0, deg / full))

FINGERS = {
    "index":  (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring":   (13, 14, 15, 16),
    "pinky":  (17, 18, 19, 20),
}
THUMB = (1, 2, 3, 4)

# ---------- 手指 → 舵机编号 映射表（按你的实际情况改这里） ----------
SERVO_INDEX       = 0    # 食指跟这个舵机
SERVO_MIDDLE      = 1    # 中指
SERVO_RING        = 2    # 无名指
SERVO_PINKY       = 3    # 小指
SERVO_THUMB_FLEX  = 4    # 拇指远端关节 IP（离指尖最近），跟 IP 弯曲
SERVO_THUMB_ABD   = 5    # 拇指近端关节 MCP，跟 MCP 弯曲
SERVO_THUMB_TENDON = 6   # 拇指肌腱，跟整根弯曲（None = 停在起点）

# ---------- 拇指方向修正 ----------
# 实测某个拇指舵机的动作和手势方向相反时，把对应值改成 True（只影响拇指，四指不动）
INVERT_THUMB_FLEX   = False    # 弯拇指 → 机械手伸、伸拇指 → 机械手弯：设 True
INVERT_THUMB_ABD    = False   # 方向相反：设 True
INVERT_THUMB_TENDON = False    # 肌腱与手势方向相反：设 True

# ---------- 单舵机测试开关 ----------
# 测试某一个拇指舵机时，把另外两个关掉，它们会停在各自的起点
TEST_THUMB_FLEX   = True    # 4 号（远端关节 IP）是否跟随
TEST_THUMB_ABD    = True    # 5 号（近端关节 MCP）是否跟随
TEST_THUMB_TENDON = True    # 6 号（肌腱）是否跟随

# ---------- 串口 ----------
ser = serial.Serial(SERIAL_PORT, 921600, timeout=0.05)
time.sleep(2)                       # 等 ESP32 稳定
ser.reset_input_buffer()

def send_cmd(text):
    ser.write((text + "\n").encode())

def read_saved():
    """发 list 命令，读回每个舵机保存的 start/middle/end"""
    ser.reset_input_buffer()
    send_cmd("list")
    saved = {}
    t0 = time.time()
    while time.time() - t0 < 3:
        line = ser.readline().decode(errors="ignore").strip()
        if line.startswith("ID") and "start=" in line:
            parts = line.replace(":", "").split()
            ident = int(parts[1])
            vals = {}
            for p in parts[2:]:
                if "=" not in p:
                    continue          # 跳过没有等号的词，比如 "saved"
                k, v = p.split("=")
                vals[k] = int(v)
            saved[ident] = vals
        if len(saved) >= 7 and time.time() - t0 > 0.5:
            break
    return saved

saved = read_saved()
print("读取到已保存的位置:")
for ident in sorted(saved):
    v = saved[ident]
    print(f"  ID {ident}: start={v.get('start',0)} middle={v.get('middle',0)} end={v.get('end',0)}")

def start_pos(ident):
    return saved.get(ident, {}).get("start", 2048)

def end_pos(ident):
    return saved.get(ident, {}).get("end", 2048)

# ---------- 把关键点换算成 7 个舵机的目标位置 ----------
def landmarks_to_targets(pts):
    ci = finger_curl(pts, *FINGERS["index"])
    cm = finger_curl(pts, *FINGERS["middle"])
    cr = finger_curl(pts, *FINGERS["ring"])
    cp = finger_curl(pts, *FINGERS["pinky"])
    ct  = finger_curl(pts, *THUMB)                      # 整根弯曲 → 肌腱
    ip  = norm_angle(joint_angle(pts, 2, 3, 4), 90.0)   # 远端关节 IP（离指尖最近）
    mcp = norm_angle(joint_angle(pts, 1, 2, 3), 70.0)   # 近端关节 MCP

    # 拇指方向修正（开关见上方 INVERT_THUMB_*）
    def inv(v, flag):
        return 1.0 - v if flag else v

    def mix(ident, curl):
        s, e = start_pos(ident), end_pos(ident)
        return round(s + (e - s) * curl)

    # 捏合度:拇指尖(4) ↔ 食指尖(8) 的距离,除以掌宽(5↔17),越小越接近捏合
    p_dist = math.hypot(pts[4][0] - pts[8][0], pts[4][1] - pts[8][1])
    palm_w = math.hypot(pts[5][0] - pts[17][0], pts[5][1] - pts[17][1]) or 1e-6
    pinch_ratio = p_dist / palm_w
    # 归一化：张开 ≈ 0，捏合 ≈ 1（边界按自己的手调 PINCH_OPEN / PINCH_CLOSED）
    pinch = max(0.0, min(1.0, (PINCH_OPEN - pinch_ratio) / max(1e-6, PINCH_OPEN - PINCH_CLOSED)))

    # 捏合时各通道按比例参与（外展为主，肌腱少量，食指配合）
    ci_pinch = max(ci, pinch * PINCH_INDEX_GAIN)                       # 0 号食指
    sig4 = inv(max(ip, pinch * PINCH_FLEX_GAIN), INVERT_THUMB_FLEX)    # 4 号远端
    sig5 = inv(max(mcp, pinch) if USE_PINCH_FOR_ABD else mcp, INVERT_THUMB_ABD)  # 5 号内收
    tendon_sig = (max(ct, pinch * PINCH_TENDON_GAIN)
                  if USE_PINCH_FOR_TENDON else ct)                     # 6 号肌腱
    sig6 = inv(tendon_sig, INVERT_THUMB_TENDON)

    DEBUG.update(ip=ip, mcp=mcp, ct=ct, pinch=pinch)

    return {
        SERVO_THUMB_ABD: (mix(SERVO_THUMB_ABD, sig5) if TEST_THUMB_ABD
                          else start_pos(SERVO_THUMB_ABD)),
        SERVO_THUMB_FLEX: (mix(SERVO_THUMB_FLEX, sig4) if TEST_THUMB_FLEX
                           else start_pos(SERVO_THUMB_FLEX)),
        6: (mix(6, sig6) if (TEST_THUMB_TENDON and SERVO_THUMB_TENDON is not None)
            else start_pos(6)),
        SERVO_INDEX:  mix(SERVO_INDEX, ci_pinch),
        SERVO_MIDDLE: mix(SERVO_MIDDLE, cm),
        SERVO_RING:   mix(SERVO_RING, cr),
        SERVO_PINKY:  mix(SERVO_PINKY, cp),
    }

# ---------- 主程序 ----------
mp_hands = mp.solutions.hands
hands = mp_hands.Hands(max_num_hands=1, min_detection_confidence=0.6,
                       min_tracking_confidence=0.5)
mp_draw = mp.solutions.drawing_utils

cam = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
if not cam.isOpened():
    raise SystemExit(f"打不开摄像头 {CAMERA_INDEX}，把 CAMERA_INDEX 改成 1 或 2 再试")

# 如果这个编号的设备打开了但一直给不出画面（Gemini 的深度/红外端点就是这样），
# 8 秒后退出并提示，不再傻等
print(f"等待摄像头 {CAMERA_INDEX} 出画面...")
t0 = time.time()
while True:
    ok, frame = cam.read()
    if ok:
        break
    if time.time() - t0 > 8:
        raise SystemExit(f"摄像头 {CAMERA_INDEX} 打开了但没有画面（可能是深度/红外端点）。"
                         f"换一个 CAMERA_INDEX 试试；确认相机插在 USB 3.0 口，"
                         f"或用奥比官方的 OrbbecViewer 确认相机本身正常")

# 平滑值按舵机编号 0..6 存；每个舵机一个 One Euro 滤波器
smooth = [None] * 7
filters = [OneEuroFilter(ONE_EURO_MIN_CUTOFF, ONE_EURO_BETA) for _ in range(7)]
last_send = 0.0

try:
    while True:
        ok, frame = cam.read()
        if not ok:
            continue
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = hands.process(rgb)

        if res.multi_hand_landmarks:
            lm = res.multi_hand_landmarks[0].landmark
            pts = [(p.x, p.y) for p in lm]
            target = landmarks_to_targets(pts)
            for ident in range(7):
                smooth[ident] = round(filters[ident](target[ident]))
            mp_draw.draw_landmarks(frame, res.multi_hand_landmarks[0], mp_hands.HAND_CONNECTIONS)
            # 一条 absall 命令更新全部 7 个舵机（编号 0..6 的顺序）
            if time.time() - last_send > SEND_INTERVAL:
                send_cmd("absall " + ",".join(str(smooth[i]) for i in range(7)))
                last_send = time.time()

        cv2.putText(frame, "following (angle_test mode)" if res.multi_hand_landmarks else "no hand",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(frame, f"IP {DEBUG.get('ip', 0):.2f}  MCP {DEBUG.get('mcp', 0):.2f}  CT {DEBUG.get('ct', 0):.2f}  PINCH {DEBUG.get('pinch', 0):.2f}",
                    (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow("hand follow (press q to quit)", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
finally:
    cam.release()
    cv2.destroyAllWindows()
    ser.close()
