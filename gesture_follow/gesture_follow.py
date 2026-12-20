# gesture_follow.py — 手指实时跟随：摄像头看你的手，机械手跟着做
# 需要：Python 3.12，已安装 opencv-python、mediapipe、aero-open-sdk
# 运行前：关掉 TetherIA GUI；手已通电（USB + 6V）；摄像头插在电脑上
# 停止：关掉弹出的视频小窗口，或在命令行按 Ctrl+C

import cv2
import math
import time
import mediapipe as mp
from aero_open_sdk.aero_hand import AeroHand

CAMERA_INDEX = 0        # 如果窗口里没有画面，改成 1 或 2 再试

# ---------- 计算一根手指的弯曲程度（0=伸直，1=完全弯曲） ----------
def finger_curl(pts, a, b, c, d):
    """pts: 21 个关键点坐标。a-b-c-d 是这根手指的四个关节序号。
    用 b 点和 c 点的折角来估计弯曲：伸直时约 180 度，弯死时接近 0 度。"""
    v1 = (pts[b][0] - pts[a][0], pts[b][1] - pts[a][1])
    v2 = (pts[d][0] - pts[c][0], pts[d][1] - pts[c][1])
    n1 = math.hypot(*v1) or 1e-6
    n2 = math.hypot(*v2) or 1e-6
    cosang = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
    cosang = max(-1.0, min(1.0, cosang))
    ang = math.degrees(math.acos(cosang))          # 0(对折)..180(直)
    curl = (180.0 - ang) / 180.0
    return max(0.0, min(1.0, curl))

# 每根手指的四个关键点序号（MediaPipe 的编号）
FINGERS = {
    "index":  (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring":   (13, 14, 15, 16),
    "pinky":  (17, 18, 19, 20),
}
THUMB = (1, 2, 3, 4)

# ---------- 把关键点换算成 16 个关节角度（度） ----------
def landmarks_to_joints(pts):
    def curl(a, b, c, d):
        return finger_curl(pts, a, b, c, d)

    ci = curl(*FINGERS["index"])
    cm = curl(*FINGERS["middle"])
    cr = curl(*FINGERS["ring"])
    cp = curl(*FINGERS["pinky"])
    ct = curl(*THUMB)

    # 拇指张开程度：拇指尖(4)到食指根(5)的距离 / 手掌宽度(5 到 17 的距离)
    d = math.hypot(pts[4][0] - pts[5][0], pts[4][1] - pts[5][1])
    palm = math.hypot(pts[5][0] - pts[17][0], pts[5][1] - pts[17][1]) or 1e-6
    spread = max(0.0, min(1.0, d / palm))

    # 16 个关节角度。数值保守，SDK 会再按关节限位钳一次
    joints = [
        spread * 30.0,          # thumb_cmc_abd  拇指外展
        ct * 55.0,              # thumb_cmc_flex
        ct * 45.0,              # thumb_mcp
        ct * 45.0,              # thumb_ip
        10.0 + ci * 60.0,       # index_mcp_flex
        ci * 85.0,              # index_pip
        ci * 60.0,              # index_dip
        10.0 + cm * 60.0,       # middle_mcp_flex
        cm * 85.0,              # middle_pip
        cm * 60.0,              # middle_dip
        10.0 + cr * 60.0,       # ring_mcp_flex
        cr * 85.0,              # ring_pip
        cr * 60.0,              # ring_dip
        10.0 + cp * 60.0,       # pinky_mcp_flex
        cp * 85.0,              # pinky_pip
        cp * 60.0,              # pinky_dip
    ]
    return joints

# ---------- 主程序 ----------
hand = AeroHand(port="COM10")     # COM 口变了要改这里

mp_hands = mp.solutions.hands
hands = mp_hands.Hands(max_num_hands=1, min_detection_confidence=0.6,
                       min_tracking_confidence=0.5)
mp_draw = mp.solutions.drawing_utils

cam = cv2.VideoCapture(CAMERA_INDEX)
if not cam.isOpened():
    raise SystemExit(f"打不开摄像头 {CAMERA_INDEX}，把脚本开头的 CAMERA_INDEX 改成 1 或 2 再试")

smooth = None                     # 平滑滤波，减少抖动
last_send = 0.0

try:
    while True:
        ok, frame = cam.read()
        if not ok:
            continue
        frame = cv2.flip(frame, 1)                     # 镜像，符合直觉
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = hands.process(rgb)

        if res.multi_hand_landmarks:
            lm = res.multi_hand_landmarks[0].landmark
            pts = [(p.x, p.y) for p in lm]
            target = landmarks_to_joints(pts)
            # 平滑：新读数占 30%，旧值占 70%
            smooth = target if smooth is None else [
                0.3 * t + 0.7 * o for t, o in zip(target, smooth)
            ]
            mp_draw.draw_landmarks(frame, res.multi_hand_landmarks[0],
                                   mp_hands.HAND_CONNECTIONS)
            # 每秒最多发 20 次，避免刷爆串口
            if time.time() - last_send > 0.05:
                hand.set_joint_positions(smooth)
                last_send = time.time()

        cv2.putText(frame, "following" if res.multi_hand_landmarks else "no hand",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow("hand follow (press q to quit)", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
finally:
    cam.release()
    cv2.destroyAllWindows()
    hand.close()
