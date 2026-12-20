"""网页适配层：复用 gesture_follow_3d 的多指捏合、映射、滤波和死区参数。
导入本文件不会打开摄像头或串口；不调用旧 CLI main()。
"""
import math
import time
import gesture_follow_3d as mapping


class RGBDSource:
    def __init__(self):
        self.cam = None
        self.hands = None

    def start(self):
        try:
            import cv2
            import mediapipe as mp
            from camera_rgbd import Gemini2Camera
            from hand_3d import lift_landmarks, compute_features
        except ImportError as exc:
            raise RuntimeError("缺少 Python 视觉依赖：%s。请按 frontend/README.md 安装 Python 3.12 环境。" % exc) from exc
        self.cv2 = cv2
        self.lift = lift_landmarks
        self.features = compute_features
        self.cam = Gemini2Camera()
        try:
            self.cam.start()
            self.hands = mp.solutions.hands.Hands(
                max_num_hands=1, min_detection_confidence=0.6,
                min_tracking_confidence=0.5)
        except Exception:
            self.close()
            raise
        self.reset()

    def reset(self):
        mapping.reset_mapping()
        self.filters = [mapping.OneEuroFilter(mapping.ONE_EURO_MIN_CUTOFF, mapping.ONE_EURO_BETA) for _ in range(7)]
        self.previous = [None] * 7

    def read(self, calibration):
        frames = self.cam.get_frames(200)
        if frames is None:
            return None
        cv2 = self.cv2
        captured_at = time.monotonic()
        color, depth = frames
        color, depth = cv2.flip(color, 1), cv2.flip(depth, 1)
        h, w = color.shape[:2]
        result = self.hands.process(cv2.cvtColor(color, cv2.COLOR_BGR2RGB))
        landmarks, targets, features = [], None, {}
        if result.multi_hand_landmarks:
            hand = result.multi_hand_landmarks[0].landmark
            landmarks = [{"x": float(p.x), "y": float(p.y), "z": float(p.z)} for p in hand]
            pts = [(p.x, p.y) for p in hand]
            pixels = [(min(max(int(p.x*w), 0), w-1), min(max(int(p.y*h), 0), h-1)) for p in hand]
            palm = math.hypot(pts[5][0]-pts[17][0], pts[5][1]-pts[17][1]) or 1e-6
            points3, direct = self.lift(pixels, depth, self.cam.intrinsics)
            f = self.features(points3, pixels, w, direct)
            pinches, sources = {}, {}
            for name, tip in mapping.FINGER_TIPS.items():
                valid = f['pinch_valid_by_finger'][name]
                ratio = f['pinch_ratio3_by_finger'][name] if valid else math.hypot(pts[4][0]-pts[tip][0], pts[4][1]-pts[tip][1])/palm
                p = mapping.pinch_from_ratio(ratio, mapping.PINCH_OPEN_BY_FINGER[name], mapping.PINCH_CLOSED_BY_FINGER[name])
                pinches[name] = mapping.median_pinch(name, p)
                sources[name] = '3d' if valid else '2d(fallback)'
            # 没有现场标定时只显示识别信号，不把 2048 的默认值伪装为目标。
            mapping.saved = calibration or {}
            raw = mapping.landmarks_to_targets(pts, pinches)
            if calibration:
                for i in range(7):
                    value = round(self.filters[i](raw[i]))
                    if raw[i] == calibration[i]['end'] and abs(value-raw[i]) < mapping.TARGET_DEADBAND:
                        value = raw[i]
                    if self.previous[i] is None or abs(value-self.previous[i]) >= mapping.TARGET_DEADBAND or value == raw[i] == calibration[i]['end']:
                        self.previous[i] = value
                targets = list(self.previous)
            features = {"pinches": pinches, "sources": sources,
                        "ip": mapping.DEBUG['ip'], "mcp": mapping.DEBUG['mcp'], "ct": mapping.DEBUG['ct']}
        else:
            self.reset()
        ok, jpeg = cv2.imencode('.jpg', color, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if not ok:
            raise RuntimeError('相机画面编码失败')
        return {"jpeg": jpeg.tobytes(), "width": w, "height": h,
                "landmarks": landmarks, "targets": targets, "features": features, "captured_at": captured_at}

    def close(self):
        if self.hands is not None:
            self.hands.close()
            self.hands = None
        if self.cam is not None:
            self.cam.stop()
            self.cam = None


class DemoSource:
    """明确标记的测试画面，不访问相机/串口，不提供运动目标。"""
    def start(self):
        import cv2
        import numpy as np
        self.cv2, self.np = cv2, np

    def reset(self):
        pass

    def read(self, calibration):
        time.sleep(.06)
        image = self.np.full((480, 848, 3), (30, 36, 32), dtype=self.np.uint8)
        self.cv2.putText(image, 'DEMO - NO CAMERA / NO MOTION', (50, 225), self.cv2.FONT_HERSHEY_SIMPLEX, .8, (80, 190, 245), 2)
        self.cv2.putText(image, time.strftime('%H:%M:%S'), (50, 275), self.cv2.FONT_HERSHEY_SIMPLEX, .7, (170, 190, 175), 1)
        ok, jpeg = self.cv2.imencode('.jpg', image)
        if not ok:
            raise RuntimeError('演示画面编码失败')
        return {"jpeg": jpeg.tobytes(), "width": 848, "height": 480,
                "landmarks": [], "targets": None, "features": {}}

    def close(self):
        pass
