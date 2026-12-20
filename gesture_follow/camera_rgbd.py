# -*- coding: utf-8 -*-
"""
M1：Gemini 2 RGB-D 采集模块

功能：
1. 同时打开彩色 + 深度，硬件 D2C 把深度对齐到彩色分辨率
2. 对外提供对齐后的 BGR 彩色图、uint16 深度图（单位 mm）
3. 提供彩色相机内参，供 M2 把 MediaPipe 2D 关键点反投影成 3D
4. 实时预览：彩色 | 深度伪彩色，鼠标点击读深度，S 保存快照

用法：
    python camera_rgbd.py              # 实时预览，q 退出，s 保存
    python camera_rgbd.py --headless 30  # 无窗口抓 30 帧自检
"""
import argparse
import os
import time

import cv2
import numpy as np
import pyorbbecsdk as ob

COLOR_W, COLOR_H, FPS = 1280, 720, 30
DEPTH_MIN_MM, DEPTH_MAX_MM = 200, 2000


def _fmt_name(fmt):
    return fmt.name


class Gemini2Camera:
    """Gemini 2 彩色 + 深度（D2C 对齐到彩色）"""

    def __init__(self, width=COLOR_W, height=COLOR_H, fps=FPS):
        self.width = width
        self.height = height
        self.fps = fps
        self.pipeline = None
        self.intrinsics = None   # 彩色相机内参，对齐后的深度图共用
        self.align_mode = None
        self.depth_scale = None  # mm / count

    def start(self):
        ctx = ob.Context()
        devs = ctx.query_devices()
        if devs.get_count() == 0:
            raise RuntimeError("未检测到 Orbbec 相机，请检查 USB 连接")
        self.device_name = devs.get_device_name_by_index(0)
        self.serial = devs.get_device_serial_number_by_index(0)
        device = devs.get_device_by_index(0)

        self.pipeline = ob.Pipeline(device)
        color_p = self._pick_profile(ob.OBSensorType.COLOR_SENSOR,
                                     (ob.OBFormat.MJPG, ob.OBFormat.RGB, ob.OBFormat.BGR,
                                      ob.OBFormat.YUYV, ob.OBFormat.UYVY))
        depth_p = self._pick_profile(ob.OBSensorType.DEPTH_SENSOR,
                                     (ob.OBFormat.Y16, ob.OBFormat.Y14))
        if color_p is None or depth_p is None:
            raise RuntimeError("找不到可用的彩色/深度分辨率配置")

        cfg = ob.Config()
        cfg.enable_stream(color_p)
        cfg.enable_stream(depth_p)

        last_err = None
        for mode in (ob.OBAlignMode.HW_MODE, ob.OBAlignMode.SW_MODE):
            try:
                cfg.set_align_mode(mode)
                self.pipeline.start(cfg)
                self.align_mode = mode.name
                break
            except Exception as e:
                last_err = e
                self.pipeline.stop()
        if self.align_mode is None:
            raise RuntimeError("深度对齐启动失败: %s" % last_err)

        cam = self.pipeline.get_camera_param()
        ri = cam.rgb_intrinsic   # 深度已对齐到彩色，反投影统一用这组内参
        self.intrinsics = {
            "fx": ri.fx, "fy": ri.fy, "cx": ri.cx, "cy": ri.cy,
            "width": ri.width, "height": ri.height,
        }
        print("相机: %s | SN: %s" % (self.device_name, self.serial))
        print("对齐模式: %s" % self.align_mode)
        print("彩色内参: fx=%.2f fy=%.2f cx=%.2f cy=%.2f (%dx%d)" % (
            ri.fx, ri.fy, ri.cx, ri.cy, ri.width, ri.height))

    def _pick_profile(self, sensor, allow_formats):
        pl = self.pipeline.get_stream_profile_list(sensor)
        best = None
        for i in range(pl.get_count()):
            p = pl.get_stream_profile_by_index(i)
            if not p.is_video_stream_profile():
                continue
            v = p.as_video_stream_profile()
            if v.get_format() not in allow_formats:
                continue
            if (v.get_width(), v.get_height(), v.get_fps()) == (self.width, self.height, self.fps):
                return v
            if best is None:
                best = v
        return best

    def get_frames(self, timeout_ms=1000):
        """返回 (color_bgr, depth_mm)；失败返回 None"""
        fs = self.pipeline.wait_for_frames(timeout_ms)
        if fs is None:
            return None
        color_f = fs.get_color_frame()
        depth_f = fs.get_depth_frame()
        if color_f is None or depth_f is None:
            return None
        color = self._color_to_bgr(color_f)
        depth = self._depth_to_mm(depth_f)
        if color is None or depth is None:
            return None
        if color.shape[1] != depth.shape[1] or color.shape[0] != depth.shape[0]:
            depth = cv2.resize(depth, (color.shape[1], color.shape[0]),
                               interpolation=cv2.INTER_NEAREST)
        self.depth_scale = depth_f.get_depth_scale()
        return color, depth

    @staticmethod
    def _color_to_bgr(frame):
        w, h = frame.get_width(), frame.get_height()
        data = np.frombuffer(frame.get_data(), dtype=np.uint8)
        fmt = frame.get_format()
        if fmt == ob.OBFormat.MJPG:
            return cv2.imdecode(data, cv2.IMREAD_COLOR)
        if fmt == ob.OBFormat.RGB:
            return data.reshape(h, w, 3)[:, :, ::-1].copy()
        if fmt == ob.OBFormat.BGR:
            return data.reshape(h, w, 3).copy()
        if fmt in (ob.OBFormat.YUYV, ob.OBFormat.YUY2):
            return cv2.cvtColor(data.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUYV)
        return None

    @staticmethod
    def _depth_to_mm(frame):
        w, h = frame.get_width(), frame.get_height()
        data = np.frombuffer(frame.get_data(), dtype=np.uint16)
        scale = frame.get_depth_scale()
        return (data.reshape(h, w).astype(np.float32) * scale).astype(np.uint16)

    def stop(self):
        if self.pipeline is not None:
            try:
                self.pipeline.stop()
            except Exception:
                pass


def depth_visualize(depth_mm):
    d = np.clip(depth_mm.astype(np.float32), DEPTH_MIN_MM, DEPTH_MAX_MM)
    d = (d - DEPTH_MIN_MM) / (DEPTH_MAX_MM - DEPTH_MIN_MM) * 255.0
    return cv2.applyColorMap(d.astype(np.uint8), cv2.COLORMAP_JET)


def headless(cam, n):
    ok = 0
    t0 = time.time()
    while ok < n:
        r = cam.get_frames()
        if r is None:
            continue
        color, depth = r
        valid = depth[depth > 0]
        ok += 1
        if ok in (1, n):
            print("帧 %d: color=%s depth=%s 有效深度=%.1f%% 中位深度=%.0f mm" % (
                ok, color.shape, depth.shape, valid.size / depth.size * 100,
                float(np.median(valid)) if valid.size else -1))
    dt = time.time() - t0
    print("共 %d 帧 / %.2f s = %.1f fps" % (ok, dt, ok / dt))
    cam.stop()


def preview(cam):
    win = "Gemini2 RGB-D (q=quit, s=snapshot)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 360)

    state = {"depth": None, "color": None, "click": None}

    def on_mouse(event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or state["depth"] is None:
            return
        h, w = state["depth"].shape
        # combo 由左右两张 640x360 拼成；先判断点到的是哪半边
        panel = 0 if x < 640 else 1
        cx = x if panel == 0 else x - 640
        if not (0 <= cx < 640 and 0 <= y < 360):
            return
        # combo 是原图的一半分辨率，映射回 1280x720
        px, py = int(cx * w / 640), int(y * h / 360)
        patch = state["depth"][max(0, py - 3):py + 4, max(0, px - 3):px + 4]
        vals = patch[(patch >= 200) & (patch <= 3000)]
        z = int(np.median(vals)) if vals.size else -1
        state["click"] = (x, y, px, py, z, panel)
        print("点击窗口(%d,%d) %s -> 图像(%d,%d) 7x7有效=%d 深度中值=%s mm" % (
            x, y, "彩色" if panel == 0 else "深度", px, py, vals.size,
            z if z > 0 else "无效"))

    cv2.setMouseCallback(win, on_mouse)

    fps_t, fps_n, fps_show = time.time(), 0, 0.0
    while True:
        r = cam.get_frames()
        if r is None:
            continue
        color, depth = r
        state["color"], state["depth"] = color, depth

        vis = depth_visualize(depth)
        invalid = (depth < DEPTH_MIN_MM) | (depth > 3000)
        vis[invalid] = (0, 0, 0)
        overlay = color.copy()
        ok = ~invalid
        overlay[ok] = cv2.addWeighted(color[ok], 0.55, vis[ok], 0.45, 0)
        overlay[~ok] = (overlay[~ok] * 0.35).astype(np.uint8)  # 无深度区域压暗
        cv2.putText(overlay, "color | depth overlay", (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.putText(vis, "depth %.0f-%.0f mm (black=invalid)" % (DEPTH_MIN_MM, DEPTH_MAX_MM),
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        left = cv2.resize(overlay, (640, 360))
        right = cv2.resize(vis, (640, 360))

        combo = np.hstack([left, right])
        if state["click"] is not None:
            x, y, px, py, z, panel = state["click"]
            cv2.drawMarker(combo, (x, y), (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
            other_x = x + 640 if panel == 0 else x - 640
            cv2.drawMarker(combo, (other_x, y), (0, 255, 255), cv2.MARKER_CROSS, 24, 1)
            cv2.putText(combo, "px(%d,%d)  %s mm" % (px, py, z if z > 0 else "invalid"),
                        (10, 330), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        fps_n += 1
        if fps_n >= 10:
            now = time.time()
            fps_show = fps_n / (now - fps_t)
            fps_t, fps_n = now, 0
        cv2.putText(combo, "%.1f fps | %s" % (fps_show, cam.align_mode),
                    (10, 350), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow(win, combo)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s"):
            out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "rgbd_snapshots", time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(out, exist_ok=True)
            cv2.imwrite(os.path.join(out, "color.png"), color)
            cv2.imwrite(os.path.join(out, "depth_vis.png"), vis)
            np.save(os.path.join(out, "depth_mm.npy"), depth)
            print("已保存:", out)
    cv2.destroyAllWindows()
    cam.stop()


def _set_dpi_aware():
    """Windows 高 DPI 下让窗口坐标与图像像素 1:1，避免点击采样偏移"""
    if os.name != "nt":
        return
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", type=int, default=0, help="无窗口抓 N 帧自检")
    args = ap.parse_args()

    _set_dpi_aware()

    cam = Gemini2Camera()
    cam.start()
    if args.headless:
        headless(cam, args.headless)
    else:
        preview(cam)


if __name__ == "__main__":
    main()
