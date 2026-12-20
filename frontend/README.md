# 灵巧手 · 视觉手势跟随控制台（前端）

纯前端页面，在浏览器里用摄像头 + MediaPipe HandLandmarker 做 21 点手势识别，
并按 `gesture_follow_angle.py` 的同一套公式映射到 7 路舵机（Aero Hand Open）。

![界面](docs/screenshot.png)

## 运行

```bash
cd frontend
npm install
npm run dev        # http://localhost:5173
# 或打包静态文件
npm run build && npm run preview
```

> 摄像头需要 `localhost` 或 HTTPS；建议用 Chrome / Edge。
> 模型与 WASM 已放在 `public/`（`hand_landmarker.task` 7.8MB + wasm 18MB），不依赖外网 CDN，可离线。

## 页面模块

| 模块 | 说明 |
|---|---|
| 摄像头画面 | `getUserMedia` 实时画面 + 叠加 21 点骨架、指尖编号、捏合虚线、顶部特征条；可切换摄像头设备、开关骨架（见 `src/main.js` / `src/camera.js`） |
| 特征条 | IP 远端 / MCP 近端 / CT 整根 / PINCH 捏合 实时数值与进度条（与原脚本视频窗口一致） |
| 手部 3D 姿态 | 不引 three.js，用 Canvas 2D 透视投影把 21 点（含 z 深度）做成可旋转的 3D 骨架，支持自动旋转 / 正面 / 侧面 / 俯视（`src/hand3d.js`） |
| 7 通道舵机映射 | ID0–6 每个通道显示 start→end 行程进度条、平滑后目标 counts、相对起点角度；One Euro 滤波、可重置（`src/gesture-math.js`） |
| 标定编辑 | 弹窗修改每路 start/end（默认取 `docs/03_实验与数据.md` 的标定值），保存即生效 |
| 串口 / 输出 | 当前 `absall p0,...,p6` 指令实时预览；默认「模拟输出」只打日志；取消勾选后可用 **Web Serial**（Chrome/Edge，921600 bps）直连 ESP32 真机并打印板子回传 |

## 算法（与 Python 版逐行等价）

见 `src/gesture-math.js`、`src/config.js`，常量全部可调：

- 四指弯曲度 `finger_curl`（(b-a) 与 (d-c) 夹角 /180）、拇指 `joint_angle`（IP/90°、MCP/70°）
- 捏合 `pinch = clamp((PINCH_OPEN − |P4−P8|/掌宽) / (PINCH_OPEN − PINCH_CLOSED))`，`PINCH_OPEN=1.5, PINCH_CLOSED=0.2`
- 映射：`0=食指 max(ci, pinch×0.75)`；`4=max(ip, pinch×0.35)`；`5=max(mcp, pinch)`；`6=max(ct, pinch×0.25)`；`1/2/3=各指弯曲度`；再 `mix(start, end, 0..1)`
- One Euro 滤波 `MIN_CUTOFF=1.0, BETA=0.01`，每路独立；`SEND_INTERVAL=30ms`（33Hz）

## 文件

```
frontend/
├── index.html
├── src/
│   ├── main.js          页面结构、主循环、UI、Web Serial
│   ├── camera.js        摄像头 + HandLandmarker 加载（本地 wasm/模型）
│   ├── gesture-math.js  finger_curl / joint_angle / pinch / 映射 / One Euro
│   ├── hand3d.js        Canvas 2D 透视投影 3D 手部骨架
│   ├── config.js        常量、默认标定、骨架连线
│   └── style.css
└── public/
    ├── models/hand_landmarker.task
    └── vendor/wasm/...
```

## 注意

- 浏览器 MediaPipe 的 21 点是归一化坐标，`z` 为相对深度；3D 视图是按此做的近似透视，不是真实相机反投影（真实 RGB-D 3D 仍在 `../gesture_follow/hand_3d.py`）。
- 页面默认只模拟，不会驱动真机；接真机前确认串口号、断电圈数、旁边有急停手段，参考仓库根 `README.md` 的安全红线。
