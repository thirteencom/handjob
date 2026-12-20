// 轻量 3D 手部渲染：用 Canvas 2D 做透视投影，不引入 three.js。
// MediaPipe 21 点自带归一化 x,y 与相对深度 z，取手腕(0)为原点做三层旋转即可。

import { HAND_CONNECTIONS, FINGER_CHAINS } from './config.js';

const FINGER_OF_POINT = (() => {
  const m = new Array(21).fill('index');
  for (const [name, f] of Object.entries(FINGER_CHAINS)) for (const i of f.pts) m[i] = name;
  return m;
})();
// 每根手指的连线颜色
const EDGE_COLOR = (() => {
  const map = new Map();
  for (const [a, b] of HAND_CONNECTIONS) {
    const k = `${a}-${b}`;
    const name = a === 0 ? FINGER_OF_POINT[b] : FINGER_OF_POINT[a];
    map.set(k, FINGER_CHAINS[name]?.color || '#4cc9f0');
  }
  return map;
})();

let angle = 0;
let lastTs = 0;
let mode = 'auto';
let smoothed = null; // 21×3 单位向量
let latestLandmarks = null;
let loopCanvas = null;
let loopRunning = false;

export function setHandLandmarks(lm) { latestLandmarks = lm; }

export function startHand3DLoop(canvas) {
  loopCanvas = canvas;
  if (loopRunning) return;
  loopRunning = true;
  const tick = () => {
    if (!loopCanvas) { loopRunning = false; return; }
    renderHand3D(loopCanvas, latestLandmarks, '#4cc9f0');
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);
}

export function renderHand3D(canvas, landmarks, accent = '#4cc9f0') {
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const ts = performance.now();
  const dt = Math.min(0.05, (ts - lastTs) / 1000 || 0.016);
  lastTs = ts;
  angle += dt * 0.6;

  // 背景
  ctx.clearRect(0, 0, W, H);
  const bg = ctx.createRadialGradient(W * 0.5, H * 0.45, 10, W * 0.5, H * 0.5, Math.max(W, H) * 0.7);
  bg.addColorStop(0, 'rgba(28, 40, 64, 0.9)');
  bg.addColorStop(1, 'rgba(10, 14, 24, 0.95)');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, W, H);

  // 地面网格
  drawGrid(ctx, W, H);

  if (!landmarks) {
    ctx.fillStyle = 'rgba(160,172,196,0.75)';
    ctx.font = `${13 * dpr}px ui-sans-serif, system-ui`;
    ctx.textAlign = 'center';
    ctx.fillText('等待手部进入画面…', W / 2, H / 2 + 4 * dpr);
    ctx.textAlign = 'start';
    return;
  }

  // 归一化：手腕为原点，y 向下翻转为向上（3D 空间）
  const raw = landmarks.map((p) => [p.x, p.y, p.z ?? 0]);
  const wrist = raw[0];
  let pts = raw.map(([x, y, z]) => [x - wrist[0], -(y - wrist[1]), z - wrist[2]]);
  // 尺度：手掌跨度归一
  const scale0 = Math.max(0.05, Math.hypot(pts[9][0], pts[9][1]));
  pts = pts.map(([x, y, z]) => [x / scale0, y / scale0, (z / scale0) * 0.9]);

  // 时间平滑
  if (!smoothed) smoothed = pts.map((p) => [...p]);
  else smoothed = smoothed.map((s, i) => s.map((v, k) => v * 0.55 + pts[i][k] * 0.45));

  // 旋转（绕 Y 轴 + 轻微 X 倾角）
  const ry = mode === 'auto' ? angle : mode === 'side' ? Math.PI / 2 : 0;
  const rx = mode === 'top' ? -Math.PI / 2 + 0.25 : 0.28;
  const rot = smoothed.map(([x, y, z]) => {
    // Y 轴旋转
    let X = x * Math.cos(ry) + z * Math.sin(ry);
    let Z = -x * Math.sin(ry) + z * Math.cos(ry);
    let Y = y;
    // X 轴旋转
    const Y2 = Y * Math.cos(rx) - Z * Math.sin(rx);
    const Z2 = Y * Math.sin(rx) + Z * Math.cos(rx);
    return [X, Y2, Z2];
  });

  // 投影
  const f = 3.2; // 焦距
  const cx = W / 2, cy = H / 2 + 26 * dpr;
  const S = Math.min(W, H) * 0.40;
  const proj = rot.map(([x, y, z]) => {
    const pz = z + 6; // 相机距离
    const k = (f / pz) * S;
    return { x: cx + x * k, y: cy - y * k, z, pz };
  });

  // 连线（按深度排序，远的先画）
  const edges = HAND_CONNECTIONS.map(([a, b]) => ({ a, b, z: (proj[a].z + proj[b].z) / 2 }))
    .sort((p, q) => p.z - q.z);
  for (const e of edges) {
    const A = proj[e.a], B = proj[e.b];
    const depth = Math.max(0.35, Math.min(1, 1 - ((A.z + B.z) / 2) * 0.35));
    ctx.strokeStyle = EDGE_COLOR.get(`${e.a}-${e.b}`) || accent;
    ctx.globalAlpha = depth;
    ctx.lineWidth = (e.a === 0 || e.b === 0 ? 4 : 3) * dpr;
    ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(A.x, A.y); ctx.lineTo(B.x, B.y); ctx.stroke();
  }
  ctx.globalAlpha = 1;

  // 关键点
  const order = proj.map((p, i) => ({ i, z: p.z })).sort((a, b) => a.z - b.z);
  for (const { i } of order) {
    const P = proj[i];
    const isTip = [4, 8, 12, 16, 20].includes(i);
    const depth = Math.max(0.45, Math.min(1.15, 1 - P.z * 0.35));
    const r = (isTip ? 6 : 4) * dpr * depth;
    ctx.fillStyle = isTip ? '#ffffff' : (FINGER_CHAINS[FINGER_OF_POINT[i]]?.color || accent);
    ctx.globalAlpha = Math.min(1, depth);
    ctx.beginPath(); ctx.arc(P.x, P.y, r, 0, Math.PI * 2); ctx.fill();
    if (isTip) {
      ctx.strokeStyle = 'rgba(10,14,24,0.9)';
      ctx.lineWidth = 2 * dpr;
      ctx.stroke();
    }
  }
  ctx.globalAlpha = 1;

  // 捏合指示（4-8 距离）
  const a = proj[4], b = proj[8];
  ctx.save();
  ctx.setLineDash([5 * dpr, 4 * dpr]);
  ctx.strokeStyle = 'rgba(240,179,86,0.8)';
  ctx.lineWidth = 1.5 * dpr;
  ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
  ctx.restore();

  // 角标
  ctx.fillStyle = 'rgba(160,172,196,0.75)';
  ctx.font = `${11 * dpr}px ui-monospace, monospace`;
  ctx.fillText('21 landmarks · z-depth from MediaPipe', 12 * dpr, H - 12 * dpr);
}

function drawGrid(ctx, W, H) {
  const horizon = H * 0.64;
  ctx.save();
  ctx.strokeStyle = 'rgba(90, 120, 170, 0.16)';
  ctx.lineWidth = 1;
  for (let i = 1; i <= 6; i++) {
    const y = horizon + (H - horizon) * ((i / 6) ** 1.8);
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  }
  for (let i = -5; i <= 5; i++) {
    const x = W / 2 + i * (W * 0.09);
    ctx.beginPath(); ctx.moveTo(W / 2 + i * (W * 0.02), horizon); ctx.lineTo(x * 1.25 - W * 0.12, H); ctx.stroke();
  }
  ctx.restore();
}

export function setViewMode(m) { mode = m; }

