// 基于关节角度与掌宽比例的轻量规则分类，不是手语识别或训练后的手势分类模型。
const distance = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));
function angle(a, b, c) {
  const u = a.map((v, i) => v - b[i]);
  const v = c.map((n, i) => n - b[i]);
  const length = Math.hypot(...u) * Math.hypot(...v);
  if (length < 1e-10) return 0;
  return Math.acos(Math.max(-1, Math.min(1, u.reduce((s, n, i) => s + n * v[i], 0) / length))) * 180 / Math.PI;
}

export function classifyGesture(landmarks, width = 1, height = 1) {
  if (landmarks?.length !== 21 || !landmarks.every(p => Number.isFinite(p.x) && Number.isFinite(p.y) && (p.z === undefined || Number.isFinite(p.z)))) return '其他手势';
  // x/z 同尺度，修正图像宽高比；不依赖手指朝上，左右手和镜像共用规则。
  const points = landmarks.map(p => [p.x * width, p.y * height, (p.z ?? 0) * width]);
  const palm = distance(points[5], points[17]);
  if (palm < 1e-8 || distance(points[0], points[9]) < 1e-8) return '其他手势';
  if (distance(points[4], points[8]) / palm < 0.28) return '捏合';

  const fingers = [5, 9, 13, 17].map(base => {
    const pip = angle(points[base], points[base + 1], points[base + 2]);
    const dip = angle(points[base + 1], points[base + 2], points[base + 3]);
    const reach = distance(points[base + 3], points[0]) / Math.max(1e-8, distance(points[base + 1], points[0]));
    if (pip > 155 && dip > 150 && reach > 1.12) return 'extended';
    if (pip < 125 || reach < 1.05) return 'curled';
    return 'uncertain';
  });
  const thumbExtended = angle(points[2], points[3], points[4]) > 150 && distance(points[4], points[5]) / palm > 0.6;
  if (fingers.every(f => f === 'extended') && thumbExtended) return '张开';
  if (fingers.every(f => f === 'curled') && !thumbExtended) return '握拳';
  if (fingers[0] === 'extended' && fingers[1] === 'extended' && fingers[2] === 'curled' && fingers[3] === 'curled') return '剪刀手';
  return '其他手势';
}

export class GestureStabilizer {
  constructor(holdMs = 300, maxGapMs = 250) {
    this.holdMs = holdMs;
    this.maxGapMs = maxGapMs;
    this.reset();
  }
  reset() { this.candidate = null; this.since = 0; this.lastTime = null; }
  update(label, now) {
    if (!label) { this.reset(); return null; }
    if (this.lastTime === null || now - this.lastTime > this.maxGapMs || now < this.lastTime || this.candidate !== label) {
      this.candidate = label;
      this.since = now;
    }
    this.lastTime = now;
    return now - this.since >= this.holdMs ? this.candidate : '识别中…';
  }
}
