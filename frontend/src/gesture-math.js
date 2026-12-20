// 手势特征计算 + 7 舵机映射 + One Euro 滤波
// 与 gesture_follow_angle.py 的 landmarks_to_targets / OneEuroFilter 保持逐行等价。

import {
  DEFAULT_CALIBRATION, INVERT_THUMB_FLEX, INVERT_THUMB_ABD, INVERT_THUMB_TENDON,
  PINCH_OPEN, PINCH_CLOSED, PINCH_INDEX_GAIN, PINCH_FLEX_GAIN, PINCH_TENDON_GAIN,
  USE_PINCH_FOR_TENDON, USE_PINCH_FOR_ABD, TEST,
} from './config.js';

const deg = (r) => (r * 180) / Math.PI;
const clamp01 = (v) => Math.max(0, Math.min(1, v));

export class OneEuroFilter {
  constructor(minCutoff = 1.0, beta = 0.01, dCutoff = 1.0) {
    this.minCutoff = minCutoff;
    this.beta = beta;
    this.dCutoff = dCutoff;
    this.xPrev = null;
    this.dxPrev = 0;
    this.tPrev = 0;
  }
  static alpha(cutoff, dt) {
    const tau = 1 / (2 * Math.PI * cutoff);
    return 1 / (1 + tau / dt);
  }
  filter(x, tSec) {
    if (this.xPrev === null) {
      this.xPrev = x;
      this.tPrev = tSec;
      return x;
    }
    const dt = Math.max(1e-6, tSec - this.tPrev);
    const dx = (x - this.xPrev) / dt;
    const aD = OneEuroFilter.alpha(this.dCutoff, dt);
    const dxHat = aD * dx + (1 - aD) * this.dxPrev;
    const cutoff = this.minCutoff + this.beta * Math.abs(dxHat);
    const a = OneEuroFilter.alpha(cutoff, dt);
    this.xPrev = a * x + (1 - a) * this.xPrev;
    this.dxPrev = dxHat;
    this.tPrev = tSec;
    return this.xPrev;
  }
  reset() { this.xPrev = null; this.dxPrev = 0; this.tPrev = 0; }
}

// (b-a) 与 (d-c) 两段方向的夹角 / 180，伸直≈0，弯死≈1（与 Python 版一致）
export function fingerCurl(pts, a, b, c, d) {
  const v1 = [pts[b].x - pts[a].x, pts[b].y - pts[a].y];
  const v2 = [pts[d].x - pts[c].x, pts[d].y - pts[c].y];
  const n1 = Math.hypot(...v1) || 1e-6;
  const n2 = Math.hypot(...v2) || 1e-6;
  const cos = Math.max(-1, Math.min(1, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)));
  return clamp01(deg(Math.acos(cos)) / 180);
}

// a-b 段与 b-c 段的夹角（度）
export function jointAngle(pts, a, b, c) {
  const v1 = [pts[b].x - pts[a].x, pts[b].y - pts[a].y];
  const v2 = [pts[c].x - pts[b].x, pts[c].y - pts[b].y];
  const n1 = Math.hypot(...v1) || 1e-6;
  const n2 = Math.hypot(...v2) || 1e-6;
  const cos = Math.max(-1, Math.min(1, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)));
  return deg(Math.acos(cos));
}

export const FEATURE_RANGES = {
  ci: [0, 1], cm: [0, 1], cr: [0, 1], cp: [0, 1],
  ct: [0, 1], ip: [0, 1], mcp: [0, 1], pinch: [0, 1], pinchRatio: [0, 2],
};

/**
 * 21 点 → 特征 + 7 舵机目标位置
 * @param pts  MediaPipe landmark（x,y ∈ [0,1]，已做水平镜像归一化）
 * @param calibration  7 个 {start,end}
 */
export function landmarksToTargets(pts, calibration = DEFAULT_CALIBRATION) {
  const ci = fingerCurl(pts, 5, 6, 7, 8);
  const cm = fingerCurl(pts, 9, 10, 11, 12);
  const cr = fingerCurl(pts, 13, 14, 15, 16);
  const cp = fingerCurl(pts, 17, 18, 19, 20);
  const ct = fingerCurl(pts, 1, 2, 3, 4);
  const ip = clamp01(jointAngle(pts, 2, 3, 4) / 90);
  const mcp = clamp01(jointAngle(pts, 1, 2, 3) / 70);

  const pDist = Math.hypot(pts[4].x - pts[8].x, pts[4].y - pts[8].y);
  const palmW = Math.hypot(pts[5].x - pts[17].x, pts[5].y - pts[17].y) || 1e-6;
  const pinchRatio = pDist / palmW;
  const pinch = clamp01((PINCH_OPEN - pinchRatio) / Math.max(1e-6, PINCH_OPEN - PINCH_CLOSED));

  const start = (id) => calibration[id]?.start ?? 2048;
  const end = (id) => calibration[id]?.end ?? 2048;
  const mix = (id, v) => Math.round(start(id) + (end(id) - start(id)) * v);
  const inv = (v, flag) => (flag ? 1 - v : v);

  const ciPinch = Math.max(ci, pinch * PINCH_INDEX_GAIN);
  const sig4 = inv(Math.max(ip, pinch * PINCH_FLEX_GAIN), INVERT_THUMB_FLEX);
  const sig5 = inv(USE_PINCH_FOR_ABD ? Math.max(mcp, pinch) : mcp, INVERT_THUMB_ABD);
  const sig6 = inv(USE_PINCH_FOR_TENDON ? Math.max(ct, pinch * PINCH_TENDON_GAIN) : ct, INVERT_THUMB_TENDON);

  const targets = {
    0: mix(0, ciPinch),
    1: mix(1, cm),
    2: mix(2, cr),
    3: mix(3, cp),
    4: TEST.flex ? mix(4, sig4) : start(4),
    5: TEST.abd ? mix(5, sig5) : start(5),
    6: TEST.tendon ? mix(6, sig6) : start(6),
  };
  // 目标归一化进度（0=起点，1=终点），用于可视化
  const progress = {
    0: ciPinch, 1: cm, 2: cr, 3: cp, 4: sig4, 5: sig5, 6: sig6,
  };

  const features = { ci, cm, cr, cp, ct, ip, mcp, pinch, pinchRatio };
  return { features, targets, progress };
}

export function createFilterBank(minCutoff, beta) {
  let f = Array.from({ length: 7 }, () => new OneEuroFilter(minCutoff, beta));
  return {
    apply(targets, tSec) {
      const out = {};
      for (let i = 0; i < 7; i++) out[i] = Math.round(f[i].filter(targets[i], tSec));
      return out;
    },
    reset() { f = Array.from({ length: 7 }, () => new OneEuroFilter(minCutoff, beta)); },
  };
}
