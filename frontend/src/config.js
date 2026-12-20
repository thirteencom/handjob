// 所有常量按原始 Python 脚本（gesture_follow_angle.py / gesture_follow_3d.py）与 angle_test 固件移植。
// 如需对真实机械手调参，改这里即可。

export const SERVO_IDS = [0, 1, 2, 3, 4, 5, 6];

export const SERVO_META = [
  { id: 0, key: 'index',  name: '食指',        sub: 'index tend' },
  { id: 1, key: 'middle', name: '中指',        sub: 'middle tend' },
  { id: 2, key: 'ring',   name: '无名指',      sub: 'ring tend' },
  { id: 3, key: 'pinky',  name: '小指',        sub: 'pinky tend' },
  { id: 4, key: 't_flex', name: '拇指远端 IP', sub: 'thumb flex' },
  { id: 5, key: 't_abd',  name: '拇指近端 MCP', sub: 'thumb abd' },
  { id: 6, key: 't_tend', name: '拇指肌腱',    sub: 'thumb tendon' },
];

// ---------- 捏合归一化（2D 像素距离 / 掌宽） ----------
export const PINCH_OPEN = 1.5;
export const PINCH_CLOSED = 0.2;

// ---------- 捏合时各通道参与强度（参照官方捏食指配比） ----------
export const PINCH_FLEX_GAIN = 0.35;   // ID4 拇指远端
export const PINCH_TENDON_GAIN = 0.25; // ID6 肌腱
export const PINCH_INDEX_GAIN = 0.75;  // ID0 食指
export const USE_PINCH_FOR_TENDON = true;
export const USE_PINCH_FOR_ABD = true;

// ---------- 拇指方向修正（与原始脚本一致：全 False） ----------
export const INVERT_THUMB_FLEX = false;
export const INVERT_THUMB_ABD = false;
export const INVERT_THUMB_TENDON = false;

// ---------- 单舵机测试开关 ----------
export const TEST = { flex: true, abd: true, tendon: true };

// ---------- One Euro 滤波 ----------
export const ONE_EURO_MIN_CUTOFF = 1.0;
export const ONE_EURO_BETA = 0.01;

// ---------- 发送频率 ----------
export const SEND_INTERVAL_MS = 30; // 33 Hz

// ---------- 默认标定（03_实验与数据.md，现场以固件 list 输出为准） ----------
export const DEFAULT_CALIBRATION = [
  { start: 1550, middle: 0, end: -1504 },
  { start: 2544, middle: 0, end: 5681 },
  { start: 2048, middle: 0, end: 4948 },
  { start: 2031, middle: 0, end: 5041 },
  { start: 986,  middle: 0, end: 3376 },
  { start: 3091, middle: 0, end: 4063 },
  { start: 1108, middle: 1830, end: 1942 },
];

export const COUNTS_PER_DEG = 4096 / 360;

// MediaPipe 手部 21 点骨架连线
export const HAND_CONNECTIONS = [
  [0, 1], [1, 2], [2, 3], [3, 4],
  [0, 5], [5, 6], [6, 7], [7, 8],
  [5, 9], [9, 10], [10, 11], [11, 12],
  [9, 13], [13, 14], [14, 15], [15, 16],
  [13, 17], [17, 18], [18, 19], [19, 20],
  [0, 17],
];

export const FINGER_CHAINS = {
  thumb:  { pts: [1, 2, 3, 4],   servo: 4, color: '#f0b356' },
  index:  { pts: [5, 6, 7, 8],   servo: 0, color: '#4cc9f0' },
  middle: { pts: [9, 10, 11, 12], servo: 1, color: '#7ee787' },
  ring:   { pts: [13, 14, 15, 16], servo: 2, color: '#c792ea' },
  pinky:  { pts: [17, 18, 19, 20], servo: 3, color: '#ff8e8e' },
};
