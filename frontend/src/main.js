import {
  SERVO_META, FINGER_CHAINS, HAND_CONNECTIONS, DEFAULT_CALIBRATION,
  SEND_INTERVAL_MS, ONE_EURO_MIN_CUTOFF, ONE_EURO_BETA, COUNTS_PER_DEG,
} from './config.js';
import { landmarksToTargets, createFilterBank } from './gesture-math.js';
import { createHandLandmarker, CameraController, listCameras } from './camera.js';
import { setHandLandmarks, startHand3DLoop, setViewMode } from './hand3d.js';

const state = {
  cameraOn: false,
  trackerOn: true,
  sending: false,
  dryRun: true,
  mirror: true,
  showSkeleton: true,
  calibration: DEFAULT_CALIBRATION.map((c) => ({ ...c })),
  serial: { connected: false, baud: 921600, port: '' },
  lastDetectTs: 0,
  fps: 0,
  frameCount: 0,
  fpsWindowStart: performance.now(),
  handPresent: false,
  lastSend: 0,
  features: { ci: 0, cm: 0, cr: 0, cp: 0, ct: 0, ip: 0, mcp: 0, pinch: 0 },
  smoothed: { 0: 0, 1: 0, 2: 0, 3: 0, 4: 0, 5: 0, 6: 0 },
  raw: { 0: 0, 1: 0, 2: 0, 3: 0, 4: 0, 5: 0, 6: 0 },
  progress: { 0: 0, 1: 0, 2: 0, 3: 0, 4: 0, 5: 0, 6: 0 },
  gesture: '—',
  gestureConfidence: 0,
  history: [],
};

const filterBank = createFilterBank(ONE_EURO_MIN_CUTOFF, ONE_EURO_BETA);

const $ = (sel) => document.querySelector(sel);

function appHTML() {
  return /* html */ `
  <header class="topbar">
    <div class="brand">
      <div class="brand-mark">
        <svg viewBox="0 0 24 24" width="22" height="22"><path fill="currentColor" d="M7 2h2v9H7zm4-1h2v10h-2zm4 1h2v9h-2zM4 11h2v5a5 5 0 005 5h3a6 6 0 006-6v-2h-2v2a4 4 0 01-4 4h-3a3 3 0 01-3-3v-5H4z"/></svg>
      </div>
      <div>
        <div class="brand-title">灵巧手 · 视觉手势跟随控制台</div>
        <div class="brand-sub">Aero Hand Open · MediaPipe 21 关键点 · 7 通道腱驱舵机</div>
      </div>
    </div>
    <div class="top-stats">
      <div class="stat"><span class="stat-label">FPS</span><span class="stat-val" id="stat-fps">--</span></div>
      <div class="stat"><span class="stat-label">状态</span><span class="stat-val badge" id="stat-hand">未检测</span></div>
      <div class="stat"><span class="stat-label">目标手势</span><span class="stat-val" id="stat-gesture">—</span></div>
      <div class="stat"><span class="stat-label">发送频率</span><span class="stat-val" id="stat-send">--</span></div>
    </div>
  </header>

  <main class="layout">
    <section class="panel camera-panel">
      <div class="panel-head">
        <h2><i class="dot dot-cam"></i>摄像头画面</h2>
        <div class="panel-actions">
          <select id="cam-select" class="select" title="选择摄像头"></select>
          <button id="btn-cam" class="btn btn-primary">开启摄像头</button>
          <button id="btn-skeleton" class="btn btn-ghost" title="切换骨架">骨架</button>
        </div>
      </div>
      <div class="camera-stage">
        <video id="video" playsinline muted></video>
        <canvas id="overlay"></canvas>
        <div id="cam-placeholder" class="placeholder">
          <div class="ph-icon">📷</div>
          <div class="ph-title">摄像头未开启</div>
          <div class="ph-desc">点击「开启摄像头」后，在浏览器中完成手部 21 点识别。<br/>所有识别都在本机运行，不上传画面。</div>
        </div>
        <div class="camera-hud">
          <div class="hud-chip" id="hud-state">待机</div>
          <div class="hud-chip mono" id="hud-signal">IP -- · MCP -- · CT -- · PINCH --</div>
        </div>
      </div>
      <div class="camera-foot">
        <div class="mini-feature"><span>IP 远端</span><div class="bar"><i id="bar-ip"></i></div><b id="val-ip">0.00</b></div>
        <div class="mini-feature"><span>MCP 近端</span><div class="bar"><i id="bar-mcp"></i></div><b id="val-mcp">0.00</b></div>
        <div class="mini-feature"><span>CT 整根</span><div class="bar"><i id="bar-ct"></i></div><b id="val-ct">0.00</b></div>
        <div class="mini-feature accent"><span>PINCH 捏合</span><div class="bar"><i id="bar-pinch"></i></div><b id="val-pinch">0.00</b></div>
      </div>
    </section>

    <aside class="panel 3d-panel">
      <div class="panel-head">
        <h2><i class="dot dot-3d"></i>手部 3D 姿态（21 关键点）</h2>
        <div class="panel-actions">
          <select id="hand-select" class="select">
            <option value="auto">自动旋转</option>
            <option value="front">正面</option>
            <option value="side">侧面</option>
            <option value="top">俯视</option>
          </select>
        </div>
      </div>
      <div class="scene-wrap"><canvas id="scene3d"></canvas></div>
      <div class="scene-legend">
        <span><i style="background:#4cc9f0"></i>指数</span>
        <span><i style="background:#7ee787"></i>中指</span>
        <span><i style="background:#c792ea"></i>无名指</span>
        <span><i style="background:#ff8e8e"></i>小指</span>
        <span><i style="background:#f0b356"></i>拇指</span>
      </div>
    </aside>

    <aside class="panel servo-panel">
      <div class="panel-head">
        <h2><i class="dot dot-servo"></i>7 通道舵机映射</h2>
        <div class="panel-actions">
          <button id="btn-reset-filter" class="btn btn-ghost">重置滤波</button>
        </div>
      </div>
      <div class="servo-list" id="servo-list"></div>
      <div class="servo-foot">
        <span>标定来源：</span>
        <button id="btn-cal" class="btn btn-ghost btn-sm">编辑标定</button>
        <span class="muted">发送周期 ${SEND_INTERVAL_MS} ms · One Euro μ=${ONE_EURO_MIN_CUTOFF} β=${ONE_EURO_BETA}</span>
      </div>
    </aside>
  </main>

  <section class="panel serial-panel">
    <div class="panel-head">
      <h2><i class="dot dot-serial"></i>串口 / 输出</h2>
      <div class="panel-actions">
        <label class="chk"><input type="checkbox" id="chk-dryrun" checked/> 模拟输出（不发送）</label>
        <button id="btn-serial" class="btn btn-dark">连接 Web Serial</button>
        <button id="btn-console-toggle" class="btn btn-ghost">清空日志</button>
      </div>
    </div>
    <div class="serial-grid">
      <div class="cmd-box">
        <div class="cmd-title">当前下发指令（921600 bps · ASCII）</div>
        <code id="cmd-line" class="cmd-line">absall 1550,2544,2048,2031,986,3091,1108</code>
        <div class="cmd-meta" id="serial-meta">未连接串口</div>
      </div>
      <div class="log-box" id="log-box"></div>
    </div>
  </section>

  <div class="modal-backdrop" id="cal-modal" hidden>
    <div class="modal">
      <div class="modal-head">
        <h3>编辑舵机标定（start / end 计数）</h3>
        <button class="btn btn-ghost btn-sm" id="btn-cal-close">✕</button>
      </div>
      <div class="cal-table" id="cal-table"></div>
      <div class="modal-foot">
        <button class="btn btn-ghost" id="btn-cal-default">恢复默认</button>
        <button class="btn btn-primary" id="btn-cal-save">保存并应用</button>
      </div>
    </div>
  </div>
  `;
}

function buildServoList() {
  const wrap = $('#servo-list');
  wrap.innerHTML = SERVO_META.map((m) => `
    <div class="servo-card" data-id="${m.id}">
      <div class="servo-id">ID ${m.id}</div>
      <div class="servo-info">
        <div class="servo-name">${m.name}</div>
        <div class="servo-sub">${m.sub}</div>
      </div>
      <div class="servo-track">
        <div class="servo-track-center"></div>
        <div class="servo-fill" id="fill-${m.id}"></div>
        <div class="servo-target" id="target-${m.id}"></div>
      </div>
      <div class="servo-pos">
        <b id="pos-${m.id}">0</b>
        <span id="deg-${m.id}" class="deg">0.0°</span>
      </div>
    </div>`).join('');
}

function initCalTable() {
  const wrap = $('#cal-table');
  wrap.innerHTML = `
    <div class="cal-row cal-header"><span>ID</span><span>名称</span><span>start</span><span>end</span><span>行程°</span></div>
    ${SERVO_META.map((m) => `
      <div class="cal-row" data-id="${m.id}">
        <span class="mono">${m.id}</span>
        <span>${m.name}</span>
        <input type="number" class="input" id="cal-start-${m.id}" value="${state.calibration[m.id].start}"/>
        <input type="number" class="input" id="cal-end-${m.id}" value="${state.calibration[m.id].end}"/>
        <span class="mono" id="cal-span-${m.id}">${((state.calibration[m.id].end - state.calibration[m.id].start) / COUNTS_PER_DEG).toFixed(1)}</span>
      </div>`).join('')}`;
  for (const m of SERVO_META) {
    const s = $(`#cal-start-${m.id}`), e = $(`#cal-end-${m.id}`);
    const upd = () => { $(`#cal-span-${m.id}`).textContent = (((+e.value) - (+s.value)) / COUNTS_PER_DEG).toFixed(1); };
    s.addEventListener('input', upd); e.addEventListener('input', upd);
  }
}

function log(text, cls = '') {
  const box = $('#log-box');
  const line = document.createElement('div');
  line.className = `log-line ${cls}`;
  const t = new Date().toLocaleTimeString('zh-CN', { hour12: false });
  line.innerHTML = `<span class="log-time">${t}</span><span>${text}</span>`;
  box.appendChild(line);
  while (box.children.length > 80) box.removeChild(box.firstChild);
  box.scrollTop = box.scrollHeight;
}

function gestureFromFeatures(f) {
  const curls = [f.ci, f.cm, f.cr, f.cp];
  const extended = curls.filter((c) => c < 0.35).length;
  const curled = curls.filter((c) => c > 0.7).length;
  if (f.pinch > 0.75) return { name: '捏合 · Pinch', color: '#f0b356', conf: f.pinch };
  if (curled === 4) return { name: '握拳 · Fist', color: '#ff6b6b', conf: (curls.reduce((a, b) => a + b, 0) / 4) };
  if (extended === 4) return { name: '张开 · Open Palm', color: '#4cc9f0', conf: 1 - curls.reduce((a, b) => a + b, 0) / 4 };
  if (extended === 1 && f.ci < 0.35) return { name: '指向 · Point', color: '#7ee787', conf: 0.8 };
  if (extended === 2 && f.ci < 0.35 && f.cm < 0.35) return { name: '剪刀 · Peace', color: '#c792ea', conf: 0.8 };
  return { name: '过渡手势', color: '#8a93a6', conf: Math.max(...curls) };
}

async function startCamera() {
  try {
    setBusy('#btn-cam', true, '开启中…');
    const cam = new CameraController($('#video'), $('#overlay'));
    window.__cam?.stop();
    window.__cam = cam;
    const info = await cam.start($('#cam-select').value || undefined);
    state.cameraOn = true;
    $('#cam-placeholder').hidden = true;
    $('#btn-cam').textContent = '关闭摄像头';
    $('#btn-cam').classList.remove('btn-primary');
    $('#btn-cam').classList.add('btn-danger');
    log(`摄像头已开启：${info.label || '默认设备'} (${info.width}×${info.height})`, 'ok');
    await refreshCameras();
    loop();
  } catch (e) {
    log(e.message, 'err');
    alert(e.message);
  } finally {
    setBusy('#btn-cam', false);
  }
}

function stopCamera() {
  window.__cam?.stop();
  state.cameraOn = false;
  $('#cam-placeholder').hidden = false;
  $('#btn-cam').textContent = '开启摄像头';
  $('#btn-cam').classList.add('btn-primary');
  $('#btn-cam').classList.remove('btn-danger');
  $('#hud-state').textContent = '待机';
}

async function refreshCameras() {
  const sel = $('#cam-select');
  const cams = await listCameras();
  if (!cams.length) return;
  const cur = sel.value;
  sel.innerHTML = cams.map((d, i) => `<option value="${d.deviceId}">${escapeHtml(d.label || `摄像头 ${i + 1}`)}</option>`).join('');
  if (cur && cams.some((c) => c.deviceId === cur)) sel.value = cur;
}

function escapeHtml(s) { return s.replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c])); }
function setBusy(sel, busy, label) {
  const el = $(sel); el.disabled = busy;
  if (label) el.textContent = label;
  if (!busy && sel === '#btn-cam' && state.cameraOn) el.textContent = '关闭摄像头';
}

// 主循环
let landmarker = null;
let landmarkerLoading = false;
let lastVideoTime = -1;

async function loop() {
  if (!state.cameraOn || !window.__cam?.running) return;
  const video = $('#video');
  const now = performance.now();

  if (!landmarker) {
    if (!landmarkerLoading) {
      landmarkerLoading = true;
      try {
        landmarker = await createHandLandmarker();
        log('MediaPipe HandLandmarker 已就绪（本地模型）', 'ok');
      } catch (e) {
        log(`模型加载失败：${e.message}`, 'err');
      } finally { landmarkerLoading = false; }
    }
  }

  const canvas = $('#overlay');
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  ctx.save();
  ctx.clearRect(0, 0, W, H);
  if (state.mirror) { ctx.translate(W, 0); ctx.scale(-1, 1); }
  ctx.drawImage(video, 0, 0, W, H);
  ctx.restore();

  let landmarks = null;
  if (landmarker && video.currentTime !== lastVideoTime) {
    lastVideoTime = video.currentTime;
    try {
      const res = landmarker.detectForVideo(video, now);
      if (res.landmarks?.length) landmarks = res.landmarks[0];
    } catch (e) { /* 忽略偶发帧错误 */ }
  }

  if (landmarks) {
    const pts = landmarks.map((p) => ({ x: p.x, y: p.y, z: p.z }));
    const tSec = now / 1000;
    const { features, targets, progress } = landmarksToTargets(pts, state.calibration);
    const smoothed = filterBank.apply(targets, tSec);
    state.features = features;
    state.raw = targets;
    state.smoothed = smoothed;
    state.progress = progress;
    state.handPresent = true;
    state.lastDetectTs = now;

    const g = gestureFromFeatures(features);
    state.gesture = g.name;
    state.gestureColor = g.color;
    state.gestureConfidence = g.conf;

    if (state.showSkeleton) drawSkeleton(ctx, pts, W, H);
    drawPinchLine(ctx, pts, W, H, features.pinch);
    drawFeatureHud(ctx, features, W, H);

    if (state.sending && now - state.lastSend > SEND_INTERVAL_MS) {
      state.lastSend = now;
      sendAbsall(smoothed);
    }
  } else {
    state.handPresent = false;
    setHandLandmarks(null);
    if (now - state.lastDetectTs > 600) {
      state.gesture = '—';
      state.gestureConfidence = 0;
    }
  }

  // 3D 场景
  setHandLandmarks(landmarks);

  // 更新 UI
  updateUI(now);
  requestAnimationFrame(loop);
}

function drawSkeleton(ctx, pts, W, H) {
  const map = (p) => ({ x: p.x * W, y: p.y * H });
  const P = pts.map(map);
  ctx.save();
  ctx.lineCap = 'round';
  for (const [a, b] of HAND_CONNECTIONS) {
    ctx.strokeStyle = 'rgba(76, 201, 240, 0.85)';
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.moveTo(P[a].x, P[a].y); ctx.lineTo(P[b].x, P[b].y); ctx.stroke();
  }
  for (let i = 0; i < P.length; i++) {
    const isTip = [4, 8, 12, 16, 20].includes(i);
    ctx.fillStyle = isTip ? '#ffffff' : '#4cc9f0';
    ctx.beginPath(); ctx.arc(P[i].x, P[i].y, isTip ? 5 : 3, 0, Math.PI * 2); ctx.fill();
  }
  // 标注指尖序号
  ctx.font = '11px ui-monospace, monospace';
  ctx.fillStyle = 'rgba(255,255,255,0.9)';
  for (const i of [4, 8, 12, 16, 20]) {
    ctx.fillText(String(i), P[i].x + 8, P[i].y - 6);
  }
  ctx.restore();
}

function drawPinchLine(ctx, pts, W, H, pinch) {
  const P = (i) => ({ x: pts[i].x * W, y: pts[i].y * H });
  const a = P(4), b = P(8);
  ctx.save();
  ctx.setLineDash([6, 5]);
  ctx.strokeStyle = pinch > 0.5 ? `rgba(240,179,86,${0.4 + pinch * 0.6})` : 'rgba(255,255,255,0.35)';
  ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
  ctx.restore();
}

function drawFeatureHud(ctx, f, W, H) {
  ctx.save();
  const x = 14, y = 14;
  ctx.font = '600 13px ui-monospace, monospace';
  const txt = `IP ${f.ip.toFixed(2)}  MCP ${f.mcp.toFixed(2)}  CT ${f.ct.toFixed(2)}  PINCH ${f.pinch.toFixed(2)}`;
  const tw = ctx.measureText(txt).width;
  ctx.fillStyle = 'rgba(8,12,20,0.62)';
  roundRect(ctx, x - 8, y - 16, tw + 20, 28, 8); ctx.fill();
  ctx.fillStyle = '#ffd166';
  ctx.fillText(txt, x, y + 3);
  ctx.restore();
}

function roundRect(ctx, x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

function updateUI(now) {
  // FPS
  state.frameCount++;
  if (now - state.fpsWindowStart > 500) {
    state.fps = (state.frameCount * 1000) / (now - state.fpsWindowStart);
    state.frameCount = 0;
    state.fpsWindowStart = now;
    $('#stat-fps').textContent = state.fps.toFixed(0);
  }
  const handEl = $('#stat-hand');
  handEl.textContent = state.handPresent ? '已检测到手' : '未检测';
  handEl.className = `stat-val badge ${state.handPresent ? 'badge-ok' : ''}`;
  $('#stat-gesture').textContent = state.gesture;
  $('#stat-gesture').style.color = state.handPresent ? (state.gestureColor || '#e8edf7') : '';
  $('#stat-send').textContent = state.sending ? `${SEND_INTERVAL_MS}ms` : '待机';

  $('#hud-state').textContent = state.handPresent ? `跟随中 · ${state.gesture}` : (state.cameraOn ? '等待手部…' : '待机');
  $('#hud-state').className = `hud-chip ${state.handPresent ? 'ok' : ''}`;
  const f = state.features;
  $('#hud-signal').textContent = `IP ${f.ip.toFixed(2)} · MCP ${f.mcp.toFixed(2)} · CT ${f.ct.toFixed(2)} · PINCH ${f.pinch.toFixed(2)}`;

  // 小特征条
  for (const [k, id] of [['ip', 'ip'], ['mcp', 'mcp'], ['ct', 'ct'], ['pinch', 'pinch']]) {
    $(`#bar-${id}`).style.width = `${Math.max(0, Math.min(1, f[k])) * 100}%`;
    $(`#val-${id}`).textContent = f[k].toFixed(2);
  }

  // 舵机列表
  for (const m of SERVO_META) {
    const cal = state.calibration[m.id];
    const pos = state.smoothed[m.id];
    const prog = state.progress[m.id];
    const p = Math.max(0, Math.min(1, prog));
    $(`#fill-${m.id}`).style.width = `${p * 100}%`;
    $(`#fill-${m.id}`).style.background = FINGER_CHAINS[m.key]?.color || '#4cc9f0';
    $(`#target-${m.id}`).style.left = `${p * 100}%`;
    $(`#pos-${m.id}`).textContent = pos;
    $(`#deg-${m.id}`).textContent = `${((pos - cal.start) / COUNTS_PER_DEG).toFixed(1)}°`;
  }
}

function sendAbsall(smoothed) {
  const line = `absall ${[0,1,2,3,4,5,6].map((i) => smoothed[i]).join(',')}`;
  $('#cmd-line').textContent = line;
  if (state.dryRun || !state.serial.connected) {
    if (state.dryRun) {
      // 模拟输出：低频写日志，不刷屏
      const now = performance.now();
      if (!state._simLog || now - state._simLog > 1000) {
        state._simLog = now;
        log(`[模拟] ${line}`);
      }
    }
    return;
  }
  state.serial.write(line + '\n').catch((e) => log(`串口写入失败：${e.message}`, 'err'));
}

// ---------- Web Serial ----------
class SerialBridge {
  constructor() { this.port = null; this.writer = null; this.connected = false; }
  async connect(baud = 921600) {
    if (!('serial' in navigator)) throw new Error('当前浏览器不支持 Web Serial（请用 Chrome / Edge，并在 HTTPS 或 localhost 下打开）');
    this.port = await navigator.serial.requestPort();
    await this.port.open({ baudRate: baud });
    this.writer = this.port.writable.getWriter();
    this.connected = true;
    // 读循环：打印板子返回
    this._readLoop();
  }
  async _readLoop() {
    const dec = new TextDecoder();
    let buf = '';
    while (this.port?.readable) {
      const reader = this.port.readable.getReader();
      try {
        while (true) {
          const { value, done } = await reader.read();
          if (done) break;
          buf += dec.decode(value, { stream: true });
          const lines = buf.split(/\r?\n/);
          buf = lines.pop() || '';
          for (const l of lines) if (l.trim()) log(`← ${l.trim()}`, 'in');
        }
      } catch (e) {
        log(`串口读取中断：${e.message}`, 'err');
      } finally { reader.releaseLock(); }
    }
  }
  async write(text) {
    if (!this.connected || !this.writer) return;
    await this.writer.write(new TextEncoder().encode(text));
  }
  async disconnect() {
    this.connected = false;
    try { await this.writer?.close(); } catch {}
    try { await this.port?.close(); } catch {}
    this.port = null; this.writer = null;
  }
}
const serialBridge = new SerialBridge();

function bindEvents() {
  $('#btn-cam').addEventListener('click', () => (state.cameraOn ? stopCamera() : startCamera()));
  $('#cam-select').addEventListener('change', () => { if (state.cameraOn) startCamera(); });

  $('#btn-skeleton').addEventListener('click', (e) => {
    state.showSkeleton = !state.showSkeleton;
    e.currentTarget.classList.toggle('active', state.showSkeleton);
  });
  $('#btn-skeleton').classList.add('active');

  $('#btn-reset-filter').addEventListener('click', () => { filterBank.reset(); log('One Euro 滤波器已重置'); });

  $('#chk-dryrun').addEventListener('change', (e) => {
    state.dryRun = e.target.checked;
    log(state.dryRun ? '切换到模拟输出（不写串口）' : '切换到串口输出', 'ok');
  });

  $('#btn-serial').addEventListener('click', async () => {
    try {
      if (serialBridge.connected) {
        await serialBridge.disconnect();
        state.serial.connected = false;
        $('#btn-serial').textContent = '连接 Web Serial';
        $('#btn-serial').classList.replace('btn-dark', 'btn-primary');
        $('#serial-meta').textContent = '未连接串口';
        log('串口已断开');
      } else {
        await serialBridge.connect(921600);
        state.serial.connected = true;
        $('#btn-serial').textContent = '断开串口';
        $('#btn-serial').classList.replace('btn-primary', 'btn-dark');
        $('#serial-meta').textContent = '已连接 · 921600 bps · 换行结尾';
        log('串口已连接 921600 bps', 'ok');
      }
      updateSending();
    } catch (e) {
      log(`串口连接失败：${e.message}`, 'err');
      alert(e.message);
    }
  });

  // 发送开关 = 有手 + (串口已连接 或 模拟模式)
  // 简化：串口已连接且未模拟 → 真实发送；模拟模式只打日志；无连接不发送
  $('#btn-console-toggle').addEventListener('click', () => { $('#log-box').innerHTML = ''; });
  $('#hand-select').addEventListener('change', (e) => setViewMode(e.target.value));

  // 标定弹窗
  $('#btn-cal').addEventListener('click', () => { initCalTable(); $('#cal-modal').hidden = false; });
  $('#btn-cal-close').addEventListener('click', () => { $('#cal-modal').hidden = true; });
  $('#btn-cal-default').addEventListener('click', () => { state.calibration = DEFAULT_CALIBRATION.map((c) => ({ ...c })); initCalTable(); });
  $('#btn-cal-save').addEventListener('click', () => {
    for (const m of SERVO_META) {
      state.calibration[m.id] = {
        start: Math.round(+$(`#cal-start-${m.id}`).value),
        middle: state.calibration[m.id].middle,
        end: Math.round(+$(`#cal-end-${m.id}`).value),
      };
    }
    filterBank.reset();
    $('#cal-modal').hidden = true;
    log('标定已更新（已重置滤波器）', 'ok');
  });
}

function updateSending() {
  // 始终计算并显示指令；真正写串口只在「已连接且未勾选模拟输出」时发生
  state.sending = true;
}

// 启动
function boot() {
  $('#app').innerHTML = appHTML();
  buildServoList();
  bindEvents();
  updateSending();
  refreshCameras();
  log('控制台已启动。默认「模拟输出」，勾掉后可连接 Web Serial（Chrome/Edge）驱动真实 ESP32。');
  navigator.serial?.addEventListener('disconnect', () => {
    if (serialBridge.connected) {
      serialBridge.disconnect();
      state.serial.connected = false;
      log('串口设备已拔出', 'err');
    }
  });
  // 串口未连接 + 未模拟时，不发送，但 UI 仍实时计算

  // resize 3d canvas
  const resize = () => {
    const c = $('#scene3d'); if (!c) return;
    const r = c.parentElement.getBoundingClientRect();
    c.width = Math.max(200, Math.floor(r.width * devicePixelRatio));
    c.height = Math.max(160, Math.floor(r.height * devicePixelRatio));
  };
  window.addEventListener('resize', resize);
  resize();
  startHand3DLoop($('#scene3d'));
}

boot();
