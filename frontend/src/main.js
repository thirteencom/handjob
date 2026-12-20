import { classifyGesture, GestureStabilizer } from './gestures.js';

const cameraIcon = `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" aria-hidden="true"><rect x="3" y="6" width="18" height="14" rx="3"/><path d="m8 6 1-3h6l1 3"/><circle cx="12" cy="13" r="3.5"/></svg>`;
document.querySelector('#app').innerHTML = `
  <main>
    <header>
      <div><h1>灵巧手视觉跟随</h1><p>Python 负责相机、识别和映射，网页负责显示与操作</p></div>
      <span class="privacy">仅本机通信 · 不上传画面</span>
    </header>
    <section aria-label="灵巧手视觉跟随">
      <div class="toolbar">
        <div class="status" role="status" aria-live="polite"><i></i><span id="status">正在连接 Python 服务…</span></div>
        <div class="controls">
          <button id="skeleton" class="secondary" type="button" aria-pressed="true">骨架：开</button>
          <button id="fullscreen" class="secondary" type="button">全屏</button>
          <button id="vision" type="button" disabled>开启视觉</button>
        </div>
      </div>
      <div class="viewer" style="--camera-ratio:1.77777778">
        <div class="image-plane"><img id="video" alt="Python 摄像头实时画面" hidden/><canvas id="overlay" aria-hidden="true"></canvas></div>
        <div id="placeholder">${cameraIcon}<h2>开启视觉，查看识别画面</h2><p>Gemini 2 相机由 Python 独占，网页不再重复打开摄像头</p></div>
        <span id="result" role="status" aria-live="polite" hidden></span>
        <span id="demo" hidden>演示画面 · 不是真实相机 · 禁止运动</span>
      </div>
      <div class="hardware">
        <div class="connection">
          <span id="serial-state">串口未连接</span>
          <label class="sr-only" for="port">主控串口</label><input id="port" list="ports" placeholder="如 COM19" maxlength="6" aria-label="主控串口"/><datalist id="ports"></datalist>
          <button id="connect" class="secondary" type="button" disabled>连接灵巧手</button>
        </div>
        <div class="motion-controls">
          <label>tor <input id="torque" type="number" min="1" max="1023" placeholder="原脚本默认值" title="原脚本默认 300，可修改；原始参数，不是牛顿" aria-label="tor 参数"/></label>
          <label>spd <input id="speed" type="number" min="100" max="32767" placeholder="原脚本默认值" title="原脚本默认 800，可修改" aria-label="spd 参数"/></label>
          <button id="follow" type="button" disabled>启动跟随</button>
          <button id="stop" class="stop-motion" type="button" disabled>停止下发</button>
        </div>
      </div>
      <footer><span id="notice">默认不运动；停止下发不关断扭矩，不是硬件急停。</span><span>骨架可隐藏 · Esc 退出全屏</span></footer>
      <p id="message" role="alert" hidden></p>
    </section>
    <p class="hint">使用原脚本的滤波与目标下发，无额外 20-count 限步。相机和串口连接在 Python 所在电脑上。</p>
  </main>`;

const $ = s => document.querySelector(s);
const image = $('#video');
const canvas = $('#overlay');
const ctx = canvas.getContext('2d');
const viewer = $('.viewer');
const section = $('section');
const gesture = new GestureStabilizer();
const clientId = crypto.randomUUID();
let token = '';
let state = null;
let busy = false;
let skeleton = true;
let sequence = -1;
let parametersInitialized = false;
let stopped = false;
let pollingTimer, heartbeatTimer;
const chains = [[0,1,2,3,4],[0,5,6,7,8],[5,9,10,11,12],[9,13,14,15,16],[13,17,18,19,20],[0,17]];

function error(text = '') { $('#message').textContent = text; $('#message').hidden = !text; }
function status(text, live = false) { $('#status').textContent = text; $('.status').classList.toggle('live', live); }

async function request(path, body) {
  const response = await fetch(path, {
    method: body ? 'POST' : 'GET', cache: 'no-store',
    headers: { 'X-Client-Id': clientId, ...(body ? { 'Content-Type': 'application/json', 'X-Control-Token': token } : {}) },
    ...(body ? { body: JSON.stringify({ ...body, client_id: clientId }) } : {}),
    signal: AbortSignal.timeout(body ? 12000 : 4000),
  });
  if (!(response.headers.get('content-type') || '').includes('application/json')) throw new Error('请通过 Python 服务的 http://127.0.0.1:8765/ 打开网页，而不是单独打开 Vite 地址。');
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || `请求失败 ${response.status}`);
  return data;
}

function updateControls() {
  const online = !!state;
  const own = online && state.can_control;
  const motion = own && state.allow_motion && !state.demo;
  $('#vision').disabled = !own || busy;
  $('#vision').textContent = busy ? '操作中…' : state?.vision === 'on' ? '关闭视觉' : '开启视觉';
  $('#connect').disabled = !motion || busy;
  $('#connect').textContent = state?.connected ? '断开灵巧手' : '连接灵巧手';
  $('#port').disabled = !motion || busy || state.connected;
  $('#torque').disabled = !motion || busy || state.following;
  $('#speed').disabled = !motion || busy || state.following;
  $('#follow').disabled = !motion || busy || !state.connected || state.vision !== 'on' || state.following;
  // 停止不受普通操作的 busy 状态限制。
  $('#stop').disabled = !own;
  $('#serial-state').textContent = state?.connected ? `${state.port} 已连接` : '串口未连接';
  if (!online) return;
  $('#demo').hidden = !state.demo;
  $('#notice').textContent = !own ? '另一个网页正在操作此服务，本页仅显示画面。'
    : !state.allow_motion ? (state.demo ? '当前为演示模式：不连接相机和串口。' : '仅视觉模式：确认硬件后用 --allow-motion 重启 Python，才开放真机入口。')
    : state.notice;
}

async function control(action, extras = {}) {
  busy = true;
  error();
  updateControls();
  try { await request('/api/control', { action, ...extras }); }
  catch (e) { error(e.message); }
  finally { busy = false; updateControls(); }
}

function draw(points) {
  const at = i => [points[i].x * canvas.width, points[i].y * canvas.height];
  ctx.strokeStyle = '#52e3a3'; ctx.lineWidth = Math.max(2, canvas.width / 420); ctx.lineCap = 'round';
  for (const chain of chains) {
    ctx.beginPath();
    chain.forEach((i,n) => { const [x,y] = at(i); n ? ctx.lineTo(x,y) : ctx.moveTo(x,y); });
    ctx.stroke();
  }
  for (let i = 0; i < points.length; i++) {
    const [x,y] = at(i);
    ctx.beginPath(); ctx.arc(x,y,Math.max(3,canvas.width/260),0,Math.PI*2);
    ctx.fillStyle = '#fff'; ctx.fill();
  }
}

function clearFrame() {
  image.hidden = true;
  image.removeAttribute('src');
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  $('#placeholder').hidden = false;
  $('#result').hidden = true;
  gesture.reset();
  sequence = -1;
}

async function renderFrame(frame) {
  if (!frame) { clearFrame(); return; }
  if (frame.sequence === sequence) return;
  image.src = 'data:image/jpeg;base64,' + frame.jpeg;
  await image.decode();
  sequence = frame.sequence;
  image.hidden = false;
  $('#placeholder').hidden = true;
  $('#result').hidden = false;
  canvas.width = frame.width; canvas.height = frame.height;
  viewer.style.aspectRatio = `${frame.width} / ${frame.height}`;
  viewer.style.setProperty('--camera-ratio', frame.width / frame.height);
  $('.image-plane').style.aspectRatio = `${frame.width} / ${frame.height}`;
  ctx.clearRect(0,0,canvas.width,canvas.height);
  const hand = frame.landmarks.length === 21;
  if (hand && skeleton) draw(frame.landmarks);
  const label = gesture.update(hand ? classifyGesture(frame.landmarks, frame.width, frame.height) : null, performance.now());
  $('#result').textContent = state.demo ? '测试视频流 · 禁止运动' : hand ? `${state.following ? '真机跟随中' : '仅识别'} · ${label}` : '未识别到手部，请将手放入画面';
  $('#result').classList.toggle('detected', hand);
}

async function poll() {
  if (stopped) return;
  try {
    state = await request('/api/state');
    token = state.token;
    if (!parametersInitialized && state.defaults) {
      $('#torque').value = state.defaults.torque;
      $('#speed').value = state.defaults.speed;
      parametersInitialized = true;
    }
    updateControls();
    if (state.error) error(state.error);
    status(state.demo ? '演示模式 · 非真实相机' : state.following ? '真机跟随中' : state.vision === 'on' ? 'Python 视觉已开启' : state.vision === 'starting' ? '正在启动 Python 视觉…' : 'Python 已连接 · 视觉未开启', state.vision === 'on');
    await renderFrame(state.frame);
  } catch (e) {
    state = null;
    updateControls();
    clearFrame();
    status('Python 服务未连接');
    error(e.message.includes('Vite') ? e.message : '无法连接 Python。请运行 py -3.12 web_server.py，并从 http://127.0.0.1:8765/ 打开页面。');
  } finally { if (!stopped) pollingTimer = setTimeout(poll, 100); }
}

$('#vision').addEventListener('click', () => control(state?.vision === 'on' ? 'stop_vision' : 'start_vision'));
$('#stop').addEventListener('click', () => control('stop_follow'));
$('#connect').addEventListener('click', () => {
  if (state.connected) return control('disconnect');
  if (!confirm('连接串口可能引起主控复位。请确认使用 GPIO4 飞线版 angle_test 固件，已检查硬件、标定和供电，夹持区域无人，并可随时切断舵机动力电源。\n\n连接后只读取标定和位置，不自动跟随。是否继续？')) return;
  control('connect', { port: $('#port').value.trim().toUpperCase(), confirmed: true });
});
$('#follow').addEventListener('click', () => {
  const torque = Number($('#torque').value), speed = Number($('#speed').value);
  if (!Number.isInteger(torque) || torque < 1 || torque > 1023 || !Number.isInteger(speed) || speed < 100 || speed > 32767) return error('请填写经过当前硬件验证的 tor 和 spd。tor 不是牛顿或已标定转矩，范围合法不等于安全。');
  if (!confirm(`将真实驱动灵巧手（tor=${torque}, spd=${speed}）。使用原脚本目标直发方式，无额外20-count限步，可能直接向当前手势目标运动。请确认行程已验证、附近无人夹持、没有悬挂负载，并备有动力切断手段。\n\n网页“停止下发”不关断扭矩，不是硬件急停。是否启动？`)) return;
  control('start_follow', { torque, speed, confirmed: true });
});
$('#skeleton').addEventListener('click', () => {
  skeleton = !skeleton;
  $('#skeleton').setAttribute('aria-pressed', String(skeleton));
  $('#skeleton').textContent = `骨架：${skeleton ? '开' : '关'}`;
  canvas.hidden = !skeleton;
});
const full = $('#fullscreen');
full.disabled = !document.fullscreenEnabled || !section.requestFullscreen;
full.addEventListener('click', async () => {
  try { if (document.fullscreenElement === section) await document.exitFullscreen(); else await section.requestFullscreen(); }
  catch { error('当前浏览器无法进入全屏。'); }
});
document.addEventListener('fullscreenchange', () => { full.textContent = document.fullscreenElement === section ? '退出全屏' : '全屏'; });

heartbeatTimer = setInterval(() => {
  if (token && state) request('/api/heartbeat', {}).catch(() => {});
}, 700);
function dispose() {
  stopped = true;
  clearTimeout(pollingTimer); clearInterval(heartbeatTimer);
  if (token) fetch('/api/control', {
    method: 'POST', keepalive: true,
    headers: { 'Content-Type': 'application/json', 'X-Control-Token': token },
    body: JSON.stringify({ action: 'stop_follow', client_id: clientId }),
  }).catch(() => {});
}
window.addEventListener('pagehide', dispose);
if (import.meta.hot) import.meta.hot.dispose(dispose);
request('/api/ports').then(data => {
  for (const p of data.ports) $('#ports').appendChild(new Option(`${p.port} ${p.description}`, p.port));
}).catch(() => {});
poll();
