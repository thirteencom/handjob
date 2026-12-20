import { createHandLandmarker } from './camera.js';

const cameraIcon = `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" aria-hidden="true"><rect x="3" y="6" width="18" height="14" rx="3"/><path d="m8 6 1-3h6l1 3"/><circle cx="12" cy="13" r="3.5"/></svg>`;

document.querySelector('#app').innerHTML = `
  <main>
    <header>
      <div><h1>手部识别</h1><p>在网页中查看摄像头画面与手部关键点</p></div>
      <span class="privacy">仅本机处理 · 不上传画面</span>
    </header>
    <section aria-label="摄像头识别">
      <div class="toolbar">
        <div class="status" role="status" aria-live="polite"><i></i><span id="status">摄像头未开启</span></div>
        <div class="controls">
          <label class="sr-only" for="camera">选择摄像头</label>
          <select id="camera"><option value="">默认摄像头</option></select>
          <button id="toggle" type="button">开启摄像头</button>
        </div>
      </div>
      <div class="viewer">
        <div class="image-plane">
          <video id="video" playsinline muted autoplay aria-label="实时摄像头画面"></video>
          <canvas id="overlay" aria-hidden="true"></canvas>
        </div>
        <div id="placeholder">
          ${cameraIcon}
          <h2>开启摄像头，开始识别</h2>
          <p>将一只手放入画面，即可看到手部骨架</p>
        </div>
        <span id="result" hidden>等待手部进入画面</span>
      </div>
      <footer><span>识别内容：手部 21 个关键点</span><span>画面已镜像</span></footer>
    </section>
    <p id="message" role="alert" hidden></p>
    <p class="hint">首次使用请允许摄像头权限。推荐使用 Chrome 或 Edge。</p>
  </main>`;

const $ = (s) => document.querySelector(s);
const video = $('#video');
const canvas = $('#overlay');
const ctx = canvas.getContext('2d');
let stream = null;
let detector = null;
let requestId = 0;
let generation = 0;
let lastVideoTime = -1;
let lastInference = 0;
let busy = false;

const chains = [[0,1,2,3,4],[0,5,6,7,8],[5,9,10,11,12],[9,13,14,15,16],[13,17,18,19,20],[0,17]];

function setStatus(text, live = false) {
  $('#status').textContent = text;
  $('.status').classList.toggle('live', live);
}

function showError(text = '') {
  $('#message').textContent = text;
  $('#message').hidden = !text;
}

function stop() {
  generation++;
  cancelAnimationFrame(requestId);
  stream?.getTracks().forEach((track) => track.stop());
  stream = null;
  video.pause();
  video.srcObject = null;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  $('#placeholder').hidden = false;
  $('.viewer').style.aspectRatio = '16 / 9';
  $('#result').hidden = true;
  $('#toggle').textContent = '开启摄像头';
  $('#toggle').classList.remove('stop');
  setStatus('摄像头未开启');
  lastVideoTime = -1;
  lastInference = 0;
}

async function refreshDevices(selectedId = $('#camera').value) {
  if (!navigator.mediaDevices?.enumerateDevices) return;
  try {
    const devices = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'videoinput');
    const select = $('#camera');
    select.replaceChildren(new Option('默认摄像头', ''));
    devices.forEach((d, i) => select.add(new Option(d.label || `摄像头 ${i + 1}`, d.deviceId)));
    if (devices.some((d) => d.deviceId === selectedId)) select.value = selectedId;
  } catch { /* 无权限时仍允许使用默认设备 */ }
}

function friendlyError(error) {
  if (error.name === 'NotAllowedError') return '摄像头权限被拒绝。请在地址栏的网站权限中允许使用摄像头，再重试。';
  if (error.name === 'NotFoundError') return '没有找到摄像头。请连接摄像头后重试。';
  if (error.name === 'NotReadableError') return '摄像头无法打开，可能正被其他程序占用。请关闭其他相机程序后重试。';
  if (error.name === 'OverconstrainedError') return '所选摄像头不可用，请选择其他摄像头。';
  return error.message || '摄像头启动失败，请重试。';
}

async function start() {
  if (busy) return;
  busy = true;
  const deviceId = $('#camera').value;
  stop();
  const currentGeneration = generation;
  $('#toggle').disabled = true;
  $('#camera').disabled = true;
  $('#toggle').textContent = '启动中…';
  showError();
  let opened;
  try {
    if (!navigator.mediaDevices?.getUserMedia) throw new Error('当前环境无法使用摄像头。请通过 localhost 或 HTTPS 在 Chrome / Edge 中打开。');
    setStatus('等待摄像头授权…');
    opened = await navigator.mediaDevices.getUserMedia({
      video: { width: { ideal: 1280 }, height: { ideal: 720 }, ...(deviceId ? { deviceId: { exact: deviceId } } : { facingMode: 'user' }) },
      audio: false,
    });
    if (currentGeneration !== generation) { opened.getTracks().forEach((t) => t.stop()); return; }
    stream = opened;
    video.srcObject = stream;
    await video.play();
    const width = video.videoWidth || 1280;
    const height = video.videoHeight || 720;
    canvas.width = width;
    canvas.height = height;
    // 视频和骨架共用同一个等比容器，避免宽高比不同时错位。
    $('.image-plane').style.aspectRatio = `${width} / ${height}`;
    $('.viewer').style.aspectRatio = `${width} / ${height}`;
    $('#placeholder').hidden = true;
    $('#result').hidden = false;
    $('#result').textContent = '正在加载识别模型…';
    setStatus('正在加载识别模型…', true);
    try { detector = await createHandLandmarker(); }
    catch { throw new Error('识别模型加载失败。请确认本地模型和 WASM 文件完整后重试。'); }
    if (currentGeneration !== generation) return;
    await refreshDevices(stream.getVideoTracks()[0]?.getSettings().deviceId);
    stream.getVideoTracks()[0].addEventListener('ended', () => {
      if (currentGeneration === generation) { stop(); showError('摄像头已断开，请重新连接后开启。'); }
    }, { once: true });
    $('#toggle').textContent = '关闭摄像头';
    $('#toggle').classList.add('stop');
    setStatus('摄像头已开启', true);
    requestId = requestAnimationFrame(frame);
  } catch (error) {
    opened?.getTracks().forEach((t) => t.stop());
    if (currentGeneration === generation) { stop(); showError(friendlyError(error)); }
  } finally {
    busy = false;
    $('#toggle').disabled = false;
    $('#camera').disabled = false;
    if (!stream) $('#toggle').textContent = '开启摄像头';
  }
}

function frame(now) {
  if (!stream) return;
  try {
    // 只处理新视频帧，约 30 次/秒；重复刷新不清除骨架。
    if (video.readyState >= 2 && video.currentTime !== lastVideoTime && now - lastInference >= 32) {
      lastVideoTime = video.currentTime;
      lastInference = now;
      const { landmarks } = detector.detectForVideo(video, now);
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      const hand = landmarks?.[0];
      if (hand) drawHand(hand);
      $('#result').textContent = hand ? '已识别手部 · 21 个关键点' : '未识别到手部，请将手放入画面';
      $('#result').classList.toggle('detected', !!hand);
      setStatus(hand ? '已识别手部' : '等待手部进入画面', !!hand);
    }
    requestId = requestAnimationFrame(frame);
  } catch {
    stop();
    showError('识别运行中断，请重新开启摄像头。');
  }
}

function drawHand(points) {
  const point = (index) => [points[index].x * canvas.width, points[index].y * canvas.height];
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  ctx.lineWidth = Math.max(2, canvas.width / 420);
  ctx.strokeStyle = '#52e3a3';
  for (const chain of chains) {
    ctx.beginPath();
    chain.forEach((index, i) => { const [x, y] = point(index); if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y); });
    ctx.stroke();
  }
  for (let i = 0; i < points.length; i++) {
    const [x, y] = point(i);
    ctx.beginPath();
    ctx.arc(x, y, Math.max(3, canvas.width / 260), 0, Math.PI * 2);
    ctx.fillStyle = '#fff';
    ctx.fill();
    ctx.strokeStyle = '#176c49';
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }
}

$('#toggle').addEventListener('click', () => stream ? stop() : start());
$('#camera').addEventListener('change', () => { if (stream) start(); });
navigator.mediaDevices?.addEventListener('devicechange', () => refreshDevices());
window.addEventListener('pagehide', stop);
if (import.meta.hot) import.meta.hot.dispose(() => { stop(); detector?.close(); });
refreshDevices();
