// 摄像头管理 + MediaPipe HandLandmarker 封装
// 本地加载 wasm 与 hand_landmarker.task，不依赖外网 CDN。

let handLandmarkerPromise = null;

export async function createHandLandmarker() {
  if (handLandmarkerPromise) return handLandmarkerPromise;
  handLandmarkerPromise = (async () => {
    const { FilesetResolver, HandLandmarker } = await import('./vendor/vision_bundle.mjs');
    // public/ 在 dev 与 build 后都位于站点根目录
    const wasmBase = new URL('vendor/wasm', document.baseURI).href;
    const modelAsset = new URL('models/hand_landmarker.task', document.baseURI).href;
    const fileset = await FilesetResolver.forVisionTasks(wasmBase);
    return HandLandmarker.createFromOptions(fileset, {
      baseOptions: { modelAssetPath: modelAsset, delegate: 'GPU' },
      runningMode: 'VIDEO',
      numHands: 1,
      minHandDetectionConfidence: 0.6,
      minHandPresenceConfidence: 0.5,
      minTrackingConfidence: 0.5,
    });
  })();
  return handLandmarkerPromise;
}

export class CameraController {
  constructor(videoEl, canvasEl) {
    this.video = videoEl;
    this.canvas = canvasEl;
    this.ctx = canvasEl.getContext('2d');
    this.stream = null;
    this.running = false;
  }

  async start(deviceId) {
    if (this.stream) this.stop();
    const video = { width: { ideal: 1280 }, height: { ideal: 720 } };
    const constraints = {
      audio: false,
      video: deviceId ? { ...video, deviceId: { exact: deviceId } } : { ...video, facingMode: 'user' },
    };
    try {
      this.stream = await navigator.mediaDevices.getUserMedia(constraints);
    } catch (e) {
      throw new Error(`无法打开摄像头：${e.message || e.name}`);
    }
    this.video.srcObject = this.stream;
    await this.video.play();
    const { videoWidth, videoHeight } = this.video;
    this.canvas.width = videoWidth || 1280;
    this.canvas.height = videoHeight || 720;
    this.running = true;
    return {
      width: this.canvas.width,
      height: this.canvas.height,
      label: this.stream.getVideoTracks()[0]?.label || '',
    };
  }

  stop() {
    this.running = false;
    if (this.stream) {
      this.stream.getTracks().forEach((t) => t.stop());
      this.stream = null;
    }
    this.video.srcObject = null;
  }
}

export async function listCameras() {
  try {
    const devices = await navigator.mediaDevices.enumerateDevices();
    return devices.filter((d) => d.kind === 'videoinput');
  } catch {
    return [];
  }
}
