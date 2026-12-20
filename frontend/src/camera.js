// 本地加载 MediaPipe，不上传摄像头画面。
let modelPromise;

export function createHandLandmarker() {
  if (!modelPromise) {
    modelPromise = (async () => {
      const { FilesetResolver, HandLandmarker } = await import('./vendor/vision_bundle.mjs');
      const root = new URL(import.meta.env.BASE_URL, document.baseURI);
      const fileset = await FilesetResolver.forVisionTasks(new URL('vendor/wasm', root).href);
      const options = {
        runningMode: 'VIDEO', numHands: 1,
        minHandDetectionConfidence: 0.6,
        minHandPresenceConfidence: 0.5,
        minTrackingConfidence: 0.5,
      };
      const modelAssetPath = new URL('models/hand_landmarker.task', root).href;
      try {
        return await HandLandmarker.createFromOptions(fileset, {
          ...options, baseOptions: { modelAssetPath, delegate: 'GPU' },
        });
      } catch {
        return HandLandmarker.createFromOptions(fileset, {
          ...options, baseOptions: { modelAssetPath, delegate: 'CPU' },
        });
      }
    })().catch((error) => { modelPromise = undefined; throw error; });
  }
  return modelPromise;
}
