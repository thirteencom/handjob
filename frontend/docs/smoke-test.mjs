import { chromium } from 'playwright';
import assert from 'node:assert/strict';

const browser = await chromium.launch({
  ...(process.env.CHROME_PATH ? { executablePath: process.env.CHROME_PATH } : { channel: 'chrome' }),
  headless: true,
  args: ['--use-fake-device-for-media-stream', '--use-fake-ui-for-media-stream', '--enable-unsafe-swiftshader'],
});
const results = [];
try {
  const page = await browser.newPage({ viewport: { width: 1280, height: 900 } });
  const errors = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await page.goto('http://localhost:5173/');
  await page.getByRole('heading', { name: '手部识别', exact: true }).waitFor();
  assert.equal(await page.getByRole('button').count(), 1);
  assert.equal(await page.locator('text=Web Serial').count(), 0);
  await page.screenshot({ path: 'docs/_check-desktop.png' });
  results.push('桌面页面：只保留摄像头识别');

  await page.getByRole('button', { name: '开启摄像头', exact: true }).click();
  await page.getByRole('button', { name: '关闭摄像头', exact: true }).waitFor({ timeout: 60000 });
  await page.waitForFunction(() => document.querySelector('#result').textContent.includes('未识别到手部'), { timeout: 20000 });
  const dimensions = await page.locator('video').evaluate(v => ({ width: v.videoWidth, height: v.videoHeight, live: v.srcObject.getTracks().every(t => t.readyState === 'live') }));
  assert.ok(dimensions.width > 0 && dimensions.live);
  results.push('真实 MediaPipe 模型 + Chromium 模拟摄像头：视频帧读取、无手状态正常');

  // 从枚举列表切换摄像头，必须重新开启且仍只有一条识别循环。
  const options = await page.locator('#camera option').count();
  if (options > 1) {
    await page.locator('#camera').selectOption('');
    await page.getByRole('button', { name: '关闭摄像头', exact: true }).waitFor();
    results.push('切换摄像头正常');
  }
  await page.getByRole('button', { name: '关闭摄像头', exact: true }).click();
  assert.ok(await page.locator('#placeholder').isVisible());
  assert.equal(await page.locator('video').evaluate(v => v.srcObject), null);
  results.push('关闭后释放视频流、恢复占位正常');
  await page.getByRole('button', { name: '开启摄像头', exact: true }).click();
  await page.getByRole('button', { name: '关闭摄像头', exact: true }).waitFor();
  await page.getByRole('button', { name: '关闭摄像头', exact: true }).click();
  results.push('再次开启正常');

  await page.setViewportSize({ width: 390, height: 844 });
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
  await page.screenshot({ path: 'docs/_check-mobile.png' });
  results.push('390px 手机页面无横向溢出');
  assert.deepEqual(errors, []);
  results.push('浏览器无未捕获脚本异常');

  const denied = await browser.newPage();
  await denied.addInitScript(() => {
    navigator.mediaDevices.getUserMedia = async () => { throw new DOMException('denied', 'NotAllowedError'); };
  });
  await denied.goto('http://localhost:5173/');
  await denied.getByRole('button', { name: '开启摄像头', exact: true }).click();
  await denied.getByRole('alert').filter({ hasText: '摄像头权限被拒绝' }).waitFor();
  assert.equal(await denied.getByRole('button', { name: '开启摄像头', exact: true }).isEnabled(), true);
  results.push('拒绝授权：显示明确提示、按钮可重试');

  // 识别成功分支单独用固定关键点校验；这部分是 UI 测试，不冒充真人实测。
  const hand = await browser.newPage();
  await hand.route('**/src/camera.js*', route => route.fulfill({
    contentType: 'text/javascript',
    body: `export async function createHandLandmarker(){ return { detectForVideo(){ return {landmarks:[Array.from({length:21},(_,i)=>({x:0.25+(i%5)*0.1,y:0.25+Math.floor(i/5)*0.1,z:0}))]}; },close(){} }; }`,
  }));
  await hand.goto('http://localhost:5173/');
  await hand.getByRole('button', { name: '开启摄像头', exact: true }).click();
  await hand.locator('#result.detected').waitFor();
  assert.ok(await hand.locator('canvas').evaluate(c => c.getContext('2d').getImageData(0,0,c.width,c.height).data.some((value,i) => i%4===3 && value>0)));
  const sizes = await hand.evaluate(() => {
    const v = document.querySelector('video').getBoundingClientRect();
    const c = document.querySelector('canvas').getBoundingClientRect();
    return { aligned: Math.abs(v.width-c.width)<1 && Math.abs(v.height-c.height)<1 && Math.abs(v.x-c.x)<1 && Math.abs(v.y-c.y)<1 };
  });
  assert.ok(sizes.aligned);
  results.push('固定关键点 UI 测试：识别状态、骨架绘制与视频叠加对齐');
  console.log(results.map(r => 'PASS '+r).join('\n'));
} finally { await browser.close(); }
