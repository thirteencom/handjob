import { chromium } from 'playwright';
import assert from 'node:assert/strict';
import { handFixture } from './gesture-fixtures.mjs';

const root = process.env.WEB_URL || 'http://127.0.0.1:8765';
const health = await (await fetch(root+'/api/state')).json();
assert.equal(health.demo, true, '浏览器测试只允许连接 --demo 服务，禁止自动接触真实硬件');
const browser = await chromium.launch({
  ...(process.env.CHROME_PATH ? {executablePath:process.env.CHROME_PATH} : {channel:'chrome'}), headless:true,
});
const results = [];
try {
  const page = await browser.newPage({viewport:{width:1280,height:1000}});
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.addInitScript(() => {
    if (navigator.mediaDevices) navigator.mediaDevices.getUserMedia = () => { throw new Error('网页不应该调用摄像头'); };
  });
  await page.goto(root);
  await page.waitForFunction(() => !document.querySelector('#vision').disabled);
  assert.equal(await page.locator('#torque').inputValue(), '300');
  assert.equal(await page.locator('#speed').inputValue(), '800');
  results.push('网页从Python原脚本配置填入tor=300、spd=800');
  if (await page.getByRole('button',{name:'关闭视觉',exact:true}).count()) {
    await page.getByRole('button',{name:'关闭视觉',exact:true}).click();
  }
  await page.getByRole('button',{name:'开启视觉',exact:true}).waitFor();
  await page.waitForFunction(() => !document.querySelector('#vision').disabled);
  assert.equal(await page.getByRole('button',{name:'连接灵巧手',exact:true}).isDisabled(), true);
  await page.getByRole('button',{name:'开启视觉',exact:true}).click();
  await page.locator('#video').waitFor({state:'visible'});
  assert.ok(await page.locator('#video').evaluate(img => img.naturalWidth > 0));
  assert.equal(await page.locator('#demo').isVisible(), true);
  await page.getByRole('button',{name:'关闭视觉',exact:true}).waitFor();
  results.push('Python 真实 HTTP 服务回传演示帧；演示标识明确；网页不占摄像头；真机按钮禁用');
  await page.getByRole('button',{name:'骨架：开',exact:true}).click();
  assert.equal(await page.locator('canvas').isVisible(),false);
  await page.getByRole('button',{name:'骨架：关',exact:true}).click();
  await page.getByRole('button',{name:'全屏',exact:true}).click();
  await page.waitForFunction(() => !!document.fullscreenElement);
  assert.ok(await page.evaluate(() => {
    const i=document.querySelector('#video').getBoundingClientRect();
    const c=document.querySelector('#overlay').getBoundingClientRect();
    return i.top >= 0 && i.bottom <= innerHeight && Math.abs(i.width-c.width)<1 && Math.abs(i.height-c.height)<1;
  }));
  await page.getByRole('button',{name:'退出全屏',exact:true}).click();
  await page.waitForFunction(() => !document.fullscreenElement);
  results.push('骨架开关、全屏进出和图像等比对齐正常');
  await page.screenshot({path:'docs/_check-desktop.png'});
  await page.setViewportSize({width:390,height:844});
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth<=innerWidth));
  await page.screenshot({path:'docs/_check-mobile.png'});
  results.push('桌面及390px移动端无横向溢出');

  const other = await browser.newPage();
  await other.goto(root);
  await other.waitForFunction(() => document.querySelector('#notice').textContent.includes('另一个网页'));
  assert.ok(await other.getByRole('button',{name:'关闭视觉',exact:true}).isDisabled());
  await other.close();
  results.push('第二标签页仅显示，不能抢占当前操作权');
  await page.getByRole('button',{name:'关闭视觉',exact:true}).click();
  await page.locator('#placeholder').waitFor({state:'visible'});
  await page.getByRole('button',{name:'开启视觉',exact:true}).waitFor();
  await page.getByRole('button',{name:'开启视觉',exact:true}).click();
  await page.locator('#video').waitFor({state:'visible'});
  results.push('网页启停命令真正控制 Python 演示源，能重新开启');

  // 从已测试的 demo 服务取得合法 JPEG，随后只替换识别数据测试标签 UI，不冒充真人识别。
  const live = await (await fetch(root+'/api/state')).json();
  let points=handFixture('张开'), seq=10000;
  await page.route('**/api/state',route => route.fulfill({contentType:'application/json',body:JSON.stringify({...live, can_control:true, allow_motion:true, demo:false, frame:{...live.frame, sequence:seq++, landmarks:points}})}));
  await page.waitForFunction(() => !document.querySelector('#torque').disabled);
  await page.locator('#torque').fill('280');
  await page.locator('#speed').fill('750');
  await page.waitForFunction(() => document.querySelector('#result').textContent.includes('张开'));
  assert.equal(await page.locator('#torque').inputValue(), '280');
  assert.equal(await page.locator('#speed').inputValue(), '750');
  results.push('修改参数后不会被后续状态轮询重置；无真实运动请求');
  for (const label of ['握拳','剪刀手','捏合']) {
    points=handFixture(label);
    await page.waitForFunction(text => document.querySelector('#result').textContent.includes(text),label);
  }
  points=[];
  await page.waitForFunction(() => document.querySelector('#result').textContent.includes('未识别到手部'));
  results.push('Python关键点显示分支：四类规则手势稳定显示，丢手清空旧标签（使用合成数据）');
  await page.unroute('**/api/state');
  await page.getByRole('button',{name:'关闭视觉',exact:true}).click();
  await page.getByRole('button',{name:'开启视觉',exact:true}).waitFor();
  await page.route('**/api/state', route => route.abort());
  await page.waitForFunction(() => document.querySelector('#status').textContent.includes('未连接'));
  assert.equal(await page.locator('#video').isVisible(), false);
  assert.equal(await page.getByRole('button',{name:'启动跟随',exact:true}).isDisabled(),true);
  results.push('服务断线时隐藏旧画面并禁用跟随，不冒充实时画面');
  assert.deepEqual(errors,[]);
  results.push('无未捕获浏览器脚本异常');
  console.log(results.map(r=>'PASS '+r).join('\n'));
} finally { await browser.close(); }
