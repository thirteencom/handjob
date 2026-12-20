import assert from 'node:assert/strict';
import { classifyGesture, GestureStabilizer } from '../src/gestures.js';
import { handFixture } from './gesture-fixtures.mjs';

for (const label of ['张开', '握拳', '剪刀手', '捏合', '其他手势']) {
  const hand = handFixture(label);
  assert.equal(classifyGesture(hand), label);
  for (const radians of [0, 0.8, 1.57, 3.14]) {
    const rotated = hand.map(p => ({ x: p.x * Math.cos(radians) - p.y * Math.sin(radians), y: p.x * Math.sin(radians) + p.y * Math.cos(radians), z: 0 }));
    assert.equal(classifyGesture(rotated), label);
  }
  assert.equal(classifyGesture(hand.map(p => ({...p, x: 1 - p.x}))), label);
  assert.equal(classifyGesture(hand.map(p => ({ x: p.x * .5, y: p.y * .5, z: 0 }))), label);
  assert.equal(classifyGesture(hand.map(p => ({ ...p, x: p.x / 1280, y: p.y / 720 })), 1280, 720), label);
}
assert.equal(classifyGesture([]), '其他手势');
assert.equal(classifyGesture(Array.from({length:21}, () => ({x:0,y:0,z:0}))), '其他手势');
assert.equal(classifyGesture(handFixture('张开').map(p => ({ ...p, x: NaN }))), '其他手势');
const stable = new GestureStabilizer();
assert.equal(stable.update('张开', 0), '识别中…');
assert.equal(stable.update('张开', 100), '识别中…');
assert.equal(stable.update('张开', 200), '识别中…');
assert.equal(stable.update('张开', 300), '张开');
assert.equal(stable.update('握拳', 330), '识别中…');
assert.equal(stable.update('张开', 360), '识别中…');
for (const t of [460,560]) stable.update('张开', t);
assert.equal(stable.update('张开', 660), '张开');
assert.equal(stable.update(null, 670), null);
assert.equal(stable.update('张开', 700), '识别中…');
assert.equal(stable.update('张开', 1200), '识别中…');
console.log('PASS 四类手势 / 未知手势、旋转 / 镜像 / 缩放 / 宽高比、稳定延时、瞬时变化、丢手与长时间断帧重置');
