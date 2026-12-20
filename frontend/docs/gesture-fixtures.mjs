// 仅用于自动测试的合成关节点，不是真人识别数据。
export function handFixture(label) {
  const p = Array.from({ length: 21 }, () => [250, 440]);
  p[0] = [250, 440];
  const thumb = label === '张开'
    ? [[175,380],[130,345],[95,310],[60,275]]
    : [[195,390],[190,355],[225,340],[240,370]];
  thumb.forEach((point, i) => { p[i + 1] = point; });
  const bases = [[190,310],[250,300],[300,310],[350,335]];
  [5,9,13,17].forEach((base, i) => {
    const [x,y] = bases[i];
    const extended = label === '张开' || label === '剪刀手' && i < 2 || (label === '捏合' || label === '其他手势') && i === 0;
    const chain = extended ? [[x,y],[x,y-70],[x,y-115],[x,y-155]] : [[x,y],[x,y-45],[x+10,y-15],[x,y+15]];
    chain.forEach((point, j) => { p[base+j] = point; });
  });
  if (label === '捏合') p[4] = [p[8][0] + 10, p[8][1]];
  return p.map(([x,y]) => ({ x: x/500, y: y/500, z: 0 }));
}
