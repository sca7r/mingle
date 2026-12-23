// test.mjs -- every recorded run must load, and the page's poses must match MuJoCo's. Run by "npm test" before the page goes online.
import { readFileSync, existsSync } from 'node:fs';
import assert from 'node:assert';
import { gunzip, unpack, Run, poses, last } from './run.mjs';

const at = p => new URL(`assets/${p}`, import.meta.url), json = p => JSON.parse(readFileSync(at(p)));
// pads open and arm hanging down: steering beyond 80 degrees brings a wheel within 2 mm of an arm (zing/docs/cad-done.md)
const tooClose = v => { const arm = (v.swing * 180 / Math.PI % 360 + 360) % 360; return Math.min(v.slide_L, v.slide_R) < .01 && arm >= 260 && arm <= 280 && Math.max(Math.abs(v.steer_L), Math.abs(v.steer_R)) > 80 * Math.PI / 180; };
const pose = (swing, steer, slide = 0) => ({ swing: swing * Math.PI / 180, slide_L: slide, slide_R: slide, steer_L: 0, steer_R: steer * Math.PI / 180 });
assert(tooClose(pose(-90, 85)) && tooClose(pose(270, -85)) && !tooClose(pose(-90, 79)) && !tooClose(pose(0, 95)) && !tooClose(pose(-90, 85, .03)));
const scene = json('scene.json'), runs = json('runs.json');
assert(Object.keys(runs).length, 'no runs');
const mesh = await gunzip(readFileSync(at('meshes.bin.gz')));
for (const q of scene.meshes) {
  const index = new (q.wide ? Uint32Array : Uint16Array)(mesh, Math.ceil((q.at + q.points * 9) / 4) * 4, q.indices);
  assert(index.every(i => i < q.points), 'mesh index out of range');
}
for (const who of ['zing', 'ming']) for (const b of scene.robots[who].filter(b => b.name.startsWith('wheel'))) for (const g of b.geoms.filter(g => g.kind === 'mesh')) {      // a wheel turns about its own middle
  const q = scene.meshes[g.mesh], p = new Int16Array(mesh, q.at, q.points * 3), mid = k => { let lo = 1e9, hi = -1e9; for (let i = k; i < p.length; i += 3) { lo = Math.min(lo, p[i]); hi = Math.max(hi, p[i]); } return (lo + hi) / 2 * q.scale / 32767; };
  assert(Math.hypot(mid(0), mid(1), mid(2)) < .06, `${who}: ${b.name} is drawn ${(1000 * Math.hypot(mid(0), mid(1), mid(2))).toFixed(0)} mm beside its place`);
}
for (const name of Object.keys(runs)) {
  const info = json(`${name}/run.json`), r = new Run(name, info, unpack(info.columns, await gunzip(readFileSync(at(`${name}/motion.bin.gz`)))));
  let worst = 0;
  for (const c of json(`${name}/check.json`)) {
    r.seek(r.times[c.frame]);
    for (const who of ['zing', 'ming']) {
      const j = r.get(`${who}.joints`), mine = poses(scene.robots[who], { pos: r.get(`${who}.pos`), quat: r.quat(`${who}.quat`) }, Object.fromEntries(info.joints.map((n, k) => [n, j[k]])));
      for (const [body, p] of Object.entries(c.at[who])) worst = Math.max(worst, Math.hypot(...p.map((x, k) => x - mine[body].pos[k])));
    }
  }
  for (const x of r.times) for (const who of ['zing', 'ming']) { r.seek(x); const j = r.get(`${who}.joints`); assert(!tooClose(Object.fromEntries(info.joints.map((n, k) => [n, j[k]]))), `${name}: ${who} steers too far beside its arm at ${x} s`); }
  assert(worst < 0.001, `${name}: a body is ${(1000 * worst).toFixed(1)} mm from where MuJoCo had it`);
  for (const who of ['zing', 'ming']) {
    const R = info.robots[who];
    assert.equal(R.words.length, R.pictures.length);
    for (let k = 0; k * R.strip < R.pictures.length; k++) assert(existsSync(at(`${name}/${who}_${k}.webp`)), `picture ${who}_${k} is missing`);
    assert(R.plans.every((p, i) => !i || p[0] >= R.plans[i - 1][0]), 'plans out of order');
  }
  assert(info.log.length > 5 && last(info.log, 1e9, e => e.t) === info.log.length - 1);
  for (const [b] of info.boxes) assert(info.log.some(e => e.state === 'delivered' && String(e.box) === String(b)), `${name}: box ${b} was not delivered`);
  for (const who of ['Zing', 'Ming']) assert(info.log.some(e => e.who === who && e.state === 'finished'), `${name}: ${who} did not finish`);
  assert.equal(info.hits[0] + info.hits[1], 0, `${name}: a robot touched something`);
  console.log(`${name}: ${r.seconds.toFixed(0)} s, poses within ${(1000 * worst).toFixed(2)} mm of MuJoCo's`);
}
