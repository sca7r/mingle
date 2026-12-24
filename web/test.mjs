// test.mjs -- every recorded run must load, and the page's poses must match MuJoCo's. Run by "npm test" before the page goes online.
import { readFileSync, existsSync } from 'node:fs';
import assert from 'node:assert';
import { gunzip, unpack, Run, poses, last, heading, follow } from './run.mjs';

const at = p => new URL(`assets/${p}`, import.meta.url), json = p => JSON.parse(readFileSync(at(p)));
// pads open and arm hanging down: steering beyond 80 degrees brings a wheel within 2 mm of an arm (zing/docs/cad-done.md)
const tooClose = v => { const arm = (v.swing * 180 / Math.PI % 360 + 360) % 360; return Math.min(v.slide_L, v.slide_R) < .01 && arm >= 260 && arm <= 280 && Math.max(Math.abs(v.steer_L), Math.abs(v.steer_R)) > 80 * Math.PI / 180; };
const pose = (swing, steer, slide = 0) => ({ swing: swing * Math.PI / 180, slide_L: slide, slide_R: slide, steer_L: 0, steer_R: steer * Math.PI / 180 });
assert(tooClose(pose(-90, 85)) && tooClose(pose(270, -85)) && !tooClose(pose(-90, 79)) && !tooClose(pose(0, 95)) && !tooClose(pose(-90, 85, .03)));
const scene = json('scene.json');
const mesh = await gunzip(readFileSync(at('meshes.bin.gz')));
for (const q of scene.meshes) {
  const index = new (q.wide ? Uint32Array : Uint16Array)(mesh, Math.ceil((q.at + q.points * 9) / 4) * 4, q.indices);
  assert(index.every(i => i < q.points), 'mesh index out of range');
}
for (const who of ['zing', 'ming']) for (const b of scene.robots[who].filter(b => b.name.startsWith('wheel'))) for (const g of b.geoms.filter(g => g.kind === 'mesh')) {      // a wheel turns about its own middle
  const q = scene.meshes[g.mesh], p = new Int16Array(mesh, q.at, q.points * 3), mid = k => { let lo = 1e9, hi = -1e9; for (let i = k; i < p.length; i += 3) { lo = Math.min(lo, p[i]); hi = Math.max(hi, p[i]); } return (lo + hi) / 2 * q.scale / 32767; };
  assert(Math.hypot(mid(0), mid(1), mid(2)) < .06, `${who}: ${b.name} is drawn ${(1000 * Math.hypot(mid(0), mid(1), mid(2))).toFixed(0)} mm beside its place`);
}
{
  const name = 'shift', info = json(`${name}/run.json`), r = new Run(name, info, unpack(info.columns, await gunzip(readFileSync(at(`${name}/motion.bin.gz`)))));
  let worst = 0;
  for (const c of json(`${name}/check.json`)) {
    r.seek(r.times[c.frame]);
    for (const who of ['zing', 'ming']) {
      const j = r.get(`${who}.joints`), mine = poses(scene.robots[who], { pos: r.get(`${who}.pos`), quat: r.quat(`${who}.quat`) }, Object.fromEntries(info.joints.map((n, k) => [n, j[k]])));
      for (const [body, p] of Object.entries(c.at[who])) worst = Math.max(worst, Math.hypot(...p.map((x, k) => x - mine[body].pos[k])));
    }
  }
  for (const x of r.times) for (const who of ['zing', 'ming']) { r.seek(x); const j = r.get(`${who}.joints`); assert(!tooClose(Object.fromEntries(info.joints.map((n, k) => [n, j[k]]))), `${name}: ${who} steers too far beside its arm at ${x} s`); }
  for (let k = 0; k < info.people; k++) {                                 // workers work: all over the hall, never pacing one spot
    const P = [...r.times].filter((_, i) => !(i % 25)).map(x => { r.seek(x); return [x, ...r.get('people').slice(3 * k, 3 * k + 2)]; }), wide = c => Math.max(...P.map(p => p[c])) - Math.min(...P.map(p => p[c]));
    assert(wide(1) > 4 && wide(2) > 3, `${name}: worker ${k} stays in one corner`);
    for (const [i, a] of P.entries()) { const b = P.slice(i).find(q => Math.hypot(q[1] - a[1], q[2] - a[2]) > 1); assert((b ?? P.at(-1))[0] - a[0] < 90, `${name}: worker ${k} stays in one spot from ${a[0]} s`); }
  }
  assert(worst < 0.001, `${name}: a body is ${(1000 * worst).toFixed(1)} mm from where MuJoCo had it`);
  for (const who of ['zing', 'ming']) {
    const R = info.robots[who];
    assert.equal(R.words.length, R.pictures.length);
    for (let k = 0; k * R.strip < R.pictures.length; k++) assert(existsSync(at(`${name}/${who}_${k}.webp`)), `picture ${who}_${k} is missing`);
    assert(R.plans.every((p, i) => !i || p[0] >= R.plans[i - 1][0]), 'plans out of order');
  }
  assert(info.log.length > 5 && last(info.log, 1e9, e => e.t) === info.log.length - 1);
  // rounds: each does its boxes, Mingle comes only when asked for and the work then goes on where it stopped, and at every change nothing in the hall jumps
  const R = info.rounds, gap = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]), turn = (a, b) => Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)));
  assert.deepEqual(new Set(R.map(q => q.kind)), new Set(['work', 'mingle']));
  for (const q of R) for (const b of q.boxes) assert(info.log.some(e => e.state === 'delivered' && e.box === b && e.t > q.from && e.t < q.to), `box ${b} was not delivered in its round`);
  // both robots work all the time: nobody queues, and nobody stands at the base for long while the other one is still busy
  let idle = 0, shift = 0;
  for (const q of R.filter(q => q.kind === 'work')) for (const who of ['Zing', 'Ming']) {
    const L = info.log.filter(e => e.who === who && e.state && e.t >= q.from && e.t < q.to), sum = L.reduce((s, e, i) => s + (['waits', 'home'].includes(e.state) ? (L[i + 1]?.t ?? q.to) - e.t : 0), 0);
    assert(L.filter(e => e.state === 'delivered').length === 1, `${who} has no box in the round from ${q.from} s`); idle += sum; shift += q.to - q.from;
  }
  assert(idle / shift < .12, `the robots stand still for ${(100 * idle / shift).toFixed(0)} % of the time`);
  const M = R.findIndex(q => q.kind === 'mingle'), see = x => { r.seek(x); return { robots: ['zing', 'ming'].map(w => [...r.get(`${w}.pos`), heading(r.quat(`${w}.quat`))]), people: [...r.get('people')], operator: [...r.get('operator')], boxes: Object.fromEntries(info.things.filter(b => b.startsWith('parcel')).map(b => [b, [...r.get(`${b}.pos`)]])) }; };
  const start = R.findIndex(q => q.kind !== 'mingle'), jobs = []; for (let n = start, i = 0; i < 2 * R.length; i++) { jobs.push(n); n = follow(R, n, false, start).n; }
  assert(!jobs.includes(M) && jobs[R.length - 1] === start, 'the jobs do not go round in a circle');
  for (const n of new Set(jobs)) {
    const next = follow(R, n, false, start).n, asked = follow(R, n, true, start); assert(asked.n === M && follow(R, M, false, asked.back).n === next, 'Mingle does not go back to the work');
    for (const [a, b, boxes] of [[n, next, true], [n, M, false], [M, next, false]]) {
      const e = see(R[a].to), s = see(R[b].from), what = `round ${a + 1} to ${b + 1}`, inside = p => p[0] > scene.size[0] - .06;
      e.robots.forEach((p, k) => assert(gap(p, s.robots[k]) < .35, `${what}: robot ${k} jumps ${(100 * gap(p, s.robots[k])).toFixed(0)} cm`));
      ['zing', 'ming'].forEach((w, k) => {                                 // it starts exactly where and how it stood, and once it drives it points where it goes
        const p = e.robots[k], q = s.robots[k], [x0, y0] = q; r.joins = {}; r.join(w, [p[0], p[1], p[3]], [x0, y0, q[3]]); let was = null;
        for (let x = R[b].from; x < R[b].from + 25; x += .1) {
          r.seek(x); const seen = r.root(w), pos = r.get(`${w}.pos`), off = turn(heading(seen.quat), heading(r.quat(`${w}.quat`))), v = was ? gap(pos, was) / .1 : 0; was = pos;
          if (x === R[b].from) assert(gap(seen.pos, p) < .01 && turn(heading(seen.quat), p[3]) < .01, `${what}: ${w} does not start where it stood`);
          if (v > .15) assert(off < .15, `${what}: ${w} drives ${(57.3 * off).toFixed(0)} deg sideways`);
        }
        r.joins = {};
      });
      for (let k = 0; k < info.people; k++) assert(gap(e.people.slice(3 * k), s.people.slice(3 * k)) < .05, `${what}: worker ${k} jumps`); assert(gap(e.operator, s.operator) < .05, `${what}: the operator jumps`);
      if (boxes) for (const [id, p] of Object.entries(e.boxes)) { const q = s.boxes[id]; assert(inside(p) === inside(q) && (!inside(p) || gap(p, q) < .03), `${what}: ${id} jumps`); }
    }
  }
  assert.equal(info.hits[0] + info.hits[1], 0, `${name}: a robot touched something`);
  console.log(`${name}: ${r.seconds.toFixed(0)} s, poses within ${(1000 * worst).toFixed(2)} mm of MuJoCo's, robots without work ${(100 * idle / shift).toFixed(0)} % of the time`);
}
