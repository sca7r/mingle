// main.mjs -- the page: loads a recorded run, plays it, films it, and lets the visitor be the operator. Why it looks the way it does: docs/hmi-study.md
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { gunzip, unpack, Run, last, heading, follow } from './run.mjs';
import { COLOR, small } from './look.mjs';
import { hall, things } from './hall.mjs';
import { Robot, Person, PathLine, readMeshes } from './actors.mjs';
import { makeWindows } from './windows.mjs';

const $ = s => document.querySelector(s), all = s => [...document.querySelectorAll(s)], BASE = 'assets/', ROBOTS = ['zing', 'ming'], NAME = { zing: 'Zing', ming: 'Ming' };
const ask = new URLSearchParams(location.search), calm = matchMedia('(prefers-reduced-motion: reduce)').matches, V = (...a) => new THREE.Vector3(...a);
const phone = matchMedia('(max-width: 820px)');
let loaded = 0; const progress = n => { loaded = Math.max(loaded, n); $('#bar').style.transform = `scaleX(${loaded})`; };
const get = async p => { const r = await fetch(BASE + p); if (!r.ok) throw new Error(`${p}: ${r.status}`); return r; };

// ---- renderer and light ----
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
let ratio = Math.min(devicePixelRatio, small ? 1.6 : 2); renderer.setPixelRatio(ratio);
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap; renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.02;
$('#stage').append(renderer.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color('#dfe4e6'); scene.fog = new THREE.Fog('#dfe4e6', 16, 38);
const surround = () => { scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), .03).texture; }; surround(); scene.environmentIntensity = .62;
renderer.domElement.addEventListener('webglcontextrestored', surround);      // a phone may drop the 3D context when you switch apps; three.js brings back everything but this light
const camera = new THREE.PerspectiveCamera(36, 1, .05, 80); camera.up.set(0, 0, 1);
scene.add(new THREE.HemisphereLight('#f3f8ff', '#b9ae9f', .55));
const sun = new THREE.DirectionalLight('#fff1dc', 2.7); sun.castShadow = true; sun.shadow.mapSize.set(small ? 1024 : 2048, small ? 1024 : 2048); sun.shadow.bias = -.0005; sun.shadow.normalBias = .012; sun.shadow.radius = 4; scene.add(sun, sun.target);
const orbit = new OrbitControls(camera, renderer.domElement); orbit.enableDamping = true; orbit.dampingFactor = .09; orbit.minDistance = .7; orbit.maxDistance = 19; orbit.maxPolarAngle = Math.PI * .49; orbit.zoomSpeed = .8; orbit.enablePan = false;

// ---- load ----
await document.fonts.load('600 20px Barlow').catch(() => {});
const SHIFT = 'shift', [S, packed, info, motion] = await Promise.all([get('scene.json').then(r => r.json()), get('meshes.bin.gz').then(r => r.arrayBuffer()), get(`${SHIFT}/run.json`).then(r => r.json()), get(`${SHIFT}/motion.bin.gz`).then(r => r.arrayBuffer())]);
progress(.35); $('#progress').textContent = 'Putting the robots together…';
const shapes = readMeshes(S, await gunzip(packed)), house = hall(scene, S), windows = makeWindows(S, BASE);
const [RX, RY0, RY1, SLOPE, LONG, TOP] = S.ramp, RISE = LONG * Math.cos(SLOPE), floor = (x, y) => y > RY0 && y < RY1 && x > RX && x < RX + 2 * RISE + TOP ? Math.min(x - RX, RX + 2 * RISE + TOP - x, RISE) * Math.tan(SLOPE) + .002 : 0;
const robots = Object.fromEntries(ROBOTS.map(w => [w, new Robot(scene, w, S.robots[w], shapes, ['swing', 'slide_L', 'slide_R', 'steer_L', 'steer_R', 'wheel_L', 'wheel_R'])]));
const lines = { zing: new PathLine(scene, COLOR.zing), ming: new PathLine(scene, COLOR.ming), mingle: new PathLine(scene, COLOR.mingle) };
const operator = new Person(scene, 3), crowd = [0, 1, 2, 4, 5].map(k => new Person(scene, k));
progress(.7);

// ---- the shift: one long recording, cut into rounds. In a round one robot unloads the door while the other one brings an order to dispatch; the page plays them in a circle, and Mingle after the round in which somebody asks for it ----
const run = new Run(SHIFT, info, unpack(info.columns, await gunzip(motion))), R = info.rounds, moving = things(scene, S, run); windows.use(run);
crowd.forEach((p, k) => { p.root.visible = k < info.people; });
let t = 0, playing = false, view = 'zing', chosen = 'zing', at = 0, wanted = false, back = R.findIndex(r => r.kind !== 'mingle'), held = null;
let fill = null, walked = [], cut = true;                                // fill: the command the page is waiting for
const now = { step: {}, peer: {}, led: {}, plan: {}, joined: false }, isBox = b => b.startsWith('parcel');

const where = w => { const p = run.root(w); return [p.pos[0], p.pos[1], heading(p.quat)]; };
/** Starts round n where the last one ended: robots drive on from where they stand, boxes stay where they are while Mingle works. */
function enter(n) {
  const from = ROBOTS.map(where), boxes = held ?? Object.fromEntries(info.things.filter(isBox).map(b => [b, [run.get(`${b}.pos`), run.quat(`${b}.quat`)]]));
  at = n; now.round = R[n]; t = R[n].from; run.joins = {}; run.seek(t); ROBOTS.forEach((w, k) => run.join(w, from[k], where(w)));
  held = R[n].kind === 'mingle' ? boxes : null; if (held) wanted = false;
  walked = []; label();
}
function label() {
  const r = R[at], mingling = r.kind === 'mingle', b = $('#mingle'); 
  b.textContent = mingling ? 'Mingling' : wanted ? 'Mingle is next' : 'Mingle'; b.disabled = mingling; b.setAttribute('aria-pressed', wanted); b.title = wanted ? 'They finish these boxes first. Press again to cancel.' : 'Call both robots for a 5 kg load';
  const all = R.filter(q => q.kind === r.kind); $('#time').min = all[0].from; $('#time').max = all.at(-1).to;      // the whole shift, or Mingle
}
$('#mingle').onclick = () => { wanted = !wanted; if (fill) $('#callgo').click(); label(); if (wanted && !playing) play(true); };
function seek(x) {
  const kind = R[at].kind, n = Math.max(R.findIndex(r => r.kind === kind), R.findLastIndex(r => r.kind === kind && r.from <= x)); if (n !== at) { at = n; now.round = R[n]; run.joins = {}; walked = []; label(); }
  t = Math.min(R[at].to, Math.max(R[at].from, x)); cut = true; nextLook = 0; draw(performance.now() / 1000); }
function play(on) { playing = on; $('#play').textContent = on ? '❚❚' : '▶'; $('#play').setAttribute('aria-label', on ? 'Pause' : 'Play'); if (on) { fill = null; $('#call').hidden = true; } }

// the visitor is the operator: the shift starts with the command, and by itself after a while
function offer() { play(false); $('#call').hidden = false; $('#callname').textContent = 'Start work'; const door = info.boxes.filter(([, to]) => to in S.stations).length; $('#calltext').textContent = `You are the operator. ${door} boxes have arrived at the door, and ${info.boxes.length - door} on the shelves are ordered. For a heavy load, press Mingle at any time.${phone.matches ? '' : ' Drag to look around, W A S D or the arrow keys to walk.'}`; fill = { at: performance.now(), wait: 9000 }; }
$('#callgo').onclick = () => { if (fill) play(true); };

// ---- drawing one moment ----
const state = (list, x) => list[last(list, x)] ?? list[0], ropeAt = V(), hand = [V(), V()];
const LOAD = R.find(r => r.kind === 'mingle')?.from ?? 0; let busy = [], text = {};
function draw(clock) {
  run.seek(t);
  const I = info, led = state(I.led, t), step = state(I.step, t), peer = state(I.peer, t), vel = run.get('vel');
  ROBOTS.forEach((w, k) => {
    now.led[w] = led[k + 1]; now.step[w] = step[k + 1]; now.peer[w] = peer[k + 1]; robots[w].pose(run, now.led[w], floor);
    const R = I.robots[w], i = last(R.plans, t), going = i >= 0 && t - R.plans[i][0] < 2.5 && !now.step[w]; now.plan[w] = going ? R.plans[i][1] : null; now[`key${w}`] = i;
  });
  now.joined = ['TUG', 'MINGLE', 'RELEASE'].includes(now.peer.zing) && now.peer.ming !== 'SOLO';
  for (const w of ['zing', 'ming', 'mingle']) { const src = w === 'mingle' ? 'zing' : w, show = now.plan[src] && (w === 'mingle') === now.joined && !(w === 'ming' && now.joined); if (show) lines[w].show(now.plan[src], robots[src].at, floor, calm ? 0 : clock, `${run.name}${now[`key${src}`]}`); else lines[w].hide(); }
  for (const b of I.things) {                                              // boxes outside the hall are not seen; between two Mingles the next load lies ready on its table
    if (!isBox(b)) run.seek(R[at].kind === 'mingle' ? t : LOAD); const [p, q] = held && isBox(b) ? held[b] : [run.get(`${b}.pos`), run.quat(`${b}.quat`)]; run.seek(t);
    moving[b].position.set(...p); moving[b].quaternion.set(q[1], q[2], q[3], q[0]); moving[b].visible = p[0] > S.size[0] - .06;
  }
  if (moving.ropes) for (const l of moving.ropes) { l.visible = moving.load.visible; const pts = l.userData.map(([b, p]) => moving[b].localToWorld(V(...p))); moving.carriage.updateMatrixWorld(); l.geometry.dispose(); const c = new THREE.CurvePath(); for (let i = 1; i < pts.length; i++) c.add(new THREE.LineCurve3(pts[i - 1], pts[i])); l.geometry = new THREE.TubeGeometry(c, 24, .0045, 6); }
  const p = run.get('people'), job = run.get('crew'); for (let k = 0; k < I.people; k++) walk(crowd[k], k, p[3 * k], p[3 * k + 1], p[3 * k + 2], { box: job[3 * k] > .5, reach: job[3 * k + 1], tablet: job[3 * k + 2] > .5 });
  const [ox, oy, oa, lean, , carry] = run.get('operator'); let hands = null;
  if (moving.carriage && carry > .5) { moving.carriage.updateMatrixWorld(); const c = moving.carriage, l = c.worldToLocal(V(ox, oy, c.position.z)), g = Math.sign(l.y) || 1; hands = [1, -1].map((s, k) => c.localToWorld(hand[k].set(g * s * .2, g * .15, .01))); }
  walk(operator, 'op', ox, oy, oa, { lean, hands, tablet: carry <= .5 && lean < .1 });
  // words
  const open_ = id => document.body.classList.contains('sheet') && $(`#w-${id}`).classList.contains('open'); windows.draw(t, chosen, now, open_);
  for (const w of ROBOTS) {
    const e = I.log[lastOf(NAME[w])], el = $(`.robot[data-who="${w}"]`), text = e && (DOCKING[e.dock] ?? e.text), say = e ? `${text[0].toUpperCase()}${text.slice(1)}` : 'Switched on'; put(`${w}say`, el.querySelector('.text'), say);
    const l = el.querySelector('.light'), safe = now.led[w] === 'green'; put(`${w}led`, l, safe ? 'Safe to approach' : 'Keep clear'); l.title = l.textContent; l.classList.toggle('safe', safe);
  }
  $('#time').value = t;
}
const put = (k, el, v) => { if (text[k] !== v) { text[k] = v; el.textContent = v; } };
const DOCKING = { PAIR: 'greets the other robot', MEET: 'looks for the other robot', ALIGN: 'lines up', INSERT: 'brings the arms together', SQUEEZE: 'closes the lock', TUG: 'pulls to test the lock', MINGLE: 'locked', RELEASE: 'opens the lock', SOLO: 'free again', BACKOFF: 'backs off and tries again' };
function lastOf(who) { for (let i = last(info.log, t, e => e.t); i >= 0; i--) if (info.log[i].who === who) return i; return -1; }
function walk(person, k, x, y, a, more) {
  const o = walked[k] ??= { x, y, s: 0 }, d = Math.hypot(x - o.x, y - o.y); if (d < .6) o.s += d; o.x = x; o.y = y;
  busy[k] = (busy[k] ?? 0) + ((playing && d > .0008 ? 1 : 0) - (busy[k] ?? 0)) * .12; person.pose(x, y, a, o.s, busy[k], { ...more, z: floor(x, y) });
}

// ---- the robots' beeper: one short = the box is off the belt, one long = locked together. Off until the visitor wants it ----
let speaker = null;
const beeps = (() => { const rise = (list, on) => [1, 2].flatMap(k => list.filter((e, i) => on(e[k]) && !(i && on(list[i - 1][k]))).map(e => e[0])); return [...rise(info.step, s => s === 'pick leave').map(at => [at, .14]), ...[...new Set(rise(info.peer, s => s === 'MINGLE'))].map(at => [at, .5])]; })();
function beep(seconds) {
  const o = speaker.createOscillator(), g = speaker.createGain(), a = speaker.currentTime; o.type = 'square'; o.frequency.value = 2300; o.connect(g).connect(speaker.destination);
  g.gain.setValueAtTime(0, a); g.gain.linearRampToValueAtTime(.05, a + .005); g.gain.setValueAtTime(.05, a + seconds - .005); g.gain.linearRampToValueAtTime(0, a + seconds); o.start(a); o.stop(a + seconds);
}
$('#sound').onclick = () => { const on = $('#sound').getAttribute('aria-pressed') !== 'true'; $('#sound').setAttribute('aria-pressed', on); speaker ??= new AudioContext(); if (on) { speaker.resume(); beep(.14); } else speaker.suspend(); };

// ---- the film: where to look, from where ----
const target = V(6, 4.5, .4), eye = V(-1, -6, 9), want = { target: V(), eye: V() }, ray = new THREE.Ray(), hitAt = V(); let angle = -1.1, height = .7, nextLook = 0;
const box = ({ root: { position: q } }) => new THREE.Box3(V(q.x - .3, q.y - .3, 0), V(q.x + .3, q.y + .3, 1.85)), standing = () => [operator, ...crowd].filter(p => p.root.visible).map(box);
function blocked(from, to, things) { ray.origin.copy(to); ray.direction.copy(from).sub(to); const far = ray.direction.length(); ray.direction.normalize(); let n = 0; for (const b of things) { const p = ray.intersectBox(b, hitAt); if (p && p.distanceTo(to) < far) n++; } return n; }
function crowded(p, things) { let n = 0; for (const b of things) if (b.distanceToPoint(p) < .9) n++; return n; }      // a shelf right in front of the lens
/** Puts want.target on the robot (or on both, when they are together) and returns the robot. */
function aim() {
  const r = robots[view], focus = want.target; aim.both = now.joined || robots.zing.at.distanceTo(robots.ming.at) < 1.7 && now.peer.zing !== 'SOLO';
  if (aim.both) focus.copy(robots.zing.at).add(robots.ming.at).multiplyScalar(.5); else focus.copy(r.at); focus.z = .38 + floor(focus.x, focus.y); return r;
}
function direct(clock, dt) {
  const [x0, x1, y0, y1] = S.size, tall = camera.aspect < 1; let dist; const focus = want.target;
  if (view === 'hall') { focus.set((x0 + x1) / 2, (y0 + y1) / 2 - (tall ? 0 : .5), 0); dist = tall ? 19 : 14.5; angle = turnTo(angle, tall ? 0 : -Math.PI / 2, dt); height = ease(height, tall ? 1.12 : .86, dt, 1.4); }
  else {
    const r = aim();
    dist = (aim.both ? 4.2 : now.step[view] ? 3.1 : 4.6) * (tall ? 1.32 : 1);
    if (clock > nextLook) {                                                // the best of 48 places to stand: nothing and nobody in between, close to where the camera is, rather from the front
      nextLook = clock + .8; let best = 1e9; const e = V(), front = V(), feet = focus.clone().setZ(focus.z - .28), things = [...house.boxes, ...standing()];
      for (let i = 0; i < 16; i++) for (const h of [.38, .62, .95]) { const a = i / 16 * 2 * Math.PI; e.set(Math.cos(a) * Math.cos(h), Math.sin(a) * Math.cos(h), Math.sin(h)).multiplyScalar(dist).add(focus); const n = blocked(e, focus, things) + .5 * blocked(e, feet, things) + .4 * blocked(e, front.set(focus.x + .9 * Math.cos(a), focus.y + .9 * Math.sin(a), feet.z), things) + .4 * crowded(e, things), away = Math.abs(Math.atan2(Math.sin(a - angle), Math.cos(a - angle))), side = Math.cos(a - r.yaw - .7), out = e.x < x0 || e.x > x1 || e.y < y0 || e.y > y1 ? .25 : 0, cost = 5 * n + away * .55 - side * .45 + Math.abs(h - .5) * 1.3 + out; if (cost < best) { best = cost; direct.a = a; direct.h = h; } }
    }
    angle = turnTo(angle, direct.a ?? angle, dt); height = ease(height, direct.h ?? height, dt, 1.5);
  }
  want.eye.set(Math.cos(angle) * Math.cos(height), Math.sin(angle) * Math.cos(height), Math.sin(height)).multiplyScalar(dist).add(focus);
  const k = cut ? 1 : 1 - Math.exp(-dt * 3.2); cut = false; target.lerp(want.target, k); eye.lerp(want.eye, k); camera.position.copy(eye); orbit.target.copy(target); camera.lookAt(target);
}
const ease = (a, b, dt, rate) => cut ? b : a + (b - a) * (1 - Math.exp(-dt * rate)), turnTo = (a, b, dt) => cut ? b : a + Math.atan2(Math.sin(b - a), Math.cos(b - a)) * (1 - Math.exp(-dt * 1.3));
/** v: zing, ming, hall, or free: the visitor moves the camera. */
function film(v) {
  view = v; nextLook = 0; if (robots[v]) chosen = v; all('.robot').forEach(b => b.setAttribute('aria-pressed', b.dataset.who === v)); if (v !== 'free') { eye.copy(camera.position); target.copy(orbit.target); } mine = null; orbit.enablePan = !robots[v];
}

// the visitor turns or zooms while the camera follows: it stays with the robot and keeps this angle to it, also when the robot turns. Something in between: it rises until the robot is in sight
let mine = null;                                                          // yaw: the robot's heading so far, lift: how much higher (rad) than the visitor put it, goal: how much is needed
const round = (at, d, a, h) => V(d * Math.cos(a) * Math.cos(h), d * Math.sin(a) * Math.cos(h), d * Math.sin(h)).add(at);
const polar = () => { const o = camera.position.clone().sub(orbit.target), d = o.length(); return [d, Math.atan2(o.y, o.x), Math.asin(o.z / d)]; };
function stay(clock, dt) {
  const r = aim(), turn = Math.atan2(Math.sin(r.yaw - mine.yaw), Math.cos(r.yaw - mine.yaw)) * (cut ? 1 : 1 - Math.exp(-dt * 2)), at = orbit.target; let [d, a, h] = polar(); mine.yaw += turn;
  at.lerp(want.target, cut ? 1 : 1 - Math.exp(-dt * 7)); camera.position.copy(round(at, d, a + turn, h - mine.lift)); orbit.update(); [d, a, h] = polar();
  if (clock > nextLook) { nextLook = clock + .25; mine.goal = ([0, .2, .4, .6, .8, 1].find(q => h + q < 1.45 && !blocked(round(at, d, a, h + q), at, house.boxes)) ?? 0); }
  mine.lift = ease(mine.lift, mine.goal, dt, 2.5); cut = false; camera.position.copy(round(at, d, a, Math.min(1.5, h + mine.lift))); camera.lookAt(at);
}
orbit.addEventListener('start', () => { if (view === 'hall') film('free'); else if (view !== 'free') mine ??= { yaw: robots[view].yaw, lift: 0, goal: 0 }; });

// W A S D or the arrow keys: walk through the hall
const WAYS = { KeyW: [1, 0], ArrowUp: [1, 0], KeyS: [-1, 0], ArrowDown: [-1, 0], KeyA: [0, 1], ArrowLeft: [0, 1], KeyD: [0, -1], ArrowRight: [0, -1] }, pressed = new Set(), stride = V();
addEventListener('keyup', e => pressed.delete(e.code)); addEventListener('blur', () => pressed.clear());
function walkAbout(dt) {
  const ahead = orbit.target.clone().sub(camera.position).setZ(0).normalize(), go = V(), [x0, x1, y0, y1] = S.size, at = orbit.target;
  for (const k of pressed) { const [f, l] = WAYS[k]; go.x += f * ahead.x - l * ahead.y; go.y += f * ahead.y + l * ahead.x; }
  if (go.lengthSq() > .01) go.normalize().multiplyScalar(1.6 + .35 * camera.position.z);      // from high up everything looks slower
  stride.lerp(go, 1 - Math.exp(-dt * 9)); const x = Math.min(x1, Math.max(x0, at.x + stride.x * dt)) - at.x, y = Math.min(y1, Math.max(y0, at.y + stride.y * dt)) - at.y;
  at.x += x; at.y += y; camera.position.x += x; camera.position.y += y; orbit.update();
}

// ---- controls ----
all('.robot').forEach(b => { b.onclick = () => { film(b.dataset.who); draw(performance.now() / 1000); }; });
$('#play').onclick = () => { if (fill) $('#callgo').click(); else play(!playing); };
$('#time').oninput = e => { fill = null; $('#call').hidden = true; seek(+e.target.value); if (!playing) play(true); };
const about = $('#about'); $('#info').onclick = () => about.showModal(); $('#close').onclick = () => about.close(); about.onclick = e => { if (e.target === about) about.close(); };
addEventListener('keydown', e => { if (about.open || /INPUT|SELECT|BUTTON/.test(e.target.tagName) && e.key === ' ') return; if (e.key === ' ') { e.preventDefault(); $('#play').click(); } if (e.target.id === 'time' && /^Arrow(Left|Right)$/.test(e.key)) { e.preventDefault(); seek(t + (e.key === 'ArrowLeft' ? -5 : 5)); }
  else if (WAYS[e.code] && !e.ctrlKey && !e.metaKey && !e.altKey) { e.preventDefault(); pressed.add(e.code); if (view !== 'free') film('free'); } });
$('#time').onpointerup = e => e.target.blur();                            // afterwards the arrow keys walk again

// ---- behind the scenes: one panel with four pages. On a phone it is a sheet at the bottom ----
const pages = all('.win');
function inside(on, page = pages.find(w => w.classList.contains('open')) ?? pages[0]) {
  pages.forEach((w, i) => { w.classList.toggle('open', w === page); $('#tabs').children[i].classList.toggle('on', w === page); $('#tabs').children[i].setAttribute('aria-pressed', w === page); });
  document.body.classList.toggle('sheet', on); $('#inside').setAttribute('aria-expanded', on); resize(); draw(performance.now() / 1000); if (phone.matches) setTimeout(resize, 300);
}
for (const w of pages) { const tab = document.createElement('button'); tab.textContent = w.dataset.tab; tab.onclick = () => inside(true, w); $('#tabs').append(tab); }
$('#inside').onclick = () => { inside(true); $('#fold').focus({ focusVisible: false }); }; $('#fold').onclick = () => { inside(false); $('#inside').focus(); };

function resize() {
  const w = innerWidth, h = innerHeight; if (w !== resize.w || h !== resize.h) renderer.setSize(resize.w = w, resize.h = h); camera.aspect = w / h;      // setting the size wipes the picture, so only when it changed
  if (phone.matches) { const cover = innerHeight - $('#player').getBoundingClientRect().top, top = $('#now').getBoundingClientRect().bottom, free = h - cover - top; camera.fov = 40; camera.setViewOffset(w, h, 0, (cover - top) / 2, w, h); resize.free = free; }
  else { camera.fov = 36; camera.setViewOffset(w, h, document.body.classList.contains('sheet') ? 182 : 0, 40, w, h); }
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);

// ---- start ----
film('zing'); resize();
const first = ask.has('t') ? Math.max(0, R.findLastIndex(r => r.from <= +ask.get('t'))) : ask.get('run') === 'mingle' ? R.findIndex(r => r.kind === 'mingle') : back;
run.seek(R[back].from); enter(first); run.joins = {}; progress(1);
if (ask.has('t')) { seek(+ask.get('t')); if (ask.get('view') === 'hall') film('hall'); } else { seek(t); if (first !== back) play(true); else offer(); }
$('#loading').style.opacity = 0; setTimeout(() => { $('#loading').hidden = true; }, 450);

const AUTO = () => now.step.zing || now.step.ming || now.peer.zing !== 'SOLO' && now.peer.zing !== 'MINGLE' || run.get('operator')[3] > .02 ? 2 : 4;
let then = performance.now(), pace = 0, slow = 0, frames = 0;
renderer.setAnimationLoop(ms => {
  const dt = Math.min(ms - then, 100) / 1000, clock = ms / 1000; then = ms;
  if (fill) { const p = about.open ? 0 : (performance.now() - fill.at) / fill.wait; if (about.open) fill.at = performance.now(); $('#callfill').style.transform = `scaleX(${Math.min(1, p)})`; if (p >= 1) $('#callgo').click(); }
  if (playing) {
    pace += (AUTO() * (wanted ? 1.5 : 1) - pace) * Math.min(1, dt * 3); const was = t; t = Math.min(R[at].to, t + dt * pace);
    if (speaker?.state === 'running') for (const [at, long] of beeps) if (was < at && at <= t) beep(long);
    if (t >= R[at].to) { const next = follow(R, at, wanted, back); back = next.back; enter(next.n); }
  }
  draw(clock);
  if (view === 'free') walkAbout(dt); else if (mine) stay(clock, dt); else direct(clock, dt);
  const close = view !== 'free' && view !== 'hall', feet = want.target.clone().setZ(want.target.z - .28);
  for (const p of crowd) if (p.root.visible) { const b = [box(p)]; p.fade(close && (blocked(camera.position, want.target, b) || blocked(camera.position, feet, b) || b[0].distanceToPoint(camera.position) < 1), dt); }
  const f = orbit.target; sun.target.position.set(f.x, f.y, 0); sun.position.set(f.x - 3.2, f.y - 4.4, 9); const wide = view === 'hall' ? 10 : Math.min(10, 2.6 + camera.position.distanceTo(f) * .75), sc = sun.shadow.camera; if (Math.abs(sc.right - wide) > .4) { sc.left = sc.bottom = -wide; sc.right = sc.top = wide; sc.near = 1; sc.far = 24; sc.updateProjectionMatrix(); }
  renderer.render(scene, camera);
  slow += dt; if (++frames === 90) { if (slow / 90 > 1 / 32 && ratio > 1 && !ask.has('t')) { ratio = Math.max(1, ratio * .8); renderer.setPixelRatio(ratio); resize(); } frames = slow = 0; }      // too slow for 30 pictures a second: draw fewer pixels
});
Object.assign(window, { demo: { get beeps() { return beeps; }, seek, film, scene, camera, get t() { return t; }, get at() { return at; }, get view() { return mine ? `${view}, own angle` : view; }, orbit, robots, enter, run, info: renderer.info } });
