// main.mjs -- the page: loads a recorded run, plays it, films it, and lets the visitor be the operator. Why it looks the way it does: docs/hmi-study.md
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { gunzip, unpack, Run, last } from './run.mjs';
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
const orbit = new OrbitControls(camera, renderer.domElement); orbit.enableDamping = true; orbit.dampingFactor = .09; orbit.minDistance = .7; orbit.maxDistance = 19; orbit.maxPolarAngle = Math.PI * .49; orbit.zoomSpeed = .8;

// ---- load ----
await document.fonts.load('600 20px Barlow').catch(() => {});
const [S, RUNS, packed] = await Promise.all([get('scene.json').then(r => r.json()), get('runs.json').then(r => r.json()), get('meshes.bin.gz').then(r => r.arrayBuffer())]);
progress(.35); $('#progress').textContent = 'Putting the robots together…';
const shapes = readMeshes(S, await gunzip(packed)), house = hall(scene, S), windows = makeWindows(S, BASE);
const [RX, RY0, RY1, SLOPE, LONG, TOP] = S.ramp, RISE = LONG * Math.cos(SLOPE), floor = (x, y) => y > RY0 && y < RY1 && x > RX && x < RX + 2 * RISE + TOP ? Math.min(x - RX, RX + 2 * RISE + TOP - x, RISE) * Math.tan(SLOPE) + .002 : 0;
const robots = Object.fromEntries(ROBOTS.map(w => [w, new Robot(scene, w, S.robots[w], shapes, ['swing', 'slide_L', 'slide_R', 'steer_L', 'steer_R', 'wheel_L', 'wheel_R'])]));
const lines = { zing: new PathLine(scene, COLOR.zing), ming: new PathLine(scene, COLOR.ming), mingle: new PathLine(scene, COLOR.mingle) };
const operator = new Person(scene, 3), crowd = [0, 1, 2, 4, 5].map(k => new Person(scene, k));
progress(.7);

// ---- a run and its story ----
const KIND = { fetches: 'drive', carries: 'carry', picks: 'hand', places: 'hand', waits: 'wait', 'to the meeting point': 'drive', joined: 'joined', 'joined drive': 'joined', parting: 'joined' };
let run = null, moving = {}, t = 0, playing = false, speed = 0, view = 'follow', chosen = 'zing', called = new Set(), calls = [], ticket = 0;
let fill = null;                                                         // the command the page is waiting for
const now = { step: {}, peer: {}, led: {}, plan: {}, joined: false };

async function open(name) {
  const mine = ++ticket; playing = false; $('#call').hidden = true;
  const info = await get(`${name}/run.json`).then(r => r.json()), columns = unpack(info.columns, await gunzip(await get(`${name}/motion.bin.gz`).then(r => r.arrayBuffer())));
  if (mine !== ticket) return;                                            // another setting was chosen meanwhile
  for (const o of Object.values(moving).flat()) scene.remove(o);
  run = new Run(name, info, columns); moving = things(scene, S, run); windows.use(run); called = new Set(); t = 0;
  crowd.forEach((p, k) => { p.root.visible = k < info.people; });
  story(); lanes(); findBeeps(); $('#time').max = run.seconds.toFixed(1);
  all('#runs button').forEach(b => b.classList.toggle('on', RUNS[b.dataset.first].title === RUNS[name].title)); lists(name);
  seek(calls[0] ? Math.max(0, calls[0].t - .5) : 0); offer(calls[0]);
}
function story() {
  const L = run.info.log, order = L.find(e => e.who === 'Operator'), both = run.info.story && L.filter(e => e.state === 'ready').at(-1); calls = [];
  if (order) calls.push({ t: order.t, text: run.info.story ? 'You are the operator. Two boxes have arrived.' : `You are the operator. ${run.info.boxes.length} boxes have arrived. The robots have your list.`, button: 'Empty the delivery', kind: 'unload' });
  if (both) calls.push({ t: both.t + .1, text: 'Next is a 5 kg load. One robot carries 1.5 kg.', button: 'Mingle', kind: 'mingle' });
}
function lanes() {
  for (const w of ROBOTS) {
    const L = run.info.log.filter(e => e.who === NAME[w] && e.state), el = $(`#lane-${w}`); el.replaceChildren();
    L.forEach((e, i) => { const k = KIND[e.state]; if (!k) return; const end = L[i + 1]?.t ?? run.seconds, s = document.createElement('i'); s.className = k; s.style.left = `${100 * e.t / run.seconds}%`; s.style.width = `${100 * (end - e.t) / run.seconds}%`; el.append(s); });
  }
}
const skipCalls = to => calls.forEach((c, i) => { if (c.t <= to) called.add(i); else called.delete(i); });
function seek(x) { t = Math.min(run.seconds, Math.max(0, x)); cut = true; nextLook = 0; draw(performance.now() / 1000); }
function play(on) { playing = on; if (on && t >= run.seconds - .05) { t = 0; skipCalls(0); } $('#play').textContent = on ? '❚❚' : '▶'; $('#play').setAttribute('aria-label', on ? 'Pause' : 'Play'); if (on) { fill = null; $('#call').hidden = true; } }

// the visitor is the operator: the run waits for the command, and goes on by itself after a while
function offer(c) {
  if (!c) { play(true); return; }
  play(false); $('#call').hidden = false; $('#call').className = c.kind; $('#calltext').textContent = c.text; $('#callname').textContent = c.button; fill = { c, at: performance.now(), wait: 9000 };
}
$('#callgo').onclick = () => { if (!fill) return; called.add(calls.indexOf(fill.c)); fill = null; play(true); };

// ---- drawing one moment ----
const state = (list, x) => list[last(list, x)] ?? list[0], ropeAt = V(), hand = [V(), V()];
let walked = [], busy = [], cut = true, text = {};
function draw(clock) {
  run.seek(t);
  const I = run.info, led = state(I.led, t), step = state(I.step, t), peer = state(I.peer, t), vel = run.get('vel');
  ROBOTS.forEach((w, k) => {
    now.led[w] = led[k + 1]; now.step[w] = step[k + 1]; now.peer[w] = peer[k + 1]; robots[w].pose(run, now.led[w], floor);
    const R = I.robots[w], i = last(R.plans, t), going = i >= 0 && t - R.plans[i][0] < 2.5 && !now.step[w]; now.plan[w] = going ? R.plans[i][1] : null; now[`key${w}`] = i;
  });
  now.joined = ['TUG', 'MINGLE', 'RELEASE'].includes(now.peer.zing) && now.peer.ming !== 'SOLO';
  for (const w of ['zing', 'ming', 'mingle']) { const src = w === 'mingle' ? 'zing' : w, show = now.plan[src] && (w === 'mingle') === now.joined && !(w === 'ming' && now.joined); if (show) lines[w].show(now.plan[src], robots[src].at, floor, calm ? 0 : clock, `${run.name}${now[`key${src}`]}`); else lines[w].hide(); }
  for (const b of I.things) { moving[b].position.set(...run.get(`${b}.pos`)); const q = run.quat(`${b}.quat`); moving[b].quaternion.set(q[1], q[2], q[3], q[0]); }
  if (moving.ropes) for (const l of moving.ropes) { const pts = l.userData.map(([b, p]) => moving[b].localToWorld(V(...p))); moving.carriage.updateMatrixWorld(); l.geometry.dispose(); const c = new THREE.CurvePath(); for (let i = 1; i < pts.length; i++) c.add(new THREE.LineCurve3(pts[i - 1], pts[i])); l.geometry = new THREE.TubeGeometry(c, 24, .0045, 6); }
  if (I.people) { const p = run.get('people'); for (let k = 0; k < I.people; k++) walk(crowd[k], k, p[3 * k], p[3 * k + 1], p[3 * k + 2], {}); }
  const [ox, oy, oa, lean, , carry] = run.get('operator'); let hands = null;
  if (moving.carriage && carry > .5) { moving.carriage.updateMatrixWorld(); const c = moving.carriage, l = c.worldToLocal(V(ox, oy, c.position.z)), g = Math.sign(l.y) || 1; hands = [1, -1].map((s, k) => c.localToWorld(hand[k].set(g * s * .2, g * .15, .01))); }
  walk(operator, 'op', ox, oy, oa, { lean, hands, tablet: carry <= .5 && lean < .1 });
  // words
  const open_ = id => $(`#w-${id}`).classList.contains('open'); windows.draw(t, chosen, now, open_);
  for (const w of ROBOTS) {
    const e = I.log[lastOf(NAME[w])], el = $(`.robot[data-who="${w}"]`), text = e && (DOCKING[e.dock] ?? e.text), say = e ? `${text[0].toUpperCase()}${text.slice(1)}` : 'Switched on'; put(`${w}say`, el.querySelector('.text'), say);
    const l = el.querySelector('.light'), safe = now.led[w] === 'green'; put(`${w}led`, l, safe ? 'Safe to approach' : 'Keep clear'); l.title = l.textContent; l.classList.toggle('safe', safe);
  }
  const mm = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`; put('clock', $('#clock'), `${mm(t)} / ${mm(run.seconds)}`); $('#time').value = t; $('#head').style.left = `${100 * t / run.seconds}%`;
}
const put = (k, el, v) => { if (text[k] !== v) { text[k] = v; el.textContent = v; } };
const DOCKING = { PAIR: 'greets the other robot', MEET: 'looks for the other robot', ALIGN: 'lines up', INSERT: 'brings the arms together', SQUEEZE: 'closes the lock', TUG: 'pulls to test the lock', MINGLE: 'locked', RELEASE: 'opens the lock', SOLO: 'free again', BACKOFF: 'backs off and tries again' };
function lastOf(who) { for (let i = last(run.info.log, t, e => e.t); i >= 0; i--) if (run.info.log[i].who === who) return i; return -1; }
function walk(person, k, x, y, a, more) {
  const o = walked[k] ??= { x, y, s: 0 }, d = Math.hypot(x - o.x, y - o.y); if (d < .6) o.s += d; o.x = x; o.y = y;
  busy[k] = (busy[k] ?? 0) + ((playing && d > .0008 ? 1 : 0) - (busy[k] ?? 0)) * .12; person.pose(x, y, a, o.s, busy[k], more);
}

// ---- the robots' beeper: one short = the box is off the belt, one long = locked together. Off until the visitor wants it ----
let speaker = null, beeps = [];
function findBeeps() { const rise = (list, on) => [1, 2].flatMap(k => list.filter((e, i) => on(e[k]) && !(i && on(list[i - 1][k]))).map(e => e[0])); beeps = [...rise(run.info.step, s => s === 'pick leave').map(at => [at, .14]), ...[...new Set(rise(run.info.peer, s => s === 'MINGLE'))].map(at => [at, .5])]; }
function beep(seconds) {
  const o = speaker.createOscillator(), g = speaker.createGain(), a = speaker.currentTime; o.type = 'square'; o.frequency.value = 2300; o.connect(g).connect(speaker.destination);
  g.gain.setValueAtTime(0, a); g.gain.linearRampToValueAtTime(.05, a + .005); g.gain.setValueAtTime(.05, a + seconds - .005); g.gain.linearRampToValueAtTime(0, a + seconds); o.start(a); o.stop(a + seconds);
}
$('#sound').onclick = () => { const on = $('#sound').getAttribute('aria-pressed') !== 'true'; $('#sound').setAttribute('aria-pressed', on); speaker ??= new AudioContext(); if (on) { speaker.resume(); beep(.14); } else speaker.suspend(); };

// ---- the film: where to look, from where ----
const target = V(6, 4.5, .4), eye = V(-1, -6, 9), want = { target: V(), eye: V() }, ray = new THREE.Ray(), hitAt = V(); let angle = -1.1, height = .7, nextLook = 0, hero = 'zing', since = 0;
function interest(w) { const s = now.step[w], v = Math.abs(run.get('vel')[w === 'zing' ? 0 : 2]); return (s ? 4 : 0) + (run.info.log[lastOf(NAME[w])]?.state === 'carries' ? 2 : 0) + (v > .05 ? 1.5 : 0); }
const box = ({ root: { position: q } }) => new THREE.Box3(V(q.x - .3, q.y - .3, 0), V(q.x + .3, q.y + .3, 1.85)), standing = () => [operator, ...crowd].filter(p => p.root.visible).map(box);
function blocked(from, to, things) { ray.origin.copy(to); ray.direction.copy(from).sub(to); const far = ray.direction.length(); ray.direction.normalize(); let n = 0; for (const b of things) { const p = ray.intersectBox(b, hitAt); if (p && p.distanceTo(to) < far) n++; } return n; }
function crowded(p, things) { let n = 0; for (const b of things) if (b.distanceToPoint(p) < .9) n++; return n; }      // a shelf right in front of the lens
function direct(clock, dt) {
  const [x0, x1, y0, y1] = S.size, tall = camera.aspect < 1; let dist; const focus = want.target;
  if (view === 'hall') { focus.set((x0 + x1) / 2, (y0 + y1) / 2 - (tall ? 0 : .5), 0); dist = tall ? 19 : 14.5; angle = turnTo(angle, tall ? 0 : -Math.PI / 2, dt); height = ease(height, tall ? 1.12 : .86, dt, 1.4); }
  else {
    if (view === 'follow' && !now.joined && clock - since > 5) { const other = hero === 'zing' ? 'ming' : 'zing'; if (interest(other) > interest(hero) + .5) { hero = other; since = clock; nextLook = 0; cut = robots.zing.at.distanceTo(robots.ming.at) > 3; } }
    const w = view === 'follow' ? hero : view, meet = robots.zing.at.distanceTo(robots.ming.at) < 1.7 && now.peer.zing !== 'SOLO', r = robots[w];
    if (now.joined || meet) focus.copy(robots.zing.at).add(robots.ming.at).multiplyScalar(.5); else focus.copy(r.at); focus.z = .38 + floor(focus.x, focus.y);
    dist = (now.joined || meet ? 4.2 : now.step[w] ? 3.1 : 4.6) * (tall ? 1.32 : 1);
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
function film(v) { view = v; nextLook = 0; all('#views button').forEach(b => b.classList.toggle('on', b.dataset.view === v)); if (v !== 'free') { eye.copy(camera.position); target.copy(orbit.target); } orbit.enabled = true; }
orbit.addEventListener('start', () => { if (view !== 'free') film('free'); });

// ---- controls ----
const first = {}; for (const [k, r] of Object.entries(RUNS)) first[r.title] ??= k;
for (const [title, k] of Object.entries(first)) { const b = document.createElement('button'); b.textContent = title; b.dataset.first = k; b.onclick = () => open(k).catch(fail); $('#runs').append(b); }
function lists(name) { const same = Object.entries(RUNS).filter(([, r]) => r.title === RUNS[name].title); $('#list').hidden = same.length < 2; $('#list').replaceChildren(...same.map(([k], i) => new Option(`List ${i + 1}`, k, false, k === name))); }
$('#list').onchange = e => open(e.target.value).catch(fail);
const fail = () => { $('#call').hidden = false; $('#calltext').textContent = 'This recording could not be loaded.'; $('#callname').textContent = 'Reload the page'; $('#callgo').onclick = () => location.reload(); };
all('#views button').forEach(b => { b.onclick = () => film(b.dataset.view); });
$('#pace').onclick = () => { speed = { 0: 1, 1: 4, 4: 0 }[speed]; $('#pace').textContent = speed ? `${speed}×` : 'Auto'; };
const choose = w => { chosen = w; all('.robot').forEach(b => b.setAttribute('aria-pressed', b.dataset.who === w)); if (run) draw(performance.now() / 1000); };
all('.robot').forEach(b => { b.onclick = () => { choose(b.dataset.who); if (view !== 'hall') film(b.dataset.who); }; });
$('#play').onclick = () => { if (fill) $('#callgo').click(); else play(!playing); };
$('#time').oninput = e => { fill = null; $('#call').hidden = true; skipCalls(+e.target.value); seek(+e.target.value); if (!playing) play(true); };
const about = $('#about'); $('#info').onclick = () => about.showModal(); $('#close').onclick = () => about.close(); about.onclick = e => { if (e.target === about) about.close(); };
addEventListener('keydown', e => { if (about.open || /INPUT|SELECT|BUTTON/.test(e.target.tagName) && e.key === ' ') return; if (e.key === ' ') { e.preventDefault(); $('#play').click(); } if (/^Arrow(Left|Right)$/.test(e.key) && run && e.target.tagName !== 'SELECT') { e.preventDefault(); const x = t + (e.key === 'ArrowLeft' ? -5 : 5); skipCalls(x); seek(x); } });

// ---- windows: a button opens one and minimises the last; a window dragged away stays. On a phone they fill the sheet ----
const wins = all('.win'), shorts = { operator: 'Operator', slam: 'SLAM', path: 'Path', ros: 'ROS 2' }, tabs = new Map();
const place = (w, x, y) => { w.classList.add('moved'); w.style.left = `${Math.max(0, Math.min(x, innerWidth - w.offsetWidth))}px`; w.style.top = `${Math.max(0, Math.min(y, innerHeight - 40))}px`; };
const home = w => { w.classList.remove('moved'); w.style.left = w.style.top = ''; };
function show(w, on) {
  for (const o of wins) if (o === w ? !on : on && (phone.matches || !o.classList.contains('moved'))) { o.classList.remove('open'); home(o); }
  if (on) w.classList.add('open');
  for (const o of wins) tabs.get(o).setAttribute('aria-pressed', o.classList.contains('open'));
  document.body.classList.toggle('sheet', wins.some(o => o.classList.contains('open'))); resize(); if (run) draw(performance.now() / 1000); if (phone.matches) setTimeout(resize, 300);
}
for (const w of wins) {
  const bar = w.querySelector('.bar'), btn = bar.querySelector('button'), tab = document.createElement('button'); let grab = null;
  tab.textContent = shorts[w.id.slice(2)]; tab.setAttribute('aria-pressed', 'false'); tab.onclick = () => show(w, !w.classList.contains('open')); tabs.set(w, tab); $('#tabs').append(tab); btn.onclick = () => { show(w, false); tab.focus(); };
  bar.onpointerdown = e => { if (e.button || e.target === btn) return; const r = w.getBoundingClientRect(); grab = { x: e.clientX, y: e.clientY, dx: e.clientX - r.left, dy: e.clientY - r.top }; bar.setPointerCapture(e.pointerId); wins.forEach(o => o.classList.toggle('front', o === w)); };
  bar.onpointermove = e => { if (grab && (grab.on ||= Math.hypot(e.clientX - grab.x, e.clientY - grab.y) > 4)) place(w, e.clientX - grab.dx, e.clientY - grab.dy); };
  bar.onpointerup = bar.onpointercancel = () => { grab = null; }; bar.ondblclick = e => { if (e.target !== btn) { home(w); show(w, true); } };
}

function resize() {
  const w = innerWidth, h = innerHeight; if (w !== resize.w || h !== resize.h) renderer.setSize(resize.w = w, resize.h = h); camera.aspect = w / h;      // setting the size wipes the picture, so only when it changed
  if (phone.matches) { const cover = innerHeight - $('#player').getBoundingClientRect().top, top = $('#now').getBoundingClientRect().bottom, free = h - cover - top; camera.fov = 40; camera.setViewOffset(w, h, 0, (cover - top) / 2, w, h); resize.free = free; }
  else { camera.fov = 36; camera.setViewOffset(w, h, wins.some(o => o.classList.contains('open') && !o.classList.contains('moved')) ? 182 : 0, 40, w, h); }
  camera.updateProjectionMatrix();
}
addEventListener('resize', () => { resize(); wins.filter(w => w.classList.contains('moved')).forEach(w => place(w, w.offsetLeft, w.offsetTop)); });

// ---- start ----
choose('zing'); resize();
const wanted = ask.get('run'); await open(RUNS[wanted] ? wanted : Object.keys(RUNS)[0]); progress(1);
if (ask.has('t')) { skipCalls(+ask.get('t')); fill = null; $('#call').hidden = true; seek(+ask.get('t')); if (ask.has('view')) film(ask.get('view')); }
$('#loading').style.opacity = 0; setTimeout(() => { $('#loading').hidden = true; }, 450);

const AUTO = () => now.step.zing || now.step.ming || now.peer.zing !== 'SOLO' && now.peer.zing !== 'MINGLE' || run.get('operator')[3] > .02 ? 2 : 4;
let then = performance.now(), pace = 0, slow = 0, frames = 0;
renderer.setAnimationLoop(ms => {
  const dt = Math.min(ms - then, 100) / 1000, clock = ms / 1000; then = ms; if (!run) return;
  if (fill) { const p = about.open ? 0 : (performance.now() - fill.at) / fill.wait; if (about.open) fill.at = performance.now(); $('#callfill').style.transform = `scaleX(${Math.min(1, p)})`; if (p >= 1) $('#callgo').click(); }
  if (playing) {
    pace += ((speed || AUTO()) - pace) * Math.min(1, dt * 3); const was = t; t = Math.min(run.seconds, t + dt * pace);
    if (speaker?.state === 'running') for (const [at, long] of beeps) if (was < at && at <= t) beep(long);
    const i = calls.findIndex((c, k) => !called.has(k) && t >= c.t); if (i >= 0) { t = calls[i].t; offer(calls[i]); }
    if (t >= run.seconds) play(false);
  }
  draw(clock);
  if (view === 'free') orbit.update(); else direct(clock, dt);
  const close = view !== 'free' && view !== 'hall', feet = want.target.clone().setZ(want.target.z - .28);
  for (const p of crowd) if (p.root.visible) { const b = [box(p)]; p.fade(close && (blocked(camera.position, want.target, b) || blocked(camera.position, feet, b) || b[0].distanceToPoint(camera.position) < 1), dt); }
  const f = orbit.target; sun.target.position.set(f.x, f.y, 0); sun.position.set(f.x - 3.2, f.y - 4.4, 9); const wide = view === 'hall' ? 10 : Math.min(10, 2.6 + camera.position.distanceTo(f) * .75), sc = sun.shadow.camera; if (Math.abs(sc.right - wide) > .4) { sc.left = sc.bottom = -wide; sc.right = sc.top = wide; sc.near = 1; sc.far = 24; sc.updateProjectionMatrix(); }
  renderer.render(scene, camera);
  slow += dt; if (++frames === 90) { if (slow / 90 > 1 / 32 && ratio > 1 && !ask.has('t')) { ratio = Math.max(1, ratio * .8); renderer.setPixelRatio(ratio); resize(); } frames = slow = 0; }      // too slow for 30 pictures a second: draw fewer pixels
});
Object.assign(window, { demo: { get beeps() { return beeps; }, seek, film, choose, scene, camera, get t() { return t; }, get run() { return run; }, info: renderer.info } });
