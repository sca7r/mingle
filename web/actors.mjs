// actors.mjs -- the robots (real CAD, posed by the recorded joint angles) and the people.
import * as THREE from 'three';
import { M, COLOR, shade, chevron } from './look.mjs';
import { local } from './run.mjs';

const quat = q => new THREE.Quaternion(q[1], q[2], q[3], q[0]), V = (...a) => new THREE.Vector3(...a);

export function readMeshes(S, buffer) {
  return S.meshes.map(q => {
    const g = new THREE.BufferGeometry(), index = Math.ceil((q.at + q.points * 9) / 4) * 4;
    const p = new Float32Array(q.points * 3), raw = new Int16Array(buffer, q.at, q.points * 3); for (let i = 0; i < p.length; i++) p[i] = raw[i] / 32767 * q.scale;
    g.setAttribute('position', new THREE.BufferAttribute(p, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(new Int8Array(buffer, q.at + q.points * 6, q.points * 3), 3, true));
    g.setIndex(new THREE.BufferAttribute(new (q.wide ? Uint32Array : Uint16Array)(buffer, index, q.indices), 1));
    return g;
  });
}

// colour words of the CAD (demo/parts.py) -> surfaces; accents take the robot's own colour
const part = (word, link, who) => link.startsWith('wheel') || link.startsWith('arm') && word === 'BLACK' ? M.rubber : word === 'SHELL' ? (link.startsWith('arm') ? M.arm : M.shell)[who] : word === 'ORANGE' ? M.joint[who]
  : word === 'STEEL' || word === 'ALU' ? M.steel : word === '(.55,.65,.75)' ? M.glass : word.startsWith('(') ? M.plate : M.dark;
const glow = { safe: new THREE.MeshBasicMaterial({ color: COLOR.safe, toneMapped: false }), clear: new THREE.MeshBasicMaterial({ color: COLOR.clear, toneMapped: false }) };

export class Robot {
  constructor(scene, who, bodies, meshes, joints) {
    this.who = who; this.bodies = bodies; this.joints = joints; this.root = new THREE.Group(); this.parts = []; this.leds = [];
    for (const b of bodies) {
      const g = b.parent < 0 ? this.root : new THREE.Group(); if (b.parent >= 0) this.parts[b.parent].add(g); this.parts.push(g);
      for (const q of b.geoms) {
        let m;
        if (q.kind === 'mesh') {
          m = new THREE.Mesh(meshes[q.mesh], q.color === 'LED' ? glow.safe : part(q.color, b.name, who)); if (q.color === 'LED') this.leds.push(m);
        } else {
          const s = q.size, dark = q.color[0] + q.color[1] + q.color[2] < .8, orange = q.color[0] > .9 && q.color[1] < .6;
          m = new THREE.Mesh(q.kind === 'box' ? new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]) : new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 28).rotateX(Math.PI / 2),
            q.name?.startsWith('tag') ? tagMaterial() : dark ? M.glass : orange ? M.joint[who] : M.steel);
        }
        if (q.pos) { m.position.set(...q.pos); m.quaternion.copy(quat(q.quat)); } m.castShadow = m.receiveShadow = true; g.add(m);
      }
    }
    // light ring on the floor: red = keep clear, green = safe to approach
    this.ring = new THREE.Mesh(new THREE.RingGeometry(.30, .325, 64), new THREE.MeshBasicMaterial({ transparent: true, opacity: .75, toneMapped: false, depthWrite: false })); this.ring.renderOrder = 3;
    this.blob = new THREE.Mesh(new THREE.PlaneGeometry(.75, .75), new THREE.MeshBasicMaterial({ map: shade(), transparent: true, opacity: .42, depthWrite: false, color: '#0a0f14' })); this.blob.renderOrder = 2;
    scene.add(this.root, this.ring, this.blob); this.at = V(); this.yaw = 0;
  }
  pose(run, led, floor) {
    const j = run.get(`${this.who}.joints`), v = Object.fromEntries(this.joints.map((n, k) => [n, j[k]])), root = run.root(this.who), q = quat(root.quat);
    this.root.position.set(...root.pos); this.root.quaternion.copy(q);
    this.bodies.forEach((b, i) => { if (b.parent < 0) return; const l = local(b, v[b.joint]); this.parts[i].position.set(...l.pos); this.parts[i].quaternion.copy(quat(l.quat)); });
    const ahead = V(1, 0, 0).applyQuaternion(q), up = V(0, 0, 1).applyQuaternion(q); this.yaw = Math.atan2(ahead.y, ahead.x); this.at.copy(this.root.position);
    const axle = this.root.position.clone().addScaledVector(up, -.37), z = floor(axle.x, axle.y);
    this.ring.position.set(axle.x, axle.y, z + .006); this.blob.position.set(axle.x, axle.y, z + .004);
    const mat = led === 'red' ? glow.clear : glow.safe; for (const l of this.leds) l.material = mat; this.ring.material.color.copy(mat.color);
  }
}
let tag_;
function tagMaterial() {                                                                  // docking tag: two square codes on a white plate
  if (tag_) return tag_;
  const c = document.createElement('canvas'); c.width = 64; c.height = 128; const g = c.getContext('2d'); g.fillStyle = '#fff'; g.fillRect(0, 0, 64, 128); g.fillStyle = '#111';
  for (const [y, code] of [[6, 0b011010110010], [70, 0b100111010110]]) { g.fillRect(6, y, 52, 52); g.fillStyle = '#fff'; for (let i = 0; i < 16; i++) if (code >> (i % 12) & 1) g.fillRect(15 + (i % 4) * 8.6, y + 9 + Math.floor(i / 4) * 8.6, 8.6, 8.6); g.fillStyle = '#111'; }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return tag_ = new THREE.MeshStandardMaterial({ map: t, roughness: .6 });
}

// ---- people ----
const std = (color, roughness = .8) => new THREE.MeshStandardMaterial({ color, roughness });
const SKIN = ['#c98f6b', '#8d5a3c', '#e3b18f', '#a9714f'], VEST = ['#f58a07', '#b8d818', '#f0551a', '#f58a07'], TROUSERS = ['#2f3c55', '#3d3f45', '#29415a', '#26282d'];
const limb = (r0, r1, l) => { const p = []; for (let i = 0; i <= 6; i++) p.push(new THREE.Vector2(r0 * Math.sin(i / 6 * Math.PI / 2), r0 * (1 - Math.cos(i / 6 * Math.PI / 2)) - r0)); for (let i = 0; i <= 6; i++) p.push(new THREE.Vector2(r1 * Math.cos(i / 6 * Math.PI / 2), l + r1 * Math.sin(i / 6 * Math.PI / 2))); return new THREE.LatheGeometry(p, 18).rotateX(-Math.PI / 2); };      // hangs down from its joint

export class Person {
  constructor(scene, k) {
    const skin = std(SKIN[k % 4], .6), vest = std(VEST[k % 4], .7), cloth = std(TROUSERS[k % 4]), shirt = std('#39424e'), shoe = std('#1c1d20', .5), band = std('#e9edee', .25), hat = std(k % 4 === 3 ? '#1660c4' : '#f4f5f3', .35), glove = M.dark.clone(); this.stuff = [skin, vest, cloth, shirt, shoe, band, hat, glove]; this.seen = 1;
    const part = (geo, mat, parent, x = 0, y = 0, z = 0) => { const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = true; m.receiveShadow = true; parent.add(m); return m; };
    const node = (parent, x, y, z) => { const g = new THREE.Group(); g.position.set(x, y, z); parent.add(g); return g; };
    this.root = new THREE.Group(); scene.add(this.root); this.hip = node(this.root, 0, 0, .90); this.back = node(this.hip, 0, 0, 0);
    const torso = [[.0, -.03], [.125, -.02], [.142, .05], [.132, .16], [.142, .28], [.158, .40], [.145, .47], [.085, .525], [.05, .54], [0, .54]].map(p => new THREE.Vector2(...p));
    const body = new THREE.LatheGeometry(torso, 28).rotateX(Math.PI / 2); body.scale(.74, 1.12, 1); part(body, vest, this.back);
    const hoop = (z, r) => { const g = new THREE.CylinderGeometry(r, r, .045, 28, 1, true).rotateX(Math.PI / 2); g.scale(.74, 1.12, 1); part(g, band, this.back, 0, 0, z); }; hoop(.10, .1405); hoop(.24, .1395);
    for (const g of [1, -1]) part(new THREE.BoxGeometry(.012, .042, .27), band, this.back, .112, g * .085, .375).rotation.y = -.1;
    part(new THREE.CylinderGeometry(.05, .056, .1, 16).rotateX(Math.PI / 2), skin, this.back, .005, 0, .56);
    this.head = node(this.back, .015, 0, .66); const skull = new THREE.SphereGeometry(.1, 24, 18); skull.scale(.95, .8, 1.14); part(skull, skin, this.head); part(new THREE.SphereGeometry(.016, 10, 8), skin, this.head, .096, 0, -.012);
    for (const g of [1, -1]) part(new THREE.SphereGeometry(.0085, 8, 6), shoe, this.head, .087, g * .034, .018);
    const dome = new THREE.SphereGeometry(.118, 28, 14, 0, 7, 0, Math.PI / 2).rotateX(Math.PI / 2); dome.scale(1.08, .95, .95); part(dome, hat, this.head, 0, 0, .035);
    const brim = new THREE.CylinderGeometry(.128, .132, .012, 28).rotateX(Math.PI / 2); brim.scale(1.14, .95, 1); part(brim, hat, this.head, .016, 0, .038);
    this.legs = [1, -1].map(g => { const a = node(this.hip, 0, g * .088, 0); part(limb(.082, .058, .41), cloth, a); const b = node(a, 0, 0, -.42); part(limb(.058, .044, .38), cloth, b); const f = part(new THREE.CapsuleGeometry(.042, .14, 6, 12).rotateZ(Math.PI / 2), shoe, b, .055, 0, -.435); f.scale.z = .85; return [a, b]; });
    this.arms = [1, -1].map(g => { const a = node(this.back, 0, g * .178, .455); part(limb(.055, .042, .26), shirt, a); const b = node(a, 0, 0, -.27); part(limb(.04, .032, .21), skin, b); part(new THREE.SphereGeometry(.043, 12, 10), glove, b, .008, 0, -.25); return [a, b]; });
    this.tablet = part(new THREE.BoxGeometry(.012, .25, .175), M.glass, this.back, .33, 0, .22); this.tablet.rotation.y = -.9;
    const card = M.parcel.clone(); this.stuff.push(card); this.box = part(new THREE.BoxGeometry(.24, .30, .20), card, this.root);
    this.blob = new THREE.Mesh(new THREE.PlaneGeometry(.95, .8), new THREE.MeshBasicMaterial({ map: shade(), transparent: true, opacity: .4, depthWrite: false, color: '#0a0f14' })); this.blob.position.z = .003; this.blob.renderOrder = 2; this.root.add(this.blob); this.way = 0;
  }
  /** Somebody between the camera and the robot turns see-through. */
  fade(away, dt) {
    const to = away ? .16 : 1; this.seen = Math.abs(to - this.seen) < .02 ? to : this.seen + (to - this.seen) * (1 - Math.exp(-dt * 9));
    for (const m of this.stuff) { if (m.transparent !== this.seen < 1) { m.transparent = this.seen < 1; m.needsUpdate = true; } m.opacity = this.seen; }
  }
  /** walked: metres so far; busy: 0 standing .. 1 walking; lean: how far the back bends; hands: two points in the hall to hold, or null; box: carries a carton; reach: 0 .. 1, arms out to the shelf. */
  pose(x, y, yaw, walked, busy, { lean = 0, hands = null, tablet = false, box = false, reach = 0, z = 0 } = {}) {
    this.root.position.set(x, y, z); this.root.rotation.z = yaw;
    const a = walked * 2 * Math.PI / 1.36, s = Math.sin(a) * busy, swing = .50;
    this.hip.position.z = .90 - .02 * busy + .018 * busy * Math.cos(2 * a) - .16 * lean; this.hip.position.x = -.2 * lean; this.back.rotation.y = .04 * busy + 1.15 * lean; this.head.rotation.y = -.6 * lean + (tablet ? .35 : 0);
    this.legs.forEach(([u, l], k) => { const g = k ? -1 : 1, up = -g * s * swing, bend = busy * (.12 + .85 * Math.max(0, Math.sin(a * 1 + (k ? Math.PI : 0) + 1.1)) ** 2) + 1.05 * lean; u.rotation.y = up - .55 * lean; l.rotation.y = bend; });
    this.arms.forEach(([u, l], k) => { const g = k ? -1 : 1; u.rotation.set(-g * .07, g * s * .42 + .03, 0); l.rotation.set(0, -.22 - .25 * busy, 0); if (tablet) { u.rotation.y = -.55; l.rotation.y = -1.15; l.rotation.z = -g * .25; } });
    this.tablet.visible = tablet; this.box.visible = box; this.box.position.set(.34 + .1 * reach, 0, 1.12 + .12 * reach);
    if (box || reach > .05) { this.root.updateMatrixWorld(true); hands = [1, -1].map(g => this.root.localToWorld(this.box.position.clone().add(V(0, g * .165, 0)))); }
    if (hands) { this.root.updateMatrixWorld(true); this.arms.forEach(([u, l], k) => this.reach(u, l, hands[k])); }
  }
  /** Two-bone reach: shoulder and elbow angles that bring the hand to a point. */
  reach(u, l, target) {
    const p = u.parent.worldToLocal(target.clone()).sub(u.position), A = .27, B = .25, d = Math.min(p.length(), A + B - .004), dir = p.clone().normalize();
    const bend = Math.PI - Math.acos((A * A + B * B - d * d) / (2 * A * B)), off = Math.acos((A * A + d * d - B * B) / (2 * A * d));
    u.quaternion.setFromUnitVectors(V(0, 0, -1), dir).multiply(new THREE.Quaternion().setFromAxisAngle(V(0, 1, 0), off)); l.rotation.set(0, -bend, 0);
  }
}

/** The planned path, painted on the floor in the robot's colour, running towards the goal. */
export class PathLine {
  constructor(scene, color) {
    this.map = chevron(); this.mat = new THREE.MeshBasicMaterial({ color, map: this.map, transparent: true, opacity: .9, depthWrite: false, toneMapped: false, side: THREE.DoubleSide });
    this.mesh = new THREE.Mesh(new THREE.BufferGeometry(), this.mat); this.mesh.frustumCulled = false; this.mesh.renderOrder = 4;
    this.goal = new THREE.Mesh(new THREE.RingGeometry(.13, .18, 48), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: .95, depthWrite: false, toneMapped: false })); this.goal.renderOrder = 4; scene.add(this.mesh, this.goal); this.key = null;
  }
  hide() { this.mesh.visible = this.goal.visible = false; this.key = null; }
  show(points, from, floor, now, key) {
    this.mesh.visible = this.goal.visible = true; this.map.offset.x = -(now * 1.1 % 1);
    let k = 0, best = 1e9; for (let i = 0; i < points.length; i += 2) { const d = (points[i] - from.x) ** 2 + (points[i + 1] - from.y) ** 2; if (d < best) { best = d; k = i; } }
    const id = `${key}:${k}`; if (id === this.key) return; this.key = id;
    const P = [], U = [], I = [], w = .045; let s = 0;
    for (let i = k; i < points.length; i += 2) {
      const a = Math.max(i - 2, 0), b = Math.min(i + 2, points.length - 2), dx = points[b] - points[a], dy = points[b + 1] - points[a + 1], n = Math.hypot(dx, dy) || 1, x = points[i], y = points[i + 1], z = floor(x, y) + .008;
      if (i > k) s += Math.hypot(x - points[i - 2], y - points[i - 1]);
      P.push(x - dy / n * w, y + dx / n * w, z, x + dy / n * w, y - dx / n * w, z); U.push(s / .16, 1, s / .16, 0); if (i > k) { const q = P.length / 3; I.push(q - 4, q - 3, q - 2, q - 3, q - 1, q - 2); }
    }
    this.mesh.geometry.dispose(); const g = this.mesh.geometry = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(P, 3)); g.setAttribute('uv', new THREE.Float32BufferAttribute(U, 2)); g.setIndex(I);
    this.map.wrapS = THREE.RepeatWrapping; const n = points.length; this.goal.position.set(points[n - 2], points[n - 1], floor(points[n - 2], points[n - 1]) + .008);
  }
}
