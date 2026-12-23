// hall.mjs -- builds the warehouse from the simulation's own shapes: racks, cartons, belt, benches, walls. Many equal shapes are drawn in one go (instancing), which is what makes it run on a phone.
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { M, COLOR, surface, sign, shade, small } from './look.mjs';

const V = (...a) => new THREE.Vector3(...a), quat = q => new THREE.Quaternion(q[1], q[2], q[3], q[0]);
const place = g => new THREE.Matrix4().compose(V(...g.pos), quat(g.quat), g.kind === 'box' ? V(2 * g.size[0], 2 * g.size[1], 2 * g.size[2]) : V(g.size[0], g.size[0], 2 * g.size[1]));

export function hall(scene, S) {
  const [x0, x1, y0, y1] = S.size, group = new THREE.Group(); scene.add(group);
  const cube = new THREE.BoxGeometry(1, 1, 1), soft = new RoundedBoxGeometry(1, 1, 1, 2, .035), tube = new THREE.CylinderGeometry(1, 1, 1, small ? 20 : 36).rotateX(Math.PI / 2);
  const batches = new Map(), shadows = [], solid = [];
  const add = (geo, mat, matrix) => { const k = geo.uuid + mat.uuid; if (!batches.has(k)) batches.set(k, { geo, mat, list: [] }); batches.get(k).list.push(matrix); };
  const cones = [];
  for (const g of S.hall) {
    if (/^(wall|band)_/.test(g.name ?? '') || g.name?.startsWith('hatch')) continue;                 // drawn below, seen from inside only
    if (/^(STATION|SHELF|DISPATCH|MINGLE|GOODSIN)/.test(g.mat ?? '')) { floorSign(g); continue; }
    if (g.kind === 'box' && g.size[2] < .0005) { stripe(g); continue; }
    if (g.kind === 'box' && g.size[1] < .02 && g.pos[1] > y1 - .05) continue;               // roller doors: drawn below with their slats
    if (g.kind === 'cylinder' && g.size[0] < .09) { cones.push(g); continue; }
    add(g.kind === 'box' ? (g.mat?.startsWith('carton') ? soft : cube) : tube, surface(g), place(g));
    if (g.kind === 'box' && g.pos[2] - g.size[2] < .14 && g.size[0] * g.size[1] > .004) shadows.push([g.pos, g.size]);
    if (g.kind === 'cylinder' && g.pos[2] < .5) shadows.push([g.pos, [g.size[0], g.size[0]]]);
    if (g.pos[2] + (g.size[2] || g.size[1]) > .5) solid.push(g);
  }
  function floorSign(g) {
    const text = { STATION: g.mat.at(-1), SHELF: g.mat.slice(5), DISPATCH: 'DISPATCH', MINGLE: 'MINGLE', GOODSIN: 'GOODS IN' }[g.mat.replace(/^(STATION|SHELF).+$/, '$1')];
    const back = { DISPATCH: '#2f8f57', MINGLE: COLOR.mingle }[g.mat] ?? '#515961';
    decal(g.pos[0], g.pos[1], 2 * g.size[0], 2 * g.size[1], new THREE.MeshStandardMaterial({ map: sign(text, back), transparent: true, roughness: .7 }), .003);
  }
  function stripe(g) {
    const [r, a, b] = g.color, color = b > .7 && r > .5 ? COLOR.mingle : r > .9 ? '#e7b416' : a > .6 ? '#2f8f57' : '#fff';
    decal(g.pos[0], g.pos[1], 2 * g.size[0], 2 * g.size[1], stripe[color] ??= new THREE.MeshStandardMaterial({ color, roughness: .65, transparent: true, opacity: .9 }), .002);
  }
  function decal(x, y, w, h, mat, z) {
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), mat); m.position.set(x, y, z); m.receiveShadow = true; mat.polygonOffset = true; mat.polygonOffsetFactor = -2; group.add(m); return m;
  }
  for (const { geo, mat, list } of batches.values()) {
    const m = new THREE.InstancedMesh(geo, mat, list.length); list.forEach((q, i) => m.setMatrixAt(i, q));
    m.castShadow = m.receiveShadow = true; group.add(m);
  }
  // traffic cones: the simulation stacks discs, the eye wants a cone
  const at = {}; for (const c of cones) (at[`${c.pos[0]},${c.pos[1]}`] ??= []).push(c);
  for (const k in at) {
    const [x, y] = k.split(',').map(Number), p = [V(.095, .02), V(.03, .40), V(.022, .41), V(0, .41)], body = new THREE.Mesh(new THREE.LatheGeometry(p.map(q => new THREE.Vector2(q.x, q.y)), 28).rotateX(Math.PI / 2), surface({ color: [.95, .35, .05] }));
    const ring = (z0, z1) => new THREE.Mesh(new THREE.CylinderGeometry(.095 - (z1 - .02) * .171 + .002, .095 - (z0 - .02) * .171 + .002, z1 - z0, 28, 1, true).rotateX(Math.PI / 2).translate(0, 0, (z0 + z1) / 2), surface({ color: [.96, .96, .95] }));
    const g = new THREE.Group(); g.add(body, ring(.15, .21), ring(.27, .32)); g.position.set(x, y, 0); g.traverse(o => { o.castShadow = true; }); group.add(g);
  }
  // floor, with the hall's own darkness under everything that stands on it
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(x1 - x0 + 40, y1 - y0 + 40), M.floor); floor.position.set((x0 + x1) / 2, (y0 + y1) / 2, 0); floor.receiveShadow = true;
  const uv = floor.geometry.attributes.uv; for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * (x1 - x0 + 40) / 4, uv.getY(i) * (y1 - y0 + 40) / 4);
  group.add(floor);
  const dim = new THREE.InstancedMesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: shade(), transparent: true, opacity: .34, depthWrite: false, toneMapped: false, color: '#0a0f14' }), shadows.length);
  shadows.forEach(([p, s], i) => dim.setMatrixAt(i, new THREE.Matrix4().compose(V(p[0], p[1], .0012), new THREE.Quaternion(), V(2 * s[0] + .42, 2 * s[1] + .42, 1)))); dim.renderOrder = 1; group.add(dim);

  // walls face inwards: from outside you look through them
  const H = 4.2, wall = (w, x, y, a) => {
    const g = new THREE.Group(); g.position.set(x, y, 0); g.rotation.z = a;
    const part = (z0, z1, mat) => { const p = new THREE.PlaneGeometry(w, z1 - z0).rotateX(Math.PI / 2), u = p.attributes.uv; for (let i = 0; i < u.count; i++) u.setX(i, u.getX(i) * w / 4); const m = new THREE.Mesh(p, mat); m.position.z = (z0 + z1) / 2; m.receiveShadow = true; g.add(m); };
    part(0, .6, M.band); part(.6, H, M.wall);
    const kerb = new THREE.Mesh(new THREE.PlaneGeometry(w, .5), new THREE.MeshBasicMaterial({ map: gutter(), transparent: true, opacity: .5, depthWrite: false })); kerb.position.set(0, -.25, .0014); g.add(kerb);
    group.add(g); return g;
  };
  wall(x1 - x0, (x0 + x1) / 2, y1, 0); wall(x1 - x0, (x0 + x1) / 2, y0, Math.PI); wall(y1 - y0, x1, (y0 + y1) / 2, -Math.PI / 2); wall(y1 - y0, x0, (y0 + y1) / 2, Math.PI / 2);
  // roller doors on the far wall
  for (const x of [2.9, 11.0]) {
    const w = 2.0, h = 2.5, slats = new THREE.InstancedMesh(new THREE.BoxGeometry(w, .03, .105), M.door, 23);
    for (let i = 0; i < 23; i++) slats.setMatrixAt(i, new THREE.Matrix4().makeTranslation(x, y1 - .02, .06 + i * .108)); slats.receiveShadow = true; group.add(slats);
    for (const g of [-1, 1]) { const p = new THREE.Mesh(new THREE.BoxGeometry(.09, .1, h + .1), M.dark); p.position.set(x + g * (w / 2 + .045), y1 - .05, h / 2); group.add(p); }
    const top = new THREE.Mesh(new THREE.BoxGeometry(w + .3, .32, .34), M.steel); top.position.set(x, y1 - .16, h + .17); top.castShadow = true; group.add(top);
  }
  // the hatches of the two conveyors: strips of clear plastic
  const strip = new THREE.MeshPhysicalMaterial({ color: '#d9ecf2', roughness: .15, transparent: true, opacity: .38 });
  for (const [, by] of [S.belt, S.out]) {
  const hole = new THREE.Mesh(new THREE.PlaneGeometry(.95, 1.25).rotateX(Math.PI / 2).rotateZ(Math.PI / 2), new THREE.MeshBasicMaterial({ color: '#10151a' })); hole.position.set(x0 + .004, by, .62); group.add(hole);
  for (let i = 0; i < 9; i++) { const s = new THREE.Mesh(new THREE.BoxGeometry(.006, .1, .78), strip); s.position.set(x0 + .03 + (i % 2) * .012, by - .42 + i * .105, .84); group.add(s); }
  for (const g of [-1, 1]) { const p = new THREE.Mesh(new THREE.BoxGeometry(.07, .06, 1.3), M.hazard); p.position.set(x0 + .035, by + g * .5, .65); group.add(p); }
  }
  // roof with light bands, only seen when you look up from inside
  const roof = new THREE.Mesh(new THREE.PlaneGeometry(x1 - x0, y1 - y0).rotateX(Math.PI), new THREE.MeshStandardMaterial({ color: '#d5dadd', roughness: .9 })); roof.position.set((x0 + x1) / 2, (y0 + y1) / 2, H); group.add(roof);
  for (let i = 0; i < 4; i++) { const b = new THREE.Mesh(new THREE.PlaneGeometry(.7, y1 - y0 - 1).rotateX(Math.PI), new THREE.MeshBasicMaterial({ color: '#ffffff' })); b.position.set(x0 + 2 + i * 3.6, (y0 + y1) / 2, H - .02); group.add(b); }

  // cut the view free: which big things stand between the camera and a robot
  const boxes = solid.map(g => { const r = g.kind === 'box' ? g.size : [g.size[0], g.size[0], g.size[1]]; return new THREE.Box3(V(g.pos[0] - r[0], g.pos[1] - r[1], g.pos[2] - r[2]), V(g.pos[0] + r[0], g.pos[1] + r[1], g.pos[2] + r[2])); });
  return { group, boxes };
}
let g_;
function gutter() {                                                                       // soft dark line where wall meets floor
  if (g_) return g_;
  const c = document.createElement('canvas'); c.width = 4; c.height = 64; const g = c.getContext('2d'), q = g.createLinearGradient(0, 0, 0, 64); q.addColorStop(0, 'rgba(10,15,20,.75)'); q.addColorStop(1, 'rgba(10,15,20,0)'); g.fillStyle = q; g.fillRect(0, 0, 4, 64); return g_ = new THREE.CanvasTexture(c);
}

/** Things that move: parcels, the net, the load; and the stands, which only stand there. */
export function things(scene, S, run) {
  const grey = surface({ color: [.43, .48, .52] });                                        // ordered boxes: the grey of their numbers on the operator's screen
  const out = {}, cube = new THREE.BoxGeometry(1, 1, 1), soft = new RoundedBoxGeometry(1, 1, 1, 3, .04);
  for (const b of S.bodies) {
    const moves = run.info.things.includes(b.name), k = b.name.match(/^parcel(\d+)/)?.[1];
    if (b.free && !moves) continue;
    const g = new THREE.Group(); g.position.set(...b.pos); g.quaternion.copy(quat(b.quat));
    for (const q of b.geoms) {
      const m = new THREE.Mesh(b.free && b.name !== 'carriage' ? soft : cube, k !== undefined ? (run.info.boxes[k][1] in S.shelves ? grey : M.parcel) : b.name === 'carriage' ? M.net : surface(q));
      m.applyMatrix4(place(q)); m.castShadow = m.receiveShadow = true; g.add(m);
    }
    if (k !== undefined) {                                                                // number and workstation, as on the list
      const [n, to] = run.info.boxes[k], t = label(n, to in S.shelves ? '' : to);
      for (const a of [0, Math.PI]) { const f = new THREE.Mesh(new THREE.PlaneGeometry(.085, .085).rotateX(Math.PI / 2), t); f.rotation.z = a; f.position.set(0, a ? .0508 : -.0508, .01); g.add(f); }
      const top = new THREE.Mesh(new THREE.PlaneGeometry(.085, .085), t); top.position.z = .0708; g.add(top);
    }
    scene.add(g); if (moves) out[b.name] = g; else (out.still ??= []).push(g);
  }
  if (run.info.story) out.ropes = S.ropes.map(p => { const l = new THREE.Mesh(new THREE.BufferGeometry(), M.cord); l.userData = p; l.frustumCulled = false; scene.add(l); return l; });
  return out;
}
function label(n, to) {
  const c = document.createElement('canvas'); c.width = c.height = 128; const g = c.getContext('2d'); g.fillStyle = '#fbfaf7'; g.fillRect(0, 0, 128, 128); g.fillStyle = '#15181b'; g.font = '700 84px Barlow, "Segoe UI", sans-serif'; g.textAlign = 'center'; g.fillText(n, to ? 44 : 64, 92); if (to) g.fillRect(82, 16, 34, 96); g.fillStyle = '#fff'; g.font = '700 34px Barlow, "Segoe UI", sans-serif'; g.fillText(to, 99, 76);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 4; return new THREE.MeshStandardMaterial({ map: t, roughness: .7 });
}
