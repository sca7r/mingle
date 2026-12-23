// look.mjs -- materials and painted textures of the hall. Shapes and places come from the simulation (assets/scene.json); only the surfaces are made here.
import * as THREE from 'three';

export const COLOR = { zing: '#d9480f', ming: '#1660c4', mingle: '#8f1d6e', safe: '#12b76a', clear: '#f04438' };
export const small = matchMedia('(max-width: 820px), (pointer: coarse)').matches;

const noise = (seed => () => (seed = (seed * 16807) % 2147483647) / 2147483647)(7);
function paint(w, h, draw, { repeat, color = true, wrap = true } = {}) {
  const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d'), w, h);
  const t = new THREE.CanvasTexture(c);
  if (color) t.colorSpace = THREE.SRGBColorSpace;
  if (wrap) t.wrapS = t.wrapT = THREE.RepeatWrapping;
  if (repeat) t.repeat.set(...repeat);
  t.anisotropy = small ? 4 : 8;
  return t;
}
function speckle(g, w, h, n, colors, r0, r1, alpha) {
  for (let i = 0; i < n; i++) {
    g.globalAlpha = alpha * noise(); g.fillStyle = colors[Math.floor(noise() * colors.length)];
    const r = r0 + noise() ** 3 * (r1 - r0); g.beginPath(); g.arc(noise() * w, noise() * h, r, 0, 7); g.fill();
  }
  g.globalAlpha = 1;
}

// ---- floor: power-floated concrete, 4 m of it per tile ----
const S = small ? 1024 : 2048;
const floorColor = () => paint(S, S, (g, w, h) => {
  g.fillStyle = '#b9bcbd'; g.fillRect(0, 0, w, h);
  g.filter = `blur(${S / 40}px)`; speckle(g, w, h, 260, ['#a6aaac', '#c9cbcb', '#b0b3b3', '#cfd1d0'], S / 60, S / 7, .55); g.filter = 'none';
  speckle(g, w, h, 9000, ['#8f9496', '#d5d7d6', '#9da1a2'], .4, 1.7, .5);
  g.strokeStyle = 'rgba(70,76,80,.18)'; g.lineWidth = 1;                 // hairline cracks and tyre marks
  for (let i = 0; i < 5; i++) { let x = noise() * w, y = noise() * h; g.beginPath(); g.moveTo(x, y); for (let k = 0; k < 14; k++) g.lineTo(x += (noise() - .4) * 34, y += (noise() - .5) * 40); g.stroke(); }
  g.fillStyle = 'rgba(66,71,75,.75)'; g.fillRect(0, 0, w, S / 340); g.fillRect(0, 0, S / 340, h);        // sawn joints
}, { repeat: [1, 1] });
const floorRough = () => paint(512, 512, (g, w, h) => {
  g.fillStyle = '#7d7d7d'; g.fillRect(0, 0, w, h); g.filter = 'blur(10px)'; speckle(g, w, h, 200, ['#5b5b5b', '#a9a9a9', '#8b8b8b'], 8, 70, .6); g.filter = 'none';
}, { color: false });

// ---- cardboard: one picture per carton type, the same on all sides ----
const KRAFT = ['#c49864', '#b58958', '#cda573', '#aa8054', '#bc9262'];
const carton = k => paint(256, 256, (g, w, h) => {
  g.fillStyle = KRAFT[k]; g.fillRect(0, 0, w, h);
  g.globalAlpha = .05; g.fillStyle = '#5a3a1a'; for (let x = 0; x < w; x += 4) g.fillRect(x, 0, 1.4, h); g.globalAlpha = 1;
  speckle(g, w, h, 700, ['#8a6236', '#e3c08f'], .3, 1.2, .35);
  g.fillStyle = 'rgba(232,214,180,.62)'; g.fillRect(0, 112, w, 30); g.fillStyle = 'rgba(255,255,255,.18)'; g.fillRect(0, 114, w, 3);      // tape
  const x = 18 + k * 21, y = k % 2 ? 160 : 34;                             // label
  g.fillStyle = '#f7f5f0'; g.fillRect(x, y, 92, 58); g.fillStyle = '#26282b'; g.fillRect(x + 7, y + 7, 44, 5); g.fillRect(x + 7, y + 16, 30, 3);
  for (let i = 0, b = x + 7; b < x + 82; i++) { const q = 1 + Math.floor(noise() * 4); if (i % 2) g.fillRect(b, y + 27, q, 23); b += q; }
  g.strokeStyle = 'rgba(70,45,20,.6)'; g.lineWidth = 3; const a = k % 2 ? 190 : 200, b = k % 2 ? 60 : 190;                                    // this side up
  for (const q of [0, 20]) { g.beginPath(); g.moveTo(a + q, b + 30); g.lineTo(a + q, b); g.moveTo(a + q - 6, b + 8); g.lineTo(a + q, b); g.lineTo(a + q + 6, b + 8); g.stroke(); }
});
const slots = () => paint(64, 256, (g, w, h) => { g.fillStyle = '#fff'; g.fillRect(0, 0, w, h); g.fillStyle = '#1b2f55'; for (let y = 6; y < h; y += 32) { g.beginPath(); g.roundRect(24, y, 16, 20, 4); g.fill(); } }, { repeat: [1, 3] });
const panels = () => paint(512, 64, (g, w, h) => { g.fillStyle = '#fff'; g.fillRect(0, 0, w, h); for (let x = 0; x < w; x += 32) { const q = g.createLinearGradient(x, 0, x + 32, 0); q.addColorStop(0, 'rgba(60,70,80,.20)'); q.addColorStop(.12, 'rgba(255,255,255,0)'); q.addColorStop(.88, 'rgba(255,255,255,0)'); q.addColorStop(1, 'rgba(60,70,80,.12)'); g.fillStyle = q; g.fillRect(x, 0, 32, h); } });
const hazard = () => paint(128, 128, (g, w, h) => { g.fillStyle = '#f2c11d'; g.fillRect(0, 0, w, h); g.fillStyle = '#1d1e20'; for (let x = -128; x < 256; x += 64) { g.beginPath(); g.moveTo(x, 128); g.lineTo(x + 32, 128); g.lineTo(x + 160, 0); g.lineTo(x + 128, 0); g.fill(); } }, { repeat: [18, 1] });
export const sign = (text, back) => paint(1024, Math.round(1024 * (text.length > 1 ? .25 : .5)), (g, w, h) => {
  g.fillStyle = back; g.beginPath(); g.roundRect(4, 4, w - 8, h - 8, h * .12); g.fill();
  g.fillStyle = '#fff'; g.font = `600 ${h * .66}px Barlow, "Segoe UI", sans-serif`; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(text, w / 2, h * .54);
  g.globalCompositeOperation = 'destination-out'; speckle(g, w, h, 500, ['#000'], .5, 3.4, .5);           // worn by wheels
}, { wrap: false });
export const shade = () => paint(128, 128, (g, w, h) => { const q = g.createRadialGradient(64, 64, 6, 64, 64, 64); q.addColorStop(0, 'rgba(0,0,0,1)'); q.addColorStop(.45, 'rgba(0,0,0,.62)'); q.addColorStop(1, 'rgba(0,0,0,0)'); g.fillStyle = q; g.fillRect(0, 0, w, h); }, { wrap: false });
export const chevron = () => paint(64, 64, (g, w, h) => { g.clearRect(0, 0, w, h); g.fillStyle = '#fff'; g.globalAlpha = .5; g.fillRect(0, 0, w, h); g.globalAlpha = 1; g.beginPath(); g.moveTo(14, 8); g.lineTo(40, 32); g.lineTo(14, 56); g.lineTo(28, 56); g.lineTo(54, 32); g.lineTo(28, 8); g.fill(); });

const std = o => new THREE.MeshStandardMaterial(o);
export const M = {
  floor: std({ map: floorColor(), roughnessMap: floorRough(), roughness: .92, metalness: .04, envMapIntensity: .75 }),
  carton: KRAFT.map((_, k) => std({ map: carton(k), roughness: .88 })),
  parcel: std({ map: carton(2), roughness: .85 }),
  post: std({ color: '#2c52a0', map: slots(), roughness: .42, metalness: .35 }),
  beam: std({ color: '#ec5f12', roughness: .38, metalness: .2 }),
  deck: std({ color: '#a9afb3', roughness: .5, metalness: .55 }),
  steel: std({ color: '#7d868d', roughness: .5, metalness: .6 }),
  dark: std({ color: '#2a2d31', roughness: .6, metalness: .3 }),
  wood: std({ color: '#c8a06b', roughness: .8 }),
  bench: std({ color: '#d9bd92', roughness: .55 }),
  wall: std({ color: '#eef1f2', map: panels(), roughness: .7, metalness: .05 }),
  band: std({ color: '#4c7192', map: panels(), roughness: .62 }),
  door: std({ color: '#c6ccd1', roughness: .45, metalness: .35 }),
  hazard: std({ map: hazard(), roughness: .6 }),
  belt: std({ color: '#24272a', roughness: .75 }),
  net: std({ color: '#3d434a', roughness: .7 }),
  cord: std({ color: '#f07f1f', roughness: .6 }),
  shell: { zing: new THREE.MeshPhysicalMaterial({ color: '#f2f3f1', roughness: .38, clearcoat: .45, clearcoatRoughness: .35 }), ming: new THREE.MeshPhysicalMaterial({ color: '#3f83d6', roughness: .36, clearcoat: .5, clearcoatRoughness: .3 }) },
  arm: { zing: std({ color: '#e4e6e4', roughness: .42 }), ming: std({ color: '#3575c6', roughness: .4 }) },
  plate: std({ color: '#f4f5f3', roughness: .5 }),
  rubber: std({ color: '#26282b', roughness: .85 }),
  joint: { zing: std({ color: COLOR.zing, roughness: .4 }), ming: std({ color: '#dfe7f1', roughness: .4 }) },
  glass: std({ color: '#0b0d10', roughness: .12, metalness: .4 }),
};
for (const m of [M.wall, M.band]) m.side = THREE.FrontSide;

/** Which surface a simulated part gets, from its name, material or colour. */
export function surface(g) {
  if (g.mat?.startsWith('carton')) return M.carton[+g.mat.at(-1)];
  if (g.mat === 'hazard') return M.hazard;
  if (g.name === 'belt_bed') return M.belt;
  if (g.name?.startsWith('ramp')) return M.steel;
  const [r, a, b] = g.color, is = (x, y, z) => Math.abs(r - x) + Math.abs(a - y) + Math.abs(b - z) < .03;
  if (is(.12, .27, .55)) return M.post;
  if (is(.93, .42, .08)) return M.beam;
  if (is(.62, .64, .66)) return M.deck;
  if (is(.62, .47, .30) || is(.68, .52, .34)) return M.wood;
  if (is(.80, .68, .50) || is(.55, .42, .30)) return M.bench;
  if (is(.36, .38, .42) || is(.40, .40, .45)) return M.dark;
  if (is(.80, .83, .86) || is(.62, .66, .70)) return M.door;
  const key = g.color.join(); return (surface.made ??= {})[key] ??= std({ color: new THREE.Color().setRGB(r, a, b, THREE.SRGBColorSpace), roughness: .5 });
}
