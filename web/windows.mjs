// windows.mjs -- the four windows: operator's screen, visual SLAM, path planning, ROS 2. They show what was recorded, nothing else; where there is nothing yet, they say so.
import { last } from './run.mjs';

const $ = (sel, el = document) => el.querySelector(sel), NAME = { zing: 'Zing', ming: 'Ming' }, INK = '#15191d', SOFT = '#4d565e';
const HEX = { zing: '#d9480f', ming: '#1660c4', mingle: '#8f1d6e' };
const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const set = (el, html) => { if (el.dataset.was !== html) { el.innerHTML = html; el.dataset.was = html; } };
const chip = who => `<b class="chip ${who}">${who === 'mingle' ? 'M+Z' : NAME[who][0]}</b>`;
const canvas = (el, w, h) => { const c = document.createElement('canvas'), k = Math.min(devicePixelRatio, 2); c.width = w * k; c.height = h * k; c.style.aspectRatio = `${w}/${h}`; const g = c.getContext('2d'); g.scale(k, k); el.append(c); return g; };

export function makeWindows(S, base) {
  const body = id => $(`#w-${id} .body`), op = body('operator'), slam = body('slam'), path = body('path'), ros = body('ros');
  let run, pictures;

  // ---- 1. operator's screen ----
  const DOCK = [['PAIR', 'Pair by radio'], ['MEET', "See each other's tag, arms up"], ['ALIGN', 'Turn to face each other'], ['INSERT', 'Close in'], ['SQUEEZE', 'Squeeze to lock'], ['TUG', 'Tug test'], ['MINGLE', 'Locked: they are Mingle']];
  const NOW = { fetches: 'is being fetched', waits: 'next in line', picks: 'is being picked up', carries: 'on its way', places: 'is being put down' };
  function operator(t, now) {
    const L = run.info.log, round = now.round, peer = run.info.peer[last(run.info.peer, t)]?.slice(1) ?? ['SOLO', 'SOLO'];
    const state = peer.includes('SOLO') && !now.joined ? null : peer[0], table = (head, rows) => `<table><thead><tr>${head.map(h => `<th>${h}</th>`).join('')}</tr></thead><tbody>${rows.map(r => `<tr>${r.map(c => `<td>${c}</td>`).join('')}</tr>`).join('')}</tbody></table>`;
    let html = round.kind === 'mingle' ? '<p class="order">“Mingle: 5 kg for dispatch”</p>' : '';
    if (state) {
      const k = DOCK.findIndex(d => d[0] === state);
      html += `<ul class="steps">${DOCK.map(([, text], i) => `<li class="${k < 0 || i < k || state === 'MINGLE' ? 'done' : i === k ? 'on' : ''}">${text}</li>`).join('')}</ul>`;
    } else if (round.kind === 'mingle') {
      const parted = L.some(e => e.state === 'parted' && e.t <= t && e.t >= round.from);
      html += table(['Load', 'To', 'Robot', 'Now'], [['<b class="chip">5 kg</b>', 'Dispatch', chip('mingle'), parted ? '✓ delivered' : 'waits for Mingle']]);
    } else {
      for (const door of [true, false]) {                                // two jobs at the same time: what is being done now, and how far it is
        const boxes = run.info.boxes.filter(([, place]) => door === place in S.stations), done = n => L.some(e => e.box === n && e.t <= t && e.state === 'delivered'), left = boxes.filter(([n]) => !done(n));
        const rows = left.slice(0, 1).map(([n, place]) => { const e = L.findLast(e => e.box === n && e.t <= t && e.state), who = e?.who.toLowerCase(); return `<li><b class="chip">${n}</b><span>${door ? 'to workstation' : 'from shelf'} ${place}</span>${who ? chip(who) : ''}<em>${NOW[e?.state] ?? 'is next'}</em></li>`; });
        html += `<p class="order">${door ? '“Empty the delivery at the door”' : 'Orders from the network'}</p><ul class="jobs">${rows.join('')}<li class="sum">${boxes.length - left.length} of ${boxes.length} ${door ? 'delivered' : 'sent out'}</li></ul>`;
      }
    }
    set(op, html);
  }

  // ---- 2. visual SLAM ----
  slam.innerHTML = '<div class="whose"></div>'; const sg = canvas(slam, 320, 230); slam.insertAdjacentHTML('beforeend', '<dl class="facts"></dl><div class="key"><span><i style="--k:#e7a100;height:10px;border-radius:50%;width:10px"></i>visual words: points it can recognise again</span></div>');
  function slamView(t, who) {
    const R = run.info.robots[who], i = last(R.pictures, t, x => x); set($('.whose', slam), `${chip(who)} What ${NAME[who]}'s left front camera sees`);
    sg.fillStyle = '#e9edef'; sg.fillRect(0, 0, 320, 230);
    if (i >= 0) {
      const [w, h] = R.picture, img = pictures.get(who, Math.floor(i / R.strip)), dw = 146, dh = 230;
      if (img.complete && img.naturalWidth) sg.drawImage(img, (i % R.strip) * w, 0, w, h, 0, 0, dw, dh);
      let W = [], j = i; while (j >= 0 && i - j < 4 && !(W = R.words[j]).length) j--;
      if (j === i) { sg.strokeStyle = '#ffb400'; sg.lineWidth = 1.4; for (let q = 0; q < W.length; q += 2) { sg.beginPath(); sg.arc(W[q] * dw / w, W[q + 1] * dh / h, 2.6, 0, 7); sg.stroke(); } }
      // the places it remembers, seen from above, and where it believes it is
      const [x0, x1, y0, y1] = S.size, s = 164 / Math.max(x1 - x0, 1), X = x => 152 + (x - x0) * s, Y = y => 172 - (y - y0) * s, m = R.map;
      const mi = pictures.map(who); if (mi.complete) sg.drawImage(mi, X(m.x), Y(m.y + m.h * m.res), m.w * m.res * s, m.h * m.res * s);
      sg.fillStyle = '#7d8a93'; for (let q = 0; q < (R.places?.length ?? 0); q += 2) { sg.beginPath(); sg.arc(X(R.places[q]), Y(R.places[q + 1]), 1.3, 0, 7); sg.fill(); }
      const [bx, by, a] = run.get(`${who}.believes`); arrow(sg, X(bx), Y(by), a, 6, HEX[who]);
      sg.fillStyle = SOFT; sg.font = '500 12px Barlow, sans-serif'; sg.fillText('Places it remembers', 154, 18);
    }
    const e = R.error[Math.min(R.error.length - 1, Math.floor(run.i / 12))], c = last(R.known, t), known = R.known[c], start = run.info.log.find(q => q.who === NAME[who] && q.state === 'free'), lost = !start || start.t > t;
    set($('.facts', slam), `<dt>Knows where it is</dt><dd>${lost ? 'not yet, looks round' : 'yes'}</dd><dt>Place last confirmed</dt><dd>${known ? `${known[1]}, ${Math.max(0, t - known[0]).toFixed(0)} s ago` : 'nothing yet'}</dd><dt>Position error</dt><dd>${lost ? 'nothing yet' : `${Math.round(100 * e)} cm`}</dd>`);
  }
  function arrow(g, x, y, a, r, color) { g.save(); g.translate(x, y); g.rotate(-a); g.beginPath(); g.moveTo(r * 1.5, 0); g.lineTo(-r, r * .85); g.lineTo(-r * .55, 0); g.lineTo(-r, -r * .85); g.closePath(); g.lineWidth = 2.5; g.strokeStyle = '#fff'; g.stroke(); g.fillStyle = color; g.fill(); g.restore(); }

  // ---- 3. path planning ----
  path.innerHTML = '<div class="whose"></div>'; const [x0, x1, y0, y1] = S.size, PW = 320, k = PW / (x1 - x0 + .3), PH = Math.round((y1 - y0 + .3) * k), pg = canvas(path, PW, PH);
  path.insertAdjacentHTML('beforeend', '<dl class="facts"></dl><div class="key"><span><i style="--k:#c0262d"></i>lidar, seen now</span><span><i class="own"></i>planned path</span><span><i style="--k:#463c34"></i>on the map</span></div>');
  const X = x => (x - x0 + .15) * k, Y = y => PH - (y - y0 + .15) * k;
  function pathView(t, who, now) {
    const lead = now.joined ? 'zing' : who, R = run.info.robots[lead], m = R.map, color = now.joined ? HEX.mingle : HEX[who]; set($('.whose', path), now.joined ? `${chip('mingle')} Mingle: Zing plans for both` : `${chip(who)} ${NAME[who]}'s map and plan`); $('.own', path).style.setProperty('--k', color);
    pg.fillStyle = '#e1e6e8'; pg.fillRect(0, 0, PW, PH); const img = pictures.map(lead); if (img.complete) { pg.imageSmoothingEnabled = false; pg.drawImage(img, X(m.x), Y(m.y + m.h * m.res), m.w * m.res * k, m.h * m.res * k); }
    const p = now.plan[lead], [bx, by, a] = run.get(`${lead}.believes`), i = last(R.scans, t), sc = i >= 0 && t - R.scans[i][0] < 2 ? R.scans[i][1] : null;
    if (sc) { const c = Math.cos(a), s = Math.sin(a); pg.fillStyle = '#c0262d'; for (let q = 0; q < sc.length; q += 2) pg.fillRect(X(bx + c * sc[q] - s * sc[q + 1]) - .9, Y(by + s * sc[q] + c * sc[q + 1]) - .9, 1.8, 1.8); }
    let left = 0;
    if (p) { pg.strokeStyle = color; pg.lineWidth = 3; pg.lineJoin = 'round'; pg.beginPath(); let best = 1e9, q0 = 0; for (let q = 0; q < p.length; q += 2) { const d = Math.hypot(p[q] - bx, p[q + 1] - by); if (d < best) { best = d; q0 = q; } } pg.moveTo(X(bx), Y(by)); for (let q = q0; q < p.length; q += 2) { pg.lineTo(X(p[q]), Y(p[q + 1])); if (q > q0) left += Math.hypot(p[q] - p[q - 2], p[q + 1] - p[q - 1]); } pg.stroke(); pg.beginPath(); pg.arc(X(p.at(-2)), Y(p.at(-1)), 5, 0, 7); pg.fillStyle = '#fff'; pg.fill(); pg.stroke(); }
    const other = who === 'zing' ? 'ming' : 'zing', o = run.get(`${other}.believes`); if (!now.joined) arrow(pg, X(o[0]), Y(o[1]), o[2], 5, HEX[other]); arrow(pg, X(bx), Y(by), a, 7, color);
    const v = run.get('vel')[lead === 'zing' ? 0 : 2];
    set($('.facts', path), `<dt>To the goal</dt><dd>${p ? `${left.toFixed(1)} m` : 'no goal now'}</dd><dt>Speed</dt><dd>${Math.abs(v).toFixed(2)} m/s</dd>`);
  }

  // ---- 4. ROS 2 ----
  function rosView(t, who, now) {
    const R = run.info.robots[who], v = run.get('vel').slice(who === 'zing' ? 0 : 2, who === 'zing' ? 2 : 4), step = now.step[who], fresh = (list, s) => { const i = last(list, t); return i >= 0 && t - list[i][0] < s; }, peer = now.peer[who];
    const lost = !run.info.log.some(q => q.who === NAME[who] && q.state === 'free' && q.t <= t);
    const nodes = [['rtabmap', true], ['position filter', true], ['floor edges', true], ['wake up', lost], ['planner_server', fresh(R.plans, 1.5)], ['controller_server', !!now.plan[who] && Math.hypot(...v) > .02], ['pick and place', !!step], ['docking', peer !== 'SOLO'], ['brain', true], ['balance', true]];
    const line = e => `<li><b class="${e.who.toLowerCase()}">${e.t.toFixed(0).padStart(4)}</b> ${esc(short(e))}</li>`, L = run.info.log, n = last(L, t, e => e.t);
    set(ros, `<div class="whose">${chip(who)} Nodes in ${NAME[who]}'s own ROS domain</div><ul class="nodes ${who}">${nodes.map(([name, on]) => `<li class="${on ? 'on' : ''}">${name}</li>`).join('')}</ul><dl class="facts"><dt>/cmd_vel</dt><dd>${v[0].toFixed(2)} m/s&ensp;${v[1].toFixed(2)} rad/s</dd><dt>Arm controller</dt><dd>${step ? esc(step.replace(' ', ': ')) : 'idle'}</dd></dl><ul class="radio" aria-label="Radio messages">${L.slice(Math.max(0, n - 5), n + 1).map(line).join('') || '<li>nothing yet</li>'}</ul>`);
  }
  const short = e => { if (!e.raw) return e.dock ? `${e.who.toLowerCase()} state=${e.dock}` : e.list ? `${e.who.toLowerCase()} ${e.who === 'Network' ? 'orders' : 'unload'} ${JSON.stringify(e.list).replace(/"/g, '')}` : `${e.who.toLowerCase()}: ${e.text}`; const m = JSON.parse(e.raw); return `${m.who} ${m.state}${m.bid ? ` bid=${m.bid} eta=${m.eta}s` : ''}${m.box ? ` box=${m.box} to=${m.to}` : ''}`; };

  return {
    use(r) {
      run = r; const strips = {}, maps = {}, load = src => Object.assign(new Image(), { src });
      pictures = { get: (who, n) => { if (n + 1 < Math.ceil(r.info.robots[who].pictures.length / r.info.robots[who].strip)) strips[who + (n + 1)] ??= load(`${base}${r.name}/${who}_${n + 1}.webp`); return strips[who + n] ??= load(`${base}${r.name}/${who}_${n}.webp`); }, map: who => maps[who] ??= load(r.info.robots[who].map.png) };
    },
    draw(t, who, now, open) { if (open('operator')) operator(t, now); if (open('slam')) slamView(t, who); if (open('path')) pathView(t, who, now); if (open('ros')) rosView(t, who, now); },
  };
}
