// run.mjs -- one recorded run: unpacks the motion file and gives any value at any time, blended between two frames. No three.js in here, so test.mjs can use it.

export async function gunzip(buffer) {
  return new Response(new Blob([buffer]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
}

/** Whole numbers, stored as the change from frame to frame, back to real units. */
export function unpack(head, buffer) {
  const out = {};
  for (const [name, h] of Object.entries(head)) {
    const raw = new (h.wide ? Int32Array : Int16Array)(buffer, h.at, h.n * h.k), columns = [];
    for (let k = 0; k < h.k; k++) {
      const c = new Float32Array(h.n);
      for (let i = 0, sum = 0; i < h.n; i++) c[i] = (sum += raw[k * h.n + i]) * h.step;
      columns.push(c);
    }
    out[name] = columns;
  }
  return out;
}

export class Run {
  constructor(name, info, columns) {
    this.name = name; this.info = info; this.columns = columns;
    this.times = columns.t[0]; this.seconds = this.times[this.times.length - 1]; this.joins = {};
  }
  /** Rounds are played in any order. A robot stands a few centimetres elsewhere at the end of one than at the start of another, so it starts from where it stood
      and comes back to its recorded way while it drives off, over the first 1.6 m. A wrong angle goes earlier, while it turns on the spot:
      a robot that drives must point where it goes. from, to: [x, y, yaw]. */
  join(who, from, to) { const turn = Math.atan2(Math.sin(from[2] - to[2]), Math.cos(from[2] - to[2])); this.joins[who] = { x: to[0], y: to[1], dx: from[0] - to[0], dy: from[1] - to[1], yaw: to[2], turn, far: 0, spun: 0 }; }
  /** Position and turn of a robot's body, with that. */
  root(who) {
    const pos = this.get(`${who}.pos`), q = this.quat(`${who}.quat`), j = this.joins[who]; if (!j) return { pos, quat: q };
    const left = x => { const s = Math.min(1, x); return 1 - s * s * (3 - 2 * s); }, a = heading(q) - j.yaw;
    j.far = Math.max(j.far, Math.hypot(pos[0] - j.x, pos[1] - j.y)); j.spun = Math.max(j.spun, Math.abs(Math.atan2(Math.sin(a), Math.cos(a))));
    const w = left(j.far / 1.6), turn = j.turn * Math.min(w, left(j.spun / (2 * Math.abs(j.turn) + .01))); if (w <= 0) { delete this.joins[who]; return { pos, quat: q }; }
    return { pos: [pos[0] + w * j.dx, pos[1] + w * j.dy, pos[2]], quat: times([Math.cos(turn / 2), 0, 0, Math.sin(turn / 2)], q) };
  }
  /** Sets the moment every later get() is about. */
  seek(t) {
    const T = this.times;
    let lo = 0, hi = T.length - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (T[mid] <= t) lo = mid; else hi = mid; }
    this.t = t; this.i = lo; this.f = Math.min(1, Math.max(0, (t - T[lo]) / (T[hi] - T[lo] || 1)));
  }
  get(name) { return this.columns[name].map(c => c[this.i] + (c[Math.min(this.i + 1, c.length - 1)] - c[this.i]) * this.f); }
  quat(name) { const q = this.get(name), n = Math.hypot(...q) || 1; return q.map(x => x / n); }
}

export const heading = ([w, x, y, z]) => Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));

/** What comes after round n: Mingle if somebody asked for it, otherwise the next task, and after the last one the first again. back: where to go on after Mingle. */
export function follow(rounds, n, wanted, back) {
  const mingle = rounds.findIndex(r => r.kind === 'mingle'), jobs = rounds.map((_, i) => i).filter(i => i !== mingle), next = n === mingle ? back : jobs[(jobs.indexOf(n) + 1) % jobs.length];
  return wanted && n !== mingle && mingle >= 0 ? { n: mingle, back: next } : { n: next, back: next };
}

/** Newest entry of a list [[time, ...], ...] at time t: its index, or -1. */
export function last(list, t, time = e => e[0]) {
  let lo = 0, hi = list.length;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (time(list[mid]) <= t) lo = mid + 1; else hi = mid; }
  return lo - 1;
}

export const rotate = ([w, x, y, z], [a, b, c]) => {
  const u = 2 * (y * c - z * b), v = 2 * (z * a - x * c), t = 2 * (x * b - y * a);
  return [a + w * u + y * t - z * v, b + w * v + z * u - x * t, c + w * t + x * v - y * u];
};
export const times = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g, a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];

/** Pose of a body in its parent: MuJoCo's rule for a hinge or a slide. value: angle (rad) or way (m). */
export function local(body, value = 0) {
  let { pos, quat } = body;
  if (!body.joint) return { pos, quat };
  if (body.slide) { const d = rotate(quat, body.axis.map(a => a * value)); return { pos: pos.map((p, k) => p + d[k]), quat }; }
  const s = Math.sin(value / 2), q = times(quat, [Math.cos(value / 2), ...body.axis.map(a => a * s)]);
  const a = rotate(quat, body.at), b = rotate(q, body.at);                // the hinge may sit away from the body's origin
  return { pos: pos.map((p, k) => p + a[k] - b[k]), quat: q };
}

/** Where every body of a robot is in the hall: {name: {pos, quat}}. bodies come parents first. */
export function poses(bodies, root, joints) {
  const out = [];
  for (const b of bodies) {
    if (b.parent < 0) { out.push(root); continue; }
    const p = out[b.parent], l = local(b, joints[b.joint]), d = rotate(p.quat, l.pos);
    out.push({ pos: p.pos.map((x, k) => x + d[k]), quat: times(p.quat, l.quat) });
  }
  return Object.fromEntries(bodies.map((b, i) => [b.name, out[i]]));
}
