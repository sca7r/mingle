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
    this.times = columns.t[0]; this.seconds = this.times[this.times.length - 1];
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
