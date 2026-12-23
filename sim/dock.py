"""Zing and Ming dock, drive joined and part, in MuJoCo, running lock/protocol.py over a lossy link.

    python3 sim/dock.py            one trial, printed step by step; what each robot knew at every step goes to out/status.jsonl
    python3 sim/dock.py 200 [K]    that many random trials on all cores but one, seeds from K (default 0)

The lock is real contact geometry (tongue, pin, funnel, lip; sizes from zing/docs/zing-ming-lock.md): nothing is welded, so a missed
approach jams and an open lock slips. Sensor errors are ASSUMED, see ERR. sim/check_tag.py checks the tag noise on rendered images.
"""

import math, os, sys

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")  # trials run one per core
ZING = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "zing")
sys.path += [
    os.path.join(ZING, "sim"),
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "lock"),
    os.path.join(ZING, ".venv", "lib", f"python3.{sys.version_info[1]}", "site-packages"),
]
import mujoco, numpy as np
import fuse, mingle, robot, protocol as P
from control import Balance, LEG

# Both front cameras read tags, the colour picture, 1080 x 1920 upright. Each reading is turned into the robot's own frame (origin at the hip) before anything uses it.
EYES = [
    (robot.CAMS[n][0], robot.cam_axes(n) @ np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]]))
    for n in ("cam_front", "cam_front_R")
]  # lens, and its axes forward, left, up as columns
F, FOV, TAG_SIZE, LINK = (
    robot.RGB_F,
    robot.RGB,
    0.064,
    0.015,
)  # two 28 mm tags stacked, 36 mm apart: height of the pair; LINK: usual radio delay, s
assert np.allclose(EYES[0][0][:2], P.LENS)
ERR = dict(
    px=0.3, range_pc=0.7, cam_deg=0.15, cam_mm=0.5, tilt_deg=0.3, pad_mm=0.2, loss=0.1, delay=0.03
)  # one sigma, except loss (share) and delay (s, max)
KEY = b"replace-per-pair"
LOCK_KP = 30000.0  # N/m at the pads while locked, ASSUMED: measure on the real servo
FUNNEL = math.radians(float(os.environ.get("FUNNEL", 45)))  # half angle of the socket's mouth
SOFT = 8.0  # arm spring while engaged, Nm/rad: two stiff "level" arms in one slot tip both robots over


def lock_geoms(spec):
    """Tongues (contype 2) meet sockets (conaffinity 2) and nothing else. x from the hip, y outward, mm, as in the CAD."""
    B, C = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER

    def add(body, typ, x, y, z, size, side, quat=None, **k):
        g = body.add_geom(
            type=typ,
            pos=np.array([x, side * y, z]) / 1000,
            size=np.array(size) / 1000,
            solref=[0.004, 1],
            friction=[0.3, 0.005, 0.0001],
            rgba=[0.8, 0.3, 0.1, 1],
            **k,
        )
        if quat is not None:
            g.quat = quat

    for s, side in (("L", 1), ("R", -1)):
        for a in "LR":
            spec.add_exclude(bodyname1=f"arm_{s}", bodyname2=f"ming_arm_{a}")
        t = spec.body(f"arm_{s}").add_body(name=f"tongue_{s}")
        k = dict(contype=2, conaffinity=0, mass=0)
        e = [math.sqrt(0.5), math.sqrt(0.5), 0, 0]
        add(t, B, 355.5, 97, 0, [15.5, 3, 10], side, **k)
        add(t, C, 371, 97, 0, [10, 3, 0], side, e, **k)
        add(t, C, 365, 99, 0, [2, 5, 0], side, e, **k)
        g = spec.body(f"ming_arm_{s}").add_body(name=f"ming_socket_{s}")
        k = dict(contype=0, conaffinity=2, mass=0)

        def box(x0, x1, y0, y1, z0, z1):
            add(
                g,
                B,
                (x0 + x1) / 2,
                (y0 + y1) / 2,
                (z0 + z1) / 2,
                [(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2],
                side,
                **k,
            )

        box(330, 353, 77.7, 87.7, -20, 20)
        box(350, 353, 100.3, 115, -20, 20)
        box(330, 350, 104.3, 114, -20, 20)
        box(320, 330.7, 78, 114, -20, 20)  # inner wall, lip, pin cavity, end
        box(330, 353, 78, 114, 10.3, 20)
        box(330, 353, 78, 114, -20, -10.3)
        w = 3 * math.tan(FUNNEL)
        box(353, 356, 100.3 + w, 125, -30, 30)
        box(353, 356, 65, 87.7 - w, -30, 30)  # roof, floor, face either side of the mouth
        box(353, 356, 65, 125, 10.3 + w, 30)
        box(353, 356, 65, 125, -30, -10.3 - w)
        r = 2.0
        A = FUNNEL
        ox, oy = r * math.sin(A), r * math.cos(A)
        h = [1.5 / math.cos(A), r, 20]  # 45 deg funnel plates
        for y, d in ((87.7, -1), (100.3, 1)):
            add(
                g,
                B,
                354.5 - ox,
                y + d * (w / 2 + oy),
                0,
                h,
                side,
                [math.cos(A / 2), 0, 0, side * d * math.sin(A / 2)],
                **k,
            )
        for z, d in ((-10.3, -1), (10.3, 1)):
            add(
                g,
                B,
                354.5 - ox,
                94,
                z + d * (w / 2 + oy),
                [h[0], 6.3 + w, r],
                side,
                [math.cos(A / 2), 0, -d * math.sin(A / 2), 0],
                **k,
            )


def build(gap=1.3):
    spec = mingle.join(gap)
    lock_geoms(spec)
    for p in ("", "ming_"):  # the load an operator puts on once joined: weightless until trial() ramps it up
        for s, g in (("L", 1), ("R", -1)):
            b = spec.body(f"{p}arm_{s}").add_body(name=f"{p}load_{s}", pos=[0.21, g * 0.084, 0.12])
            b.mass = 1e-6
            b.inertia = [1e-8] * 3
            b.explicitinertial = True
    m = spec.compile()
    for p in ("", "ming_"):
        a = m.actuator(p + "squeeze")
        a.gainprm[0], a.biasprm[1], a.biasprm[2] = (
            LOCK_KP,
            -LOCK_KP,
            -200,
        )  # zing.xml's 3 N/mm is for gripping boxes; a servo holding position on a rack is far stiffer
    return m


LOG = []


class Robot:
    def __init__(self, m, d, kind, rng):
        pre = "ming_" if kind else ""
        self.m, self.d, self.pre, self.rng = m, d, pre, rng
        self.peer = P.Peer(kind + 1, kind)
        self.bal = Balance(m, d, pre, math.radians(ERR["tilt_deg"]) * rng.normal())
        self.other = "" if kind else "ming_"

        def fault():
            a = np.radians(ERR["cam_deg"]) * rng.normal(size=3)
            return (
                np.eye(3) + np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]),
                rng.normal(size=3) * ERR["cam_mm"] / 1000,
                1 + rng.normal() * ERR["range_pc"] / 100,
            )

        self.faults = [fault() for _ in EYES]
        self.eye, self.raw, self.tags, self.pic, self.took, self.heard = (
            fuse.Partner(),
            None,
            {},
            0,
            0.0,
            -1,
        )  # faults: what calibration leaves, per camera
        self.inbox, self.th, self.lead, self.cmd, self.idle = [], None, (0, 0, 0), np.zeros(3), 0
        self.slide = d.joint(pre + "slide_L")
        self.hip = d.body(pre + "base")
        self.squeeze = m.actuator(pre + "squeeze").id

    def look(self):
        """Both front cameras at 25 Hz. The tags in a picture are known one frame later."""
        t = self.d.time
        if self.raw:
            self.took, self.tags = self.raw
            self.pic += 1
            [self.eye.see(self.took, True, k, z) for k, z in self.tags.items()]
        o, tags = self.d.body(self.other + "base"), {}
        R = self.hip.xmat.reshape(3, 3)
        c, s = math.cos(self.bal.pitch), math.sin(self.bal.pitch)
        for (lens, X), (rot, off, scale) in zip(EYES, self.faults):
            for k in (0, 1):
                p = X.T @ (
                    R.T @ (o.xpos + o.xmat.reshape(3, 3) @ (P.TAG * np.array([1, 1 - 2 * k, 1])) - self.hip.xpos) - lens
                )
                if (
                    p[0] < 0.2
                    or abs(p[1] / p[0]) > math.tan(math.radians(FOV[0] / 2))
                    or abs(p[2] / p[0]) > math.tan(math.radians(FOV[1] / 2))
                    or F * 0.028 / p[0] < 18
                ):
                    continue
                z = p[0] * scale * (1 + self.rng.normal() * ERR["px"] / (F * TAG_SIZE / p[0]))
                n = self.rng.normal(size=2) * ERR["px"] / 2 / F
                q = rot @ X @ np.array([z, z * (p[1] / p[0] + n[0]), z * (p[2] / p[0] + n[1])]) + off + lens
                tags[k] = (q[0] * c + q[2] * s, q[1])
        self.raw = t, tags

    def moving(self):
        b = self.bal
        return b.speed + LEG * math.cos(b.pitch) * b.smooth[4], b.yaw_rate  # hip: the axle's speed plus the rocking

    def say(self, pose=(0, 0, 0)):
        return self.peer.message(
            self.tags, self.pic, self.d.time - self.took, pose, self.bal.pitch, self.moving(), self.lead
        ).pack(KEY)

    def tick(self, t, drive):  # 50 Hz: protocol
        for due, b in [x for x in self.inbox if x[0] <= t]:
            self.peer.receive(P.Msg.unpack(b, KEY), t)
            m = self.peer.peer
            if m and m.pic != self.heard:
                self.heard = m.pic
                [
                    self.eye.see(due - LINK - m.age, False, k, z)
                    for k, z in enumerate(((m.lx, m.ly), (m.rx, m.ry)))
                    if m.seen >> k & 1
                ]
        m = self.peer.peer
        self.eye.motion(t, (*self.moving(), *((m.go, m.spin) if m else (0, 0)), self.bal.pitch, m.pitch if m else 0.0))
        self.inbox = [x for x in self.inbox if x[0] > t]
        self.pad = P.PAD_OPEN - self.slide.qpos[0] + self.rng.normal() * ERR["pad_mm"] / 1000
        ch = self.peer.update(t, self.eye.now(t), self.pad, self.bal.fb.load[1])
        self.d.ctrl[self.squeeze] = P.PAD_OPEN - self.peer.pad
        if self.peer.kind == P.TONGUE:
            self.cmd = mingle.ramp(
                self.cmd,
                drive if self.peer.state == P.MINGLE and t - self.peer.heard < P.LINK_LOST else (0, 0, 0),
                [self.d.joint(f"steer_{s}").qpos[0] for s in "LR"],
                0.02,
            )
        self.lead = (
            self.cmd
            if self.peer.kind == P.TONGUE
            else (self.peer.peer.v, self.peer.peer.vy, self.peer.peer.w)
            if self.peer.peer and t - self.peer.heard < P.LINK_LOST
            else tuple(mingle.ramp(self.lead, (0, 0, 0), (0, 0), 0.02))
        )  # link lost: brake gently, the load has to stay on
        if ch:
            p = self.peer
            o = p.peer
            LOG.append(
                dict(
                    t=round(t, 2),
                    robot="Ming" if self.pre else "Zing",
                    state=P.NAMES[p.state],
                    why=p.fail,
                    gap_mm=round(1000 * math.hypot(*p.pose[:2]), 1) if p.pose else None,
                    my_pad_mm=round(1000 * self.pad, 1),
                    my_grip_N=round(float(p.mine[1]), 1),
                    partner=P.NAMES[o.state] if o else None,
                    partner_ready=o.ready if o else None,
                    partner_pad_mm=round(1000 * o.pad, 1) if o else None,
                    partner_grip_N=round(o.grip, 1) if o else None,
                    last_heard_ms=round(1000 * (t - p.heard)) if o else None,
                )
            )
        return ch, self.say()

    def act(self, t):  # 100 Hz: balance, or drive joined
        s = self.peer.state
        if self.peer.rigid:
            self.bal.sense()
            self.th = -self.bal.pitch if self.th is None else self.th
            self.idle = (
                0 if np.abs(self.lead).max() > 0.005 else self.idle + 1
            )  # 100 Hz; 2 s without a command, or without the link: park
            cmd = self.lead if s == P.MINGLE else (-self.peer.v if self.pre else self.peer.v, 0, 0)
            goal = {P.MINGLE: 0.0, P.RELEASE: -self.bal.rest_level()}.get(s, self.th)  # upright when joined
            step = np.clip(goal - self.th, -0.003, 0.003)
            self.th += step
            rate = step / 0.01
            mingle.half(
                self.d,
                self.pre,
                *cmd,
                self.th,
                rate,
                straight=s == P.RELEASE,
                park=s == P.MINGLE and self.idle > 200,
                fb=self.bal.fb,
            )
        else:
            if self.th is not None:
                self.th = None
                self.bal.reset()
            self.bal.step(
                self.peer.v,
                self.peer.w,
                arm=self.peer.rise,
                soft=SOFT if s in (P.ALIGN, P.INSERT, P.SQUEEZE, P.BACKOFF, P.RELEASE) else None,
            )


LOAD_KG = float(os.environ.get("LOAD", 0))


def trial(seed, show=False, frame=None):
    """Random start 1.1-1.4 m apart -> dock -> joined: a curve for 3 s, turn on the spot for 4 s -> stop -> part. Returns a result dict."""
    rng = np.random.default_rng(seed)
    m = build()
    d = mujoco.MjData(m)
    Z, G = (Robot(m, d, k, rng) for k in (0, 1))
    th = Z.bal.rest_level()
    for r, (x, y, yaw) in (
        (Z, (0, 0, rng.uniform(-0.2, 0.2))),
        (G, (rng.uniform(1.1, 1.4), rng.uniform(-0.12, 0.12), math.pi + rng.uniform(-0.2, 0.2))),
    ):
        a = m.joint(r.pre + "root").qposadr[0]
        cy, sy, ct, st = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(th / 2), math.sin(th / 2)
        d.qpos[a : a + 7] = [x, y, mingle.R_WHEEL + 0.37 * math.cos(th), cy * ct, -sy * st, cy * st, sy * ct]
        d.qpos[m.joint(r.pre + "swing").qposadr[0]] = th
    mujoco.mj_forward(m, d)
    Z.bal.sense()
    G.bal.sense()
    Z.peer.want = True
    res = dict(ok=False, tries=0, why="", dock_s=0.0, off=0.0, gap=0.0, drove=0.0, pull=0.0, seed=seed)
    joined = x0 = None
    n = 0
    drive = (0, 0, 0)
    gap = lambda: np.linalg.norm(Z.hip.xpos[:2] - G.hip.xpos[:2])
    while d.time < 240:
        t = d.time
        if n % 20 == 0:
            [r.look() for r in (Z, G)]  # 25 frames/s
        if n % 10 == 0:
            for r, o in ((Z, G), (G, Z)):
                before = r.peer.state
                ch, b = r.tick(t, drive)
                if rng.random() > ERR["loss"]:
                    o.inbox.append((t + rng.uniform(0.005, ERR["delay"]), b))
                if ch and r.peer.state == P.INSERT and r is G:
                    f = Z.hip.xmat.reshape(3, 3)[:2, 0]
                    f = f / np.linalg.norm(f)
                    e = G.hip.xpos[:2] - Z.hip.xpos[:2]
                    res["off"] = 1000 * (f[0] * e[1] - f[1] * e[0])
                if ch and show:
                    print(
                        f"{t:6.2f} s  {'Ming' if r.pre else 'Zing'}  {P.NAMES[before]:>7} -> {P.NAMES[r.peer.state]:<8} hip gap {gap() * 1000:6.1f} mm   {r.peer.fail if r.peer.state in (P.BACKOFF, P.SOLO) else ''}"
                    )
                if ch and r.peer.state == P.BACKOFF:
                    res["why"] = r.peer.fail
                res["tries"] = max(res["tries"], r.peer.tries)
            if joined and LOAD_KG:
                for p in ("", "ming_"):
                    for x in "LR":
                        i = m.body(f"{p}load_{x}").id
                        kg = max(1e-6, LOAD_KG / 4 * min(1.0, t - joined, max(0.0, 10.9 - (t - joined)) * 4))
                        m.body_mass[i] = kg
                        m.body_inertia[i] = 0.002 * kg
            if joined is None and Z.peer.state == G.peer.state == P.MINGLE:
                joined = t
                res["lock"] = [
                    round(float(x), 2)
                    for x in (
                        1000 * gap(),
                        1000 * Z.bal.fb.pad,
                        1000 * G.bal.fb.pad,
                        Z.bal.fb.load[1],
                        G.bal.fb.load[1],
                        1000 * np.mean(Z.peer.tug_end or [0]),
                        1000 * np.mean(G.peer.tug_end or [0]),
                    )
                ]
                res["dock_s"] = t
                x0 = Z.hip.xpos.copy()
            if joined:
                s = t - joined
                drive = (0, 0, 0) if s < 2 else (0.5, 0, 0.3) if s < 5 else (0, 0, 0.8) if s < 9 else (0, 0, 0)
            if joined and 2 < t - joined < 10.9:
                res["pull"] = max(res["pull"], *(abs(d.actuator(p + "squeeze").force[0]) for p in ("", "ming_")))
            if joined and 2 < t - joined < 10.9:
                res["gap"] = max(res["gap"], 1000 * gap())
            if joined and t - joined > 11 and Z.peer.want:
                res["drove"] = np.linalg.norm(Z.hip.xpos - x0)
                Z.peer.want = False
            if joined and Z.peer.state == G.peer.state == P.SOLO:
                res["apart"] = gap()
                res["ok"] = bool(res["apart"] > P.STANDOFF - 0.01 and res["drove"] > 1.2 and res["gap"] < 716)
                break
            if not joined and t > 2 and Z.peer.state == G.peer.state == P.SOLO:
                res["why"] = f"{Z.peer.fail} / {res['why']}"
                break
        if n % 5 == 0:
            Z.act(t)
            G.act(t)
        if frame:
            frame(m, d)
        mujoco.mj_step(m, d)
        n += 1
        if min(r.hip.xmat[8] for r in (Z, G)) < 0.7:
            res["why"] = f"fell, {P.NAMES[Z.peer.state]}/{P.NAMES[G.peer.state]}"
            break
    else:
        res["why"] = f"out of time, {P.NAMES[Z.peer.state]}/{P.NAMES[G.peer.state]}"
    return res


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    if not n:
        import json

        print(trial(0, show=True))
        f = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out", "status.jsonl")
        os.makedirs(os.path.dirname(f), exist_ok=True)
        open(f, "w").write("\n".join(map(json.dumps, LOG)) + "\n")
        sys.exit()
    k = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    from concurrent.futures import ProcessPoolExecutor
    from collections import Counter

    with ProcessPoolExecutor(max(1, os.cpu_count() - 1)) as ex:
        rs = list(ex.map(trial, range(k, k + n), chunksize=2))
    ok = [r for r in rs if r["ok"]]
    first = sum(r["tries"] == 0 for r in ok)
    q = lambda k: np.percentile([abs(r[k]) for r in ok], [50, 95]).round(1) if ok else "-"
    print(
        f"{len(ok)}/{n} docked, drove joined and parted ({100 * len(ok) / n:.1f} %), {first} at the first try\ntime to lock, s (median, 95 %): {q('dock_s')}   sideways error when starting to close, mm: {q('off')}   worst hip gap while driving, mm: {q('gap')}   force holding the lock closed, N: {q('pull')}"
    )
    lk = [r["lock"] + [r["gap"], r["seed"]] for r in rs if "lock" in r]
    bad = [x for x in lk if x[0] > 714.5 or x[7] > 716]
    good = [x for x in lk if x not in bad]
    print(
        "at MINGLE: true gap, pads Zing/Ming mm, squeeze Zing/Ming N, gap believed Zing/Ming | worst gap, seed\n good, 2..98 %:",
        *(np.percentile(np.array(good)[:, i], [2, 98]).round(1).tolist() for i in range(7)),
    )
    [print(" FALSE LOCK", x) for x in bad]
    print("failures:", Counter(r["why"] for r in rs if not r["ok"]), [r["seed"] for r in rs if not r["ok"]][:10])
    sys.exit(len(ok) < 0.95 * n)
