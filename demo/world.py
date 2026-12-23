"""The hall of the browser demo with Zing AND Ming in it, each with its own sensors in its own ROS 2 domain. Started by run.sh.

    LIST=1A,2D,3B,4E,5C,6F python3 demo/world.py out.pkl        box number and workstation; MINGLE=1: afterwards the operator story

Each robot is a nav/sim_node.py Sim (cameras, lidar, wheel odometry) on one shared physics model. What runs outside this file, per robot:
RTAB-Map, Nav2, ego.py, wake.py, steps.py and brain.py, which decides. This file is the hall, the robots' bodies and their radio.

Moved by a script here: people, the operator, the belt. The operator's hands hold the net like a clamp. The tags on the stands are simulated
readings with the errors measured in sim/check_tag.py; the box itself is found with the depth camera.
"""

import json, math, os, pickle, signal, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ZING = os.path.join(HERE, "..", "..", "zing")
os.environ.update(WORLD="warehouse", HALL="demo")
sys.path += [
    os.path.join(ZING, "nav"),
    os.path.join(ZING, "sim"),
    os.path.join(HERE, "..", "sim"),
    os.path.join(HERE, "..", "lock"),
    os.path.join(ZING, ".venv", "lib", f"python3.{sys.version_info[1]}", "site-packages"),
]
import mujoco, numpy as np, rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool, String
import sim_node as N
import check_load as L, dock, mingle, pick, protocol as P, robot, warehouse as W
from control import DT, LEG

RATE = float(
    os.environ.get("RATE", 0.5)
)  # simulated seconds per real second at most: leaves both navigation stacks time to think
DOMAIN = {"": 42, "ming_": 43}
START = {"": (2.4, 5.2, 1.4), "ming_": (2.6, 3.0, 1.4)}  # one behind the other, on the way to the belt
WORK = [
    (-0.8, 3.2, 4.8, 9.2),
    (10.8, 14.0, -0.8, 9.2),
]  # x0 x1 y0 y1: the robots' work areas at the belt and the workstations. People keep out of them and walk anywhere else
BOXES = [b.strip() for b in os.environ.get("LIST", "1A,2D,3B,4E,5C,6F").split(",") if b.strip()]
STORY = os.environ.get("MINGLE") == "1"
PITCH = 0.33  # m between boxes on the belt
FEED = 0.12  # m/s, belt
O = mujoco.mjtObj.mjOBJ_BODY


def build():
    """Hall, both robots, boxes on the belt, the net with its 5 kg, people."""
    s = mingle.join(1.3)
    dock.lock_geoms(s)
    w = s.worldbody
    known = W.furnish(s, "demo")
    W.light(s)
    x, y, _ = W.BELT
    for k, _ in enumerate(BOXES):
        pick.parcel(w, f"parcel{k}", x - k * PITCH, y, pick.TOP + pick.BOX[2] + 0.001, 0.0, rgba=(0.76, 0.55, 0.30, 1))
    if STORY:
        net(s)
    N.People.known = known + WORK
    N.People.add(w)
    b = w.add_body(name="operator", mocap=True, pos=[*DESK[:2], 0])  # seen by lidar and cameras, touches nothing
    for size, z, q in (([0.17, 0.55, 0], 0.75, (0.98, 0.62, 0.05, 1)), ([0.10, 0.06, 0], 1.62, (0.86, 0.66, 0.52, 1))):
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, pos=[0, 0, z], size=size, rgba=q, contype=0, conaffinity=0)
    s.visual.quality.shadowsize = 1024
    return s.compile(), known


def net(s):
    """The net with a 5 kg box, held by the operator's hands until the straps close."""
    w, (x, y) = s.worldbody, W.NET_TABLE
    B = mujoco.mjtGeom.mjGEOM_BOX
    c = w.add_body(name="carriage", pos=[x, y, 0.95])
    c.add_freejoint()
    c.add_geom(
        type=B, size=L.PLATE, mass=L.MASS, contype=0, conaffinity=4, friction=[0.6, 0.005, 0.0001], rgba=[0, 0, 0, 0]
    )
    for p, z in L.NET:
        c.add_geom(type=B, pos=p, size=z, mass=0, contype=0, conaffinity=0, rgba=[0.80, 0.83, 0.86, 1])
    Z, size = L.PLATE[2], (0.15, 0.10, 0.10)
    b = w.add_body(name="load", pos=[x, y, 0.95 + Z + size[2] + 0.001])
    b.add_freejoint()
    b.add_geom(
        type=B,
        size=size,
        mass=5.0,
        contype=4,
        conaffinity=0,
        friction=[0.6, 0.005, 0.0001],
        priority=2,
        material="carton0",
    )
    for n, (ax, off) in enumerate(((1, -0.5), (1, 0.5), (0, 0))):
        hole = min(size[ax] + 0.005, L.PLATE[ax] - 0.003)
        at = lambda e, z: [off * size[0], e, z] if ax else [e, 0, z]
        for q, (k, e, z) in enumerate(((c, -hole, Z), (b, -size[ax], size[2]), (b, size[ax], size[2]), (c, hole, Z))):
            k.add_site(name=f"r{n}{q}", pos=at(e, z), size=[0.004] * 3)
        long = 2 * math.hypot(hole - size[ax], 2 * size[2]) + 2 * size[ax]
        r = s.add_tendon(
            name=f"rope{n}",
            stiffness=L.STRETCH,
            damping=5,
            springlength=[0, long - L.PULL / L.STRETCH],
            rgba=[0.95, 0.45, 0.1, 1],
            width=0.004,
        )
        for q in range(4):
            r.wrap_site(f"r{n}{q}")
    w.add_body(name="hands", mocap=True, pos=[x, y, 0.95])
    e = s.add_equality(name="hold", type=mujoco.mjtEq.mjEQ_WELD, objtype=O, name1="hands", name2="carriage")
    e.data[:11] = [0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1]
    for i, body in enumerate(("arm_L", "arm_R", "ming_arm_L", "ming_arm_R")):
        e = s.add_equality(
            name=f"strap{i}", type=mujoco.mjtEq.mjEQ_CONNECT, objtype=O, name1=body, name2="carriage", active=False
        )
        e.data[:3] = [L.BEAM_X, (1 if body.endswith("L") else -1) * (L.BEAM_Y + 0.010), L.BEAM_Z]
        e.solref = [0.01, 1]


class Unit(dock.Robot):
    """One robot's body: drives on /cmd_vel, picks and places when told, docks when both are ready."""

    def __init__(self, m, d, k, rng):
        super().__init__(m, d, k, rng)
        self.hand = pick.Handler(self.bal, self.pre, pick.Depth(m, np.random.default_rng(7 + k), pre=self.pre))
        self.eye_stand = pick.Eye(rng)
        self.a = m.actuator(self.pre + "squeeze").id
        self.vel, self.arm, self.spot, self.docking, self.box = (0.0, 0.0), pick.STOW, None, False, None
        self.result = ""
        x, y, yaw = START[self.pre]
        th = self.bal.rest(pick.STOW)
        a = m.joint(self.pre + "root").qposadr[0]
        cy, sy, ct, st = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(th / 2), math.sin(th / 2)
        d.qpos[a : a + 7] = [x, y, mingle.R_WHEEL + LEG * math.cos(th), cy * ct, -sy * st, cy * st, sy * ct]
        d.qpos[self.bal.jq] = pick.STOW
        self.hand.arm = pick.STOW - th
        self.firm(False)

    def firm(self, lock):
        """The pads' servo: soft enough to grip a box, stiff to hold the lock."""
        k, v = (dock.LOCK_KP, 200) if lock else (3000, 30)
        self.m.actuator_gainprm[self.a, 0], self.m.actuator_biasprm[self.a, 1], self.m.actuator_biasprm[self.a, 2] = (
            k,
            -k,
            -v,
        )

    def true(self):
        X = self.d.xmat[self.bal.b].reshape(3, 3)
        a = self.d.xpos[self.bal.b] - X[:, 2] * LEG
        return a[0], a[1], math.atan2(X[1, 0], X[0, 0])

    def job(self, what, spot, t):
        self.spot, self.result, self.eye_stand.last = spot, "", None
        self.hand.arm = self.arm
        self.hand.start(what, t)

    def ready(self, on):
        """Docking mode: the protocol now moves arms and pads."""
        if on and not self.docking and not self.bal.load:
            self.docking = True
            self.firm(True)
        if self.pre == "":
            self.peer.want = on

    def act(self, t):  # 100 Hz
        s, h = self.peer.state, self.hand
        self.peer.box = self.bal.load > 0
        if h.job:
            h.tick(t, self.eye_stand.see(self.bal, *self.spot))
            self.arm = h.arm
            if h.job is None:
                self.result = h.why or "done"
        elif not self.docking:
            if self.box is None:
                self.arm += np.clip(pick.STOW - self.arm, -DT, DT)
            self.bal.step(*self.vel, arm=self.arm, level=True)
        else:
            goal = pick.STOW if s in (P.SOLO, P.PAIR) else self.bal.rest_level()
            self.arm += np.clip(goal - self.arm, -1.2 * DT, 1.2 * DT)
            self.peer.arms_up = s != P.MEET or abs(goal - self.arm) < 0.01
            if self.peer.rigid or s not in (P.SOLO, P.PAIR, P.MEET):
                super().act(t)
                self.arm = self.bal.fb.arm
            else:
                self.bal.step(*(self.vel if s == P.SOLO else (0, 0)), arm=self.arm, level=False)

    def light(self, handling):
        """red: moving or holding something, keep clear. green: standing still, safe to approach. handling: the operator works on Mingle."""
        if self.peer.state != P.SOLO:
            return "green" if handling else "red"
        return "red" if self.hand.job or self.bal.load or max(abs(v) for v in self.vel) > 0.01 else "green"


class Body(N.Sim):
    """Sensors and ROS side of one robot. Everything it publishes goes into the robot's own domain."""

    def __init__(self, m, d, unit, other):
        self.pre, self.unit, self.other = unit.pre, unit, other
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=DOMAIN[self.pre])
        node = rclpy.create_node("sim", context=self.ctx)
        self.exe = SingleThreadedExecutor(context=self.ctx)
        self.exe.add_node(node)
        self.n, self.m, self.d, self.bal, self.units = node, m, d, unit.bal, None
        self.rng = np.random.default_rng(1 + len(self.pre))
        self.cmd, self.cmd_t = (0.0, 0.0), -9.0
        self.bias, self.tyre = self.rng.normal(0, 0.003), 1 + self.rng.normal(0, 0.02, 2)
        self.odo = np.zeros(3)
        self.hits, self.touch, self.queue = 0, False, N.collections.deque()
        self.lidar = m.body(self.pre + "lidar").id
        self.hit_log = []
        root = lambda n: m.body_rootid == m.body(n).id
        self.own, self.partner = root(self.pre + "base"), root(other.pre + "base")
        self.robot = self.own
        self.wheels = {i for i in range(m.nbody) if "wheel" in m.body(i).name}
        self.floor = {i for i in range(m.ngeom) if m.geom(i).name == "floor" or m.geom(i).name.startswith("ramp")}
        self.free = {m.body(n).id for n in [f"parcel{k}" for k in range(len(BOXES))] + ["carriage", "load"] * STORY}
        self.sensors(node)
        self.radio = node.create_publisher(String, "/radio_in", 10)
        self.state_pub = node.create_publisher(String, "/body", 5)
        self.sent, self.jobs = [], []
        node.create_subscription(String, "/radio_out", lambda s: self.sent.append(s.data), 10)
        node.create_subscription(String, "/job", lambda s: self.jobs.append(s.data), 5)
        node.create_subscription(Bool, "/mingle", lambda b: unit.ready(b.data), 1)
        self.feet = [node.create_publisher(N.Polygon, f"/{c}_costmap/footprint", 1) for c in ("local", "global")]

    def hide_ming(self, z, cam):
        """Blank the depth pixels of the partner while joined: it is part of the robot then."""
        if not self.unit.peer.rigid or cam == "cam_rear":
            return z
        u, v = np.meshgrid((np.arange(N.W) - (N.W - 1) / 2) / self.f, (np.arange(N.H) - (N.H - 1) / 2) / self.f)
        p = np.stack([u * z, v * z, z], -1) @ (robot.cam_axes(cam) @ np.diag([1.0, -1, -1])).T + robot.CAMS[cam][0]
        return np.where((p[..., 0] < 0.95) & (abs(p[..., 1]) < 0.34), 0, z)

    def mask(self):
        """What the lidar must not report: the robot itself, the box in its grip, and the partner while joined."""
        self.robot = self.own | (self.partner if self.unit.peer.rigid else False)
        if self.unit.box is not None:
            self.robot = self.robot.copy()
            self.robot[self.m.body(f"parcel{self.unit.box}").id] = True
        if self.unit.peer.rigid and STORY:
            self.robot = self.robot | np.isin(
                np.arange(self.m.nbody), [self.m.body(n).id for n in ("carriage", "load")]
            )

    def crash(self, c):
        """This robot against anything but wheels on the floor, a box, or its partner while docking."""
        a, b = (self.m.geom_bodyid[g] for g in (c.geom1, c.geom2))
        if self.own[a] == self.own[b]:
            return False
        mine, them = (a, b) if self.own[a] else (b, a)
        if them in self.free or (self.partner[them] and self.unit.docking):
            return False
        bad = not (self.floor & {c.geom1, c.geom2} and mine in self.wheels)
        if bad and not self.touch:
            self.hit_log.append(
                (
                    round(self.d.time, 2),
                    self.m.body(mine).name,
                    self.m.body(them).name
                    or f"geom at {np.round(self.d.geom_xpos[c.geom2 if self.own[a] else c.geom1], 2)}",
                )
            )
        return bad

    def drive(self):  # 100 Hz
        self.unit.vel = self.cmd if self.d.time - self.cmd_t < 0.5 else (0.0, 0.0)
        self.unit.act(self.d.time)
        self.odometry()


def smooth(s):
    return s * s * (3 - 2 * s)


DESK = (9.0, 7.9, -2.2)  # where the operator stands with the tablet


class Operator:
    """The person at the tablet. Gives the command, puts the net on Mingle and takes it off again; moved by a script."""

    def __init__(self, m, d):
        self.m, self.d, self.at, self.lean, self.steps, self.carry = m, d, DESK, 0.0, 0.0, False
        self.id = m.body("operator").mocapid[0]
        self.keys, self.t0, self.stage, self.way = None, 0.0, "waits", []
        if STORY:
            self.hands = m.body("hands").mocapid[0]
            self.straps = [m.equality(f"strap{i}").id for i in range(4)]
            self.hold = m.equality("hold").id

    def follow(self, keys):
        """keys: (seconds, person x y yaw, lean, net x y z yaw or None)."""
        self.keys, self.t0 = keys, self.d.time

    def move(self):
        """Returns True once the last key is reached."""
        if self.keys:
            t = self.d.time - self.t0
            for (ta, pa, la, na), (tb, pb, lb, nb) in zip(self.keys, self.keys[1:]):
                if t < tb:
                    s = smooth((t - ta) / (tb - ta))
                    old = self.at
                    dy = math.remainder(pb[2] - pa[2], math.tau)
                    self.at = (pa[0] + s * (pb[0] - pa[0]), pa[1] + s * (pb[1] - pa[1]), pa[2] + s * dy)
                    self.lean = la + s * (lb - la)
                    self.steps += math.hypot(self.at[0] - old[0], self.at[1] - old[1])
                    if na and nb:
                        a = np.array(na) + s * (np.array(nb) - na)
                        self.d.mocap_pos[self.hands], self.d.mocap_quat[self.hands] = (
                            a[:3],
                            [math.cos(a[3] / 2), 0, 0, math.sin(a[3] / 2)],
                        )
                    break
            else:
                self.keys = None
        self.d.mocap_pos[self.id] = [*self.at[:2], 0]
        self.d.mocap_quat[self.id] = [math.cos(self.at[2] / 2), 0, 0, math.sin(self.at[2] / 2)]
        return self.keys is None

    def strap(self, on, units):
        m, d = self.m, self.d
        for i in self.straps:
            if on:
                a, c = m.eq_obj1id[i], m.eq_obj2id[i]
                m.eq_data[i, 3:6] = d.xmat[c].reshape(3, 3).T @ (
                    d.xpos[a] + d.xmat[a].reshape(3, 3) @ m.eq_data[i, :3] - d.xpos[c]
                )
            d.eq_active[i] = on
        d.eq_active[self.hold] = not on
        for u in units:
            u.peer.loaded = bool(on)

    def centre(self):
        """Mingle's middle and heading (kept within +-90 deg, so the net is never turned upside down)."""
        a, b = (self.d.body(p + "base").xpos for p in ("", "ming_"))
        return (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, math.remainder(math.atan2(b[1] - a[1], b[0] - a[0]), math.pi)

    def trail(self, x, y, behind=2.0, step=0.02):
        """Walk along behind Mingle on its own way, 1 m/s at most. Called at 50 Hz."""
        if not self.way or math.dist(self.way[-1], (x, y)) > 0.1:
            self.way.append((x, y))
        while len(self.way) > 1 and math.dist(self.way[1], (x, y)) > behind:
            self.way.pop(0)
        a, b, yaw = self.at
        p, q = self.way[0]
        far = math.dist((a, b), (p, q))
        if math.dist(self.way[-1], self.way[0]) < behind - 0.2 or far < 0.05:
            return
        go = min(step, far)
        turn = math.remainder(math.atan2(q - b, p - a) - yaw, math.tau)
        self.steps += go
        self.at = (a + go * (p - a) / far, b + go * (q - b) / far, yaw + max(-0.06, min(0.06, turn)))

    def serve(self, units, wish):
        """The operator's part of the story. wish: what Zing asks for by radio ("load", "unload")."""
        d, there = self.d, self.move()
        x, y, h = self.centre()
        s, k = math.sin(h), math.cos(h)
        g = 1 if (self.at[0] - x) * -s + (self.at[1] - y) * k >= 0 else -1  # the side of Mingle the operator is on
        side = lambda r: (x - g * s * r, y + g * k * r, math.atan2(-g * k, g * s))
        if self.stage == "waits" and wish == "load":
            z = d.body("yoke").xpos[2] + L.FLOOR
            a, b = W.NET_TABLE
            n0 = (a, b, 0.95, 0.0)
            n1 = (x, y, 0.95, h)
            n2 = (x, y, z, h)
            self.stage = "loads"
            self.follow(
                [
                    (0, self.at, 0, n0),
                    (3, (a, b - 0.65, math.pi / 2), 0, n0),
                    (4, (a, b - 0.65, math.pi / 2), 0.15, n0),
                    (6.5, side(0.75), 0.15, n1),
                    (9, side(0.58), 0.8, n2),
                    (11, side(0.58), 0.8, n2),
                ]
            )
        elif self.stage == "loads" and not there:
            self.carry = d.time - self.t0 > 3
        elif self.stage == "loads":
            self.strap(True, units)
            self.carry, self.stage = False, "steps back"
            self.follow([(0, self.at, 0.8, None), (1, self.at, 0, None), (3.5, side(1.9), 0, None)])
        elif self.stage == "steps back" and there:
            self.stage = "loaded"
        elif self.stage == "loaded" and wish == "unload":
            self.stage = "comes"
            walk = math.dist(self.at[:2], side(1.4)[:2])
            self.follow(
                [
                    (0, self.at, 0, None),
                    (walk + 0.1, side(1.4), 0, None),
                    (walk + 1.6, side(0.58), 0, None),
                    (walk + 3, side(0.58), 0.8, None),
                    (walk + 4, side(0.58), 0.8, None),
                ]
            )
        elif self.stage == "loaded":
            self.trail(x, y)
        elif self.stage == "comes" and there:
            p, X = d.body("carriage").xpos.copy(), d.body("carriage").xmat
            yaw = math.atan2(X[3], X[0])
            d.mocap_pos[self.hands], d.mocap_quat[self.hands] = p, d.body("carriage").xquat
            self.strap(False, units)
            self.carry, self.stage = True, "unloads"
            off = (p[0] - g * s * 0.8, p[1] + g * k * 0.8, 0.95, yaw)
            self.follow(
                [
                    (0, self.at, 0.8, (*p, yaw)),
                    (2.5, side(0.58), 0.1, (p[0], p[1], 0.95, yaw)),
                    (5, side(1.35), 0, off),
                    (6, side(1.35), 0, off),
                ]
            )
        elif self.stage == "unloads" and there:
            self.stage = "unloaded"
        return self.stage


class Belt:
    """Brings the next box to the front as soon as the place there is empty."""

    def __init__(self, m, d):
        self.m, self.d, self.at = m, d, [k * PITCH for k in range(len(BOXES))]
        self.gone = set()
        self.adr = [
            (
                m.joint(m.body_jntadr[m.body(f"parcel{k}").id]).qposadr[0],
                m.joint(m.body_jntadr[m.body(f"parcel{k}").id]).dofadr[0],
            )
            for k in range(len(BOXES))
        ]
        rng = np.random.default_rng(5)
        self.off = [(rng.uniform(-0.012, 0.012), math.pi + rng.uniform(-0.08, 0.08)) for _ in BOXES]

    def front(self):
        return next((k for k in range(len(BOXES)) if k not in self.gone), None)

    def step(self, dt, clear):
        """clear: no robot is at the belt. A box at the front is left to the physics."""
        k0 = self.front()
        if k0 is None:
            return
        if clear and self.at[k0] > 0:
            move = min(FEED * dt, self.at[k0])
            for k in range(k0, len(BOXES)):
                self.at[k] -= move
        for k in range(k0, len(BOXES)):
            if self.at[k] <= 0 and k == k0:
                continue
            a, v = self.adr[k]
            dy, yaw = self.off[k]
            self.d.qpos[a : a + 7] = [
                W.BELT[0] - self.at[k],
                W.BELT[1] + dy,
                pick.TOP + pick.BOX[2] + 0.0005,
                math.cos(yaw / 2),
                0,
                0,
                math.sin(yaw / 2),
            ]
            self.d.qvel[v : v + 6] = 0


class World:
    def __init__(self):
        self.m, self.known = build()
        self.d = mujoco.MjData(self.m)
        self.m.opt.timestep = 0.002
        rng = np.random.default_rng(3)
        self.rng = rng
        self.units = Z, G = [Unit(self.m, self.d, k, rng) for k in (0, 1)]
        mujoco.mj_forward(self.m, self.d)
        [u.bal.sense() for u in self.units]
        self.bodies = [Body(self.m, self.d, Z, G), Body(self.m, self.d, G, Z)]
        self.people = N.People(self.m, self.d, int(os.environ.get("SEED", 1)))
        self.op = Operator(self.m, self.d)
        self.belt = Belt(self.m, self.d)
        self.frames, self.log, self.radio, self.wish, self.end = [], [], [], "", None
        self.placed = {}
        self.said = {"": {}, "ming_": {}}
        self.ordered = False

    def tell(self, who, text, **more):
        """One line of the story, for the operator's screen and the log."""
        self.log.append(dict(t=round(self.d.time, 2), who=who, text=text, **more))
        print(f"{self.d.time:6.1f} s  {who:8s} {text}", flush=True)

    def order(self):
        """The operator's command, sent to both robots once both know where they are."""
        if not self.ordered and all(self.said[p].get("state") == "free" for p in DOMAIN):
            self.ordered = True
            msg = dict(who="operator", cmd="unload", list={b[0]: b[1] for b in BOXES}, mingle=STORY)
            self.radio.append((self.d.time + 0.03, "operator", json.dumps(msg)))
            self.tell("Operator", "Empty the delivery at the door", list=msg["list"])

    def exchange(self):
        """The robots' Wi-Fi: what one sends the other hears 5 to 30 ms later."""
        t = self.d.time
        for b in self.bodies:
            for s in b.sent:
                self.radio.append((t + self.rng.uniform(0.005, 0.03), b.pre, s))
                self.hear(b.pre, json.loads(s), s)
            b.sent.clear()
        for due, sender, s in [x for x in self.radio if x[0] <= t]:
            for b in self.bodies:
                if b.pre != sender:
                    b.radio.publish(String(data=s))
        self.radio = [x for x in self.radio if x[0] > t]

    def hear(self, pre, m, s):
        name = "Ming" if pre else "Zing"
        if m.get("say") and m["say"] != self.said[pre].get("say"):
            self.tell(name, m["say"], state=m["state"], box=m.get("box"), to=m.get("to"), raw=s)
        if m.get("ask"):
            self.wish = m["ask"]
        if m.get("state") == "finished":
            self.end = self.end or (
                self.d.time + 4
                if all((m if p == pre else self.said[p]).get("state") == "finished" for p in DOMAIN)
                else None
            )
        self.said[pre] = m

    def work(self):
        """Orders from the brains to the bodies, and what the bodies report back. 20 Hz."""
        t = self.d.time
        for b in self.bodies:
            u = b.unit
            for j in b.jobs:
                what, *a = j.split()
                if what == "pick":
                    u.job("pick", W.BELT, t)
                elif what == "place":
                    u.job("place", W.STATIONS[a[0]], t)
            b.jobs.clear()
            k = self.belt.front()
            if u.hand.job == "pick" and u.hand.step == "leave" and u.box is None and k is not None:
                u.box = k
                self.belt.gone.add(k)
                self.belt.at[k] = 0
            if u.hand.job == "place" and u.hand.step == "leave" and u.box is not None:
                self.placed[u.box] = t
                u.box = None
            b.mask()
            s = dict(
                job=u.hand.job,
                step=u.hand.step if u.hand.job else "",
                result=u.result,
                box=u.box,
                belt=None if k is None or self.belt.at[k] > 0 else k,
                peer=P.NAMES[u.peer.state],
                other=P.NAMES[self.units[1 - u.peer.kind].peer.state],
                op=self.op.stage,
            )
            b.state_pub.publish(String(data=json.dumps(s, default=int)))

    def protocol(self, t):  # 50 Hz
        Z, G = self.units
        v, w = Z.vel
        move = (v, w * mingle.HIP_GAP / 2, w)
        for r, o in ((Z, G), (G, Z)):
            before = r.peer.state
            ch, b = r.tick(t, move) if r.docking else (False, r.peer.message().pack(dock.KEY))
            if self.rng.random() > dock.ERR["loss"]:
                o.inbox.append((t + self.rng.uniform(0.005, dock.ERR["delay"]), b))
            if ch:
                self.tell(
                    "Ming" if r.pre else "Zing",
                    f"docking: {P.NAMES[before]} to {P.NAMES[r.peer.state]}"
                    + (f" ({r.peer.fail})" if r.peer.state in (P.BACKOFF, P.SOLO) and r.peer.fail else ""),
                    dock=P.NAMES[r.peer.state],
                )
            if (
                ch
                and r.peer.state == P.SOLO
                and before != P.SOLO
                and not r.peer.want
                and r.docking
                and before == P.RELEASE
            ):
                r.docking = False
                r.arm = r.bal.fb.arm
                r.firm(False)

    def outline(self):
        """Nav2's footprint: longer while joined."""
        joined = self.units[0].peer.rigid
        shape = N.PAIR_SHAPE if joined else N.SOLO_SHAPE
        for f in self.bodies[0].feet:
            f.publish(N.Polygon(points=[N.Point32(x=float(x), y=float(y)) for x, y in shape]))

    def record(self):
        u = self.units
        busy = self.op.stage in ("loads", "steps back", "comes", "unloads")
        self.frames.append(
            dict(
                t=self.d.time,
                q=self.d.qpos.astype(np.float32),
                mocap=np.hstack([self.d.mocap_pos, self.d.mocap_quat]).astype(np.float32),
                op=(*self.op.at, self.op.lean, self.op.steps, self.op.carry),
                led=tuple(x.light(busy) for x in u),
                step=tuple(f"{x.hand.job} {x.hand.step}" if x.hand.job else "" for x in u),
                peer=tuple(P.NAMES[x.peer.state] for x in u),
                vel=tuple(tuple(map(float, x.vel)) for x in u),
                true=tuple(x.true() for x in u),
                hits=tuple(b.hits for b in self.bodies),
                box=tuple(x.box for x in u),
            )
        )

    def run(self, until):
        m, d, i = self.m, self.d, 0
        t0 = time.time()
        shown = t0
        while d.time < until and (self.end is None or d.time < self.end):
            t = d.time
            if i % 5 == 0:
                for b in self.bodies:
                    b.exe.spin_once(timeout_sec=0)
                    b.drive()
            if i % 10 == 0:
                self.people.walk(0.02, [d.xpos[u.bal.b][:2] for u in self.units])
                self.protocol(t)
                self.op.serve(self.units, self.wish) if STORY else self.op.move()
                for b in self.bodies:
                    b.state()
            if i % 20 == 0:
                self.record()
                [u.look() for u in self.units]
            if i % 25 == 0:
                self.exchange()
                self.work()
                self.order()
            for k, b in enumerate(self.bodies):
                if (i + 25 * k) % 50 == 0:
                    b.scan()
                if (i + 50 * k) % 100 == 0:
                    b.look()
                while b.queue and b.queue[0][0] <= t:
                    _, key, msg = b.queue.popleft()
                    b.p[key].publish(msg)
            if i % 250 == 0:
                self.outline()
            self.belt.step(
                0.002,
                all(
                    math.hypot(u.true()[0] - W.BELT[0], u.true()[1] - W.BELT[1]) > 1.25 or u.hand.job is None
                    for u in self.units
                ),
            )
            mujoco.mj_step(m, d)
            i += 1
            late = t0 + d.time / RATE - time.time()
            if late > 0.002:
                time.sleep(late)
            elif late < -0.5:
                t0 -= late
            if time.time() - shown > 60:
                print(
                    f"        {d.time:.0f} s simulated, {d.time / (time.time() - self.start):.2f} x real time, hits {[b.hits for b in self.bodies]}",
                    flush=True,
                )
                shown = time.time()
            for u in self.units:
                if d.xmat[u.bal.b][8] < 0.5:
                    self.tell("Ming" if u.pre else "Zing", "FELL")
                    return
        self.tell("Hall", "done" if self.end else "out of time")

    start = 0.0


if __name__ == "__main__":
    signal.signal(
        signal.SIGINT, signal.default_int_handler
    )  # run.sh starts this in the background, where the shell switches Ctrl-C off
    w = World()
    w.start = time.time()
    try:
        w.run(float(os.environ.get("UNTIL", 900)))
    except KeyboardInterrupt:
        pass
    off = {
        BOXES[k]: round(1000 * float(math.hypot(*(w.d.body(f"parcel{k}").xpos[:2] - W.STATIONS[BOXES[k][1]][:2]))))
        for k in w.placed
    }
    print("boxes off the middle of their stand (mm):", off, "\ncontacts:", [b.hit_log for b in w.bodies], flush=True)
    pickle.dump(
        dict(
            frames=w.frames,
            log=w.log,
            boxes=BOXES,
            story=STORY,
            off=off,
            hits=[b.hit_log for b in w.bodies],
            known=w.known,
            people=N.People.N,
        ),
        open(sys.argv[1], "wb"),
    )
