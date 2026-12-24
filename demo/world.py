"""The hall of the browser demo with Zing AND Ming in it, each with its own sensors in its own ROS 2 domain. Started by run.sh.

    python3 demo/world.py out.pkl        the whole shift; ROUNDS="1A,7S2;8S6,2D;M" records only these rounds

A shift is a row of rounds. In each round one robot brings a box from the belt to a workstation (1A: box 1 to workstation A) and the other one a box
from a shelf to dispatch (7S5: box 7 from shelf S5), so neither has to queue. Which robot does which they settle themselves: the
one that is nearer to the first box of the round takes it. Then both drive back to their
base, so that the page can put the rounds one after another without end, and Mingle (M) in between whenever the visitor asks for it. The two jobs of a
round take about the same time. The workers meanwhile empty the workstation of the round before and fill the shelf for the next one.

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
BASE = {"": (1.3, 5.3, 1.4), "ming_": (1.3, 4.0, 1.4)}  # every round starts and ends here; brain.py has the same places
SPEC = os.environ.get("ROUNDS", "M;1A,7S2;8S6,2D;3B,9S1;10S5,4E;5C,11S2;12S6,6F")
ROUNDS = [
    [(q[: 1 + q[1:2].isdigit()], q[1 + q[1:2].isdigit() :]) for q in r.split(",")] if r != "M" else "M"
    for r in SPEC.replace(" ", "").split(";")
]  # (box number, place)
KIND = ["mingle" if r == "M" else "work" for r in ROUNDS]
BOXES = [b for r in ROUNDS if r != "M" for b in r]
STORY = "M" in ROUNDS
AFTER = os.environ.get("AFTER")  # name of a recording that broke off: this one goes on after the last round it finished
PLACE = dict(BOXES)
WORK = [(-0.8, 2.5, 1.7, 9.2)]  # x0 x1 y0 y1: belt, dispatch and the robots' bases. Workers keep out
PITCH = 0.33  # m between boxes on the belt
FEED = 0.12  # m/s, belt; the first box comes in from outside three times as fast
AWAY = [-5.0, 12.0]  # where boxes are that nobody sees: not delivered yet, or gone
O = mujoco.mjtObj.mjOBJ_BODY


def chores(n):
    """What the workers do in round n: fill the shelf for the round after it, empty the workstation of the round before. After the last round comes the first."""
    work = [r for r in ROUNDS if r != "M"]
    if ROUNDS[n] == "M" or len(work) < 2:
        return []
    i = work.index(ROUNDS[n])
    put = [(b, "put", at) for b, at in work[(i + 1) % len(work)] if at in W.SHELVES]
    return put + [(b, "take", at) for b, at in work[i - 1] if at in W.STATIONS]


def build():
    """Hall, both robots, boxes on the belt, the net with its 5 kg, people."""
    s = mingle.join(1.3)
    dock.lock_geoms(s)
    w = s.worldbody
    known = W.furnish(s, "demo")
    W.light(s)
    x, y, _ = W.BELT
    for k, _ in enumerate(BOXES):
        pick.parcel(w, f"parcel{k}", AWAY[0] - k, AWAY[1], pick.BOX[2] + 0.001, 0.0, rgba=(0.76, 0.55, 0.30, 1))
    if STORY:
        net(s)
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
        x, y, yaw = BASE[self.pre]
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

    def contacts(self):
        """Only those between this robot and something else: looking at each of the hall's contacts takes time."""
        own = self.own[self.m.geom_bodyid[self.d.contact.geom]]
        return [self.d.contact[int(i)] for i in np.flatnonzero(own[:, 0] != own[:, 1])]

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


class Crew(N.People):
    """The workers. They carry cartons between racks and pallets, count stock, and do the chores the robots' work leaves: while the robots unload, they
    put the next ordered box on its shelf and take the last delivered one from its workstation. They keep to the right. With a robot in
    the way they wait 1.5 s, walk back and take another job first; a colleague behind them makes way. The robots are told nothing.
    At the end of a round each stands at its own place again (HOME), with empty hands."""

    # where they stand and which way they look: along both sides of the racks and at the pallets. The first four are HOME.
    # Wherever two of them stand, a robot (0.25 m round) still gets through the aisle
    SITES = [(4.9, 3.9, 1), (8.6, 2.95, -1), (6.1, 5.5, -1), (4.6, 8.05, 1), (6.1, 3.0, -1), (3.9, 1.4, 1), (8.1, 1.4, 1), (3.0, 0.15, -1), (8.8, 0.15, -1), (3.8, 3.0, -1)]  # fmt: skip

    def __init__(self, m, d, known, seed, moved=lambda box, spot: None):
        self.d, self.rng, self.moved = (
            d,
            np.random.default_rng(seed),
            moved,
        )  # moved: a worker put box down at spot, or took it away (None)
        self.S = [(x, y, f * math.pi / 2) for x, y, f in self.SITES]
        self.free = len(self.S)  # after these come the places for chores: in front of the shelves and workstations
        self.front = {}
        for name, (x, y, yaw) in {**W.SHELVES, **W.STATIONS}.items():
            self.front[name] = len(self.S)
            self.S.append((x - 0.55 * math.cos(yaw), y - 0.55 * math.sin(yaw), yaw))
        x, y = W.SURPRISE
        solid = (
            known + WORK + [(x - 0.17, x + 0.17, y - 0.15, y + 0.15)]
        )  # the robots don't know the loose carton, people see it
        self.ways = {}
        for i, a in enumerate(self.S):  # worked out beforehand: planning takes too long to do while driving
            for j, b in enumerate(self.S[:i]):
                if i >= self.free and j >= self.free:
                    continue
                stand = [
                    (x - 0.2, x + 0.2, y - 0.2, y + 0.2)
                    for k, (x, y, _) in enumerate(self.S)
                    if k not in (i, j) and k < self.free
                ]  # round the places where somebody may be at work
                for things in (solid + stand, solid):
                    self.hall = W.Map(things, 0.3)
                    q = self.hall.plan(a, b)
                    if q is not None:
                        self.ways[i, j], self.ways[j, i] = self.right(q), self.right(q[::-1])
                        break
        self.P = []
        self.chores, self.homing, self.south = [], True, True  # everybody stays at home until the first round
        for i in range(self.N):
            p = dict(
                id=m.body_mocapid[m.body(f"person{i}").id],
                home=i,
                site=i,
                seen=[i],
                way=None,
                at=np.array(self.S[i][:2]),
            )
            p.update(
                yaw=self.S[i][2], v=self.rng.uniform(0.95, 1.1), held=0.0, carry=0.0, reach=0.0, count=0.0, chore=None
            )
            self.P.append(p)
            self.begin(p, self.rng.uniform(1, 4))

    def round(self, chores, south):
        """A new round. chores: (box, "put" or "take", place). south: the aisle with the ramp is free; Mingle needs it for itself."""
        self.chores, self.homing, self.south = list(chores), False, south

    def done(self):
        """Everybody is back home with empty hands and has stood there for a second."""
        return self.homing and all(
            p["way"] is None and p["site"] == p["home"] and not p["carry"] and p["job"] == "count" and p["spent"] > 1
            for p in self.P
        )

    def busy(self):
        return bool(self.chores) or any(p["chore"] for p in self.P)

    def right(self, q):
        """The way moved to the right-hand side of the aisle, as far as there is room."""
        t = np.gradient(q, axis=0)
        n = np.c_[t[:, 1], -t[:, 0]] / np.maximum(np.hypot(*t.T), 1e-6)[:, None]
        off = np.zeros(len(q))
        for o in (0.1, 0.2, 0.3):
            off = np.where((self.hall.near(q + n * o) > 0.31) & (off > o - 0.15), o, off)
        s = np.arange(len(q)) * 0.05
        off = np.convolve(np.pad(off, 8, mode="edge"), np.ones(17) / 17, "valid")
        off = np.minimum(off, 0.5 * np.minimum(s, s[-1] - s))  # both ends stay exactly where they are
        return q + n * off[:, None]

    def begin(self, p, rest):
        """The job at the place just reached."""
        need = any(c[1] == "put" for c in self.chores) and not p["chore"]
        if p["chore"]:
            job = p["chore"][1] if p["site"] == self.front[p["chore"][2]] else "count"
        elif p["carry"]:
            job = "put"
        elif self.homing:
            job = "count"
        else:
            job = "take" if need or self.rng.random() < 0.6 else "count"
        if job == "take" and need:
            p["chore"] = self.chores.pop(next(i for i, c in enumerate(self.chores) if c[1] == "put"))
        p.update(way=None, rest=1.0 if job == "count" and p["chore"] else rest, spent=0.0, job=job)

    def leave(self, p, but=None):
        """The next place. A chore goes first. Otherwise one where nobody is or heads for, and the one this worker has not seen for longest."""
        if not p["chore"] and not p["carry"]:
            k = next((i for i, c in enumerate(self.chores) if c[1] == "take"), None)
            if k is not None:
                p["chore"] = self.chores.pop(k)
        # nobody takes the place somebody has just left either: with a robot in the way he comes back
        taken = {q for o in self.P if o is not p for q in (o["site"], o["site"] if o["way"] is None else o["come"])}
        j = None
        if p["chore"]:
            j = self.front[p["chore"][2]]
        elif self.homing and p["home"] not in taken | {but} and not (p["carry"] and p["site"] == p["home"]):
            j = p["home"]
        # from one shelf to another there is no way of its own: by way of another place
        if j is None or (j != p["site"] and (p["site"], j) not in self.ways):
            homes = {o["home"] for o in self.P if o is not p} if self.homing else set()
            free = [
                j
                for j in range(self.free)
                if (p["site"], j) in self.ways
                and j not in taken | homes
                and j != but
                and (self.south or self.S[j][1] > 1.6)
            ]
            if not free:
                return
            age = lambda j: p["seen"][::-1].index(j) if j in p["seen"] else 99
            j = max(free, key=lambda j: (min(age(j), 8), self.rng.random()))
        if j == p["site"]:
            self.begin(p, 5.0)
            return
        p.update(way=self.ways[p["site"], j], s=0.0, back=False, come=p["site"], site=j, held=0.0)

    def walk(self, dt, robots):
        for k, p in enumerate(self.P):
            goal = self.S[p["site"]]
            if p["way"] is None:  # at work
                was, p["spent"] = p["spent"] / p["rest"], p["spent"] + dt
                p["yaw"] += math.remainder(goal[2] - p["yaw"], math.tau) * min(1, 4 * dt)
                f = p["spent"] / p["rest"]
                stay = (
                    self.homing and p["site"] == p["home"] and p["job"] == "count" and not p["chore"] and not p["carry"]
                )
                p["count"] = float(p["job"] == "count" and 0.05 < f and (f < 0.95 or stay) and not p["carry"])
                p["reach"] = 0.0 if p["job"] == "count" else math.sin(math.pi * min(1.0, f)) ** 2
                if p["job"] != "count" and was <= 0.5 < f:
                    p["carry"] = float(p["job"] == "take")
                    c = p["chore"]
                    if c and p["site"] == self.front[c[2]]:
                        self.moved(c[0], c[2] if c[1] == "put" else None)
                        p["chore"] = None
                if f >= 1 and not stay:
                    p.update(reach=0.0, count=0.0)
                    self.leave(p, p.pop("but", None))
            else:
                q = p["way"]
                i = min(int(p["s"] / 0.05), len(q) - 1)
                p["at"] = at = q[i] + (p["s"] / 0.05 - i) * (q[min(i + 1, len(q) - 1)] - q[i]) * (i < len(q) - 1)
                step = -1 if p["back"] else 1
                ahead = q[min(max(i + 8 * step, 0), len(q) - 1)] - at
                n = np.linalg.norm(ahead)
                if n > 0.05:
                    p["yaw"] += math.remainder(math.atan2(ahead[1], ahead[0]) - p["yaw"], math.tau) * min(1, 5 * dt)
                u = ahead / max(n, 1e-6)
                robot = any(np.hypot(*(r - at)) < 0.9 and (r - at) @ u > 0 for r in robots)
                mate = meets = False  # somebody right in front: both stop, the one with the higher number goes back
                for o in self.P:
                    r = o["at"] - at
                    close = o is not p and n > 0.05 and 0 < r @ u < 0.7 and abs(u[0] * r[1] - u[1] * r[0]) < 0.42
                    mate |= close
                    meets |= close and o["way"] is not None and o["back"]  # one who had to turn round has no other way
                if (i >= len(q) - 1 and not p["back"]) or (p["back"] and p["s"] <= 0):
                    if p["back"]:  # had to turn round: another job, not the same way again
                        p["way"], p["rest"], p["spent"], p["job"] = None, 5.0, 0.0, "count"
                        if p["chore"] and p["chore"][1] == "take":
                            self.chores.append(p["chore"])
                            p["chore"] = None
                    else:
                        p["seen"].append(p["site"])
                        self.begin(p, self.rng.uniform(4, 6))
                elif robot or mate:
                    p["held"] += dt
                    if p["held"] > (0.3 if meets else 1.5 if robot else 1.5 + 1.5 * (self.N - k)) and not p["back"]:
                        p.update(back=True, but=p["site"], site=p["come"], held=0.0)
                    elif p["held"] > 4 and p["back"]:  # blocked on the way back as well
                        p.update(back=False, site=p.pop("but"), come=p["site"], held=0.0)
                else:
                    p["held"] = 0.0
                    p["s"] = max(0.0, p["s"] + step * p["v"] * dt)
            self.d.mocap_pos[p["id"]] = [*p["at"], W.height(*p["at"])]
            self.d.mocap_quat[p["id"]] = [math.cos(p["yaw"] / 2), 0, 0, math.sin(p["yaw"] / 2)]


DESK = (9.0, 7.9, -2.2)  # where the operator stands with the tablet


class Operator:
    """The person at the tablet. Gives the command, puts the net on Mingle and takes it off again; moved by a script."""

    def __init__(self, m, d):
        self.m, self.d, self.at, self.lean, self.steps, self.carry = m, d, DESK, 0.0, 0.0, False
        self.id = m.body("operator").mocapid[0]
        self.keys, self.t0, self.stage, self.way, self.walls = None, 0.0, "waits", [], []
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
        self.d.mocap_pos[self.id] = [*self.at[:2], W.height(*self.at[:2])]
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

    def back(self, robots, step=0.02):
        """Walk back to the desk, round the racks; stands still while a robot is right ahead. Called at 50 Hz. True on arrival."""
        if not self.way:
            self.way = [tuple(q) for q in W.Map(self.walls, 0.35).plan(self.at, DESK)[::4]] + [DESK[:2]]
        (a, b, yaw), (p, q) = self.at, self.way[0]
        far = math.dist((a, b), (p, q))
        if far > 1e-6 and not any(
            math.dist(r, (a, b)) < 0.9 and (r[0] - a) * (p - a) + (r[1] - b) * (q - b) > 0 for r in robots
        ):
            go = min(step, far)
            turn = math.remainder(math.atan2(q - b, p - a) - yaw, math.tau)
            self.steps += go
            self.at = (a + go * (p - a) / far, b + go * (q - b) / far, yaw + max(-0.06, min(0.06, turn)))
        if far < 0.03 and len(self.way) > 1:
            self.way.pop(0)
        elif far < 0.03:
            turn = math.remainder(DESK[2] - yaw, math.tau)
            self.at = (*DESK[:2], yaw + max(-0.06, min(0.06, turn)))
            return abs(turn) < 0.01
        return False

    def serve(self, units, wish):
        """The operator's part of the story. wish: what Zing asks for by radio ("load", "unload")."""
        d, there = self.d, self.move()
        x, y, h = self.centre()
        s, k = math.sin(h), math.cos(h)
        off = (self.at[0] - x) * -s + (self.at[1] - y) * k  # which side of Mingle the operator is on
        g = 1 if off >= 0 or wish == "unload" else -1  # at dispatch always the north side, where the conveyor is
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
            a, b = W.OUT[0] - 0.2, W.OUT[1]
            c = side(0.58)[0]
            end = yaw + math.remainder(-yaw, math.pi)  # the net lies along the conveyor
            out = (a, b + 0.62, -math.pi / 2)
            low = pick.TOP + 0.02
            self.follow(
                [
                    (0, self.at, 0.8, (*p, yaw)),
                    (2.5, side(0.58), 0.1, (p[0], p[1], 0.95, yaw)),
                    (5, (c, b + 0.62, -math.pi / 2), 0, (c, b, 0.95, end)),
                    (7.5, out, 0, (a, b, 0.95, end)),
                    (9, out, 0.5, (a, b, low, end)),
                    (10, out, 0.5, (a - 0.1, b, low, end)),
                    (11, out, 0, (a - 0.3, b, low, end)),
                    (15, out, 0, (a - 1.5, b, low, end)),
                ]
            )
        elif self.stage == "unloads":
            self.carry = d.time - self.t0 < 10
            if there:
                self.stage, self.way = "unloaded", []
        elif self.stage == "unloaded" and self.back([u.true()[:2] for u in units]):
            self.stage = "home"
        return self.stage


class Boxes:
    """Every box that no robot holds: on the belt, on a shelf, on the dispatch conveyor, or out of sight. A box on a stand is left to the physics."""

    def __init__(self, m, d):
        self.m, self.d = m, d
        self.adr = []
        for k in range(len(BOXES)):
            j = m.body_jntadr[m.body(f"parcel{k}").id]
            self.adr.append((m.jnt_qposadr[j], m.jnt_dofadr[j]))
        rng = np.random.default_rng(5)
        self.off = [(rng.uniform(-0.012, 0.012), math.pi + rng.uniform(-0.08, 0.08)) for _ in BOXES]
        self.belt = [k for k, (_, to) in enumerate(BOXES) if to in W.STATIONS]  # still on the belt, first one first
        self.at = {k: 1.9 + i * PITCH for i, k in enumerate(self.belt)}  # m to go to the front
        self.leaving, self.on = {}, False  # on: the operator has asked for the delivery
        self.stands = set()  # delivered by the round before the first one, and still on its workstation

    def put(self, k, x, y, z, yaw):
        a, v = self.adr[k]
        self.d.qpos[a : a + 7] = [x, y, z, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.d.qvel[v : v + 6] = 0

    def worker(self, box, spot):
        """A worker put this box on its shelf, or took it away. Workstations only before the shift starts."""
        k = [n for n, _ in BOXES].index(box)
        self.stands.discard(k)
        if spot is None:
            self.put(k, AWAY[0] - k, AWAY[1], pick.BOX[2] + 0.001, 0)
        elif spot in W.STATIONS:
            self.stands.add(k)
            self.put(k, *W.STATIONS[spot][:2], pick.TOP + pick.BOX[2] + 0.001, 0)
        else:
            x, y, yaw = W.SHELVES[spot]
            self.put(k, x, y, pick.TOP + pick.BOX[2] + 0.001, yaw + self.off[k][1])

    def front(self):
        return self.belt[0] if self.belt and self.at[self.belt[0]] <= 0 else None

    def step(self, dt, clear):
        """clear: no robot is at the belt."""
        if self.on and self.belt and clear and self.at[self.belt[0]] > 0:
            first = self.at[self.belt[0]]
            move = min((3 if first > PITCH else 1) * FEED * dt, first)
            for k in self.belt:
                self.at[k] -= move
        for k in self.belt:
            if self.at[k] > 0 and k not in self.stands:
                self.put(
                    k,
                    W.BELT[0] - self.at[k],
                    W.BELT[1] + self.off[k][0],
                    pick.TOP + pick.BOX[2] + 0.0005,
                    self.off[k][1],
                )
        for k, (x, y, yaw) in list(self.leaving.items()):
            x -= 1.5 * FEED * dt
            if x < W.X0 - 0.3:
                del self.leaving[k]
                self.put(k, AWAY[0] - k, AWAY[1], pick.BOX[2] + 0.001, 0)
            else:
                self.leaving[k] = (x, y, yaw)
                self.put(k, x, y, pick.TOP + pick.BOX[2] + 0.0005, yaw)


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
        self.boxes = Boxes(self.m, self.d)
        self.people = Crew(self.m, self.d, self.known, int(os.environ.get("SEED", 1)), self.boxes.worker)
        self.op = Operator(self.m, self.d)
        self.op.walls = self.known
        self.frames, self.log, self.radio, self.wish, self.end = [], [], [], "", None
        self.placed = {}
        self.said = {"": {}, "ming_": {}}
        self.takes, self.round, self.rounds, self.calm = {}, None, [], None  # takes: which box each robot is picking up
        work = [
            r for r in ROUNDS if r != "M"
        ]  # the hall looks as after the last round: the page starts again from there
        first, last = work[0] if work else [], work[-1] if work[1:] else []
        [self.boxes.worker(b, at) for b, at in first if at in W.SHELVES]
        [self.boxes.worker(b, at) for b, at in last if at in W.STATIONS]
        if AFTER:
            self.go_on(pickle.load(open(os.path.join(HERE, "data", AFTER, "world.pkl"), "rb")))

    def go_on(self, R):
        """Boxes, net and operator as they were at the end of the last finished round of recording R. Robots and workers are at their bases then, as they are now."""
        assert R["spec"] == SPEC, "the other recording has other rounds"
        self.rounds = [q for q in R["rounds"] if "to" in q]
        f = [f for f in R["frames"] if f["t"] <= self.rounds[-1]["to"]][-1]
        for b in [f"parcel{k}" for k in range(len(BOXES))] + ["carriage", "load"] * STORY:
            a = self.m.jnt_qposadr[self.m.body_jntadr[self.m.body(b).id]]
            self.d.qpos[a : a + 7] = f["q"][a : a + 7]
        self.d.mocap_pos[:], self.d.mocap_quat[:] = f["mocap"][:, :3], f["mocap"][:, 3:]
        done = {b for q in self.rounds for b in q["boxes"]}
        self.boxes.belt = [k for k in self.boxes.belt if BOXES[k][0] not in done]
        if done:
            self.boxes.stands.clear()
        self.boxes.at = {k: W.BELT[0] - self.d.qpos[self.boxes.adr[k][0]] for k in self.boxes.belt}
        if any(q["kind"] == "mingle" for q in self.rounds):
            self.op.stage = "home"

    def tell(self, who, text, **more):
        """One line of the story, for the operator's screen and the log."""
        self.log.append(dict(t=round(self.d.time, 2), who=who, text=text, **more))
        print(f"{self.d.time:6.1f} s  {who:8s} {text}", flush=True)

    def shift(self):
        """One round after the other. The next one starts when robots, workers and operator are all back in their places."""
        t, n = self.d.time, len(self.rounds)
        if self.round is None:
            if not all(self.said[p].get("state") == "free" for p in BASE):
                return
        else:
            kind, boxes = KIND[n - 1], ROUNDS[n - 1]
            nearly = (
                self.op.stage in ("unloads", "unloaded", "home")
                if kind == "mingle"
                else {b for b, _ in boxes} <= {q.get("box") for q in self.log if q.get("state") == "places"}
            )
            if nearly and not self.people.busy():
                self.people.homing = True
            home = all(self.said[p].get("state") == "home" and self.said[p].get("round") == n for p in BASE)
            still = all(abs(u.vel[0]) < 0.01 and abs(u.vel[1]) < 0.01 for u in self.units)
            if (
                not (home and still and self.people.done() and (kind != "mingle" or self.op.stage == "home"))
                or self.boxes.leaving
            ):
                self.calm = None
                return
            self.calm = self.calm or t
            if t - self.calm < 1:
                return
            self.rounds[-1]["to"] = t
            if n == len(ROUNDS):
                self.end = self.end or t + 1
                return
        kind, boxes = KIND[n], ROUNDS[n]
        self.calm, self.round = None, n
        self.rounds.append(dict(kind=kind, boxes=[] if kind == "mingle" else [b for b, _ in boxes], **{"from": t}))
        self.boxes.on |= kind == "work"
        self.people.round(chores(n), kind == "work")
        msg = dict(
            who="operator",
            cmd=kind,
            round=n + 1,
            last=n + 1 == len(ROUNDS),
            list={} if kind == "mingle" else dict(boxes),
        )
        self.radio.append((t + 0.03, "operator", json.dumps(msg)))
        if kind == "mingle":
            self.tell("Operator", "MINGLE: 5 kg for dispatch", list={}, round=n + 1)
            return
        for who, text, places in (
            ("Operator", "Empty the delivery at the door", W.STATIONS),
            ("Network", "New orders for dispatch", W.SHELVES),
        ):
            if part := {b: to for b, to in boxes if to in places}:
                self.tell(who, text, list=part, round=n + 1)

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
        self.said[pre] = m

    def work(self):
        """Orders from the brains to the bodies, and what the bodies report back. 20 Hz."""
        t = self.d.time
        for b in self.bodies:
            u = b.unit
            for j in b.jobs:
                what, *a = j.split()
                if what == "pick":
                    self.takes[u] = (
                        self.boxes.front()
                        if a[0] == "belt"
                        else next(k for k, q in enumerate(BOXES) if q in ROUNDS[self.round] and q[1] == a[0])
                    )
                    u.job("pick", W.BELT if a[0] == "belt" else W.SHELVES[a[0]], t)
                elif what == "place":
                    u.job("place", W.OUT if a[0] == "out" else W.STATIONS[a[0]], t)
            b.jobs.clear()
            if u.hand.job == "pick" and u.hand.step == "leave" and u.box is None:
                u.box = self.takes[u]
                if u.box in self.boxes.belt:
                    self.boxes.belt.remove(u.box)
            if u.hand.job == "place" and u.hand.step == "leave" and u.box is not None:
                self.placed[u.box] = t, tuple(self.d.body(f"parcel{u.box}").xpos[:2])
                if PLACE[BOXES[u.box][0]] in W.SHELVES:
                    self.gone = u, u.box
                u.box = None
            if (
                u.hand.job is None and self.gone and self.gone[0] is u
            ):  # the robot has let go and is clear: the conveyor takes the box out
                x = self.d.body(f"parcel{self.gone[1]}")
                self.boxes.leaving[self.gone[1]] = (x.xpos[0], x.xpos[1], math.atan2(x.xmat[3], x.xmat[0]))
                self.gone = None
            b.mask()
            s = dict(
                job=u.hand.job,
                step=u.hand.step if u.hand.job else "",
                result=u.result,
                box=u.box,
                belt=None if self.boxes.front() is None else BOXES[self.boxes.front()][0],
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
                crew=tuple(p[k] for p in self.people.P for k in ("carry", "reach", "count")),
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
                self.shift()
            for k, b in enumerate(self.bodies):
                if (i + 25 * k) % 50 == 0:
                    b.scan()
                if (i + 50 * k) % 100 == 0:
                    b.look()
                b.show()
            if i % 250 == 0:
                self.outline()
            self.boxes.step(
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

    start, gone = 0.0, None


if __name__ == "__main__":
    signal.signal(
        signal.SIGINT, signal.default_int_handler
    )  # run.sh starts this in the background, where the shell switches Ctrl-C off
    w = World()
    w.start = time.time()
    try:
        w.run(float(os.environ.get("UNTIL", 2400)))
    except KeyboardInterrupt:
        pass
    goal = lambda to: W.OUT if to in W.SHELVES else W.STATIONS[to]
    off = {BOXES[k][0]: round(1000 * math.dist(at, goal(BOXES[k][1])[:2])) for k, (_, at) in w.placed.items()}
    print("boxes off the middle of their stand (mm):", off, "\ncontacts:", [b.hit_log for b in w.bodies], flush=True)
    pickle.dump(
        dict(
            frames=w.frames,
            log=w.log,
            boxes=BOXES,
            story=STORY,
            rounds=w.rounds,
            spec=SPEC,
            after=AFTER,
            off=off,
            hits=[b.hit_log for b in w.bodies],
            known=w.known,
            people=N.People.N,
        ),
        open(sys.argv[1], "wb"),
    )
