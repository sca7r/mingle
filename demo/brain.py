"""What one robot decides in the browser demo. One of these per robot, in the robot's own ROS 2 domain. Started by run.sh.

    python3 demo/brain.py zing|ming        needs nav.launch.py (mode:=localize) in the same domain and world.py running

Nobody assigns the work. Both robots hear the list, each says by radio how far it is from the next box, and the one that is there first takes it. Driving is Nav2 on RTAB-Map's position; nothing here reads the simulator's truth.
"""

import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path += [os.path.join(HERE, "..", "..", "zing", "nav"), os.path.join(HERE, "..", "sim")]
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import Bool, String
from check_nav import Check
import warehouse as W

ME = sys.argv[1]
OTHER = {"zing": "ming", "ming": "zing"}[ME]
AWAY = 1.05  # m from the axle to the middle of a stand, where picking starts
QUEUE = (2.4, 5.4, math.pi / 2)  # where to wait while the other one is at the belt
OUT_QUEUE = (2.6, 3.2, -2.45)  # and while it is at dispatch
BASE = {"zing": (1.3, 5.3, 1.4), "ming": (1.3, 4.0, 1.4)}  # every round starts and ends here
OUT, BACK = (
    (6.0, 6.8, 0.0),
    (6.1, 3.45, math.pi),
)  # one-way traffic: with a box through the north aisle, back through the middle one, so the robots never meet head-on
MEET = {"zing": (6.37, 6.9, 0.0), "ming": (7.63, 6.9, math.pi)}
DISPATCH = (1.9, 0.8, math.pi)  # Zing's axle, in the far corner; Ming then stands 0.7 m further on
RAMP = [
    (9.6, 4.6, -math.pi / 2),
    (9.0, 0.8, math.pi),
]  # Mingle's way there: round the east end of the racks, then over the ramp
SPEED = 0.35  # m/s, average with turns, for the estimate "how long until I am there"


class Brain:
    def __init__(self):
        self.c = c = Check()
        n = c.nav
        self.out, self.job_pub, self.mingle = (
            n.create_publisher(String, "/radio_out", 10),
            n.create_publisher(String, "/job", 5),
            n.create_publisher(Bool, "/mingle", 1),
        )
        self.order, self.other, self.body, self.done, self.state = (
            None,
            {},
            {},
            set(),
            dict(who=ME, state="starting"),
        )
        n.create_subscription(String, "/radio_in", self.hear, 10)
        n.create_subscription(String, "/body", lambda m: setattr(self, "body", json.loads(m.data)), 5)
        n.create_timer(0.2, self.beat)
        self.gave, self.heard = None, -1e9
        ease = c.ease
        c.ease = lambda x, y: self.creep() if self.gives_way() else ease(x, y)

    def now(self):
        return self.c.nav.get_clock().now().nanoseconds * 1e-9

    def beat(self):
        """Five times a second: who I am, what I do, where I am."""
        p = self.c.where()
        if p:
            self.state.update(x=round(p[0], 2), y=round(p[1], 2), yaw=round(p[2], 2))
        self.out.publish(String(data=json.dumps({**self.state, "taken": sorted(self.done)})))

    def gives_way(self):
        """Both robots driving and closer than 1.5 m: the one that has the other ahead lets it go. Head-on, the one without a box waits, and with equal loads Ming."""
        p, o = self.c.where(), self.other
        near = (
            p and self.state.get("going") and o.get("going") and "x" in o and math.dist(p[:2], (o["x"], o["y"])) < 1.5
        )
        if near:
            ahead = lambda a, b: math.cos(math.atan2(b[1] - a[1], b[0] - a[0]) - a[2]) > 0.2  # is b in front of a?
            q = o["x"], o["y"], o["yaw"]
            mine, its = ahead(p, q), ahead(q, p)
            rank = lambda s, who: (s.get("state") == "carries", who == "zing")
            near = mine and (not its or rank(self.state, ME) < rank(o, OTHER))
        self.gave = (self.gave or self.now()) if near else None
        return bool(near) and self.now() - self.gave < 15  # never for ever: after that the planner finds a way round

    def creep(self):
        if self.c.cap != 0.02:
            self.c.cap = 0.02
            self.c.slow.publish(SpeedLimit(percentage=False, speed_limit=0.02))  # 0 would mean "no limit"

    def say(self, text, state=None, **more):
        """Tell the other robot and the operator's screen. box, to, ask stay until the next call."""
        for k in ("box", "to", "ask", "bid", "eta", "claim"):
            self.state.pop(k, None)
        self.state.update(say=text, **more)
        if state:
            self.state["state"] = state
        self.beat()
        print(f"{self.now():6.1f} s  {text} {more or ''}", flush=True)

    def hear(self, m):
        m = json.loads(m.data)
        if m["who"] == "operator":
            self.order = m
        elif m["who"] == OTHER:
            self.other, self.heard = m, self.now()
            self.done |= {m["box"]} if m.get("box") else set()
            self.done |= set(m.get("taken", ()))  # also what it took while the radio was down

    def until(self, cond, limit=600):
        """Waits in simulated time, so a slow computer changes nothing."""
        t0 = self.now()
        while not cond():
            rclpy.spin_once(self.c.nav, timeout_sec=0.05)
            if self.now() - t0 > limit:
                return False
        return True

    def pause(self, s):
        t0 = self.now()
        self.until(lambda: self.now() - t0 > s)

    def way(self, x, y):
        """Metres to drive to (x, y), from Nav2's planner; straight line if it finds nothing."""
        g, s = PoseStamped(), PoseStamped()
        g.header.frame_id = s.header.frame_id = "map"
        p = self.c.here()
        g.pose.position.x, g.pose.position.y, g.pose.orientation.w = float(x), float(y), 1.0
        s.pose.position.x, s.pose.position.y, s.pose.orientation.w = float(p[0]), float(p[1]), 1.0
        path = self.c.nav.getPath(s, g)
        P = [(q.pose.position.x, q.pose.position.y) for q in path.poses] if path else []
        return sum(math.dist(a, b) for a, b in zip(P, P[1:])) if len(P) > 1 else math.dist(p[:2], (x, y))

    def go(self, x, y, yaw, tries=12, via=None):
        """Drive there. A plan that fails is asked for again: people and the other robot move on."""
        for k in range(tries):
            p = self.c.here()
            lane = [OUT] if p[0] < 4 and x > 9 else [BACK] if p[0] > 9 and x < 4 else []
            self.state["going"] = True
            r, _ = self.c.go(x, y, yaw, limit=1500, via=lane if via is None else via)
            via = []  # a second try goes straight from where it stopped, whatever way is free
            p = self.c.here()
            if r != "ok" and 0.3 < math.dist(p[:2], (x, y)) < 0.9 and self.state.get("state") != "joined drive":
                # What stood there may be gone, but this close the cameras don't see the floor, and its mark would stay
                # in the map: step back and look
                a = math.atan2(p[1] - y, p[0] - x)
                self.c.go(x + math.cos(a), y + math.sin(a), a + math.pi, limit=1500)
            self.state["going"] = False
            if r == "ok":
                return True
            print(f"        drive to ({x:.1f}, {y:.1f}): {r}, {math.dist(p[:2], (x, y)):.2f} m away", flush=True)
            if r == "FELL":
                sys.exit("fell")
            if math.dist(p[:2], (x, y)) < 0.3 and abs(math.remainder(p[2] - yaw, math.tau)) < 0.3:
                return True
            self.pause(3)
        sys.exit(f"could not reach ({x}, {y})")

    def do(self, job):
        """Pick or place with the body's own controller."""
        self.until(lambda: not self.body.get("job"))
        self.job_pub.publish(String(data=job))
        if not self.until(lambda: self.body.get("job"), 5):
            sys.exit(f"{job}: did not start")  # otherwise the result of the job before would count
        self.until(lambda: not self.body.get("job") and self.body.get("result"))
        if self.body["result"] != "done":
            sys.exit(f"{job}: {self.body['result']}")

    def silent(self):
        """No word from the other robot for 2 s (it speaks five times a second): nobody knows which box it takes."""
        return self.now() - self.heard > 2

    def free(self):
        return self.other.get("state") in ("free", "starting", None)

    def take(self):
        """Agree on who takes the next box. Returns its number (the boxes come off the belt in the list's order), or None if all are taken."""
        while True:
            left = [b for b in self.order["list"] if b not in self.done]
            if not left:
                return None
            b = left[0]
            eta = self.way(*self.ahead(self.source(b))[:2]) / SPEED
            self.say("free, looks at the list", "free", bid=b, eta=round(eta, 1))
            self.pause(1.5)
            if self.silent():  # a box in the hand is brought to its place, but no new one is fetched
                self.say(f"waits: no word from {OTHER.title()}", "waits")
                self.until(lambda: not self.silent(), 1e9)
                continue
            if b in self.done:
                continue
            o = self.other
            if o.get("bid") == b and (o["eta"], OTHER) < (eta, ME):  # the other one is there first
                if self.until(lambda: b in self.done, 20):
                    continue
            self.done.add(b)
            return b

    def source(self, b):
        return W.SHELVES.get(self.order["list"][b], W.BELT)

    def ahead(self, spot):
        """Where the robot stands in front of a belt, shelf or workstation before it picks or places."""
        x, y, yaw = spot
        return x - AWAY * math.cos(yaw), y - AWAY * math.sin(yaw), yaw

    def belt_free(self):
        o = self.other
        goes = o.get("state") in ("fetches", "picks") and o.get("to") in W.STATIONS
        return not goes and math.dist((o.get("x", 99), o.get("y", 99)), W.BELT[:2]) > 1.9

    def out_free(self):
        """Dispatch: free unless the other one is there or has said that it goes there now."""
        o = self.other
        far = math.dist((o.get("x", 99), o.get("y", 99)), W.OUT[:2])
        return far > 1.9 and not o.get("claim")

    def work(self):
        """One box after the other, until the list is empty."""
        while (b := self.take()) is not None:
            to = self.order["list"][b]
            (self.unload if to in W.STATIONS else self.send)(b, to)
            self.pause(1)

    def unload(self, b, to):
        """From the belt to a workstation."""
        if not self.belt_free():
            self.say(f"waits: {OTHER.title()} is at the belt", "waits", box=b, to=to)
            self.go(*QUEUE)
            self.until(self.belt_free)
        self.say(f"fetches box {b} from the belt", "fetches", box=b, to=to)
        self.go(*self.ahead(W.BELT))
        self.until(lambda: self.body.get("belt") == b, 60)
        self.say(f"picks up box {b}", "picks", box=b, to=to)
        self.do("pick belt")
        self.say(f"carries box {b} to workstation {to}", "carries", box=b, to=to)
        self.go(*self.ahead(W.STATIONS[to]))
        self.say(f"puts box {b} down at {to}", "places", box=b, to=to)
        self.do(f"place {to}")
        self.say(f"box {b} delivered to {to}", "delivered", box=b, to=to)

    def send(self, b, at):
        """From a shelf to dispatch."""
        self.say(f"fetches box {b} from shelf {at}", "fetches", box=b, to=at)
        self.go(*self.ahead(W.SHELVES[at]))
        self.say(f"picks up box {b}", "picks", box=b, to=at)
        self.do(f"pick {at}")
        if not self.out_free():
            self.say(f"waits: {OTHER.title()} is at dispatch", "waits", box=b, to=at)
            self.go(*OUT_QUEUE)
            self.until(self.out_free)
        self.say(f"carries box {b} to dispatch", "carries", box=b, to=at, claim=True)
        self.go(*self.ahead(W.OUT))
        self.say(f"puts box {b} on the conveyor", "places", box=b, to=at, claim=True)
        self.do("place out")
        self.say(f"box {b} is on its way out", "delivered", box=b, to=at)

    def pair(self):
        """The operator story: meet, lock, carry the net to dispatch as one robot, part."""
        self.say("drives to the meeting point", "to the meeting point")
        self.go(*MEET[ME])
        self.say("ready to mingle", "ready")
        self.until(lambda: self.other.get("state") == "ready")
        self.mingle.publish(Bool(data=True))
        both = lambda s: self.body.get("peer") == self.body.get("other") == s
        if not self.until(lambda: both("MINGLE"), 200):
            sys.exit("did not lock")
        if ME == "ming":
            self.say("joined: Zing leads", "joined")
            self.until(lambda: both("SOLO"))
            self.say("free again", "parted")
            return
        self.say("joined: asks the operator for the load", "joined", ask="load")
        self.until(lambda: self.body.get("op") == "loaded")
        self.say("Mingle drives the 5 kg load to dispatch", "joined drive", ask="load")
        self.go(*DISPATCH, via=RAMP)
        self.say("at dispatch: safe to unload", "joined", ask="unload")
        self.until(lambda: self.body.get("op") == "unloaded")
        self.say("Mingle becomes Zing and Ming again", "parting")
        self.mingle.publish(Bool(data=False))
        self.until(lambda: both("SOLO"), 120)
        self.say("free again", "parted")

    def run(self):
        c = self.c
        c.wait(lambda: c.truth and c.map and self.body, 300, "the stack")
        c.nav._waitForNodeToActivate("bt_navigator")
        self.say("switched on: looks round to find out where it is", "starting")
        c.find_self()
        c.note()
        print(f"        found itself, {100 * c.err[-1][0]:.0f} cm off", flush=True)
        c.err.clear()
        self.say("knows where it is", "free")
        n = 0
        while not (self.order and self.order["round"] == n and self.order["last"]):  # rounds: see world.py
            self.until(lambda: self.order and self.order["round"] > n, 1e9)
            n = self.order["round"]
            self.done = set()
            {"work": self.work, "mingle": self.pair}[self.order["cmd"]]()
            self.say("drives back to its base", "returns")
            self.go(*BASE[ME])
            self.say("ready for the next job", "home", round=n)
        e = sorted(x[0] for x in c.err)
        print(
            f"position error: median {100 * e[len(e) // 2]:.1f} cm, worst {100 * e[-1]:.1f} cm; contacts {c.truth[3]:.0f}",
            flush=True,
        )
        self.pause(20)


def check():
    """Without ROS: the other robot takes box a, falls silent at 5 s, takes c meanwhile and is heard again at 60 s."""
    b, t, took = Brain.__new__(Brain), [0.0], []
    b.order, b.other, b.done, b.state, b.heard = dict(list=dict.fromkeys("abcd", "out")), {}, set(), {}, -1e9
    b.now, b.say, b.way, b.ahead, b.source = lambda: t[0], lambda *a, **k: None, lambda *a: 1, lambda s: (0, 0), str

    def until(cond, limit=600):
        end = t[0] + limit
        while not cond() and t[0] < end:
            t[0] += 0.2
            if not 5 < t[0] < 60:
                b.hear(String(data=json.dumps(dict(who=OTHER, taken=["a"] if t[0] < 60 else ["a", "c"]))))
        return cond()

    b.until = until
    while (box := b.take()) is not None:
        took.append((box, t[0]))
        until(lambda: False, 10)  # brings it to its place
    assert [k for k, _ in took] == ["b", "d"], took
    assert took[0][1] < 5 and took[1][1] > 60, took
    print("brain ok")


if __name__ == "__main__":
    check() if "check" in sys.argv else Brain().run()
