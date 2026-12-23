"""What one robot decides in the browser demo. One of these per robot, in the robot's own ROS 2 domain. Started by run.sh.

    python3 demo/brain.py zing|ming        needs nav.launch.py (mode:=localize) in the same domain and world.py running

Nobody assigns the work. Both robots hear the operator's list, each says by radio how far it is from the belt, and the one that is there first takes
the next box. Driving is Nav2 on RTAB-Map's position; nothing here reads the simulator's truth.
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
OUT, BACK = (
    (6.0, 6.3, 0.0),
    (6.1, 3.45, math.pi),
)  # one-way traffic: with a box through the north aisle, back through the middle one, so the robots never meet head-on
MEET = {"zing": (6.37, 6.9, 0.0), "ming": (7.63, 6.9, math.pi)}
DISPATCH = (1.2, 2.55, -math.pi / 2)  # Zing's axle; Ming then stands 0.7 m further on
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
        self.list, self.story, self.other, self.body, self.done, self.state = (
            None,
            False,
            {},
            {},
            set(),
            dict(who=ME, state="starting"),
        )
        n.create_subscription(String, "/radio_in", self.hear, 10)
        n.create_subscription(String, "/body", lambda m: setattr(self, "body", json.loads(m.data)), 5)
        n.create_timer(0.2, self.beat)
        self.gave = None
        ease = c.ease
        c.ease = lambda x, y: self.creep() if self.gives_way() else ease(x, y)

    def now(self):
        return self.c.nav.get_clock().now().nanoseconds * 1e-9

    def beat(self):
        """Five times a second: who I am, what I do, where I am."""
        p = self.c.where()
        if p:
            self.state.update(x=round(p[0], 2), y=round(p[1], 2), yaw=round(p[2], 2))
        self.out.publish(String(data=json.dumps(self.state)))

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
        for k in ("box", "to", "ask", "bid", "eta"):
            self.state.pop(k, None)
        self.state.update(say=text, **more)
        if state:
            self.state["state"] = state
        self.beat()
        print(f"{self.now():6.1f} s  {text} {more or ''}", flush=True)

    def hear(self, m):
        m = json.loads(m.data)
        if m["who"] == "operator":
            self.list, self.story = m["list"], m["mingle"]
        elif m["who"] == OTHER:
            self.other = m
            if m.get("box"):
                self.done.add(m["box"])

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

    def go(self, x, y, yaw, tries=4):
        """Drive there. A plan that fails is asked for again: people and the other robot move on."""
        for k in range(tries):
            p = self.c.here()
            via = [OUT] if p[0] < 4 and x > 9 else [BACK] if p[0] > 9 and x < 4 else []
            self.state["going"] = True
            r, _ = self.c.go(x, y, yaw, limit=1500, via=via)
            self.state["going"] = False
            p = self.c.here()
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

    def free(self):
        return self.other.get("state") in ("free", "starting", None)

    def take(self):
        """Agree on who takes the next box. Returns its number (the boxes come off the belt in the list's order), or None if all are taken."""
        while True:
            left = [b for b in self.list if b not in self.done]
            if not left:
                return None
            b = left[0]
            stand = W.BELT[0] + AWAY, W.BELT[1]
            eta = self.way(*stand) / SPEED
            self.say("free, looks at the list", "free", bid=b, eta=round(eta, 1))
            self.pause(1.5)
            if b in self.done:
                continue
            o = self.other
            if o.get("bid") == b and (o["eta"], OTHER) < (eta, ME):  # the other one is there first
                if self.until(lambda: b in self.done, 20):
                    continue
            self.done.add(b)
            return b

    def belt_free(self):
        o = self.other
        return (
            o.get("state") not in ("fetches", "picks") and math.dist((o.get("x", 99), o.get("y", 99)), W.BELT[:2]) > 1.9
        )

    def unload(self):
        while (b := self.take()) is not None:
            to = self.list[b]
            self.say(f"takes box {b} for workstation {to}", "fetches" if self.belt_free() else "waits", box=b, to=to)
            if not self.belt_free():
                self.say(f"waits: {OTHER.title()} is at the belt", "waits", box=b, to=to)
                self.go(*QUEUE)
                self.until(self.belt_free)
            self.say(f"drives to the belt for box {b}", "fetches", box=b, to=to)
            self.go(W.BELT[0] + AWAY, W.BELT[1], math.pi)
            self.until(lambda: self.body.get("belt") == list(self.list).index(b), 60)
            self.say(f"picks up box {b}", "picks", box=b, to=to)
            self.do("pick")
            self.say(f"carries box {b} to workstation {to}", "carries", box=b, to=to)
            x, y, yaw = W.STATIONS[to]
            self.go(x - AWAY, y, yaw)
            self.say(f"puts box {b} down at {to}", "places", box=b, to=to)
            self.do(f"place {to}")
            self.say(f"box {b} delivered to {to}", "delivered", box=b, to=to)
            self.pause(1)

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
            self.say("free again", "finished")
            return
        self.say("joined: asks the operator for the load", "joined", ask="load")
        self.until(lambda: self.body.get("op") == "loaded")
        self.say("Mingle drives the 5 kg load to dispatch", "joined drive", ask="load")
        self.go(*DISPATCH)
        self.say("at dispatch: safe to unload", "joined", ask="unload")
        self.until(lambda: self.body.get("op") == "unloaded")
        self.say("Mingle becomes Zing and Ming again", "parting")
        self.mingle.publish(Bool(data=False))
        self.until(lambda: both("SOLO"), 120)
        self.say("free again", "finished")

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
        self.until(lambda: self.list is not None)
        self.unload()
        if self.story:
            self.pair()
        else:
            self.say("all boxes delivered", "finished")
        e = sorted(x[0] for x in c.err)
        print(
            f"position error: median {100 * e[len(e) // 2]:.1f} cm, worst {100 * e[-1]:.1f} cm; contacts {c.truth[3]:.0f}",
            flush=True,
        )
        self.pause(20)


if __name__ == "__main__":
    Brain().run()
