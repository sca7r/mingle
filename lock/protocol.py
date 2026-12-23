"""How Zing and Ming pair, dock, drive joined and part. Runs on each robot; no simulator, no network code in here.

Every robot broadcasts one fixed-size status message at 20-50 Hz and nothing else: no requests, no acknowledgements. A step is
taken only when both robots report the current one as done, so a lost message costs a few ms and never a wrong state.

    python3 lock/protocol.py        self-check (stdlib only)
"""

import hashlib, hmac, math, struct
from dataclasses import astuple, dataclass

SOLO, PAIR, MEET, ALIGN, INSERT, SQUEEZE, TUG, MINGLE, RELEASE, BACKOFF = range(10)
NAMES = "SOLO PAIR MEET ALIGN INSERT SQUEEZE TUG MINGLE RELEASE BACKOFF".split()
TONGUE, SOCKET = 0, 1  # Zing, Ming
VERSION, LINK_LOST, TRIES, REBALANCE = 1, 0.5, 9, 3.0  # s without a message = link lost
TIMEOUT = {
    PAIR: 30,
    MEET: 180,
    ALIGN: 30,
    INSERT: 15,
    SQUEEZE: 1.5,
    TUG: 4,
    RELEASE: 15,
    BACKOFF: 15,
}  # SQUEEZE short: the pads close in 0.3 s, and two balancers hooked together run away within seconds
JOINED, STANDOFF = 0.712, 0.840  # hip gap locked / waiting outside the lock (tongue reaches the socket at 0.737)
PAD_OPEN, PAD_LOCK, PAD_DOCK = (
    0.070,
    0.060,
    0.065,
)  # half gap between pads; 65 centres the tongue in Ming's mouth: 1.3 mm free each side
# A retry with the same aim repeats the same calibration error, so Zing tries another one each time: (sideways, up) steps of 5 mm at the partner's hip and 0.6 deg of arm
SEARCH, SIDE, RISE = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)], 0.005, 0.011
TAG = (
    0.0490,
    0.1582,
    -0.045,
)  # one tag on the front of each leg (left; the right one mirrored), hip frame. Two tags and two cameras: one of them is in the picture up to 34 deg off, a single pair straight ahead managed 21
LENS = (0.0450, 0.1610)  # front cameras, hip frame, left; the right one mirrored


@dataclass
class Msg:
    id: int
    kind: int
    state: int
    ready: bool
    peer: int
    seq: int
    battery: int
    pic: int = 0
    seen: int = 0
    age: float = 0  # my last picture: its count, tags seen in it (1 left leg, 2 right leg), seconds ago
    lx: float = 0
    ly: float = 0
    rx: float = 0
    ry: float = 0  # where I saw the partner's left and right tag, my own levelled hip frame, m
    go: float = 0
    spin: float = 0  # how I move, measured: forward at the hip m/s, turning rad/s
    x: float = 0
    y: float = 0
    yaw: float = 0  # my pose in the shared map
    pitch: float = 0  # my body pitch now: it moves my tag
    v: float = 0
    vy: float = 0
    w: float = 0  # joined: the leader's forward and sideways speed and yaw rate
    loaded: bool = False  # a carriage is strapped across the arms
    pad: float = PAD_OPEN
    grip: float = 0  # my measured half gap, m, and squeeze force, N: my partner checks my half of the lock too
    FMT = "<BHBB?HIBBB14f?2f"

    def pack(self, key):
        b = struct.pack(self.FMT, VERSION, *astuple(self))
        return b + hmac.digest(key, b, hashlib.sha256)[:8]

    @classmethod
    def unpack(cls, b, key):
        """None for anything that isn't a well-formed message from a robot holding our key: radio input moves motors."""
        if len(b) != struct.calcsize(cls.FMT) + 8 or not hmac.compare_digest(
            hmac.digest(key, b[:-8], hashlib.sha256)[:8], b[-8:]
        ):
            return None
        ver, *f = struct.unpack(cls.FMT, b[:-8])
        m = cls(*f)
        ok = ver == VERSION and m.kind in (TONGUE, SOCKET) and m.state < len(NAMES) and all(map(math.isfinite, f[8:]))
        return m if ok else None


def tag_at(pitch, k=1):
    return TAG[0] * math.cos(pitch) + TAG[2] * math.sin(pitch), TAG[1] * (
        1 - 2 * k
    )  # my tag in my levelled hip frame; k: 0 left leg, 1 right


def partner_pose(mine, my_tag, theirs, their_tag):
    """Partner's hip (x, y, yaw) in my frame. mine = its tag as I see it, theirs = my tag as it sees it.
    Two points known in both frames fix the pose, so no angle is ever read off a small tag."""
    yaw = math.atan2(mine[1] - my_tag[1], mine[0] - my_tag[0]) - math.atan2(
        their_tag[1] - theirs[1], their_tag[0] - theirs[0]
    )
    c, s = math.cos(yaw), math.sin(yaw)
    mx, my = (mine[0] + my_tag[0]) / 2, (mine[1] + my_tag[1]) / 2
    nx, ny = (their_tag[0] + theirs[0]) / 2, (their_tag[1] + theirs[1]) / 2
    return mx - c * nx + s * ny, my - s * nx - c * ny, yaw % math.tau


class Peer:
    """One robot's side of the protocol. Feed receive() and update(); read state, v, w, pad."""

    def __init__(self, id, kind):
        self.id, self.kind = id, kind
        self.want = False
        self.box = False
        self.arms_up = True
        self.loaded = False
        self.battery = 100  # want: the user said "mingle"; arms_up: arms are level, ready to dock; loaded: carriage fitted, set by a button or sensor
        self.state, self.t0, self.peer, self.tries, self.seq = SOLO, 0.0, None, 0, 0
        self.heard, self.ready, self.fail, self.v, self.w, self.pad = -1e9, False, "", 0.0, 0.0, PAD_OPEN
        self.good, self.best = None, 9.0
        self.pose = None
        self.mine = (PAD_OPEN, 0.0)
        self.aim = self.learned = (0, 0)
        self.rise = 0.0
        self.tug = []
        self.tug_end = []  # learned: the aim that worked last time
        self.hold = None  # pads were closed when I started: they may be the lock, so keep them there until my partner tells or a person says "mingle"
        self.rigid = False  # True: locked, so four wheels on one frame. Don't balance: hold the legs, wheels follow v

    def receive(self, m, t):
        if (
            m is None
            or m.id == self.id
            or m.kind == self.kind
            or (self.state != SOLO and self.peer and m.id != self.peer.id)
        ):
            return
        if self.peer and m.id == self.peer.id and m.seq <= self.peer.seq and t - self.heard < LINK_LOST:
            return  # old or replayed
        # ponytail: a replay after 0.5 s of silence gets through (a rebooted robot restarts its count); add a boot nonce if that matters
        self.peer, self.heard = m, t

    def go(self, s, t, why=""):
        self.state, self.t0, self.ready, self.good, self.best = s, t, False, None, 9.0
        if why:
            self.fail = why
        if s == SOLO:
            self.tries = 0
            self.want = False
        if s == MINGLE:
            self.learned = self.aim
        if s == ALIGN and self.kind == TONGUE:
            k = SEARCH[min(self.tries, len(SEARCH) - 1)]
            self.aim = (self.learned[0] + k[0], self.learned[1] + k[1])
            self.rise = self.aim[1] * RISE
        self.tug_end = self.tug[-20:] or self.tug_end
        self.tug = []

    def held(self, ok, t, T):
        """True once ok has been true for T seconds."""
        self.good = (self.good or t) if ok else None
        return bool(ok) and t - self.good >= T

    def update(self, t, pose=None, pad=PAD_OPEN, grip=0.0):
        """pose: the partner's hip (x, y, heading) in my frame (fuse.py) or None; pad: measured half gap. Returns True on a state change."""
        self.mine = (pad, grip)
        s0, p, link = self.state, self.peer, t - self.heard < LINK_LOST
        self.pose = pose if link else None
        gap = math.hypot(*self.pose[:2]) if self.pose else None
        self.v = self.w = 0.0
        s = self.state
        age = t - self.t0
        if s == SOLO:
            if self.hold is None:
                self.hold = pad < PAD_LOCK + 0.002
            if self.want or (link and p.peer == self.id and p.state != MINGLE):
                self.hold = False
            self.pad = (
                min(pad, PAD_LOCK) if self.hold else pad if self.box or (gap and gap < JOINED + 0.025) else PAD_OPEN
            )  # never move the pads with the lock engaged
            if link and p.peer == self.id and p.state == MINGLE and pad < PAD_LOCK + 0.002:
                self.pad = PAD_LOCK
                self.go(MINGLE, t)
                self.want = True  # I rebooted while locked: don't open
            elif self.want or (not self.hold and link and p.state == PAIR and p.peer in (0, self.id)):
                self.go(PAIR, t) if not self.box else self.go(SOLO, t, "put the box down first")
        elif s == MINGLE:
            self.pad = PAD_LOCK
            if link and p.state == RELEASE:
                self.go(RELEASE, t)
            elif link and self.want is False and self.kind == TONGUE and not (self.loaded or p.loaded):
                self.go(RELEASE, t)  # the leader decides; no link = stay locked and stand still
        elif s == TUG and not link:
            self.go(MINGLE, t)  # the lock is closed and the partner may already have stopped balancing: never open now
        elif not link and age > LINK_LOST and s not in (PAIR, BACKOFF):
            self.go(SOLO, t, "link lost") if s in (MEET, ALIGN) else self.escape(t)
        elif s not in (PAIR, BACKOFF, RELEASE) and link and p.state == BACKOFF and not p.ready:
            self.back_off(t, "partner backed off")
        elif s not in (PAIR, RELEASE) and link and p.state == SOLO and age > LINK_LOST:
            self.go(SOLO, t, "partner left") if s in (MEET, ALIGN, BACKOFF) else self.escape(t)
        elif age > TIMEOUT[s]:
            self.go(SOLO, t, NAMES[s] + " timed out") if s in (PAIR, MEET, RELEASE, BACKOFF) else self.back_off(
                t, NAMES[s] + " timed out"
            )
        else:
            self.dock(t, gap, pad, link)
        # both done -> next. A partner one step ahead went there because I said ready: while docking, follow it even if a noisy reading has taken my "ready" back
        if self.state == s and link and s in NEXT:
            ahead = p.state == NEXT[s]
            if (self.ready and (ahead or (p.state == s and p.ready))) or (ahead and s in (ALIGN, INSERT, SQUEEZE, TUG)):
                self.go(NEXT[s], t)
        self.rigid = self.state in (TUG, MINGLE) or (
            self.state == RELEASE and t - self.t0 < REBALANCE
        )  # before the pin hooks the joint still slides, so both must balance
        return self.state != s0

    def back_off(self, t, why):
        self.tries += 1
        self.go(BACKOFF, t, why)

    def escape(self, t):  # link gone with the arms engaged: open and reverse without the partner's help
        self.go(BACKOFF, t, "link lost")

    def dock(self, t, gap, pad, link):
        s, p, ming = self.state, self.peer, self.kind == SOCKET
        self.pad = {SQUEEZE: PAD_LOCK, TUG: PAD_LOCK}.get(s, PAD_DOCK) if ming else PAD_LOCK
        if s == RELEASE and t - self.t0 < REBALANCE:
            self.pad = PAD_LOCK
            return  # legs lean back to the balancing pose before the lock opens
        if gap and s in (ALIGN, INSERT, BACKOFF, RELEASE):
            self.w = max(
                -0.4, min(0.4, 2.0 * math.atan2(self.pose[1] - self.aim[0] * SIDE, self.pose[0]))
            )  # both face each other = aligned
        facing = (
            gap
            and abs(self.pose[1] - self.aim[0] * SIDE) < 0.0015
            and abs(math.remainder(self.pose[2] - math.pi, math.tau)) < math.radians(0.8)
        )
        if s == PAIR:
            self.ready = link and p.state in (PAIR, MEET) and p.peer == self.id and self.tries < TRIES
        elif s == MEET:
            self.ready = self.arms_up and gap is not None and gap < 1.6
        elif s == ALIGN:
            if gap and ming:
                self.v = max(-0.15, min(0.15, 1.0 * (gap - STANDOFF)))
            self.ready = self.held(facing and abs(gap - STANDOFF) < 0.015, t, 0.5)
        elif s == INSERT:
            if ming:
                self.v = 0.05 if gap else 0.0
            if gap and gap < self.best - 0.001:
                self.best, self.good = gap, None
            still = self.held(
                gap, t, 0.3
            )  # no longer closing. The mouth is at 735 mm, the end at 712; range errors reach 10 mm. The squeeze and the tug prove it
            self.ready = still and self.best < JOINED + 0.012
            if still and not self.ready and self.best < STANDOFF - 0.03 and t - self.good > 2:
                self.back_off(t, "stuck at the mouth")
        elif s == SQUEEZE:
            if ming:
                self.v = 0.05  # keep pushing against the end of the socket; two balancers in one joint start to sway after some seconds, so be quick
            self.ready = self.held(
                abs(pad - PAD_LOCK) < 0.001, t, 0.3
            )  # both: a pin caught on the lip pushes Zing's pads out of place too
        elif s == TUG:
            if ming:
                self.v = -0.05
            if gap and gap > JOINED + 0.012 and not self.ready:
                self.back_off(t, "lock slipped")
            if gap and self.state == TUG:
                self.tug.append(gap)
            n = 20  # 0.4 s at 50 Hz; averages, because single readings are noisy. A closed lock moves 1 mm between push and pull
            if self.state == TUG and not self.ready and t - self.t0 > 1.5 and len(self.tug) >= 2 * n:
                if (
                    abs(sum(self.tug[-n:]) - sum(self.tug[:n])) / n < 0.003
                    and max(abs(pad - PAD_LOCK), abs(p.pad - PAD_LOCK)) < 0.0015
                ):
                    self.ready = True  # still, and both halves closed
                else:
                    self.back_off(t, "joint still moving")
        elif s == RELEASE:
            if pad > PAD_DOCK - 0.001 if ming else t - self.t0 > REBALANCE + 0.5:
                self.v = -0.10  # both pull back, so the tongues don't stick while the pair sways
            self.ready = gap is not None and gap > STANDOFF
        elif s == BACKOFF:
            if pad > PAD_DOCK - 0.001 if ming else t - self.t0 > 0.5:
                self.v = -0.10
            if not link:
                (self.go(SOLO, t) if t - self.t0 > 3 else None)
            elif self.tries >= TRIES and gap and gap > STANDOFF:
                self.go(SOLO, t, "gave up")
            else:
                self.ready = gap is not None and gap > STANDOFF

    def message(self, tags={}, pic=0, age=0.0, pose=(0, 0, 0), pitch=0.0, motion=(0, 0), drive=(0, 0, 0)):
        self.seq += 1
        pid = self.peer.id if self.state != SOLO and self.peer else 0
        return Msg(
            self.id,
            self.kind,
            self.state,
            self.ready,
            pid,
            self.seq,
            self.battery,
            pic % 256,
            sum(1 << k for k in tags),
            age,
            *tags.get(0, (0, 0)),
            *tags.get(1, (0, 0)),
            *motion,
            *pose,
            pitch,
            *drive,
            self.loaded,
            *self.mine,
        )


NEXT = {
    PAIR: MEET,
    MEET: ALIGN,
    ALIGN: INSERT,
    INSERT: SQUEEZE,
    SQUEEZE: TUG,
    TUG: MINGLE,
    RELEASE: SOLO,
    BACKOFF: ALIGN,
}

if __name__ == "__main__":
    import random

    key = b"k" * 16
    rng = random.Random(0)
    m = Msg(7, SOCKET, ALIGN, True, 9, 42, 80, 3, 2, 0.02, rx=0.6, ry=0.1, x=1, y=2, yaw=3, pitch=-0.1)
    b = m.pack(key)
    q = Msg.unpack(b, key)
    assert (q.id, q.state, q.seq, round(q.rx, 6)) == (7, ALIGN, 42, 0.6)
    print(f"message {len(b)} bytes (ESP-NOW limit 250)")
    assert (
        Msg.unpack(b, b"x" * 16) is None
        and Msg.unpack(b[:-1], key) is None
        and all(Msg.unpack(b[:i] + bytes([b[i] ^ 1]) + b[i + 1 :], key) is None for i in range(len(b)))
    )
    x, y, a = 0.9, 0.05, 3.0
    c, s = math.cos(a), math.sin(a)
    tz, tm = tag_at(-0.17), tag_at(-0.15)  # geometry against a known pose
    dx, dy = tz[0] - x, tz[1] - y
    got = partner_pose(
        (x + c * tm[0] - s * tm[1], y + s * tm[0] + c * tm[1]), tz, (c * dx + s * dy, -s * dx + c * dy), tm
    )
    assert max(abs(g - w) for g, w in zip(got, (x, y, a))) < 1e-9, got

    def run(loss, until, cut=None, reboot=None, jam=False, box=False):
        """Point robots on a line over a lossy link. cut: state at which the link dies. reboot: Ming restarts once joined."""
        z, g = Peer(1, TONGUE), Peer(2, SOCKET)
        z.want = True
        g.box = box
        gap, t, pads, dead, seen = 1.2, 0.0, [PAD_OPEN] * 2, False, []
        while t < 120:
            t += 0.02
            dead = dead or (cut is not None and z.state == cut)
            if reboot and z.state == g.state == MINGLE:
                reboot = False
                g = Peer(2, SOCKET)
                seen.append("reboot")
            for i, (r_, o) in enumerate(((z, g), (g, z))):
                h = gap
                pose = (h, 0.0, math.pi) if h < 1.8 else None
                b = r_.message().pack(key)
                if not dead and rng.random() > loss:
                    o.receive(Msg.unpack(b, key), t)
                r_.update(t, pose, pads[i])
                goal = 0.0635 if jam and r_.pad == PAD_LOCK and i else r_.pad
                pads[i] += max(-0.001, min(0.001, goal - pads[i]))
                if i == 0:
                    seen += [z.state] if not seen or seen[-1] != z.state else []
            locked = pads[1] < 0.063 and gap < 0.713
            v = g.v
            assert locked or not (z.rigid and g.rigid)
            gap = gap if locked and v < 0 else max(0.712, gap - v * 0.02)
            if z.state == g.state == until and (reboot is None or not reboot) and t > 1:
                return z, g, gap, t, pads, seen
        return z, g, gap, t, pads, seen

    for loss in (0, 0.1, 0.5):
        z, g, gap, t, *_ = run(loss, MINGLE)
        print(f"{loss:.0%} of messages lost: joined after {t:.0f} s")
        assert z.state == g.state == MINGLE
    for cut in (MEET, ALIGN, INSERT, SQUEEZE):  # link dies: both end SOLO, and apart unless they never touched
        z, g, gap, t, pads, _ = run(0, SOLO, cut)
        print(f"link lost in {NAMES[cut]}: both SOLO after {t:.0f} s, gap {gap * 1000:.0f} mm")
        assert z.state == g.state == SOLO and gap > 0.737
    for cut in (TUG, MINGLE):
        z, g, gap, *_ = run(0, -1, cut)
        assert z.state == g.state == MINGLE and gap < 0.713 and z.v == g.v == 0
        print(f"link lost in {NAMES[cut]}: stay locked, stand still")
    z, g, gap, t, pads, _ = run(0, MINGLE, reboot=True)
    assert g.state == MINGLE and pads[1] < 0.061
    print("Ming reboots while joined: rejoins without opening the lock")
    z, g, _, t, *_ = run(0, MINGLE)
    z = Peer(1, TONGUE)
    for _ in range(100):
        t += 0.02
        g.receive(z.message(), t)
        z.receive(g.message(), t)
        z.update(t, None, PAD_LOCK)
        g.update(t, None, PAD_LOCK)
    assert z.state == g.state == MINGLE and z.pad == PAD_LOCK
    print("Zing reboots while joined: the lock stays closed too")
    for kind in (TONGUE, SOCKET):  # the first message comes late, and another robot nearby is looking for a partner
        for late in (0, 0.04, 0.2, 3):
            z, g, _, t, *_ = run(0, MINGLE)
            old = g if kind == TONGUE else z
            new = Peer(3 - old.id, kind)
            other = Peer(9, old.kind)
            other.want = True
            pad, t0 = PAD_LOCK, t
            while t < t0 + late + 1:
                t += 0.02
                new.receive(other.message(), t)
                other.update(t)
                if t > t0 + late:
                    new.receive(old.message(), t)
                old.receive(new.message(), t)
                new.update(t, None, pad)
                old.update(t, None, PAD_LOCK)
                pad += max(-0.001, min(0.001, new.pad - pad))
                assert pad < PAD_LOCK + 0.0005, (NAMES[kind], late, pad)
            assert new.state == old.state == MINGLE
    print("either one reboots while joined and hears its partner up to 3 s late: the lock stays closed")
    z, g, gap, *_ = run(0, SOLO, jam=True)
    assert z.fail and gap > 0.737
    print("pin stuck on the lip: gives up after 9 tries, apart:", z.fail)
    for s in (
        ALIGN,
        INSERT,
        SQUEEZE,
        TUG,
    ):  # Ming saw "ready" and moved on, then Zing's reading flickered: Zing has to follow
        z, g = Peer(1, TONGUE), Peer(2, SOCKET)
        z.state, g.state = s, NEXT[s]
        z.receive(g.message(), 0.0)
        z.update(0.0)
        assert z.state == NEXT[s], NAMES[s]
    print("partner one step ahead: follows")
    z, g, _, t, *_ = run(0, MINGLE)
    z.want = False
    g.loaded = True  # told to part with the carriage still strapped on

    def talk(n):
        global t
        for _ in range(n):
            t += 0.02
            g.receive(z.message(), t)
            z.receive(g.message(), t)
            z.update(t, None, PAD_LOCK)
            g.update(t, None, PAD_LOCK)

    talk(100)
    assert z.state == g.state == MINGLE
    g.loaded = False
    talk(5)
    assert z.state == g.state == RELEASE
    print("told to part with a carriage on: refuses until it is taken off")
    z, g, *_ = run(0, SOLO, box=True)
    assert z.state == SOLO and "box" in g.fail
    print("Ming still holds a box: refuses:", g.fail)
