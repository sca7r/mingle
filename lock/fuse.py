"""Where is my partner? An extended Kalman filter over everything both robots measure. Runs on each robot.

State: the partner's hip x, y and heading in my own frame (origin at my hip, level, x forward) and how sure that is.
Predict: my wheels and gyro, and the partner's from its radio message, tell how the picture must have changed.
Update:  every tag seen by any of the four front cameras, mine or the partner's, already turned into its robot's own frame. It counts
         much more sideways than in range, because that is how cameras err. A reading that cannot be true is thrown away.
Late:    pictures and radio come late and out of order. The filter waits LAG behind and replays the rest up to now each time it is
         asked, so the answer has no delay; the low-pass it replaces was 100 ms behind.

    python3 lock/fuse.py        self-check against the low-pass: rocking robots, late noisy pictures, a wrong reading now and then
"""

import math
import numpy as np
from protocol import LENS, partner_pose, tag_at

LAG, COAST, GATE = (
    0.12,
    0.5,
    13.8,
)  # s; s without any tag before the answer is "I don't know"; 1 true reading in 1000 is further off than this
SIDE, FAR = (
    0.003,
    0.008,
)  # error of a reading per metre of distance, one sigma: 0.15 deg of camera angle, 0.7 % of range
MOVE, TURN = 0.03, 0.02  # error of the measured speeds, m/s and rad/s, one sigma over 20 ms


def turned(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def move(x, u, dt):
    """x after dt with u = (my speed at the hip, my yaw rate, the partner's, the partner's)."""
    v, w, pv, pw = u[:4]
    p = turned(-w * dt) @ (x[:2] - [v * dt, 0])
    a = x[2] + (pw - w) * dt
    return np.array([p[0] + pv * dt * math.cos(a), p[1] + pv * dt * math.sin(a), a])


class Partner:
    def __init__(self):
        self.s, self.log, self.wait = (
            None,
            [],
            [],
        )  # s: (x, P, time, time of the last good reading, readings refused in a row)

    def motion(self, t, u):
        """u = (my speed at the hip, my yaw rate, partner's speed, partner's yaw rate, my pitch, partner's pitch), measured at t. 50 Hz."""
        self.log.append((t, u))

    def see(self, t, mine, k, z):
        """A tag in a picture taken at t. mine: I saw the partner's tag k (0 left leg, 1 right) at z in my frame; else the partner saw my tag k at z in its frame."""
        self.wait.append((t, mine, k, z))

    def pitch(self, t, i):
        return next((u[i] for s, u in reversed(self.log) if s <= t), self.log[0][1][i] if self.log else 0.0)

    def step(self, s, q):
        """State after one reading q."""
        x, P, T, seen, bad = s
        t, mine, k, z = q
        for (a, u), b in zip(self.log, [e[0] for e in self.log[1:]] + [math.inf]):
            dt = min(b, t) - max(a, T)
            if dt <= 0:
                continue
            F = np.eye(3)
            F[:2, :2] = turned(-u[1] * dt)
            h = x[2] + (u[3] - u[1]) * dt
            F[:2, 2] = u[2] * dt * np.array([-math.sin(h), math.cos(h)])
            x = move(x, u, dt)
            P = F @ P @ F.T + np.diag([2 * MOVE**2, (0.3 * MOVE) ** 2 + (TURN * x[0]) ** 2, 2 * TURN**2]) * dt * 0.02
        R = turned(x[2])
        z = np.array(z)
        d = z - [LENS[0], math.copysign(LENS[1], z[1])]
        far = np.linalg.norm(d)
        D = np.c_[d, [-d[1], d[0]]] / far
        N = D @ np.diag([(FAR * far) ** 2, (SIDE * far) ** 2]) @ D.T
        if mine:
            r = R @ tag_at(self.pitch(t, 5), k)
            e = z - x[:2] - r
            H = np.array([[1, 0, -r[1]], [0, 1, r[0]]])
        else:
            r = R.T @ (np.array(tag_at(self.pitch(t, 4), k)) - x[:2])
            e = z - r
            H = np.c_[-R.T, [r[1], -r[0]]]
        S = H @ P @ H.T + N
        T = max(T, t)
        if e @ np.linalg.solve(S, e) > GATE:
            return x, P, T, seen, bad + 1
        K = P @ H.T @ np.linalg.inv(S)
        return x + K @ e, (np.eye(3) - K @ H) @ P, T, t, 0

    def now(self, t):
        """(x, y, heading) of the partner at time t, or None."""
        while self.s is None and len(self.log) > 2 and self.log[1][0] < t - 1:
            self.log.pop(0)  # alone: an hour of old speeds made the first answer 5 s late
        self.wait.sort(key=lambda q: q[0])
        old = [q for q in self.wait if q[0] <= t - LAG]
        self.wait = [q for q in self.wait if q[0] > t - LAG]
        if self.s and (t - self.s[3] > COAST + LAG or self.s[4] > 10):
            self.s = None  # lost it, or ten refusals in a row: then the filter is what is wrong
        if self.s is None:  # start: one tag seen by me and one by the partner fix the pose exactly
            a, b = (next((q for q in reversed(old) if q[1] == m), None) for m in (True, False))
            if not (a and b and abs(a[0] - b[0]) < 0.05):
                self.wait = [q for q in old if q[0] > t - 2 * LAG] + self.wait
                return None
            self.s = (
                np.array(
                    partner_pose(a[3], tag_at(self.pitch(b[0], 4), b[2]), b[3], tag_at(self.pitch(a[0], 5), a[2]))
                ),
                np.diag([0.02, 0.02, 0.03]) ** 2,
                max(a[0], b[0]),
                max(a[0], b[0]),
                0,
            )
            old = []
        for q in old:
            self.s = self.step(self.s, q)
        s = self.s
        for q in self.wait:
            if q[0] <= t:
                s = self.step(s, q)
        x = s[0]
        for (a, u), b in zip(self.log, [e[0] for e in self.log[1:]] + [math.inf]):
            dt = min(b, t) - max(a, s[2])
            if dt > 0:
                x = move(x, u, dt)
        while len(self.log) > 2 and self.log[1][0] < self.s[2]:
            self.log.pop(0)
        return (x[0], x[1], x[2] % math.tau) if t - s[3] < COAST else None


if __name__ == "__main__":
    f = Partner()
    [(f.motion(n * 0.02, (0,) * 6), f.now(n * 0.02)) for n in range(500)]
    assert len(f.log) < 60
    rng = np.random.default_rng(0)
    f = Partner()
    x = np.array([1.0, 0.05, math.pi - 0.1])
    low, E, O, late = None, [], [], []
    see = lambda mine, k: (
        x[:2] + turned(x[2]) @ tag_at(0, k) if mine else turned(x[2]).T @ (np.array(tag_at(0, k)) - x[:2])
    )
    for n in range(2000):  # 100 Hz, 20 s
        t = n * 0.01
        u = np.array(
            [0.1 * math.sin(6 * t), 0.15 * math.sin(2 * t), 0.1 * math.sin(5 * t + 1), 0.1 * math.sin(3 * t), 0, 0]
        )
        if n % 2 == 0:
            f.motion(t, u + rng.normal(0, [0.01, 0.01, 0.01, 0.01, 0, 0]))
        if n % 4 == 0:  # four cameras; each result arrives 40 to 70 ms later, 1 in 50 is nonsense
            z = {q: see(*q) + rng.normal(0, [0.003, 0.001]) for q in ((True, 0), (True, 1), (False, 0), (False, 1))}
            for q, p in z.items():
                late.append((t + 0.04 + (0 if q[0] else 0.02), (t, *q, tuple(p + (rng.random() < 0.02) * 0.1))))
            p = partner_pose(z[True, 1], tag_at(0, 1), z[False, 1], tag_at(0, 1))
            late.append((t + 0.04, p))
        for due, q in [a for a in late if a[0] <= t]:
            if len(q) == 4:
                f.see(*q)
            else:
                low = np.array(q) if low is None else low + 0.4 * (np.array(q) - low)
        late = [a for a in late if a[0] > t]
        got = f.now(t)
        if n > 100:
            E.append(np.array(got) - x)
            O.append(low - x)
        x = move(x, u, 0.01)
    rms = lambda e: np.sqrt(np.mean(np.square(e), 0)) * [1000, 1000, 57.3]
    E, O = rms(E), rms(O)
    print("error now, mm in range, mm sideways, deg: filter", E.round(2), " low-pass on late pictures", O.round(2))
    assert E[0] < 3 and E[1] < 2 and E[2] < 0.3 and (E < O / 2).all()
