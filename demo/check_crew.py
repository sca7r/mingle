"""The workers and two stand-in robots through every jobs round of the shift: does anybody block anybody for good?

    python3 demo/check_crew.py [seed ...]        about a minute each

Recording takes hours, this does not: the stand-ins follow a planned way at 0.4 m/s, stop for people, and plan again when the way stays blocked. As on the
real map, feet leave a mark where they stood, and it goes only when the robot looks at the floor there from more than 0.6 m away.
"""

import math, os, sys

os.environ.update(PEOPLE="4", MUJOCO_GL="egl")
import world, mujoco, numpy as np

W, DT = world.W, 0.02
near = lambda p, q: math.hypot(p[0] - q[0], p[1] - q[1])
stand = lambda s: (s[0] - 1.05 * math.cos(s[2]), s[1] - 1.05 * math.sin(s[2]))  # where a robot picks and places


class Robot:
    def __init__(self, base, hall):
        self.base, self.hall, self.at, self.ways = base[:2], hall, np.array(base[:2]), {}
        self.todo, self.way, self.rest, self.worst = [], None, 0.0, 0.0

    def plan(self, goal, people=()):
        things = self.hall + [(x - 0.2, x + 0.2, y - 0.2, y + 0.2) for x, y in people]
        return W.Map(things, 0.27).plan(self.at, goal)

    def follow(self, way, speed):
        self.i += speed * DT / 0.05
        self.at = way[min(int(self.i), len(way) - 1)]
        return self.i >= len(way) - 1

    def step(self, people):
        self.rest -= DT
        if self.rest > 0 or not (self.way is not None or self.todo):
            return
        if self.way is None:
            self.goal, self.work = self.todo.pop(0)
            k = tuple(np.round([*self.at, *self.goal], 2))
            self.way = self.ways[k] = self.ways.get(k) if k in self.ways else self.plan(self.goal)
            self.i, self.still, self.clear, self.mark, self.away = 0.0, 0.0, 0.0, False, None
        people, far = [p for p in people if near(p, self.at) < 4], near(self.at, self.goal)
        if far < 1.7 and any(near(p, self.goal) < 0.4 for p in people):
            self.mark, self.clear = True, 0.0
        elif far > 0.6:
            self.clear += DT
            self.mark &= self.clear < 2
        ahead = (self.way if self.away is None else self.away)[int(self.i) :][:15]
        blocked = any(np.hypot(*(ahead - p).T).min() < 0.5 and near(p, self.at) < 1.2 for p in people)
        if blocked or self.mark or self.away is not None:
            self.still += DT
            self.worst = max(self.worst, self.still)
        else:
            self.still = 0.0
        if self.away is not None:  # steps back, as brain.py does
            if not blocked and self.follow(self.away, 0.3):
                self.away, self.way, self.i, self.clear = None, self.plan(self.goal), 0.0, 0.0
        elif self.still and round(self.still / DT) % 200 == 0:  # every 4 s
            if self.mark and far < 0.9:
                self.away = self.plan(self.goal + (self.at - self.goal) / far)
                self.i = 0.0
            elif (way := self.plan(self.goal, people)) is not None:
                self.way, self.i = way, 0.0
        elif not self.still and self.follow(self.way, 0.4):
            self.way, self.rest = None, self.work


def shift(seed):
    m, known = world.build()
    crew = world.Crew(m, mujoco.MjData(m), known, seed)
    x, y = W.SURPRISE
    robots = [Robot(b, known + [(x - 0.17, x + 0.17, y - 0.15, y + 0.15)]) for b in world.BASE.values()]
    jobs = [n for n, k in enumerate(world.KIND) if k != "mingle"]
    longest, closest = 0.0, 9.0
    for n in jobs:
        kind, t = world.KIND[n], 0.0
        other = [world.ROUNDS[i] for i in jobs if world.KIND[i] != kind][world.KIND[:n].count(kind)]
        crew.round([(b, "put" if kind == "unload" else "take", to) for b, to in other], True)
        for k, (r, (_, to)) in enumerate(zip(robots, world.ROUNDS[n])):
            legs = [(W.BELT, 25), (W.STATIONS.get(to), 30)] if kind == "unload" else [(W.SHELVES.get(to), 28), (W.OUT, 33)]  # fmt: skip
            r.todo = [(np.array(stand(s)), work) for s, work in legs] + [(np.array(r.base), 0.1)]
            r.rest = 1 + 30 * k * (kind == "unload")
        while not crew.done() or any(r.todo or r.way is not None for r in robots):
            crew.homing |= not crew.busy() and not any(r.todo for r in robots)
            people = [p["at"].copy() for p in crew.P]
            crew.walk(DT, [r.at for r in robots])
            [r.step(people) for r in robots]
            closest = min([closest] + [near(p, q) for i, p in enumerate(people) for q in people[:i]])
            t += DT
            where = [(p["at"].round(1).tolist(), p["site"], p["job"]) for p in crew.P]
            assert t < 300, (
                f"seed {seed}: round {n + 1} does not end: workers {where}, robots {[r.at.round(1).tolist() for r in robots]}"
            )
        longest = max(longest, t)
    worst = max(r.worst for r in robots)
    assert worst < 20 and closest > 0.35, (seed, worst, closest)
    print(
        f"seed {seed}: {len(jobs)} rounds, the longest {longest:.0f} s; a robot stood still for {worst:.0f} s at most; workers never closer than {closest:.2f} m"
    )


if __name__ == "__main__":
    [shift(int(s)) for s in sys.argv[1:] or [6]]
