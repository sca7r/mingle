"""The warehouse of the demo and the navigation tests: hall, shelves, ramps, belt, workstations, light, and a small route planner (Map).

zing/nav/sim_node.py lets the walking people use the planner; the robots plan with Nav2.
"""

import heapq, math
import dock  # noqa: F401  sets the paths
import cv2, mujoco, numpy as np
import pick

B, CY = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
X0, X1, Y0, Y1 = -0.8, 14.0, -0.8, 9.2
PICKS = ((1.9, 1.2), (1.9, 3.6))
DROPS = ((11.9, 1.2), (11.9, 3.9))
DISPATCH = (1.5, 7.5)
RAMPS = ((5.0, 0.15, 1.65), (3.4, 6.5, 8.5))
SLOPE, RUN, TOP = math.radians(4.7), 1.15, 0.8  # start x, y from, y to; 1:12, the limit for wheelchair ramps
# the hall of the browser demo (../demo): boxes come in on a belt through the west wall, six workstations stand in one closed row along the east wall, clear of the lanes
BELT = (1.0, 7.4, math.pi)
STATIONS = {n: (12.6, 0.7 + 1.35 * k, 0.0) for k, n in enumerate("ABCDEF")}
NET_TABLE = (7.0, 8.65)
OUT = (0.1, 2.0, math.pi)  # dispatch conveyor
SHELVES = {
    "S1": (8.8, 2.2, math.pi),
    "S2": (8.8, 4.7, math.pi),
    "S3": (3.4, 4.7, 0.0),
    "S4": (4.6, 5.3, -math.pi / 2),
    "S5": (7.4, 5.3, -math.pi / 2),
    "S6": (10.6, 8.4, math.pi / 2),
}  # where ordered boxes wait: at the ends and the north side of the racks and by the north wall; the angle a robot has when it faces the shelf
DEMO_RAMP = (4.4, 0.1, 1.5)
SURPRISE = (7.3, 3.75)  # a carton nobody told the robots about


def furnish(s, hall=None):  # hall="demo": see BELT
    """Racks, cargo, ramps. Returns what the robots' map knows: rectangles (x0, x1, y0, y1). hall: a number makes a random hall nobody has tuned anything for; None is the hall of the film."""
    global X0, X1, Y0, Y1
    rng = np.random.default_rng(4 if hall in (None, "demo") else 1000 + hall)
    along_y, fill, wall, band = False, 0.8, (0.93, 0.94, 0.95, 1), (0.36, 0.52, 0.68, 1)
    w = s.worldbody
    known = []
    T = mujoco.mjtTexture

    def tex(name, a, rep=None):
        t = s.add_texture(name=name, type=T.mjTEXTURE_2D, width=a.shape[1], height=a.shape[0], nchannel=3)
        t.data = a.astype(np.uint8).tobytes()
        k = s.add_material(name=name)
        k.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name
        if rep:
            k.texrepeat = rep
            k.texuniform = True
        return name

    n = sum(np.kron(rng.normal(0, 1, (256 // k, 256 // k)), np.ones((k, k))) for k in (2, 8, 32))
    c = np.clip(np.stack([212 + n, 214 + n, 216 + n], -1), 0, 255)
    c[:2], c[:, :2] = 190, 190
    tex("concrete", c, [0.5, 0.5])  # pale sealed floor, 2 m joints

    def sign(name, text, back, x, y, w_, h_):  # painted on the floor, read from the south
        a = np.full((128, int(128 * w_ / h_), 3), back, np.uint8).copy()
        q = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, 2.4, 6)[0]
        cv2.putText(
            a,
            text,
            ((a.shape[1] - q[0]) // 2, (128 + q[1]) // 2),
            cv2.FONT_HERSHEY_DUPLEX,
            2.4,
            (255, 255, 255),
            6,
            cv2.LINE_AA,
        )
        box([x, y, 0.0006], [w_ / 2, h_ / 2, 0.0006], tex(name, a), solid=0)

    cartons = []
    for k in range(5):  # brown cartons with tape and a label
        base = np.array([[196, 152, 100], [181, 137, 88], [205, 165, 115], [170, 128, 84], [188, 146, 98]][k])
        a = np.full((64, 64, 3), base) + rng.normal(0, 3, (64, 64, 1))
        a[29:35] = base * 0.8 + 40
        x, y = rng.integers(4, 34, 2)
        a[y : y + 14, x : x + 22] = 235
        a[y + 3 : y + 5, x + 3 : x + 18] = 40
        a[y + 8 : y + 10, x + 3 : x + 14] = 40
        cartons.append(tex(f"carton{k}", np.clip(a, 0, 255)))
    st = np.zeros((64, 64, 3))
    i, j = np.mgrid[:64, :64]
    st[:] = [30, 30, 30]
    st[((i + j) // 16) % 2 == 0] = [240, 200, 30]
    tex("hazard", st, [4, 4])

    def box(p, h, mat=None, c=(0.5, 0.5, 0.55, 1), quat=None, solid=1, **k):
        if along_y:
            p, h = [p[1], p[0], p[2]], [h[1], h[0], h[2]]
        g = w.add_geom(type=B, pos=p, size=h, contype=solid, conaffinity=solid, **k)
        if mat:
            g.material = mat
        else:
            g.rgba = c
        if quat is not None:
            g.quat = quat

    def rack(x0, x1, y, dep, levels=(0.12, 0.72, 1.32)):
        known.append((y - dep / 2, y + dep / 2, x0, x1) if along_y else (x0, x1, y - dep / 2, y + dep / 2))
        for x in np.linspace(x0, x1, max(2, round((x1 - x0) / 1.5) + 1)):
            [box([x, y + g * (dep / 2 - 0.025), 0.95], [0.03, 0.025, 0.95], c=(0.12, 0.27, 0.55, 1)) for g in (1, -1)]
        for z in levels:
            box([(x0 + x1) / 2, y, z - 0.02], [(x1 - x0) / 2, dep / 2 - 0.05, 0.012], c=(0.62, 0.64, 0.66, 1))
            [
                box(
                    [(x0 + x1) / 2, y + g * (dep / 2 - 0.02), z - 0.03],
                    [(x1 - x0) / 2, 0.018, 0.04],
                    c=(0.93, 0.42, 0.08, 1),
                )
                for g in (1, -1)
            ]
            x = x0 + 0.25
            while x < x1 - 0.2:
                h = rng.uniform([0.12, 0.12, 0.10], [0.2, dep / 2 - 0.08, 0.22])
                (rng.random() < fill) and box([x, y + rng.uniform(-0.03, 0.03), z + h[2]], h, rng.choice(cartons))
                x += rng.uniform(0.5, 0.62)

    def pallet(x, y, rows, wrap=False):
        known.append((x - 0.4, x + 0.4, y - 0.3, y + 0.3))
        [box([x, y + k * 0.24, 0.05], [0.4, 0.05, 0.05], c=(0.62, 0.47, 0.30, 1)) for k in (-1, 0, 1)]
        box([x, y, 0.11], [0.4, 0.3, 0.012], c=(0.68, 0.52, 0.34, 1))
        for z in range(rows):
            [
                box([x + i * 0.2, y + j * 0.15, 0.125 + 0.13 + z * 0.26], [0.19, 0.14, 0.128], rng.choice(cartons))
                for i in (-1, 1)
                for j in (-1, 1)
            ]

    def cone(x, y):
        known.append((x - 0.12, x + 0.12, y - 0.12, y + 0.12))
        box([x, y, 0.01], [0.12, 0.12, 0.01], c=(0.9, 0.35, 0.05, 1))
        [
            w.add_geom(
                type=CY,
                pos=[x, y, 0.05 + k * 0.06],
                size=[0.085 - 0.013 * k, 0.031, 0],
                rgba=(0.95, 0.95, 0.95, 1) if k in (2, 4) else (0.95, 0.35, 0.05, 1),
            )
            for k in range(6)
        ]

    def drum(x, y, c):
        known.append((x - 0.2, x + 0.2, y - 0.2, y + 0.2))
        w.add_geom(type=CY, pos=[x, y, 0.3], size=[0.2, 0.3, 0], rgba=c)
        w.add_geom(type=CY, pos=[x, y, 0.3], size=[0.205, 0.012, 0], rgba=c)

    def ramp(x, y0, y1):
        h = RUN * math.sin(SLOPE)
        cx = RUN * math.cos(SLOPE)
        yc, hw = (y0 + y1) / 2, (y1 - y0) / 2
        steel = (0.42, 0.46, 0.50, 1)
        t = 0.02
        for x_, g in ((x + cx / 2, -1), (x + cx * 1.5 + TOP, 1)):
            box(
                [x_, yc, h / 2 - t * math.cos(SLOPE)],
                [RUN / 2, hw, t],
                c=steel,
                name=f"ramp{x}{g}",
                quat=[math.cos(g * SLOPE / 2), 0, math.sin(g * SLOPE / 2), 0],
                friction=[1, 0.005, 0.0001],
            )
        box([x + cx + TOP / 2, yc, h / 2], [TOP / 2, hw, h / 2], c=steel, name=f"ramp{x}", friction=[1, 0.005, 0.0001])
        for y in (y0, y1):
            box([x + cx + TOP / 2, y, h + 0.001], [TOP / 2 + cx * 0.98, 0.025, 0.002], "hazard", solid=0)
            known.append((x, x + 2 * cx + TOP, y - 0.03, y + 0.03))

    if hall is None:
        [ramp(*q) for q in RAMPS]
        rack(4.0, 8.5, 2.4, 0.8)
        rack(4.0, 8.5, 5.4, 0.8)
        rack(2.6, 9.6, -0.5, 0.5)
        pallet(4.7, 3.25, 2)
        pallet(6.2, 4.6, 1)
        drum(9.0, 3.1, (0.1, 0.35, 0.7, 1))
        drum(9.0, 3.55, (0.1, 0.35, 0.7, 1))
        cone(9.6, 5.0)
        cone(9.6, 6.0)
        pallet(8.4, 6.35, 2)
        pallet(7.2, 8.6, 2)
        pallet(2.9, 5.6, 2)
        cone(3.0, 6.3)
        pallet(12.9, 8.6, 2)
        pallet(13.2, 5.7, 1)
        drum(0.0, 5.4, (0.75, 0.15, 0.12, 1))
        drum(-0.45, 5.4, (0.75, 0.15, 0.12, 1))
        box([*SURPRISE, 0.16], [0.17, 0.15, 0.16], cartons[2])  # not in known
    elif hall == "demo":
        ramp(*DEMO_RAMP)
        rack(3.6, 8.6, 2.2, 0.8)
        rack(3.6, 8.6, 4.7, 0.8)
        rack(2.4, 9.6, -0.5, 0.5)
        pallet(4.6, 8.8, 2)
        pallet(9.7, 8.8, 2)
        pallet(-0.35, 3.5, 2)
        pallet(-0.35, 4.3, 1)
        pallet(13.4, 8.7, 2)
        drum(12.6, 8.8, (0.1, 0.35, 0.7, 1))
        pallet(13.4, -0.45, 2)
        drum(12.6, -0.45, (0.1, 0.35, 0.7, 1))
        drum(-0.5, 5.1, (0.75, 0.15, 0.12, 1))
        cone(2.3, 8.7)
        cone(11.2, 8.6)
        for (x, y, _), name in ((BELT, "belt"), (OUT, "out")):  # conveyors through the wall: goods in, dispatch
            pick.stand(w, x, y, math.pi, name)
            known.append((X0, x + 0.09, y - 0.24, y + 0.24))
            a, b = (X0 + x - 0.115) / 2, (x - 0.115 - X0) / 2
            box([a, y, pick.TOP - 0.025], [b, 0.19, 0.025], c=(0.16, 0.17, 0.19, 1), name=f"{name}_bed")
            for g in (1, -1):
                box([a, y + g * 0.205, pick.TOP - 0.02], [b, 0.015, 0.04], c=(0.93, 0.42, 0.08, 1))
                [
                    box(
                        [q, y + g * 0.19, (pick.TOP - 0.05) / 2],
                        [0.02, 0.02, (pick.TOP - 0.05) / 2],
                        c=(0.36, 0.38, 0.42, 1),
                    )
                    for q in (-0.6, x - 0.9)
                    if q == -0.6 or x > 0.5
                ]
            box([X0 + 0.004, y, 0.62], [0.006, 0.42, 0.62], c=(0.22, 0.24, 0.27, 1), solid=0, name=f"hatch_{name}")
        for name, (x, y, yaw) in SHELVES.items():
            pick.stand(w, x, y, yaw, f"shelf{name}")
            c, s_ = abs(math.cos(yaw)), abs(math.sin(yaw))
            hx, hy = 0.12 * c + 0.24 * s_, 0.12 * s_ + 0.24 * c
            known.append((x - hx, x + hx, y - hy, y + hy))
            sign(f"SHELF{name}", name, (90, 96, 104), x - 0.62 * math.cos(yaw), y - 0.62 * math.sin(yaw), 0.42, 0.21)
        for name, (x, y, _) in STATIONS.items():
            pick.stand(w, x, y, 0, f"station{name}")
            known.append((x - 0.09, X1, y - 0.675, y + 0.675))
            box([13.35, y, 0.74], [0.35, 0.675, 0.02], c=(0.80, 0.68, 0.50, 1))
            [
                box([13.35 + i * 0.31, y + j * 0.56, 0.36], [0.02, 0.02, 0.36], c=(0.36, 0.38, 0.42, 1))
                for i in (1, -1)
                for j in (1, -1)
            ]
            box([13.72, y, 1.1], [0.02, 0.675, 0.34], c=(0.55, 0.60, 0.66, 1))
            sign(f"STATION{name}", name, (90, 96, 104), x - 1.05, y - 0.62, 0.5, 0.25)
        x, y = NET_TABLE
        known.append((x - 0.4, x + 0.4, y - 0.3, y + 0.3))
        box([x, y, 0.90], [0.36, 0.26, 0.015], c=(0.80, 0.68, 0.50, 1))
        [
            box([x + i * 0.33, y + j * 0.23, 0.44], [0.018, 0.018, 0.44], c=(0.36, 0.38, 0.42, 1))
            for i in (1, -1)
            for j in (1, -1)
        ]
    elif (
        hall >= 100
    ):  # another kind of building, to test what the racks never do: rooms with doors along a bare corridor, a slanted corner, columns, machines at any angle; no racks, no cartons
        X1, Y1 = X0 + rng.uniform(10, 16), Y0 + rng.uniform(9, 13)
        wall, band = (*rng.uniform(0.6, 0.95, 3), 1), (*rng.uniform(0.1, 0.8, 3), 1)
        cw = rng.uniform(1.6, 2.2)
        c0 = rng.uniform(Y0 + 3.2, Y1 - 3.2 - cw)
        c1 = c0 + cw

        def inner(a, b, c, e):
            known.append((a, b, c, e))
            box([(a + b) / 2, (c + e) / 2, 1.2], [(b - a) / 2, (e - c) / 2, 1.2], c=wall)

        def turned(x, y, hx, hy, hz, t, c):
            r = math.hypot(hx, hy)
            known.append((x - r, x + r, y - r, y + r))
            box([x, y, hz], [hx, hy, hz], c=c, quat=[math.cos(t / 2), 0, 0, math.sin(t / 2)])

        for y, a, b in ((c0, Y0, c0), (c1, c1, Y1)):  # rooms south and north of the corridor, each with a door to it
            x = X0
            cuts = [X0, *np.sort(X0 + (X1 - X0) * (np.arange(1, 3) / 3 + rng.uniform(-0.06, 0.06, 2))), X1]
            [inner(q - 0.05, q + 0.05, a, b) for q in cuts[1:3]]
            for p, q in zip(cuts, cuts[1:]):
                g = rng.uniform(1.1, 1.5)
                d = rng.uniform(p + 0.5, q - 0.5 - g)
                inner(p, d, y - 0.05, y + 0.05)
                inner(d + g, q, y - 0.05, y + 0.05)
        turned(X1, Y1, 1.0, 1.0, 1.2, math.pi / 4, wall)
        for _ in range(int((X1 - X0) * (Y1 - Y0) / 12)):
            h = rng.uniform([0.2, 0.15, 0.15], [0.55, 0.4, 0.9])
            r = math.hypot(*h[:2])
            k = rng.random() < 0.3
            h[0] = rng.uniform(0.1, 0.22) if k else h[0]
            r = h[0] if k else r
            for _ in range(200):
                x, y = rng.uniform([X0 + r + 0.1, Y0 + r + 0.1], [X1 - r - 0.1, Y1 - r - 0.1])
                if all(max(a - x - r, x - r - b, c - y - r, y - r - e) > 0.85 for a, b, c, e in known):
                    (
                        known.append((x - r, x + r, y - r, y + r)),
                        w.add_geom(type=CY, pos=[x, y, 1.2], size=[r, 1.2, 0], rgba=(*rng.uniform(0.3, 0.9, 3), 1)),
                    ) if k else turned(x, y, *h, rng.uniform(0, math.pi), (*rng.uniform(0.2, 0.9, 3), 1))
                    break
    else:
        X1, Y1 = X0 + rng.uniform(9, 18), Y0 + rng.uniform(7, 13)
        along_y = rng.random() < 0.5
        fill = rng.uniform(0.4, 1)
        wall, band = (*rng.uniform(0.6, 0.95, 3), 1), (*rng.uniform(0.1, 0.8, 3), 1)
        (u0, u1), (v0, v1) = ((Y0, Y1), (X0, X1)) if along_y else ((X0, X1), (Y0, Y1))
        v = v0 + (
            0.3 if rng.random() < 0.5 else rng.uniform(1.8, 3.0)
        )  # first row: against the wall or an aisle away from it
        while v < v1 - 1.8:
            dep = rng.uniform(0.6, 1.0) if v > v0 + 0.5 else 0.5
            a, b = u0 + rng.uniform(1.3, 2.4), u1 - rng.uniform(1.3, 2.4)
            cut = rng.uniform(a + 1.5, b - 3) if b - a > 5 and rng.random() < 0.6 else None
            z = np.cumsum([0.12, *rng.uniform(0.45, 0.75, 2)])
            for p, q in ((a, b),) if cut is None else ((a, cut), (cut + rng.uniform(1.4, 2.0), b)):
                if q - p > 1 and rng.random() < 0.85:
                    rack(p, q, v, dep, z)
            v += dep + rng.uniform(1.4, 2.6)
        along_y = False

        def spot(hx, hy, gap=0.85):  # a place for something of this size with room for a robot all round
            for _ in range(200):
                x, y = rng.uniform([X0 + hx + gap, Y0 + hy + gap], [X1 - hx - gap, Y1 - hy - gap])
                if all(max(a - x - hx, x - hx - b, c - y - hy, y - hy - e) > gap for a, b, c, e in known):
                    return x, y

        if rng.random() < 0.6 and (p := spot(1.6, 0.75)):
            ramp(p[0] - 1.55, p[1] - 0.75, p[1] + 0.75)
            known.append((p[0] - 1.55, p[0] + 1.55, p[1] - 0.75, p[1] + 0.75))
        for _ in range(int((X1 - X0) * (Y1 - Y0) / 10)):
            k = rng.integers(4)
            if p := spot(0.4, 0.3):
                if k == 0:
                    pallet(*p, rng.integers(1, 4))
                elif k == 1:
                    drum(*p, (*rng.uniform(0.1, 0.8, 3), 1))
                elif k == 2:
                    cone(*p)
                else:
                    h = rng.uniform(0.12, 0.22, 3)
                    t = rng.uniform(0, 1.5)
                    box([*p, h[2]], h, rng.choice(cartons), quat=[math.cos(t), 0, 0, math.sin(t)])
                    known.append((p[0] - 0.3, p[0] + 0.3, p[1] - 0.3, p[1] + 0.3))  # a carton left lying about
    for name, p, h in (
        ("south", [(X0 + X1) / 2, Y0 - 0.05, 1.2], [(X1 - X0) / 2 + 0.1, 0.05, 1.2]),
        ("north", [(X0 + X1) / 2, Y1 + 0.05, 1.2], [(X1 - X0) / 2 + 0.1, 0.05, 1.2]),
        ("west", [X0 - 0.05, (Y0 + Y1) / 2, 1.2], [0.05, (Y1 - Y0) / 2, 1.2]),
        ("east", [X1 + 0.05, (Y0 + Y1) / 2, 1.2], [0.05, (Y1 - Y0) / 2, 1.2]),
    ):
        box(p, h, c=wall, name=f"wall_{name}")
        box([p[0], p[1], 0.3], [h[0] + 0.004, h[1] + 0.004, 0.3], c=band, solid=0, name=f"band_{name}")
    for x in (
        (1.5, 7.0, 11.0)
        if hall is None
        else (2.9, 11.0)
        if hall == "demo"
        else np.arange(X0 + rng.uniform(1.2, 4), X1 - 1, rng.uniform(3, 7))
    ):
        box([x, Y1 - 0.004, 0.95], [0.9, 0.012, 0.95], c=(0.80, 0.83, 0.86, 1), solid=0)
        [
            box([x, Y1 - 0.018, z], [0.9, 0.004, 0.008], c=(0.62, 0.66, 0.70, 1), solid=0)
            for z in np.arange(0.2, 1.9, 0.2)
        ]  # roller doors
    known.extend([(X0 - 1, X0, Y0, Y1), (X1, X1 + 1, Y0, Y1), (X0, X1, Y0 - 1, Y0), (X0, X1, Y1, Y1 + 1)])
    if hall not in (None, "demo"):
        return known
    line = lambda x0, x1, y0, y1, c=(0.97, 0.77, 0.10, 1): box(
        [(x0 + x1) / 2, (y0 + y1) / 2, 0.0003], [abs(x1 - x0) / 2, abs(y1 - y0) / 2, 0.0003], c=c, solid=0
    )
    if hall == "demo":
        for x0, x1, y0, y1, c in (
            (0.3, 2.8, 0.25, 2.6, (0.20, 0.66, 0.36, 1)),
            (5.8, 8.2, 6.2, 7.6, (0.55, 0.36, 0.80, 1)),
        ):
            [line(x0, x1, y - 0.03, y + 0.03, c) for y in (y0, y1)]
            [line(x - 0.03, x + 0.03, y0, y1, c) for x in (x0, x1)]
        [line(3.4, 10.4, y - 0.025, y + 0.025) for y in (3.45, 5.45)]
        sign("DISPATCH", "DISPATCH", (52, 150, 84), 1.9, 1.4, 1.3, 0.3)
        sign("MINGLE", "MINGLE", (128, 84, 190), 7.0, 5.95, 1.1, 0.3)
        sign("GOODSIN", "GOODS IN", (90, 96, 104), 2.1, 6.55, 1.3, 0.3)
        return known
    for (x, y), c in ((DISPATCH, (0.20, 0.66, 0.36, 1)), ((11.0, 7.0), (0.22, 0.50, 0.85, 1))):
        [line(x - 1.0, x + 1.0, y + g * 0.75 - 0.03, y + g * 0.75 + 0.03, c) for g in (1, -1)]
        [line(x + g * 1.0 - 0.03, x + g * 1.0 + 0.03, y - 0.75, y + 0.75, c) for g in (1, -1)]
    [line(2.4, 9.8, y - 0.025, y + 0.025) for y in (2.93, 4.87, 5.93)]
    sign("DISPATCH", "DISPATCH", (52, 150, 84), 1.5, 6.5, 1.3, 0.3)
    sign("MINGLE", "MINGLE", (48, 112, 196), 11.0, 6.0, 1.1, 0.3)
    for k in (0, 1):
        sign(f"PICK{k}", f"PICK {k + 1}", (90, 96, 104), PICKS[k][0], PICKS[k][1] - 0.55, 0.8, 0.25)
        sign(f"DROP{k}", f"DROP {k + 1}", (90, 96, 104), DROPS[k][0], DROPS[k][1] - 0.55, 0.8, 0.25)
    return known


def height(x, y):
    """Floor height in the demo hall: 0, or the ramp."""
    rx, y0, y1 = DEMO_RAMP
    rise = RUN * math.cos(SLOPE)
    far = min(x - rx, rx + 2 * rise + TOP - x)
    return min(far, rise) * math.tan(SLOPE) if far > 0 and y0 < y < y1 else 0.0


def spots(known, n, seed, room=0.55):
    """n free places (x, y, yaw) that belong together: a robot can drive from each to all others."""
    from scipy import ndimage

    C = 0.1
    X, Y = np.meshgrid(np.arange(X0, X1, C), np.arange(Y0, Y1, C), indexing="ij")
    D = Map(known, 0).near(np.stack([X.ravel(), Y.ravel()], 1)).reshape(X.shape)
    part, k = ndimage.label(D > 0.32)
    big = 1 + np.argmax(ndimage.sum(D > 0.32, part, range(1, k + 1)))
    ok = np.argwhere((part == big) & (D > room))
    rng = np.random.default_rng(seed)
    return [
        (float(X[i, j]), float(Y[i, j]), float(rng.uniform(-math.pi, math.pi))) for i, j in ok[rng.choice(len(ok), n)]
    ]


def light(s, bright=1.0):
    """Bright hall: pale floor, white sky, one soft sun."""
    w = s.worldbody
    [s.delete(l) for l in list(w.lights)]
    for g in w.geoms:
        if g.name == "floor":
            g.material = "concrete"
            g.size = [14, 14, 0.05]
            g.pos = [6.6, 4.2, 0]
    k = s.add_texture(
        name="sky",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        width=128,
        height=768,
    )
    k.rgb1, k.rgb2 = [0.93, 0.95, 0.97], [0.80, 0.85, 0.90]
    s.visual.headlight.ambient, s.visual.headlight.diffuse, s.visual.headlight.specular = (
        [0.42 * bright] * 3,
        [0.28 * bright] * 3,
        [0.05] * 3,
    )
    s.visual.quality.shadowsize = 4096
    s.stat.extent = 8
    s.stat.center = [6.6, 4.2, 0]
    w.add_light(
        pos=[6.6, 4.2, 9],
        dir=[0.25, 0.3, -1],
        diffuse=[0.42 * bright] * 3,
        specular=[0.1] * 3,
        castshadow=True,
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )


class Map:
    """What a robot knows of the floor: 5 cm grid, grown by the robot's radius; surprises are added as they are seen."""

    C = 0.05

    def __init__(self, known, radius):
        self.rects, self.r, self.nx, self.ny = list(known), radius, int((X1 - X0) / self.C), int((Y1 - Y0) / self.C)

    def near(self, p):  # distance from points to the nearest known thing
        p = np.atleast_2d(p)
        q = np.array(self.rects)
        dx = np.maximum(np.maximum(q[:, 0] - p[:, :1], p[:, :1] - q[:, 1]), 0)
        dy = np.maximum(np.maximum(q[:, 2] - p[:, 1:2], p[:, 1:2] - q[:, 3]), 0)
        return np.hypot(dx, dy).min(1)

    def plan(self, a, b, free=0.45):
        """A* from a to b, keeping clear of things where there is room, then shortened. Within free m of a and b only hard contact counts (stands)."""
        C = self.C
        X, Y = np.meshgrid(X0 + C * (np.arange(self.nx) + 0.5), Y0 + C * (np.arange(self.ny) + 0.5), indexing="ij")
        D = self.near(np.stack([X.ravel(), Y.ravel()], 1)).reshape(X.shape)
        ends = np.minimum(np.hypot(X - a[0], Y - a[1]), np.hypot(X - b[0], Y - b[1])) < free
        bad = D < np.where(ends, min(self.r, 0.2), self.r)
        cost = 1 + 3 * np.clip(1 - (D - self.r) / 0.35, 0, 1)
        idx = lambda p: (int((p[0] - X0) / C), int((p[1] - Y0) / C))
        s, g = idx(a), idx(b)
        best, came, todo = {s: 0.0}, {}, [(0.0, s)]
        while todo:
            f, u = heapq.heappop(todo)
            if u == g:
                break
            for i, j in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                v = u[0] + i, u[1] + j
                if 0 <= v[0] < self.nx and 0 <= v[1] < self.ny and (not bad[v] or v == g):
                    k = best[u] + math.hypot(i, j) * cost[v]
                    if k < best.get(v, 1e9):
                        best[v] = k
                        came[v] = u
                        heapq.heappush(todo, (k + math.hypot(v[0] - g[0], v[1] - g[1]), v))
        if g not in came:
            return None
        cells = [g]
        while cells[-1] != s:
            cells.append(came[cells[-1]])
        pts = np.array([[X[c], Y[c]] for c in cells[::-1]])
        pts[0], pts[-1] = a[:2], b[:2]
        for _ in range(60):
            pts[1:-1] += 0.25 * (pts[:-2] + pts[2:] - 2 * pts[1:-1])
        return pts
