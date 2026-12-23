"""Does a load stay on Mingle? Bare arms against the net plate: a light perforated plate, strapped round the four arm beams with velcro by an
operator or humanoid once the robots are locked. The load is roped to the holes next to it. Also measures what each strap and rope has to hold.   python3 sim/check_load.py"""

import math, sys
from concurrent.futures import ProcessPoolExecutor
import mingle, mujoco, numpy as np

LOAD_BIT, C, B = 4, mujoco.mjtEq.mjEQ_CONNECT, mujoco.mjtGeom.mjGEOM_BOX
# all ASSUMED: net plate 700 x 310 x 1 mm aluminium, half open, 15 mm lip folded up, 0.4 kg, hip to hip; saddles on the beams 180 mm from each hip (the bracket ends at 160), beam top 28 mm above the arm axis.
# It lies 59 mm above the hips: the brackets reach 47 mm, the bodies 54 mm (58 mm when a body leans 10 deg against it).
PLATE, MASS, FLOOR, BEAM_X, BEAM_Y, BEAM_Z, LIP = (0.350, 0.155, 0.0005), 0.4, 0.0595, 0.180, 0.084, 0.028, 0.015
NET = (
    [((x, 0, 0), (0.001, PLATE[1], 0.0005)) for x in np.linspace(-PLATE[0], PLATE[0], 29)]
    + [((0, y, 0), (PLATE[0], 0.001, 0.0005)) for y in np.linspace(-PLATE[1], PLATE[1], 13)]
    + [((g * PLATE[0], 0, LIP / 2), (0.0005, PLATE[1], LIP / 2)) for g in (1, -1)]
    + [((0, g * PLATE[1], LIP / 2), (PLATE[0], 0.0005, LIP / 2)) for g in (1, -1)]
)  # for pictures: 25 mm mesh, 2 mm wires, lip
PULL, STRETCH = 15.0, 4000.0  # N each rope is tied with; N/m of cord
WORKING = 50.0  # N a 25 mm strap or a rope may carry in use; test real ones to at least 3 x this
LOADS = {
    "300x200x120 box, 5 kg": ((0.15, 0.10, 0.06), 5),
    "300x200x220 box, 5 kg": ((0.15, 0.10, 0.11), 5),
    "400x300x150 crate, 3 kg": ((0.20, 0.15, 0.075), 3),
    "100x100x300 tall, 2 kg": ((0.05, 0.05, 0.15), 2),
    "200x200x150 at one end, 5 kg": ((0.10, 0.10, 0.075), 5, 0.235),
}  # last number: m off centre
RIDES = {
    "drive, stop, curve, spin": {},
    "10 mm sills": dict(sill=0.010),
    "10 deg ramp": dict(slope=10),
    "10 deg side slope": dict(side=10),
    "someone shoves the load, 30 N": dict(shove=30),
}
WAYS = ["bare arms", "net plate, not tied", "net plate + 3 ropes"]


def ride(job, look=None, frame=None):
    way, load, name, mu = job
    size, mass, off_x = (*LOADS[load], 0)[:3]
    how = RIDES[name]
    s = mingle.join()
    hip = mingle.R_WHEEL + 0.37
    for a, b in (("arm_L", "ming_arm_R"), ("arm_R", "ming_arm_L")):
        s.add_exclude(bodyname1=a, bodyname2=b)
        e = s.add_equality(type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY, name1=a, name2=b)
        e.solref = [0.004, 1]
        e.data = [0.356, 0, 0, 0.356, 0, 0, 0, 0, 0, 1, 1, 0]
    if not way:
        for g in s.geoms:
            if g.parent.name.endswith(("arm_L", "arm_R")) and g.contype:
                g.conaffinity |= LOAD_BIT  # pads and beams
    else:
        k = s.worldbody.add_body(name="carriage", pos=[0.356, 0, hip + FLOOR])
        k.add_freejoint()
        k.add_geom(type=B, size=PLATE, mass=MASS, contype=0, conaffinity=LOAD_BIT, friction=[mu, 0.005, 0.0001])
        for i, (body, g) in enumerate(
            (("arm_L", 1), ("arm_R", -1), ("ming_arm_L", 1), ("ming_arm_R", -1))
        ):  # saddle + strap = held at one point on each beam
            e = s.add_equality(name=f"strap{i}", type=C, objtype=mujoco.mjtObj.mjOBJ_BODY, name1=body, name2="carriage")
            e.data[:3] = [BEAM_X, g * (BEAM_Y + 0.010), BEAM_Z]
            e.solref = [0.01, 1]
    box = s.worldbody.add_body(
        name="load", pos=[0.356 + off_x, 0, hip + (FLOOR + PLATE[2] if way else 0.040) + 0.001 + size[2]]
    )
    box.add_freejoint()
    box.add_geom(
        type=B, size=size, mass=mass, contype=LOAD_BIT, conaffinity=1, friction=[mu, 0.005, 0.0001], priority=2
    )
    if way == 2:  # two ropes across, one lengthways: hole, over both top edges, hole
        for n, (ax, off) in enumerate(((1, -0.5), (1, 0.5), (0, 0))):
            hole = min(size[ax] + 0.005, PLATE[ax] - (0 if ax else abs(off_x)) - 0.003)
            p = lambda e, z: np.roll([e, off * size[0] if ax else 0], 0 if ax == 0 else 1).tolist() + [z]
            for q, (b, e, z) in enumerate(
                ((k, -hole, PLATE[2]), (box, -size[ax], size[2]), (box, size[ax], size[2]), (k, hole, PLATE[2]))
            ):
                b.add_site(name=f"r{n}{q}", pos=np.add(p(e, z), [off_x * (b is k), 0, 0]).tolist())
            L = 2 * math.hypot(hole - size[ax], 2 * size[2]) + 2 * size[ax]
            r = s.add_tendon(name=f"rope{n}", stiffness=STRETCH, damping=5, springlength=[0, L - PULL / STRETCH])
            [r.wrap_site(f"r{n}{q}") for q in range(4)]
    if "sill" in how:
        [s.worldbody.add_geom(type=B, pos=[x, 0, how["sill"] / 2], size=[0.02, 3, how["sill"] / 2]) for x in (1.3, 1.9)]
    a, b = (math.radians(how.get(x, 0)) for x in ("slope", "side"))
    s.option.gravity = [-9.81 * math.sin(a), -9.81 * math.sin(b), -9.81 * math.cos(a) * math.cos(b)]
    if look:
        look(s)
    m = s.compile()
    d = mingle.reset(m)
    L, body = d.body("load"), d.body("base")
    start = None
    worst = lift = slide = rope = lean = 0.0
    eq = [m.equality(f"strap{i}").id for i in range(4)] if way else []
    K = d.body("carriage") if way else None
    while d.time < 14:
        t = d.time
        i = round(t / m.opt.timestep)
        goal = (
            (0, 0, 0)
            if t < 1
            else (0.6, 0, 0)
            if t < 5
            else (0, 0, 0)
            if t < 7
            else (0.4, 0, 0.5)
            if t < 9.5
            else (0, 0, 0.8)
            if t < 12.5
            else (0, 0, 0)
        )
        if i % 5 == 0:
            mingle.CMD[:] = mingle.ramp(mingle.CMD, goal, [d.joint(f"steer_{x}").qpos[0] for x in "LR"], 0.01)
            [mingle.half(d, p, *mingle.CMD) for p in ("", "ming_")]
        L.xfrc_applied[:3] = 0, how.get("shove", 0) if 3 < t < 3.3 else 0, 0
        if frame:
            frame(m, d)
        mujoco.mj_step(m, d)
        at = body.xmat.reshape(3, 3).T @ (L.xpos - body.xpos)
        if t > 0.8:
            start = at if start is None else start
            worst = max(worst, np.linalg.norm(at - start))
            if way:
                lean = max(
                    lean,
                    *(
                        math.degrees(
                            math.acos(min(1, d.body(p + "base").xmat.reshape(3, 3)[:, 2] @ K.xmat.reshape(3, 3)[:, 2]))
                        )
                        for p in ("", "ming_")
                    ),
                )
            if way == 2:
                rope = max(rope, STRETCH * (d.ten_length - m.tendon_lengthspring[:, 1]).max())
            for q in eq:
                f = (
                    K.xmat.reshape(3, 3).T
                    @ d.efc_force[(d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY) & (d.efc_id == q)]
                )
                lift = max(lift, f[2])
                slide = max(slide, abs(f[0]))
        if at[2] < 0:
            return "FELL OFF", lift, slide, rope, lean
    return f"{1000 * worst:.0f} mm", lift, slide, rope, lean


if __name__ == "__main__":
    jobs = [(w, l, r, mu) for l in LOADS for r in RIDES for mu in (0.8, 0.3) for w in range(3)]
    with ProcessPoolExecutor(5) as ex:
        res = dict(zip(jobs, ex.map(ride, jobs, chunksize=2)))
    print(
        "how far the load moves, worst of clean and dusty (friction 0.8, 0.3)\n"
        + " " * 34
        + "".join(f"{w:>28s}" for w in WAYS)
    )
    for l in LOADS:
        print(l)
        for r in RIDES:
            print(
                f"  {r:32s}"
                + "".join(
                    f"{max((res[w, l, r, mu][0] for mu in (0.8, 0.3)), key=lambda x: 1e9 if x[0] == 'F' else float(x[:-3])):>28s}"
                    for w in range(3)
                )
            )
    fell = [k for k in jobs if k[0] == 2 and res[k][0] == "FELL OFF"]
    lift, slide, rope, lean = (max(res[k][i] for k in jobs if k[0] == 2) for i in (1, 2, 3, 4))
    print(
        f"\neach strap must hold: {lift:.0f} N lifting, {slide:.0f} N along the arm; each rope: {rope:.0f} N (allowed {WORKING:.0f} N); a body leans {lean:.0f} deg against the net (it touches at 14)"
    )
    sys.exit(int(bool(fell) or lean > 12 or max(lift, slide, rope) > WORKING))
