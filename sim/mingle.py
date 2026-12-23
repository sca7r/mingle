"""Mingle: Zing + Ming locked arm tip to arm tip. build() returns the joined MuJoCo model; run the file for the checks.

Needs the zing and ming repos next to this one. Lock geometry: zing/docs/zing-ming-lock.md.
"""

import os, sys

SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path += [f"{SRC}/zing/sim", f"{SRC}/zing/.venv/lib/python3.{sys.version_info[1]}/site-packages"]
import numpy as np, mujoco
from robot import OFFSET, TYRE as R_WHEEL, load

HIP_GAP = 0.712  # 2 * lock_j
SLIDE = 0.070 - 0.060  # pads open at 70 mm, locked at lock_w = 60 mm
LEG, LEG_Y, STEER_RATE, ACCEL, PARK = (
    0.37,
    0.1575,
    2.0,
    (0.5, 0.5, 1.0),
    0.6,
)  # m; rad/s of steering (ASSUMED, ST3215 no-load is about 4.7)
W_FREE = 200 * 22.2 / 18 * 2 * np.pi / 60  # DDSM115 no-load speed on 6 cells, rad/s: torque falls linearly to 0 here


def join(gap=HIP_GAP):
    """Both robots face to face in one spec, not locked."""
    spec, ming = load(f"{SRC}/zing/sim/zing.xml"), load(f"{SRC}/ming/sim/ming.xml")
    spec.modelname = "mingle"
    for s in (spec, ming):
        s.delete(s.body("box"))
    spec.worldbody.add_frame(pos=[gap, 0, 0], quat=[0, 0, 0, 1]).attach_body(ming.body("base"), "ming_", "")
    return spec


def build():
    spec = join()
    # Ming faces Zing, so Zing's left arm meets Ming's right arm
    for a, b in (("arm_L", "ming_arm_R"), ("arm_R", "ming_arm_L")):
        spec.add_exclude(bodyname1=a, bodyname2=b)
        e = spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY, name1=a, name2=b)
        e.solref = [0.004, 1]
        # weld data: the lock point in body2, the same point in body1, relative rotation, torque scale.
        # Arm frames sit at the hips; each slide moves its arm 10 mm inward, equal in both robots.
        e.data = [HIP_GAP / 2, 0, 0, HIP_GAP / 2, 0, 0, 0, 0, 0, 1, 1, 0]
    return spec.compile()


def reset(m):
    d = mujoco.MjData(m)
    CMD[:] = 0
    for p in ("", "ming_"):
        for s in "LR":
            d.joint(f"{p}slide_{s}").qpos = SLIDE
        d.actuator(f"{p}squeeze").ctrl = SLIDE
    mujoco.mj_forward(m, d)
    return d


def ramp(cmd, goal, steer, dt):
    """Leader only: next (v, vy, w) on the way from cmd to goal. Speeds change gently, and Mingle stops before its wheels swing to a very
    different direction: wheels that turn while the others still drive force the lock open. steer = Zing's two steering angles."""
    goal = np.array(goal, float)
    far = 0.0
    if np.abs(goal).max() > 0.005:
        for s, side in ((0, 1), (1, -1)):
            a = np.arctan2(goal[1] - goal[2] * HIP_GAP / 2, goal[0] - goal[2] * side * LEG_Y)
            far = max(far, abs(np.arcsin(np.sin(a - steer[s]))))
    swing = far > 0.25
    aim = (
        0 * goal
        if swing and np.abs(cmd).max() > 0.02
        else goal * 0.02 / max(np.abs(goal).max(), 0.02)
        if swing
        else goal
    )  # creep value: gives the wheels their direction
    d = aim - cmd
    return np.array(cmd) + d * min(
        1.0, (np.array(ACCEL) * dt / np.maximum(np.abs(d), 1e-9)).min()
    )  # all three together, so the direction holds


def half(d, p, v, vy, w, th=0.0, rate=0.0, straight=False, park=False, kp=0.5, limit=2.0, dt=0.01, fb=None):
    """One robot's share of joined driving, 100 Hz: v forward, vy left (m/s), w (rad/s) of Mingle's centre, from Zing's point of view.
    Each wheel points along its own path, so nothing scrubs. It needs only the shared command and its own joints.
    park: wheels in an X, so Mingle can't roll away even with the power off.
    fb: the robot's 50 Hz readings (zing/sim/feedback.py); without it, the simulator's own values.
    th, rate: legs leaned inward by th, changing at rate (docking pose -> upright)."""
    sgn = -1 if p else 1
    d.actuator(f"{p}swing").ctrl = -th  # Ming faces backwards
    for s, side in (("L", 1), ("R", -1)):
        x, y = -sgn * (HIP_GAP / 2 - LEG * np.sin(th)), sgn * side * LEG_Y
        ux, uy = sgn * (v - w * y), sgn * (vy + w * x)  # speed of the steering axis, in this robot's frame
        k = "LR".index(s)
        q, qs, qd = (
            (fb.steer[k], fb.steer_rate[k], fb.calm[k])
            if fb
            else (d.joint(f"{p}steer_{s}").qpos[0], d.joint(f"{p}steer_{s}").qvel[0], d.joint(f"{p}wheel_{s}").qvel[0])
        )
        u = np.hypot(ux, uy)
        goal = 0.0 if straight else -side * PARK if park else q
        if u > 0.002:
            goal = min(
                (np.arctan2(uy, ux) + k * np.pi for k in (-1, 0, 1)), key=lambda a: abs(a - q) + 9 * (abs(a) > 1.7)
            )  # nearest way round within the steering range
        cmd = d.actuator(f"{p}steer_{s}")
        step = np.clip(goal - cmd.ctrl[0], -STEER_RATE * dt, STEER_RATE * dt)
        cmd.ctrl = cmd.ctrl[0] + step
        along = (
            ux * np.cos(q) + uy * np.sin(q) if abs(goal - q) < 0.35 else 0.0
        )  # wait until the wheels point the right way
        want = (
            along + LEG * np.cos(th) * rate * np.cos(q) - side * OFFSET * (w * (abs(goal - q) < 0.35) + qs)
        ) / R_WHEEL + rate
        hi = min(limit, 2.0 * (1 - qd / W_FREE))
        lo = max(-limit, -2.0 * (1 + qd / W_FREE))
        d.actuator(f"{p}wheel_{s}").ctrl = np.clip(kp * (want - qd), lo, hi)


CMD = np.zeros(3)


def drive(m, d, v, vy, w, T, limit=2.0):
    """Drive for T seconds. Returns mean |wheel torque|, worst hip torque, worst steering torque."""
    tau, hip, st = [], 0.0, 0.0
    for i in range(int(T / m.opt.timestep)):
        if i % 5 == 0:
            CMD[:] = ramp(CMD, (v, vy, w), [d.joint(f"steer_{s}").qpos[0] for s in "LR"], 0.01)
            [half(d, p, *CMD, limit=limit) for p in ("", "ming_")]
        mujoco.mj_step(m, d)
        tau.append(np.abs([d.actuator(f"{p}wheel_{s}").force[0] for p in ("", "ming_") for s in "LR"]))
        hip = max(hip, *(abs(d.actuator(f"{p}swing").force[0]) for p in ("", "ming_")))
        st = max(st, *(abs(d.actuator(f"{p}steer_{s}").force[0]) for p in ("", "ming_") for s in "LR"))
    return np.mean(tau), hip, st


def state(d):
    z, g = d.body("base"), d.body("ming_base")
    return (z.xpos + g.xpos) / 2, np.linalg.norm(g.xpos - z.xpos), np.degrees(np.arccos(min(z.xmat[8], g.xmat[8])))


if __name__ == "__main__":
    m = build()
    total = m.body_subtreemass[0]
    print(f"joined mass {total:.2f} kg, nv={m.nv}, nu={m.nu}")

    yaw = lambda: np.arctan2(*(d.body("ming_base").xpos - d.body("base").xpos)[[1, 0]])
    d = reset(m)
    drive(m, d, 0, 0, 0, 3)
    c, gap, tilt = state(d)
    print(f"stand 3 s: hip height {c[2] * 1000:.0f} mm, hip gap {gap * 1000:.1f} mm, worst lean {tilt:.1f} deg")
    assert tilt < 10 and abs(gap - HIP_GAP) < 0.005
    # navigation turns Mingle around Zing's middle, and starts from parked wheels
    d = reset(m)
    for i in range(1000):
        if i % 5 == 0:
            [half(d, p, 0, 0, 0, park=True) for p in ("", "ming_")]
        mujoco.mj_step(m, d)
    CMD[:] = 0
    last, turned = yaw(), 0.0
    for _ in range(80):
        drive(m, d, 0, 0.16 * HIP_GAP / 2, 0.16, 0.1)
        turned += np.angle(np.exp(1j * (yaw() - last)))
        last = yaw()
    print(
        f"parked, then turn around Zing 0.16 rad/s 8 s: turned {np.degrees(turned):.0f} deg (ideal {np.degrees(0.16 * 8):.0f})"
    )
    assert turned > 0.16 * 5, "the wheels never left their parked direction"
    CMD[:] = 0
    for name, cmd in {
        "forward 0.5 m/s": (0.5, 0, 0),
        "forward 1.0 m/s": (1.0, 0, 0),
        "sideways 0.3 m/s": (0, 0.3, 0),
        "turn on the spot 1 rad/s": (0, 0, 1.0),
        "curve 0.5 m/s, 0.5 rad/s": (0.5, 0, 0.5),
    }.items():
        d = reset(m)
        drive(m, d, *cmd, 3.0)
        x0, y0, last, turned = state(d)[0], yaw(), yaw(), 0.0
        worst = [0, 0, 0]  # wheels swing round first
        for _ in range(40):
            t = drive(m, d, *cmd, 0.1, limit=0.96)
            turned += np.angle(np.exp(1j * (yaw() - last)))
            last = yaw()
            worst = np.maximum(worst, t)
        c, gap, tilt = state(d)
        dist = np.linalg.norm((c - x0)[:2])
        v, vy, w = cmd
        arc = np.hypot(v, vy) * 4 if not w else 2 * np.hypot(v, vy) / w * abs(np.sin(w * 2))
        print(
            f"{name:26s} 4 s: moved {dist:.2f} m (ideal {arc:.2f}), turned {np.degrees(turned):4.0f} deg (ideal {np.degrees(w * 4):.0f}), wheel {worst[0]:.2f} Nm, hip {worst[1]:.1f} Nm, steering {worst[2]:.2f} Nm, lean {tilt:.1f} deg, hip gap {gap * 1000:.1f} mm"
        )
        assert (
            abs(dist - arc) < 0.12 * max(arc, 1)
            and abs(turned - w * 4) < 0.4
            and tilt < 25
            and abs(gap - HIP_GAP) < 0.005
        )
