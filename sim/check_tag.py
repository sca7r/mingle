"""Is the tag noise assumed in dock.py realistic? Renders the partner's tags, one per leg, through both front cameras, finds them with OpenCV, compares with truth.

MUJOCO_GL=egl python3 sim/check_tag.py
"""

import math
import dock, mingle, protocol as P  # sets the paths
import cv2, mujoco, numpy as np

W, H = 720, 1280
S = dock.TAG_SIZE


def build():
    s = mingle.join(1.0)
    b = s.body("ming_base")
    [
        s.delete(g) for g in list(b.geoms) if g.name.startswith("ming_tag_plate")
    ]  # the plain white plates; the printed ones come below
    D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    w, h = 0.0182, 0.036
    for leg, g in ((0, 1), (1, -1)):
        name = f"tag{leg}"
        img = np.full(
            (720, 364), 255, np.uint8
        )  # the whole plate, 0.1 mm per pixel. Numbers: left leg 2 and 3, right leg 4 and 5
        for k, up in enumerate((-1, 1)):
            v = 360 + up * 180
            img[v - 140 : v + 140, 42:322] = cv2.aruco.drawMarker(D, 2 + 2 * leg + k, 280)
        t = s.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D, width=364, height=720, nchannel=3)
        t.data = np.repeat(img[..., None], 3, 2).tobytes()
        s.add_material(name=name).textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name
        v = np.array([[0, -w, -h], [0, w, -h], [0, w, h], [0, -w, h]])  # a quad facing +x, seen from the front
        s.add_mesh(
            name=name,
            uservert=np.vstack([v, v - [0.001, 0, 0]]).flatten(),
            userface=[0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6],
            usertexcoord=np.tile([0, 1, 1, 1, 1, 0, 0, 0], 2),
        )
        b.add_geom(
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=name,
            material=name,
            pos=[P.TAG[0] + 0.0005, g * P.TAG[1], P.TAG[2]],
            contype=0,
            conaffinity=0,
            mass=0,
        )
    for n in ("cam_front", "cam_front_R"):
        s.camera(n).fovy = 2 * math.degrees(math.atan(H / 2 / dock.F))
        s.visual.global_.offwidth, s.visual.global_.offheight = W, H
    return s.compile()


m = build()
d = mujoco.MjData(m)
r = mujoco.Renderer(m, H, W)
rng = np.random.default_rng(0)
q = m.joint("ming_root").qposadr[0]
par = cv2.aruco.DetectorParameters_create()
par.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
par.cornerRefinementWinSize = 2  # wider than a tag cell = wrong corners
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
half = 0.014
one = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
OBJ = {2 + 2 * leg + k: one + [0, (0.018, -0.018)[k], 0] for leg in (0, 1) for k in (0, 1)}
K = np.array([[dock.F, 0, (W - 1) / 2], [0, dock.F, (H - 1) / 2], [0, 0, 1]])
lost, worst = 0, 0.0
for gap in (0.712, 1.0, 1.4):
    for eye, leg in (("cam_front", 1), ("cam_front_R", 0)):  # each camera sees the leg opposite
        err, place, n = [], [], 0
        for _ in range(12):
            lean, y, yaw = math.radians(-9.8), rng.uniform(-0.03, 0.03), math.pi + rng.uniform(-0.1, 0.1)
            for a, x, yy, ya in ((m.joint("root").qposadr[0], 0, 0, 0), (q, gap, y, yaw)):
                c, s, ct, st = math.cos(ya / 2), math.sin(ya / 2), math.cos(lean / 2), math.sin(lean / 2)
                d.qpos[a : a + 7] = [x, yy, 0.42, c * ct, -s * st, c * st, s * ct]
            for p in ("", "ming_"):
                d.joint(p + "swing").qpos = lean
            mujoco.mj_forward(m, d)
            r.update_scene(d, eye)
            g = cv2.cvtColor(r.render(), cv2.COLOR_RGB2GRAY)
            g = np.clip(g + rng.normal(0, 4, g.shape), 0, 255).astype(np.uint8)  # image noise: 4 grey levels
            corners, ids, _ = cv2.aruco.detectMarkers(g, dic, parameters=par)
            use = [] if ids is None else [k for k, i in enumerate(ids[:, 0]) if i in (2 + 2 * leg, 3 + 2 * leg)]
            if len(use) < 2:
                continue
            n += 1
            ok, rv, t = cv2.solvePnP(
                np.vstack([OBJ[ids[k, 0]] for k in use]),
                np.vstack([corners[k][0] for k in use]).astype(float),
                K,
                None,
                flags=cv2.SOLVEPNP_IPPE,
            )
            B = d.body("ming_base")
            cam = d.cam(eye)
            true = (
                np.diag([1, -1, -1])
                @ cam.xmat.reshape(3, 3).T
                @ (B.xpos + B.xmat.reshape(3, 3) @ [P.TAG[0] + 0.0005, P.TAG[1] * (1 - 2 * leg), P.TAG[2]] - cam.xpos)
            )
            err.append(t[:, 0] - true)
            place.append(true)
        lost = max(lost, 12 - n)
        e = 1000 * np.array(err) if err else np.full((1, 3), np.nan)
        z = gap - 0.1
        far, side = np.mean(np.abs(place), 0)[[2, 0]] if place else (z, 0)
        pc = dock.ERR["range_pc"] / 100  # a range error also shifts the tag sideways, along the line of sight
        mz, my = (
            1000 * math.hypot(z * dock.ERR["px"] / (dock.F * S / z), pc * far),
            1000 * math.hypot(z * dock.ERR["px"] / 2 / dock.F, pc * side),
        )
        rms = np.sqrt((e**2).mean(0))
        if gap <= 1:
            worst = max(
                worst, rms[0] / my, rms[2] / mz
            )  # fine docking starts at 0.84 m; further out the robots only approach
        print(
            f"hip gap {gap:.2f} m, {eye:11s}: found {n}/12, sideways error mean {e[:, 0].mean():+.2f} rms {np.sqrt((e[:, 0] ** 2).mean()):.2f} mm (dock.py assumes {my:.2f}), range mean {e[:, 2].mean():+.1f} rms {np.sqrt((e[:, 2] ** 2).mean()):.1f} mm (assumes {mz:.1f})"
        )
assert lost <= 2, f"both tags missing in {lost} of 12 pictures"
assert worst < 2, f"tags are read {worst:.1f} times worse than dock.py assumes"
