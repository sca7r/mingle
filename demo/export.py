"""Turns the simulation model and the recorded runs into the files the web page loads (web/assets).

    python3 demo/export.py scene                 hall, robots and meshes, from the same model the simulation uses
    python3 demo/export.py run shift             a shift recorded by run.sh (demo/data/shift)
    python3 demo/export.py missing shift         what the recording lacks to be shown; run.sh asks this

Robots are stored as a tree of bodies with their joints; the page works out every pose from the recorded joint angles (web/robot.mjs) and
web/test.mjs compares the result with MuJoCo's, stored in check.json.
"""

import base64, gzip, json, math, os, pickle, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path += [
    HERE,
    os.path.join(HERE, "..", "..", "zing", ".venv", "lib", f"python3.{sys.version_info[1]}", "site-packages"),
]
OUT = os.path.join(HERE, "..", "web", "assets")
DATA = os.path.join(HERE, "data")
CREASE = math.cos(math.radians(35))  # edges sharper than this stay sharp
HZ = 12.5  # poses kept per second; the page blends between them
PICTURE = (190, 300)
STRIP = 16  # camera pictures: size, and how many in one file

r4 = lambda a: [round(float(x), 4) for x in a]


def smooth(v, f):
    """Normals that keep the CAD's edges sharp. Returns positions, normals, indices."""
    import numpy as np

    key = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    v, f = key[0], key[1].reshape(-1)[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    area = np.linalg.norm(n, axis=1)
    keep = area > 1e-12
    f, n, area = f[keep], n[keep], area[keep]
    unit = n / area[:, None]
    corner = [[] for _ in range(len(v))]
    for t, tri in enumerate(f):
        for q in tri:
            corner[q].append(t)
    P, N, I, seen = [], [], [], {}
    for t, tri in enumerate(f):
        for q in tri:
            near = [u for u in corner[q] if unit[u] @ unit[t] > CREASE]
            m = n[near].sum(0)
            m = m / (np.linalg.norm(m) or 1)
            k = (int(q), *np.round(m * 20).astype(int).tolist())
            if k not in seen:
                seen[k] = len(P)
                P.append(v[q])
                N.append(m)
            I.append(seen[k])
    return np.array(P, np.float32), np.array(N, np.float32), np.array(I)


def scene():
    os.environ.setdefault("PEOPLE", "0")
    import mujoco, numpy as np
    import world, warehouse as W

    m, _ = world.build()
    T = mujoco.mjtGeom
    kinds = {
        T.mjGEOM_BOX: "box",
        T.mjGEOM_CYLINDER: "cylinder",
        T.mjGEOM_CAPSULE: "capsule",
        T.mjGEOM_SPHERE: "sphere",
        T.mjGEOM_ELLIPSOID: "ellipsoid",
        T.mjGEOM_MESH: "mesh",
    }
    blob, meshes, ids = bytearray(), [], {}
    parts, zero = np.load(os.path.join(HERE, "parts.npz")), mujoco.MjData(m)
    mujoco.mj_kinematics(m, zero)  # visible parts per link and colour, from the CAD (parts.py)

    def mesh(tri):
        """Number of a mesh; the same shape is stored once: Zing and Ming share most parts."""
        k = np.round(tri, 5).tobytes()
        if k in ids:
            return ids[k]
        p, n, i = smooth(tri.reshape(-1, 3), np.arange(3 * len(tri)).reshape(-1, 3))
        s = float(np.abs(p).max())
        wide = len(p) > 65535
        while len(blob) % 4:
            blob.append(0)
        q = dict(scale=s, at=len(blob), points=len(p), indices=len(i), wide=wide)
        blob.extend(np.round(p / s * 32767).astype("<i2").tobytes())
        blob.extend(np.round(n * 127).astype("i1").tobytes())
        while len(blob) % 4:
            blob.append(0)
        blob.extend(i.astype("<u4" if wide else "<u2").tobytes())
        meshes.append(q)
        ids[k] = len(meshes) - 1
        return ids[k]

    def geoms(body):
        out = []
        for g in np.flatnonzero(m.geom_bodyid == body):
            t, mat = T(int(m.geom_type[g])), m.geom_matid[g]
            c = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
            if (
                t in (T.mjGEOM_PLANE, T.mjGEOM_MESH)
                or c[3] < 0.05
                or m.geom(g).name.startswith(("led_", "ming_led_"))
                or "socket" in m.body(body).name
                or "tongue" in m.body(body).name
            ):
                continue
            q = dict(
                kind=kinds[t],
                pos=r4(m.geom_pos[g]),
                quat=r4(m.geom_quat[g]),
                color=r4(m.geom_rgba[g][:3]),
                size=r4(m.geom_size[g]),
            )
            if mat >= 0:
                q["mat"] = m.mat(mat).name
            if m.geom(g).name:
                q["name"] = m.geom(g).name
            out.append(q)
        return out

    bodies, robots = [], {"zing": [], "ming": []}
    index = {}
    for b in range(1, m.nbody):
        name, root = m.body(b).name, m.body(m.body_rootid[b]).name
        if root in ("base", "ming_base"):
            who = "ming" if root.startswith("ming") else "zing"
            j = m.body_jntadr[b]
            short = name.replace("ming_", "")
            at = zero.body(root).xmat.reshape(3, 3).T @ (zero.xpos[b] - zero.body(root).xpos)
            G = geoms(b) + [
                dict(kind="mesh", mesh=mesh(parts[k] - at), color=k.split("|")[2])
                for k in parts.files
                if k.split("|")[:2] == [who, short]
            ]  # the CAD's zero is the hip
            q = dict(
                name=name.replace("ming_", ""),
                parent=index.get(int(m.body_parentid[b]), -1),
                pos=r4(m.body_pos[b]),
                quat=r4(m.body_quat[b]),
                geoms=G,
            )
            if j >= 0 and m.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE:
                q.update(
                    joint=m.jnt(j).name.replace("ming_", ""),
                    slide=bool(m.jnt_type[j] == mujoco.mjtJoint.mjJNT_SLIDE),
                    axis=r4(m.jnt_axis[j]),
                    at=r4(m.jnt_pos[j]),
                )
            index[b] = len(robots[who])
            robots[who].append(q)
        elif m.body_mocapid[b] < 0:
            bodies.append(
                dict(
                    name=name,
                    pos=r4(m.body_pos[b]),
                    quat=r4(m.body_quat[b]),
                    free=bool(m.body_jntnum[b]),
                    geoms=geoms(b),
                )
            )
    os.makedirs(OUT, exist_ok=True)
    ropes = [
        [(m.body(m.site_bodyid[m.site(f"r{n}{q}").id]).name, r4(m.site(f"r{n}{q}").pos)) for q in range(4)]
        for n in range(3)
    ]
    json.dump(
        dict(
            size=[W.X0, W.X1, W.Y0, W.Y1],
            stations={k: v for k, v in W.STATIONS.items()},
            belt=W.BELT,
            out=W.OUT,
            shelves=W.SHELVES,
            meshes=meshes,
            hall=geoms(0),
            bodies=bodies,
            robots=robots,
            ropes=ropes,
            ramp=[*W.DEMO_RAMP, W.SLOPE, W.RUN, W.TOP],
        ),
        open(f"{OUT}/scene.json", "w"),
        separators=(",", ":"),
    )
    open(f"{OUT}/meshes.bin.gz", "wb").write(gzip.compress(bytes(blob), 9, mtime=0))
    print(
        f"{len(meshes)} meshes, {sum(q['indices'] for q in meshes) // 3} triangles, {os.path.getsize(f'{OUT}/meshes.bin.gz') / 1e6:.2f} MB; scene {os.path.getsize(f'{OUT}/scene.json') / 1e3:.0f} kB"
    )


JOINTS = ["swing", "slide_L", "slide_R", "steer_L", "steer_R", "wheel_L", "wheel_R"]


def pack(columns):
    """{name: (array (frames, k), step)} -> header and one compressed block: whole numbers, change from frame to frame."""
    import numpy as np

    head, raw = {}, bytearray()
    for name, (a, step) in columns.items():
        a = np.asarray(a, float).reshape(len(a), -1)
        q = np.round(a / step).astype(np.int64)
        d = np.diff(q, axis=0, prepend=np.zeros((1, q.shape[1]), np.int64))
        assert abs(d).max() < 2**31, name
        head[name] = dict(at=len(raw), n=q.shape[0], k=q.shape[1], step=step, wide=bool(abs(d).max() > 32767))
        raw.extend(d.T.astype("<i4" if head[name]["wide"] else "<i2").tobytes())
        while len(raw) % 4:
            raw.append(0)
    return head, gzip.compress(bytes(raw), 9, mtime=0)


def flip(q):
    """Quaternions: the sign that stays close to the one before, so that blending takes the short way."""
    import numpy as np

    s = np.cumprod(np.r_[1, np.where((q[1:] * q[:-1]).sum(1) < 0, -1, 1)])
    return q * s[:, None]


def read(name, who="world"):
    """A recording: the hall's, or what one robot's software said. If it goes on after another one (AFTER), both come back as one, on one clock."""
    load = lambda k: pickle.load(open(f"{DATA}/{name}/{k}.pkl", "rb"))
    R = load("world")
    B = R if who == "world" else load(who)
    if not R.get("after"):
        return B
    first, A = read(R["after"]), read(R["after"], who)
    n = sum("to" in q for q in first["rounds"])
    end, start = first["rounds"][n - 1]["to"], R["rounds"][n]["from"]
    late = lambda t: t - start + end
    if who != "world":
        times = dict(cam=(0, 1), words=(0, 2))  # which entries of a line are times
        move = lambda k, v: tuple(late(x) if i in times.get(k, (0,)) else x for i, x in enumerate(v))
        return {k: [v for v in A[k] if v[0] < end] + [move(k, v) for v in B[k] if v[0] >= start] for k in B}
    join = lambda k: (
        [q for q in A[k] if q["t"] < end - 0.01] + [{**q, "t": late(q["t"])} for q in B[k] if q["t"] >= start - 0.01]
    )
    return dict(
        B,
        frames=join("frames"),
        log=join("log"),
        rounds=A["rounds"][:n] + [{**q, **{k: late(q[k]) for k in ("from", "to") if k in q}} for q in B["rounds"][n:]],
        off={**A["off"], **B["off"]},
        hits=[a + b for a, b in zip(A["hits"], B["hits"])],
    )


def missing(R):
    """What a recording lacks to be shown: boxes that were not delivered, rounds that did not end."""
    done = {q.get("box") for q in R["log"] if q.get("state") == "delivered"}
    ended = sum("to" in q for q in R["rounds"])
    return [f"box {b[0]}" for b in R["boxes"] if b[0] not in done] + [
        f"round {k + 1}" for k in range(ended, len(R["spec"].split(";")))
    ]


def run(name):
    import bisect, cv2, mujoco, numpy as np

    R = read(name)
    assert not missing(R), f"{name}: {missing(R)}"
    os.environ.update(ROUNDS=R["spec"], PEOPLE=str(R["people"]))
    import world

    m, _ = world.build()
    F = R["frames"]
    every = max(1, round(25 / HZ))
    first, end = R["rounds"][0]["from"], R["rounds"][-1]["to"]
    F = [f for f in F if first <= f["t"] <= end + 0.2][::every]
    T = np.array([f["t"] for f in F])
    Q = np.array([f["q"] for f in F], float)
    C = {}
    adr = lambda n: m.joint(n).qposadr[0]
    free = lambda body: m.jnt_qposadr[m.body_jntadr[m.body(body).id]]
    C["t"] = (T - T[0], 0.001)
    for who, pre in (("zing", ""), ("ming", "ming_")):
        a = adr(pre + "root")
        C[f"{who}.pos"] = (Q[:, a : a + 3], 0.0002)
        C[f"{who}.quat"] = (flip(Q[:, a + 3 : a + 7]), 1 / 20000)
        C[f"{who}.joints"] = (Q[:, [adr(pre + j) for j in JOINTS]], 0.0002)
    things = [f"parcel{k}" for k in range(len(R["boxes"]))] + ["carriage", "load"] * R["story"]
    for b in things:
        a = free(b)
        C[f"{b}.pos"] = (Q[:, a : a + 3], 0.0005)
        C[f"{b}.quat"] = (flip(Q[:, a + 3 : a + 7]), 1 / 5000)
    M = np.array([f["mocap"] for f in F], float)
    P = []
    for k in range(R["people"]):
        q = M[:, m.body(f"person{k}").mocapid[0]]
        P.append(np.c_[q[:, :2], np.unwrap(2 * np.arctan2(q[:, 6], q[:, 3]))])
    if P:
        C["people"] = (np.hstack(P), 0.002)
        C["crew"] = (np.array([f["crew"] for f in F]), 0.02)
    op = np.array([[*f["op"][:2], f["op"][2], f["op"][3], f["op"][4], f["op"][5]] for f in F], float)
    op[:, 2] = np.unwrap(op[:, 2])
    C["operator"] = (op, 0.002)
    C["vel"] = (np.array([[*f["vel"][0], *f["vel"][1]] for f in F]), 0.01)
    change = lambda key: [
        [round(float(T[i] - T[0]), 2), *F[i][key]] for i in range(len(F)) if i == 0 or F[i][key] != F[i - 1][key]
    ]
    J = dict(
        rounds=[{**q, "from": round(q["from"] - T[0], 2), "to": round(q["to"] - T[0], 2)} for q in R["rounds"]],
        seconds=round(float(T[-1] - T[0]), 1),
        boxes=R["boxes"],
        story=R["story"],
        people=R["people"],
        things=things,
        joints=JOINTS,
        led=change("led"),
        step=change("step"),
        peer=change("peer"),
        box=change("box"),
        hits=[len(h) for h in R["hits"]],
        off=R["off"],
        log=[{**q, "t": round(q["t"] - T[0], 2)} for q in R["log"]],
        robots={},
    )
    os.makedirs(f"{OUT}/{name}", exist_ok=True)
    for f in os.listdir(f"{OUT}/{name}"):
        os.remove(f"{OUT}/{name}/{f}")
    for k, who in enumerate(("zing", "ming")):
        J["robots"][who] = ros(name, who, T, C, np.array([f["true"][k] for f in F]), cv2, np, bisect)
    J["columns"], block = pack(C)
    open(f"{OUT}/{name}/motion.bin.gz", "wb").write(block)
    json.dump(J, open(f"{OUT}/{name}/run.json", "w"), separators=(",", ":"), default=float)
    d = mujoco.MjData(m)
    check = []  # what the page must reproduce
    for i in np.linspace(5, len(F) - 5, 12).astype(int):
        d.qpos[:] = Q[i]
        mujoco.mj_kinematics(m, d)
        check.append(
            dict(
                frame=int(i),
                at={
                    who: {
                        m.body(b).name.replace("ming_", ""): r4(d.xpos[b])
                        for b in range(m.nbody)
                        if m.body(m.body_rootid[b]).name == pre + "base"
                    }
                    for who, pre in (("zing", ""), ("ming", "ming_"))
                },
            )
        )
    json.dump(check, open(f"{OUT}/{name}/check.json", "w"), separators=(",", ":"))
    size = lambda *e: (
        sum(os.path.getsize(f"{OUT}/{name}/{f}") for f in os.listdir(f"{OUT}/{name}") if f.endswith(e)) / 1e6
    )
    print(
        f"{name}: {J['seconds']:.0f} s, motion {size('.gz'):.2f} MB, words {size('run.json'):.2f} MB, pictures {size('.webp'):.2f} MB"
    )


def ros(name, who, T, C, true, cv2, np, bisect):
    """What the robot's own software said, on the run's time."""
    D = read(name, who)
    t0, end = T[0], T[-1]
    out = {}
    pose = np.array([[t, *p] for t, *p in D["pose"]])
    pose[:, 3] = np.unwrap(pose[:, 3])
    on = [np.interp(T, pose[:, 0], pose[:, i]) for i in (1, 2, 3)]
    C[f"{who}.believes"] = (np.stack(on, 1), 0.002)
    out["error"] = [round(float(x), 3) for x in np.hypot(on[0] - true[:, 0], on[1] - true[:, 1])[::12]]
    (x, y, res), grid = D["map"][-1][1:3]
    g = np.full((*grid.shape, 4), 0, np.uint8)
    g[(grid >= 0) & (grid < 50)] = [255, 255, 255, 255]
    g[grid >= 50] = [70, 60, 52, 255]
    out["map"] = dict(
        x=x,
        y=y,
        res=res,
        w=grid.shape[1],
        h=grid.shape[0],
        png="data:image/png;base64," + base64.b64encode(cv2.imencode(".png", g[::-1])[1]).decode(),
    )
    plans, last = [], None
    for t, p in D["plan"]:
        if len(p) < 2:
            continue
        q = p[:: max(1, len(p) // 60)]
        q = np.vstack([q, p[-1:]])
        if last is None or t - last[0] > 1.0 or np.hypot(*(p[-1] - last[1])) > 0.2:
            plans.append([round(t - t0, 2), np.round(q, 2).ravel().tolist()])
            last = t, p[-1]
    out["plans"] = plans
    out["scans"] = [
        [round(t - t0, 2), np.round(np.asarray(p, float)[::2], 2).ravel().tolist()]
        for t, p in D["scan"]
        if t0 <= t <= end
    ][::10]
    if D["graph"]:
        out["places"] = np.round(D["graph"][-1][1], 2).ravel().tolist()
    seen = [[round(t - t0, 2), int(a), int(b), int(c)] for t, a, b, c, *_ in D["loop"] if t0 <= t <= end]
    out["known"] = [[t, "camera" if b > 0 else "lidar"] for t, a, b, c in seen if b > 0 or c > 0]
    pics = [(t, jpg) for _, t, jpg in D["cam"] if t0 <= t <= end]
    pics = [p for i, p in enumerate(pics) if i == 0 or int(p[0]) != int(pics[i - 1][0])]
    words = [(st, kp) for _, _, st, kp, _ in D["words"]]
    ws = [w[0] for w in words]
    marks = []
    for k in range(0, len(pics), STRIP):
        row = np.hstack(
            [cv2.resize(cv2.imdecode(p[1], 0), PICTURE, interpolation=cv2.INTER_AREA) for p in pics[k : k + STRIP]]
        )
        cv2.imwrite(f"{OUT}/{name}/{who}_{k // STRIP}.webp", row, [cv2.IMWRITE_WEBP_QUALITY, 42])
    for t, _ in pics:  # visual words belong to the pictures RTAB-Map took in: only shown on those
        i = bisect.bisect_left(ws, t - 0.02)
        near = words[i][1] if i < len(ws) and abs(ws[i] - t) < 0.25 else None
        marks.append(
            []
            if near is None
            else np.round(near[np.argsort(-near[:, 2])][:90, :2] * [PICTURE[0] / 304, PICTURE[1] / 480])
            .astype(int)
            .ravel()
            .tolist()
        )
    out.update(pictures=[round(t - t0, 2) for t, _ in pics], strip=STRIP, picture=PICTURE, words=marks)
    out["cmd"] = len(D["cmd"])
    return out


if __name__ == "__main__":
    if sys.argv[1] == "scene":
        scene()
    elif sys.argv[1] == "missing":
        gap = missing(read(sys.argv[2]))
        print(", ".join(gap))
        sys.exit(bool(gap))
    else:
        run(sys.argv[2])
