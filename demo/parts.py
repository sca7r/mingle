"""The robots' visible parts with their colours, from the CAD file into demo/parts.npz, for export.py. Run again when the CAD changes.

    pip install --target <folder> cadquery-ocp vtk        reads FreeCAD's shapes without FreeCAD
    PYTHONPATH=<folder> python3 demo/parts.py

The simulation's meshes are one lump per link without colours, and most of their triangles sit inside, out of sight.
"""

import os, re, sys, tempfile, zipfile
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path += [os.path.join(HERE, "..", "..", "zing", ".venv", "lib", f"python3.{sys.version_info[1]}", "site-packages")]
import numpy as np
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Shape

INSIDE = r"Battery|Computer|Elec|Board|ServoDriver|Buck|ESP32|RS485|Imu|IMU|Beeper|HipTube|SwingServo|SteerServo|SteerPinion|SteerGear|SteerShaft|BearingRing|Brg|Leg_|LegClamp|CamHolder|Cable_(?!Squeeze|FrontToF|Lidar)|Net|TestBox|CoverSpacer|HallPost|Magnet|LM8UU|LockPin|LedRing|Tag\d"
ARM = dict(
    Carriage="SHELL", Beam="SHELL", PadPlate="ORANGE", PadFoam="FOAM", Rack="ORANGE", PadSkin="BLACK"
)  # the rest of the arm: metal
LATE = dict(HubCap="LED", Panel="BLACK", YokeBridge="SHELL", Rod="STEEL")  # named in a loop in the macro
FINE = r"Wheel|PadSkin|Cable"  # tread and cables: coarser, or they take half of all triangles


def colors(macro):
    """{part name pattern: colour word}, from the macro's add(name, shape, COLOUR, link)."""
    out = {}
    for line in open(macro):
        for call in re.split(r"\badd\(", line)[1:]:
            n = re.match(r'f?"([^"]+)"', call)
            c = re.search(r', ([A-Z]{3,}|\([\d., ]+\))(?: if [^,]*)?, f?"\w+', call)
            if n and c:
                out[re.sub(r"\\\{.*?\\\}", ".*", re.escape(n[1]))] = c[1]
    return out


def triangles(path, tol):
    s, face = TopoDS_Shape(), []
    BRepTools.Read_s(s, path, BRep_Builder())
    BRepMesh_IncrementalMesh(s, tol, False, 0.35, True)
    e = TopExp_Explorer(s, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current())
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(f, loc)
        e.Next()
        if t is None:
            continue
        tr = loc.Transformation()
        v = np.array([[p.X(), p.Y(), p.Z()] for p in (t.Node(i).Transformed(tr) for i in range(1, t.NbNodes() + 1))])
        k = np.array([t.Triangle(i).Get() for i in range(1, t.NbTriangles() + 1)]) - 1
        face.append(v[k[:, ::-1] if f.Orientation() == TopAbs_REVERSED else k])
    return np.concatenate(face) / 1000 if face else np.empty((0, 3, 3))


def seen(job):
    """Which triangles job[1] of one link can be seen from outside: a ray from the triangle gets away. Hidden ones shine through thin covers as dots."""
    import mujoco

    T, some = job
    T = T.astype(float)
    s = mujoco.MjSpec()
    q = s.add_mesh(name="m")
    q.uservert = T.reshape(-1)
    q.userface = np.arange(3 * len(T))
    q.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
    s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="m")
    m = s.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    i = np.arange(48) + 0.5
    z = 1 - 2 * i / 48
    a = np.pi * (1 + 5**0.5) * i
    ways = np.stack([np.sqrt(1 - z * z) * np.cos(a), np.sqrt(1 - z * z) * np.sin(a), z], 1)
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-30
    hit, far = np.zeros(48, np.int32), np.zeros(48)

    def free(k, b):
        w = ways[ways @ n[k] > 0.05]
        mujoco.mj_multiRay(
            m, d, b @ T[k] + n[k] * 3e-5, w.reshape(-1), None, 1, -1, hit[: len(w)], far[: len(w)], None, len(w), 10.0
        )
        return (hit[: len(w)] < 0).any()

    return [
        any(
            free(k, np.array(b))
            for b in ((1 / 3, 1 / 3, 1 / 3), (0.9, 0.05, 0.05), (0.05, 0.9, 0.05), (0.05, 0.05, 0.9))
        )
        for k in some
    ]


def outside(parts):
    """The parts without the triangles nobody can see. Each link by itself: links move against each other."""
    links = sorted({k.rsplit("|", 1)[0] for k in parts})
    keys = {q: [k for k in parts if k.rsplit("|", 1)[0] == q] for q in links}
    jobs = [(q, np.concatenate([parts[k] for k in keys[q]])) for q in links]
    cut = [(q, T, some) for q, T in jobs for some in np.array_split(np.arange(len(T)), len(T) // 1500 + 1)]
    keep = {q: [] for q in links}
    with Pool() as pool:
        for (q, _, _), r in zip(cut, pool.imap(seen, [(T, some) for _, T, some in cut])):
            keep[q] += r
    out = {}
    for q in links:
        at = 0
        for k in keys[q]:
            n = len(parts[k])
            out[k] = parts[k][np.array(keep[q][at : at + n])]
            at += n
    return {k: v for k, v in out.items() if len(v)}


def main():
    out, seen = {}, colors(os.path.join(HERE, "..", "..", "zing", "cad", "zing_design.FCMacro"))
    for who in ("zing", "ming"):
        z = zipfile.ZipFile(os.path.join(HERE, "..", "..", who, "out", f"{who}.FCStd"))
        doc = z.read("Document.xml").decode()
        for name, body in re.findall(r'<Object name="([^"]+)">(.*?)</Object>', doc, re.S):
            link, shape = (
                re.search(r'name="Grp".*?<String value="([^"]*)"', body, re.S),
                re.search(r'<Part [^>]*file="([^"]+)"', body),
            )
            if not link or not shape or re.match(INSIDE, name):
                continue
            c = (
                next((v for k, v in ARM.items() if name.startswith(k)), "ALU")
                if link[1].startswith("arm")
                else next((v for k, v in LATE.items() if name.startswith(k)), None)
                or next((v for k, v in seen.items() if re.fullmatch(k, name)), None)
            )
            if c is None:
                print(f"  {who} {name}: no colour found, takes metal")
                c = "ALU"
            with tempfile.NamedTemporaryFile(suffix=".brp") as f:
                f.write(z.read(shape[1]))
                f.flush()
                T = triangles(f.name, 0.5 if re.match(FINE, name) else 0.12)
            out.setdefault(f"{who}|{link[1]}|{c}", []).append(T)
            print(f"  {who} {link[1]:8s} {name:18s} {c:18s} {len(T)}")
    out = {k: np.concatenate(v).astype(np.float32) for k, v in out.items()}
    every = sum(map(len, out.values()))
    out = outside(out)
    np.savez_compressed(os.path.join(HERE, "parts.npz"), **out)
    print(sum(map(len, out.values())), "of", every, "triangles can be seen,", len(out), "meshes")


if __name__ == "__main__":
    main()
