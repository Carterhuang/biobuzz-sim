"""Read the BIOBUZZ package's field.json / robot.json (parts placed by 4x4 matrices, meshes in mm)."""
import json, pathlib
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
CAD = ROOT / "cad/BIOBUZZ_CAD"


class Part:
    __slots__ = ("name", "group", "color", "g", "R", "t", "lo", "hi", "ntri")

    def world_vertices(self, geoms):
        return geoms[self.g][0] @ self.R.T + self.t

    @property
    def is_box(self):
        return self.ntri == 12

    @property
    def local_center(self):
        return (self.lo + self.hi) / 2

    @property
    def local_size(self):
        return self.hi - self.lo


def load(which):
    """Return (parts, geoms) with geoms[i] = (vertices m, faces) and part transforms in metres."""
    data = json.load(open(CAD / f"{which}.json"))
    geoms = []
    for g in data["geometries"]:
        v = np.asarray(g["v"], float).reshape(-1, 3) / 1000.0
        f = np.asarray(g["t"], int).reshape(-1, 3)
        geoms.append((v, f))
    parts = []
    for p in data["parts"]:
        M = np.asarray(p["matrix"], float).reshape(4, 4).T   # stored column-major (three.js order)
        q = Part()
        q.name, q.group, q.color, q.g = p["name"], p["group"], p["color"], p["g"]
        q.R, q.t = M[:3, :3], M[:3, 3] / 1000.0
        v = geoms[q.g][0]
        q.lo, q.hi = v.min(0), v.max(0)
        q.ntri = len(geoms[q.g][1])
        parts.append(q)
    return parts, geoms


def mat2quat(R):
    import mujoco
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).ravel())
    return q


def f(v):
    return " ".join(f"{x:.6g}" for x in v)
