"""Load tools/step_to_parts.py output: placed parts with world-space vertices (metres, CAD frame)."""
import json, pathlib
import numpy as np


class SPart:
    __slots__ = ("name", "path", "color", "g", "M", "lo", "hi")

    def world_vertices(self, geoms):
        v = geoms[self.g][0]
        return v @ self.M[:3, :3].T + self.M[:3, 3]


def load_step_parts(d):
    d = pathlib.Path(d)
    js = json.load(open(d / "parts.json"))
    z = np.load(d / "geoms.npz")
    geoms = [(z[f"v{i}"].astype(float), z[f"f{i}"]) for i in range(len(js["geoms"]))]
    parts = []
    for p in js["parts"]:
        q = SPart()
        q.name, q.path, q.color, q.g = p["name"], p["path"], p["color"], p["g"]
        q.M = np.array(p["matrix"])
        V = q.world_vertices(geoms)
        q.lo, q.hi = (V.min(0), V.max(0)) if len(V) else (q.M[:3, 3], q.M[:3, 3])
        parts.append(q)
    return parts, geoms, js["geoms"]
