"""BIOBUZZ robot.json (REV DUO FTC Starter Bot reconstruction) -> robot links for MuJoCo.

Robot frame: origin on the floor under the drivetrain centre, +X toward the intake
(traction-wheel end), +Y left, +Z up. CAD frame: X lateral, Y toward the intake, Z up.
Outputs: sim/robot_links.json, sim/robot_parts.json, sim/meshes/robot/*.stl
"""
import json, pathlib, re, sys
import numpy as np
import trimesh

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from cadjson import load, ROOT

OUT = ROOT / "sim"
MESH = OUT / "meshes/robot"
Rb = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float)    # robot <- CAD

AXES = {  # rotating mechanisms: CAD (y, z) of the shaft axis, from build_cad.py
    "flywheel": (-0.100, 0.211), "feeder": (0.064, 0.189),
    "intake_low": (0.190 - 0.225 * np.sin(np.radians(20)) * 0.13, 0.025 + 0.225 * np.cos(np.radians(20)) * 0.13),
    "intake_high": (0.190 - 0.225 * np.sin(np.radians(20)) * 0.69, 0.025 + 0.225 * np.cos(np.radians(20)) * 0.69),
}
ROTATING = re.compile(r"shaft|tire|hub|gear|paddle|feeder grip wheel|Launcher grip", re.I)
KNOWN = {  # catalogue-ish masses (kg each)
    "20:1 UltraPlanetary drive motor": 0.53 / 3, "1:1 launcher HD Hex motor": 0.36 / 3, "Core Hex intake motor": 0.32,
    "REV Control Hub enclosure": 0.25, "Control Hub orange connector bank": 0.0, "12V slim battery": 0.57,
    "Battery holder": 0.05, "Feeder servo body": 0.06, "Pusher servo": 0.06,
}
DENSITY = [(r"tire|tread|paddle", 1150), (r"Polycarbonate|panel|lid|floor|side|sign", 1200),
           (r"chain|sprocket|collar|shaft|screw", 7800), (r"gear|hub|rim|face|roller|spoke", 1300), (r".*", 2700)]
NO_COLLIDE = re.compile(r"chain|sprocket|screw|collar|tread|spoke|roller|paddle|gear|bearing|bracket|gusset|sign|"
                        r"connector|servo arm|link|foot|motor|Pusher", re.I)


def assign(p, c_cad):
    n, g = p.name, p.group
    if g == "Wheels":
        side = "left" if c_cad[0] < 0 else "right"      # CAD -X is robot +Y (left)
        pos = {-1: "back", 0: "mid", 1: "front"}[int(np.round(c_cad[1] / 0.144))]
        return f"wheel_{side}_{pos}"
    if ROTATING.search(n):
        for k, (y, z) in AXES.items():
            if abs(c_cad[1] - y) < 0.02 and abs(c_cad[2] - z) < 0.035 and g in ("Launcher", "Feeder", "Intake"):
                return k
    return "chassis"


def mass_of(p, vol):
    if p.name in KNOWN:
        return KNOWN[p.name]
    hay = p.name + " " + p.group
    for pat, rho in DENSITY:
        if re.search(pat, hay, re.I):
            return rho * vol


def main():
    MESH.mkdir(parents=True, exist_ok=True)
    for old in MESH.glob("*.stl"):
        old.unlink()
    parts, geoms = load("robot")
    links, rows = {}, []
    for p in parts:
        Vc = p.world_vertices(geoms)
        F = geoms[p.g][1]
        V = Vc @ Rb.T
        tri = V[F]
        vol = abs(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6)
        bb = float(np.prod(V.max(0) - V.min(0)))
        if not (0 < vol <= bb * 1.01):
            vol = 0.5 * bb
        c_cad = (Vc.min(0) + Vc.max(0)) / 2
        ln = assign(p, c_cad)
        m = mass_of(p, vol)
        rows.append(dict(name=p.name, group=p.group, link=ln, mass=round(m, 5)))
        L = links.setdefault(ln, dict(parts=[], mass=0.0))
        L["parts"].append((p, V, F, m, V.mean(0), V.max(0) - V.min(0)))
        L["mass"] += m

    out = {"axes": {k: (Rb @ np.array([0, y, z])).tolist() for k, (y, z) in AXES.items()}, "wheels": {}, "links": {}}
    for ln, L in links.items():
        M = L["mass"]
        com = sum(m * c for *_, m, c, _ in L["parts"]) / M
        I = np.zeros((3, 3))
        for *_, m, c, e in L["parts"]:
            I += m / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2])
            d = c - com; I += m * (d @ d * np.eye(3) - np.outer(d, d))
        groups = {}
        for p, V, F, *_ in L["parts"]:
            key = tuple(round(x, 2) for x in p.color[:3])
            groups.setdefault(key, []).append(trimesh.Trimesh(V, F, process=False))
        visuals = []
        for i, (rgb, ms) in enumerate(sorted(groups.items())):
            mesh = trimesh.util.concatenate(ms)
            fn = f"{ln}_vis{i}.stl"; mesh.export(MESH / fn)
            visuals.append(dict(file=fn, rgba=list(rgb) + [1.0]))
        hulls = []
        if ln == "chassis":
            for p, V, F, m, c, e in L["parts"]:
                if NO_COLLIDE.search(p.name) or e.max() < 0.03:
                    continue
                fn = f"col_{len(hulls):02d}.stl"
                trimesh.Trimesh(V, F).convex_hull.export(MESH / fn)
                hulls.append(dict(file=fn, part=p.name))
        Vall = np.vstack([V for _, V, *_ in L["parts"]])
        entry = dict(mass=M, com=com.tolist(), inertia=I.tolist(), visuals=visuals, hulls=hulls,
                     bmin=Vall.min(0).tolist(), bmax=Vall.max(0).tolist(), nparts=len(L["parts"]))
        out["links"][ln] = entry
        if ln.startswith("wheel_"):
            kind = {"back": "omni", "mid": "grip", "front": "traction"}[ln.split("_")[2]]
            ctr = (Vall.min(0) + Vall.max(0)) / 2
            out["wheels"][ln] = dict(center=ctr.tolist(), radius=float((Vall.max(0) - Vall.min(0))[2] / 2), kind=kind,
                                     width=float(min(0.018, (Vall.max(0) - Vall.min(0))[1])))
    json.dump(rows, open(OUT / "robot_parts.json", "w"), indent=1)
    json.dump(out, open(OUT / "robot_links.json", "w"), indent=1)
    tot = sum(L["mass"] for L in links.values())
    for ln in sorted(out["links"]):
        L = out["links"][ln]
        print(f"{ln:18s} parts={L['nparts']:3d} mass={L['mass']:6.3f} kg hulls={len(L['hulls'])}")
    print(f"TOTAL {tot:.2f} kg ({tot / 0.4536:.1f} lb); envelope {np.round(np.array(out['links']['chassis']['bmax']) - out['links']['chassis']['bmin'], 3)} m")
    for w, d in out["wheels"].items():
        print(w, np.round(d["center"], 3), round(d["radius"], 4), d["kind"])


if __name__ == "__main__":
    main()
