"""Vendor STEP parts (tools/step_to_parts.py output) -> MuJoCo robot links for one design in frc_sim/designs.py.

    .venv/bin/python tools/build_vendor_robot.py andymark|gobilda

Writes sim/<links> (robot_links.json) and sim/<mesh_dir>/*.stl:
  links       chassis, one per wheel, one per moving mechanism: mass, COM, inertia, visual meshes by colour,
              convex collision hulls (chassis only; curved sheets are split so their hulls stay thin)
  wheels      centre, radius, width, kind (traction / omni)
  mechanisms  hinge position and axis, role
  slots, intake_zone, eject, launch_exit, footprint   in the final robot frame
Masses: catalogue values where known (designs.py known_mass), otherwise part volume x material density.
"""
import json, pathlib, re, sys
import numpy as np
import trimesh
import fast_simplification

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "tools"))
from stepparts import load_step_parts
from frc_sim.designs import get

DENSITY = [  # (pattern on "path/name", kg/m^3)
    (r"Band|Tread|Gecko|^.*?/3613|/3618|Compliant|tire", 1150),
    (r"3309|chain|Zip|2909|Nylon|am-1697|am-1696|am-1700|am-4107|Bushing|am-5021|Label|Seal", 1150),
    (r"am-4964|Polycarb|/1117-|Gridplate", 1200),
    (r"/2302|/2303|Servo|Case|Topcase|Midcase|Botcase|PCB|JST|Connector|Hub Plastic|Omni Roller|3624|3626|Omni Wheel Half", 1300),
    (r"SHCS|BHCS|Screw|Nut|Washer|Hex Shaft|/2106|Dowel|dowel|Bearing|Collar|Retaining|Shim|/28\d\d-|Pin|5203.*shaft|Shaft \(Simple\)", 7800),
    (r".*", 2700),
]
HARDWARE = re.compile(r"SHCS|BHCS|Screw|Nut|Washer|Spacer|Dowel|dowel|Band|Zip|2909|Label|Seal|Wire|PCB|JST|Connector|"
                      r"Shim|Retaining|Bearing|Bushing|chain|3309|/28\d\d-|Pin|Encoder|Hardware|Strap|Belt|Tread|Collar", re.I)
DEFAULT_COLOURS = {(0.591, 0.638, 0.855), (0.6, 0.6, 0.6)}
AM_COLOURS = [  # AndyMark's STEP carries no real colours: give the parts their catalogue look
    (r"am-4964", (0.80, 0.90, 0.95)), (r"Band|Tread|Belt", (0.07, 0.07, 0.08)), (r"Compliant", (0.25, 0.70, 0.25)),
    (r"Omni Roller", (0.22, 0.22, 0.24)), (r"Omni Wheel|Wheel Intergrated", (0.35, 0.36, 0.40)),
    (r"NeveRest|Motor Plate|Ring Gear|Output Block", (0.12, 0.12, 0.13)), (r"Servo", (0.10, 0.10, 0.11)),
    (r"Battery", (0.12, 0.12, 0.12)), (r"Control Hub", (0.95, 0.45, 0.10)),
    (r"SHCS|BHCS|Nut|Washer|Dowel|dowel|Screw", (0.28, 0.28, 0.30)), (r"am-5020|Pulley", (0.60, 0.62, 0.66)),
    (r".*", (0.78, 0.79, 0.82)),
]
VIS_FACES = dict(chassis=90000, wheel=2500, mech=6000)


def mass_density(key):
    for pat, rho in DENSITY:
        if re.search(pat, key):
            return rho


def colour(spec, key, rgb):
    if tuple(rgb) in DEFAULT_COLOURS or spec["vendor"] == "AndyMark":
        for pat, c in AM_COLOURS:
            if re.search(pat, key):
                return c
    return tuple(rgb)


def simplify(V, F, target):
    if len(F) <= target:
        return V, F
    w = trimesh.Trimesh(V, F, process=False)
    w.merge_vertices(digits_vertex=6)            # STEP tessellation gives every B-rep face its own vertices:
    V, F = w.vertices, w.faces                   # weld them or the simplifier treats every face as a hard edge
    v, f = fast_simplification.simplify(V.astype(np.float32), F.astype(np.uint32), 1 - target / len(F))
    return v.astype(float), f.astype(np.int64)


def hull_pieces(V, F, size=0.045):
    """Convex pieces for one part. Thin curved sheets (hoods, ramps) are cut into ~size cells first,
    otherwise their hull would fill the space the POLLEN travel through."""
    mesh = trimesh.Trimesh(V, F, process=True)
    try:
        h = mesh.convex_hull
    except Exception:
        return []
    vol = abs(mesh.volume) if mesh.is_volume else None
    ext = V.max(0) - V.min(0)
    curved = vol is not None and h.volume > 4 * max(vol, 1e-9) and np.sort(ext)[1] > 0.04
    if not curved:
        return [h]
    cent = V[F].mean(1)
    cell = np.floor((cent - V.min(0)) / size).astype(int)
    out = []
    for key in {tuple(c) for c in cell}:
        sel = np.all(cell == key, axis=1)
        pts = V[np.unique(F[sel])]
        if len(pts) < 4:
            continue
        try:
            out.append(trimesh.convex.convex_hull(pts))
        except Exception:
            pass
    return out


def main(key):
    key, spec = get(key)
    out_links = ROOT / "sim" / spec["links"]
    mesh_dir = ROOT / "sim" / spec["mesh_dir"]
    mesh_dir.mkdir(parents=True, exist_ok=True); out_links.parent.mkdir(parents=True, exist_ok=True)
    for old in mesh_dir.glob("*.stl"):
        old.unlink()
    parts, geoms, _ = load_step_parts(ROOT / spec["step_parts"])
    Rot = np.array(spec["rot"], float)
    raw = []
    for p in parts:
        V = p.world_vertices(geoms) @ Rot.T
        raw.append(V)
    zmin = min(V[:, 2].min() for V in raw if len(V))
    for V in raw:
        V[:, 2] -= zmin                                   # floor at z = 0 (lowest point = wheel tread bottom)
    W = np.array([w["c"] for w in spec["wheels"]], float)
    origin = np.array([W[:, 0].mean(), W[:, 1].mean(), 0.0])

    def axis_dist(c, m):
        a = {"x": 0, "y": 1, "z": 2}[m["axis"]]
        o = [i for i in range(3) if i != a]
        return float(np.linalg.norm(c[o] - np.array(m["c"])[o]))

    links, rows = {}, []
    for p, V in zip(parts, raw):
        if not len(V):
            continue
        F = geoms[p.g][1]
        keystr = p.path + "/" + p.name
        lo, hi = V.min(0), V.max(0); c = (lo + hi) / 2
        ln = "chassis"
        for w in spec["wheels"]:
            if re.search(spec["wheel_parts"], "/".join(p.path.split("/")[1:]) + "/" + p.name) and \
                    np.linalg.norm((c - w["c"])[[0, 2]]) < 0.06 and abs(c[1] - w["c"][1]) < 0.045:
                ln = w["name"]; break
        if ln == "chassis":
            for m in spec["mechanisms"]:
                if m["sel"](keystr, c, axis_dist(c, m)):
                    ln = m["name"]; break
        tri = V[F]
        vol = abs(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6)
        bb = float(np.prod(np.maximum(hi - lo, 1e-4)))
        if not (0 < vol <= bb * 1.05):
            vol = 0.3 * bb
        mass = None
        for pat, kg in spec.get("known_mass", []):
            if re.search(pat, keystr):
                mass = kg; break
        if mass is None:
            mass = mass_density(keystr) * vol
        rgb = colour(spec, keystr, p.color)
        rows.append(dict(name=p.name, path=p.path, link=ln, mass=round(mass, 5)))
        links.setdefault(ln, []).append(dict(V=V - origin, F=F, m=mass, c=(V.mean(0) - origin), e=hi - lo, rgb=rgb, key=keystr))

    for label, kg, pos in spec.get("extra_mass", []):          # parts the build guide requires but the STEP omits
        links["chassis"].append(dict(V=np.array([pos]) * 1.0, F=np.zeros((0, 3), int), m=kg, c=np.array(pos, float),
                                     e=np.array([0.1, 0.1, 0.03]), rgb=(0.5, 0.5, 0.5), key="extra/" + label))
        rows.append(dict(name=label, path="extra", link="chassis", mass=kg))
    out = dict(design=key, origin_raw=origin.tolist(), links={}, wheels={}, mechanisms={})
    total_faces = sum(len(q["F"]) for q in links["chassis"])
    for ln, L in links.items():
        M = sum(q["m"] for q in L)
        com = sum(q["m"] * q["c"] for q in L) / M
        I = np.zeros((3, 3))
        for q in L:
            e = q["e"]; d = q["c"] - com
            I += q["m"] / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2])
            I += q["m"] * (d @ d * np.eye(3) - np.outer(d, d))
        groups = {}
        for q in L:
            if not len(q["F"]):
                continue
            groups.setdefault(tuple(round(x, 2) for x in q["rgb"]), []).append(q)
        budget = VIS_FACES["wheel" if ln.startswith("wheel_") else "chassis" if ln == "chassis" else "mech"]
        nf = sum(len(q["F"]) for q in L)
        visuals = []
        for i, (rgb, qs) in enumerate(sorted(groups.items())):
            pieces = []
            for q in qs:      # simplify part by part: one pass over many disconnected parts stalls far above target
                pv, pf = simplify(q["V"], q["F"], max(24, int(budget * len(q["F"]) / max(nf, 1))))
                pieces.append(trimesh.Trimesh(pv, pf, process=False))
            mesh = trimesh.util.concatenate(pieces)
            v, f = simplify(mesh.vertices, mesh.faces, 190000)
            fn = f"{ln}_vis{i}.stl"
            trimesh.Trimesh(v, f, process=False).export(mesh_dir / fn)
            alpha = 0.45 if rgb == (0.8, 0.9, 0.95) or re.search(r"am-4964|/1117-", qs[0]["key"]) and spec["vendor"] == "AndyMark" else 1.0
            visuals.append(dict(file=fn, rgba=list(rgb) + [alpha]))
        hulls = []
        if ln == "chassis":
            for q in L:
                if not len(q["F"]) or HARDWARE.search(q["key"]) or q["e"].max() < 0.03:
                    continue
                for h in hull_pieces(q["V"], q["F"]):
                    if h.volume < 2e-7:
                        continue
                    fn = f"col_{len(hulls):03d}.stl"
                    h.export(mesh_dir / fn)
                    hulls.append(dict(file=fn, part=q["key"].split("/")[-1][:60]))
        Vall = np.vstack([q["V"] for q in L])
        out["links"][ln] = dict(mass=M, com=com.tolist(), inertia=I.tolist(), visuals=visuals, hulls=hulls,
                                bmin=Vall.min(0).tolist(), bmax=Vall.max(0).tolist(), nparts=len(L))
    for w in spec["wheels"]:
        L = out["links"][w["name"]]
        lo, hi = np.array(L["bmin"]), np.array(L["bmax"])
        out["wheels"][w["name"]] = dict(center=((lo + hi) / 2).tolist(), radius=float((hi - lo)[2] / 2), kind=w["kind"],
                                        width=float(min(0.025, (hi - lo)[1])))
    for m in spec["mechanisms"]:
        if m["name"] in out["links"]:
            pos = np.array(m["c"], float) - origin
            if m["axis"] == "y":
                pos[1] = (out["links"][m["name"]]["bmin"][1] + out["links"][m["name"]]["bmax"][1]) / 2
            out["mechanisms"][m["name"]] = dict(pos=pos.tolist(), axis=m["axis"], role=m["role"])
    lz = spec["intake_zone_raw"]
    out["intake_zone"] = dict(pos=(np.array(lz["pos"]) - origin).tolist(), size=lz["size"])
    out["eject"] = (np.array(spec["eject_raw"]) - origin).tolist()
    la = spec["launcher"]
    out["launch_exit"] = (np.array(la["exit_raw"]) - origin).tolist()
    allv = np.vstack([np.array([L["bmin"], L["bmax"]]) for L in out["links"].values()])
    out["footprint"] = dict(lo=allv.min(0)[:2].tolist(), hi=allv.max(0)[:2].tolist())
    out["slots"] = slot_heights(out, mesh_dir, spec, origin)
    json.dump(rows, open(out_links.with_name("robot_parts.json"), "w"), indent=1)
    json.dump(out, open(out_links, "w"), indent=1)
    tot = sum(L["mass"] for L in out["links"].values())
    for ln in sorted(out["links"]):
        L = out["links"][ln]
        print(f"{ln:20s} parts={L['nparts']:4d} mass={L['mass']:6.3f} kg hulls={len(L['hulls'])} vis={len(L['visuals'])}")
    fp = out["footprint"]
    print(f"TOTAL {tot:.2f} kg ({tot / 0.4536:.1f} lb); footprint x {fp['lo'][0]:.3f}..{fp['hi'][0]:.3f} y {fp['lo'][1]:.3f}..{fp['hi'][1]:.3f} "
          f"height {max(L['bmax'][2] for L in out['links'].values()):.3f} m")
    for w, d in out["wheels"].items():
        print(f"  {w:18s} {np.round(d['center'], 3)} r={d['radius']:.4f} {d['kind']}")
    for k, d in out["mechanisms"].items():
        print(f"  mech {k:14s} {np.round(d['pos'], 3)} axis {d['axis']} ({d['role']})")
    print("  slots", np.round(out["slots"], 3).tolist(), " exit", np.round(out["launch_exit"], 3).tolist())


def slot_heights(out, mesh_dir, spec, origin):
    """Drop each carry slot onto the robot's own collision hulls (so carried POLLEN rest on the floor/ramp)."""
    import mujoco
    r = 0.0356
    assets = "".join(f'<mesh name="h{i}" file="{mesh_dir}/{h["file"]}"/>' for i, h in enumerate(out["links"]["chassis"]["hulls"]))
    geoms = "".join(f'<geom type="mesh" mesh="h{i}"/>' for i in range(len(out["links"]["chassis"]["hulls"])))
    m = mujoco.MjModel.from_xml_string(f"<mujoco><asset>{assets}</asset><worldbody>{geoms}</worldbody></mujoco>")
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    probe = spec.get("slot_probe_z", 0.2)
    gid = np.zeros(1, np.int32)
    res = []
    for x, y, z in spec["slots_raw"]:
        p = np.array([x, y, 0.0]) - origin
        if z is not None:
            res.append([p[0], p[1], z]); continue
        dist = mujoco.mj_ray(m, d, np.array([p[0], p[1], probe]), np.array([0, 0, -1.0]), None, 1, -1, gid)
        zt = probe - dist if dist >= 0 else 0.0               # the surface right under the ball's centre
        res.append([float(p[0]), float(p[1]), float(zt + r + 0.001)])
    return res


if __name__ == "__main__":
    main(sys.argv[1])
