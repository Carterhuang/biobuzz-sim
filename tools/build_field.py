"""BIOBUZZ field.json -> MuJoCo MJCF (sim/field.xml) + metadata for game logic (sim/field_meta.json).

* Box-shaped parts (12-triangle meshes) become box geoms; others become mesh geoms
  (collision = convex hull).
* Thin panels that balls hit (perimeter panels, cell skins, sign panels) get thicker
  collision, grown away from the side balls arrive from, so fast balls cannot tunnel.
* Flower rings are concave, so their collision is a ring of box segments.
* Each HIVE is a body on a hinge about the pivot pin (x axis); game.py adds the bi-stable
  detent torque. Parts are moved from their tilted CAD pose into the hive's neutral frame.
* POLLEN and NECTAR become free bodies.
"""
import json, math, pathlib, sys
import numpy as np
import trimesh

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from cadjson import load, mat2quat, f, ROOT

OUT = ROOT / "sim"
MESH = OUT / "meshes/field"
IN = 0.0254

POLLEN_R, NECTAR_R = 2.8 * IN / 2, 3.6 * IN / 2
# Not in the manual. AndyMark lists the 5 in ResisDent ball at 0.156 lb (71 g); scaled by volume.
POLLEN_KG = 0.0708 * (2.8 / 5.0) ** 3
NECTAR_KG = 0.0708 * (3.6 / 5.0) ** 3
PIVOT_Z = 43.95 * IN
HIVE_X = {"red": -25.5 * IN / 2, "blue": 25.5 * IN / 2}
HIVE_TILT = {"red": -30.0, "blue": 30.0}      # CAD pose: red cell -1 and blue cell +1 face up
THICK = 0.025                                  # collision thickness for thin panels (m)
FLOOR_HALF = 72 * IN


def rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])


def box_geom(name, R, t, part, cls, rgba=None, thicken=None):
    """Box geom from a box-shaped part. thicken=(outward_dir_in_frame) grows the thin axis."""
    c = R @ part.local_center + t
    s = part.local_size.copy()
    if thicken is not None:
        k = int(np.argmin(s))
        axis = R[:, k]
        sign = 1.0 if axis @ thicken >= 0 else -1.0
        grow = max(THICK - s[k], 0)
        c = c + axis * sign * grow / 2
        s[k] += grow
    a = dict(name=name, type="box", size=f(s / 2), pos=f(c), quat=f(mat2quat(R)))
    a["class"] = cls
    if rgba is not None:
        a["rgba"] = f(rgba)
    return a


def mesh_geom(name, R, t, mesh, cls, rgba=None):
    a = dict(name=name, type="mesh", mesh=mesh, pos=f(t), quat=f(mat2quat(R)))
    a["class"] = cls
    if rgba is not None:
        a["rgba"] = f(rgba)
    return a


def ring_segments(name, R, t, part, cls, r_in=None, n=18):
    """Collision for an annulus (local z axis): n boxes around the ring."""
    v_c = part.local_center
    r_out = (part.local_size[0] + part.local_size[1]) / 4
    h = part.local_size[2]
    out = []
    for k in range(n):
        a = 2 * math.pi * k / n
        rm = (r_in + r_out) / 2
        local = v_c + np.array([rm * math.cos(a), rm * math.sin(a), 0])
        Rk = R @ np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        half = [(r_out - r_in) / 2, rm * math.tan(math.pi / n) + 0.001, h / 2]
        g = dict(name=f"{name}_seg{k}", type="box", size=f(half), pos=f(R @ local + t), quat=f(mat2quat(Rk)))
        g["class"] = cls
        out.append(g)
    return out


def xml_geom(a):
    return "<geom " + " ".join(f'{k}="{v}"' for k, v in a.items()) + "/>"


FLOOR_XML = [
    f'    <geom name="floor_col" type="box" size="{FLOOR_HALF + 1.6} {FLOOR_HALF + 1.2} 0.05" pos="0 0 -0.05" class="col"/>',
    f'    <geom name="outside_floor" type="box" size="{FLOOR_HALF + 1.6} {FLOOR_HALF + 0.4} 0.0005" pos="0 0 -0.0155" class="vis" rgba="0.18 0.19 0.21 1"/>',
]


def resolve_penetrations(meta, assets, static_xml, hive_xml):
    """Some staged pieces in the source CAD start inside the field (garden pollen overlap the
    perimeter wall by ~10 mm). Push every piece out of static geometry, horizontally."""
    import mujoco
    pieces = meta["pieces"]
    bodies = "".join(
        f'<body pos="{f(p["pos"])}"><freejoint/><geom type="sphere" size="{meta[p["kind"]]["radius"]}"/></body>' for p in pieces)
    xml = ('<mujoco><default><default class="vis"><geom contype="0" conaffinity="0"/></default>'
           '<default class="col"/><default class="both"/></default>'
           f'<asset>{"".join(assets)}</asset><worldbody>{"".join(FLOOR_XML)}{"".join(static_xml)}{bodies}</worldbody></mujoco>')
    tmp = OUT / "_piece_check.xml"; tmp.write_text(xml)
    m = mujoco.MjModel.from_xml_path(str(tmp)); tmp.unlink()
    d = mujoco.MjData(m)
    pos = np.array([p["pos"] for p in pieces], float)
    fixes = {}
    for _ in range(20):
        d.qpos[:] = np.hstack([np.hstack([p, [1, 0, 0, 0]]) for p in pos])
        mujoco.mj_forward(m, d)
        moved = False
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if c.dist >= -2e-4 or (b1 > 0) == (b2 > 0):
                continue
            i = (b2 if b1 == 0 else b1) - 1
            normal = np.array(c.frame[:3]) * (1 if b1 == 0 else -1)   # from static geom toward the piece
            delta = normal * (-c.dist + 5e-4); delta[2] = 0
            pos[i] += delta
            fx = fixes.setdefault(pieces[i]["name"], dict(piece=pieces[i]["name"], into=m.geom(c.geom1 if b1 == 0 else c.geom2).name, moved_m=0.0))
            fx["moved_m"] = round(fx["moved_m"] + float(np.linalg.norm(delta)), 4)
            moved = True
        if not moved:
            break
    for p, q in zip(pieces, pos):
        p["pos"] = q.round(5).tolist()
    return list(fixes.values())


def main():
    MESH.mkdir(parents=True, exist_ok=True)
    for old in MESH.glob("*.stl"):
        old.unlink()
    parts, geoms = load("field")
    used_mesh, assets = set(), []

    def mesh_asset(gi, verts=None, faces=None, tag=None):
        name = f"field_g{gi}" + (f"_{tag}" if tag else "")
        if name not in used_mesh:
            v, fc = geoms[gi] if verts is None else (verts, faces)
            trimesh.Trimesh(v, fc, process=False).export(MESH / f"{name}.stl")
            assets.append(f'<mesh name="{name}" file="meshes/field/{name}.stl"/>')
            used_mesh.add(name)
        return name

    static, hive_geoms, pieces = [], {"red": [], "blue": []}, []
    meta = {"pivot_z": PIVOT_Z, "hives": {}, "flowers": {}, "zones": {}, "pieces": []}
    flower_rings = {}
    cells = {}   # (color, end) -> list of local rim centres
    names = {}

    def uname(n):
        k = names.get(n, 0); names[n] = k + 1
        return (n if k == 0 else f"{n}_{k}").replace(" ", "_")

    for p in parts:
        n, grp = p.name, p.group
        rgba = p.color
        # ---------------- game pieces
        if grp == "Game pieces" or "initial pollen" in n or "initial nectar" in n:
            c = p.R @ p.local_center + p.t
            kind = "pollen" if p.local_size[0] < 0.08 else "nectar"
            color = "red" if n.startswith("red") and kind == "nectar" else "blue" if n.startswith("blue") and kind == "nectar" else "yellow"
            meta["pieces"].append(dict(name=uname(n), kind=kind, color=color, pos=c.round(5).tolist(), source=n))
            continue
        # ---------------- hives (moved into neutral local frame)
        hive = "red" if grp == "Red hive" else "blue" if grp == "Blue hive" else None
        if hive:
            piv = np.array([HIVE_X[hive], 0, PIVOT_Z])
            Ri = rx(-HIVE_TILT[hive])
            R, t = Ri @ p.R, Ri @ (p.t - piv)
            end = 1 if " cell 1 " in n else -1
            if "rim edge" in n:
                cells.setdefault((hive, end), []).append(R @ p.local_center + t)
            hive_geoms[hive].append((uname(n), n, R, t, p, end))
            continue
        # ---------------- static field
        R, t = p.R, p.t
        nm = uname(n)
        if grp == "Floor":
            static.append(box_geom(nm, R, t, p, "vis", rgba))
            continue
        if grp in ("Markings",) or "boundary" in n or "outer edge" in n:
            a = box_geom(nm, R, t, p, "vis", rgba); a["pos"] = f(R @ p.local_center + t + [0, 0, 0.0004])
            static.append(a)
            if "garden" in n:
                meta["zones"][f"{n.split()[0]}_garden"] = dict(center=(R @ p.local_center + t).tolist(), size=(np.abs(R) @ p.local_size).tolist())
            if "loading" in n:
                meta["zones"].setdefault(f"{n.split()[0]}_loading_tapes", []).append(dict(center=(R @ p.local_center + t).tolist(), size=(np.abs(R) @ p.local_size).tolist()))
            continue
        if "ring" in n and n.startswith("Flower"):
            static.append(mesh_geom(nm + "_vis", R, t, mesh_asset(p.g), "vis", rgba))
            r_in = 0.0362 if "bottom" in n else None   # bottom ring ID 2.79in < pollen: widened 2 mm so staged pollen do not start penetrating
            if r_in is None:
                v = geoms[p.g][0]; r_in = float(np.hypot(*(v[:, :2] - v[:, :2].mean(0)).T).min())
            static += ring_segments(nm, R, t, p, "col", r_in=r_in)
            fid = n.split()[1]
            flower_rings.setdefault(fid, {})[n.split()[2]] = dict(center=(R @ p.local_center + t).tolist(), r_in=r_in)
            continue
        if p.is_box:
            thin = "panel" in n and grp in ("Perimeter", "Hive frame")
            if thin:
                c = R @ p.local_center + t
                out = np.array([c[0], c[1], 0.0]) if grp == "Perimeter" else None
                static.append(box_geom(nm + "_vis", R, t, p, "vis", rgba))
                if out is not None:
                    static.append(box_geom(nm, R, t, p, "col", thicken=out))
                else:   # free-standing sign: grow symmetrically
                    a = box_geom(nm, R, t, p, "col"); s = p.local_size.copy(); s[np.argmin(s)] = THICK; a["size"] = f(s / 2)
                    static.append(a)
            else:
                static.append(box_geom(nm, R, t, p, "both", rgba))
        else:
            static.append(mesh_geom(nm, R, t, mesh_asset(p.g), "both", rgba))

    # ---------------- hive bodies
    hive_xml = {}
    for hive, items in hive_geoms.items():
        cen = {e: np.mean(cells[(hive, e)], axis=0) for e in (-1, 1)}
        gl = []
        mass, mom = 0.0, np.zeros(3)
        for nm, n, R, t, p, end in items:
            rgba = p.color
            dens = 1200 if ("skin" in n or "carrier" in n) else 2700
            vol = float(np.prod(p.local_size)) * (0.25 if "damper" in n else 1.0)
            m = dens * vol; mass += m; mom += m * (R @ p.local_center + t)
            if "skin" in n:
                gl.append(xml_geom({**(box_geom(nm + "_vis", R, t, p, "vis", rgba) if p.is_box else mesh_geom(nm + "_vis", R, t, mesh_asset(p.g), "vis", rgba)), "mass": "0"}))
                outward = (R @ p.local_center + t) - cen[end]
                if p.is_box:
                    gl.append(xml_geom({**box_geom(nm, R, t, p, "col", thicken=outward), "mass": "0"}))
                else:   # pentagonal back: extrude the hull outward
                    v = geoms[p.g][0]; k = int(np.argmin(p.local_size))
                    d = np.zeros(3); d[k] = 1.0
                    if (R @ d) @ outward < 0:
                        d = -d
                    v2 = np.vstack([v, v + d * (THICK - p.local_size[k])])
                    h = trimesh.Trimesh(v2, process=True).convex_hull
                    gl.append(xml_geom({**mesh_geom(nm, R, t, mesh_asset(p.g, h.vertices, h.faces, tag=f"{hive}{end}"), "col"), "mass": "0"}))
            elif p.is_box:
                gl.append(xml_geom({**box_geom(nm, R, t, p, "both", rgba), "mass": "0"}))
            else:
                gl.append(xml_geom({**mesh_geom(nm, R, t, mesh_asset(p.g), "both", rgba), "mass": "0"}))
        # The structure's own centre of mass sits ~0.14 m above the pivot, which would hold the hive
        # against either stop with ~4 N m of gravity. The real hive tips with a few pieces, so it is
        # ballasted close to neutral (ballast is not in the CAD): put the COM on the pivot axis and let
        # game.py's detent provide the bi-stable hold.
        meta_com_raw = (mom / mass).tolist()
        com = np.array([0.0, 0.0, 0.0])
        # inertia: treat the two cells as point masses at their centroids plus the arm
        I = sum((mass / 2) * (np.dot(c - com, c - com) * np.eye(3) - np.outer(c - com, c - com)) for c in cen.values()) + np.eye(3) * 0.01
        piv = [HIVE_X[hive], 0, PIVOT_Z]
        hive_xml[hive] = f'''
    <body name="{hive}_hive" pos="{f(piv)}">
      <joint name="{hive}_hive" type="hinge" axis="1 0 0" range="-30 30" damping="0.15" armature="0.02" solreflimit="0.02 1.2"/>
      <inertial pos="{f(com)}" mass="{mass:.4f}" diaginertia="{f(np.maximum(np.diag(I), 1e-3))}"/>
      {"".join(gl)}
    </body>'''
        # cell interior box (neutral frame) and mouth from the rim edges
        meta["hives"][hive] = dict(pivot=piv, tilt0_deg=HIVE_TILT[hive], mass=mass, cad_com=meta_com_raw,
                                   com_note="COM moved to the pivot (unmodelled ballast)", cells={})
        for e in (-1, 1):
            rims = [(R, t, p) for nm, n, R, t, p, end in items if end == e and "rim edge" in n]
            pts = np.vstack([geoms[p.g][0] @ R.T + t for R, t, p in rims])
            lo, hi = pts.min(0), pts.max(0)
            mouth_y = hi[1] if e > 0 else lo[1]
            meta["hives"][hive]["cells"][str(e)] = dict(lo=lo.tolist(), hi=hi.tolist(),
                                                        mouth=[0.0, float(mouth_y), float((lo[2] + hi[2]) / 2)])

    for fid, rings in flower_rings.items():
        meta["flowers"][fid] = rings

    meta["pollen"] = dict(radius=POLLEN_R, mass=POLLEN_KG)
    meta["nectar"] = dict(radius=NECTAR_R, mass=NECTAR_KG)
    meta["field_half"] = FLOOR_HALF
    static_xml = ["    " + xml_geom(a) for a in static]
    meta["corrections"] = resolve_penetrations(meta, assets, static_xml, hive_xml)
    piece_xml = []
    for pc in meta["pieces"]:
        cls = "pollen" if pc["kind"] == "pollen" else f"nectar_{pc['color']}"
        piece_xml.append(f'<body name="{pc["name"]}" pos="{f(pc["pos"])}"><freejoint/><geom class="{cls}"/></body>')

    xml = "\n".join([
        "<mujocoinclude>",
        "  <!-- Generated by tools/build_field.py from cad/BIOBUZZ_CAD/field.json. Do not edit. -->",
        "  <asset>", *["    " + a for a in assets], "  </asset>",
        "  <worldbody>",
        *FLOOR_XML,
        *static_xml,
        *hive_xml.values(),
        *["    " + x for x in piece_xml],
        "  </worldbody>",
        '  <contact><exclude body1="world" body2="red_hive"/><exclude body1="world" body2="blue_hive"/></contact>',
        "</mujocoinclude>", ""])
    (OUT / "field.xml").write_text(xml)
    (OUT / "field_meta.json").write_text(json.dumps(meta, indent=1))
    print(f"field.xml: {len(static)} static geoms, hives {[len(v) for v in hive_geoms.values()]}, "
          f"{len(meta['pieces'])} pieces ({sum(p['kind']=='pollen' for p in meta['pieces'])} pollen), "
          f"hive mass {[round(h['mass'], 2) for h in meta['hives'].values()]} kg, {len(used_mesh)} meshes")


if __name__ == "__main__":
    main()
