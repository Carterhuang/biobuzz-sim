"""Preview a converted STEP assembly: render it with one colour per top-level subassembly (or per regex).
Usage: cad_preview.py <parts_dir> <out.png> [--views iso,top,side,front] [--frame cad|robot --rot R00..R22]"""
import argparse, os, pathlib, sys, colorsys, json
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco, trimesh, fast_simplification
from PIL import Image
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from stepparts import load_step_parts

ap = argparse.ArgumentParser()
ap.add_argument("dir"); ap.add_argument("out"); ap.add_argument("--rot", type=float, nargs=9, default=None)
ap.add_argument("--level", type=int, default=1); ap.add_argument("--highlight", default=None)
ap.add_argument("--views", default="iso,iso2,top,side")
a = ap.parse_args()
parts, geoms, _ = load_step_parts(a.dir)
R = np.array(a.rot).reshape(3, 3) if a.rot else np.eye(3)
groups = {}
import re
for p in parts:
    key = p.path.split("/")[a.level] if p.path.count("/") >= a.level else p.name
    if a.highlight:
        key = "HL" if re.search(a.highlight, p.path + "/" + p.name, re.I) else "rest"
    V = p.world_vertices(geoms) @ R.T
    groups.setdefault(key, []).append(trimesh.Trimesh(V, geoms[p.g][1], process=False))
lo = np.min([np.vstack([m.vertices for m in ms]).min(0) for ms in groups.values()], 0)
hi = np.max([np.vstack([m.vertices for m in ms]).max(0) for ms in groups.values()], 0)
ctr = (lo + hi) / 2
tmp = pathlib.Path(a.out).with_suffix(".d"); tmp.mkdir(exist_ok=True)
assets, gs, legend = [], [], []
for k, (name, ms) in enumerate(sorted(groups.items())):
    mesh = trimesh.util.concatenate(ms)
    if name == "rest":
        rgb = (0.75, 0.75, 0.75)
    elif name == "HL":
        rgb = (1, 0.1, 0.1)
    else:
        rgb = colorsys.hsv_to_rgb(k / max(1, len(groups)), 0.75, 0.95)
    v, f = mesh.vertices, mesh.faces
    for c in range(0, len(f), 190000):
        fc = f[c:c + 190000]
        used = np.unique(fc); remap = np.full(len(v), -1); remap[used] = np.arange(len(used))
        trimesh.Trimesh(v[used] - ctr, remap[fc], process=False).export(tmp / f"g{k}_{c}.stl")
        assets.append(f'<mesh name="g{k}_{c}" file="{tmp}/g{k}_{c}.stl"/>')
        gs.append(f'<geom type="mesh" mesh="g{k}_{c}" rgba="{rgb[0]} {rgb[1]} {rgb[2]} 1"/>')
    legend.append((name, rgb))
xml = f'''<mujoco><visual><global offwidth="1600" offheight="1000"/><headlight ambient="0.5 0.5 0.5" diffuse="0.5 0.5 0.5"/></visual>
<asset>{''.join(assets)}</asset><worldbody>{''.join(gs)}
<geom type="cylinder" size="0.003 0.06" pos="0.06 0 0" euler="0 90 0" rgba="1 0 0 1"/>
<geom type="cylinder" size="0.003 0.06" pos="0 0.06 0" euler="90 0 0" rgba="0 1 0 1"/>
<geom type="cylinder" size="0.003 0.06" pos="0 0 0.06" rgba="0 0 1 1"/></worldbody></mujoco>'''
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
r = mujoco.Renderer(m, 500, 700)
views = dict(iso=(135, -30), iso2=(-45, -30), top=(90, -89.9), side=(90, 0), front=(0, 0), back=(180, 0), side2=(-90, 0))
ims = []
for v in a.views.split(","):
    cam = mujoco.MjvCamera(); cam.lookat[:] = 0; cam.distance = 1.05 * np.linalg.norm(hi - lo)
    cam.azimuth, cam.elevation = views[v]
    r.update_scene(d, camera=cam); ims.append(r.render())
img = np.concatenate([np.concatenate(ims[i:i + 2], 1) for i in range(0, len(ims), 2)], 0) if len(ims) > 1 else ims[0]
Image.fromarray(img).save(a.out)
print("bbox", (lo).round(3), (hi).round(3), "centre", ctr.round(3))
for n, c in legend: print(f"  {n}: {tuple(round(x, 2) for x in c)}")
print("views", a.views, "(axes: red X, green Y, blue Z at the bbox centre)")
