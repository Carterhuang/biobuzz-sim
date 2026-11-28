"""Export the visual scene of the compiled MuJoCo model for the browser client.

web/static/scene_<design>.json : bodies and geoms (type, size, local pose, colour, mesh index), one per robot design
web/static/scene_<design>.bin  : mesh data, float32 vertices then uint32 faces per mesh (offsets in the .json)

Poses come from the compiled model, so meshes (which MuJoCo re-centres) line up exactly.
"""
import json, pathlib, sys
import numpy as np
import mujoco
import fast_simplification

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from frc_sim.model import load_model
from frc_sim.designs import DESIGNS

OUT = ROOT / "web/static"
MAX_FACES = 40000
TYPES = {int(mujoco.mjtGeom.mjGEOM_BOX): "box", int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
         int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder", int(mujoco.mjtGeom.mjGEOM_MESH): "mesh"}


def main(key):
    OUT.mkdir(parents=True, exist_ok=True)
    m = load_model(design=key)
    blob, meshes, mesh_index = bytearray(), [], {}
    geoms = []
    for i in range(m.ngeom):
        if m.geom_group[i] not in (0, 1, 2) or m.geom_rgba[i][3] <= 0 or int(m.geom_type[i]) not in TYPES:
            continue
        g = dict(body=int(m.geom_bodyid[i]), type=TYPES[int(m.geom_type[i])], size=m.geom_size[i].round(6).tolist(),
                 pos=m.geom_pos[i].round(6).tolist(), quat=m.geom_quat[i].round(6).tolist(),
                 rgba=m.geom_rgba[i].round(3).tolist())
        if g["type"] == "mesh":
            k = int(m.geom_dataid[i])
            if k not in mesh_index:
                va, vn = m.mesh_vertadr[k], m.mesh_vertnum[k]
                fa, fn = m.mesh_faceadr[k], m.mesh_facenum[k]
                v = m.mesh_vert[va:va + vn].astype(np.float32)
                f = m.mesh_face[fa:fa + fn].astype(np.uint32)
                if fn > MAX_FACES:
                    v2, f2 = fast_simplification.simplify(v, f, 1 - MAX_FACES / fn)
                    v, f = v2.astype(np.float32), f2.astype(np.uint32)
                off = len(blob)
                blob += v.tobytes(); blob += f.tobytes()
                mesh_index[k] = len(meshes)
                meshes.append(dict(name=m.mesh(k).name, offset=off, nvert=int(len(v)), nface=int(len(f))))
            g["mesh"] = mesh_index[k]
        geoms.append(g)
    bodies = [dict(id=b, name=m.body(b).name) for b in range(m.nbody)]
    scene = dict(bodies=bodies, geoms=geoms, meshes=meshes,
                 pieces=[b for b in range(m.nbody) if m.body(b).name.startswith(("red_", "blue_", "Flower")) and m.body_jntnum[b] == 1])
    (OUT / f"scene_{key}.json").write_text(json.dumps(scene, separators=(",", ":")))
    (OUT / f"scene_{key}.bin").write_bytes(bytes(blob))
    print(f"{key}: {m.nbody} bodies, {len(geoms)} geoms, {len(meshes)} meshes, scene.bin {len(blob) / 1e6:.1f} MB")


if __name__ == "__main__":
    for k in (sys.argv[1:] or DESIGNS):
        main(k)
    for old in ("scene.json", "scene.bin"):      # single-robot export from before the design picker
        (OUT / old).unlink(missing_ok=True)
