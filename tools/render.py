"""Offscreen render of the world after N seconds of a match. Usage: render.py OUT.png [--robot rev|andymark|gobilda] [--t 1.5] [--collision] [--lookat x y z --dist D --az A --el E]"""
import argparse, os, pathlib, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
from PIL import Image
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from frc_sim.model import load_model
from frc_sim.game import Game
from frc_sim.match import Match

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("--t", type=float, default=0.3); ap.add_argument("--collision", action="store_true")
ap.add_argument("--robot", default="rev")
ap.add_argument("--lookat", type=float, nargs=3, default=(0, 0, 0.5)); ap.add_argument("--dist", type=float, default=5.5)
ap.add_argument("--az", type=float, default=90); ap.add_argument("--el", type=float, default=-35)
ap.add_argument("--w", type=int, default=1400); ap.add_argument("--h", type=int, default=900)
a = ap.parse_args()
m = load_model(design=a.robot); d = mujoco.MjData(m); g = Game(m, d); mt = Match(g); mt.begin()
while d.time < a.t:
    g.cmd = mt.update(None); g.step()
r = mujoco.Renderer(m, a.h, a.w)
opt = mujoco.MjvOption()
if a.collision:
    opt.geomgroup[:] = 0; opt.geomgroup[3] = 1
cam = mujoco.MjvCamera(); cam.lookat[:] = a.lookat; cam.distance, cam.azimuth, cam.elevation = a.dist, a.az, a.el
r.update_scene(d, camera=cam, scene_option=opt)
Image.fromarray(r.render()).save(a.out); print("wrote", a.out)
