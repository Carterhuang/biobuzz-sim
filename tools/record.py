"""Record a scripted demo match offscreen. Usage: record.py OUT.webm|OUT.mp4 [--seconds 158] [--cam chase|field]
WebM (VP9) plays on stock Ubuntu; MP4 uses H.264."""
import argparse, math, os, pathlib, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import imageio.v2 as imageio
import mujoco
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from frc_sim.model import load_model
from frc_sim.game import Game
from frc_sim.match import Match, END_S
from frc_sim.demo import DemoDriver

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("--seconds", type=float, default=END_S)
ap.add_argument("--fps", type=int, default=30); ap.add_argument("--cam", default="chase", choices=["chase", "field"])
ap.add_argument("--w", type=int, default=1280); ap.add_argument("--h", type=int, default=720)
a = ap.parse_args()
m = load_model(); d = mujoco.MjData(m); g = Game(m, d); mt = Match(g); mt.begin(); demo = DemoDriver(g, mt)
r = mujoco.Renderer(m, a.h, a.w); cam = mujoco.MjvCamera()
if a.out.endswith(".webm"):
    writer = imageio.get_writer(a.out, fps=a.fps, codec="libvpx-vp9", macro_block_size=8,
                                output_params=["-crf", "34", "-b:v", "0", "-row-mt", "1", "-cpu-used", "4"])
else:
    writer = imageio.get_writer(a.out, fps=a.fps, codec="libx264", quality=7, macro_block_size=8)
spf = round(1 / a.fps / m.opt.timestep)
az = None
for fno in range(int(a.seconds * a.fps)):
    for _ in range(spf):
        g.cmd = mt.update(demo.command() if mt.period() == "TELEOP" else None)
        g.step()
    p, R = g.robot_frame()
    if a.cam == "chase":
        target = math.degrees(math.atan2(R[1, 0], R[0, 0])) + 180
        az = target if az is None else az + ((target - az + 180) % 360 - 180) * 0.06
        cam.lookat[:] = p + [0, 0, 0.45]; cam.distance, cam.azimuth, cam.elevation = 2.3, az, -30
    else:
        cam.lookat[:] = (0, 0, 0.4); cam.distance, cam.azimuth, cam.elevation = 6.6, 90, -50
    r.update_scene(d, camera=cam)
    writer.append_data(r.render())
    if fno % (a.fps * 15) == 0:
        sc = mt.score()
        print(f"t={mt.elapsed:5.1f} {mt.period():10s} red {sc['red']['total']:3d} blue {sc['blue']['total']:3d} shots {g.stats.shots}", flush=True)
writer.close()
print("wrote", a.out)
