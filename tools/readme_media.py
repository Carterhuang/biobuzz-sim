"""Images for the README, rendered offscreen from the simulation itself.

    .venv/bin/python tools/readme_media.py [--only field|robots|launch]

Writes docs/img/field.png, docs/img/robot_<design>.png and docs/img/launch_<design>.gif
(the web page's "Launch" scoring demo for each robot: fire the 4 pre-loads and tip the HIVE).
"""
import argparse, os, pathlib, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from frc_sim.model import load_model
from frc_sim.designs import DESIGNS
from frc_sim.game import Game, ALLIANCE, META
from frc_sim.match import Match
from frc_sim.scenarios import SCENARIOS

OUT = ROOT / "docs" / "img"
FONT = None
for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"):
    if os.path.exists(f):
        FONT = f
        break


def world(key):
    m = load_model(design=key); d = mujoco.MjData(m)
    g = Game(m, d); mt = Match(g)
    for _ in range(200):          # settle, as the web server does before a scene
        g.step()
    return m, d, g, mt


def camera(lookat, dist, az, el):
    c = mujoco.MjvCamera(); c.lookat[:] = lookat; c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def snap(r, d, cam):
    r.update_scene(d, camera=cam)
    return Image.fromarray(r.render())


def label(img, text, size=22):
    font = ImageFont.truetype(FONT, size) if FONT else ImageFont.load_default()
    dr = ImageDraw.Draw(img, "RGBA")
    dr.rectangle([0, img.height - size - 16, img.width, img.height], fill=(0, 0, 0, 150))
    dr.text((12, img.height - size - 9), text, fill=(255, 255, 255, 255), font=font)
    return img


def field():
    m, d, g, mt = world("rev")
    r = mujoco.Renderer(m, 720, 1280)
    snap(r, d, camera((0, 0, 0.35), 5.2, 90, -32)).save(OUT / "field.png")
    print("wrote field.png")


def robots():
    for k in DESIGNS:
        m, d, g, mt = world(k)
        r = mujoco.Renderer(m, 600, 800)
        p = d.xpos[g.robot].copy(); p[2] = 0.17
        snap(r, d, camera(p, 1.0, -125, -24)).save(OUT / f"robot_{k}.png")
        print("wrote", f"robot_{k}.png")


def launch(fps=12, w=720, h=405):
    for k in DESIGNS:
        m, d, g, mt = world(k)
        sc = SCENARIOS["launch"](g, mt)
        r = mujoco.Renderer(m, h, w)
        hive = np.array(META["hives"][ALLIANCE]["pivot"])
        look = (hive + d.xpos[g.robot]) / 2; look[2] = 0.55
        cam = camera(look, 2.4, 10, -14)
        frames, every, t_tip = [], int(round(1 / fps / m.opt.timestep)), None
        t0 = d.time
        for i in range(int(16 / m.opt.timestep)):
            g.cmd = sc.update(); g.step()
            if g.stats.tips[ALLIANCE] and t_tip is None:
                t_tip = d.time
            if i % every == 0:
                frames.append(label(snap(r, d, cam), f"{DESIGNS[k]['label']}   ·   red {mt.score()['red']['total']}"))
            if (t_tip is not None and d.time > t_tip + 2.5) or (d.time - t0 > 15):
                break
        frames = [f.convert("P", palette=Image.ADAPTIVE, colors=256) for f in frames]
        frames[0].save(OUT / f"launch_{k}.gif", save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0, optimize=True)
        sz = (OUT / f"launch_{k}.gif").stat().st_size / 1e6
        print(f"wrote launch_{k}.gif: {len(frames)} frames, {sz:.1f} MB, tip {'yes' if t_tip else 'NO'}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--only", choices=["field", "robots", "launch"])
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    for name, fn in (("field", field), ("robots", robots), ("launch", launch)):
        if a.only in (None, name):
            fn()
