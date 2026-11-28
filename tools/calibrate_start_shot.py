"""Fire the vendor's documented AUTO shot (from the start pose) in the full match world and count what scores.

    .venv/bin/python tools/calibrate_start_shot.py andymark speed 7 10 0.25
    .venv/bin/python tools/calibrate_start_shot.py gobilda exit_speed_factor 0.40 0.60 0.02

For each value: reset, fire the 4 pre-loads with no shot-to-shot spread, report how many stay in the upward CELL.
"""
import sys, pathlib
import numpy as np, mujoco
ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from frc_sim import game
from frc_sim.game import Game, Command
from frc_sim.model import load_model

key, param, lo, hi, step = sys.argv[1], sys.argv[2], *map(float, sys.argv[3:6])
game.SPREAD_SPEED = game.SPREAD_ANGLE = 0.0
m = load_model(design=key)
for val in np.arange(lo, hi + 1e-9, step):
    d = mujoco.MjData(m)
    g = Game(m, d)
    g.L[param] = float(val)
    g.L["spread_speed"] = 0.0
    h = "red"; end = g.upward_end(h)
    before = int(g.in_cell(h, end).sum())
    g.cmd = Command(shoot=True, auto_range=False, flywheel_rpm=g.L.get("default_rpm", 0))
    t0 = d.time
    while d.time - t0 < 9.0:
        g.step()
    in_cell = int(g.in_cell(h, end).sum()) - before
    print(f"{param}={val:.3f}: shots {g.stats.shots}, +{in_cell} in the upward CELL, tips {len(g.stats.tips[h])}", flush=True)
