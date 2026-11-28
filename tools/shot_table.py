"""Shot tables for the launchers: what it takes to drop a POLLEN into the upward CELL mouth.

    .venv/bin/python tools/shot_table.py [rev|andymark|gobilda|all] [--calibrate]

Each candidate shot is flown in MuJoCo with the match world's POLLEN mass/size, air density, drag and
Magnus model. Distance = horizontal distance from the launch exit to the aim point (mouth centre, 8 cm
inside); the ball must pass the aim height on the way down.

flywheel designs -> <design shot_table.json>: distance (m) -> flywheel rad/s (auto-range).
catapult design  -> prints where its fixed exit speed lands.
--calibrate: for designs whose vendor AUTO fires from the start position (designs.py auto = "shoot_from_wall"),
print the exit speed (catapult) or exit-speed factor (flywheel at the vendor's default speed) that lands that
documented shot in the CELL. Copy the value into designs.py, then rerun without --calibrate.
"""
import json, math, pathlib, sys
import mujoco
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from frc_sim import game
from frc_sim.designs import resolve, DESIGNS
from frc_sim.model import TIMESTEP, load_model

meta = game.META
r, mass = meta["pollen"]["radius"], meta["pollen"]["mass"]
h = "red"
mouth = np.array(meta["hives"][h]["pivot"]) + game.rx(math.radians(meta["hives"][h]["tilt0_deg"])) @ np.array(meta["hives"][h]["cells"]["-1"]["mouth"])

M = mujoco.MjModel.from_xml_string(f'''<mujoco><option timestep="{TIMESTEP}" integrator="implicitfast" density="1.204" viscosity="1.81e-5"/>
<worldbody><body><freejoint/><geom type="sphere" size="{r}" mass="{mass}" fluidshape="ellipsoid" contype="0" conaffinity="0"/></body></worldbody></mujoco>''')
D = mujoco.MjData(M)


def fly(v, elev, spin_factor, dz):
    """Horizontal distance at which a shot at speed v crosses dz (above the exit) on the way down."""
    mujoco.mj_resetData(M, D)
    D.qvel[:3] = (v * math.cos(elev), 0, v * math.sin(elev))
    D.qvel[3:6] = (0, spin_factor * v / r, 0)     # same sense as game.py relative to travel
    prev = D.qpos[:3].copy()
    for _ in range(int(3 / TIMESTEP)):
        mujoco.mj_step(M, D)
        p = D.qpos[:3]
        if D.qvel[2] < 0 and prev[2] >= dz > p[2]:
            a = (prev[2] - dz) / (prev[2] - p[2])
            return float(prev[0] + a * (p[0] - prev[0]))
        prev = p.copy()
    return None


def solve_speed(dist, elev, sf, dz, vmax=20.0):
    lo, hi = 0.5, vmax
    if (fly(hi, elev, sf, dz) or 0) < dist:
        return None
    for _ in range(40):
        mid = (lo + hi) / 2
        x = fly(mid, elev, sf, dz)
        lo, hi = (mid, hi) if (x is None or x < dist) else (lo, mid)
    return hi


def start_shot(key):
    """(distance, exit height, aim error deg) of the shot from the design's start pose, as game.shot_geometry() sees it."""
    m = load_model(design=key); d = mujoco.MjData(m)
    g = game.Game(m, d)
    dist, err, exit_w, tgt = g.shot_geometry()
    return dist, exit_w[2], math.degrees(err)


def main(key, calibrate):
    R = resolve(key)
    L = R["launcher"]
    elev, sf = math.radians(L["elev_deg"]), L["spin_factor"]
    exit_z = L["exit"][2] + 0.001
    dz = mouth[2] - exit_z
    print(f"== {key}: {L['kind']}, exit {exit_z:.3f} m high, {L['elev_deg']:.0f} deg; mouth {dz:.3f} m above the exit")
    if calibrate:
        dist, ez, err = start_shot(key)
        v = solve_speed(dist, elev, sf, mouth[2] - ez)
        print(f"   start-pose shot: {dist:.3f} m to the aim point, aim error {err:+.1f} deg -> exit speed {v:.3f} m/s")
        if L["kind"] == "flywheel":
            w = L["default_rpm"] * 2 * math.pi / 60
            print(f"   at the vendor's {L['default_rpm']:.0f} rpm: exit_speed_factor = {v / (w * L['radius']):.4f}")
        else:
            print(f"   catapult speed = {v:.3f}")
        return
    if L["kind"] == "catapult":
        x = fly(L["speed"], elev, sf, dz)
        print(f"   fixed exit speed {L['speed']} m/s reaches the aim height {x:.2f} m from the exit (on the way down)")
        return
    rows = []
    wmax = L["motor"][1] * 0.97
    for dist in np.arange(0.2, 4.01, 0.1):
        v = solve_speed(dist, elev, sf, dz, vmax=L["exit_speed_factor"] * wmax * L["radius"])
        if v is None:
            break
        w = v / (L["exit_speed_factor"] * L["radius"])
        rows.append([round(float(dist), 3), round(w, 2)])
        print(f"   {dist:4.1f} m  flywheel {w * 60 / 2 / math.pi:5.0f} rpm  exit {v:4.2f} m/s")
    R["shot_table"].write_text(json.dumps(dict(design=key, aim_height_above_exit=dz, elev_deg=L["elev_deg"],
                                               note="horizontal distance (m) -> flywheel rad/s", table=rows), indent=1))
    print("   wrote", R["shot_table"].relative_to(ROOT))


if __name__ == "__main__":
    which = [a for a in sys.argv[1:] if not a.startswith("--")] or ["all"]
    keys = list(DESIGNS) if which == ["all"] else which
    for k in keys:
        main(k, "--calibrate" in sys.argv)
