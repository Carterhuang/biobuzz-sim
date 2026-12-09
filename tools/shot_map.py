"""Shot maps: where on the field each robot scores from, measured in the full match physics.

    .venv/bin/python tools/shot_map.py [rev|andymark|gobilda|all] [--grid 0.10] [--n 24] [--workers 22]

For every floor spot on a grid, for both states of the red HIVE (upward CELL at the audience end -1 or the
far end +1), the robot is placed there with its rear launcher aimed at the upward CELL (as auto-aim leaves
it), the launcher is set as the driver would set it (flywheel: auto-range from the shot table; catapult:
its one fixed speed), and one POLLEN is fired through the full MuJoCo world: HIVE frame, CELL walls,
FLOWERS, drag and spin. A hit = the POLLEN comes to rest inside the upward CELL.

Each spot gets two hit rates:
  nominal   the robot exactly on the spot, aimed perfectly; only the launcher's own shot-to-shot spread
  realistic plus parking error: position 1-sigma 3 cm, heading uniform within auto-aim's +-2 deg deadband
A 4-shot screen drops spots that miss every time (or where the robot does not fit) before the full count.

Writes sim/analysis/shot_map_<robot>.json.  Plot with tools/plot_shot_map.py.
"""
import argparse, json, math, multiprocessing as mp, os, pathlib, sys, time
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
OUT = ROOT / "sim" / "analysis"

POS_SIGMA, YAW_HALF = 0.03, math.radians(2.0)
SCREEN = 4

_W = {}   # per-process world


def _quat_yaw(yaw):
    return np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])


class World:
    """One match world per process, with save/restore of everything a shot touches."""

    def __init__(self, design, end):
        import mujoco
        from frc_sim.model import load_model
        from frc_sim import game as G
        self.mj, self.G = mujoco, G
        self.m = load_model(design=design)
        self.d = mujoco.MjData(self.m)
        self.g = G.Game(self.m, self.d)
        m, d, g = self.m, self.d, self.g
        self.rq = m.jnt_qposadr[m.body_jntadr[g.robot]]
        self.rv = m.jnt_dofadr[m.body_jntadr[g.robot]]
        self.z0 = float(d.qpos[self.rq + 2])
        self.end = end
        if end != g.upward_end(G.ALLIANCE):            # flip the red HIVE and let its NECTAR settle
            j = g.hive_j[G.ALLIANCE]
            d.qpos[j.qposadr[0]] = end * G.HIVE_STOP
            d.qvel[j.dofadr[0]] = 0
            g.hive_state[G.ALLIANCE] = end
            g.cmd = G.Command(flywheel_rpm=0, auto_range=False)
            for _ in range(1500):
                g.step()
        self.base = self.save()

    def save(self):
        d, g = self.d, self.g
        return dict(qpos=d.qpos.copy(), qvel=d.qvel.copy(), time=d.time, stored=list(g.stored),
                    hive=dict(g.hive_state), shots=g.stats.shots)

    def restore(self, s):
        mj, m, d, g = self.mj, self.m, self.d, self.g
        mj.mj_resetData(m, d)
        d.qpos[:] = s["qpos"]; d.qvel[:] = s["qvel"]; d.time = s["time"]
        for i in range(len(g.pieces)):
            g._set_collide(i, True)
        g.stored = []
        for i in s["stored"]:
            g._store(i)
        g.hive_state = dict(s["hive"])
        g.left_u = g.right_u = 0.0
        g.cat_phase, g.swing_t = 0.0, -1.0
        g.last_shot = g.last_intake = -1.0
        g.stats.shots = s["shots"]
        mj.mj_forward(m, d)

    def place(self, x, y, yaw):
        d = self.d
        d.qpos[self.rq:self.rq + 3] = (x, y, self.z0)
        d.qpos[self.rq + 3:self.rq + 7] = _quat_yaw(yaw)
        d.qvel[self.rv:self.rv + 6] = 0
        self.mj.mj_forward(self.m, d)
        self.g._carry()
        self.mj.mj_forward(self.m, d)

    def aim_yaw(self, x, y):
        """Heading that points the rear launch exit at the target (the exit is off-centre on some robots)."""
        tgt = self.g.target()
        yaw = math.atan2(y - tgt[1], x - tgt[0])           # rear (-X) toward the target
        for _ in range(4):
            self.place(x, y, yaw)
            _, err, _, _ = self.g.shot_geometry()
            yaw += err
        return yaw

    def fits(self, x, y, yaw):
        """Robot placed and allowed to settle 0.3 s: it must stay put, level, and clear of the field."""
        G, g, d = self.G, self.g, self.d
        self.place(x, y, yaw)
        g.cmd = G.Command(flywheel_rpm=0, auto_range=False)
        p0 = d.qpos[self.rq:self.rq + 3].copy()
        for _ in range(300):
            g.step()
        p1 = d.qpos[self.rq:self.rq + 3]
        tilt = 1 - abs(d.xmat[g.robot][8])
        return np.linalg.norm(p1[:2] - p0[:2]) < 0.03 and abs(p1[2] - p0[2]) < 0.01 and tilt < 0.002

    def shoot_once(self, rng):
        """Fire stored[0] from the current state. Returns (hit, outcome)."""
        G, g, d, m = self.G, self.g, self.d, self.m
        g.rng = rng
        g.cmd = G.Command(shoot=True, auto_range=True)
        if g.fly is not None:                                # flywheel already at the auto-range speed
            d.qvel[g.fly.dofadr[0]] = g.flywheel_target()
        else:
            g.cat_phase = 1.0 - 2 * m.opt.timestep / g.L["cycle"]
        n0 = g.stats.shots
        for _ in range(400):
            g.step()
            if g.stats.shots > n0:
                break
        else:
            return False, "no release"
        g.cmd = G.Command(flywheel_rpm=0, auto_range=False)
        b = g.last_released
        vadr = g.vadr[b]
        still = 0
        for k in range(3500):
            g.step()
            v = np.linalg.norm(d.qvel[vadr:vadr + 3])
            z = g.piece_pos()[b][2]
            if z < 0.2 and k > 200:
                return False, "floor"
            still = still + 1 if v < 0.05 else 0
            if still > 150:
                break
        hit = bool(g.in_cell(G.ALLIANCE, self.end)[b])
        return hit, "cell" if hit else "rest elsewhere"


def _init(design, end):
    os.environ.setdefault("MUJOCO_GL", "egl")
    _W["w"] = World(design, end)


def _spot(args):
    x, y, n, seed = args
    w = _W["w"]
    G = w.G
    w.restore(w.base)
    yaw = w.aim_yaw(x, y)
    w.restore(w.base)
    if not w.fits(x, y, yaw):
        return dict(x=x, y=y, fits=False)
    placed = w.save()
    dist = w.g.shot_geometry()[0]
    rng = np.random.default_rng(seed)

    def run(k, noisy):
        hits = 0
        for _ in range(k):
            w.restore(placed)
            if noisy:
                dx, dy = rng.normal(0, POS_SIGMA, 2)
                w.place(x + dx, y + dy, yaw + rng.uniform(-YAW_HALF, YAW_HALF))
            hits += w.shoot_once(np.random.default_rng(rng.integers(1 << 30)))[0]
        return hits

    h0 = run(SCREEN, False)
    out = dict(x=x, y=y, fits=True, yaw=round(yaw, 4), dist=round(dist, 3), screen=h0)
    if h0 == 0:
        out.update(nominal=0.0, realistic=0.0, n=SCREEN, screened_out=True)
        return out
    hn = h0 + run(n - SCREEN, False)
    hr = run(n, True)
    out.update(nominal=hn / n, realistic=hr / n, n=n)
    return out


def main():
    from frc_sim.designs import DESIGNS
    ap = argparse.ArgumentParser()
    ap.add_argument("robot", nargs="?", default="all")
    ap.add_argument("--grid", type=float, default=0.10)
    ap.add_argument("--n", type=int, default=24)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--ends", default="-1,1")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    keys = list(DESIGNS) if a.robot == "all" else [a.robot]
    half = 1.83 - 0.20
    xs = np.round(np.arange(-half, half + 1e-9, a.grid), 3)
    for key in keys:
        res = dict(robot=key, label=DESIGNS[key]["label"], grid=a.grid, n=a.n, pos_sigma=POS_SIGMA,
                   yaw_half_deg=math.degrees(YAW_HALF), ends={})
        for end in (int(e) for e in a.ends.split(",")):
            t0 = time.time()
            jobs = [(float(x), float(y), a.n, 1000 * i + 7) for i, (x, y) in enumerate((x, y) for x in xs for y in xs)]
            _init(key, end)                  # built once here; the forked workers inherit it
            ctx = mp.get_context("fork")
            with ctx.Pool(a.workers) as pool:
                spots = pool.map(_spot, jobs, chunksize=2)
            res["ends"][str(end)] = spots
            good = sorted((s for s in spots if s.get("realistic", 0) > 0), key=lambda s: -s["realistic"])
            print(f"{key} end {end:+d}: {len(spots)} spots, {sum(s['fits'] for s in spots)} fit, "
                  f"{len(good)} score; best realistic "
                  + ", ".join(f"({s['x']:+.2f},{s['y']:+.2f}) {100 * s['realistic']:.0f}%/{100 * s['nominal']:.0f}%" for s in good[:3])
                  + f"  [{time.time() - t0:.0f}s]", flush=True)
        (OUT / f"shot_map_{key}.json").write_text(json.dumps(res))
        print("wrote", (OUT / f"shot_map_{key}.json").relative_to(ROOT), flush=True)


if __name__ == "__main__":
    main()
