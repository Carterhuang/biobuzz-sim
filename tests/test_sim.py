"""Headless physics/rules checks. Run: .venv/bin/python tests/test_sim.py"""
import math, pathlib, sys
import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from frc_sim.model import load_model
from frc_sim.designs import DESIGNS, resolve
from frc_sim.game import Game, META, rx, Command
from frc_sim.match import Match
from frc_sim.demo import DemoDriver
from frc_sim.scenarios import SCENARIOS


def make(pose=None, seed=0, design="rev"):
    m = load_model(design=design, **({"robot_pose": pose} if pose else {}))
    d = mujoco.MjData(m)
    g = Game(m, d)
    g.rng = np.random.default_rng(seed)
    return m, d, g


def run(g, seconds, **cmd):
    g.cmd = Command(**cmd)
    for _ in range(int(seconds / g.m.opt.timestep)):
        g.step()


def test_field_spawns_clean():
    for key in DESIGNS:
        m, d, g = make(design=key)
        mujoco.mj_forward(m, d)
        pen = [c for c in d.contact[:d.ncon] if c.dist < -1e-3]
        assert not pen, f"{key}: {len(pen)} initial penetrations"
        assert g.design_key == key
        assert len(g.pieces) == 56 and (g.kind == "pollen").sum() == 40      # 9.8: 40 POLLEN, 16 NECTAR
        assert len(g.stored) == 4                                            # 10.3.4: 4 pre-loads
        assert [n for n, _, _ in g.robots] == ["robot"] and not g.held           # only the driven robot
        fp = g.design["footprint"]                                           # R101: 18 in sizing cube
        assert max(fp["hi"][0] - fp["lo"][0], fp["hi"][1] - fp["lo"][1]) <= 18 * 0.0254 + 1e-3, key


def test_single_robot_start_is_legal_and_spare_preloads_are_staged():
    for key in DESIGNS:
        m, d, g = make(design=key)
        _, al, b = g.robots[0]                                               # G304: own side, on the wall, not in LZ
        assert d.xpos[b][0] < -0.22 and g.robot_touching_wall(b) and not g.robot_in_loading_zone(al, b), key
    m, d, g = make()
    loose = [i for i, p in enumerate(g.pieces) if "staged preload" in p["source"] and i not in g.stored]
    assert len(loose) == 12                                                  # red 5-8 and blue 1-8 stay staged
    assert all(abs(g.piece_pos()[i][2] - g.radius[i]) < 0.005 for i in loose)   # resting on the tiles
    s = Match(g).score()
    assert s["red"]["result"] == s["blue"]["result"] == "tie" and s["red"]["rp_total"] == s["blue"]["rp_total"] == 1


def test_start_is_at_rest_and_carried_pollen_sits_on_the_launcher_floor():
    for key in DESIGNS:
        m, d, g = make(design=key)
        p0 = g.piece_pos().copy()
        run(g, 1.0)
        moved = np.linalg.norm(g.piece_pos() - p0, axis=1)
        assert moved.max() < 0.01, f"{key}: {g.pieces[int(moved.argmax())]['name']} moved {moved.max():.3f} m at the start"
        gid = np.zeros(1, np.int32)
        for i in g.stored + g.held:
            p = g.piece_pos()[i].copy(); p[2] -= g.radius[i] + 1e-4
            gap = mujoco.mj_ray(m, d, p, np.array([0, 0, -1.0]), None, 1, g.pid[i], gid)
            assert 0 <= gap < 0.005 and m.geom_bodyid[gid[0]] != 0, f"{key}: {g.pieces[i]['name']} floats {gap:.3f} m"


def test_scoring_scenarios():
    expect = {"tip": 20, "launch": 6, "flower": 5, "garden": 2, "leavepark": 13}   # minimum red gain
    runs = [(k, "rev") for k in SCENARIOS] + [("launch", "andymark"), ("launch", "gobilda"), ("leavepark", "andymark")]
    for key, design in runs:
        cls = SCENARIOS[key]
        m, d, g = make(design=design)
        mt = Match(g)
        before = mt.score()
        sc = cls(g, mt)
        while not sc.done and d.time < 60:
            g.cmd = sc.update(); g.step()
        after = mt.score()
        gain = after["red"]["total"] - before["red"]["total"]
        print(f"{design} {key}: red {before['red']['total']} -> {after['red']['total']}, blue {after['blue']['total']}")
        assert sc.done
        if key == "flower":    # blue takes ownership; red keeps only the bottom-NECTAR bonus
            assert after["red"]["bottom_nectar_bonus"] == 5 and after["blue"]["flower_points"] >= 10
        else:
            assert gain >= (expect[key] - 6 if key == "tip" else expect[key]) and after["blue"]["total"] == 10, key


def test_drive_speed_and_turn():
    for key in DESIGNS:
        R = resolve(key)
        m, d, g = make(pose=(-1.15, -0.9, math.pi / 2), design=key)
        run(g, 0.2); run(g, 1.0, forward=1.0)
        v, _ = g.robot_vel()
        stall, free_motor = R["drive"]["bare"]
        free = free_motor / R["drive"]["ratio"] * list(R["wheels"].values())[0]["radius"]
        print(f"{key}: speed {np.linalg.norm(v[:2]):.2f} m/s (free {free:.2f})", end="  ")
        assert 0.75 * free < np.linalg.norm(v[:2]) < free, key
        m, d, g = make(pose=(-1.15, -0.3, 0.0), design=key)
        run(g, 0.2); run(g, 1.5, turn=0.6)
        _, w = g.robot_vel()
        print(f"yaw rate {math.degrees(w[2]):.0f} deg/s")
        assert math.degrees(w[2]) > 40, key


def test_hive_holds_staged_nectar_and_tips_with_load():
    m, d, g = make()
    run(g, 2.0)
    assert abs(math.degrees(g.hive_angle("red")) + 30) < 1.0, "staged hive should rest on its stop"
    # drop 6 POLLEN into the red upward cell from just above the mouth
    pollen = [i for i in range(len(g.pieces)) if g.kind[i] == "pollen" and i not in g.stored + g.held][:6]
    piv = np.array(META["hives"]["red"]["pivot"])
    mouth_local = np.array(META["hives"]["red"]["cells"]["-1"]["mouth"]) + [0, 0.12, 0.05]
    for k, i in enumerate(pollen):
        w = piv + rx(g.hive_angle("red")) @ (mouth_local + [0.09 * (k % 3 - 1), 0, 0.08 * (k // 3)])
        g._place(i, w)
    run(g, 6.0)
    print("red tips:", g.stats.tips["red"], "angle", round(math.degrees(g.hive_angle("red")), 1))
    assert g.stats.tips["red"] and g.upward_end("red") == 1


def test_auto_scores_leave_tip_park():
    """REV: back off, aim, fire, park. AndyMark/goBILDA: their example AUTOs fire from the start pose, then leave; + PARK."""
    for key in DESIGNS:
        m, d, g = make(design=key)
        mt = Match(g); mt.begin()
        while mt.period() == "AUTO":
            g.cmd = mt.update(None); g.step()
        g.cmd = mt.update(None); g.step()
        s = mt.score()["red"]
        print(f"{key} auto:", {k: s[k] for k in ("leave", "park_auto", "tips_auto", "auto_points")}, "shots", g.stats.shots)
        assert g.stats.shots == 4 and s["leave"] and s["park_auto"] and s["tips_auto"] == 1 and s["auto_points"] == 28, key


def test_full_match():
    m, d, g = make()
    mt = Match(g); mt.begin(); demo = DemoDriver(g, mt)
    while mt.final is None:
        g.cmd = mt.update(demo.command() if mt.period() == "TELEOP" else None)
        g.step()
    s = mt.final
    print("final red:", s["red"]["total"], "blue:", s["blue"]["total"], "| tips", g.stats.tips["red"], "| shots", g.stats.shots,
          "| nectar entered", mt.nectar_entered)
    assert s["red"]["total"] >= 40 and mt.nectar_entered == 5     # seeds 0-4 score 43-63; all reserve NECTAR entered by 60 s left
    assert s["blue"]["total"] == 10                                # untouched blue: 3 NECTAR in cell + 4 GARDEN POLLEN
    r = s["red"]
    print("red RP:", r["rp_total"], {k: r[k] for k in ("result", "rp_result", "rp_swarm", "rp_pollinator1", "rp_pollinator2", "swarm_points")})
    assert r["result"] == "win" and r["rp_result"] == 3 and s["blue"]["rp_total"] == 0
    assert r["rp_pollinator1"] == int(len(g.stats.tips["red"]) >= 4) and r["rp_swarm"] == 0   # one active robot: max 13 < 16


def test_full_match_vendor_bots():
    """The scripted driver with the AndyMark catapult (fixed range: shoots from the wall) and the goBILDA shooter."""
    for key in ("andymark", "gobilda"):
        m, d, g = make(design=key)
        mt = Match(g); mt.begin(); demo = DemoDriver(g, mt)
        while mt.final is None:
            g.cmd = mt.update(demo.command() if mt.period() == "TELEOP" else None)
            g.step()
        s = mt.final
        print(f"{key} final red:", s["red"]["total"], "blue:", s["blue"]["total"], "| tips", g.stats.tips["red"], "| shots", g.stats.shots)
        assert s["red"]["total"] >= 30 and s["red"]["result"] == "win" and mt.nectar_entered == 5 and s["blue"]["total"] == 10, key


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            print("==", name); fn()
    print("all passed")
