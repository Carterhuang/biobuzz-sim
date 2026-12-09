"""Macro-action TELEOP driver: the scripted driver's driving, collecting and shooting, but the decisions
(how many POLLEN to collect, where to shoot from, when to park) are made by a policy.

Actions (index):
    0..3      COLLECT n = 1..4      collect nearest POLLEN on our side until n are stored
    4..4+S-1  SHOOT k               drive to candidate spot k for the CELL that is up now, aim, fire all
    4+S       PARK                  drive into the red LOADING ZONE and stay

Candidate spots come from the shot maps (tools/shot_map.py -> sim/analysis/shot_map_<robot>.json);
spot 0 is always the scripted driver's own spot, so the policy can do at least what the script does.
"""
import json, math, pathlib
import numpy as np

from .demo import DemoDriver
from .game import Command, CAPACITY, ALLIANCE, LOADING, WALL, META

ROOT = pathlib.Path(__file__).resolve().parents[1]
N_COLLECT = 4
SPOT_NAMES = ["scripted", "most_accurate", "best_cycle", "central"]
LOAD_CENTRE = np.array([-WALL + 0.28, (LOADING[ALLIANCE][0][1] + LOADING[ALLIANCE][1][1]) / 2])
TIMEOUT = dict(collect=25.0, shoot=15.0)
ESCAPES = [(1, 0.0), (1, 0.6), (1, -0.6), (-1, 0.0), (-1, 0.6), (-1, -0.6)]   # (direction rel. to contact, turn)
DECISION_AT = (20.0, 12.0, 7.0)    # s of TELEOP left: a running macro ends here so the policy can choose to park


def candidate_spots(design_key, scripted):
    """{end: [(x, y, wall?) x 4]} from the shot map; falls back to the scripted spot if there is no map.
    scripted(end) -> (xy, yaw) is the scripted driver's own spot (catapult: against the wall)."""
    path = ROOT / "sim" / "analysis" / f"shot_map_{design_key}.json"
    spots = {}
    for end in (-1, 1):
        xy, _ = scripted(end)
        out = [(float(xy[0]), float(xy[1]), True)]
        if path.exists():
            ss = [s for s in json.load(open(path))["ends"][str(end)] if s.get("realistic", 0) > 0 and s["x"] < 0.2]
            if ss:
                to_load = lambda s: math.hypot(s["x"] - LOAD_CENTRE[0], s["y"] - LOAD_CENTRE[1])
                acc = max(ss, key=lambda s: (round(s["realistic"], 2), s["nominal"], -to_load(s)))
                cyc = max(ss, key=lambda s: s["realistic"] / (2 * to_load(s) + 6.0))
                cen = max((s for s in ss if s["x"] > -0.5) or ss, key=lambda s: (round(s["realistic"], 2), s["nominal"]))
                out += [(acc["x"], acc["y"], False), (cyc["x"], cyc["y"], False), (cen["x"], cen["y"], False)]
        while len(out) < len(SPOT_NAMES):
            out.append(out[0])
        spots[end] = out
    return spots


class MacroDriver(DemoDriver):
    """Runs one macro-action at a time; .done says when the policy must choose the next one."""

    def __init__(self, game, match):
        super().__init__(game, None)       # no match: the parent would force a park in the last 9 s; parking is the policy's call
        self.match = match
        self.spots = candidate_spots(game.design_key, self._scripted_spot)
        self.n_actions = N_COLLECT + len(SPOT_NAMES) + 1
        self.macro, self.arg, self.t_macro, self.done = None, None, 0.0, True
        self.chosen_end = None
        self.t_left_prev = 1e9
        self.escape_from = None
        m = game.m
        self._floor = {i for i in range(m.ngeom) if m.geom(i).name in ("floor_col", "floor")}

    def _scripted_spot(self, end):
        g = self.g
        if g.L["kind"] == "catapult":
            x0, y0, _ = g.design["start"]
            ex = g.design["launcher"]["exit"][1]
            return np.array([x0 if end < 0 else x0 + 2 * ex, end * (abs(y0) - 0.12)]), -math.pi / 2 if end < 0 else math.pi / 2
        from .demo import LANE_X
        return np.array([LANE_X, end * 1.58]), -math.pi / 2 if end < 0 else math.pi / 2

    def obstacle_side(self):
        """Escape direction from the robot's contacts with the field (not the floor, not pieces):
        touching in front -> back up (-1), behind -> drive forward (+1), none -> None."""
        g, m, d = self.g, self.g.m, self.g.d
        xs = []
        for k in range(d.ncon):
            c = d.contact[k]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if c.geom1 in self._floor or c.geom2 in self._floor:
                continue
            if {m.body_rootid[b1], m.body_rootid[b2]} == {g.robot, 0} and 0 in (b1, b2):
                xs.append(g.to_robot(c.pos)[0])
        if not xs:
            return None
        return -1.0 if np.mean(xs) > 0 else 1.0

    def pick_piece(self):
        """Nearest free POLLEN, but keep the current target unless another is clearly (20 cm) closer:
        re-picking every step made the robot dither between two balls at about the same distance."""
        i = super().pick_piece()
        cur = self.target_piece
        if i is None or cur is None or cur == i:
            return i
        g = self.g
        pos = g.piece_pos()
        free = g.kind[cur] == "pollen" and cur not in g.stored and pos[cur, 2] < 0.08 and g.d.time >= self.give_up.get(cur, -1)
        if not free:
            return i
        p, _ = self._pose()
        d_cur, d_new = np.linalg.norm(pos[cur, :2] - p), np.linalg.norm(pos[i, :2] - p)
        return cur if d_cur < d_new + 0.2 else i

    # the parent's state machine asks for the spot; give it the chosen one
    def shoot_spot(self):
        end = self.chosen_end if self.chosen_end is not None else self.g.upward_end(ALLIANCE)
        x, y, _ = self.spots[end][self.arg if self.macro == "shoot" else 0]
        return np.array([x, y]), -math.pi / 2 if end < 0 else math.pi / 2

    def set_action(self, a):
        g = self.g
        self.t_macro, self.done = g.d.time, False
        self.target_piece, self.stage, self.anchor = None, "approach", None
        if a < N_COLLECT:
            self.macro, self.arg, self.state = "collect", a + 1, "collect"
            if len(g.stored) >= self.arg or self.pick_piece() is None:
                self.done = True                      # nothing to do: the policy picks again (small time cost below)
        elif a < N_COLLECT + len(SPOT_NAMES):
            self.macro, self.arg = "shoot", a - N_COLLECT
            self.chosen_end = g.upward_end(ALLIANCE)
            wall = self.spots[self.chosen_end][self.arg][2] and g.L["kind"] == "catapult"
            self.wall_mode = wall
            self.state = "to_shoot"
            if not g.stored:
                self.done = True
        else:
            self.macro, self.arg, self.state = "park", None, "park"

    def command(self):
        g = self.g
        if self.done:
            return Command(auto_range=False, flywheel_rpm=0)
        if g.d.time < self.backoff_until:
            # escape, trying a different move on each repeated attempt: away from the contact side straight,
            # then turning either way, then the other direction (a FLOWER ring caught inside the frame can
            # hold the robot against one of them)
            if self.escape_from is None:
                self.escape_from = self.obstacle_side() or self.escape_dir
            side = self.escape_from
            fwd, turn = ESCAPES[self.escapes % len(ESCAPES)]
            return Command(forward=0.6 * fwd * side, turn=turn, intake=1 if self.state == "collect" else 0)
        self.escape_from = None
        rem = self.match.remaining() if self.match is not None and self.match.period() == "TELEOP" else None
        if self.macro != "park" and rem is not None and any(self.t_left_prev > c >= rem for c in DECISION_AT):
            self.t_left_prev = rem
            self.done = True                            # late-match decision point: the policy may want to park
            return Command()
        if rem is not None:
            self.t_left_prev = rem
        t = g.d.time - self.t_macro
        if self.macro == "collect":
            if len(g.stored) >= self.arg or t > TIMEOUT["collect"] or (self.pick_piece() is None and self.target_piece is None):
                self.done = True
                return Command()
            c = self._collect_step()
        elif self.macro == "shoot":
            if t > TIMEOUT["shoot"] or (not g.stored and self.state not in ("to_shoot",)):
                self.done = True
                return Command(forward=-0.3 if self.wall_mode else 0.0)
            c = self._shoot_step()
        else:
            c = self._command()                         # park: the parent's park state holds position
        self._stuck(c)
        return c

    def _collect_step(self):
        # the parent's collect state, but stop at n (the parent stops at CAPACITY and switches to shooting)
        c = self._command()
        if self.state != "collect":
            self.state = "collect"
        return c

    def _shoot_step(self):
        g = self.g
        if self.state == "to_shoot":
            spot, _ = self.shoot_spot()
            c, arrived = self._goto(self._route(spot), 0.85, tol=0.06 if g.L["kind"] == "catapult" else 0.12)
            if arrived:
                self.state, self.t_state = ("square" if self.wall_mode else "shoot"), g.d.time
            return c
        if self.state in ("square", "creep", "wall_shoot", "shoot"):
            c = self._command()
            if self.state == "collect":                 # the parent finished firing and went back to collecting
                self.state = "shoot"
            return c
        self.state = "shoot"
        return Command()


def observe(g, mt, drv):
    """Policy input: 16 floats."""
    p, R = g.robot_frame()
    yaw = math.atan2(R[1, 0], R[0, 0])
    pos = g.piece_pos()
    free = (g.kind == "pollen").copy()
    free[g.stored + g.held] = False
    free &= (pos[:, 2] < 0.08) & (pos[:, 0] < -0.05)
    d_near = float(np.min(np.linalg.norm(pos[free, :2] - p[:2], axis=1))) if free.any() else 3.0
    end = g.upward_end(ALLIANCE)
    in_up = int(g.in_cell(ALLIANCE, end).sum())
    rem = mt.remaining() if mt.period() == "TELEOP" else 120.0
    sc = mt.score()["red"]
    return np.array([rem / 120.0, len(g.stored) / CAPACITY, float(end),
                     p[0] / WALL, p[1] / WALL, math.cos(yaw), math.sin(yaw),
                     free.sum() / 20.0, d_near / 3.0, in_up / 8.0,
                     len(g.stats.tips[ALLIANCE]) / 7.0, sc["total"] / 100.0,
                     float(g.robot_in_loading_zone()), g.hive_angle(ALLIANCE) / 0.6,
                     float(mt.remaining() is not None and mt.remaining() < 15 and mt.period() == "TELEOP"),
                     float(np.linalg.norm(p[:2] - LOAD_CENTRE)) / 3.0], dtype=np.float32)
