"""BIOBUZZ match clock, human-player NECTAR entry, autonomous routine and scoring (Table 10-2).

Periods (10.1/10.4): AUTO 30 s, 8 s transition (robot disabled), TELEOP 2:00.
Only the driven red robot is on the field (AUTO routine, then the driver); the other pre-loads stay
staged in the LOADING ZONES. LEAVE and PARK are assessed per robot in model.ROBOTS.

RANKING POINTS (Tables 10-2, 10-3, "All Other Events" thresholds): WIN 3 / TIE 1, SWARM at 16
LEAVE+PARK points, POLLINATOR 1 at 4 TIPS, POLLINATOR 2 at 7 TIPS.
"""
import math
import numpy as np
import mujoco

from .game import Game, Command, ALLIANCE, LOADING, aim_turn, META

AUTO_S, TRANSITION_S, TELEOP_S = 30.0, 8.0, 120.0
END_S = AUTO_S + TRANSITION_S + TELEOP_S
NECTAR_ALL_AT = END_S - 60.0          # G426.B: all remaining NECTAR may be entered with 60 s left
POINTS = dict(leave=3, park=5, tip=20, cell=2, flower=2, bottom_nectar=5, garden=1)
RP = dict(win=3, tie=1, swarm=1, pollinator1=1, pollinator2=1)
SWARM_THRESHOLD, POLLINATOR1_TIPS, POLLINATOR2_TIPS = 16, 4, 7      # Table 10-3, all other events


class Match:
    def __init__(self, game: Game):
        self.g = game
        game.clock = self.period
        self.start = None
        self.auto_result = {}
        self.final = None
        self.reserve = [i for i, p in enumerate(game.pieces) if p["source"].startswith(f"{ALLIANCE} reserve nectar")]
        self.nectar_entered = 0
        self.auto_state, self.auto_t = "backoff", 0.0

    # ------------------------------------------------------------ clock
    def begin(self):
        self.start = self.g.d.time
        self.final = None
        self.auto_state = "wall_shoot" if self.g.design["auto"] == "shoot_from_wall" else "backoff"
        self.auto_t = self.g.d.time

    @property
    def elapsed(self):
        return None if self.start is None else self.g.d.time - self.start

    def period(self):
        e = self.elapsed
        if e is None:
            return "PRACTICE"
        if e < AUTO_S:
            return "AUTO"
        if e < AUTO_S + TRANSITION_S:
            return "TRANSITION"
        if e < END_S:
            return "TELEOP"
        return "ENDED"

    def remaining(self):
        e = self.elapsed
        if e is None:
            return None
        ph = self.period()
        if ph == "AUTO":
            return AUTO_S - e
        if ph == "TRANSITION":
            return AUTO_S + TRANSITION_S - e
        return max(0.0, END_S - e)

    # ------------------------------------------------------------ per step
    def update(self, driver_cmd):
        ph = self.period()
        if ph == "AUTO":
            cmd = self.auto_command()
        elif ph == "TELEOP" or ph == "PRACTICE":
            cmd = driver_cmd if driver_cmd is not None else Command()
        else:
            cmd = Command(flywheel_rpm=0, auto_range=False)
        if ph != "PRACTICE":
            e = self.elapsed
            if ph != "AUTO" and not self.auto_result:
                self.auto_result = {n: dict(leave=not self.g.robot_touching_wall(b), park=self.g.robot_in_loading_zone(al, b))
                                    for n, al, b in self.g.robots}
            self._human_player(e)
            if ph == "ENDED" and self.final is None and e > END_S + 3.0:   # assess once everything is at rest
                self.final = self.score()
        return cmd

    def _human_player(self, e):
        """Enter one reserve NECTAR per own HIVE TIP, and all of them with 60 s left (G426, G427)."""
        allowed = len(self.reserve) if e >= NECTAR_ALL_AT else len(self.g.stats.tips[ALLIANCE])
        while self.nectar_entered < min(allowed, len(self.reserve)):
            i = self.reserve[self.nectar_entered]
            lo, hi = LOADING[ALLIANCE]
            spots = [np.array([(lo[0] + hi[0]) / 2, lo[1] + 0.1 + 0.1 * ((self.nectar_entered + k) % 5), 0.12]) for k in range(5)]
            spot = next((s for s in spots if self.g._free_at(s, self.g.radius[i])), None)
            if spot is None:            # LOADING ZONE crowded: try again next step
                return
            self.g._place(i, spot, (0, 0, -0.5))
            self.nectar_entered += 1
            self.g.stats.events.append((round(self.g.d.time, 2), "red NECTAR entered"))

    # ------------------------------------------------------------ autonomous
    def auto_command(self):
        """REV: back off the wall (LEAVE), aim at our upward CELL, fire the 4 pre-loads, then PARK.
        AndyMark / goBILDA (their example AUTOs): fire the 4 pre-loads from the start position against the
        wall, back away from it (LEAVE), then PARK."""
        g = self.g
        t = g.d.time - self.auto_t
        _, w = g.robot_vel()
        if self.auto_state == "wall_shoot":
            L = g.L
            if (not g.stored and t > 0.5) or t > 12:
                self.auto_state, self.auto_t = "wall_leave", g.d.time
            return Command(shoot=True, auto_range=False, flywheel_rpm=L.get("default_rpm", 0))
        if self.auto_state == "wall_leave":
            if not g.robot_touching_wall() and t > 0.6:
                self.auto_state, self.auto_t = "park_via", g.d.time
            return Command(forward=-0.4, flywheel_rpm=0, auto_range=False)
        if self.auto_state == "park_via":      # skirt the HIVE A-frame (and FLOWER 1 on the side wall) on the way
            p, R = g.robot_frame()
            via = np.array([-1.05, -1.00])
            to = via - p[:2]
            if np.linalg.norm(to) < 0.15 or t > 6:
                self.auto_state, self.auto_t = "park", g.d.time
                return Command(flywheel_rpm=0, auto_range=False)
            err = math.atan2(R[0, 0] * to[1] - R[1, 0] * to[0], R[:2, 0] @ to)
            turn = aim_turn(err, w[2])
            fwd = 0.7 * max(0.0, math.cos(err)) ** 3 if abs(err) < math.radians(40) else 0.0
            return Command(forward=fwd, turn=turn, flywheel_rpm=0, auto_range=False)
        if self.auto_state == "backoff":
            if t > 0.3:             # just enough to stop touching the wall (LEAVE) and keep >1.1 m range
                self.auto_state, self.auto_t = "aim", g.d.time
            return Command(forward=-0.35)
        if self.auto_state == "aim":
            _, err, _, _ = g.shot_geometry()
            if not g.stored or t > 12:
                self.auto_state, self.auto_t = "park", g.d.time
            turn = aim_turn(err, w[2])
            return Command(turn=turn, shoot=turn == 0.0, auto_range=True)
        if self.auto_state == "park":
            lo, hi = LOADING[ALLIANCE]
            goal = np.array([lo[0] + 0.40, (lo[1] + hi[1]) / 2])   # overlaps the zone, clear of the wall (LEAVE)
            p, R = g.robot_frame()
            to = goal - p[:2]
            err = math.atan2(R[0, 0] * to[1] - R[1, 0] * to[0], R[:2, 0] @ to)
            if np.linalg.norm(to) < 0.08 or (g.robot_in_loading_zone() and not g.robot_touching_wall() and np.linalg.norm(to) < 0.2):
                return Command(flywheel_rpm=0, auto_range=False)
            turn = aim_turn(err, w[2])
            fwd = 0.7 * max(0.0, math.cos(err)) ** 3 if abs(err) < math.radians(40) else 0.0
            return Command(forward=fwd, turn=turn, flywheel_rpm=0, auto_range=False)
        return Command()

    # ------------------------------------------------------------ scoring
    def score(self):
        g = self.g
        a = g.assess()
        out = {}
        for c in ("red", "blue"):
            tips = g.stats.tips[c]
            robots = [(n, b) for n, al, b in g.robots if al == c]
            leave = sum(bool(self.auto_result.get(n, {}).get("leave")) for n, _ in robots)
            park_auto = sum(bool(self.auto_result.get(n, {}).get("park")) for n, _ in robots)
            park_teleop = sum(g.robot_in_loading_zone(c, b) for _, b in robots)
            s = dict(robots=[n for n, _ in robots], leave=leave, park_auto=park_auto, park_teleop=park_teleop,
                     tips_auto=sum(1 for _, p in tips if p in ("AUTO", "TRANSITION")),
                     tips_teleop=sum(1 for _, p in tips if p not in ("AUTO", "TRANSITION")),
                     cell_pieces=a[c]["cell_pieces"], garden_pieces=a[c]["garden_pieces"],
                     flower_points=a[c]["flower_points"], bottom_nectar_bonus=a[c]["bottom_nectar_bonus"])
            s["auto_points"] = POINTS["leave"] * leave + POINTS["park"] * park_auto + POINTS["tip"] * s["tips_auto"]
            s["total"] = (s["auto_points"] + POINTS["tip"] * s["tips_teleop"] + POINTS["cell"] * s["cell_pieces"]
                          + s["flower_points"] + s["bottom_nectar_bonus"] + POINTS["garden"] * s["garden_pieces"]
                          + POINTS["park"] * park_teleop)
            s["swarm_points"] = POINTS["leave"] * leave + POINTS["park"] * (park_auto + park_teleop)
            s["rp_swarm"] = RP["swarm"] * int(s["swarm_points"] >= SWARM_THRESHOLD)
            s["rp_pollinator1"] = RP["pollinator1"] * int(len(tips) >= POLLINATOR1_TIPS)
            s["rp_pollinator2"] = RP["pollinator2"] * int(len(tips) >= POLLINATOR2_TIPS)
            out[c] = s
        for c, o in (("red", "blue"), ("blue", "red")):
            s, diff = out[c], out[c]["total"] - out[o]["total"]
            s["result"] = "win" if diff > 0 else ("tie" if diff == 0 else "loss")
            s["rp_result"] = RP["win"] if diff > 0 else (RP["tie"] if diff == 0 else 0)
            s["rp_total"] = s["rp_result"] + s["rp_swarm"] + s["rp_pollinator1"] + s["rp_pollinator2"]
        return out

    def live_points(self):
        """Running total: tips, LEAVE/PARK so far, and pieces as they would score now."""
        if self.start is None:
            s = self.score()
        else:
            s = self.final or self.score()
        return {c: s[c]["total"] for c in s}
