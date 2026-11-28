"""Scripted TELEOP driver for the red robot: collect POLLEN (spill, LOADING ZONE, GARDEN, FLOWER
bottoms), shoot into whichever red CELL is facing up, park in the LOADING ZONE at the end."""
import math
import numpy as np

from .game import Command, CAPACITY, ALLIANCE, LOADING, aim_turn, WALL, META

LANE_X = -1.15                     # clear corridor between the A-frame and the red wall
FRAME_KEEP_OUT = (0.85, 0.75)      # half-sizes around the A-frame the demo will not path into
FLOWERS = [np.array(v["top"]["center"][:2]) for v in META["flowers"].values()]
FLOWER_KEEP_OUT = 0.40


class DemoDriver:
    def __init__(self, game, match=None):
        self.g, self.mt = game, match
        self.state, self.t_state = "collect", 0.0
        self.target_piece, self.give_up, self.stage = None, {}, "approach"
        self.backoff_until, self.best, self.best_t, self.goal = -1.0, None, 0.0, None
        self.anchor, self.escapes, self.escape_dir = None, 0, -1.0

    # ------------------------------------------------------------ motion helpers
    def _pose(self):
        p, R = self.g.robot_frame()
        return p[:2], math.atan2(R[1, 0], R[0, 0])

    def _goto(self, target, speed=0.8, tol=0.12, reverse=False):
        p, yaw = self._pose()
        to = np.asarray(target, float) - p
        dist = float(np.linalg.norm(to))
        head = yaw + (math.pi if reverse else 0.0)
        err = math.atan2(math.sin(math.atan2(to[1], to[0]) - head), math.cos(math.atan2(to[1], to[0]) - head))
        _, w = self.g.robot_vel()
        turn = aim_turn(err, w[2]) if abs(err) > math.radians(4) else 0.6 * err
        sp = min(speed, 0.3 + 0.6 * dist) * max(0.0, math.cos(err)) ** 3 if abs(err) < math.radians(35) else 0.0
        self._watch(target, dist)
        return Command(forward=-sp if reverse else sp, turn=turn), dist < tol

    def _watch(self, target, dist):
        pass   # progress is watched in command() from actual robot motion

    def _stuck(self, c):
        """Movement watchdog: driven for 2 s without moving 5 cm or turning 10 deg -> back off,
        alternating reverse/forward escapes on repeated triggers."""
        g = self.g
        t = g.d.time
        p, yaw = self._pose()
        driving = abs(c.forward) > 0.05 or abs(c.turn) > 0.05
        if self.anchor is None or not driving or np.linalg.norm(p - self.anchor[0]) > 0.05 \
                or abs(math.atan2(math.sin(yaw - self.anchor[1]), math.cos(yaw - self.anchor[1]))) > math.radians(10):
            self.anchor = (p.copy(), yaw, t)
            return False
        if t - self.anchor[2] > 2.0:
            self.escapes += 1
            self.backoff_until = t + 0.9
            self.escape_dir = -1.0 if self.escapes % 2 else 1.0
            self.anchor = None
            return True
        return False

    def _route(self, goal):
        """Waypoint planner: detour around FLOWERS (keep-out circles) and cross between the north and
        south halves only through the x=LANE_X corridor, clear of the A-frame base bars."""
        p, _ = self._pose()
        goal = np.asarray(goal, float)
        if np.sign(p[1]) != np.sign(goal[1]) and abs(p[1]) > 0.3 and abs(goal[1]) > 0.3:
            if abs(p[0] - LANE_X) > 0.15:
                goal = np.array([LANE_X, p[1]])
            elif abs(goal[0] - LANE_X) > 0.15:
                goal = np.array([LANE_X, goal[1]])
        seg = goal - p
        L = np.linalg.norm(seg)
        if L < 1e-6:
            return goal
        u = seg / L
        for c in FLOWERS:
            t = np.clip((c - p) @ u, 0, L)
            if np.linalg.norm(p + t * u - c) < FLOWER_KEEP_OUT and np.linalg.norm(goal - c) > FLOWER_KEEP_OUT \
                    and np.linalg.norm(p - c) > 0.05:
                n = np.array([-u[1], u[0]])
                if n @ (-c) < 0:              # detour on the field-centre side, away from the wall
                    n = -n
                return c + n * (FLOWER_KEEP_OUT + 0.15) + u * 0.0
        return goal

    # ------------------------------------------------------------ targets
    def shoot_spot(self):
        g = self.g
        end = g.upward_end(ALLIANCE)                   # -1: mouth faces -y (audience side)
        if g.L["kind"] == "catapult":                   # fixed range: the vendor's spot, intake against the wall,
            x0, y0, _ = g.design["start"]               # launcher line on the HIVE (mirrored for the far CELL)
            ex = g.design["launcher"]["exit"][1]
            x = x0 if end < 0 else x0 + 2 * ex
            return np.array([x, end * (abs(y0) - 0.12)]), -math.pi / 2 if end < 0 else math.pi / 2
        return np.array([LANE_X, end * 1.58]), -math.pi / 2 if end < 0 else math.pi / 2

    def pick_piece(self):
        g = self.g
        pos = g.piece_pos()
        free = (g.kind == "pollen").copy()
        free[g.stored + g.held] = False
        free &= pos[:, 2] < 0.08                      # on the floor (includes FLOWER bottom POLLEN)
        free &= pos[:, 0] < -0.05                     # our side of the field
        free &= ~((np.abs(pos[:, 0]) < FRAME_KEEP_OUT[0]) & (np.abs(pos[:, 1]) < FRAME_KEEP_OUT[1]))
        for i, until in self.give_up.items():
            if g.d.time < until:
                free[i] = False
        idx = np.where(free)[0]
        if not len(idx):
            return None
        p, _ = self._pose()
        return int(idx[np.argmin(np.linalg.norm(pos[idx, :2] - p, axis=1))])

    def approach(self, i):
        """Point 0.42 m from the piece, on the side away from the nearest wall."""
        b = self.g.piece_pos()[i][:2]
        if WALL - abs(b[0]) < 0.35 or WALL - abs(b[1]) < 0.35:
            k = 0 if WALL - abs(b[0]) < WALL - abs(b[1]) else 1
            d = np.zeros(2); d[k] = -np.sign(b[k])
        else:
            p, _ = self._pose(); d = (p - b) / (np.linalg.norm(p - b) + 1e-9)
        return b + 0.42 * d, b

    # ------------------------------------------------------------ main
    def command(self):
        if self.g.d.time < self.backoff_until:
            return Command(forward=0.5 * self.escape_dir, turn=0.45, intake=1 if self.state == "collect" else 0)
        c = self._command()
        self._stuck(c)
        return c

    def _command(self):
        g = self.g
        if self.mt is not None and self.mt.remaining() is not None and self.mt.period() == "TELEOP" and self.mt.remaining() < 9:
            self.state = "park"
        if self.state == "collect":
            if len(g.stored) >= CAPACITY or (g.stored and self.pick_piece() is None):
                self.state = "to_shoot"
                return Command()
            i = self.target_piece if self.target_piece is not None and self.stage != "approach" else self.pick_piece()
            if i is None:
                return Command()
            if i != self.target_piece:
                ap, b = self.approach(i)
                self.target_piece, self.t_state, self.stage = i, g.d.time, "approach"
                self.ap, self.ball0 = ap, b
                self.grab_yaw = math.atan2(*(b - ap)[::-1])
            if self.stage == "approach":
                c, done = self._goto(self._route(self.ap), 0.8, tol=0.08)
                if done or (g.d.time - self.t_state > 8):
                    self.stage, self.t_state = "align", g.d.time
                return c
            _, yaw = self._pose()
            _, w = g.robot_vel()
            err = math.atan2(math.sin(self.grab_yaw - yaw), math.cos(self.grab_yaw - yaw))
            if self.stage == "align":                      # square up to the piece / wall
                turn = aim_turn(err, w[2])
                if turn == 0.0 or g.d.time - self.t_state > 2.5:
                    self.stage, self.t_state = "grab", g.d.time
                return Command(turn=turn, intake=1)
            n = len(g.stored)
            if self.stage == "grab":                       # straight push with heading hold
                if g.d.time - self.t_state > 1.8 or (n and g.stored[-1] == i):
                    self.stage, self.t_state = "retreat", g.d.time
                    if not (n and g.stored[-1] == i):
                        self.give_up[i] = g.d.time + 20.0
                return Command(forward=0.3, turn=float(np.clip(0.8 * err, -0.3, 0.3)), intake=1)
            if self.stage == "retreat":                    # back out before turning
                if g.d.time - self.t_state > 1.0:
                    self.target_piece = None
                return Command(forward=-0.45, intake=1)
            return Command()
        if self.state == "to_shoot":
            spot, _ = self.shoot_spot()
            c, done = self._goto(self._route(spot), 0.85, tol=0.12 if g.L["kind"] != "catapult" else 0.06)
            if done:
                self.state, self.t_state = ("square" if g.L["kind"] == "catapult" else "shoot"), g.d.time
            return c
        if self.state == "square":                     # catapult: face the wall, then creep until touching it
            _, yaw_goal = self.shoot_spot()
            _, yaw = self._pose()
            _, w = g.robot_vel()
            err = math.atan2(math.sin(yaw_goal - yaw), math.cos(yaw_goal - yaw))
            turn = aim_turn(err, w[2])
            if turn == 0.0 or g.d.time - self.t_state > 3:
                self.state, self.t_state = "creep", g.d.time
            return Command(turn=turn)
        if self.state == "creep":                      # straight in, holding the heading
            _, yaw_goal = self.shoot_spot()
            _, yaw = self._pose()
            err = math.atan2(math.sin(yaw_goal - yaw), math.cos(yaw_goal - yaw))
            if g.robot_touching_wall() or g.d.time - self.t_state > 2.0:
                self.state, self.t_state = "wall_shoot", g.d.time
                return Command()
            return Command(forward=0.3, turn=float(np.clip(1.5 * err, -0.3, 0.3)))
        if self.state == "wall_shoot":                 # against the wall: fine aim on the CELL, then wind and fire
            if not g.stored and g.d.time - self.t_state > 0.3 or g.d.time - self.t_state > 10:
                self.state = "collect"
                return Command(forward=-0.4)
            _, err, _, _ = g.shot_geometry()
            _, w = g.robot_vel()
            turn = aim_turn(err, w[2])
            return Command(shoot=turn == 0.0, turn=turn, forward=0.05)
        if self.state == "shoot":
            _, err, _, _ = g.shot_geometry()
            _, w = g.robot_vel()
            turn = aim_turn(err, w[2])
            if not g.stored:
                self.state = "collect"
            return Command(turn=turn, shoot=turn == 0.0, auto_range=True)
        if self.state == "park":
            lo, hi = LOADING[ALLIANCE]
            goal = np.array([lo[0] + 0.40, (lo[1] + hi[1]) / 2])
            if g.robot_in_loading_zone() and not g.robot_touching_wall():
                return Command(flywheel_rpm=0, auto_range=False)
            c, _ = self._goto(self._route(goal), 0.8, tol=0.05)
            c.flywheel_rpm, c.auto_range = 0, False
            return c
        return Command()
