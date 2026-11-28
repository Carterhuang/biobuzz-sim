"""Robot control, game-piece handling, HIVE mechanics and BIOBUZZ scoring on top of MuJoCo.

Physically simulated: drivetrain, chassis, all 56 POLLEN/NECTAR, the two HIVES on their
pivots (with a bi-stable detent, damper stops and the weight/impact of pieces inside),
FLOWER stacks, and the flywheel.

Abstracted (roller/band contact with a foam ball cannot be modelled credibly from CAD):
  intake   - a POLLEN reaching the intake mouth while the intake runs is taken into storage
             (max 4 controlled, rule G407); stored pieces ride kinematically in the design's carry slots.
  launch   - flywheel designs (REV, goBILDA): with the flywheel at speed and feed held, one stored POLLEN
             per feed period leaves the rear of the robot; exit speed comes from the simulated flywheel
             speed and the shot removes the corresponding angular momentum from it.
             catapult (AndyMark): while fire is held the winding arm turns once per shot; at release the
             POLLEN in the cradle leaves at the calibrated band-powered speed. The arm and winder are posed
             kinematically so the cycle is visible.
NECTAR (91 mm) does not fit any of the three starter bots' launch paths, so it can only be pushed.
The robot design (frc_sim/designs.py) is read from the model name, so Game(m, d) works for any of them.
"""
import json, math
from dataclasses import dataclass, field
import mujoco
import numpy as np

from .model import SIM, ROBOTS, CAPACITY, preload_owners
from .designs import resolve

META = json.load(open(SIM / "field_meta.json"))
IN = 0.0254
WALL = 72 * IN
ALLIANCE = "red"

# ---- HIVE (calibration constants)
HIVE_STOP = math.radians(30)
HIVE_HOLD_TORQUE = 0.25         # CALIBRATE: detent torque (N m). With the estimated piece masses, the staged
                                # 3 NECTAR + ~3 POLLEN tip the first time; an empty CELL needs ~9 POLLEN.
HIVE_DETENT_ZONE = math.radians(0.5)
TIP_MARGIN = math.radians(2)    # "damper begins to contact the frame" = within 2 deg of the stop

# ---- launcher (per design in designs.py; these are shared)
SPEED_TOL = 0.05
SPREAD_SPEED, SPREAD_ANGLE = 0.03, math.radians(1.5)   # CALIBRATE: shot-to-shot variation (1 sigma)
INTAKE_PERIOD = 0.15
INTAKE_SPIN, FEEDER_SPIN = 15.0, 30.0                  # rad/s, visual only (the intake itself is abstracted)
SWING_TIME = 0.08                                      # s, catapult arm from release to its stop

# ---- zones
LOADING = {"red": (np.array([-WALL, 0.622]), np.array([-WALL + 0.2795, 1.207])),
           "blue": (np.array([WALL - 0.2795, -1.207]), np.array([WALL, -0.622]))}
GARDEN = {c: (np.array(META["zones"][f"{c}_garden"]["center"][:2]) - np.array(META["zones"][f"{c}_garden"]["size"][:2]) / 2,
              np.array(META["zones"][f"{c}_garden"]["center"][:2]) + np.array(META["zones"][f"{c}_garden"]["size"][:2]) / 2)
          for c in ("red", "blue")}


@dataclass
class Command:
    forward: float = 0.0      # -1..1 voltage fraction, + = toward the intake
    turn: float = 0.0         # -1..1, + = counter-clockwise
    intake: int = 0           # 1 intake, -1 eject, 0 off
    shoot: bool = False
    flywheel_rpm: float = 3000.0
    auto_range: bool = True


@dataclass
class Stats:
    tips: dict = field(default_factory=lambda: {"red": [], "blue": []})   # list of (time, period)
    shots: int = 0
    intaken: int = 0
    events: list = field(default_factory=list)


def aim_turn(err, yaw_rate):
    """Turn command that rotates toward err (rad). Skid steer needs ~0.35 to break tread scrub."""
    if abs(err) < math.radians(2):
        return 0.0
    return float(np.clip(math.copysign(0.33, err) + 0.6 * err - 0.08 * yaw_rate, -0.7, 0.7))


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


class Game:
    def __init__(self, m, d, match_clock=None, settle=True):
        self.m, self.d = m, d
        self.robot = m.body("robot").id
        self.robots = [(n, al, m.body(n).id) for n, al, _ in ROBOTS]      # (name, alliance, body id); [0] is driven
        self.pieces = [p for p in META["pieces"]]
        self.pid = np.array([m.body(p["name"]).id for p in self.pieces])
        self.kind = np.array([p["kind"] for p in self.pieces])
        self.color = np.array([p["color"] for p in self.pieces])
        self.radius = np.array([META[k]["radius"] for k in self.kind])
        self.mass = np.array([META[k]["mass"] for k in self.kind])
        self.qadr = np.array([m.jnt_qposadr[m.body_jntadr[b]] for b in self.pid])
        self.vadr = np.array([m.jnt_dofadr[m.body_jntadr[b]] for b in self.pid])
        self.gid = np.array([m.body_geomadr[b] for b in self.pid])
        self.act = {m.actuator(i).name: i for i in range(m.nu)}
        self.hive_j = {h: m.joint(f"{h}_hive") for h in ("red", "blue")}
        self.design_key = m.names.split(b"\0", 1)[0].decode().replace("biobuzz_", "") or "rev"
        D = self.design = resolve(self.design_key)
        self.L = D["launcher"]
        self.slots = np.array(D["slots"])
        self.eject_pt = np.array(D["eject"])
        fp = D["footprint"]
        self.corners = np.array([[x, y, 0.05] for x in (fp["lo"][0], fp["hi"][0]) for y in (fp["lo"][1], fp["hi"][1])])
        self.grid9 = np.array([[x, y, 0.05] for x in (fp["lo"][0], (fp["lo"][0] + fp["hi"][0]) / 2, fp["hi"][0])
                               for y in (fp["lo"][1], (fp["lo"][1] + fp["hi"][1]) / 2, fp["hi"][1])])
        self.wheel_acts = {s: [self.act[w] for w in D["wheels"] if w.startswith(f"wheel_{s}_")] for s in ("left", "right")}
        self.spin = [(self.act[f"spin_{k}"], mm["role"]) for k, mm in D["mechanisms"].items() if f"spin_{k}" in self.act]
        self.fly = self.I_fly = None
        if self.L["kind"] == "flywheel":
            self.fly = m.joint(self.L["flywheel_joint"])
            b = m.body(self.L["flywheel_joint"]).id
            Rq = np.zeros(9); mujoco.mju_quat2Mat(Rq, m.body_iquat[b]); Rq = Rq.reshape(3, 3)
            self.I_fly = float((Rq @ np.diag(m.body_inertia[b]) @ Rq.T)[1, 1] + m.dof_armature[self.fly.dofadr[0]])
            self.fly_free = self.L["motor"][1]
        else:
            self.arm_j, self.winder_j = m.joint(self.L["arm"]), m.joint(self.L["winder"])
        self.cat_phase, self.swing_t = 0.0, -1.0
        self.cmd = Command()
        self.stats = Stats()
        self.rng = np.random.default_rng(0)
        self.stored = []            # piece indices held by the robot, in slot order
        self.held = []              # pre-loads welded inside the idle robots (never released)
        self.last_shot = self.last_intake = -1.0
        self.left_u = self.right_u = 0.0
        self.clock = match_clock    # callable -> period name, for tip bookkeeping
        self.hive_state = {}
        t = D["shot_table"]
        self.shot_table = json.load(open(t))["table"] if t.exists() and self.fly is not None else None
        self.reset_field()
        if settle:
            self._settle()

    # ------------------------------------------------------------ setup
    _settled = {}       # start-state cache: (model size, robot start pose) -> (qpos, qvel)

    def _settle(self, seconds=1.5):
        """Let the staged pieces come to rest before the game starts. The CAD stacks each FLOWER's 4 POLLEN
        in a straight column, but the tube is wider than a POLLEN, so the column slumps into a zig-zag;
        the HIVE NECTAR also settle onto the CELL floor. Computed once per start pose, then reused."""
        m, d = self.m, self.d
        key = (m.nq, tuple(np.round(d.qpos[m.jnt_qposadr[m.body_jntadr[self.robot]]:][:7], 4)))
        if key not in Game._settled:
            self.cmd = Command(flywheel_rpm=0, auto_range=False)
            for _ in range(int(seconds / m.opt.timestep)):
                self.step()
            Game._settled[key] = (d.qpos.copy(), dict(self.hive_state))
            self.cmd = Command()
        # restore everything the settle steps touched, so the first game and every cached one start identically
        qpos, hive_state = Game._settled[key]
        mujoco.mj_resetData(m, d)          # clears velocities, warm-start, controls and sleep state
        d.qpos[:] = qpos
        self.hive_state = dict(hive_state)
        self.left_u = self.right_u = 0.0
        self.cat_phase, self.swing_t = 0.0, -1.0
        self.rng = np.random.default_rng(0)
        d.time = 0.0
        self.stats = Stats()
        self.last_shot = self.last_intake = -1.0
        mujoco.mj_forward(m, d)

    def reset_field(self):
        m, d = self.m, self.d
        for i in range(len(self.pieces)):       # pieces stored in a previous run had collisions off
            self._set_collide(i, True)
        self.stored = []
        for h, j in self.hive_j.items():
            q = math.radians(META["hives"][h]["tilt0_deg"])
            d.qpos[j.qposadr[0]] = q
            self.hive_state[h] = math.copysign(1, q)
        mujoco.mj_forward(m, d)
        # 10.3.4 / G304.G: every robot starts with 4 pre-load POLLEN on board. The driven robot's are in
        # its storage; any idle robot's (model.IDLE_ROBOTS) are welded on its launcher floor and never released.
        index = {p["name"]: i for i, p in enumerate(self.pieces)}
        self.held = []
        for name, _, b in self.robots:
            for k, piece in enumerate(preload_owners(META)[name]):
                i = index[piece]
                if b == self.robot:
                    self._store(i)
                else:
                    self._set_collide(i, False)
                    self._place(i, self.to_world(self.slots[k], b))
                    self.held.append(i)
        self._carry()
        mujoco.mj_forward(m, d)

    # ------------------------------------------------------------ geometry helpers
    def robot_frame(self, body=None):
        b = self.robot if body is None else body
        return self.d.xpos[b].copy(), self.d.xmat[b].reshape(3, 3).copy()

    def to_robot(self, pts):
        p, R = self.robot_frame()
        return (np.asarray(pts) - p) @ R

    def to_world(self, pts, body=None):
        p, R = self.robot_frame(body)
        return np.asarray(pts) @ R.T + p

    def point_velocity(self, w):
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, self.robot, v, 0)
        p, _ = self.robot_frame()
        return v[3:] + np.cross(v[:3], w - p)

    def robot_vel(self):
        """(linear velocity world xyz, angular velocity world xyz) of the chassis."""
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, self.robot, v, 0)
        return v[3:], v[:3]

    def piece_pos(self):
        return self.d.xpos[self.pid]

    def hive_angle(self, h):
        return float(self.d.qpos[self.hive_j[h].qposadr[0]])

    def upward_end(self, h):
        return int(self.hive_state[h])

    def mouth_world(self, h, end=None):
        """World position of a CELL's mouth centre (default: the current upward CELL)."""
        end = self.upward_end(h) if end is None else end
        c = META["hives"][h]["cells"][str(end)]
        return np.array(META["hives"][h]["pivot"]) + rx(self.hive_angle(h)) @ np.array(c["mouth"])

    def in_cell(self, h, end):
        c = META["hives"][h]["cells"][str(end)]
        local = (self.piece_pos() - np.array(META["hives"][h]["pivot"])) @ rx(self.hive_angle(h))
        return np.all((local > np.array(c["lo"])) & (local < np.array(c["hi"])), axis=1)

    def target(self):
        """Launch target for our alliance: mouth of our HIVE's upward CELL, aimed a little inside."""
        h = ALLIANCE
        mouth = self.mouth_world(h)
        inward = np.array(META["hives"][h]["pivot"]) - mouth
        inward[2] = 0
        return mouth + 0.08 * inward / (np.linalg.norm(inward) + 1e-9)

    def shot_geometry(self):
        exit_w = self.to_world(self.m.site("launch_exit").pos)
        tgt = self.target()
        dist = float(np.linalg.norm((tgt - exit_w)[:2]))
        p, R = self.robot_frame()
        launch_dir = -R[:2, 0]                  # the launcher fires out of the rear
        to = (tgt - exit_w)[:2]
        err = math.atan2(launch_dir[0] * to[1] - launch_dir[1] * to[0], launch_dir @ to)
        return dist, err, exit_w, tgt

    # ------------------------------------------------------------ piece moves
    def _set_collide(self, i, on):
        g = self.gid[i]
        self.m.geom_contype[g] = 1 if on else 0
        self.m.geom_conaffinity[g] = 1 if on else 0

    def _place(self, i, pos, vel=(0, 0, 0), angvel=(0, 0, 0)):
        q, v = self.qadr[i], self.vadr[i]
        self.d.qpos[q:q + 3] = pos
        self.d.qpos[q + 3:q + 7] = (1, 0, 0, 0)
        self.d.qvel[v:v + 3] = vel
        self.d.qvel[v + 3:v + 6] = angvel
        if hasattr(mujoco, "mj_wakeTree"):
            mujoco.mj_wakeTree(self.m, self.d, self.m.body_treeid[self.pid[i]])

    def _store(self, i):
        self.stored.append(i)
        self._set_collide(i, False)

    def _carry(self):
        """Stored pieces ride in their slots on the launcher floor."""
        if not self.stored:
            return
        w = self.to_world(self.slots[:len(self.stored)])
        for k, i in enumerate(self.stored):
            self._place(i, w[k], self.point_velocity(w[k]))

    def _free_at(self, w, r):
        p = self.piece_pos()
        others = np.ones(len(p), bool); others[self.stored + self.held] = False
        return not np.any(np.linalg.norm(p[others] - w, axis=1) < r + self.radius[others] + 0.003)

    # ------------------------------------------------------------ per step
    def step(self):
        m, d, c = self.m, self.d, self.cmd
        l_t = np.clip(c.forward - c.turn, -1, 1)
        r_t = np.clip(c.forward + c.turn, -1, 1)
        ramp = m.opt.timestep / 0.15
        self.left_u += np.clip(l_t - self.left_u, -ramp, ramp)
        self.right_u += np.clip(r_t - self.right_u, -ramp, ramp)
        for a in self.wheel_acts["left"]:
            d.ctrl[a] = self.left_u
        for a in self.wheel_acts["right"]:
            d.ctrl[a] = self.right_u
        target = self.flywheel_target()
        if self.fly is not None:
            w = d.qvel[self.fly.dofadr[0]]
            u = target / self.fly_free * 1.12 + 0.01 * (target - w) if target > 0 else 0.0
            d.ctrl[self.act["flywheel"]] = np.clip(u, -1, 1)
        for a, role in self.spin:
            d.ctrl[a] = INTAKE_SPIN * c.intake if role == "intake" else (FEEDER_SPIN if c.shoot else 0.0)
        self._hive_detent()
        mujoco.mj_step(m, d)
        self._carry()
        self._intake()
        if self.fly is not None:
            self._launch(target)
        else:
            self._catapult()
        self._tips()

    def flywheel_target(self):
        c = self.cmd
        if self.fly is None:
            return 0.0
        if c.auto_range and self.shot_table:
            dist, *_ = self.shot_geometry()
            ds, ws = zip(*self.shot_table)
            return float(np.interp(dist, ds, ws))
        return c.flywheel_rpm * 2 * math.pi / 60

    def _hive_detent(self):
        """Over-centre detent: resistance rises to HIVE_HOLD_TORQUE within HIVE_DETENT_ZONE of a stop,
        then falls off linearly to zero at the mid position, so once broken the HIVE snaps over."""
        for h, j in self.hive_j.items():
            q = self.d.qpos[j.qposadr[0]]
            delta = HIVE_STOP - abs(q)                       # distance from the nearest stop
            if delta < HIVE_DETENT_ZONE:
                mag = HIVE_HOLD_TORQUE * max(delta, 0.0) / HIVE_DETENT_ZONE
            else:
                mag = HIVE_HOLD_TORQUE * (1 - (delta - HIVE_DETENT_ZONE) / (HIVE_STOP - HIVE_DETENT_ZONE))
            self.d.qfrc_applied[j.dofadr[0]] = math.copysign(1, q) * mag

    def _tips(self):
        for h in ("red", "blue"):
            q = self.hive_angle(h)
            s = self.hive_state[h]
            if s * q < 0 and abs(q) > HIVE_STOP - TIP_MARGIN:
                self.hive_state[h] = -s
                period = self.clock() if self.clock else "PRACTICE"
                self.stats.tips[h].append((round(self.d.time, 2), period))
                self.stats.events.append((round(self.d.time, 2), f"{h} HIVE TIP"))

    def _intake(self):
        c = self.cmd
        if c.intake > 0:
            if len(self.stored) >= CAPACITY or self.d.time - self.last_intake < INTAKE_PERIOD:
                return
            local = self.to_robot(self.piece_pos())
            z = self.m.site("intake_zone")
            inside = np.all((local > z.pos - z.size) & (local < z.pos + z.size), axis=1) & (self.kind == "pollen")
            inside[self.stored + self.held] = False
            idx = np.where(inside)[0]
            if len(idx):
                i = idx[np.argmax(local[idx, 0])]
                self._store(int(i))
                self.last_intake = self.d.time
                self.stats.intaken += 1
        elif c.intake < 0 and self.stored and self.d.time - self.last_intake > 0.35:
            w = self.to_world(self.eject_pt)
            if self._free_at(w, self.radius[self.stored[-1]]):
                i = self.stored.pop()
                self._set_collide(i, True)
                _, R = self.robot_frame()
                self._place(i, w, self.point_velocity(w) + R @ np.array([1.0, 0, 0]))
                self.last_intake = self.d.time

    def _launch(self, target):
        d = self.d
        if not self.cmd.shoot or target <= 0 or not self.stored:
            return
        w = d.qvel[self.fly.dofadr[0]]
        if abs(w - target) > SPEED_TOL * target or d.time - self.last_shot < self.L["feed_period"]:
            return
        speed = self.L["exit_speed_factor"] * w * self.L["radius"] * (1 + self.rng.normal(0, SPREAD_SPEED))
        if self._release(speed):
            d.qvel[self.fly.dofadr[0]] -= self.mass[self.last_released] * speed * self.L["radius"] / self.I_fly

    def _release(self, speed):
        """Send stored[0] out of the launch exit, up and toward the rear at the design's exit elevation."""
        exit_w = self.to_world(self.m.site("launch_exit").pos)
        i = self.stored[0]
        if not self._free_at(exit_w, self.radius[i]):
            return False
        self.stored.pop(0)
        el = math.radians(self.L["elev_deg"]) + self.rng.normal(0, SPREAD_ANGLE)
        az = self.rng.normal(0, SPREAD_ANGLE)
        v_local = speed * np.array([-math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        _, R = self.robot_frame()
        spin = np.array([0.0, -self.L["spin_factor"] * speed / self.radius[i], 0.0])
        self._set_collide(i, True)
        self._place(i, exit_w, self.point_velocity(exit_w) + R @ v_local, R @ spin)
        self.last_released = i
        self.last_shot = self.d.time
        self.stats.shots += 1
        return True

    def _catapult(self):
        """AndyMark coaxial flinger: holding fire turns the winding arm one revolution per shot (example code:
        WIND = 0.65 power, ~1 s per launch). The winder catches the launcher arm at its rest stop and drags it
        round, stretching the bands, to the loading position under the POLLEN at the bottom of the hood; there
        it slips off and the arm swings back through the hood, throwing the POLLEN out of the top."""
        d, L = self.d, self.L
        if self.cmd.shoot:
            self.cat_phase += self.m.opt.timestep / L["cycle"]
            if self.cat_phase >= 1.0:
                self.cat_phase -= 1.0
                self.swing_t = d.time
                if self.stored:
                    self._release(L["speed"] * (1 + self.rng.normal(0, L.get("spread_speed", SPREAD_SPEED))))
        rest, load = L["rest_deg"], L["load_deg"]
        s = self.cat_phase
        if d.time - self.swing_t < SWING_TIME:
            phi = load + (rest + 360 - load) * (d.time - self.swing_t) / SWING_TIME
        else:
            phi = rest + (load - rest) * max(0.0, (s - 0.35) / 0.65)      # the winder reaches the arm a third of a turn in
        for j, ang in ((self.arm_j, phi - rest), (self.winder_j, 360 * s)):
            d.qpos[j.qposadr[0]] = -math.radians(ang)                       # hinge about +Y: positive = toward +X
            d.qvel[j.dofadr[0]] = 0.0

    def launcher_hud(self):
        """Launcher state for the HUDs."""
        c = self.cmd
        if self.fly is None:
            return dict(kind="catapult", ready=bool(self.stored), phase=self.cat_phase,
                        text=f"catapult wind {100 * self.cat_phase:3.0f}%  fixed range")
        w = self.d.qvel[self.fly.dofadr[0]] * 60 / 2 / math.pi
        tgt = self.flywheel_target() * 60 / 2 / math.pi
        return dict(kind="flywheel", rpm=w, target=tgt, ready=bool(tgt > 0 and abs(w - tgt) < SPEED_TOL * tgt))

    # ------------------------------------------------------------ scoring (Table 10-2)
    def robot_touching_wall(self, body=None):
        corners = self.to_world(self.corners, body)
        return bool(np.any(np.abs(corners[:, :2]) > WALL - 0.012))

    def robot_in_loading_zone(self, alliance=ALLIANCE, body=None):
        pts = self.to_world(self.grid9, body)
        lo, hi = LOADING[alliance]
        return bool(np.any(np.all((pts[:, :2] >= lo) & (pts[:, :2] <= hi), axis=1)))

    def assess(self):
        """End-of-MATCH style assessment of pieces (CELL, FLOWER, GARDEN) for both alliances."""
        pos, out = self.piece_pos(), {"red": {}, "blue": {}}
        free = np.ones(len(pos), bool); free[self.stored + self.held] = False
        for h in ("red", "blue"):
            out[h]["cell_pieces"] = int((self.in_cell(h, self.upward_end(h)) & free).sum())
            lo, hi = GARDEN[h]
            near = np.clip(pos[:, :2], lo, hi)
            out[h]["garden_pieces"] = int(((np.linalg.norm(pos[:, :2] - near, axis=1) < self.radius) & free).sum())
            out[h]["flower_points"] = 0
            out[h]["bottom_nectar_bonus"] = 0
        for fid, rings in META["flowers"].items():
            ctr = np.array(rings["top"]["center"])
            z_lo, z_hi = rings["middle"]["center"][2], rings["top"]["center"][2]
            inside = (np.linalg.norm(pos[:, :2] - ctr[:2], axis=1) < rings["top"]["r_in"]) & \
                     (pos[:, 2] + self.radius > z_lo) & (pos[:, 2] - self.radius < z_hi) & free
            nect = np.where(inside & (self.kind == "nectar"))[0]
            if len(nect):
                top = nect[np.argmax(pos[nect, 2])]; bot = nect[np.argmin(pos[nect, 2])]
                out[self.color[top]]["flower_points"] += 2 * int(inside.sum())
                out[self.color[bot]]["bottom_nectar_bonus"] += 5
        return out
