"""Interactive BIOBUZZ: one red FTC starter bot (REV, AndyMark or goBILDA; --robot) in MuJoCo, plus a driver-station window.

Physics runs in a background thread locked to wall-clock time. Keys are read by the
driver-station window (click it to give it focus) so they can be held down.
"""
import argparse, math, os, threading, time
import tkinter as tk

import mujoco
import mujoco.viewer

from .model import load_model
from .designs import DESIGNS, DEFAULT
from .game import Game, Command, ALLIANCE, aim_turn
from .match import Match
from .demo import DemoDriver

KEYS_HELP = """W/S  drive      A/D  turn      Shift  slow (40%)
Space  shoot (hold)      G  auto-aim (hold)
E  intake on/off         Q  eject (hold)
F  auto-range on/off     Up/Down  manual flywheel rpm
M  start match           R  reset field     C  camera
Esc  quit          (the launcher fires out of the REAR)"""


class Sim:
    def __init__(self, start, demo=False, design=DEFAULT):
        self.demo_mode = demo
        self.m = load_model(robot_pose=start, design=design)
        self.d = mujoco.MjData(self.m)
        self.lock = threading.Lock()
        self.driver = Command()
        self.intake_on = False
        self.aim_assist = False
        self.running = True
        self.rtf = 0.0
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        self.game = Game(self.m, self.d)
        self.match = Match(self.game)
        self.demo = DemoDriver(self.game, self.match) if self.demo_mode else None
        for _ in range(200):
            self.game.step()
        if self.demo:
            self.match.begin()
        self.driver.flywheel_rpm = self.game.L.get("default_rpm", 3000)

    def driver_command(self):
        c = self.driver
        if self.aim_assist:
            _, err, _, _ = self.game.shot_geometry()
            _, w = self.game.robot_vel()
            c = Command(**{**c.__dict__, "turn": aim_turn(err, w[2])})
        return c

    def loop(self, viewer):
        wall0, sim0 = time.perf_counter(), self.d.time
        last_sync, last_rtf_t, last_rtf_sim = 0.0, time.perf_counter(), self.d.time
        while self.running and viewer.is_running():
            now = time.perf_counter()
            target = sim0 + (now - wall0)
            with self.lock:
                steps = 0
                while self.d.time < target and steps < 60:
                    teleop = self.match.period() in ("TELEOP", "PRACTICE")
                    drv = (self.demo.command() if self.demo else self.driver_command()) if teleop else None
                    self.game.cmd = self.match.update(drv)
                    self.game.step()
                    steps += 1
                if steps == 60:                     # falling behind: resync instead of spiralling
                    wall0, sim0 = now, self.d.time
            if now - last_sync > 1 / 60:
                with self.lock:
                    viewer.sync()
                last_sync = now
            if now - last_rtf_t > 1.0:
                self.rtf = (self.d.time - last_rtf_sim) / (now - last_rtf_t)
                last_rtf_t, last_rtf_sim = now, self.d.time
            time.sleep(0.001)
        self.running = False


class DriverStation:
    """tk window: keyboard state (with X11 auto-repeat filtering) and the match display."""

    def __init__(self, sim: Sim, viewer):
        self.sim, self.viewer = sim, viewer
        self.held, self.pending_release = set(), {}
        self.cam_mode = 1       # start on the whole-field free camera (mouse orbits); C cycles
        self.root = tk.Tk()
        self.root.title("BIOBUZZ driver station")
        bg = "#15181c"
        self.root.configure(bg=bg)
        self.lbl_phase = tk.Label(self.root, font=("DejaVu Sans Mono", 22, "bold"), fg="#e8e8e8", bg=bg)
        self.lbl_phase.pack(padx=14, pady=(10, 0))
        row = tk.Frame(self.root, bg=bg); row.pack(pady=6)
        self.lbl_red = tk.Label(row, font=("DejaVu Sans Mono", 26, "bold"), fg="white", bg="#bf2b2b", width=5)
        self.lbl_blue = tk.Label(row, font=("DejaVu Sans Mono", 26, "bold"), fg="white", bg="#1f5fbf", width=5)
        self.lbl_red.pack(side="left", padx=4); self.lbl_blue.pack(side="left", padx=4)
        self.lbl_info = tk.Label(self.root, font=("DejaVu Sans Mono", 11), fg="#d0d0d0", bg=bg, justify="left")
        self.lbl_info.pack(padx=14, pady=4, anchor="w")
        tk.Label(self.root, text=KEYS_HELP, font=("DejaVu Sans Mono", 9), fg="#8a9099", bg=bg,
                 justify="left").pack(padx=14, pady=(4, 12), anchor="w")
        self.root.bind("<KeyPress>", self.on_press)
        self.root.bind("<KeyRelease>", self.on_release)
        self.root.protocol("WM_DELETE_WINDOW", self.quit)
        self.root.after(50, self.tick)
        self.root.update_idletasks()
        self.root.geometry(f"+{self.root.winfo_screenwidth() - self.root.winfo_reqwidth() - 30}+60")
        self.root.focus_force()

    def on_press(self, e):
        k = e.keysym.lower()
        if k in self.pending_release:
            self.root.after_cancel(self.pending_release.pop(k))
            return
        if k in self.held:
            return
        self.held.add(k)
        self.on_key_down(k)

    def on_release(self, e):
        k = e.keysym.lower()
        self.pending_release[k] = self.root.after(40, lambda: self._release(k))

    def _release(self, k):
        self.pending_release.pop(k, None)
        self.held.discard(k)

    def on_key_down(self, k):
        s, c = self.sim, self.sim.driver
        if k == "e":
            s.intake_on = not s.intake_on
        elif k == "f":
            c.auto_range = not c.auto_range
        elif k == "up":
            c.auto_range = False; c.flywheel_rpm = min(5800, c.flywheel_rpm + 100)
        elif k == "down":
            c.auto_range = False; c.flywheel_rpm = max(0, c.flywheel_rpm - 100)
        elif k == "m":
            with s.lock:
                s.match.begin()
        elif k == "r":
            with s.lock:
                s.reset()
        elif k == "c":
            self.cam_mode = (self.cam_mode + 1) % 3
            self.apply_camera()
        elif k == "escape":
            self.quit()

    def apply_camera(self):
        cam = self.viewer.cam
        with self.sim.lock:
            if self.cam_mode == 0:     # chase
                cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                cam.trackbodyid = self.sim.m.body("robot").id
                cam.distance, cam.elevation = 1.8, -35
            elif self.cam_mode == 1:   # whole field
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = (0, 0, 0.4); cam.distance, cam.azimuth, cam.elevation = 6.8, 90, -52
            else:                      # red alliance area
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = (0, 0, 0.5); cam.distance, cam.azimuth, cam.elevation = 5.2, 0, -24

    def tick(self):
        s = self.sim
        if not s.running:
            self.quit(); return
        h = self.held
        slow = 0.4 if ("shift_l" in h or "shift_r" in h) else 1.0
        c = s.driver
        c.forward = slow * ((1.0 if "w" in h else 0.0) - (1.0 if "s" in h else 0.0))
        c.turn = slow * 0.7 * ((1.0 if "a" in h else 0.0) - (1.0 if "d" in h else 0.0))
        c.shoot = "space" in h
        c.intake = -1 if "q" in h else (1 if s.intake_on else 0)
        s.aim_assist = "g" in h
        g, mt = s.game, s.match
        with s.lock:
            if self.cam_mode == 0:
                _, R = g.robot_frame()
                # trail behind the robot (W drives away from the camera); look over the launcher while aiming
                aiming = "space" in h or "g" in h
                self.viewer.cam.azimuth = math.degrees(math.atan2(R[1, 0], R[0, 0])) + (180 if aiming else 0)
            sc = mt.score()
            lh = g.launcher_hud()
            dist, err, _, _ = g.shot_geometry()
            v, _ = g.robot_vel()
            up = "audience (-y)" if g.upward_end(ALLIANCE) < 0 else "far (+y)"
            ph, rem = mt.period(), mt.remaining()
            tips = len(g.stats.tips[ALLIANCE])
            nect = len(mt.reserve) - mt.nectar_entered
        self.lbl_phase.config(text=ph if rem is None else f"{ph}  {int(rem // 60)}:{int(rem % 60):02d}")
        self.lbl_red.config(text=str(sc["red"]["total"])); self.lbl_blue.config(text=str(sc["blue"]["total"]))
        launcher = (f"flywheel {lh['rpm']:5.0f} / {lh['target']:5.0f} rpm {'READY' if lh['ready'] else ''}\n"
                    f"range    {'AUTO' if c.auto_range else 'manual'}  cell {dist:4.2f} m  aim {math.degrees(err):+5.1f} deg\n"
                    if lh["kind"] == "flywheel" else
                    f"catapult wind {100 * lh['phase']:3.0f}% {'LOADED' if lh['ready'] else ''}\n"
                    f"range    fixed  cell {dist:4.2f} m  aim {math.degrees(err):+5.1f} deg\n")
        self.lbl_info.config(text=(
            f"{g.design['label']}\n"
            f"stored   {len(g.stored)}/4 pollen    intake {'ON ' if s.intake_on else 'off'}\n" + launcher +
            f"red cell up: {up}   tips {tips}   nectar left {nect}\n"
            f"speed    {float((v[0]**2 + v[1]**2) ** 0.5):4.2f} m/s   shots {g.stats.shots}   sim x{s.rtf:4.2f}\n"
            + "\n".join(f"RP {col:<4}  {r['rp_total']}  = {r['result']} {r['rp_result']} + swarm {r['rp_swarm']} ({r['swarm_points']}/16)"
                        f" + pollinator {r['rp_pollinator1'] + r['rp_pollinator2']}"
                        for col, r in sc.items())))
        self.root.after(50, self.tick)

    def quit(self):
        self.sim.running = False
        try:
            self.root.destroy()
        except tk.TclError:
            pass


def main():
    ap = argparse.ArgumentParser(description="BIOBUZZ (FTC 2026-27) with an FTC starter bot (MuJoCo)")
    ap.add_argument("--robot", choices=list(DESIGNS), default=DEFAULT,
                    help="starter bot design: rev (REV DUO), andymark (Robits), gobilda (default: %(default)s)")
    ap.add_argument("--start", type=float, nargs=3, default=None, metavar=("X", "Y", "YAW"),
                    help="red robot start pose (m, m, rad); default: the design's documented start")
    ap.add_argument("--demo", action="store_true", help="watch a full match driven by the scripted driver")
    a = ap.parse_args()
    sim = Sim(tuple(a.start) if a.start else None, demo=a.demo, design=a.robot)
    viewer = mujoco.viewer.launch_passive(sim.m, sim.d, show_left_ui=False, show_right_ui=False)
    ds = DriverStation(sim, viewer)
    ds.apply_camera()
    ds.root.after(1000, ds.apply_camera)   # the viewer can reset its camera on first frame
    th = threading.Thread(target=sim.loop, args=(viewer,), daemon=True)
    th.start()
    ds.root.mainloop()
    sim.running = False
    th.join(timeout=2)
    os._exit(0)   # MuJoCo viewer + NVIDIA GLX can segfault on teardown


if __name__ == "__main__":
    main()
