"""Short scripted scenes that each demonstrate one BIOBUZZ scoring rule (manual 10.5, Table 10-2).

Each scene starts from a freshly reset field in practice mode, shows a caption, and either drives the
red robot or places pieces the way robots / human players would. The live score updates as it plays.
Pieces the scene places are taken from the blue-side FLOWERS (3 and 4), which score nothing while they
have no NECTAR, so the demonstration does not change any other score.
"""
import math
import numpy as np

from .game import Command, META, ALLIANCE, LOADING, aim_turn, rx


class Scenario:
    title = ""

    def __init__(self, game, match):
        self.g, self.mt = game, match
        self.caption, self.focus, self.done = "", None, False
        self._gen = self.script()
        self._wait_until = -1.0
        self._drive = None          # callable -> (Command, finished)
        self.idle = Command(flywheel_rpm=0, auto_range=False)

    # -------------------------------------------------- runner (call once per physics step)
    def update(self):
        g = self.g
        if self._drive is not None:
            cmd, fin = self._drive()
            if fin:
                self._drive = None
            return cmd
        if self.done or g.d.time < self._wait_until:
            return self.idle
        try:
            item = next(self._gen)
        except StopIteration:
            self.done = True
            return self.idle
        if callable(item):
            self._drive = item
        else:
            self._wait_until = g.d.time + float(item)
        return self.idle

    def wait_for(self, cond, timeout):
        t_end = self.g.d.time + timeout
        return lambda: (self.idle, cond() or self.g.d.time > t_end)

    # -------------------------------------------------- helpers
    def spare_pollen(self):
        """Loose POLLEN from the blue-side FLOWERS: unowned, so moving them changes no score."""
        g = self.g
        return [i for i, p in enumerate(g.pieces) if p["source"].startswith(("Flower 3", "Flower 4"))]

    def reserve_nectar(self, color):
        g = self.g
        return [i for i, p in enumerate(g.pieces) if p["source"].startswith(f"{color} reserve nectar")]

    def script(self):
        yield 0


class HiveTip(Scenario):
    title = "HIVE TIP"

    def script(self):
        g = self.g
        h = ALLIANCE
        piv = np.array(META["hives"][h]["pivot"])
        self.focus = (piv + np.array([0, 0.25 * g.upward_end(h), -0.1])).tolist()
        self.caption = ("HIVE TIP (20 points). The red HIVE is a seesaw. Its upward CELL already holds the 3 staged NECTAR. "
                        "Watch it as POLLEN goes in, one at a time.")
        yield 4.0
        end = g.upward_end(h)
        mouth = np.array(META["hives"][h]["cells"][str(end)]["mouth"])
        for k, i in enumerate(self.spare_pollen()):
            if g.stats.tips[h]:
                break
            local = mouth + np.array([0.08 * (k % 3 - 1), -end * 0.12, 0.10])
            g._place(i, piv + rx(g.hive_angle(h)) @ local, (0, 0, -0.5))
            self.caption = (f"POLLEN #{k + 1} in the upward CELL. Every piece still in the upward CELL when the match "
                            f"ends scores 2, and enough weight tips the HIVE.")
            yield 1.4
        yield self.wait_for(lambda: bool(g.stats.tips[h]), 8.0)
        if g.stats.tips[h]:
            self.caption = ("TIP! +20. The CELL dumped its pieces onto the field (so they no longer score 2 each) and the "
                            "other red CELL now faces up. "
                            "Refill it to tip again. 4 TIPS earn POLLINATOR 1 RP, 7 earn POLLINATOR 2.")
        else:
            self.caption = "The HIVE did not tip this time: it needs a little more weight."
        yield 8.0


class Launch(Scenario):
    title = "LAUNCH INTO CELL"

    def script(self):
        g = self.g
        self.focus = ((np.array(META["hives"][ALLIANCE]["pivot"]) + g.d.xpos[g.robot]) / 2).tolist()
        catapult = g.L["kind"] == "catapult"
        if catapult:
            self.caption = ("Launching. The AndyMark catapult has a fixed range, so it fires from where AndyMark says to: "
                            "intake against the wall, launcher lined up with the HIVE.")
            yield 1.5
        else:
            self.caption = ("Launching. The robot backs off the wall, auto-aims its rear launcher at the red upward CELL "
                            "and fires its 4 pre-loaded POLLEN.")
            yield 1.5
            t0 = g.d.time
            yield lambda: (Command(forward=-0.35), g.d.time - t0 > 0.3)

        def aim_and_fire():
            _, err, _, _ = g.shot_geometry()
            _, w = g.robot_vel()
            turn = aim_turn(err, w[2])
            return Command(turn=turn, shoot=turn == 0.0, auto_range=True), not g.stored
        self.caption = ("Each pull of the trigger winds the arm one turn: the winder drags the launcher arm round against "
                        "its rubber bands, then lets go and the arm flings the POLLEN through the curved hood (about 1 s per shot)."
                        if catapult else
                        "Auto-range sets the flywheel speed from the distance to the CELL. A POLLEN feeds only when the "
                        "flywheel is at speed, and each shot slows the flywheel a little.")
        yield aim_and_fire
        yield self.wait_for(lambda: bool(g.stats.tips[ALLIANCE]), 10.0)
        yield 1.0
        tips = len(g.stats.tips[ALLIANCE])
        self.caption = (f"{g.stats.shots} shots. " + ("The extra weight tipped the HIVE: +20. " if tips else "") +
                        "Pieces still in the upward CELL at the end of the match score 2 each.")
        yield 8.0


class Flower(Scenario):
    title = "FLOWER OWNERSHIP"

    def drop_into_flower(self, i, fid="1"):
        top = np.array(META["flowers"][fid]["top"]["center"])
        self.g._place(i, top + [0, 0, 0.08], (0, 0, -0.3))

    def script(self):
        g = self.g
        top = np.array(META["flowers"]["1"]["top"]["center"])
        self.focus = (top + np.array([0, 0, -0.25])).tolist()
        self.caption = ("FLOWER (left wall). It starts with 4 POLLEN, but nobody owns it until NECTAR goes in, "
                        "so it scores 0. Pieces count between the middle and top rings.")
        yield 4.0
        self.drop_into_flower(self.reserve_nectar("red")[0])
        self.caption = "Red NECTAR goes in the top."
        yield 3.0
        self.caption = ("Red owns the FLOWER: 2 points for every piece in it, whoever put it there, "
                        "plus 5 for the bottom-most NECTAR.")
        yield 6.0
        self.drop_into_flower(self.reserve_nectar("blue")[0])
        self.caption = "Blue NECTAR lands on top of it…"
        yield 3.0
        self.caption = ("…so blue now owns the FLOWER and takes the 2-per-piece points. Red keeps the 5-point bonus "
                        "because its NECTAR is still the bottom-most.")
        yield 7.0
        self.caption = ("In a match, NECTAR may only go into FLOWERS in the last 60 seconds (G410). "
                        "The starter bot cannot carry NECTAR, so here the scene places it.")
        yield 7.0


class Garden(Scenario):
    title = "GARDEN"

    def script(self):
        g = self.g
        zc = np.array(META["zones"]["red_garden"]["center"])
        self.focus = (zc + np.array([0.1, 0.2, 0.0])).tolist()
        self.caption = ("GARDEN: the red tape strip along the audience wall. Every POLLEN or NECTAR touching it at the "
                        "end of the match scores 1. 4 POLLEN start there, which is part of red's opening 10.")
        yield 4.5
        y = -72 * 0.0254 + g.radius[0] + 0.004
        for k, (i, x) in enumerate(zip(self.spare_pollen(), (-1.445, -1.370))):
            g._place(i, np.array([x, y, g.radius[i] + 0.002]))
            self.caption = f"POLLEN #{k + 1} into the GARDEN: +1."
            yield 1.5
        self.caption = "Garden points are small, but robots can push pieces there that they cannot launch."
        yield 7.0


class LeavePark(Scenario):
    title = "LEAVE + PARK"

    def script(self):
        g, mt = self.g, self.mt
        self.focus = (np.array([-1.3, -0.35, 0.0])).tolist()
        self.caption = ("LEAVE (3 points, AUTO only): the robot starts touching the perimeter wall and must move "
                        "so that it no longer touches it.")
        yield 3.0
        t0 = [None]

        def backoff():
            if t0[0] is None and not g.robot_touching_wall():
                t0[0] = g.d.time
            return Command(forward=-0.35), t0[0] is not None and g.d.time - t0[0] > 0.25
        yield backoff
        mt.auto_result = {n: dict(leave=not g.robot_touching_wall(b), park=False) for n, _, b in g.robots}
        self.caption = "Off the wall: LEAVE +3 (it is assessed at the end of AUTO)."
        yield 3.0
        self.caption = "PARK (5 points): finish at least partly inside the LOADING ZONE, the taped box on the red wall."
        yield 2.0
        mt.auto_state = "park"

        def park():
            cmd = mt.auto_command()
            _, w = g.robot_vel()
            v, _ = g.robot_vel()
            fin = g.robot_in_loading_zone() and not g.robot_touching_wall() and np.linalg.norm(v[:2]) < 0.02 and cmd.forward == 0
            return cmd, fin
        yield park
        mt.auto_result["robot"]["park"] = True
        self.caption = ("Parked: +5. PARK is scored at the end of AUTO and again at the end of the match, "
                        "so 13 points for LEAVE + 2 PARKs.")
        yield 6.0
        self.caption = ("SWARM ranking point: the alliance needs 16 LEAVE + PARK points, so one robot (13) is not enough. "
                        "A second robot would have to LEAVE or PARK too.")
        yield 8.0


SCENARIOS = {"tip": HiveTip, "launch": Launch, "flower": Flower, "garden": Garden, "leavepark": LeavePark}
