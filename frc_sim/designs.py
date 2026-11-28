"""The three FTC BIOBUZZ starter bots the simulator can run, and everything that differs between them.

    rev       REV DUO FTC Starter Bot      reconstructed CAD (BIOBUZZ_CAD_Package.zip)
    andymark  AndyMark Robits StarterBot   AndyMark's STEP (Robits BIOBUZZ Robot.STEP, standard variant)
    gobilda   goBILDA FTC StarterBot       goBILDA's STEP (3200-2627-0003)

Robot frame for every design: origin on the floor under the drivetrain centre, +X toward the intake,
+Y to the robot's left, +Z up. "raw" coordinates below are the vendor CAD rotated into that frame
with the floor at z = 0, before the drivetrain-centre shift; tools/build_vendor_robot.py applies the shift.

Sources for the mechanism facts are noted beside each value. Values marked CALIBRATE are not stated
by the vendor and were set so that the vendor's documented autonomous shot scores (see tools/shot_table.py).
"""
import math, re

IN = 0.0254
RPM = 2 * math.pi / 60

# Motors as output-shaft (gearbox) curves: (stall N m, free rad/s) at 12 V.
REV_HDHEX_BARE = (0.105, 6000 * RPM)                       # REV-41-1291 datasheet
NEVEREST_BARE = (1.236 / 19.2, 340 * 19.2 * RPM)          # NeveRest Orbital 20: 340 rpm, 175 oz-in
YELLOWJACKET_BARE = (2.38 / 19.2, 312 * 19.2 * RPM)       # goBILDA 5203 19.2:1: 312 rpm, 24.3 kg cm

DESIGNS = {
    # ------------------------------------------------------------------------------------ REV
    "rev": dict(
        label="REV DUO Starter Bot", vendor="REV Robotics",
        source="Reconstructed from the BIOBUZZ CAD package (not REV's own CAD).",
        links="robot_links.json", mesh_dir="meshes/robot",
        drive=dict(bare=REV_HDHEX_BARE, ratio=3.61 * 5.23, eff=0.80),       # HD Hex + UltraPlanetary "20:1", #25 chain
        launcher=dict(kind="flywheel", motor=REV_HDHEX_BARE, eff=0.9, radius=0.045, elev_deg=72.0,
                      exit=[-0.245, -0.027, 0.285], exit_speed_factor=0.45, spin_factor=0.5, feed_period=0.30,
                      default_rpm=3000, max_rpm=5800, flywheel_joint="flywheel"),
        intake_zone=dict(pos=[0.235, 0, 0.055], size=[0.075, 0.115, 0.06]),
        eject=[0.30, 0.0, 0.05],
        slots=[[-0.08, -0.027, 0.138], [-0.01, -0.027, 0.138], [0.06, -0.027, 0.138], [-0.12, -0.027, 0.140]],
        start=(-1.05, -1.607, -math.pi / 2),
        auto="backoff_then_shoot",
        notes="Rear flywheel launcher, 72 deg exit; intake paddles on a Core Hex.",
    ),
    # ------------------------------------------------------------------------------------ AndyMark
    "andymark": dict(
        label="AndyMark Robits StarterBot", vendor="AndyMark",
        source="AndyMark's STEP 'Robits BIOBUZZ Robot' (standard variant), unmodified.",
        links="robots/andymark/robot_links.json", mesh_dir="meshes/andymark",
        step_parts="cad_src/andymark/parts",
        # CAD: SolidWorks, Y up; the intake (rubber-band rollers) is at CAD +Z. Robot X = CAD z, Y = CAD x, Z = CAD y.
        rot=[[0, 0, 1], [1, 0, 0], [0, 1, 0]], floor=-0.08,
        # Example code: NeveRest 19.2:1 (537.6 counts/rev), "No External Gearing", 3 in wheels.
        drive=dict(bare=NEVEREST_BARE, ratio=19.2, eff=0.85),
        wheels=[  # raw centres; traction ("3in Tread") at the launcher end, powered omnis at the intake end (manual p.4)
            dict(name="wheel_left_back", c=[-0.425, 0.405, 0.038], kind="traction"),
            dict(name="wheel_left_front", c=[-0.158, 0.405, 0.038], kind="omni"),
            dict(name="wheel_right_back", c=[-0.425, 0.075, 0.038], kind="traction"),
            dict(name="wheel_right_front", c=[-0.158, 0.075, 0.038], kind="omni"),
        ],
        wheel_parts=r"3in Tread|Wheel Intergrated|Omni Wheel Half|Omni Roller|Omni Bushing|Omni Wheel 375IN|dowel pin",
        mechanisms=[
            # catapult: winding arm fixed to the 6 in hex shaft (turns with the 50.9:1 NeveRest through 40T:40T),
            # launcher arm free on bushings, pulled by 4 bands; one shot per shaft revolution (manual p.10-11)
            dict(name="winder", axis="y", c=[-0.273, 0, 0.216], role="winder",
                 sel=lambda n, c, d: d < 0.035 and 0.37 < c[1] < 0.44 and re.search(r"5016|1156|1696|1697|1063|5003-0600|1698|1699|Retention|1026|1002", n)),
            dict(name="catapult_arm", axis="y", c=[-0.273, 0, 0.216], role="arm",
                 sel=lambda n, c, d: 0.005 < d < 0.13 and 0.375 < c[1] < 0.44 and c[0] < -0.27 and not re.search(
                     r"Power Band|5001-1[024]|5001-1400|1x12|Hood|Outer Wall|1704|5016|1156", n)),
            dict(name="intake_low", axis="y", c=[-0.088, 0, 0.082], role="intake", r=0.045,
                 sel=lambda n, c, d: d < 0.045 and 0.13 < c[1] < 0.35 and re.search(r"Intake", n) and not re.search(r"Servo|Back Stop|5014|5006|5001|5004", n)),
            dict(name="intake_high", axis="y", c=[-0.101, 0, 0.159], role="intake", r=0.045,
                 sel=lambda n, c, d: d < 0.045 and 0.13 < c[1] < 0.35 and re.search(r"Intake", n) and not re.search(r"Servo|Back Stop|5014|5006|5001|5004", n)),
        ],
        launcher=dict(kind="catapult", arm="catapult_arm", winder="winder",
                      rest_deg=142.0, load_deg=284.0,        # launcher-arm angle in the X-Z plane, from +X toward +Z
                      cycle=1.0,                             # s per shot at WIND = 0.65 (example code: 1 s wind + 0.5 s settle)
                      exit_raw=[-0.166, 0.392, 0.303], elev_deg=55.0,   # top of the hood arc (r 0.175 m about the arm shaft)
                      speed=9.4,                             # CALIBRATE: tools/calibrate_start_shot.py: the vendor start-pose shot tips the HIVE at 9.0-9.75 m/s
                      spread_speed=0.04, spin_factor=0.3),
        intake_zone_raw=dict(pos=[-0.04, 0.24, 0.055], size=[0.07, 0.085, 0.06]),
        eject_raw=[0.02, 0.24, 0.05],
        # 1 POLLEN waiting at the bottom of the hood (the cradle) + 3 on the gravity-fed hopper ramp (manual p.8)
        slots_raw=[[-0.240, 0.392, None], [-0.222, 0.322, None], [-0.222, 0.250, None], [-0.222, 0.178, None]],
        start_wall="audience",                               # manual p.17: "up against the field wall with the launcher centered on the goal"
        auto="shoot_from_wall",
        known_mass=[(r"NeveRest Hex Bare Motor", 0.27), (r"Ring Gear|Output Block|Motor Plate", 0.03),
                    (r"Programmable Servo .*Case", 0.02), (r"Flat Pack Battery", 0.57), (r"REV Control Hub", 0.25)],
        notes="Rubber-band catapult ('coaxial flinger') on the left side, wound by a 50.9:1 NeveRest; band-roller intake on a servo.",
    ),
    # ------------------------------------------------------------------------------------ goBILDA
    "gobilda": dict(
        label="goBILDA FTC StarterBot", vendor="goBILDA",
        source="goBILDA's STEP 3200-2627-0003 (six-wheel drop-centre StarterBot), unmodified.",
        links="robots/gobilda/robot_links.json", mesh_dir="meshes/gobilda",
        step_parts="cad_src/gobilda/parts",
        # CAD: Z up; the intake is at CAD -Y. Robot X = -CAD y, Y = CAD x, Z = CAD z.
        rot=[[0, -1, 0], [1, 0, 0], [0, 0, 1]], floor=-0.048,
        # Assembly guide: two 19.2:1 Yellow Jackets, 30T:30T gears, 10T:10T chain to all wheels; 96 mm wheels.
        drive=dict(bare=YELLOWJACKET_BARE, ratio=19.2, eff=0.85),
        wheels=[
            dict(name="wheel_left_back", c=[-0.144, 0.201, 0.048], kind="traction"),
            dict(name="wheel_left_mid", c=[0.0, 0.201, 0.048], kind="traction"),
            dict(name="wheel_left_front", c=[0.144, 0.201, 0.048], kind="omni"),
            dict(name="wheel_right_back", c=[-0.144, -0.201, 0.048], kind="traction"),
            dict(name="wheel_right_mid", c=[0.0, -0.201, 0.048], kind="traction"),
            dict(name="wheel_right_front", c=[0.144, -0.201, 0.048], kind="omni"),
        ],
        wheel_parts=r"^(3626|3624)",
        mechanisms=[
            dict(name="flywheel", axis="y", c=[-0.04, 0, 0.168], role="flywheel",
                 sel=lambda n, c, d: d < 0.05 and abs(c[1]) < 0.06 and not re.search(r"^(5203|1117|1120|1121|1201|1205)", n)),
            dict(name="intake_wheels", axis="y", c=[0.187, 0, 0.093], role="intake", r=0.03,
                 sel=lambda n, c, d: d < 0.03 and abs(c[1]) < 0.125 and not re.search(r"^(5203|1117|1120|1121|1201|1205|2302)", n)),
            dict(name="roller_bar", axis="y", c=[0.127, 0, 0.040], role="intake", r=0.012,
                 sel=lambda n, c, d: d < 0.012 and abs(c[1]) < 0.14 and re.search(r"/(3618|2106)", n)),
        ],
        launcher=dict(kind="flywheel", motor=(0.144, 6000 * RPM), eff=0.9,   # 1:1 Yellow Jacket (19.2:1 converted, guide step 44)
                      radius=0.048,                                           # 96 mm hogback wheel used as the flywheel
                      elev_deg=74.0,              # curved hood plate G concentric with the flywheel releases the POLLEN up and back
                      exit_raw=[-0.150, 0.0, 0.225], exit_speed_factor=0.4835,  # CALIBRATE: shot_table.py --calibrate; calibrate_start_shot.py tips the HIVE at 0.46-0.52
                      spin_factor=0.5, feed_period=0.25,                      # "launches up to four POLLEN in quick succession"
                      default_rpm=1250 / 28 * 60, max_rpm=5800,               # example code: setVelocity(1250 ticks/s), 28 ticks/rev
                      flywheel_joint="flywheel"),
        intake_zone_raw=dict(pos=[0.21, 0.0, 0.055], size=[0.06, 0.13, 0.06]),
        eject_raw=[0.29, 0.0, 0.05],
        slots_raw=[[-0.055, 0.035, None], [-0.055, -0.035, None], [0.02, 0.035, None], [0.02, -0.035, None]],
        slot_probe_z=0.075,                                      # storage floor under the cover plate
        start_wall="audience",
        auto="shoot_from_wall",                                  # example StarterBotAuto: launch 10 s from the start, back up 120 mm
        extra_mass=[("REV Control Hub (required by the guide, not in the STEP)", 0.25, [-0.10, 0.0, 0.10])],
        known_mass=[(r"/5203-2402-\d+/.*body$", 0.20), (r"/5203-2402-\d+/.*Gearbox Barrel \(simple\)", 0.08),   # Yellow Jacket ~0.37 kg each
                    (r"/2000-0025-000[23]/.*(Topcase|Midcase|Botcase)$", 0.02)],
        notes="Hooded single-wheel shooter (96 mm hogback on a 1:1 Yellow Jacket); Gecko-wheel intake with servo funnel wheels.",
    ),
}

DEFAULT = "rev"


def get(key=None):
    key = key or DEFAULT
    if key not in DESIGNS:
        raise KeyError(f"unknown robot design {key!r}; choose from {', '.join(DESIGNS)}")
    return key, DESIGNS[key]


# ---------------------------------------------------------------------------------------------------------------
def resolve(key=None):
    """Everything the simulation needs for one design, in the final robot frame (see the module docstring)."""
    import json, pathlib
    sim = pathlib.Path(__file__).resolve().parents[1] / "sim"
    key, spec = get(key)
    links = json.load(open(sim / spec["links"]))
    r = dict(key=key, label=spec["label"], vendor=spec["vendor"], source=spec["source"], notes=spec["notes"],
             links=links["links"], wheels=links["wheels"], mesh_dir=spec["mesh_dir"], drive=spec["drive"],
             auto=spec["auto"], launcher=dict(spec["launcher"]))
    if key == "rev":     # the reconstruction pipeline (tools/build_robot.py) predates designs.py
        roles = dict(flywheel="flywheel", feeder="feeder", intake_low="intake", intake_high="intake")
        r["mechanisms"] = {k: dict(pos=p, axis="y", role=roles[k]) for k, p in links["axes"].items()}
        r.update(slots=spec["slots"], intake_zone=spec["intake_zone"], eject=spec["eject"],
                 footprint=dict(lo=[-0.218, -0.213], hi=[0.218, 0.213]), start=spec["start"])
        r["launcher"]["exit"] = spec["launcher"]["exit"]
        r["roller_cols"] = [("cylinder", [0.031, 0.13], links["axes"]["intake_low"]),
                            ("cylinder", [0.045, 0.06], links["axes"]["flywheel"])]
        r["shot_table"] = sim / "shot_table.json"
        return r
    r.update(mechanisms=links["mechanisms"], slots=links["slots"], intake_zone=links["intake_zone"],
             eject=links["eject"], footprint=links["footprint"], roller_cols=[])
    r["launcher"]["exit"] = links["launch_exit"]
    r["shot_table"] = sim / pathlib.Path(spec["links"]).parent / "shot_table.json"
    # Start (G304): touching the audience wall with the intake against it, launcher line centred on our HIVE
    # (AndyMark manual p.17; goBILDA's example AUTO also fires from the start position).
    wall, hive_x = 72 * IN, -0.324
    fp = links["footprint"]
    r["start"] = (hive_x - links["launch_exit"][1], -wall + fp["hi"][0] + 0.003, -math.pi / 2)
    return r
