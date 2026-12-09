"""Assemble the MuJoCo world: BIOBUZZ field (with pivoting hives and 56 game pieces) + the driven red
REV DUO FTC Starter Bot ("robot"). Optional idle robots (IDLE_ROBOTS, empty by default) would be full
collision bodies on free-rolling, back-EMF-braked wheels. Physical constants are collected here so they
are easy to audit."""
import json, math, pathlib
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
SIM = ROOT / "sim"

# ---------------------------------------------------------------- motors (REV datasheets)
HDHEX_STALL = 0.105                       # N m, REV HD Hex Motor (REV-41-1291), 12 V
HDHEX_FREE = 6000 * 2 * math.pi / 60      # rad/s
DRIVE_RATIO = 3.61 * 5.23                 # UltraPlanetary "20:1" = 4:1 (3.61) x 5:1 (5.23) cartridges
DRIVE_EFF = 0.80                          # two planetary stages + #25 chain
COREHEX_STALL, COREHEX_FREE = 3.2, 125 * 2 * math.pi / 60   # REV Core Hex Motor
LAUNCH_EFF = 0.9

# ---------------------------------------------------------------- contacts
TRACTION_FRICTION = 1.0                   # grip / traction tread on foam tiles
OMNI_FRICTION = 0.25                      # omni rollers: little resistance in any direction
PIECE_FRICTION = "0.6 0.005 0.002"
PIECE_SOLREF = "0.01 0.25"                # polyethylene foam skin, restitution ~0.45
TIMESTEP = 0.001

START = (-1.05, -1.607, -math.pi / 2)     # REV start (designs.py has each design's start)

# Extra idle robots, e.g. ("red2", "red", (-0.45, -1.607, -math.pi / 2)) or the blue pair mirrored through
# the field centre. Each would carry its pre-loads welded on board. Empty: only the driven robot is on the
# field, and the other pre-loads stay staged in the LOADING ZONES.
IDLE_ROBOTS = []
ROBOTS = [("robot", "red", None)] + IDLE_ROBOTS          # (root body name, alliance, start pose)
CAPACITY = 4                                             # G407: no more than 4 SCORING ELEMENTS controlled
# Carry slots on the polycarbonate launcher floor: the 84 mm strip is centred at y = -0.027 (CAD x = +27 mm;
# robot y = -CAD x), its flat top is at z = 0.101 and it curves up round the flywheel from x = -0.10.
SLOTS = [[-0.08, -0.027, 0.138], [-0.01, -0.027, 0.138], [0.06, -0.027, 0.138], [-0.12, -0.027, 0.140]]


def preload_owners(meta):
    """10.3.1/10.3.4: 4 pre-load POLLEN per robot, taken in order from each alliance's staged pre-loads."""
    left = {al: [p["name"] for p in meta["pieces"] if p["source"].startswith(f"{al} staged preload")] for al in ("red", "blue")}
    out = {}
    for name, al, _ in ROBOTS:
        out[name], left[al] = left[al][:CAPACITY], left[al][CAPACITY:]
    return out
ALLIANCE_RGBA = {"red": (0.85, 0.1, 0.1, 1), "blue": (0.1, 0.3, 0.9, 1)}


def _f(v):
    return " ".join(f"{x:.6g}" for x in v)


def build_xml(robot_pose=None, design=None):
    """MJCF for the field + the chosen robot design (frc_sim/designs.py)."""
    from .designs import resolve
    R = resolve(design)
    robot_pose = robot_pose or R["start"]
    meta = json.load(open(SIM / "field_meta.json"))
    L = R["links"]
    mesh_dir = R["mesh_dir"]
    assets, geoms = [], {}
    for ln, d in L.items():
        g = []
        for v in d["visuals"]:
            nm = "r_" + v["file"][:-4]
            assets.append(f'<mesh name="{nm}" file="{mesh_dir}/{v["file"]}"/>')
            g.append((nm, v["rgba"]))
        geoms[ln] = g
    hulls = []
    for h in L["chassis"]["hulls"]:
        nm = "r_" + h["file"][:-4]
        assets.append(f'<mesh name="{nm}" file="{mesh_dir}/{h["file"]}"/>')
        hulls.append(f'<geom class="robot_col" mesh="{nm}"/>')

    def vis(ln, origin):
        return "".join(f'<geom class="robot_vis" mesh="{nm}" rgba="{_f(c)}" pos="{_f(-np.asarray(origin))}"/>' for nm, c in geoms[ln])

    # drivetrain: one gearmotor per side, geared/chained/belted to every wheel on that side
    stall, free = R["drive"]["bare"]
    ratio, eff = R["drive"]["ratio"], R["drive"]["eff"]
    sides = {s: [w for w in R["wheels"] if w.startswith(f"wheel_{s}_")] for s in ("left", "right")}
    nside = len(sides["left"])
    ts_w = stall * ratio * eff / nside
    wf_w = free / ratio
    arm_w = 2e-5 * ratio ** 2 / nside
    mechs = R["mechanisms"]
    ch = L["chassis"]
    I = np.array(ch["inertia"])
    acts, eqs = [], []
    AX = dict(x="1 0 0", y="0 1 0", z="0 0 1")
    fp = R["footprint"]

    def robot_xml(name, alliance, pose):
        """name == "robot": the driven robot (motors, spinning mechanisms, intake/launch sites).
        Otherwise an idle robot: same chassis, mass and collision, wheels unpowered (motor leads
        braked = back-EMF damping), mechanisms fixed to the chassis."""
        driven = name == "robot"
        pre = "" if driven else name + "_"
        bodies = []
        for wn, w in R["wheels"].items():
            d = L[wn]
            fr = OMNI_FRICTION if w["kind"] == "omni" else TRACTION_FRICTION
            damp = 0.002 if driven else 0.002 + ts_w / wf_w
            bodies.append(f'''
      <body name="{pre}{wn}" pos="{_f(w['center'])}">
        <inertial pos="0 0 0" mass="{d['mass']:.4f}" diaginertia="{d['mass']*w['radius']**2/2:.6f} {d['mass']*w['radius']**2/2:.6f} {d['mass']*w['radius']**2/4:.6f}"/>
        <joint name="{pre}{wn}" type="hinge" axis="0 1 0" armature="{arm_w:.5f}" damping="{damp:.5f}"/>
        <geom class="wheel" size="{w['radius']:.4f} {w['width']/2:.4f}" euler="90 0 0" friction="{fr} 0.005 0.0001"/>
        {vis(wn, w['center'])}
      </body>''')
            if driven:
                acts.append(f'<general name="{wn}" joint="{wn}" ctrlrange="-1 1" gainprm="{ts_w:.4f}" biastype="affine" biasprm="0 0 {-ts_w / wf_w:.5f}"/>')
        for side, ws in sides.items():
            for wn in ws[1:]:
                eqs.append(f'<joint joint1="{pre}{wn}" joint2="{pre}{ws[0]}" polycoef="0 1 0 0 0" solref="0.004 1"/>')
        mech = ""
        if driven:   # mechanisms: spinning/swinging visual bodies; ball handling is in game.py
            for k, mm in mechs.items():
                d = L[k]
                Ik = np.array(d["inertia"])
                bodies.append(f'''
      <body name="{k}" pos="{_f(mm['pos'])}">
        <inertial pos="0 0 0" mass="{d['mass']:.4f}" diaginertia="{max(Ik[0,0],1e-5):.6f} {max(Ik[1,1],1e-5):.6f} {max(Ik[2,2],1e-5):.6f}"/>
        <joint name="{k}" type="hinge" axis="{AX[mm['axis']]}" damping="0.00002"/>
        {vis(k, mm['pos'])}
      </body>''')
            z = R["intake_zone"]
            mech = (f'<site name="intake_zone" type="box" pos="{_f(z["pos"])}" size="{_f(z["size"])}" rgba="0 0 1 0.15" group="4"/>'
                    f'<site name="launch_exit" pos="{_f(R["launcher"]["exit"])}" size="0.01" rgba="1 0 0 0.4" group="4"/>')
        else:        # idle: mechanism parts are fixed geometry, their mass lumped into the chassis
            mech = "".join(vis(k, (0, 0, 0)) for k in mechs)
        mass = ch["mass"] + (0 if driven else sum(L[k]["mass"] for k in mechs))
        roller_cols = "".join(f'<geom class="robot_col" type="{t}" size="{_f(sz)}" pos="{_f(pos)}" euler="90 0 0"/>'
                              for t, sz, pos in R["roller_cols"])
        cx = (fp["lo"][0] + fp["hi"][0]) / 2
        if R["key"] == "rev":
            sign_pos = [(0.0, sy * 0.222, 0.16) for sy in (-1, 1)]
        else:              # low on the sides, just above the wheels, so the mechanisms stay visible
            zs = 2 * max(w["radius"] for w in R["wheels"].values()) + 0.03
            sign_pos = [(cx, sy, zs) for sy in (fp["lo"][1] - 0.004, fp["hi"][1] + 0.004)]
        sh = 0.035 if R["key"] == "rev" else 0.025
        sign = "".join(f'<geom class="robot_vis" type="box" size="0.09 0.003 {sh}" pos="{_f(sp)}" rgba="{_f(ALLIANCE_RGBA[alliance])}"/>'
                       for sp in sign_pos)                                     # ROBOT SIGNS in the alliance colour
        x, y, yaw = pose
        return f'''
    <body name="{name}" pos="{x} {y} 0.001" euler="0 0 {math.degrees(yaw)}">
      <freejoint name="{name}"/>
      <inertial pos="{_f(ch['com'])}" mass="{mass:.4f}" fullinertia="{_f([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]])}"/>
      {vis('chassis', (0, 0, 0))}
      {''.join(hulls)}{roller_cols}{sign}
      {mech}
      {''.join(bodies)}
    </body>'''

    robots = robot_xml("robot", "red", robot_pose) + "".join(robot_xml(n, al, p) for n, al, p in IDLE_ROBOTS)
    # an idle robot carries its pre-loads on its launcher floor for the whole match: weld them to the chassis
    owners = preload_owners(meta)
    for n, _, _ in IDLE_ROBOTS:
        for k, piece in enumerate(owners[n]):
            eqs.append(f'<weld name="hold_{piece}" body1="{n}" body2="{piece}" relpose="{_f(R["slots"][k])} 1 0 0 0"/>')
    la = R["launcher"]
    for k, mm in mechs.items():
        if mm["role"] == "flywheel":
            fs, ff = la["motor"]
            acts.append(f'<general name="flywheel" joint="{k}" ctrlrange="-1 1" gainprm="{fs*la["eff"]:.5f}" biastype="affine" biasprm="0 0 {-fs*la["eff"]/ff:.7f}"/>')
        elif mm["role"] in ("intake", "feeder"):
            acts.append(f'<velocity name="spin_{k}" joint="{k}" kv="0.01" ctrlrange="-60 60"/>')
    pr, nr = meta["pollen"], meta["nectar"]
    xml = f'''<mujoco model="biobuzz_{R["key"]}">
  <compiler angle="degree" autolimits="true"/>
  <option timestep="{TIMESTEP}" integrator="implicitfast" cone="elliptic" density="1.204" viscosity="1.81e-5"
          solver="Newton" iterations="30" ls_iterations="10"><flag sleep="enable"/></option>
  <visual>
    <global offwidth="1920" offheight="1080" azimuth="120" elevation="-35"/>
    <quality shadowsize="4096"/>
    <map znear="0.005" zfar="60"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5"/>
  </visual>
  <default>
    <default class="vis"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="col"><geom contype="1" conaffinity="1" condim="3" group="3" mass="0" friction="0.6 0.005 0.0001" rgba="0.5 0.5 0.5 0.3"/></default>
    <default class="both"><geom contype="1" conaffinity="1" condim="3" group="1" mass="0" friction="0.6 0.005 0.0001"/></default>
    <default class="robot_vis"><geom type="mesh" contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="robot_col"><geom type="mesh" contype="1" conaffinity="1" condim="3" group="3" mass="0" friction="0.5 0.005 0.0001" rgba="0.2 0.6 1 0.3"/></default>
    <default class="wheel"><geom type="cylinder" contype="1" conaffinity="1" condim="3" priority="1" group="3" mass="0" rgba="0.1 0.1 0.1 1"/></default>
    <default class="piece"><geom type="sphere" condim="6" priority="1" friction="{PIECE_FRICTION}" solref="{PIECE_SOLREF}" fluidshape="ellipsoid" group="1"/>
      <default class="pollen"><geom size="{pr['radius']}" mass="{pr['mass']:.5f}" rgba="0.98 0.82 0.05 1"/></default>
      <default class="nectar_red"><geom size="{nr['radius']}" mass="{nr['mass']:.5f}" rgba="0.85 0.08 0.08 1"/></default>
      <default class="nectar_blue"><geom size="{nr['radius']}" mass="{nr['mass']:.5f}" rgba="0.08 0.25 0.9 1"/></default>
    </default>
  </default>
  <include file="field.xml"/>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.33 0.36 0.4" rgb2="0.08 0.09 0.11" width="512" height="512"/>
    {''.join(assets)}
  </asset>
  <worldbody>
    <light name="key" directional="true" pos="1 -2 6" dir="-0.2 0.35 -1" diffuse="0.7 0.7 0.7" castshadow="true"/>
    <camera name="overview" pos="0 -4.6 3.6" xyaxes="1 0 0 0 0.62 0.78"/>
    {robots}
  </worldbody>
  <equality>{''.join(eqs)}</equality>
  <actuator>{''.join(acts)}</actuator>
</mujoco>'''
    return xml


def load_model(**kw):
    """Compile the world. The XML goes to a per-process file first (parallel workers loading at once must
    never read a half-written file), then is moved to sim/_world_<design>.xml for inspection."""
    import mujoco, os
    path = SIM / f"_world_{kw.get('design') or 'rev'}.xml"
    tmp = path.with_name(f"{path.stem}.{os.getpid()}.tmp.xml")
    tmp.write_text(build_xml(**kw))
    try:
        return mujoco.MjModel.from_xml_path(str(tmp))
    finally:
        os.replace(tmp, path)
