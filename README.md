# BIOBUZZ Sim: a physics simulator for the FTC 2026–27 game

Drive a FIRST Tech Challenge starter robot around the 2026–27 **BIOBUZZ** field in a physics simulator,
from a desktop window or a web browser. Pick one of three starter robots: **REV**, **AndyMark** or **goBILDA**.
The AndyMark and goBILDA robots are built from the vendors' own CAD files.
Each robot drives, intakes and launches POLLEN into the HIVE, and every match is scored live by the
competition manual's rules.

<p align="center">
  <img src="docs/img/launch_gobilda.gif" width="720" alt="The goBILDA starter bot fires its four pre-loaded POLLEN into the red HIVE, which tips over">
</p>

![The BIOBUZZ field in the simulator](docs/img/field.png)

## Highlights

- **Physics** in [MuJoCo](https://mujoco.org):
  - motors with torque–speed curves, so the robots accelerate and turn at realistic speeds;
  - collision shapes taken from the CAD;
  - ball flight with drag and backspin;
  - a HIVE that tips when enough weight lands on its upper side.
- **Three robots, each built from its source CAD.** A conversion pipeline turns the vendor STEP files into
  simulation models: it places every part, estimates its mass, and identifies the wheels and moving
  mechanisms. Each launcher is tuned so that the vendor's own example autonomous shot scores, as it does
  on the real robot.
- **Full match flow:**
  - a 30 s AUTO, an 8 s transition and a 2:00 TELEOP;
  - every scoring rule from the manual: LEAVE, PARK, HIVE TIPs, CELL, FLOWER, GARDEN and the NECTAR bonus;
  - ranking points;
  - an automatic human player.
- **Play it in a browser.** A FastAPI server runs the physics and streams it to a three.js client over
  WebSockets. A robot picker and short scoring demos explain each rule as it happens. It deploys to
  Fly.io with one script.
- **Tested.** An automated test suite checks every robot: start position, size limit, driving, AUTO score,
  and a full scripted match.

## The robots

| | REV DUO Starter Bot | AndyMark Robits StarterBot | goBILDA FTC StarterBot |
|:-:|:-:|:-:|:-:|
| | ![REV](docs/img/robot_rev.png) | ![AndyMark](docs/img/robot_andymark.png) | ![goBILDA](docs/img/robot_gobilda.png) |
| **Launcher** | Flywheel; range set automatically from distance | Rubber-band catapult; fixed range | Hooded flywheel; range set automatically from distance |
| **Drive** | 6 wheels, chain-driven | 4 wheels (traction + omni) | 6 wheels (omni at the front) |
| **Mass (estimated)** | 7.4 kg | 7.1 kg | 6.6 kg |
| **Top speed (sim)** | 1.28 m/s | 1.09 m/s | 1.40 m/s |
| **Built-in AUTO** | 28 pts | 28 pts | 28 pts |
| **Scripted full match** | 46 pts | ~35 pts | 61 pts |

Each launcher in action, from the web version's "Launch" demo:

| REV | AndyMark | goBILDA |
|:-:|:-:|:-:|
| ![REV launch](docs/img/launch_rev.gif) | ![AndyMark launch](docs/img/launch_andymark.gif) | ![goBILDA launch](docs/img/launch_gobilda.gif) |

## How the vendor CAD becomes a simulated robot

```
vendor STEP assembly
   │  tools/step_to_parts.py         OpenCASCADE: walk the assembly, tessellate each part once, keep names and colours
   ▼
placed parts (names, meshes, transforms)
   │  tools/build_vendor_robot.py    sort parts into chassis, wheels and mechanisms; estimate masses from
   │                                 catalogue values and material density; build convex collision hulls;
   │                                 find where the intake, launcher exit and carried POLLEN sit
   ▼
MuJoCo model  ──  frc_sim/designs.py (motors, gear ratios, launcher)  ──  tools/calibrate_start_shot.py
```

The vendor STEP files are used unmodified. Where a vendor doesn't publish a number, such as a launcher's
exit speed, the sim uses a value that makes the vendor's own AUTO shot from its documented start position
score. The ranges that work are listed in [docs/TECHNICAL.md](docs/TECHNICAL.md).

## Study: where should each robot shoot from?

About 64,000 simulated shots map where each starter bot can score, with realistic parking error.
The full write-up is in **[docs/STRATEGY_STUDY.md](docs/STRATEGY_STUDY.md)**.

- **REV and goBILDA (flywheels)** score close to 100% from a wide band 1.0–1.2 m from the upward CELL, so
  the spot to pick is the one that saves the most driving.
- **AndyMark (catapult)** has a fixed range and scores only from a thin strip along the walls, at up to
  about 90%.
- **Which CELL is up matters:** with the far CELL up, the best spots are next to the red LOADING ZONE, and
  a collect-and-shoot trip from there takes about half as long.

<p align="center"><img src="docs/img/shot_map_gobilda.png" width="720" alt="goBILDA shot map: hit rate by field position for both HIVE states"></p>

## Quick start

Tested on Ubuntu with Python 3.11.

```bash
python -m venv .venv && .venv/bin/pip install mujoco==4.0.1 numpy   # the desktop driver station also needs Tk (python3-tk)
./run.sh                           # drive the REV bot
./run.sh --robot andymark          # or the AndyMark / goBILDA bot
./run.sh --robot gobilda --demo    # watch a scripted full match
.venv/bin/python tests/test_sim.py # run the test suite (about 5 min)
```

**Controls:**
- W/S/A/D: drive and turn;
- hold Space: shoot;
- hold G: auto-aim;
- E: intake on/off;
- M: start a match;
- R: reset;
- C: change camera.

The full list is in [docs/TECHNICAL.md](docs/TECHNICAL.md).

**Web version:**

```bash
.venv/bin/pip install -r requirements-web.txt
SIM_USER=me SIM_PASSWORD=secret .venv/bin/python web/server.py    # open http://localhost:8080
```

## Repository layout

```
frc_sim/   simulation: robots (designs.py), world (model.py), game physics and scoring, match flow, demos
web/       FastAPI server and three.js browser client
tools/     CAD conversion, field and robot builders, calibration, rendering, web export
sim/       generated MuJoCo models and meshes
cad/       BIOBUZZ field and REV robot CAD package
tests/     automated checks for all three robots
docs/      technical reference, strategy study and images
```

## Technical details

[docs/TECHNICAL.md](docs/TECHNICAL.md) covers:
- the scoring rules as implemented;
- how each robot is modelled;
- calibration;
- the parts that are simplified, such as the intakes and the feeding of balls into the launchers;
- deployment.

## Credits

- *FIRST*® Tech Challenge and BIOBUZZ are trademarks of *FIRST*.
- The robot designs are by REV Robotics, AndyMark and goBILDA. Their CAD remains their property and is
  used here for simulation.
- This is an independent project, not affiliated with or endorsed by any of them.
- Built with MuJoCo, OpenCASCADE (via CadQuery/OCP), trimesh, FastAPI and three.js.
