# Technical reference: BIOBUZZ MuJoCo sim

One red FTC starter bot on the BIOBUZZ field, simulated in MuJoCo 4.0.1. You pick which vendor's
starter bot to drive: REV, AndyMark or goBILDA. No other robots are on the field. Scoring follows the
BIOBUZZ Competition Manual TU10.

| Robot (`--robot`) | CAD source | Launcher | Intake |
|---|---|---|---|
| `rev`: REV DUO Starter Bot | reconstruction in `BIOBUZZ_CAD_Package.zip` (not REV's CAD) | flywheel (HD Hex 1:1), 72° rear exit, auto-range | paddles on a Core Hex |
| `andymark`: Robits StarterBot | AndyMark's STEP, unmodified (`AndyMark_BIOBUZZ_CAD.zip`, standard variant) | rubber-band catapult ("coaxial flinger") on the left side, wound by a 50.9:1 NeveRest; fixed range | band rollers on a servo, gravity hopper |
| `gobilda`: FTC StarterBot 3200-2627-0003 | goBILDA's STEP, unmodified (`goBILDA_StarterBot_2026_27_CAD.zip`) | hooded 96 mm hogback flywheel on a 1:1 Yellow Jacket, ~74° rear exit, auto-range | 48 mm Gecko wheels + roller bar, servo funnel wheels |

All three fire out of the rear. The field comes from the reconstructed package.

> BIOBUZZ is a **FIRST Tech Challenge** (FTC) game: 12 ft field, 2v2 alliances, 18 in robots.
> It is not an FRC game.

```bash
./run.sh            # drive the REV bot yourself (click the "BIOBUZZ driver station" window first)
./run.sh --robot andymark          # ... or the AndyMark / goBILDA bot (--robot gobilda)
./run.sh --robot gobilda --demo    # watch a full 2:38 match played by the scripted driver
.venv/bin/python tools/record.py out.webm [--cam field]   # offscreen video (WebM plays on stock Ubuntu)
.venv/bin/python tests/test_sim.py                        # headless checks, all three robots (~5 min)
./tools/build_all.sh                                      # regenerate every asset from the zips
```

**Controls** (the driver station window must have focus):

| Key | Action |
|---|---|
| W / S | Drive |
| A / D | Turn |
| Shift | Slow mode |
| Space (hold) | Shoot |
| G (hold) | Auto-aim at the red CELL that is facing up |
| E | Intake on/off |
| Q (hold) | Eject |
| F | Auto-range on/off |
| Up / Down | Manual flywheel rpm (flywheel robots) |
| M | Start match |
| R | Reset |
| C | Camera: starts on the field view (mouse orbits and zooms), then free, chase |
| Esc | Quit |

**Every launcher fires out of the rear (away from the intake).** To shoot, point the back of the robot at the hive.
The AndyMark catapult has a fixed range: shoot from the wall spot AndyMark documents (intake against the wall,
launcher lined up with the HIVE), which is where it starts. The HUD shows the distance and the sweet spot.

`media/demo_match.webm` is a recorded match (57 red points, 2 HIVE TIPS, LEAVE and both PARKs). It predates
the launcher-floor and settled-start fixes, so a demo run now differs in detail: seeds 0-4 score 43-63 with
1-2 TIPS.

## Match and scoring (manual §10)

- **Periods:** 30 s AUTO, 8 s transition (robot disabled), 2:00 TELEOP.
- **Points (Table 10-2):**

  | Achievement | Points |
  |---|---|
  | LEAVE | 3 |
  | PARK in LOADING ZONE (AUTO and TELEOP) | 5 each |
  | HIVE TIP | 20 |
  | POLLEN/NECTAR left in the upward CELL | 2 each |
  | Owned FLOWER | 2 per piece |
  | Bottom NECTAR bonus | 5 |
  | GARDEN | 1 each |

- **Ranking points (Tables 10-2 and 10-3, "All Other Events" thresholds):**

  | RP | Earned for |
  |---|---|
  | WIN / TIE | 3 / 1 |
  | SWARM | the alliance's LEAVE + PARK points total ≥ 16 |
  | POLLINATOR 1 | ≥ 4 TIPS |
  | POLLINATOR 2 | ≥ 7 TIPS |

  The HUD shows both alliances' RP live (provisional until the match ends) and in the final panel.
  With one active robot, SWARM is out of reach: LEAVE 3 + two PARKs 10 = 13.
- **TIP:** counted when the hive moves to the other stable state and its damper reaches the frame (within 2° of the stop). Tips completed before TELEOP count as AUTO.
- **Human player (G426/G427):** red NECTAR is entered into the LOADING ZONE automatically, one per red TIP, and all remaining NECTAR at 60 s left.
- **Robots present:** only the red robot you drive. It starts at the audience wall and carries its 4 pre-loads.
  The other pre-load POLLEN (red 5–8, blue 1–8) stay staged in the LOADING ZONES, where the robot can collect them.
  Blue scores only what its staged pieces earn (10).
  - Idle robots can be added back in `frc_sim/model.py` (`IDLE_ROBOTS`): each is a pushable body that carries
    its pre-loads welded on board, and LEAVE and PARK are assessed for every robot.
- **Built-in AUTO:**
  - REV: backs off the wall (LEAVE), aims at the upward CELL, fires the 4 pre-loads, then PARKs.
  - AndyMark and goBILDA: as in their example AUTOs, fire the 4 pre-loads from the start position, then back off
    the wall (LEAVE). The sim adds a PARK, routed round the HIVE frame. All three score 28 in AUTO.

## The AndyMark and goBILDA robots

Both are built straight from the vendors' STEP assemblies:
1. `tools/step_to_parts.py` (OpenCASCADE XDE) walks the assembly tree, tessellates each distinct part once
   and records every placed instance with its name, colour and placement. CadQuery's importer rejects these
   files (repeated component names); the XDE reader does not need the names to be unique.
2. `tools/build_vendor_robot.py <design>` rotates the CAD into the robot frame and splits it into links (chassis,
   wheels, moving mechanisms). Mechanism membership, wheel positions and frames are in `frc_sim/designs.py`.
   Masses are catalogue values for motors, battery and hub where known, otherwise part volume × material density.
   Collision is convex hulls of the structural parts. Curved sheets such as the hoods are cut into ~4.5 cm pieces
   first, so their hulls don't fill the ball path.

| | AndyMark | goBILDA |
|---|---|---|
| Mass (estimated) | 7.07 kg | 6.61 kg, incl. a 0.25 kg Control Hub the guide requires but the STEP omits |
| Footprint, height | 0.438 × 0.449 m, 0.444 m | 0.452 × 0.426 m, 0.305 m |
| Drive (vendor code) | 2 × NeveRest 19.2:1, no external gearing, 3 in wheels: traction at the launcher end, powered omnis at the intake | 2 × Yellow Jacket 19.2:1, 30T:30T + chain to six 96 mm wheels: hogbacks, omnis at the intake |
| Measured top speed | 1.09 m/s (free 1.35) | 1.40 m/s (free 1.57) |
| Launch | Arm on a free bushing pair, pulled by 4 bands. The winding arm on the same shaft drags it round once per motor turn and lets go; the POLLEN rides the 0.175 m hood arc and leaves at 55° from 0.30 m up. 1 shot/s (example code: WIND = 0.65 for 1 s) | The POLLEN wraps round the underside and back of the flywheel inside the curved plate and leaves at ~74° from 0.23 m up. The example code runs 1250 ticks/s (2680 rpm) |
| Carry slots | 1 in the cradle at the bottom of the hood + 3 on the hopper ramp | 4 on the storage floor ahead of the flywheel |
| Start (G304) | intake against the audience wall, launcher line on the red HIVE (AndyMark manual: "up against the field wall with the launcher centered on the goal") | the same, launcher centred |

**Calibrated, not documented:**
- **Exit speeds.** The vendors give no exit speeds. Each was set so that the vendor's own AUTO shot, fired from
  its documented start, lands in the CELL. `tools/calibrate_start_shot.py` fires that shot in the full match world:
  - AndyMark catapult: the HIVE tips for 9.0–9.75 m/s, so 9.4 m/s is used.
  - goBILDA: the HIVE tips for exit-speed factors 0.46–0.52; `shot_table.py --calibrate` independently gives
    0.4835, which is used.
- **AndyMark colours.** The AndyMark STEP has no real colours, so parts are coloured by catalogue look:
  aluminium, clear polycarbonate, black bands.
- **Abstracted mechanisms.** As with REV, the intake, hopper/windmill feed and band/roller contact are abstracted.
  Only the catapult arm and winder, flywheels and rollers are animated. The AndyMark flower mechanism is static.

## What is physically simulated

| Item | Model |
|---|---|
| Field | 487 static geoms from `field.json`. Perimeter panels and CELL skins get thicker collision so fast pieces cannot tunnel through. FLOWER rings use box segments, so pieces pass through their openings. |
| HIVES | Hinged bodies on the 43.95 in pivots with ±30° damper stops and a bi-stable over-centre detent. They tip from the weight and impact of the pieces actually sitting in the CELL, and a tipping CELL dumps its contents onto the field. |
| Pieces | 40 POLLEN (⌀2.8 in) and 16 NECTAR (⌀3.6 in) as free bodies with rolling resistance, bounce, drag and Magnus lift. FLOWER stacks feed down physically when the bottom one is taken. |
| Robot | 7.4 kg from part volumes and catalogue masses. 62 convex collision hulls. 6 wheels: omni (rear, low friction), grip (middle), traction (front). |
| Drive | One HD Hex + "20:1" UltraPlanetary (18.9:1) per side, chained to all three wheels, with a linear torque–speed curve. Measured 1.28 m/s against a 1.50 m/s free speed. |
| Launcher | HD Hex 1:1 flywheel. Exit speed comes from the simulated flywheel speed, and each shot takes angular momentum out of it. |

**Abstracted:** the compliant intake paddles and the pinch between flywheel and floor can't be modelled credibly from this CAD.
- A POLLEN at the intake mouth is taken into storage: at most 4 (G407), carried on the launcher floor.
- Launching releases a stored POLLEN at the rear exit at 72° elevation.
- NECTAR (91 mm) doesn't fit the starter bot's 66 mm flywheel gap, so the robot can only push it.

## Calibration knobs (estimates — tune against the real hardware)

`frc_sim/game.py`:
- `HIVE_HOLD_TORQUE` (0.25 N·m). With it, the staged 3 NECTAR plus ~3 POLLEN tip the hive; an empty CELL needs ~9 POLLEN.
- `LAUNCH_ELEV` (72°)
- `EXIT_SPEED_FACTOR`
- `SPREAD_*`
- `INTAKE_PERIOD`

`frc_sim/model.py`:
- friction values
- `PIECE_SOLREF` (bounce)
- `DRIVE_EFF`

`tools/build_field.py`:
- piece masses (`POLLEN_KG`, `NECTAR_KG`)
- hive damping

Rerun `tools/shot_table.py` after changing anything about the launcher or the pieces.

## Assumptions and limits

- **Sources:** the CAD is a reconstruction from the manual and the REV build guide, not FIRST's field CAD or REV's robot CAD. Robot placements, the intake angle and the launcher floor bend are inferred, so the 72° launch direction is inferred too.
- **Piece masses:** the manual doesn't give them. They are scaled by volume from AndyMark's 5 in ResisDent ball (71 g): POLLEN 12.4 g, NECTAR 26.4 g.
- **Hive mass:** the CAD hive's centre of mass sits ~0.14 m above the pivot, which would lock it with ~4 N·m. The real hive tips with a few pieces, so it must be ballasted near neutral. The COM is moved onto the pivot and the detent supplies the bi-stability. A tip takes about 4 s with the estimated 6 kg hive; a lighter real hive would snap faster.
- **CAD fixes:**
  - The package placed the 8 GARDEN POLLEN 10 mm inside the perimeter wall. `build_field.py` moves them out and logs it in `sim/field_meta.json`.
  - The FLOWER bottom ring ID (2.79 in) is slightly smaller than a POLLEN, so the collision ID is widened by 2 mm to avoid starting overlaps.
- **Start state:** the CAD stacks each FLOWER's POLLEN in a straight column, which slumps in the wider tube. Every game therefore starts from a state settled for 1.5 s, computed once and cached (`Game._settle`); the restore resets all solver state, so every game from the same pose and seed plays out identically.
- **AprilTags:** carrier plates only. The package has no tag images, so vision can't be tested.
- **Not modelled:** fouls and penalties, and the other three robots.

## Layout

```
cad/          BIOBUZZ package (STEP, GLB, JSON, viewers, review)
cad_src/      vendor STEP zips unpacked + tessellated parts (AndyMark, goBILDA); not in git or the image
sim/          generated: field.xml, field_meta.json, REV meshes/links, shot_table.json,
              robots/<design>/ (links, part masses, shot table), meshes/<design>/
frc_sim/      designs.py (the three robots), model.py (world/physics), game.py (control, pieces, hives,
              scoring, flywheel and catapult), match.py (periods, human player, AUTO, Table 10-2),
              demo.py (scripted TELEOP), scenarios.py (scoring demos), app.py (viewer + driver station)
tools/        cadjson, build_robot (REV), step_to_parts + build_vendor_robot (AndyMark, goBILDA), build_field,
              shot_table, calibrate_start_shot, cad_preview, render, record, export_web, build_all.sh
tests/        test_sim.py
```

Python env: `.venv` (Anaconda 3.11 base) with mujoco 4.0.1, trimesh, numpy/scipy, pillow, imageio.

## Web version (browser client + server-side physics)

**Scoring demos** (web page buttons, `frc_sim/scenarios.py`): short scripted scenes that each show one rule with a caption while the live score updates. Each resets the field and plays in practice mode. Driving or Reset stops one.

| Button | Shows |
|---|---|
| Hive tip | POLLEN dropped into the upward CELL (+2 each) until the HIVE tips (+20) and dumps |
| Launch | The robot backs off, auto-aims and fires its 4 pre-loads into the CELL |
| Flower | Red NECTAR makes red the owner (2 per piece + 5 bottom bonus); blue NECTAR on top takes ownership, red keeps the bonus |
| Garden | Two POLLEN set in the red GARDEN strip (+1 each) |
| Leave + park | LEAVE (3), PARK (5 in AUTO + 5 at the end), and why one robot cannot reach SWARM's 16 |

The scenes take their extra POLLEN from the blue-side FLOWERS, which score nothing without NECTAR.

**Robot picker:** the REV / AndyMark / goBILDA buttons at the top of the panel switch the robot. This resets the
field, and the browser remembers the choice. Each design has its own scene file (`web/static/scene_<design>.json/.bin`).

`web/server.py` runs one copy of the same simulation per browser session and streams body poses over a WebSocket at 30 Hz. The browser (`web/static/`, three.js, vendored) renders the scene exported by `tools/export_web.py` and sends key state.
- **Login:** HTTP Basic auth on every request (`SIM_USER`/`SIM_PASSWORD`); the WebSocket checks a signed HttpOnly session cookie.
- **Limits:** `MAX_SESSIONS` concurrent sims (default 3; 2 on Fly). Idle sessions close after 15 min.

```bash
# local
SIM_USER=me SIM_PASSWORD=secret .venv/bin/python web/server.py     # http://localhost:8080
docker build -t biobuzz-web . && docker run -p 8080:8080 -e SIM_USER=me -e SIM_PASSWORD=secret biobuzz-web

# Fly.io (one dedicated vCPU; stops when nobody is connected)
curl -L https://fly.io/install.sh | sh && ~/.fly/bin/flyctl auth login     # once
./deploy.sh                                                                  # -> https://<app>.fly.dev
```

`deploy.sh` reads the login from `.deploy-credentials` (mode 600, git-ignored) and stores it as Fly secrets. After changing the model, rerun `tools/export_web.py` before deploying. `cad_src/` (the vendor STEP files, ~560 MB) stays out of the image and git.
