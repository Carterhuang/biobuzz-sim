# Where should each starter bot shoot from? A simulation study

*BIOBUZZ (FTC 2026–27) · REV DUO, AndyMark Robits and goBILDA starter bots · December 2026*

This study measures, in the physics simulator, where on the field each starter bot can shoot from and score,
and how reliably. It has two parts:

1. **Shot maps (complete).** About 64,000 simulated shots from 6,534 floor positions, for both states
   of the HIVE.
2. **Match strategy with reinforcement learning (running).** A learning agent decides what to collect,
   where to shoot from and when to park, and is compared against a search over scripted strategies.
   The results will be added here when the runs finish.

## Summary

| | REV DUO Starter Bot | AndyMark Robits StarterBot | goBILDA FTC StarterBot |
|---|---|---|---|
| **Launcher** | Flywheel, auto-range | Rubber-band catapult, fixed range | Hooded flywheel, auto-range |
| **Distance that scores** ¹ | 0.9–1.4 m | 1.45–1.65 m (narrow) | 0.85–1.45 m |
| **Spots at ≥ 90%** ² | 36 / 36 | 0 / 1 | 52 / 38 |
| **Best hit rate** ² | 100% | 83% / 92% | 100% |
| **Vendor / scripted spot** ³ | 88% / 100% | 54% | 96% |
| **Best place to shoot** | Along the end wall on the upward CELL's side, 1.0–1.2 m from the CELL | Against the end wall, about 1.5–1.6 m from the CELL, toward the red side wall | Anywhere in a wide band 1.0–1.2 m from the CELL |

¹ Horizontal distance from the launch exit to the CELL, among spots scoring ≥ 80% with parking error.
² Per HIVE state: audience-end CELL up / far-end CELL up. "With parking error" means the robot is off by
3 cm (1σ) and its heading by up to ±2°.
³ The spot each vendor's example AUTO shoots from (AndyMark, goBILDA) or the sim's scripted driver uses (REV).
24 shots each.

**Main findings:**

- **The two flywheel robots score reliably from a wide band.** REV and goBILDA land close to 100% of shots
  from dozens of spots about 1.0–1.2 m from the upward CELL. Their auto-range absorbs parking error, so
  where to shoot from is mostly about saving driving time, not accuracy.
- **The AndyMark catapult is precision-limited.** Its range is fixed, so it only scores from a strip about
  10 cm wide at one distance from the CELL, and even there 1 shot in 5 to 10 misses. Its documented AUTO
  spot hit 54% in this study, while spots further along the same wall reached 83–92%. **Caveat:** the
  catapult's launch speed in the sim is an estimate, so the exact best distance on a real robot will differ.
  The shape of the result (a thin strip along the walls) holds.
- **Which CELL is up changes the best spot and the cycle time.** Each HIVE tip flips which CELL faces up.
  When the far CELL is up, the best spots sit next to the red LOADING ZONE, and a collect-and-shoot trip
  from there takes about 5–6 s for goBILDA and REV. When the audience CELL is up, the same trip takes
  9–11 s.
- **Shooting across the HIVE doesn't work.** From the sides of the HIVE (along the field's x axis), shots
  hit the HIVE frame or the raised CELL. All good spots are on the upward CELL's side.

## Method

### The simulator

The study runs in this repository's MuJoCo simulation of the BIOBUZZ field. The two vendor robots are
converted from their published CAD, and the REV robot from the game's CAD package. Ball flight includes
drag and backspin, and balls bounce off the HIVE frame, the CELL walls and the FLOWERS. Each launcher is
calibrated so that its vendor's documented AUTO shot scores (see [TECHNICAL.md](TECHNICAL.md)).

### Shot maps

[`tools/shot_map.py`](../tools/shot_map.py) tests every point of a 10 cm grid covering the field:
- 1,089 robot positions;
- both HIVE states (audience-end CELL up, far-end CELL up);
- all three robots.

For each position:

1. **Place and aim.** The robot is placed with its rear launcher aimed at the upward CELL, as the driver's
   auto-aim would leave it.
2. **Check it fits.** The robot is allowed to settle for 0.3 s. If it moves, tilts or touches a field
   element, the spot counts as "doesn't fit".
3. **Fire.** One ball is fired through the full match physics:
   - flywheel robots: at the auto-range speed for that distance, from the robot's shot table;
   - catapult: at its one fixed speed.

   Each shot includes the launcher's normal variation: ±3–4% in speed and ±1.5° in direction (1σ).
4. **Score.** A shot counts as a hit if the ball comes to rest inside the upward CELL.

Each spot gets two hit rates, each over 24 shots:
- **nominal:** robot exactly on the spot and perfectly aimed;
- **realistic:** plus parking error (position 3 cm 1σ, heading uniform within ±2°, the auto-aim deadband).

All rates in this report are the realistic ones unless labelled otherwise. To save time, a spot that missed
all of its first 4 shots is recorded as 0% without the full count.

**Precision:** 24 shots per spot puts the 95% confidence interval at roughly ±15–20 points for rates near
50–80%. A spot measured at 100% is very likely above 86%. Spots within about 10 points of each other should
be treated as tied.

**Cycle estimate** (used for the numbered spots on the maps): a rough time for one trip that collects
4 balls at the red LOADING ZONE, drives to the spot, fires them all and drives back. It's computed as
2 × straight-line distance ÷ (0.7 × the robot's measured top speed), plus 3 s to collect, 1 s to aim and
the launcher's firing time. It ignores routing round the HIVE frame and FLOWERS, and assumes the balls come
from the LOADING ZONE side. Read it as a ranking hint, not a prediction.

## Results

How to read the maps:
- The field is seen from above, with red's side on the left. The red star is the upward CELL being shot at.
  The red and blue outlines are the two HIVEs, green circles are FLOWERS, and dashed boxes are the
  LOADING ZONES.
- Each coloured square is a spot the robot can shoot from; the colour is its hit rate with parking error.
- Grey squares are spots where the robot doesn't fit (walls, the HIVE A-frame). White squares never scored.
- Red numbered circles are the top 3 spots for LOADING-ZONE cycles.

### REV DUO Starter Bot

![REV shot map](img/shot_map_rev.png)

- **Scoring band:** an arc 0.9–1.4 m from the upward CELL, on that CELL's side of the HIVE. 36 spots score
  ≥ 90% for each HIVE state.
- **Most accurate spots (100%):**
  - audience CELL up: (−1.03, −1.53), (−0.63, −1.53), (+0.17, −1.53);
  - far CELL up: (−1.23, +1.37), (−1.13, +1.47), (−1.03, +1.47).
- **The scripted driver's spot**, (−1.15, ±1.58), scores 88% with the audience CELL up and 100% with the far
  CELL up. It's already close to optimal for accuracy.
- **Best spot for loading-zone cycles:** (−1.23, +1.37) with the far CELL up: 100%, about 6.4 s per trip,
  about 37 hits per minute.

### AndyMark Robits StarterBot

![AndyMark shot map](img/shot_map_andymark.png)

- **Scoring band:** a thin strip 1.45–1.65 m from the CELL, mostly along the end walls. Only 1–3 spots per
  HIVE state reach 80%.
- **Most accurate spots:**
  - audience CELL up: (−1.13, −1.53), 83%;
  - far CELL up: (+0.17, +1.57), 92%, and (−1.23, +1.57), 88%.
- **AndyMark's documented AUTO spot**, against the wall at (−0.48, −1.59) and 1.39 m from the CELL, scores
  54% with parking error and 63% without. Its AUTO still tips the HIVE because 4 shots at that rate are
  enough. The same wall, about 0.65 m further toward the red side wall, is both more accurate and closer to
  the LOADING ZONE.
- **Practical point:** because its range is fixed, a catapult robot should use a wall as a reference to
  park repeatably. The strip of good spots runs along the walls, which suits that.
- **Calibration caveat:** the catapult's 9.4 m/s exit speed was chosen so its documented AUTO scores. Any
  speed from 9.0 to 9.75 m/s also does that, and each would move the good strip by several centimetres.
  On a real robot, measure the catapult's range first; this map then tells you to look for that distance
  along the walls.

### goBILDA FTC StarterBot

![goBILDA shot map](img/shot_map_gobilda.png)

- **Scoring band:** the widest of the three, 0.85–1.45 m from the CELL. 52 spots score ≥ 90% with the
  audience CELL up, and 38 with the far CELL up.
- **Most accurate spots (100%):**
  - audience CELL up: (−0.73, −1.53), (−0.63, −1.53), (−0.63, −1.43);
  - far CELL up: (−0.93, +1.37), (−0.33, +1.47), (−0.83, +1.37).
- **goBILDA's documented AUTO spot**, against the wall at (−0.32, −1.57) and 1.09 m from the CELL, scores
  96%.
- **Best spots for loading-zone cycles:** (−1.43, +1.07) and (−1.33, +1.17) with the far CELL up: 88–92%,
  about 5.5 s per trip, about 39 hits per minute. That's the fastest cycle of the three robots.

## What this means for match strategy

1. **Flywheel robots (REV, goBILDA): choose the spot for travel time.** There are many 100% spots, so pick
   the one closest to where your balls are. With the far CELL up, that's near the red LOADING ZONE.
2. **Plan around tips.** A tip flips which CELL is up and moves the best spots to the other end of the
   field. A team that times its tips so that the far CELL is up while it cycles from the LOADING ZONE gains
   time. This is the kind of trade-off Part 2 is designed to find.
3. **Catapult robot (AndyMark): repeatable parking beats a shorter trip.** Its hit rate falls off sharply
   away from the good strip, so a wall-referenced spot at the right distance is worth a longer drive.

## Part 2: match strategy with reinforcement learning (in progress)

Part 1 measures single shots. A match also involves decisions about collecting, timing and parking, so
Part 2 measures whole matches.

- **Decisions, not motor commands.** The agent picks among 9 macro-actions:
  - collect 1, 2, 3 or 4 balls;
  - shoot from one of 4 candidate spots for the CELL that's up: the scripted driver's spot and three spots
    from the shot maps (most accurate, best cycle, most central);
  - park.

  The existing driving, collecting and aiming code carries each action out
  ([`frc_sim/strategy.py`](../frc_sim/strategy.py)).
- **Training:** PPO (Stable-Baselines3), with one episode per full match. AUTO uses the built-in routine,
  which scores 28 for every robot. The reward is the points scored after AUTO. It trains for 30,000
  decisions per robot ([`tools/rl_strategy.py`](../tools/rl_strategy.py)).
- **Baseline it has to beat:** a search over 24 scripted strategies (shoot spot × balls collected before
  shooting × when to park), plus the original scripted driver. All are compared on the same 16 match seeds,
  which training never uses.
- **Fixes made while building it:** the scripted driver dithered between two equally close balls, and got
  stuck when a FLOWER ring caught inside the robot's frame. Both are fixed in the macro-action driver.

**Status:** the runs were interrupted by a machine restart and are running again. The results table will be
added here when they finish.

## Limitations

- **These are simulation results.** Ball contact, the launchers' exit speeds and the robots' masses are
  modelled or estimated, not measured on real robots. Each launcher is calibrated from a single documented
  shot.
- **Intakes and feeding are simplified.** A ball inside the robot's intake zone is collected, and stored
  balls are fired from the launch exit. The real mechanisms are not physically simulated.
- **One robot on the field.** There's no alliance partner and no opponent, so the study says nothing about
  defence, traffic or sharing the HIVE.
- **10 cm grid, 24 shots per spot.** That's fine for the flywheels' wide bands, but coarse for the catapult's
  roughly 10 cm strip, which is why AndyMark's documented spot was measured separately.

## Reproduce

```bash
.venv/bin/python tools/shot_map.py all --grid 0.10 --n 24     # shot maps, ~30 min on 22 cores
python tools/plot_shot_map.py                                  # heatmaps + rankings (needs matplotlib)
setsid nohup tools/run_strategy_study.sh &                     # Part 2, ~5-6 h; log in sim/analysis/study.log
```

The raw results are in `sim/analysis/`: `shot_map_<robot>.json` (every spot) and `best_spots.json`
(rankings).
