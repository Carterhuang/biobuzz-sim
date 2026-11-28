# BIOBUZZ field and REV starter robot — CAD review

Revision 3 · 24 November 2026 · Units: millimetres (STEP), metres in GLB export.

## Outcome and intended use

Two reconstructed solid CAD assemblies, built through three modeling passes and compared against the manuals. These are useful for layout review, component identification, and further CAD development. They are **not the official FIRST field CAD or REV manufacturing CAD**, and are not a fabrication-ready replica or validated physics model.

The field assembly contains 385 named components. The robot contains 535 named components. Component counts include modeled subpieces (such as chain links and spokes) and are **not a purchasing BOM**. All 920 final component shapes pass OpenCascade validity checks. See `step_roundtrip.json` for STEP export/re-import verification.

Open `field.html` and `robot.html` in separate browser tabs. Both work offline: rotate, zoom, choose views, toggle layers, inspect components, and compare against manual excerpts. The hive slider is a kinematic illustration, not a physics simulation. The robot explosion control separates functional groups, not an assembly sequence.

## Sources

1. User-supplied **BIOBUZZ Competition Manual TU10**, 175 pages: pp63–74 (field dimensions), pp83–84 (staging), and Section 12 (robot rules).
2. **REV 2026–27 DUO FTC Starter Bot Build Guide**, 126 pages, linked from REV's current starter-bot resource page. Local source filename ended `Build_Guide_1567.pdf`.
   https://www.revrobotics.com/content/technical-resources/DUO/FTC-Kickoff-Concepts/2026-27/2026-27_REV_DUO_FTC_Starter_Bot-Build_Guide_1567.pdf
3. **FIRST BIOBUZZ Event Field Setup Guide V1.0**, 30 pages, linked directly from TU10 p63, used to cross-check flower locations, tape and initial hive poses.
   https://ftc-resources.firstinspires.org/ftc/archive/2027/field/eventfieldguide
4. Vendor original model links were identified, but the public Onshape robot viewer remained blank in this environment. No vendor-native geometry was imported. The delivered shapes are reconstructions.

## Iteration log

| Pass | Compared against | Findings and changes |
|---|---|---|
| 1: primary geometry | Field pp63–74,83; REV pp3–4,50–51,83–84,106,121–125 | Built the 36-tile field, perimeter, zones, A-frame, pentagonal cells, flowers and 56 game pieces. Built robot structural rails, six-wheel drivetrain, inclined intake, feeder and flywheel. Visual comparison identified missing flower backstops and robot finishing mechanisms, plus a hive mouth about 22 mm above the nominal opening height. |
| 2: detailed assembly | Field pp70–73; REV pp5–9,41–49,59,83,103,106,121–122 | Lowered the cell geometry 25 mm in its neutral local frame, reducing mouth-height discrepancy to under 0.4 mm. Added flower collars/backstops, cell rails and tag carriers; robot channel holes, chain representation, pollen pusher, brackets and screw heads. Side-view review identified a launcher-floor / flywheel intersection and front-wheel face mismatch. |
| 3: clearance and final review | REV pp4,83–84,106,121–125; independent solid measurements | Rebuilt the launcher floor as a 329 mm developed strip with an inferred curved path that clears the flywheel; changed front traction wheels to perforated faces; modeled the pollen pusher in a folded reference pose. Re-measured the solid geometry, checked ball and mechanism counts, and tested the browser top/side/compare controls. |

## Independent dimensional audit

31 measurements/count checks pass their declared tolerances. The tests measure generated solid bounds or transformed mesh geometry; they do not constitute a complete tolerance stack-up or verification of all placements. The source's field dimensions are nominal, generally ±25.4 mm unless noted. Exact nominal part sizes are modeled more tightly than that, but real fields and hardware vary.

| Assembly | Feature | Target | Measured | Error | Tolerance | Basis |
|---|---|---:|---:|---:|---:|---|
| field | Tile count | 36.000 | 36.000 | 0.000 | 0.000 | TU10 p64 |
| field | Floor span including 1.2 mm outer seam allowance | 3657.600 | 3657.600 | 0.000 | 0.010 | TU10 p64 |
| field | Tile thickness | 15.000 | 15.000 | 0.000 | 0.010 | TU10 p64 |
| field | Pivot center height | 1116.330 | 1116.330 | 0.000 | 0.010 | TU10 p70 |
| field | Hive center spacing | 647.700 | 647.700 | 0.000 | 0.010 | TU10 p71 |
| field | Flower count | 4.000 | 4.000 | 0.000 | 0.000 | TU10 p72 |
| field | Flower top surface height | 546.100 | 546.100 | 0.000 | 0.010 | TU10 p73 |
| field | Flower retrieval clearance | 90.170 | 90.170 | 0.000 | 0.010 | TU10 p73 |
| field | Upward cell mouth bottom rim center | 1358.900 | 1358.561 | 0.339 | 25.400 | TU10 p71 |
| field | Upward cell opening peak (rim allowance) | 1666.240 | 1667.668 | 1.429 | 25.400 | TU10 p71 |
| field | Total staged balls | 56.000 | 56.000 | 0.000 | 0.000 | TU10 pp83–84 |
| field | garden pollen diameter | 71.120 | 71.120 | 0.000 | 0.001 | TU10 p74 |
| field | reserve nectar diameter | 91.440 | 91.440 | 0.000 | 0.001 | TU10 p74 |
| robot | 408 mm C-channel | 408.000 | 408.000 | 0.000 | 0.010 | REV build guide pp52-74 |
| robot | 420 mm chassis | 420.000 | 420.000 | 0.000 | 0.010 | REV build guide pp82-83 |
| robot | 248 mm chassis cross | 248.000 | 248.000 | 0.000 | 0.010 | REV build guide p76 |
| robot | 323 mm upper | 323.000 | 323.000 | 0.000 | 0.010 | REV build guide pp114-119 |
| robot | 278.5 mm launcher | 278.500 | 278.500 | 0.000 | 0.010 | REV build guide pp87-94 |
| robot | 218 mm upper | 218.000 | 218.000 | 0.000 | 0.010 | REV build guide p115 |
| robot | 225 mm inclined | 225.000 | 225.000 | 0.000 | 0.010 | REV build guide pp102,122; inclination inferred |
| robot | 308 mm intake hex | 308.000 | 308.000 | 0.000 | 0.010 | REV build guide pp98-100 |
| robot | 252 mm flywheel shaft | 252.000 | 252.000 | 0.000 | 0.010 | REV build guide p106 |
| robot | 252 mm feeder shaft | 252.000 | 252.000 | 0.000 | 0.010 | REV build guide pp108-110 |
| robot | Drive wheel positions | 6.000 | 6.000 | 0.000 | 0.000 | REV pp83–84 |
| robot | Flywheel grip tires | 2.000 | 2.000 | 0.000 | 0.000 | REV p106 |
| robot | Flywheel 90T gears | 4.000 | 4.000 | 0.000 | 0.000 | REV p106 |
| robot | Feeder grip wheels | 4.000 | 4.000 | 0.000 | 0.000 | REV p109 |
| robot | Intake flap hubs | 8.000 | 8.000 | 0.000 | 0.000 | REV pp99–100 |
| robot | Traction nominal tire diameter | 90.000 | 90.000 | 0.000 | 0.010 | REV p83 |
| robot | Bent floor developed length (faceted approximation) | 329.000 | 328.964 | 0.035 | 0.200 | REV p4: 329 x 84 mm blank |
| robot | Flywheel-to-floor minimum radial clearance | 65.000 | 65.000 | 0.000 | 0.500 | Inferred geometry sanity check; not a REV specification |

Count rows are unitless; other rows are in mm. The floor-clearance target is an engineering sanity check for the reconstruction, not a published REV specification.

## Fidelity and remaining differences

| Area | Modeled | Remaining approximation |
|---|---|---|
| Field layout | 144 in square, 6×6 tile arrangement, alliance areas, loading zones, gardens, four flowers, red/blue hive locations and initial ball staging | Tile seams simplified to narrow straight gaps; perimeter rail cross-sections, wall height and mount hardware reconstructed from illustrations. |
| Hive geometry | 30° poses, 25.5 in center spacing, 20×14 in pentagonal mouths, 12.04 in depth, 18.84 in separation, nominal opening height | Rim fillets, pivots, zig-zag connector detail, ballast and damper mechanics simplified. Tag carrier plates are included, **actual AprilTag patterns are not encoded**. Lowest underside detail was not independently matched. |
| Flowers | 21.5 in top height, 4 in top opening, 2.79 in bottom opening, 3.55 in retrieval height, green pipes, rear posts and backstops | Round rings approximate molded plate outlines; exact pipe OD, mounts, screw layout and backstop bends are inferred. |
| Robot structure | Specified channel sizes, cut lengths, shaft lengths, wheel types/order, major mechanism topology | Hole patterns, bracket shapes, shaft collars, bearings and motor/servo enclosures are simplified; placement coordinates and intake angle are inferred from PDF images. |
| Robot ball handling | Two 90 mm flywheel grip tires, four 90T flywheel gears, four 1 in feeder wheels, eight intake flap hubs, polycarbonate panels | Gear teeth are visual profiles rather than involute manufacturing geometry. Flaps are simplified. The launcher-floor bend is inferred; no ball trajectory, compliant contact or motor simulation was performed. |
| Robot completion | Control hub, battery, motors, feeder servo, pusher servo, signs, representative fasteners and transmission | Full wiring, hundreds of individual nuts/bolts, detailed commercial parts and exact chain link engagement are omitted. It is not an exact fastener-count reconstruction. |

The REV guide's top-level BOM and later assembly-specific lists do not always agree in quantity (e.g. grip wheels). For the visible drivetrain and launcher, the reconstruction follows the assembly-specific instructions on pp83–84 and p106. Do not order from the modeled component count.

## Acceptance conclusion

The final field has the correct major layout, scoring structures and staged-piece counts and matches the selected nominal dimensions. The robot has the specified structural cut lengths and recognizable mechanism arrangement, with source-based wheel and roller counts. This is a **reviewable reference-CAD milestone**. A fabrication-grade match would require exporting the vendor's original CAD or obtaining missing part drawings and exact placement dimensions. Iterating further solely against unscaled PDF perspectives would not justify claiming sub-millimetre robot-assembly accuracy.

## Files and regeneration

- `field.step`, `robot.step`: named, colored solid assemblies for CAD software.
- `field.glb`, `robot.glb`: mesh assemblies, suitable for visualization/import; not simulation-ready URDFs.
- `field.html`, `robot.html`: self-contained offline browser viewers with reference excerpts.
- `field_preview.png`, `robot_preview.png`: CAD-generated overview renders; transparent skins hidden to expose structure.
- `build_cad.py`: editable parametric reconstruction source (CadQuery 2.7).
- `measured_audit.json`, `*_validation.json`, `step_roundtrip.json`: validation evidence.

Regenerate in a Python environment with `cadquery==2.7.0`:

```bash
python build_cad.py --revision 3 --out output
python audit.py
```

Source PDF excerpts remain attributed to FIRST / REV Robotics. Rendered reconstruction and implementation were generated for this task.
