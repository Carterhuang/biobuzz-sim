#!/usr/bin/env bash
# Regenerate every derived asset from the CAD on the Desktop.
#   REV DUO robot + field: the reconstructed BIOBUZZ CAD package (JSON meshes)
#   AndyMark / goBILDA robots: the vendors' STEP assemblies (tessellated with OpenCASCADE from the
#   FRC sim's CadQuery venv; this project's .venv has no OCC)
set -euo pipefail
cd "$(dirname "$0")/.."
D=${1:-$HOME/Desktop/FIRST_competition_2027}
OCC_PY=${OCC_PY:-$HOME/frc2026_sim/.venv/bin/python}
rm -rf cad/BIOBUZZ_CAD && cp "$D/BIOBUZZ_CAD_Package.zip" cad/ && unzip -oq cad/BIOBUZZ_CAD_Package.zip -d cad/
.venv/bin/python tools/build_robot.py      # REV links, masses, hulls, visuals
.venv/bin/python tools/build_field.py      # field, hives, pieces, metadata
mkdir -p cad_src/andymark cad_src/gobilda
unzip -oq "$D/AndyMark_BIOBUZZ_CAD.zip" -d cad_src/andymark
unzip -oq "$D/goBILDA_StarterBot_2026_27_CAD.zip" -d cad_src/gobilda
"$OCC_PY" tools/step_to_parts.py cad_src/andymark/AndyMark_BIOBUZZ/AndyMark_BIOBUZZ.step cad_src/andymark/parts
"$OCC_PY" tools/step_to_parts.py cad_src/gobilda/goBILDA_StarterBot_2026_27/goBILDA_StarterBot_2026_27.step cad_src/gobilda/parts
.venv/bin/python tools/build_vendor_robot.py andymark
.venv/bin/python tools/build_vendor_robot.py gobilda
.venv/bin/python tools/shot_table.py all    # flywheel speed vs distance per design
.venv/bin/python tools/export_web.py        # browser scenes, one per design
