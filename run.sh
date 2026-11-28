#!/usr/bin/env bash
# Drive a starter bot (red) on the BIOBUZZ field. Extra args go to frc_sim.app (e.g. --robot gobilda --demo).
cd "$(dirname "$0")" && exec .venv/bin/python -m frc_sim.app "$@"
