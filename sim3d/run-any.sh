#!/bin/sh
# Runs an auton on any robot built from its CAD (sim3d/README.md, "Any robot"):
#   sh sim3d/run-any.sh ROBOT "Auton Name" --start X,Y,HEADING [--code FOLDER] [options as sim3d/run-sim3d.sh]
#   sh sim3d/run-any.sh ROBOT --check       which code port is which motor, and what to check
cd "$(dirname "$0")/.."
if [ ! -x sim3d/.deps/venv/bin/python ]; then
  echo "The CAD tools aren't set up yet. Run this once first:  sh sim3d/setup.sh cad"
  exit 1
fi
exec sim3d/.deps/venv/bin/python -I sim3d/tools/run_any.py "$@"
