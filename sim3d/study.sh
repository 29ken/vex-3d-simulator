#!/bin/sh
# How far to trust a simulated auton, and fitting it to a real run log:
#   sh sim3d/study.sh spread|compare ... (sim3d/tools/study.py says how)
cd "$(dirname "$0")/.."
if [ ! -x sim3d/.deps/venv/bin/python ]; then
  echo "The CAD tools aren't set up yet. Run this once first:  sh sim3d/setup.sh cad"
  exit 1
fi
exec sim3d/.deps/venv/bin/python -I sim3d/tools/study.py "$@"
