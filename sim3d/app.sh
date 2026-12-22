#!/bin/sh
# The app: put in a robot's CAD (STEP), check what it found, put in the code, run its autons, watch them.
#   sh sim3d/app.sh
cd "$(dirname "$0")/.."
if [ ! -f sim3d/.deps/mujoco/VERSION ] || [ ! -x sim3d/.deps/venv/bin/python ]; then
  echo "Setting up (once; it downloads the physics engine and the CAD tools)..."
  sh sim3d/setup.sh cad || exit 1
fi
exec sim3d/.deps/venv/bin/python -I sim3d/app/server.py "$@"
