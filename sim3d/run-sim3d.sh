#!/bin/sh
# Builds the 3D simulator from your code and runs an autonomous routine on a simulated robot, with the
# field's goals, Cups and Pins as solid 3D bodies (MuJoCo). Writes a 3D replay to sim3d/out/.
# Usage: sh sim3d/run-sim3d.sh "Auton Name" --start X,Y,HEADING [options]
#   The options are the 2D simulator's (sh sim/run-sim.sh --help). These are only for the 3D one, set before
#   the command (those that describe the robot are ESTIMATES until measured: sim3d/README.md):
#     SIM3D_AUTON_SPEED=0.5          drive the autons at half speed (AUTON_SPEED in include/config.hpp stays as it is)
#     SIM3D_LIFT_IN_PER_DEG=0.0131   inches the claw rises per lift motor degree
#     SIM3D_GRIP=0.9                 wheel grip forward (the pull test in TODO.md)
#     SIM3D_SIDE_GRIP=0.2            wheel grip sideways
#     SIM3D_SIDE_MODEL=2d            sideways, the 2D simulator's small skid instead of the omni rollers' drag
#     SIM3D_LIFT_IDLE=hold           the lift holds its height at 0 V instead of sinking
#     SIM3D_PRELOAD=none             start with nothing in the claw (default: a pin, the alliance's colour)
#     SIM3D_FIELD=FILE.json          pieces added, moved or taken off, and blocks (sim3d/tools/field.py)
#     SIM3D_TRACE=100                print the robot's state every 100 ms (for checking the simulator)
# Every number, with what it means: sim3d/settings.json; with sliders: sh sim3d/app.sh. More in sim3d/README.md.
# First time: sh sim3d/setup.sh (downloads MuJoCo and three.js).
set -e
cd "$(dirname "$0")/.."
if [ ! -f sim3d/.deps/mujoco/VERSION ] || [ ! -f sim3d/.deps/three/VERSION ]; then
  echo "MuJoCo and three.js aren't downloaded yet. Run this once first:  sh sim3d/setup.sh"
  exit 1
fi
. sim/find-compiler.sh
mkdir -p sim3d/build sim3d/out

# Your src/ files and RW's code, with the PROS headers replaced by the simulator's stand-in (as in sim/run-sim.sh)
rm -rf sim3d/build/include sim3d/build/pros
mkdir -p sim3d/build/include sim3d/build/pros/pros
for entry in include/*; do
  case "$entry" in
    include/api.h|include/pros) ;;
    *) cp -R "$entry" sim3d/build/include/ ;;
  esac
done
for header in include/api.h include/pros/*; do
  case "$header" in
    include/pros/error.h|include/pros/colors.h|include/pros/colors.hpp) cp "$header" sim3d/build/pros/pros/ ;;
    *) echo '#include "pros-sim.h"' > "sim3d/build/pros/${header#include/}" ;;
  esac
done
SPEED_FLAGS=$(python3 -I sim3d/tools/auton_speed.py sim3d/build/include)  # SIM3D_AUTON_SPEED
SOURCES=$(find src -name '*.cpp' ! -path 'src/rw/*' | sort)
MUJOCO="$(pwd)/sim3d/.deps/mujoco"
"$CXX" -std=gnu++20 -O2 -w $CXXFLAGS $SPEED_FLAGS -DRW_SIM_PROS -I sim3d/build/include -I sim3d/build/include/rw -I sim3d/build/pros -I sim/pros -I sim \
  -I "$MUJOCO/include" $SOURCES sim/rw/*.cpp sim3d/engine3d.cpp sim/sim-main.cpp \
  -L "$MUJOCO/lib" -lmujoco -Wl,-rpath,"$MUJOCO/lib" -o sim3d/build/rw-sim3d -pthread
# What is on the field, changed (sim3d/tools/field.py)
if [ -n "$SIM3D_FIELD" ]; then
  SIM3D_MODEL_DIR=$(python3 -I sim3d/tools/field.py "${SIM3D_MODEL_DIR:-sim3d/model}" "$SIM3D_FIELD")
  export SIM3D_MODEL_DIR
fi
sim3d/build/rw-sim3d "$@"
