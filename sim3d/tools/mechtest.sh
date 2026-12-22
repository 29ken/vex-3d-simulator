#!/bin/sh
# Builds and runs sim3d/tools/mechtest.cpp: the 3D simulator's lift, ratchet, flaps and claw on their own, driven
# with fixed voltages (no robot code). Usage: sh sim3d/tools/mechtest.sh [flip|lift|claw|intake|all] [replay name]
set -e
cd "$(dirname "$0")/../.."
. sim/find-compiler.sh
MUJOCO="$(pwd)/sim3d/.deps/mujoco"
mkdir -p sim3d/build
"$CXX" -std=gnu++20 -O2 -w $CXXFLAGS -DRW_SIM_PROS -I include -I include/rw -I sim/pros -I sim -I "$MUJOCO/include" \
  sim3d/tools/mechtest.cpp -L "$MUJOCO/lib" -lmujoco -Wl,-rpath,"$MUJOCO/lib" -o sim3d/build/mechtest -pthread
sim3d/build/mechtest "$@"
