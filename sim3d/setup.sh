#!/bin/sh
# Downloads MuJoCo (the physics engine, free, Apache 2.0) and three.js (draws the 3D replays, free, MIT) into
# sim3d/.deps, for sim3d/run-sim3d.sh. Run once per computer: sh sim3d/setup.sh. Needs python3 (for pip),
# curl and an internet connection.
# Nothing is installed anywhere else; delete sim3d/.deps to remove it.
#
# sh sim3d/setup.sh cad: also Python's CAD tools, into sim3d/.deps/venv, for rebuilding the robot from a new CAD
# export (sh sim3d/run-all.sh --cad ROBOT.step). Only needed for that.
set -e
cd "$(dirname "$0")"
if [ "$1" = "cad" ]; then
  if [ ! -x .deps/venv/bin/python ]; then python3 -m venv .deps/venv; fi
  # The versions the robot and field builders were written and checked with
  .deps/venv/bin/python -m pip install -q cascadio==0.1.1 trimesh==5.2.5 numpy==2.5.5 scipy==1.18.1 shapely==2.2.0 \
    networkx==3.7 coacd==1.0.14 fast-simplification==0.2.0 mujoco==4.2.0
  echo "Python's CAD tools are ready in sim3d/.deps/venv"
fi
VERSION=4.2.0
DEPS=.deps
THREE_VERSION=0.159.0  # the last three.js with a one-file build, which each replay page carries inside it
THREE_SHA512=eCmhlLGbBgucuo4VEA9IO3Qpc7dh8Bd4VKzr7WfW4+8hMcIfoAVi1ev0pJYN9PTTsCslbcKgBwr2wNZ1EvLInA==  # npm's

if [ -f "$DEPS/three/VERSION" ] && [ "$(cat "$DEPS/three/VERSION")" = "$THREE_VERSION" ]; then
  echo "three.js $THREE_VERSION is already in sim3d/$DEPS"
else
  rm -rf "$DEPS/three" "$DEPS/three-download"
  mkdir -p "$DEPS/three" "$DEPS/three-download"
  curl -sfL "https://registry.npmjs.org/three/-/three-$THREE_VERSION.tgz" -o "$DEPS/three-download/three.tgz"
  if [ "$(openssl dgst -sha512 -binary "$DEPS/three-download/three.tgz" | base64 | tr -d '\n')" != "$THREE_SHA512" ]; then
    echo "The three.js download doesn't match its published checksum: not using it."
    rm -rf "$DEPS/three-download"
    exit 1
  fi
  tar -xzf "$DEPS/three-download/three.tgz" -C "$DEPS/three-download" package/build/three.min.js package/LICENSE
  mv "$DEPS/three-download/package/build/three.min.js" "$DEPS/three-download/package/LICENSE" "$DEPS/three/"
  echo "$THREE_VERSION" > "$DEPS/three/VERSION"
  rm -rf "$DEPS/three-download"
  echo "three.js $THREE_VERSION is ready in sim3d/$DEPS/three"
fi

if [ -f "$DEPS/mujoco/VERSION" ] && [ "$(cat "$DEPS/mujoco/VERSION")" = "$VERSION" ]; then
  echo "MuJoCo $VERSION is already in sim3d/$DEPS"
  exit 0
fi
rm -rf "$DEPS/download" "$DEPS/mujoco"
mkdir -p "$DEPS/download" "$DEPS/mujoco"
# The mujoco-core Python wheel for this computer holds the C library and its headers.
python3 -m pip download "mujoco-core==$VERSION" --no-deps --only-binary=:all: -d "$DEPS/download" -q
WHEEL=$(ls "$DEPS/download"/mujoco_core-*.whl | head -1)
mkdir -p "$DEPS/download/unpacked"
unzip -q -o "$WHEEL" 'mujoco/include/*' 'mujoco/libmujoco*' -d "$DEPS/download/unpacked"
cp -R "$DEPS/download/unpacked/mujoco/include" "$DEPS/mujoco/include"
mkdir -p "$DEPS/mujoco/lib"
cp "$DEPS/download/unpacked/mujoco/"libmujoco* "$DEPS/mujoco/lib/"
# One plain name to link against. On a Mac the library says it lives at
# @rpath/mujoco.framework/Versions/A/..., so it is put there under lib/ (rather than changed).
LIB=$(ls "$DEPS/mujoco/lib"/libmujoco* | head -1)
case "$LIB" in
  *.dylib)
    WHERE=$(otool -D "$LIB" | tail -1 | sed 's|^@rpath/||')
    mkdir -p "$DEPS/mujoco/lib/$(dirname "$WHERE")"
    mv "$LIB" "$DEPS/mujoco/lib/$WHERE"
    ln -sf "$WHERE" "$DEPS/mujoco/lib/libmujoco.dylib" ;;
  *) ln -sf "$(basename "$LIB")" "$DEPS/mujoco/lib/libmujoco.so" ;;
esac
echo "$VERSION" > "$DEPS/mujoco/VERSION"
rm -rf "$DEPS/download"
echo "MuJoCo $VERSION is ready in sim3d/$DEPS/mujoco"
