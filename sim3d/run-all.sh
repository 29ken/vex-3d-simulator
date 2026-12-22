#!/bin/sh
# Runs every route in sim3d/routes.txt in the 3D simulator, each from its own start, several at once, and prints
# what each one did. Usage:
#   sh sim3d/run-all.sh                       your code, the robot model as it is
#   sh sim3d/run-all.sh --all                 every auton in your code (RW's list), each from where it says it
#                                             starts, instead of the list in sim3d/routes.txt
#   sh sim3d/run-all.sh --cad ROBOT.step      first rebuild the robot from a new CAD export (sim3d/README.md,
#                                             "A new CAD"; needs sh sim3d/setup.sh cad once)
#   sh sim3d/run-all.sh --seed 2              anything after goes to every run (sh sim/run-sim.sh --help)
# --all and --cad come first, in that order. The 3D simulator's options (SIM3D_GRIP=... and the rest,
# sim3d/README.md) work in front of it as usual.
# A line of sim3d/routes.txt with only a name (no start) starts where the auton itself says it does: RW's pose as the
# auton begins (its setPose()), read by a 0.05 s run first. An auton that never sets its pose can't be placed that
# way: it is left out, with a note (give it a start in sim3d/routes.txt).
# Writes sim3d/out/: each route's replay (.html), its log (.txt) and results (.json), and the list it ran
# (routes-run.txt), summary.txt and index.html (links to each replay), and prints the summary.
set -e
cd "$(dirname "$0")/.."
all=0
if [ "$1" = "--all" ]; then all=1; shift; fi
if [ "$1" = "--cad" ]; then
  if [ ! -f "$2" ]; then echo "No CAD file: $2"; exit 1; fi
  if [ ! -x sim3d/.deps/venv/bin/python ]; then echo "Rebuilding the robot needs Python's CAD tools. Run this once first:  sh sim3d/setup.sh cad"; exit 1; fi
  sim3d/.deps/venv/bin/python -I sim3d/tools/build-robot.py --step "$2"
  shift 2
fi
mkdir -p sim3d/out
# Build once (run-sim3d.sh builds your code, then only lists the autons)
sh sim3d/run-sim3d.sh --list > sim3d/out/autons.txt

# What is on the field, changed (sim3d/tools/field.py)
if [ -n "$SIM3D_FIELD" ]; then
  SIM3D_MODEL_DIR=$(python3 -I sim3d/tools/field.py "${SIM3D_MODEL_DIR:-sim3d/model}" "$SIM3D_FIELD")
  export SIM3D_MODEL_DIR
fi

# The list to run: name|start a line (start empty: from the auton)
list=sim3d/out/routes-run.txt
if [ $all -eq 1 ]; then
  sed -n 's/^  \(.*[^ ]\) *$/\1|/p' sim3d/out/autons.txt > "$list.in"
else
  grep -v '^[[:space:]]*\(#\|$\)' sim3d/routes.txt > "$list.in" || true
fi

# Where an auton says it starts: a 0.05 s run from a free spot on the field (the bottom wall's start), its log's line
probe_dir=$(mktemp -d "${TMPDIR:-/tmp}/sim3d-probe.XXXXXX")
probe() {
  sim3d/build/rw-sim3d "$1" --start -4.86,-62.61,0 --time 0.05 --out "$probe_dir/probe.html" < /dev/null 2>/dev/null |
    sed -n "s/.*The auton's own start (RW's pose as it began): //p"
}
: > "$list"
while IFS='|' read -r name start; do
  name=$(echo "$name" | sed 's/^ *//;s/ *$//')
  start=$(echo "$start" | tr -d ' ')
  if [ -z "$start" ]; then
    start=$(probe "$name")
    case "$start" in
      ''|0.00,0.00,*) echo "Left out \"$name\": it doesn't set its start on the field (setPose()); give it one in sim3d/routes.txt"; continue ;;
    esac
    echo "\"$name\" starts where it says: $start"
  fi
  echo "$name|$start" >> "$list"
done < "$list.in"
rm -f "$list.in"
rm -rf "${probe_dir:?}"

JOBS=${SIM3D_JOBS:-6}
n=0
while IFS='|' read -r name start; do
  file=$(echo "$name" | tr ' ' '-')
  rm -f "sim3d/out/$file.json"
  sim3d/build/rw-sim3d "$name" --start "$start" --out "sim3d/out/$file.html" "$@" < /dev/null > "sim3d/out/$file.txt" 2>&1 &
  n=$((n + 1))
  if [ $((n % JOBS)) -eq 0 ]; then wait; fi
done < "$list"
wait
python3 -I sim3d/tools/summary.py "$list" sim3d/out
