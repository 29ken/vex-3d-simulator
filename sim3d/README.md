# 3D simulator

Runs an auton with real 3D physics, MuJoCo, on this Mac: the robot from the V4 CAD, the
field from the official field CAD, and the 73 Cups and Pins on it (and the preload) as solid bodies. It runs the same
code as the robot and the 2D simulator (`sim/`): the routes, RW's moves and the MCL, the
claw, lift and toggle code. Then it reports what the claw took, where it let each piece go,
what ended up on each goal, and where RW thought the robot was. It also writes a 3D replay you
can turn and zoom.

The 2D simulator is quicker and checks the routes' moves. This one checks what the 2D one
can't:
- Whether a piece lands on its goal, and how far it was dropped.
- Whether the robot's frame hits a goal or a piece.
- How the omni wheels slide.
- Whether the lift holds its height.

## Set up (once per computer)

```
sh sim3d/setup.sh
```

Downloads MuJoCo 4.2.0 (the physics, free, Apache 2.0) and three.js r159 (draws the
replays, free, MIT) into `sim3d/.deps/`. Nothing is installed anywhere else. It needs
python3 (for pip), curl and the internet; after that, no internet.

## Run

```
sh sim3d/run-sim3d.sh "Red Left 4" --start -62.61,-6.78,90
```

The same `--start` positions and auton names as the 2D simulator (see the main README).
`--time`, `--seed`, `--ideal` (no sensor noise or IMU drift) and `--out` work as there.
`--frame`, `--goal-seat`, `--walls`, `--size` and `--profile` don't apply: the robot here is
`model/robot.xml`, the field is always the full Override field, and the drive is the motor
model below. Like the 2D simulator it builds your code first (about 20 s); a 15 s route then
takes about 2 s.

It prints RW's log as usual, then:
- **What happened:** each toggle flip (where the robot's back was), each piece the claw took,
  and each one it let go. For a let-go over a goal: how far off the goal's middle it was,
  and how high its bottom was above the top of whatever was on that goal (`cleared by`, or
  `too low`). It also says how many lift degrees would have cleared it by 0.3 in.
- **On the goals at the end:** what is on each goal, and the pin halves showing. A half
  counts unless it is down inside a goal or inside a cup's gray half (game manual <SC3>).
- **The lift sank:** how far the lift came down while the code had it at 0 V (see below).
- The **replay**: `sim3d/out/<auton>.html`. Open it in a browser. Drag to turn, scroll to
  zoom, shift-drag to move. Click a line under "What happened" to jump there. Add
  `#t=5.3&camera=top` to the address to open at 5.3 s, seen from above.
  Times are the program's clock, the same as the route's own log: the auton starts about
  1 s in, after `initialize()`.

### Options for the 3D simulator only

Set before the command, e.g. `SIM3D_SIDE_GRIP=0.3 sh sim3d/run-sim3d.sh ...`:

| Option | Default | What it does |
|---|---|---|
| `SIM3D_LIFT_IN_PER_DEG` | 0.0131 | Inches the claw rises per lift motor degree |
| `SIM3D_GRIP` | 0.9 | Wheels' grip forward (the pull test in `TODO.md`) |
| `SIM3D_SIDE_GRIP` | 0.2 | Omni wheels' drag sideways, as a fraction of the weight |
| `SIM3D_SIDE_MODEL=2d` | off | Sideways, the 2D simulator's small skid instead (see below) |
| `SIM3D_LIFT_IDLE=hold` | off | The lift holds its height at 0 V instead of sinking (see below) |
| `SIM3D_PRELOAD=none` | a pin | Start with nothing in the claw |
| `SIM3D_TRACE=100` | off | Print the robot's state every 100 ms, with what it touches |

## What it simulates

- **Drive:** 3 blue motors per side, with the V5 motor's torque falling as it speeds up and
  its current limit; 0.4 V of friction, as in the 2D simulator. Each side's wheels grip the
  tiles up to `SIM3D_GRIP` times their share of the weight and slip past that. The share
  changes as the robot speeds up, brakes or turns. The encoders count the wheels' turns, so
  slip and slides fool RW's odometry the way they would on the robot.
- **Omni wheels sideways:** the rollers roll, so what holds the robot sideways is only their
  drag, `SIM3D_SIDE_GRIP`. Here that drag is the same at any sideways speed, like the
  rollers' bearing friction. Then in a turn made while moving, the front wheels roll sideways
  one way and the back wheels the other, so their drag cancels, and the robot slides outward
  until its middle moves sideways faster than the wheels swing. That is about 4 in for each
  radian it turns (half the 8.5 in wheelbase), at any speed; a turn on the spot doesn't
  slide. The drive encoders can't see it, and there is no sideways tracking wheel: only the
  MCL can notice. If instead the drag grows with sideways speed, the robot curves with only a
  small skid: that is the 2D simulator's model (`lateral_skid`), `SIM3D_SIDE_MODEL=2d` here.
  **Which one the robot is closer to is this simulator's biggest unknown.** The first bend of
  Red Left 4 at full speed shows it (`TODO.md`, section 6).
- **Lift:** the two lift motors (the ratchet motor's help going up is left out) raise the
  claw `SIM3D_LIFT_IN_PER_DEG` per degree, against its weight and a held piece's.
  `lift.cpp` sends `lift.move(0)` once the lift gets there. PROS's documentation says a
  voltage command doesn't use the motor's brake mode, so HOLD doesn't hold it. Here, 0 V
  brakes the motors (shorted windings) and the lift sinks under its weight, about 1 in/s with
  these estimates. `SIM3D_LIFT_IDLE=hold` holds it instead, as `lift.brake()` would. If the
  code is changed to call `lift.brake()`, this simulator holds it with no option.
- **Claw**, by rule (its rollers are a draft in the CAD): with the rollers pulling in, the
  lowest piece standing within 2 in of the claw's middle and up to 2.6 in past where it is held
  is pulled back to 6.25 in ahead of the centre (`CLAW_REACH`) and held. A stack goes
  together: a pin in a cup rides in it. Held, the motor stalls and draws its stall current,
  which is how `claw.cpp` knows it has gripped. Opening lets go once the claw is half open;
  what it lets go of falls where the physics takes it.
- **Pieces and goals:** every Cup and Pin is a solid body with its own shape. Mass and
  inertia come from the CAD (44 g per cup half, 48 g per pin half, at the ESTIMATED density
  of 1.05 g/cm³). Goals, stands, loaders and toggles are fixed solid parts. Pieces in the
  CAD's places settle to within 0.4 in. A pin in a goal or cup sits up to 0.33 in higher than
  in the CAD, because the slots its tabs fit in aren't modelled.
- **Distance sensors:** rays into the 3D field, at each sensor's height. They see goals,
  walls, pieces, and a piece in the claw. Noise and delay are as in the 2D simulator.
- **IMU:** the robot's real turn, with the 2D simulator's error and drift.
- **Toggle:** the flaps aren't simulated (`flipToggle()` just waits, as in the 2D
  simulator). Each flip checks the robot is there: its back within 1 in of the wall, under 10
  degrees off square, its centre on the toggle's 25.84 in bar.

## Estimates

Numbers not measured on the robot. Each is labelled in the code; `TODO.md` says how to
measure the ones that matter most.

| Estimate | Value | From | Measure it |
|---|---|---|---|
| Robot weight | 15 lb (6.8 kg) | guess | weigh it (`TODO.md`, section 2) |
| Forward grip | 0.9 | 11111Y's video, 350 in/s² | pull test (`TODO.md`, section 2) |
| Sideways grip | 0.2 | omni rollers' bearing and foam drag, reasoned | sideways pull (`TODO.md`, section 2) |
| Lift inches per degree | 0.0131 | V4 CAD: winch on 0.5 in spacers, 3 cascade stages | claw height at two lift readings (`TODO.md`, section 3) |
| Lift at 0 V | sinks | PROS documentation | raise it and let go (`TODO.md`, section 3) |
| Claw catch | 2 in either side | the routes' comments | `TODO.md`, section 3, catch width |
| Claw rollers' shape | V4 CAD rollers, solid 2.0 to 2.4 in out | draft CAD | when the claw is built |
| Preload | one pin, the alliance's colour | the 2-half count on the alliance goal | ask the drive team |
| Piece weight | 96 g a pin, 88 g a cup | CAD volume x 1.05 g/cm³ | kitchen scale |
| 5.5W motor stall torque | 0.5 N·m | about half an 11W motor | - |

## What the first runs showed (2026-12-21)

All 12 routes, in two set-ups. These depend on the estimates above, so read them as "what to
check at practice", not as results:
1. **As modelled** (sideways grip 0.2, the lift sinks at 0 V): in every route the preload is let
   go at 2.40 s beside its goal, 7.3 in from its middle. The first bend into the goal turns
   about 90 degrees at 35 to 45 in/s, and the robot slides wide; RW's odometry doesn't see it.
   With sideways grip from 0.1 to 0.5 it still misses: below about 0.3 it slides, above that
   the rollers' drag holds back the turn and it runs wide. Separately, the lift sinks 0.7 to
   3 in during a route.
2. **The 2D simulator's skid, with the lift holding** (`SIM3D_SIDE_MODEL=2d
   SIM3D_LIFT_IDLE=hold`): the preload scores in all 12, 0.26 in off the goal's middle, its
   bottom 0.71 in above the goal. After that:
   - Swinging in to the first wall stack, the rollers (already pulling in) sweep in the bare
     cup beside the stack, 2 in off the claw's middle, so the claw is full when it reaches
     the stack. The current spike still says "gripped".
   - Taking that cup back to the alliance goal, the frame's side hits the goal in some routes.
     The knock moves the robot, RW doesn't see it, and the cup is let go about 5 in from
     the goal's middle.
   - The second wall stack isn't taken in any route. The rollers are still pulling in when the
     robot gets to the black goal, so they take the yellow pin already on it and drop it back.
   This set-up never reached a black goal with a piece, so it says nothing yet about
   `LIFT_NEUTRAL_GOAL`.

To see one: `SIM3D_SIDE_MODEL=2d SIM3D_LIFT_IDLE=hold sh sim3d/run-sim3d.sh "Red Left 4"
--start -62.61,-6.78,90`, then open `sim3d/out/Red-Left-4.html`.

## Files

```
setup.sh              downloads MuJoCo and three.js into .deps/
run-sim3d.sh          builds and runs it (like sim/run-sim.sh)
engine3d.cpp          the engine: the same hooks as sim/sim-engine.cpp, with MuJoCo for the physics
viewer3d.html         the replay page (copied to out/ with the run and three.js inside)
model/world.xml       the world: includes the three below, 1 ms steps, inches
model/robot.xml       the robot, by hand from the V4 CAD (each number says where it is from)
model/field.xml       the field's fixed parts      } written by tools/build-field.py
model/pieces.xml      the Cups and Pins            }
model/meshes/         their collision shapes       }
model/pieces.txt, pieces.json, shapes.json: the pieces' colours and places, the parts' outlines
tools/build-field.py  builds the field model from the official field CAD
```

### Rebuilding the field model

Only needed if the field changes. Get VEX's official Override field CAD (`v5rc-override-fieldcad.zip`,
with `276-9250-000 (2026-04-26).STEP` inside), then, with Python 3 and `pip install cascadio
trimesh scipy shapely mujoco==4.2.0`:

```
python3 sim3d/tools/build-field.py "276-9250-000 (2026-04-26).STEP"
```

The first time it turns the STEP into a GLB next to it (a few minutes); after that it takes
about 10 s. It cuts each hollow part (goal tops, cups) into slices around its axis, so a pin
can drop into a goal or a cup. It writes the model and settles the pieces where the CAD has
them.
