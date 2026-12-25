# 3D simulator

Runs an auton with real 3D physics, MuJoCo, on this Mac: the robot built from its CAD (every part's shape and
mass, and its mechanisms moving), the field from the official field CAD, and the 73 Cups and Pins on it (and the
preload) as solid bodies. It runs the same code as the robot and the 2D simulator (`sim/`): the routes, RW's moves
and the MCL, the claw, lift and toggle code. Then it reports what the claw took, where it let each piece go, what
ended up on each goal, which way each toggle ended, and where RW thought the robot was. It also writes a 3D replay
you can turn and zoom.

The 2D simulator is quicker and checks the routes' moves. This one checks what the 2D one can't:
- Whether the claw takes a piece, holds it, and where the piece sits in it.
- Whether a piece lands on its goal, and how far it was dropped.
- Whether the flaps turn a toggle over.
- Whether the robot's frame hits a goal or a piece, and how the omni wheels slide.
- Whether the lift holds its height.

**Another robot, or a new CAD?** `sh sim3d/app.sh`: put in the robot's STEP file and the code's folder, and it works out
the rest ("Any robot", below).

**To change something and see what it does, use the app: `sh sim3d/app.sh`** ("Change anything", below). Every estimate has a
slider and a box, pieces can be put anywhere, and it runs again by itself.

Everything here rests on estimates (the table below): read what it shows as "what to check at practice", not as
results.

## Set up (once per computer)

```
sh sim3d/setup.sh
```

Downloads MuJoCo 4.2.0 (the physics, free, Apache 2.0) and three.js r159 (draws the replays, free, MIT) into
`sim3d/.deps/`. Nothing is installed anywhere else. It needs python3 (for pip), curl and the internet; after that,
no internet. To rebuild the robot or the field from a CAD file, also once: `sh sim3d/setup.sh cad` (Python's CAD
tools, into `sim3d/.deps/venv`).

## Run

All the routes, from your code as it is:

```
sh sim3d/run-all.sh
```

It builds your code (about 20 s), runs every route in `sim3d/routes.txt` from its start, six at once (a 15 s route
takes about 3 s), and prints a table: what the claw took, what it let go over a goal, the pin halves showing, the
toggles, and how far RW's position was off. `sim3d/out/index.html` links each route's replay.
- `sh sim3d/run-all.sh --all`: every auton in your code (RW's list) instead of `routes.txt`.
- A route with no start in `routes.txt` (just its name), and every route with `--all`, starts where the auton
  says it does: RW's pose as the auton begins (its `setPose()`), read by a 0.05 s run first. An auton that never
  sets its pose on the field is left out, with a note.
- `sh sim3d/run-all.sh --cad ROBOT.step`: first rebuild the robot from a new CAD export ("A new CAD", below).
- Anything after goes to every run (`--seed 2`, `--ideal`).

One route:

```
sh sim3d/run-sim3d.sh "Red Left 4" --start -62.61,-4.86,90
```

The same `--start` positions and auton names as the 2D simulator (listed in `routes.txt`). `--time`, `--seed`,
`--ideal` (no sensor noise or IMU drift) and `--out` work as there. `--frame`, `--goal-seat`, `--walls`, `--size`
and `--profile` don't apply: the robot here is `model/robot.xml`, the field is always the full Override field, and
the drive is the motor model below.

It prints RW's log as usual, then:
- **What happened:** each toggle flip (where the robot's back was), each time a toggle turned, each piece the claw
  took, and each one it let go. For a let-go over a goal: how far off the goal's middle it was, and how high its
  bottom was above the top of whatever was on that goal (`cleared by`, or `too low`). It also says how many lift
  degrees would have cleared it by 0.3 in.
- **On the goals at the end:** what is on each goal, and the pin halves showing. A half counts unless it is down
  inside a goal or inside a cup's gray half (game manual <SC3>).
- **The toggles:** the colour on top of each, how far it turned and lifted, and whether it is seated.
- **The lift sank:** how far the lift came down while the code had it at 0 V (see below).
- **The auton's own start:** RW's pose as the auton began.
- The **replay**: `sim3d/out/<auton>.html`. On the floor, a solid green line is the route as planned, the whole of it
  from the start, and a dotted blue line is where the robot really went, up to now. The plan is the route's moves as
  written (`sim/plan.h`): each `moveToPoint`, `turnToPoint` and path goes to its target on the field, each `driveTo`,
  curve and turn goes on from where the last move was told to end, and moves made with plain volts are left out.
  Where RW thought the robot was (orange) shows only with its box ticked. The distance sensors' beams are drawn from
  each lens to the nearest thing in its cone (the cone's edges faint), coloured by what the MCL did with the reading:
  used (green), moved the position (pink), something in the way (orange), too steep to the wall (grey), out of range
  or turning fast (light grey); "Right now" lists each one. Open it in a browser. Drag to turn, scroll to zoom, shift-drag to
  move. Click a line under "What happened" to jump there. Add `#t=5.3&camera=top` to the address to open at
  5.3 s, seen from above, or `#t=5.3&at=-70,0,13&dist=40&turn=270&tilt=20` to look at one spot (`at`: x, y, z on the
  field; `turn`: the heading it looks along; `tilt`: degrees down). Times are the program's clock, the same as the route's own log: the auton starts about
  1 s in, after `initialize()`. The robot and the field are drawn from their CAD (`robot-mesh-<hash>.js` and
  `field-mesh-<hash>.js` beside the page: keep them together if you move a replay).

The mechanisms on their own, driven with fixed voltages and no robot code:
`sh sim3d/tools/mechtest.sh lift` (or `claw`, `intake`, `flip`, `all`). `intake` does what Ken's video of the real claw
shows, with a loose Cup+Pin, and prints the video's numbers beside its own; `sh sim3d/tools/mechtest.sh intake NAME` also
writes a replay of it, `sim3d/out/NAME.html`.

### Change anything

`sh sim3d/app.sh` opens on V4's own model. Nothing you change there touches the robot's code or the model's files.
- **Change the numbers:** a slider and a box for each number nobody has measured (28 for V4: grips, weights, frictions, motors,
  lift, claw, flaps, sensors), with where it came from and how to measure it. The box takes more than the slider does.
  Let go, and the auton runs again (about 5 s on an idle M2, more when the computer is busy; a smaller *Seconds* is quicker).
  The replay stays at the same moment, seen from the same side.
- **Field:** drag Cups, Pins and stacks about, take them off, add more, or put down a solid block (a parked robot).
- **Runs:** the last 12, each with what was changed and what came of it. *Watch* one, or *Use its changes* again.
- **Save as...** keeps the numbers and the field under a name. **Copy as a command** gives the same run for the terminal.

The numbers are listed in `settings.json`, the one place to add another: give it the name of the environment variable the engine
reads (`setting()` in `engine3d.cpp`). Field changes are a small JSON file, `SIM3D_FIELD=FILE.json` in front of any command
(`tools/field.py` says what goes in it). What a slider can't change: the shapes (a new CAD), and the robot's code.

### Options for the 3D simulator only

Set before the command, e.g. `SIM3D_SIDE_GRIP=0.3 sh sim3d/run-all.sh`:

| Option | Default | What it does |
|---|---|---|
| `SIM3D_AUTON_SPEED` | the code's | `0.5` drives the autons at half speed, here only: `AUTON_SPEED` in `include/config.hpp` stays as it is. 0.4 to 1. Slowed, a run lasts longer than 15 s unless `--time` says otherwise |
| `SIM3D_LIFT_IN_PER_DEG` | 0.0272 | Inches the claw rises per lift motor degree (sets the string's drum) |
| `SIM3D_GRIP` | 0.9 | Wheels' grip forward (the pull test in `TODO.md`) |
| `SIM3D_SIDE_GRIP` | 0.2 | Omni wheels' drag sideways, as a fraction of the weight |
| `SIM3D_SIDE_MODEL` | off | `wheels`: the omni wheels' sideways drag at each wheel, as before 2026-12-23 (slides wide in every curve); `2d`: the 2D simulator's small skid (see below) |
| `SIM3D_LIFT_IDLE=hold` | off | The lift holds its height at 0 V instead of sinking (see below) |
| `SIM3D_CLAW_DRAG` | 0.06 | N·m: the pivot shafts' drag in the arms' bearings, which swings the arms shut |
| `SIM3D_WHEEL_STIFF` | 7 | Pounds per inch: how hard the claw's flex wheels are to squash |
| `SIM3D_CLAW_OPEN_DEG` | 30.8 | How far each claw arm opens, from the CAD's pose (wheels' axles 6.2 in apart) |
| `SIM3D_CLAW_SHUT_DEG` | 0 | Where each claw arm stops when shut (0: the CAD's pose, axles 2.34 in apart; 4.9: 3.0 in, as in Ken's video) |
| `SIM3D_PAWL_DEG` | 30 | The ratchet's click, degrees of the axle |
| `SIM3D_FLAP_SWEEP` | up | Which way the flaps turn in a flip: `up` (their tips behind the robot come up from below, as on the real robot) or `down` |
| `SIM3D_FLAP_PARK_DEG` | 90 | Where the flaps are parked when the program starts, degrees from flat |
| `SIM3D_FLAP_STIFF` | 0.05 | N·m/rad: how stiff each rubber flap is to bend |
| `SIM3D_ROBOT_KG`, `SIM3D_PIN_G`, `SIM3D_CUP_G` | the model's | Weights: the robot in kg, a pin and a cup in grams |
| `SIM3D_TILE_FRICTION`, `SIM3D_PIECE_FRICTION`, `SIM3D_GOAL_FRICTION`, `SIM3D_TOGGLE_FRICTION`, `SIM3D_WHEEL_FRICTION`, `SIM3D_FLAP_FRICTION` | 0.8, 0.4, 0.3, 0.07, 2, 1 | Friction of pieces on the tiles, pieces on plastic and metal, the goals and their stands (against the robot's frame), a toggle on its mounts, the claw's flex wheels, the flaps |
| `SIM3D_STALL_11W`, `SIM3D_STALL_55W`, `SIM3D_STALL_MA_55W`, `SIM3D_DRIVE_FRICTION_V` | 2.1, 0.5, 1800, 0.4 | Motors: torque in N·m (11 W: at 100 rpm), the 5.5 W's stalled current in mA, volts lost to the drive's friction |
| `SIM3D_IMU_ERROR`, `SIM3D_IMU_DRIFT` | 0.4, 0.4 | The IMU: percent of each turn it misses, degrees a minute it drifts |
| `SIM3D_SKILLS=1` | off (on for an auton named Skills) | The skills field and 60 s for any auton ("Skills", above) |
| `SIM3D_LOADER_WAIT_MS` | 1500 | Skills: how long after a match load is taken the next one is at the loader |
| `SIM3D_FIELD=FILE.json` | off | Pieces added, moved or taken off, and solid blocks (`tools/field.py`) |
| `SIM3D_PRELOAD=none` | a pin | Start with nothing in the claw |
| `SIM3D_TRACE=100` | off | Print the robot's state every 100 ms, with what it touches |
| `SIM3D_MODEL_DIR` | `sim3d/model` | Another model folder (to try a changed model without touching this one) |

## What it simulates

- **The robot:** built from its CAD by `tools/build-robot.py`. Every part has its CAD shape; the parts that can
  touch something collide as convex pieces of their shape. Each part's mass is its CAD volume times its material's
  density, corrected where the CAD's material is wrong (`Steel` for the plastic wheels, gears and sprockets) and
  scaled to VEX's weights for the motors, battery and brain: 6.42 kg (14.1 lb) in all, not weighed.
- **Drive:** 3 blue motors per side, with the V5 motor's torque falling as it speeds up and its current limit;
  0.4 V of friction, as in the 2D simulator. Each side's wheels grip the tiles up to `SIM3D_GRIP` times their
  share of the weight and slip past that. The share changes as the robot speeds up, brakes or turns. The encoders
  count the wheels' turns, so slip and slides fool RW's odometry the way they would on the robot.
- **Omni wheels sideways:** the rollers roll, so what holds the robot sideways is only their drag, up to
  `SIM3D_SIDE_GRIP` times the weight on them. It holds back the drive's middle sliding sideways, not the robot's turning.
  So in a curve the robot holds its line as long as the curve needs less than that grip (speed times turn rate under
  0.2 g, about 77 in/s²: 20 in/s at 3.8 rad/s, or 40 in/s at 1.9), and slides out past it: slow curves barely drift,
  fast ones do, as 901E sees on its robots. The drive encoders can't see a slide, and there is no sideways tracking
  wheel: only the MCL can notice. (Before 2026-12-23 the drag was worked out at each wheel. In a turn made while moving
  the front wheels roll sideways one way and the back ones the other, so their drags cancelled and the robot slid about
  4 in for every radian it turned, at any speed. That is still there as `SIM3D_SIDE_MODEL=wheels`.) The 2D simulator's
  model, a drag that grows with sideways speed, is `SIM3D_SIDE_MODEL=2d`.
- **Cascade lift:** the two lift motors turn the winch, whose string pulls the first stage up; the second stage and
  the carriage follow it (cascade), so the claw rises 3 times as far as the string winds. The string only pulls: it
  goes slack if something holds the lift up. `lift.cpp` sends `lift.move(0)` once the lift gets there. PROS's
  documentation says a voltage command doesn't use the motor's brake mode, so HOLD doesn't hold it. Here, 0 V
  brakes the motors (shorted windings) and the lift sinks under its weight, about 0.5 to 1.6 in in a route with
  these estimates. `SIM3D_LIFT_IDLE=hold` holds it instead, as `lift.brake()` would.
- **Ratchet** (Ratchet V2 in the CAD): the ratchet motor turns the ratchet axle. Forward, the pawls lock it to the
  carrier, whose 48T turns the winch's 48T: it helps the lift up. Reverse, the pawls click (every 30 degrees) and
  the axle's sprockets turn the flaps through chain at half its speed. The lift going up turns the carrier under
  the pawls (they click); coming down, it drags the axle and the flaps with it, since the ratchet motor coasts.
- **Claw, by contact:** the claw motor turns the left arm's pivot shaft; the two pivot shafts are geared together,
  and each turns its roller through a chain (2 times). Pulling in, the shafts' drag in the arms' bearings
  (`SIM3D_CLAW_DRAG`) swings the arms shut in about 0.1 s, and the rollers spin inward at 400 rpm until a piece comes:
  they pull it back against the backstop. Then the motor stalls and draws its stall current, which is how `claw.cpp` knows it has a grip. Reversed, a one-way
  lock stops the rollers, so the shafts swing the arms open to their stop. What holds a piece is only the rollers'
  squeeze and friction, so a piece can slide in the claw (below). The simulator counts a piece as taken when it
  touches both arms for 30 ms with its middle no further ahead than the rollers' axles (one pushed along in front of
  the shut rollers touches both too), and let go when it touches neither for 100 ms.
- **Toggle flaps:** the flaps turn on the toggle shaft. Each rubber flap is a strip that bends along its free length
  (four hinges in a row, `SIM3D_FLAP_STIFF`), so it curls round the bar and slips past it. (As one stiff plate on one
  hinge, before 2026-12-22, it wedged against the bar like a strut and stalled the ratchet motor.) `flipToggle()`
  runs the ratchet motor in reverse as on the robot, so the flaps sweep through the toggle's bar, and the bar rolls
  over in its slots (or doesn't) by the physics. A seated bar's top face leans 30 degrees toward the field, so the
  colour on top changes 30 and 150 degrees into a roll; 120 degrees is one clean face. At the start the flaps
  are parked upright (`SIM3D_FLAP_PARK_DEG`): flat, as in the CAD, the back flap would reach 0.95 in past the
  robot's back, into a toggle the robot is backed onto.
- **Field toggles:** bars that rest on their mounts by gravity, can lift in their leaning slots, and roll over when
  something pushes them. At the start yellow is up and the alliance's own colour faces out of the field, red on the -x
  and -y walls and blue on the +x and +y walls (game manual v1.1, p. A15). The bar's friction on its mounts, 0.07, is
  fitted to Ken's video of a real toggle dropping onto its seat (within 0.2 degrees; 0.00 to 0.16 all fit within 1.1; from 0.3
  up the bar never drops). The robot's arms still touched that bar, so it isn't a clean test.
- **The field's looks** (`tools/build-field-render.py`): every visible part of the official field CAD, within 0.02 in,
  in the colours of the game manual's drawings; the tags have their real patterns. The exact shades are estimates. The
  match loads and the alliance stations outside the walls aren't drawn. Looks only: the physics uses `model/field.xml`.
- **Pieces and goals:** every Cup and Pin is a solid body with its CAD shape. Mass and inertia come from the CAD
  (44 g per cup half, 50 g per pin half, at the ESTIMATED density of 1.05 g/cm³). Goals, stands, loaders, walls and
  the toggles' mounts are fixed solid parts. Pieces in the CAD's places settle to within 0.01 in. A pin in a goal
  or cup sits up to 0.33 in higher than in the CAD, because the slots its tabs fit in aren't modelled.
- **Distance sensors:** rays into the 3D field, at each sensor's height. They see goals, walls, pieces, and a piece
  in the claw. Noise and delay are as in the 2D simulator.
- **IMU:** the robot's real turn, with the 2D simulator's error and drift.

## Estimates

Numbers not measured on the robot. Each is labelled ESTIMATE in the code where it is set; `TODO.md` says how to
measure the ones that matter most. The ones marked **matters** change what the routes do.

| Estimate | Value | From | Measure it |
|---|---|---|---|
| Robot weight | 6.42 kg (14.1 lb) | CAD volumes, densities, VEX's weights | weigh it (`TODO.md`, section 2) |
| Forward grip | 0.9 | 11111Y's video, 350 in/s² | pull test (`TODO.md`, section 2) |
| **Sideways grip** | 0.2 | omni rollers' bearing and foam drag, reasoned | sideways pull (`TODO.md`, section 2) |
| **Lift inches per degree** | 0.0272 | 901E, 2026-12-23: the real lift reaches its top, about 36 in, in about 1.3 s, and "should be even faster" than this simulator had it. Here, with a piece, it climbs 25.7 in/s: 36 in in about 1.45 s. Faster made the routes worse (newest notes). The drum isn't in the CAD | time the lift to its top and measure that height; the claw's height at two lift readings (`TODO.md`, section 3) |
| **Lift at 0 V** | sinks | PROS documentation | raise it and let go (`TODO.md`, section 3) |
| **Claw drag** | 0.06 N·m per arm, and 0.01 per roller | Ken's video: the arms swing shut in about 0.1 s, and the empty wheels turn at the motor's full speed | with the claw motor held still, the force that turns an arm on its shaft, times its distance from the shaft |
| Claw arms open | 6.2 in between the wheels' axles | Ken's video (6.0 to 6.4) | a ruler, the claw open |
| **Claw arms shut** | 2.34 in, the CAD's pose | not the real one (2.9 to 3.3 in in Ken's video): see "The claw" | a ruler, the claw shut |
| **The claw's size** | the CAD's ("draft from photos") | the real one looks different in Ken's video: see "The claw" | a ruler: pivot shaft to roller shaft, and each wheel's height |
| **Pieces on the tiles** | friction 0.8 | no measured value found for plastic on EVA foam; from 0.6 up the claw lifts a standing pin, at 0.5 and below the pin tips over | tilt a tile with a cup on it until it slides: friction = tan(angle) |
| Pieces on plastic and metal | friction 0.4 | plastic on plastic, reasoned | - |
| Rubber (claw rollers, flaps) | friction 1.0 | rubber on plastic | - |
| Toggle bar on its mounts | friction 0.07 | fitted to one video (above) | film a bar let go 30 degrees past its seat, nothing touching it |
| **Flap stiffness** | 0.05 N·m/rad | rubber (about 5 MPa) of the flaps' size, with the zip-ties | hang a known weight on a flap's tip: stiffness = W × L² / d (that is 3EI/L of a strip; W the weight in newtons, L the flap's free length and d how far its tip drops, both in metres) |
| **Flaps' sweep** | up | 901E, 2026-12-23: the real flaps turn this way and can't flip a toggle the other way (it was "down", a guess from the CAD) | watch a flip |
| Flaps parked at | 90 degrees from flat | toggle.cpp's "parked clear" (54 to 126 degrees clears) | look at the robot when the program starts |
| Ratchet click | 30 degrees | CAD: 12T and two pawls | - |
| Preload's way up | the alliance's half up | a guess; the pin itself is red/yellow or blue/yellow (game manual <SG5>) | ask the drive team |
| Piece weight | 100 g a pin, 88 g a cup | CAD volume × 1.05 g/cm³ | kitchen scale |
| 5.5 W motor stall torque | 0.5 N·m | VEX: "maximum torque is 0.5 Nm" | - |
| Claw motor's push while turning | 0.23 N·m at 200 rpm | VEX's 5.5 W, 0.5 N·m and 200 rpm limits, with a straight line to 300 rpm (`LINE_55W` in `engine3d.cpp`) | the claw's current and speed, empty |
| Motors' rotors, gearbox friction | small | `tools/build-robot.py` | - |

## Solo AWP's 7th half (2026-12-25, newest notes)

Solo AWP now runs its sixth step inside the 15 s: the wall stack by the bottom black goal, onto that goal.
That is a third piece there and the 7th pin half, the count a Signature event or region championship asks
for (7 halves on 3 goals). The robot's own numbers are as they were (`src/rw-config.cpp`, the lift, every
simulator setting); the time came out of waits. Whole runs, default settings, the real 15 s clock, seeds 1
to 48 of each start:

| | 7 halves on 3 goals, last piece let go before the buzzer | 6 halves on 3 goals | win point lost |
|---|---|---|---|
| Red Solo AWP | 47 of 48 | 1 (still holding the piece at the buzzer) | 0 |
| Red Right AWP | 45 of 48 | 3 (holding) | 0 |
| Blue Solo AWP | 45 of 48 | 3 (2 holding, 1 left step 6 out by the clock) | 0 |
| Blue Right AWP | 46 of 48 | 2 (left step 6 out by the clock) | 0 |
| all four | 183 of 192 | 9 | 0 |

Both toggles are our colour and the robot is off the wall in all 192. The route as it was, Red Solo AWP over
the same 48 seeds: 6 halves in 45, and in 3 the bottom toggle rolled on past red to yellow (4 halves, no
win point); step 6 never started. The other eight match routes and Skills are untouched: 24 match runs and
5 Skills runs are the same, line for line, as before.

The simulator's own count says 7 halves in the "holding" runs too (it counts the pin riding in a held
cup). They are not counted here: the cup is still in the claw.

**How close it is.** The last piece is let go 14.63 to 14.98 s in, 14.8 on average. A tenth of a second lost
anywhere moves about one run in five from the first column to the second. Nothing moves to
the third: the robot is off the wall again 1.6 to 1.9 s after the toggle, and step 6 only starts with 2.25 s
or more left (`AWP_LAST_STACK_S`).

**Where the time came from.** With all six steps as first written, on a clock let run on, the last piece was
let go 15.37 to 15.84 s in (48 runs): never inside the period.

| change | what it gave |
|---|---|
| the short waits Skills has (`quickHolds()`) | 0.6 s: let go 14.65 to 15.24 s, inside 15 s in 39 runs of 48 |
| the drive in at a wall stack ends once the robot has stopped against the stack (`raceTheBuzzer()`). RW's follower only ends at its path's end, and a robot an inch to one side never gets there: it sat against the stack for 0.2 to 0.35 s more, 21 runs in 48 at the second stack | 0.08 s on average, and the slow runs: 14.72 to 15.13 s, inside 15 s in 45 of 48 |
| no turn to face the goal after the last wall stack's back-out; the drive in steers there by itself | 0.1 s, and a better placing: over Red Solo and Red Right, 92 placed of 96 and none off the goal, against 84 and 5 |
| with less left than the set-down takes, the claw opens at once (`raceTheBuzzer()`) | up to 0.07 s, in the 1 to 5 runs of 48 that need it |

**The bottom toggle** is now backed onto 0.7 in further from its middle (`AWP_TOGGLE_OUT_IN`). The robot ends
up to 0.6 in either side of its aim there, and when it landed under 5.0 in from the toggle's middle the
second flap rolled the toggle on past red, 5 runs in 19. From 5.0 to 7.7 in it never did, in over 200 runs.
With the aim 0.4 in out it still happened once in 48.

Tried and left out: a faster run at the second wall stack (57 or 50 in/s for 40: 0.06 s sooner at the stack,
0.14 s later into the goal); no turn to face the goal after the first two wall stacks either (one piece
missed its goal, 1 run in 96); and the early end of the drive in at a wall stack in Skills (168 in 45 runs
of 48 where it was 48 of 48), so Skills does not use it.

## 168 in Skills (2026-12-24)

Skills now places 16 pins: 168. The robot's own numbers are as they were: top speed, acceleration and
cornering limit (`src/rw-config.cpp`), the lift's speed, and every simulator setting. The 4 s came out of
waits and stops. Every figure below is from whole runs on the default settings, the real 60 s clock.

| Skills, seeds 1 to 96 | runs |
|---|---|
| 168 (16 pins, both toggles red, ended in the Midfield) | 93 of 96 |
| 158 (the last Cup+Pin left out by the clock) | 1 |
| 148 (a Cup+Pin let go 3.9 in off the left red goal, 16 s in) | 1 |
| 138 (the bottom red goal's wall stack missed, then the last Cup+Pin left out) | 1 |

In the 93 the last piece is let go 58.82 to 59.92 s after the start (mean 59.34), always before the
buzzer, and no piece is let go more than 0.6 in off a goal's middle. The 15-pin route this replaces, over
seeds 1 to 48: 158 in 46, 148 in one, and one run that fell apart (60). The 12 match routes are untouched:
36 runs (3 of each) are the same, line for line, as before.

**The 16th pin** is a fourth piece on the centre goal: the wall stack by the bottom black goal, 28 in
along the wall from the bottom toggle. The order from the loader, holding match load 7:

| step | s |
|---|---|
| the pin onto the centre goal, straight from the loader | 2.6 to 2.7 |
| tail first to the bottom toggle's right half, toggle red | 3.5 to 3.6 |
| that wall stack, from the toggle, onto the centre goal | 3.9 |
| the yellow Cup+Pin behind the Midfield | 3.8 |
| the yellow Cup+Pin by the far corner | 4.0 to 4.2 |

Driven as first written it took 63.5 to 64.3 s. Where the 4 s came from, each measured on whole runs:

| change | s |
|---|---|
| stops held only until the wheels are still, not a flat 100 ms | -0.3 |
| the bottom red goal's wall stack second, not last (no 0.75 s wait for the lift); the reverse from the centre goal to the toggle at speed, in one path; from the left goal to the loader at top speed, the turn there cut off early; 90 ms to set a piece down and 70 ms to let go, in place of 110 and 110 | -2.0 together |
| those two down to 70 and 60 ms; "stopped against the goal" after 20 ms, not 40 | -0.9 |
| no stop on the way to the Cup+Pin by the far corner | -0.3 |
| turns cut off 8° early, not 4° (the drive that follows steers) | -0.8 |
| the turn in front of the bottom toggle cut off early like the rest (see below) | -0.2 |
| given back: the reverse off a fifth or sixth piece at 20 in/s, not 30 (see below) | +0.16 |

The short waits are switched on by `quickHolds(true)` in `skills()` and off again at every start, so no
match route has them.

Tried and left out:

- slowing for a goal from 6 or 7 in out, not 8: pieces let go up to 2.3 in off, two runs of 12 collapsed;
- backing off a goal at 38 in/s, not 30: stacks knocked down;
- 40 ms of grip at the loader, not 80: 8 runs of 12 complete;
- turns cut off 9° or 10° early: 0.2 and 0.4 s more, and one run in 48 each fell apart (a piece let go
  3.8 in off). At 12°, 4 runs in 12;
- a stop counted as still under 5 in/s, not 2: the toggle missed;
- 150 ms pressed on the wall before the flaps start, not 250: the toggle a face too far, 5 runs in 48;
- onto the toggle in one arc, without the stop and turn: 1.2 to 2.5 in off along the wall, and the wall
  stack lost in 9 runs of 12. Two reverse bends to come down the toggle's own line: the robot slid 3.5 in
  sideways unseen, 0 runs of 12.

**Four faults found on the way, and fixed.**

- *The robot went over, 1 run in 48.* Off a sixth piece the 8 in reverse ends in locked wheels at about
  20 in/s with the lift still 23 in up. The robot rocks 5 to 6° onto its back wheels, the turn to the
  loader starts at the top of that, and in one run it carried on over. (The stop check reads the wheels,
  and locked wheels read as still.) With the lift 20 in up or more as it starts, that reverse is now held
  to 20 in/s: it rocks 3°.
- *The wall stack missed, 1 run in 24.* By the end of this route the robot is 0.2 to 0.5 in west of where
  it believes it is on the bend into that stack. The claw's line then passed 0.13 in from the stack's
  middle, where 0.7 is usual: its leading arm met the bare cup beside the stack square on, the robot
  stopped 0.6 in short, and the claw took the cup. The run is now aimed 0.8 in east of the stack
  (`SKILLS_16_STACK_EAST_IN`); 0.4, 0.8 and 1.2 in each took the stack in 24 runs of 24.
- *What happened next cost 40 points.* The bare cup went onto the centre goal's pin and the yellow
  Cup+Pins on top of it: 128. `grabWallStack()` now reports a miss, and the route then opens the claw,
  backs 6 in out from around the cup, and goes on to the two yellow Cup+Pins: 158 on that run.

- *The bottom toggle a face too far, 7 runs in 288.* The first of the two flips rolled the bar two
  faces, so the second took it past red to yellow: 108. The robot was square on the wall and in place each
  time, and it was not where along the toggle it stood (0.3 and 0.5 in nearer the middle: 2 runs in 48
  each) nor the wait between the flips (220 and 300 ms for 150: the same runs). What the runs had in
  common: after the exact turn in front of the toggle they reached the wall already square. The others
  arrived 1.5° off, were squared by the wall with a quarter inch of scrub along it, and never failed. The
  turn is now cut off early like every other, so every run arrives a few degrees off: red in 96 runs of 96.
  Why the scrub matters to the toggle is not understood; the same turn is 0.2 s quicker.

**The margin is the clock: 0.1 to 1.2 s.** Each of the last three pieces is started only if the clock leaves time for it
(`SKILLS_16_STACK_S`, `SKILLS_CENTRE_FIRST_S`, `SKILLS_CENTRE_SECOND_S`), and the robot is back inside the
Midfield a second before it lets the last one go, so a slow run ends on 158, not less. On the real robot
every wait named above is an estimate until it is tried, one at a time (TODO.md).

**The match-load cycle is 3.77 s and the drive sets it.** From the bottom goal, 32 in each way:

| step | s |
|---|---|
| back off the goal | 0.31 |
| stop, turn round | 0.60 |
| to the loader | 0.71 |
| grip, 7 in back out | 0.64 |
| stop, turn round | 0.45 |
| in to the goal | 0.82 to 0.93 |
| let go | 0.22 |

(Those steps were timed before the short waits. From one match load let go to the next, a cycle averaged
3.84 to 3.86 s then and 3.65 to 3.68 s now; the last one, onto the sixth-high stack, is still 3.85 s: the
lift's climb sets it.) The piece is in the claw 0.04 s after the drive in ends and the reverse starts
0.12 s after it: 33502's robot sits at the loader about 0.45 s, and its whole cycle is about 3.3 s over
about 3 ft.

- **33502's way, no turn on the spot** (a reverse arc out of the loader, a forward arc into the goal,
  and the same back): 4.14 s a cycle, 0.37 s slower, and pieces lost in 4 runs of 6. `rw-config.cpp`
  holds a bend to 55 in/s² sideways (`path_max_lateral_accel`), under the 0.2 g the omni wheels are
  given here, so a 8 to 10 in arc is driven at 21 to 23 in/s. A turn on the spot needs no sideways grip.
- **More acceleration** (`profile_max_accel`, 150 in/s²): at 180 the run ends 0.6 s sooner and loses
  pieces in 5 runs of 6; at 220 it places 7 or 8 pins and the position is lost by up to 105 in. Left at
  150.

## A faster lift, the buzzer, the raised loader, 15 pins in Skills, rolling resistance (2026-12-23)

These come after everything below. Where they disagree with an older section, these are right.

- **The lift is faster and taller (901E: "should be even faster"; "can stack one higher").** The string's drum is
  0.52 in in radius (`SIM3D_LIFT_IN_PER_DEG` 0.0272, was 0.0209) and each of the three stages travels 12 in, 36
  in in all (it was 30). With a Cup+Pin in the claw the lift climbs 25.7 in/s (it was 21.5): the old top, 28.4
  in, in 1.15 s, and the full 36 in in about 1.45 s. Its motors turn 940 of their 1200 degrees a second under
  that load, so the lift's speed does not go up as fast as the drum does.
- **Why it is not faster still: the robot rocks.** Stopped hard at a goal with the lift up, the simulated robot
  pitches and the claw swings fore and aft for about a third of a second: 2 in each way with the lift 17 in up
  (Red Right 5, seed 3), 6 in each way with it 28 in up at 35 in/s. The sooner the lift is up, the more of that
  there is as the piece is let go:

  | Lift | Climbs, with a piece | Skills (the 14-pin route of that day, 148 at most), 12 runs | The sixth piece on the bottom goal, off the goal's centre |
  |---|---|---|---|
  | 0.0272 in a degree (now) | 25.7 in/s | 148 in 12 | 0.04 to 0.16 in |
  | 0.033 | 29 in/s | 148 in 5 and 6 (two tunings) | 0.3 to 1.4 in |
  | 0.04, the route as it is | 35 in/s | 148 in 0 of 6 | the fifth was let go behind the robot |
  | 0.04, carried at 16 in and raised on the way in to the goal | 35 in/s | 148 in 11, and in 10 | 0.1 to 2.5 in |

  At 0.0272 it already shows in the match routes: the "5" routes' last piece, placed straight after a wall
  stack, went on 1.2 and 1.6 in off centre and fell in 2 runs of 48 (0 of 48 with the slower lift). **If the
  real lift is quicker than this one, look for this on the real robot**: a piece let go as the robot rocks back
  from its stop. What would let the routes use a quicker lift is a gentler stop at the goal when the lift is
  high, or a pause before letting go; neither is in the code. `LIFT_INCHES_PER_DEGREE` in `include/config.hpp`
  has to match the real drum whatever the speed: measure the claw's height at two lift readings.
- **A replay ends at the buzzer.** The page's clock is the auton's own: it starts at 0 when the auton does and
  stops at 15.00 s (60.00 in Skills), with "buzzer: motors off" beside it. The replay runs on for at most 1 s
  after that, while the pieces settle, then shows where everything ended. (It used to run through the whole
  rest that follows the buzzer, up to 5 s, on a clock that started 1 s before the auton: "some go until 19".)
  The event list's times are on the same clock.
- **Red's corner loader is raised for the robot (901E; game manual figure SG11-2).** In Skills the loader is
  slid 8 in up its bracket (`LOADER_RAISE_IN`, an estimate from the figure) and the match load stands on the
  tiles where its tube was: against the wall at (-68.22, -58.76), between the bracket's two flanges, 3.5 in
  further in than before. The robot drives right in to the wall for it, at 34 in/s over the last 16 in. The
  replay draws the loader raised. A visit costs about 0.2 s more than it did.
- **Match loads come gray half up.** Every Cup comes with its gray half up, the pin's red or blue half down in
  it and the yellow half standing out of the top, as the wall stacks stand; a bare pin comes yellow half up. On
  a goal each Cup's clear half then goes over the yellow top of the pin below, which shows, so every half that
  shows on the two red goals is yellow. That alone took Skills from 128 to 138, with the same pieces.
- **Skills: 15 pins, 158, in 24 runs of 24.** Both red goals go six high and the centre goal three. The bottom
  goal's sixth piece is the wall stack 21 in south of it (`STACK_BY_RED_GOAL_BOTTOM`); the left goal's is the
  wall stack by the left black goal, 51 in away, taken third (4.1 s there and back). That is one piece more
  than the run had time for (it came out 1.2 to 1.7 s over the 60), and the time was found in three places,
  2.2 s in all: see "Six high on both red goals" under Skills below.
- **A piece on its side no longer rolls for ever.** The contacts on the tiles are 3-D, sliding friction only, so
  nothing slowed a rolling piece: a bare Cup knocked over at the first wall stack rolled 45 in across the
  field in 10 s and lay in the robot's way 40 s later (Skills, seed 18: the robot's tail ran onto it, it never
  reached the bottom toggle, 88 points). A lying piece on the tiles now gets a torque against its rolling,
  `SIM3D_ROLL_RESISTANCE` (0.02, an ESTIMATE for hard plastic on foam) times its radius times its weight
  (`stepRolling()` in `engine3d.cpp`). That Cup now stops 2.5 in from where it fell. Roll a Cup on a tile at
  walking pace to check it: at 0.02 it stops from 9 in/s in about a foot. MuJoCo's own 6-D contact would do
  the same, but with 91 pieces on the tiles it overflows the solver's memory.
- **A hurried toggle flip starts 3 in out** (`TOGGLE_FLAPS_FROM_IN`, was 2.5): the faster lift leaves the flaps a
  ratchet click further round, and the Solo AWP's last flip was late on 3 runs of 48.

### Every route, 12 runs each (seeds 1 to 12), default settings

Whole runs, scored after the rest that follows the buzzer. Times are into the 15 s period.

| Route | Runs | All its pieces on goals | Toggles our colour | Win point, ordinary event (this robot alone) | Last piece let go | Worst position error in any run |
|---|---|---|---|---|---|---|
| Red Left 4 | 12 | 4 of 4 in 12 | 12 | no (5 halves) | 11.9 to 12.0 s | 1.3 in |
| Red Right 4 | 12 | 4 of 4 in 12 | 12 | no | 11.8 to 12.0 s | 1.2 in |
| Blue Left 4 | 12 | 4 of 4 in 12 | 12 | no | 11.8 to 12.0 s | 1.3 in |
| Blue Right 4 | 12 | 4 of 4 in 12 | 12 | no | 11.8 to 12.0 s | 1.2 in |
| Red Left 5 | 12 | 5 of 5 in 12 | 12 | earned in 12 (6 halves, 2 goals) | 14.6 to 14.8 s | 1.5 in |
| Red Right 5 | 12 | 5 of 5 in 11, 4 in 1 | 12 | earned in 11 | 14.6 to 14.8 s | 1.6 in |
| Blue Left 5 | 12 | 5 of 5 in 11, 4 in 1 | 11; the opponent's colour in 1 | earned in 11 | 14.6 to 14.7 s | 2.0 in |
| Blue Right 5 | 12 | 5 of 5 in 11, 4 in 1 | 12 | earned in 11 | 14.5 to 14.8 s | 1.8 in |
| Red Solo AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 (6 halves, 3 goals) | stopped by 13.3 s | 1.3 in |
| Red Right AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 | stopped by 13.3 s | 1.5 in |
| Blue Solo AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 | stopped by 13.3 s | 1.6 in |
| Blue Right AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 | stopped by 13.3 s | 1.5 in |
| Skills | 24 | 15 of 15 in 24 | both red in 24 | score 158 in 24 | last piece let go 59.0 to 59.8 s into the 60 | 1.8 to 2.4 in |

These are with the rolling resistance above: every route was run again after it went in.

- **The three "5" runs that ended with four pieces.** Two let the fifth go 1.2 and 1.6 in off the goal's centre
  and it fell (the rocking above; Red Right 5 seed 3, Blue Right 5 seed 7). The third, Blue Left 5 seed 11, is
  worse: its run at the last wall stack started 2 in off, the robot pivoted on the bare Cup beside the stack
  as it pushed in, came out 2.7 in nearer the wall than usual, and its flaps rolled its own toggle on to the
  opponent's colour; the buzzer came with the fifth piece in the claw. (The same thing is known from a grab
  that misses: "A wall stack with no grip is left alone", below. A grab that grips after pivoting is not
  guarded against.) With the slower lift all 48 placed five.
- **The "5" routes' fifth piece still goes on in the last half second**: 0.2 to 0.5 s before the buzzer. A real
  robot a quarter of a second slower ends with it in the claw and scores four. The "4" routes have 3 s to spare.
- **Solo AWP's sixth step (the last wall stack) never starts**, as before: the Signature event's count (7
  halves) is not reached by this robot alone.
- These are on this simulator's default settings. The app applies the values saved in
  `sim3d/robots/v4/app.json` on top of them, and the routes behave differently with those.

## Scoring by the manual, the goals' friction, 13 pins in Skills (2026-12-23)

These come after everything below them. Where they disagree with an older section, these are right; the section
above is newer still.

- **The score is the game manual's (v2.2).** Only the pin halves that show count (<SC3>): a goal hides one half
  of its bottom pin and every Cup one, so a goal with n pins shows n halves. The Skills score is <RSC3>'s. A
  match auton named Red... or Blue... also prints the Autonomous Win Point's count (<SC8>), for this robot
  alone: an ordinary event asks for 6 scored halves and 2 goals with 2 or more; a Signature event or region
  championship for 7 and 3 goals; and the robot off the wall.
- **The period ends as the manual says (<SC1>).** At the time limit the motors are cut, and the physics runs on
  until the robot and every piece are still, or 5 s. The score is taken then. A piece let go just before the
  buzzer and still settling counts; one still in the claw does not. The report says how long the rest took and
  what was still moving.
- **Goals and their stands were three times too grippy.** Their shapes had MuJoCo's default friction of 1, and
  where two shapes touch MuJoCo uses the larger, so the robot's frame (0.3) and the pieces (0.4) met a goal at
  1. A robot that brushed a stand stuck to it: in Solo AWP, 1 run in 12, the two aligners pinched the black
  goal's stand and the wheels span for 2 s. They are 0.3 now (`SIM3D_GOAL_FRICTION`, an estimate: plastic on
  plastic). After that, Solo AWP did not jam in 12 runs of each of its four mirrors.
- **A wall stack with no grip is left alone.** If the claw's motor never stalls at a wall stack, the robot backs
  out the way it came in. It used to swing out sideways as if it had the piece, 3.4 in nearer the wall than
  planned, and its flaps rolled the left toggle back to yellow (Red Left 5, 1 run in 12).
- **The filter: a far thing has to fit as the position stands.** A reading matched to a listed thing over 36 in
  away (`SURE_RANGE_IN`) is used only if it fits within 1 in (`THING_FIT_IN`), with no allowance for the
  position's own doubt. Stopped hard beside the left red goal, a reading 2.3 in long off the Cup+Pin on the
  Midfield's edge, 47 in away and 11 degrees off the right sensor's middle, was let through and moved the
  position 1 in while the robot stood waiting for its lift; the piece went on 1.5 in off and fell (Skills, 1
  run in 12). Nearer things keep the allowance: taking it from every thing at the cone's rim as well put the
  position 3 to 6 in out after the bend to the corner Cup+Pin.
- **The flaps turn the other way (901E, 2026-12-23).** Their tips behind the robot come up from below and roll
  the toggle's field side up; the real ones can't flip a toggle the way this simulator had them turn (a guess,
  the CAD doesn't show it). Rolled that way a red-side toggle goes yellow, blue, red (the manual's starting
  orientation: yellow up, red facing out of the field, blue down), so **a flip to our colour is two rolls**
  (`TOGGLE_FLIPS_RED`, `TOGGLE_FLIPS_BLUE` = 2 in `src/auton/moves.cpp`): one full turn of the two-flap arm,
  0.63 s where one roll took 0.30. CHECK ON THE ROBOT: flip a yellow toggle once and look. If one sweep
  already shows your colour, set both to 1.
- **A flip that starts a click or two past parked is still one flip** (`FLAP_PARK_TOLERANCE` 35 in
  `src/sub/toggle.cpp`, was 15). The ratchet's pawls click every 15 degrees of the flaps; a lift raised with
  the flaps held against a wall left them 15 or 30 degrees on, the next flip went half a turn too far and the
  toggle one face too many.
- **The lift is 1.6 times faster (901E, 2026-12-23: its top in about 1.3 s).** The string's drum is 0.4 in in
  radius, not 0.25 (`SIM3D_LIFT_IN_PER_DEG` 0.0209, was 0.0131): the lift now climbs 28.4 in in 1.32 s, where
  it took 2.1. The lift heights in `include/config.hpp` are written in inches times `LIFT_DEG_PER_IN`, so they
  are where they were. The match routes hardly change (they are limited by the drive); Skills, with its tall
  stacks, ends 2.3 s sooner.
- **Skills goes for 13 pins**: five on each red goal and three on the centre goal (see Skills below). After the
  preload and the wall stack it takes the yellow Cup+Pin by the Midfield, the nearest, then the one by the
  corner (it used to go round the goal to the corner one first).
- **Solo AWP earns the ordinary event's win point.** See the table.

### Every route, 12 runs each, as it stood then (the lift at 0.0209)

Whole runs, scored after the rest that follows the buzzer. Times are into the 15 s period. Flaps turning up,
two rolls a flip, the lift at 0.0209.

| Route | Runs | All its pieces on goals | Toggles our colour | Win point, ordinary event (this robot alone) | Last piece let go | Worst position error in any run |
|---|---|---|---|---|---|---|
| Red Left 4 | 12 | 4 of 4 in 12 | 12 | no (5 halves) | 11.9 to 12.3 s | 1.3 in |
| Red Right 4 | 12 | 4 of 4 in 12 | 12 | no | 11.8 to 12.1 s | 1.2 in |
| Blue Left 4 | 12 | 4 of 4 in 12 | 12 | no | 11.9 to 12.1 s | 1.3 in |
| Blue Right 4 | 12 | 4 of 4 in 12 | 12 | no | 11.8 to 12.1 s | 1.3 in |
| Red Left 5 | 12 | 5 of 5 in 12 | 12 | earned in 12 (6 halves, 2 goals) | 14.7 to 14.9 s | 1.6 in |
| Red Right 5 | 12 | 5 of 5 in 12 | 12 | earned in 12 | 14.5 to 14.8 s | 1.5 in |
| Blue Left 5 | 12 | 5 of 5 in 12 | 12 | earned in 12 | 14.6 to 14.8 s | 1.7 in |
| Blue Right 5 | 12 | 5 of 5 in 12 | 12 | earned in 12 | 14.6 to 14.9 s | 1.6 in |
| Red Solo AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 (6 halves, 3 goals) | stopped by 13.5 s | 1.5 in |
| Red Right AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 | stopped by 13.5 s | 1.4 in |
| Blue Solo AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 | stopped by 13.7 s | 1.5 in |
| Blue Right AWP | 12 | 4 of 4 in 12 | both in 12 | earned in 12 | stopped by 13.5 s | 1.5 in |
| Skills | 24 | 13 of 13 in 24 | both red in 24 | score 128 in 24 | done 54.8 to 55.2 s into the 60 | 2.3 in (3.5 in one run) |

- **The "5" routes' fifth piece goes on in the last half second.** It is let go 0.1 to 0.5 s before the buzzer
  in these 48 runs and settles on the goal during the rest. A real robot a quarter of a second slower ends with
  it in the claw and scores four. The "4" routes have 3 s to spare.
- **Solo AWP's sixth step (the last wall stack) never starts**: after the second toggle it needs 3.3 s and about
  1.5 are left. So the Signature event's count (7 halves) is not reached by this robot alone.
- In no run did a route miss a piece it started for, leave a toggle on the wrong colour, or end against the wall.
- **Skills has about 5 s left over** now. A fourth piece on the centre goal (one of the red/blue Cup+Pins on the
  Midfield's edge, 5 points) would fit; the route does not take it.
- These are on this simulator's default settings. The app applies the values saved in
  `sim3d/robots/v4/app.json` on top of them, and the routes behave differently with those.

## The claw letting go (2026-12-23)

A Cup+Pin let go of over open ground used to land 4 to 8 in forward of the claw, lying on its side: as it fell, the
cup's rim caught the corner of the front distance sensor, which sticks out 0.1 in through the backstop's window in the
CAD, and that flipped it forward. The real ones drop straight down (901E). The sensor's shape now touches nothing; it
is still drawn, and its beam still starts there. `sh sim3d/tools/mechtest.sh intake` prints the drop; with
`MECHTEST_OFF` from -0.8 to 1 in, the cup and pin now move 0.17 to 0.32 in sideways and land within 1 degree of upright.
(`~/vex-901e`'s rw-config.cpp says the claw's sensor is off the robot; the CAD of 2026-12-19 has one. Either way, nothing
of it should be in a falling piece's way.)

## The claw (2026-12-22)

Checked against Ken's video of the real claw (IMG_0953.mov): six frames, a camera fitted to 1 to 2 px, sizes from its 2 in
wheels. `sh sim3d/tools/mechtest.sh intake` repeats the video and prints both.

| | Real (video) | Before | Now |
|---|---|---|---|
| Wheels' axles apart, open | 6.0 to 6.4 in | 9.3 | 6.2 |
| ... shut, nothing in it | 2.9 to 3.3 in | 2.3 | 2.3 (on purpose, below) |
| Wheels spinning in, nothing in it | 400 rpm | 0 (stalled) | 405 |
| Arms swing shut in | 0.1 s | 0.18 s | 0.13 s |
| Motor current, nothing in it | not known | 989 mA: `claw.cpp` took it for a grip (over 900) | 680 mA |
| Loose Cup+Pin at 45 in/s, up to 1.2 in off centre | - | taken 1 of 7, kept 0 | taken 7 of 7, kept 7 |
| The same at 10 to 35 in/s, up to 1 in off | - | - | taken 14 of 15, kept 13 |

What was wrong: the arms opened 80 degrees (a guess), and too much friction on a motor modelled too weak made the empty
claw draw more than `CLAW_SPIKE_MA`, so the robot's code cut the power and the wheels stopped before the piece came. The
robot's code wasn't changed.

**The CAD's claw isn't the real one's size** ("V4 Roller Claw (draft from photos)"). In the video:
- The arms look about 2.65 in from pivot to roller (2.5 to 2.8), not 3.90.
- The wheels are spaced differently: one above the arm, two below it. From Ken's second video (IMG_5754.mov), scaled by the
  wheels: top to middle about 3.6 in, middle to lowest about 1.6 in; the CAD has 3.1 and 2.3. (An earlier version of this
  page gave wheel heights off the tiles from the first video. They were wrong: the claw was held by hand, not on the lift.)

The size waits for a ruler (`TODO.md`, section 3). Until then the arms shut to the CAD's pose, not to the real 3.0 in: with
the CAD's long arms a stop there let 4 of 36 preloads go, and this one 0 of 36.

**Why the preload wouldn't stay in the claw** (fixed later on 2026-12-22). The real claw holds it; here it slid about 1.3 in and
leaned up to 19 degrees as the lift started. Not the wheels' height, as this page said before, but two mistakes in the simulator:
- **The front distance sensor was fixed to the robot, not to the lift** (the V4 model only). In the CAD its screws go through
  the claw mount, and it sticks out 0.1 in through a window in the backstop plate. Left behind as the lift rose, it dragged on
  the pin. The app's builder had this right.
- **The flex wheels were hard.** A pin is widest at a ring round its middle, 0.65 in tall with sloping sides. A hard wheel
  touches it at an edge and slips off. Each wheel is now four slices on springs, so it folds over the ring (`wheel_slices()` in
  `build-robot.py`; how soft is `WHEEL_STIFF` in `engine3d.cpp`, or `SIM3D_WHEEL_STIFF`). A slice can give 0.41 in, up to the
  wheel's solid hub (CAD).

| The four Left/Right starts, at 2.05 s | Slid down | Leaned |
|---|---|---|
| Before | 1.18 to 1.43 in | 3 to 19 deg |
| Only the sensor moved | 0.88 to 1.12 in | 18 to 23 deg |
| Only the wheels soft | 0.37 to 0.93 in | 0 to 25 deg |
| Both | 0.13 to 0.16 in | 4 to 6 deg |

The rubber is an ESTIMATE: 7 lb per inch and a friction of 2.0. The preload stays put from 4 to 10 lb per inch, and with a
friction of 1.5 to 2.5; at 12 lb per inch and 1.5, or at 1.0, it slides 0.8 to 0.9 in in half the starts. A Cup+Pin puts the
wheels' axles 4.35 in apart; in the video they are 4.2 to 4.6. `TODO.md`, section 3, has how to measure the softness.

Loose Cup+Pins: at 45 in/s all 7 are carried off (5 before); at 8 to 25 in/s, 23 of 27 (25 before): the four missed are at
8 in/s, 0.9 in or more off centre.

The claw's gears and chains were soft too (MuJoCo's couplings are, most of all on light parts): the right pivot shaft ran up to
16 degrees behind the left one. They are stiff now (`GEAR_SOLIMP`); the preload stays put either way.

In the replay one spoke of each claw wheel is painted orange (the real ones are plain). The wheels have 6 spokes alike and
turn 40 degrees between two pictures at 1x, so plain ones look like they roll slowly backwards, as they do in the video. The
panel shows their speed.

The toggle's ratchet motor is the same kind of motor as the claw's, but keeps the weaker model. With the claw's, one sweep
of the flaps turns the toggle two faces, to the other alliance's colour. Which is real isn't measured: watch a flip.

## The goal contacts were wrong (2026-12-22)

Three faults in how the robot met a goal made runs differ for no real reason. All three are fixed in the model and
the engine; the routes were then re-tuned, because they had been tuned to the faults.

1. **The goal threw the robot up onto its base.** V4's aligner plate is 0.377 in off the tiles in the CAD and a
   goal's base is 0.39 to 0.41 in tall with a rounded rim. On rigid tiles the plate's bottom edge met the rim's top
   0.02 in down, so the push came out upward: all four wheels left the tiles (0.07 in) and the robot sometimes came
   down with the plate on the base. Real tiles are foam and the wheels sink in. `SIM3D_TILE_SINK` (0.06 in, an
   ESTIMATE: 3.5 lb a wheel on foam of 1 to 2 MPa gives 0.05 to 0.075) lowers the robot by that, and the plate meets
   the rim's side. **Measure:** the gap under the aligner plate with the robot on a tile, against the base's height.
2. **Hidden faces caught like gear teeth.** A collision shape must be convex, so the goal's base was 24 slices and
   the aligner 8 blocks, each with flat faces inside the real part. Pressed 0.03 in together, a slice could push the
   aligner out through such a face, along the rim instead of away from it: 36 kgf across the aligner with the motors
   off, and a robot that could not back off the goal. Now V4 meets one smooth shape for the base (it is a rounded
   square, which is convex) and the aligner's edge is a row of round beads (`tools/smooth-goal-contact.py`, run by
   `build-field.py` and `build-robot.py`; the slices and blocks stay for the pieces).
3. **`SIM3D_TRACE` now prints each contact's whole push** (x, y, z), which is how 1 and 2 were found.

What the routes had to change once the goal behaved like a goal:

- **Arriving.** RW's follower met the goal at 25 to 35 in/s. That pitches the robot 5 degrees nose down, the claw's
  backstop swings over the goal's rim, the lift sets it down inside, and the robot is hooked. `scoreOnGoal()` now
  takes over 3 in out, brakes to 14 in/s and holds that until the goal stops it. Pieces are let go 0.2 to 0.3 in off
  the goal's centre on average and 0.62 at worst (48 runs); before it was up to 1.8 in.
- **Backing out of a wall stack.** The 5 in arc swung the front corner on the goal's side over the goal's base (it
  used to slide over; sunk into the foam it catches). The arc is 7 in.
- **Five pieces do not fit.** Met that gently, Red Left 5 takes 15.7 to 16.2 s. Its fifth piece is only started with
  3.5 s on the clock (`timeForAnotherPiece()`); otherwise it backs clear and stops with four.

| route (57 in/s) | runs | all its pieces on goals | pins on goals | route done |
|---|---|---|---|---|
| Red Left 4 | 24 | 21 (all 4) | 92 of 96 | 12.7 s mean, 13.2 s latest, 24 of 24 |
| Red Right 4, Blue Left 4, Blue Right 4 | 12 each | 10, 11, 11 (all 4) | 44, 47, 45 of 48 | 12.7 to 12.9 s mean |
| Red Left 5 | 24 | 22 (the first 4; the fifth left out by the clock in all 24) | 92 | 12.5 s mean, 13.0 s latest |
| Red Right 5, Blue Left 5, Blue Right 5 | 12 each | 12, 10, 11 (4 or more; a fifth in 2 runs) | 49, 44, 46 | 12.3 to 12.4 s mean |
| Red Solo AWP | 6 | 0 (2 to 4 of 5) | 21 of 30 | stops on the clock (5 runs of 6); the plan needs about 18 s |

Position error over those Red Left 4 runs: mean 0.67 in, 90th percentile 1.34 in. What still fails (3 runs in 24):
the wall-stack piece let go 0.47 in off the preload pin (it does not slide over it), the cup beside a wall stack taken
instead of the stack, and one jam after the first wall stack.

## Skills, every route on the final code, and the filter (2026-12-22 notes)

These come after everything below them. The section "Scoring by the manual" above is newer: its results table
replaces the one here, which was taken before the end-of-period rest and the goals' friction were put right.

### Every route, on the final code

Default settings, seeds 1 to N, whole runs. "All 4" means all four pieces on their goals at the end.

| Route | Runs | All 4 placed | Done at, mean / latest | Position error: mean / 90th / 99th percentile | Samples within 1 in | Worst in any run |
|---|---|---|---|---|---|---|
| Red Left 4 | 24 | 24 | 12.5 / 12.8 s | 0.40 / 0.74 / 1.13 in | 97.7% | 1.7 in |
| Red Left 5 | 24 | 24 | 12.2 / 12.5 s | 0.41 / 0.77 / 1.14 in | 97.2% | 1.6 in |
| Red Right 4 | 12 | 12 | 12.6 / 12.8 s | 0.37 / 0.69 / 1.04 in | 98.4% | 1.4 in |
| Blue Left 4 | 12 | 12 | 12.6 / 12.8 s | 0.42 / 0.77 / 1.18 in | 96.6% | 1.5 in |
| Blue Right 4 | 12 | 12 | 12.5 / 12.9 s | 0.36 / 0.69 / 1.01 in | 98.8% | 1.3 in |
| Red Right 5 | 12 | 12 | 12.2 / 12.4 s | 0.40 / 0.72 / 1.22 in | 96.5% | 1.7 in |
| Blue Left 5 | 12 | 12 | 12.2 / 12.5 s | 0.41 / 0.78 / 1.22 in | 96.5% | 1.7 in |
| Blue Right 5 | 12 | 12 | 12.2 / 12.5 s | 0.40 / 0.74 / 1.21 in | 97.1% | 1.5 in |
| Red Solo AWP | 12 | 12 | 14.1 / 14.5 s | 0.55 / 1.11 / 1.86 in | 86.4% | 2.2 in |

- **Red Left 4 is the route to run.** It has 2.2 s to spare.
- **The "5" routes place four pieces, not five.** The fifth only starts with enough clock left, and it never
  did: five pieces take about 16 s at this robot's speeds. They stop cleanly, clear of the goal.
- **Red Solo AWP does not earn the AWP.** It places 4 of its 5 pieces in every run and stops at 14.1 s on average: the last wall stack and the bottom toggle need 5 s more. The whole plan needs about 19 s.
- "Position error" is the distance between where the filter says the robot is and where it is, sampled
  every 10 ms over the whole run.

What changed since the section below:

- **The wall stack hung 3.3 in low in about 1 run in 6** and then knocked the stack on the goal. The rollers
  had dropped to their light hold by the time the claw arrived (the pull-in is timed), and the lift started on
  a 40 ms stall. Now the pull-in is started again on arrival and the lift waits for 80 ms of stall.
- **The corner Cup+Pin (the "5" routes and Skills)** is aimed 1.8 in east and 1.45 in south of the piece
  (`cornerAim`). The follower cuts wide by about 3 in on the bend before it, so the claw arrived 2 in beside
  the piece. The old filter's error had been hiding that.
- **The filter** (`src/sub/mcl.cpp`):
  - Each distance sensor is read every 10 ms and used with its true age (it was read in a batch, up to 50 ms
    old, and applied as if new).
  - A reading that could be a wall or a listed thing (a goal, a wall stack, a Cup+Pin) is only used when it
    fits one of them within 1 in (`THING_FIT_IN`).
  - The position is led by 12 ms (`POSITION_LAG_S`): the motors' encoders are that old when they are read.
  - Sideways slide in bends is modelled (`TYRE_GRIP_SIDE` = 60).
  - Cups knocked over by a wall-stack grab stay on the map as "something is here, don't measure from it".
    They used to be dropped from the map, and a reading off one, taken for the wall, moved the position 2 in.

**Inside 1 in?** Nearly, not always. Over the eight "4" and "5" routes the mean error is 0.36 to 0.42 in, 96.5
to 98.8% of all samples are within 1 in, and the worst moment of any run is 1.3 to 1.7 in. On Red Left 4 the
moments over 1 in come 3 to 5.5 s into the run (the first wall stack and placing it) and at 10.5 to 11 s (the
last piece). Solo AWP is worse (86% within 1 in, 2.2 in at worst). The filter corrects all the time: every
10 ms it takes whichever sensors have a reading that fits a wall or a listed thing; it does not wait for a stop.
No piece was missed or misplaced in those 120 runs.

### Skills

`sh sim3d/run-sim3d.sh "Skills"` or pick Skills in the app. An auton whose name starts with "Skills" (or any
auton with `SIM3D_SKILLS=1`) gets the skills field and 60 s:

- Every goal empty (the pieces that stand on goals in a match are parked outside the field).
- The preload is a red/yellow pin, yellow half up.
- **Match loads:** 7 pins (3 red/yellow, 4 blue/yellow) and 7 cups wait outside the field. One load stands at
  red's corner loader at the start. When the robot has taken it and is more than 16 in away, the next one is
  put there 1.5 s later (`SIM3D_LOADER_WAIT_MS`). The loader is raised for the robot (see the notes on the raised loader), so
  the load stands on the tiles against the wall. The order and the way up are fixed, and are what the loading
  team member has to do on the field (the manual's <SG11> allows any). **Every Cup gray half up, the pin's red
  or blue half down in it, the yellow half out of the top; a bare pin yellow half up:**

  | Load | What | For |
  |---|---|---|
  | 1 | Cup + red/yellow pin | the top of the left red goal (its sixth piece) |
  | 2 | a bare blue/yellow pin | the first pin in the bottom red goal |
  | 3, 4 | Cup + blue/yellow pin | the bottom red goal |
  | 5, 6 | Cup + red/yellow pin | the bottom red goal |
  | 7 | a bare blue/yellow pin | the first pin in the centre goal |

- **The score** is the manual's (v2.2), printed at the end with each goal's count:
  - <SC3>: only the pin halves that show count. "A Pin Half is considered visible unless it is partially or
    fully nested inside a Goal or the opaque half of a Cup."
  - <RSC3>: a red half 5, in a red quadrant or on the centre goal; a yellow half 10 where it is owned (in a
    quadrant, its toggle red; on the centre goal, the robot ending in the Midfield); 8 for ending in the
    Midfield. A blue half scores 5 only in a blue quadrant or on the centre goal.
  - <RSC4>: every goal starts empty, and <SC2>: a Cup counts only on a pin. So the first thing on any goal
    has to be a bare pin.

  A goal with n pins on it shows n halves, whichever way up they are: the goal hides one half and each Cup
  one. The way up only decides their colour. A Cup hides the pin half inside its gray half, so with the gray
  half up it hides its own pin's red or blue half and lets the yellow top of the pin below show through its
  clear half; the top pin's yellow half stands free. The field's own Cup+Pins (gray half down) are all yellow.
  The line "Not the score" under it adds up every half of every pin, hidden or not. An earlier version of this
  simulator printed that as a second reading; 66799T's 118 adds up that way, the manual's text does not.

**The route** (`skills()` in `src/auton/routes.cpp`):

1. Left toggle, preload on the left red goal.
2. Wall stack by the red goal, onto the left red goal.
2b. Wall stack by the left black goal, 51 in north, onto the left red goal: Solo AWP's run at that stack, from
   the same place, and back. 4.1 s.
3. Yellow Cup+Pin by the Midfield (the nearest: east past the goal's north side and straight at it), onto the
   left red goal from the east.
4. Yellow Cup+Pin by the corner, in one straight line from 12 in east of the goal, onto the left red goal from
   the south.
5. Match load 1 (Cup + pin), onto the left red goal: six high, the top of the lift. The robot goes to the loader
   tail first: straight back from the goal down to the loader's line, one turn to face the wall, and in
   (`fetchMatchLoadTailFirst()`). It does the same for the next load.
6. Match load 2 (a bare pin), into the bottom red goal.
7. Match loads 3 to 6 (Cup + pin), onto the bottom red goal: five high. From the bottom goal the robot goes to
   the loader in one drive (a turn, then through a point 16.5 in out from the piece).
7b. The wall stack by the bottom red goal, onto that goal: six high, let go 33.4 in up. It is Red Left 5's run at
   a wall stack, turned to the bottom wall and taken from the west: after match load 6 the robot reverses to
   that run's start. Four things this step needed:
   - **It goes on last.** The grab knocks over the bare Cup beside the stack, which then lies loose. Taken as
     the goal's second piece, that Cup lay beside the goal for a later placement, 1 run in 12.
   - **The run starts at least 15.4 in north of the stack.** The reverse off the goal is straight back along
     the heading the robot sat at, so it ends 13.5 to 16.2 in north of the stack (wanted: 15.75; aiming the
     reverse further north changed nothing). Started under 15.0 the run stalled on the bare Cup for up to 2 s,
     4 runs in 4, and from 15.0 to 15.4 in 3 runs of 7, one of which then let the stack go 1.3 in off the goal.
     So from under 15.4 the robot backs up along the heading it faces by then (`backUpStraight()`), to 15.8:
     10 runs in 24 do, it costs them a quarter of a second, and none of the 24 stalled.
   - **The robot reverses 13 in west before it turns for the loader.** Turned on the spot at the goal, its back
     corner struck that Cup, which rolled across the field into the way to the centre goal, 1 run in 12.
   - **The sixth piece is set down 1.3 in further and held 0.16 s before the claw opens.** Let go as the others
     are, the pin in its top tipped over, 1 run in 6.
8. Match load 7 (a bare pin), kept in the claw.
9. Bottom toggle. From the loader the robot drives there tail first round the north side of the bottom goal,
   between the two red goals: the strip by the bottom wall now has that loose Cup on it (ploughed along to the
   toggle, it held the robot 2.3 in off the wall, 1 run in 4). The last bend, south onto the toggle, is taken
   slowly: faster, the wheels slid and the position went 4 to 8 in to one side. It backs on 0.4 in nearer the
   toggle's middle than the match start's place (4.46 in from it, not 4.86): at the match start's place the
   robot's side is flush with the toggle's mount, and backed on 0.77 in further out a flap jammed against it
   and the toggle stayed yellow, 1 run in 24 (60 points). Since then the robot has been 4.1 to 5.3 in from the
   middle and the toggle has turned red in every run that got to it, 95 of 95. It presses for a quarter second so everything is
   still, rolls the toggle twice with a pause between, and leaves as soon as it is over: within 2 in of the
   middle, or flipped as it arrived, the bar rolled on to a third face. The pin comes down to the tiles for
   the flip: the flaps share a motor with the lift and are only parked while the lift is down.
10. That pin into the centre goal, from the south-south-west.
11. Round the centre goal's east side, between it and the red/blue Cup+Pin on the Midfield's east edge, to the
    yellow Cup+Pin behind the Midfield, onto the centre goal from the north-east; then the one by the far
    corner (the robot stops 16 in short of it and faces it again: sprinted straight at, the claw's line passed
    1.5 in beside it), onto the centre goal: three high. The run ends there, in the Midfield. The last piece
    is started with as little as 4.6 s left, which is what it takes (4.5 to 4.63 s): a tenth late, the robot
    is at the goal with the piece still in the claw, inside the Midfield, and scores 148 as if it had not
    gone.

Each step from 6 on only starts if the clock leaves time for it and for ending in the Midfield.

**Six high on both red goals: where the time came from.** Fifteen pins is 158: six on each red goal, three on
the centre goal, and the Midfield. The left goal's sixth piece cannot be a match load (the seven are all
used: one on the left goal, five on the bottom goal, one under the centre stack) so it is the wall stack by
the left black goal, 4.1 s there and back. With that added and nothing else changed, the route made its 15
pins on a 64 s clock in 6 runs of 6 and finished 61.2 to 61.7 s in: 1.2 to 1.7 s too long. Three changes took
2.2 s out:

| Change | Was | Is | Saved |
|---|---|---|---|
| Left goal to the loader, twice | back off, turn, drive to a line-up point, stop, turn to the wall, in: 2.24 s | straight back, tail first, to the loader's line, one turn, in: 1.75 s | 0.5 s each |
| Match load 7, from where the robot has reversed off the bottom goal | to the line-up point, stop, turn, in: 1.71 s | one drive through the run-up point: 1.24 s | 0.47 s |
| Centre goal to its first yellow Cup+Pin | round the goal's west and north sides, 61 in | round its east side, 51 in | 0.44 s |

Two things tried for more time made it worse and are not in: backing 1.5 in less off the loader at more power
and 1.5 in less off the bottom goal. They saved 0.3 s, and the robot then met the bottom goal's tall stack
askew: it shoved at that goal 12 times in 24 runs (2 without them) and twice came off it with a side caught,
once pulling two pieces down (60 points that run).

The last piece is let go 0.2 to 1.0 s before the buzzer. A real robot that is half a second slower over the 60
ends with it in the claw at the centre goal and scores 148; one that is quicker has the time in hand. The
red/blue Cup+Pins on the Midfield's edges are no help on a red goal (a blue half scores nothing there, and
their Cup hides a yellow one).

One thing that would change this, not tried: the manual lets match loads be handed over "nested together"
(<SG11>), so if the claw can carry two nested Cup+Pins and the loader lifts clear of them, every second loader
trip (3.8 s) goes.

**Results, 24 runs (seeds 1 to 24), default settings:**

| | |
|---|---|
| Pins on goals | 15 in 24 of 24 runs: 6 on the left red goal, 6 on the bottom red goal, 3 on the centre goal |
| Both toggles red | 24 of 24 |
| Robot in the Midfield at the end | 24 of 24 |
| Last piece let go | 59.0 to 59.8 s into the 60 s |
| Score (the manual's: only the halves that show) | 158 in 24 of 24: left goal 60, bottom goal 60, centre goal 30, Midfield 8 |
| The 14-pin route before this (left goal five high) | 148 in 23 of 24 |
| Position error, worst moment of any run | 1.8 to 2.4 in |

**What went wrong on the way to that, and is fixed** (each cost a run in the 24 of an earlier version):

- The run at the bottom goal's wall stack starting too near the wall and stalling on the bare Cup beside it:
  step 7b's back-up.
- A flap jamming on the bottom toggle's mount: step 9's 0.4 in.
- A Cup knocked over at the first wall stack rolling across the field into the robot's way: the rolling
  resistance in the notes on the faster lift above.

**What is left.** In the versions before the rolling resistance, seed 7 took the yellow Cup+Pin by the corner
with the pin but not its Cup (the rollers pushed it 3.4 in before they had it) and let the bare pin go 3.4 in
above the stack: 148. It did not happen in the final 24, but nothing was changed to prevent it. And the margin
is time: see above.

All seven match loads are used. Each step from 6 on is only started if the clock leaves time for it and for
ending in the Midfield.

Match load 1 used to be fetched by a line-up point 14 in out from the piece, with a turn there; an earlier
version came to it 2 in nearer the wall, struck the wall in that turn and was shoved 2.5 in sideways. From the
left goal the robot now reverses to that same point (an inch short: it runs on) and turns once.

**How it differs from 66799T's run** (their step list is below):

| | 66799T | This route | Why |
|---|---|---|---|
| Red goals | left 6 high, bottom 5 | both 6 high | The bottom goal's sixth is the wall stack beside it; the left goal's is the wall stack by the left black goal |
| Centre goal | nothing | 3 high: match load 7, then the two yellow Cup+Pins from behind the Midfield | 30 points, with the robot ending in the Midfield |
| Pins on goals | 11 | 15 | |
| Match loads | Cup + pin first, any way up | the order and way up in the table above | Only the halves that show score: gray half up, every half that shows is yellow |
| Order of the field pieces | Midfield, corner, load, wall stack, load | wall stack, second wall stack, Midfield, corner, load | The wall stacks go on while the goal is low (Red Left 5's start, Solo AWP's second stack); then the nearest piece first |
| Bottom toggle | left neutral | flipped to red | With it neutral the yellow halves on the bottom goal score nothing |
| Score by the manual's rule (halves that show) | not known: it depends on which way up their loads went in | 158 | |

**Estimates in it. Check each on the field before trusting the route:**

| Estimate | Value | Where | Check |
|---|---|---|---|
| Where a match load stands when it is handed over | (-68.22, -58.76), the middle of the raised loader's tube | `LOADER_PIECE` in `auton.hpp`, `LOADER_SPOT_*` in `engine3d.cpp` | raise the loader on a load and measure from the two walls |
| How easily a piece on its side rolls | rolling resistance 0.02 | `SIM3D_ROLL_RESISTANCE` (`sim3d/settings.json`, `stepRolling()` in `engine3d.cpp`) | roll a Cup on a tile at walking pace: at 0.02 it stops from 9 in/s in about a foot |
| How far the loader is raised | 8 in | `LOADER_RAISE_IN` in `engine3d.cpp` | a ruler: it has to clear the claw and the top of a Cup+Pin, 9.9 in |
| Time for the team member to bring the next load | 1.5 s | `LOADER_WAIT_MS` | a stopwatch (66799T's loads were always there when the robot came back) |
| The Midfield | the square inside the four red/blue Cup+Pins, 23.55 in each way | `MIDFIELD_HALF` | the manual's field drawing |
| Time for one match load, and for the finish | 6.0 s, 6.5 s | `SKILLS_LOAD_S`, `SKILLS_FINISH_S` | a stopwatch at practice |
| The loader pick-up | 34 in/s in, 7 in straight back out, lift after 3.5 in | `LOADER_*` in `moves.cpp` | watch one |
| Time for the bottom goal's wall stack | 4.2 s | `SKILLS_WALL_STACK_S` | a stopwatch (3D sim: 4.1 s) |
| How far the robot runs past the end of the path to the line-up | 2.1 in | `LINE_UP_OVERRUN_IN` in `routes.cpp` | stop it at the line-up and measure from its centre to the bottom wall: 11.4 in |

The raised loader is five plain boxes in the field model (its tube's front and sides, and the bracket's two
flanges), and the simulator stands the piece on the tiles between the flanges. How a real loader leaves the
piece when it is lifted off it, and how high it goes, are not known here: the pick-up is the least proven part.

### 66799T's run, step by step

From their video "VEX Override 66799T 10/25 official 256 skills" (the "AUTO 118" part). Read from frames
of a partial copy of the video: run time 0 to 55 s was readable, **the last 5 s were not** (three thumbnails
only), so the end is partly inferred. Positions are good to 3 to 5 in.

| Run time | What it does | Goal afterwards |
|---|---|---|
| 0.0 to 0.7 s | Against the left wall, flips the left toggle to red | |
| 0.7 to 2.5 | One arc onto the left red goal from the north, places the preload | left: 1 |
| 2.5 to 6.5 | Yellow Cup+Pin by the Midfield, onto the left red goal from the east | left: 2 |
| 6.5 to 10.8 | Yellow Cup+Pin by the corner, onto the left red goal from the south | left: 3 |
| 10.8 to 15.8 | Red corner loader (waits 1.7 s), match load 1 (Cup + pin), onto the left red goal | left: 4 |
| 15.8 to 21.7 | Round the south of the goal to the wall stack, nose to the wall, backs out south-east, places | left: 5 |
| 21.7 to 27.6 | Loader, match load 2 (Cup + pin), places at full height | left: 6, about 40 in tall |
| 27.6 to 32.7 | Loader, match load 3 (a bare pin, red half down), into the bottom red goal | bottom: 1 |
| 32.7 to 54.1 | Four more loader runs (Cup + pin each), about 5.3 s each, onto the bottom red goal | bottom: 5, about 34 in tall |
| 54.1 to 60 | Backs away west, then (not readable) ends in the Midfield, south-west of the centre goal | |

Their score: left quadrant, toggle red: preload 15, three yellow pins 60, two match loads 20 to 30; bottom
quadrant, toggle neutral: red halves only, 5 to 15; Midfield 8. That is 118 whichever of the match loads were
red/yellow.

## Routes that finish, the grip, and the EKF (earlier notes)

These come after everything below and replace what it says about the claw's grip, the lift heights and the MCL.

**Numbers, Red Left 5, 24 runs (seeds 1 to 24), default settings:**

| | EKF with landmarks (default) | particle MCL, walls only |
|---|---|---|
| all 5 pins on their goals | 20 of 24 runs | 0 of 24 |
| pins on goals | 109 of 120 | 62 of 120 |
| position error, mean / 90th percentile | 0.72 / 1.35 in | 1.53 / 2.83 in |
| time within 1 in / 2 in | 74% / 98% | 30% / 76% |

The fifth pin is let go at 14.3 to 14.6 s and the route ends by 14.9 s. Red Left 4: all 4 in 20 of 24 runs, ends
at 11.8 s on average. Red Right / Blue 4 and 5 are the same routes mirrored and score alike (6 runs each). Solo
AWP does **not** work: 2 or 3 pieces, not inside 15 s (`routes.cpp` says why). `LOCALISER=mcl` in the
environment runs the old filter for comparison.

What changed to get there:

- **The claw holds what it bites** (`SIM3D_CLAW_HOLD`, on by default; `contact` gives the old friction-only
  claw). ASSUMPTION, from the team: the real ratchet claw grips cups and pins firmly and they drop straight
  down when it opens. In the model a piece touched by a roller while the motor pulls in is drawn to the seat
  against the backstop and rides with the lift until the motor reverses. Friction alone let pieces slip out or
  hang 1 to 2 in low.
- **A goal's stack is as tall as its top piece.** A Cup+Pin on a goal is a cup with its pin standing 3.3 in out
  of the top, so each one raises the stack 6.75 in, not 3.3. The run summary now measures the whole stack
  ("the top of what's on it"), and the code has `LIFT_PER_PIN` (250) and `LIFT_PER_CUP_PIN` (515). Before, the
  third piece on a goal was carried into the pin below it every time.
- **Placement bench** (`PL_BENCH=1`, auton "PL Bench"): a Cup+Pin let go over a goal's pin still goes on when it
  is up to about 1.4 in off centre, set down or dropped from 1.3 in. Over the preload pin on a red goal it
  failed at 0.6 in: that pin wobbles on the short stake.
- **The wall stack** is run at in a straight line 28 degrees off square, from a stop on that line
  (`backOntoWallStackRun()` works out how far to reverse off the goal to be on it). The lift waits for the
  rollers to stall on the stack.
- **Into a goal:** the goal is what stops the robot, at about 35 in/s. The robot bounces 0.1 to 0.2 in and
  about 1 time in 10 lands with an aligner on the goal's base, which pivots the reverse off it (`backAway()`
  notices the turn and reverses 4 in more). Ending the
  path 1.5 in short instead placed far fewer pins (95 of 120), so the firm stop stays; with the lift over
  12 in up it comes in at 0.45 of top speed. The drive in also ends as soon as the goal has stopped the robot
  (it used to push on for 2 s when the position was an inch short: the "stuck at the goal").
- **Fast bends:** at full speed the robot slides 2 to 3 in outward on a tight bend (omni wheels, 0.2 sideways
  grip, ESTIMATE) and the odometry can't see it. The bend past the red goal is taken at 0.55 of top speed. A
  sideways-slide term in the odometry (`TYRE_S`) made every route worse and is off.
- **The EKF** (`src/sub/mcl.cpp`, `LOCALISER`): `include/mcl.hpp` describes it. `EKF_TRACE=1` prints every
  reading it uses.

Not done: the error is not inside 1 in all the time (74% of it). What is left is the slide in fast bends, the
wheels spinning while pressed on a goal (the seat reset then fixes it), and the sensors reading 1.2% long
(`SCALE_*` in `mcl.hpp` are still 1.0: measure them on the field).

## What the runs showed (2026-12-23)

All 12 routes, before and after the sideways model and the claw's release changed (the robot's code as it was):

| | Before | After |
|---|---|---|
| Routes with a let-go over a goal, clear of what was on it (the table's "Goal") | 3 of 12 (the preload let go short of any goal in 7, at a goal's rim 3.65 in off its middle in 3) | 12 of 12 |
| RW's position off, worst in each route | 26 to 52 in | 9.5 to 31 in |
| RW's position off at the end | 19 to 52 in | 4 to 30 in |

What threw RW's position out after that, and what was done about it (the MCL and `scoreOnGoal`, in the
simulator's copy of the robot's code, 2026-12-23):
1. **Once 6 in out, the MCL couldn't come back.** A wall reading saying the position was more than 6 in out was
   taken to be something else in the beam and ignored. Now the MCL keeps how far out the position may be along x and
   along y: 0.75 in when set, growing by 5% of each inch driven and by every inch the wheels slip, brought down by
   wall readings. A repeated wall reading may move the position up to 3 times that (6 to 30 in).
2. **Wheels turning while the robot doesn't move.** Off its line by 2 to 3 in, the robot's rear corner skids (0.125
   in off the tiles) catch a goal's base (0.40 in tall), or its front rides up onto one; a side's wheels lose the
   tiles and spin, and the odometry counted inches the robot never went (75 in in Red Left 4's second wall stack).
   Now, when the encoders say the robot turned more than the IMU did, the side that turned less is taken to be the
   gripping one, and the rest is taken back out (nothing at all when the two sides go opposite ways, a stuck turn
   on the spot). When the IMU turned more (a goal or a wall turned the robot), only the uncertainty grows. The
   position never goes nearer a wall than 6 in (half the robot's width): RW once had it 59 in past one.
3. **`scoreOnGoal` set RW's position to the goal's seat when the robot wasn't there.** Now it doesn't if the robot
   was still moving in the last 50 ms of its press onto the goal (nothing stopped it). (A rule letting a sure MCL
   overrule the seat was tried and taken out: the MCL was 3 in out in most of the routes it overruled.) Of 30
   jumps of RW's position (resets and the MCL moving it in one go) in the 12 routes, 28 made it nearer the truth.

| RW's position off, all 12 routes | Before the MCL changes | After |
|---|---|---|
| Worst in a route, the mean of the 12 (seeds 1, 2, 3) | 18.4, 29.8, 20.3 in | 7.5, 8.9, 10.6 in |
| At the end, the mean | 13.9, 27.8, 16.9 in | 4.1, 5.0, 4.5 in |
| Worst of all | 31, 63, 46 in | 12, 14, 16 in |

Still to come: **the MCL gets few readings it can use.** In Red Left 4 it used 24 of about 1300 (three sensors at
30 a second for 15 s): the rest had the beam more than 12 degrees off square to a wall (369), nothing in range
(363), under 1.5 or over 60 in (207), a goal or piece maybe in the beam (132), the back sensor's beam maybe on a
toggle (112), or the robot turning faster than 150 degrees a second (69). The routes face within 12 degrees of
square 15 to 45% of the time, within 20 degrees 26 to 61%. Whether the sensors read right on the field's clear
walls at 20 or 25 degrees is a practice test (`TODO.md`, section 4); the simulator's sensor is a ray, so it can't
say. The new numbers (`DRIFT_PER_IN`, `SLIP_IGNORE_DEG`, `SEATED_STOPPED_WITHIN`) are estimates too.

### Toward 3 in (2026-12-23, later)

The aim: the robot's true path within 3 in of the planned one (the replay's solid line), all the way. Measured
here as the true position's distance from the plan, worst in each route, 12 routes at seeds 1, 2 and 3 (36 runs):

| True path off the plan | Before | After |
|---|---|---|
| Worst in a run, the median | 6.3 in | 3.4 in |
| Runs never more than 3 in off | 4 of 36 | 13 of 36 |
| Runs never more than 4 in off | 12 of 36 | 23 of 36 |
| Time spent more than 3 in off | 14.1% | 10.6% |

What changed:
1. **Curves slowed** (`path_max_lateral_accel` 120 to 55 in/s^2, `rw-config.cpp`): at 120 every route slid about
   4 in sideways in its first bend, which the encoders can't see.
2. **The swing onto a wall stack starts slow** (`slowTo()` before it, 12 in/s): the path could end at 20 in/s, and
   on the swing's 5 in radius the robot slid 2.5 in along the wall, then jammed its claw beside the stack.
3. **No goal-seat reset while the robot is still turning** (`SEATED_STEADY_DEG`): arriving at an angle, it pivots
   on the goal with its claw short of the notch, and the reset put it 2 in wrong. The resets that are made land
   within 0.2 in of the truth in 71 of 76.

Tried and left out: the MCL taking readings up to 20 or 25 degrees off square (worse: an angled beam catches goals
and pieces more; the cause was pieces missing from its list, fixed in "The MCL at any angle" below), turns with an acceleration limit (`turnProfiled`) and drive slew limits (no better over three
seeds), and pressing longer into a goal (later moves suffer more than the reset gains).

What still keeps it over 3 in:
- **The wall stacks.** No route takes one in the simulator (nor did it before): the robot's front corner at 22
  degrees meets the bare cup beside the stack, the claw stops 3 in short, and when the lift goes up the claw
  hooks the stack and the robot sits there, wheels spinning, for the rest of the auton. That is the 11 to 15 in
  runs. Above, "Wall stacks have a bare cup touching them on each side"; the test is in `TODO.md`, section 3.
- **Where no sensor sees a wall square on.** Running in to a wall stack (60 degrees off square, then 22) no
  sensor is within 12 degrees of square to a wall in range, so the position along that wall goes unchecked.
  (Since fixed: the MCL now uses readings at any angle, below.)
- **Driving into a goal.** It meets the goal at up to 40 in/s and the wheels count about 1.5 in more; the seat
  reset fixes that 0.2 s later.

RW's own idea of where it is was little changed by these (off by 2.5 in on average, as before); the robot follows
the plan better because it slides less and the resets it makes are right.

### The MCL at any angle (2026-12-23, later still)

The MCL used a reading only when its sensor was within 12 degrees of square to a wall, a quarter of the time or
less. Now it uses one at any angle up to `MAX_INCIDENCE_DEG` (60): a wall reading tells one coordinate (x for the
left and right walls) whatever the angle; the angle only makes it lean harder on the heading. `src/sub/mcl.cpp`:
- **The cone.** A time-of-flight sensor reports the nearest thing in its cone, so at an angle to a wall it reads
  the cone's edge nearest square, not the middle. The MCL matches each reading against the nearest wall over a fan
  of rays across the cone, and the simulator's sensors are a fan of 9 rays too (`SIM3D_BEAM_HALF_DEG`, 14: a
  guess, to be measured: `TODO.md`, section 4; 0 gives the one ray of before).
- **The heading.** Each guess carries its own small correction to the IMU's heading, spread by every degree turned,
  so the readings at an angle sort the heading out too. A reading counts for less the more it leans on the heading
  and the faster the robot turns.
- **What is in the way.** At an angle a beam crosses much more of the field before the wall. The MCL's list of
  things in the way was missing half the Cup+Pins that stand on the field at the start, and each wall stack's two
  neighbour cups, so angled readings off those were taken for the wall. All are on it now.
- **Moving the position.** Three readings running that put the position out by inches move it there in one go, as
  before, at any angle, but a reading shorter than the wall (which a piece knocked into the beam makes) may move it
  no more than `RELOCATE_MIN_IN` (6). Moving it is along the ray that found the wall.

The cone sensors make the old MCL a little worse (beams catch more), so the comparison is on them. 12 routes,
seeds 4, 5 and 6 (36 runs; seeds 1 to 3 were used to tune):

| | Old MCL | Any angle |
|---|---|---|
| RW's position off, averaged over the run | 2.95 in | 2.10 in |
| Time RW's position is more than 3 in off | 34.8% | 25.5% |
| RW's worst in a run, averaged | 6.9 in | 5.7 in |
| True path's worst off the plan, averaged | 5.7 in | 4.6 in |
| Time the true path is more than 3 in off the plan | 14.8% | 11.6% |

Where it still goes over: after the robot is shoved or slides (a wall stack's press, a goal seat) where no sensor
has a wall in range and clear of pieces (one runs into the wall stack, one has no wall within 60 in, one is past
60 degrees), and when the robot is stuck with its wheels spinning (the odometry runs on; once the beams see the
wall again the position comes back).

## What the runs showed (2026-12-22)

All 12 routes, in two set-ups: as modelled, and with the 2D simulator's skid and the lift holding
(`SIM3D_SIDE_MODEL=2d SIM3D_LIFT_IDLE=hold`). These rest on the estimates above. The 2D simulator has no pieces (its
claw motor always reads 500 mA, so it never feels a grip, and its "Scored" means the claw got to the goal), so
these runs are the first test of the grabs. Both set-ups run the same robot code.
1. **The claw takes the preload** in every route: it pulls it to 6.33 in ahead of the robot's centre, and the
   motor stalls.
2. **The preload at its goal.** (From before the claw held it: "Why the preload wouldn't stay in the claw", above. It now
   slides about 0.15 in and tilts about 5 degrees.) As the lift rises the pin slides about 0.9 in down the claw and tilts about 18
   degrees, so at `LIFT_ALLIANCE_GOAL` its tip is about level with the goal's rim as it leaves the claw (0.04 in
   below it, measured in Red Left 4; the report's "bottom", the lowest point of a pin 1.6 in in radius, reads 0.07
   to 1.18 in too low). Let go 0.31 in off the goal's middle, it drops in (the three Red Left routes); 0.6 to 2.6
   in off, it falls off (the other nine). (Corrected: this README said 1 to 1.8 in too low before; that was measured
   0.1 s after the pin left the claw, when it had already dropped into the goal.)
3. **As modelled, the first bend slides wide** and the preload is let go 4.0 to 4.3 in from its goal's middle, so it
   misses; RW's position is 19 to 48 in off at its worst in each route. With the 2D skid it is let go 0.3 to 1.6 in
   off the middle but 0.5 to 1.1 in too low, and doesn't stay on the goal either: 0 of 24 runs end with it there.
   (Numbers from the last runs on 2026-12-22; before, point 2's three Red Left routes dropped it in.)
4. **After the preload, no planned piece is taken** in any route. A check of every grab found why:
   - **The claw code thinks it has gripped before it gets there.** The grabs start the claw at the start of each
     approach (`clawGrab()` in `grabLoosePiece` and `grabWallStack`, `src/auton/moves.cpp`), and `claw.cpp` counts
     any current over `CLAW_SPIKE_MA` (900 mA) after the first 150 ms as a grip. The arms swing shut within about
     0.2 s, and the empty claw, spinning against the arms' drag, draws about 1080 mA here. So every intake after
     the preload (23 of 23) switched to `CLAW_GRIP_POWER` 160 to 230 ms after it started, the rollers stalled at
     30 of 127, and the claw met the piece with its rollers stopped and pushed it. With a higher threshold, the
     first off-centre touch still raises the current to 1500 to 1650 mA. On the bench (the robot driven straight
     at a loose Cup+Pin at 45 in/s): taken at 0 of 7 offsets as the code is; at 5 of 7 (up to 1.2 in off the
     claw's middle) with the switch to grip power turned off; at 7 of 7 when the claw starts 12 to 16 in before
     the piece. The empty current here comes from the claw drag (0.1, chosen) and the 5.5 W motor's stall current
     (1800 mA, ESTIMATE; VEX gives 2.5 A, which would make it higher). Whether the real claw reads over 900 mA
     empty: run it empty at practice (`TODO.md`, section 3).
   - **Wall stacks have a bare cup touching them on each side** (3.16 in apart along the wall; a cup is 3.15 in
     across). At the grab the closed rollers overlap those cups, and the planned swing overlaps the near one by
     0.24 in. On the bench the stack was taken 0 times in 93 with those cups there, and 3 of 3 with them removed.
     Real cups may slide aside; `TODO.md` section 3 has the test.
   - **The lift heights don't count what is on the goal.** (Fixed since: `LIFT_PER_PIN`, `LIFT_PER_CUP_PIN`.) A black goal starts with a yellow pin whose top is
     9.10 in, but `LIFT_NEUTRAL_GOAL` (450) is lower than the alliance goal's second height (550); a Cup+Pin adds
     6.69 in to a goal where `LIFT_PER_PIECE` adds 3.28 in (at 0.0131 in per degree). In Red Left 5 the claw ran
     into a black goal's pin and held the robot up for about 2 s.
   - **The robot rides up on goal bases.** In the CAD the front aligners' bottom is 0.02 in below the top of a
     goal's base, so pressing into a goal the robot can ride up on it and spin its wheels for seconds; raised
     0.05 in in the model, it doesn't. `scoreOnGoal` then resets RW's position to the goal's seat although the
     robot isn't there, and the next moves start from a pose 5 to 29 in wrong. Whether the real robot rides up
     on a goal base: unknown.
   - **Time.** The routes run to 15 s here. With the hangs and contacts above removed, Red Left 5 finished at
     14.91 s and Red Left 4 needed 0.1 to 0.7 s more. In the 2D simulator Red Solo AWP finishes with 0.17 s to
     spare.
   - With all of the above removed (the switch off, the cups beside the stack gone, the aligners raised), the
     claw took the first wall stack in 1 of 2 runs and carried it to the goal. The rollers were rigid
     then; they squash now ("The claw").
5. **The start's toggle flips to the route's colour and ends seated in all 12 routes, in both set-ups** (rewritten
   later on 2026-12-22; before, none did). The bar swings 146 to 163 degrees and drops back onto its seat at 120. In 6
   of the 24 runs, all with the 2D skid, the next colour is on top for 0.15 s on the way. With the 2D skid the second
   toggle turns to our colour too in Red Solo, Blue Solo and Blue Right AWP, not in Red Right AWP; as modelled no AWP
   route turns its second one. It took four changes, three of them to the robot's code:
   - The toggle's and flaps' physics (above).
   - `RATCHET_TURNS_PER_FLAP_TURN` is 2, not 3: teeth counted in the V4 CAD, 36T to 36T, then 8T to 16T. With 3 a flip
     turned the flaps 1.5 times too far and the second flap pushed the bar as well. If the robot was built with other
     sprockets than its CAD, this is wrong (`TODO.md`, "Flap angle").
   - `startAtToggle()` presses the robot onto the wall during the flip, as the second toggle's move already did.
     Without it the flaps push the robot about 0.15 in off the wall.
   - The start is 4.86 in along the wall from the toggle's middle, not 6.78: there the outer flap was over the
     toggle's mount and jammed on it.

   What it still depends on, neither measured:
   - The flaps' stiffness. The first toggle's flip from four starts in both set-ups (8 runs at each of 10 stiffnesses
     from 0.02 to 0.07 N·m/rad; the default is 0.05): 78 of 80 turned one face and seated, 2 stopped unseated at 171
     and 173 degrees, close to tipping over. At 0.1 the flaps are too stiff: 0 of 8, the bar turned 5 degrees.
   - The sweep. Settled 2026-12-23 (see "The flaps turn the other way" in the notes on scoring by the manual): the flaps' tips behind the robot go up, the other
     alliance's colour comes up first, and a flip is two rolls (`TOGGLE_FLIPS_RED` and `TOGGLE_FLIPS_BLUE` in
     `src/auton/moves.cpp`).
6. **The lift sinks** 0.5 to 2.0 in during a route at 0 V.

Earlier (2026-12-21), with the claw by rule (a piece held where it was taken), the preload scored in all 12 with
the 2D skid. The claw in the simulator has changed since.

Fixed later on 2026-12-22 (the numbers in points 2 and 4 are from before):
- The toggles: friction on the mounts, the flaps' bending and contact, and the faces' colours (above).
- `SIM3D_SIDE_MODEL=2d` pushed at the robot's centre of mass, 1.61 in behind the middle of its wheels, so a turn on the
  spot moved the robot 1.5 to 3 in. It pushes at the wheels now.
- A `setPose()` mid-route more than 6 in from the truth re-anchored RW's frame, so "off by" read too small. An auton in
  the field's coordinates stays in them now, and "off by" shows the whole error. (The 2D simulator still re-anchors.)
- "took" counted pieces pushed ahead of the shut rollers.
- The preload was red/red.
- The claw ("The claw", above). In the 12 routes every preload is now held until the code opens the claw, but only 2 more
  pieces are taken in all of them: the robot isn't where the code thinks it is (24 to 54 in off at its worst), and a
  claw can't take a piece the robot doesn't reach. With `SIM3D_SIDE_MODEL=2d SIM3D_LIFT_IDLE=hold`: 3, where it was 0.

### Slowed autons

`SIM3D_AUTON_SPEED=0.5 sh sim3d/run-all.sh` shows the routes at half speed. **Slower doesn't stop the sideways slide
here** (Red Left 4, Red Left 5 and Red Solo AWP, 2026-12-22): by the first goal RW's position is up to 5.5 in off at
half speed and 5.4 in at full. The default sideways model slides as far at any speed ("Omni wheels sideways", above).
With `SIM3D_SIDE_MODEL=2d SIM3D_LIFT_IDLE=hold` it is 1.0 in and 1.4 in. Which one the real robot is like isn't known.

## Any robot

```
sh sim3d/app.sh
```

Opens the app in your browser (it runs on this computer only). It opens on V4; for another robot:

1. **Drop the robot's CAD in.** The whole robot as one STEP file. In about a minute it works out what every part is,
   what is bolted to what, which shafts turn, which gears and chains join them, where the motors are, what lifts and
   what swings, and draws it with a slider for each mechanism. It lists what it wasn't sure of. Where the CAD is wrong
   or can't show something (how far an arm goes, which way a ratchet's pawls catch), change it there and build again.
2. **Put the code's folder in.** Any PROS project. It finds the ports, matches each one to a motor in the CAD by the
   names in both, works out which way each mechanism turns, and says what doesn't agree. You can change any of it.
3. **Run an auton** and watch the 3D replay. *How sure is it?* runs it 12 times with the unmeasured numbers moved about
   and says what came out the same. *Speed* at 0.5 drives the auton at half speed, for code with an `AUTON_SPEED`.
4. **Change the numbers** and the field, as for V4 ("Change anything", above).
5. **Make it match the real robot.** Put in the log of a real run (`run_NNN.csv` from the SD card). It compares, and
   fits the wheels' grip to it. (The lift needs a ruler: how many inches it rises, divided by the motor degrees.)

The same from the command line:

```
sim3d/.deps/venv/bin/python -I sim3d/tools/build_any.py ROBOT.step --name my-robot
sh sim3d/run-any.sh my_robot --check --code ~/my-project
sh sim3d/run-any.sh my_robot "Auton Name" --start X,Y,HEADING --code ~/my-project
sh sim3d/study.sh spread my_robot "Auton Name" --start X,Y,HEADING
sh sim3d/study.sh compare my_robot "Auton Name" --start X,Y,HEADING --log run_012.csv --fit
```

**How exact it is.** The gears, sizes, weights, motor powers and shapes come from the CAD, and the code is yours. But a
CAD file doesn't say how well the wheels grip the tiles, how much each joint rubs, how the lift's string winds, how
stiff rubber is, or how charged the battery is. Those are estimates until measured, and small differences grow: once one
grab is missed, everything after it is different. *How sure is it?* says how far into a run to believe it. Fitting it to
real logs is what makes that longer.

How well the fitting works was tested on a made-up "real" log (V4 on Red Left 4 with other grips and another lift): the
run went from 2.9 in off the log to 0.3 in off (the usual difference), and sideways grip came out at 0.33 where 0.31 was
right. Forward grip hardly shows in that route: 0.73 to 0.89 matched about as well. No log of the real robot has been
tried yet.

**What it needs from the CAD.** Real VEX parts with their usual names ("36T High Strength Gear", "V5 Smart Motor"), in
place, motors on their shafts. Chains, string, rubber bands and tubing needn't be drawn: two sprockets in line are taken
as chained, and a lift with a winch as strung.

**What it doesn't do.** Holonomic and H drives, pneumatics, rubber bands, and tracking wheels and rotation sensors that
aren't on a motor's shaft. Code that uses a library that only comes built for the V5 brain (LemLib, okapilib, LVGL
screens) can't be compiled for this computer. The field and its pieces are this season's.

**How its mechanisms are simulated.** Every shaft, arm and lift stage is a MuJoCo joint. Gears, chains, linkages,
strings and ratchets are couplings between joints, motors push on the joints they are geared to with the V5 motors'
torque curves (5.5 W motors at their own 200 rpm), and rubber parts bend. The drive is as V4's, with each side's own
motors, gears and wheels, omni or not. V4's hand-made model (`sim3d/model`) doesn't use any of this and runs as before.

Checked with `sim3d/tests/`: V4's STEP export against its hand-made map (every one of 1001 parts in the right moving
body), and a made-up second robot with a plain PROS project, from its CAD file to its replay. V4 and that one are the
only robots it has seen, so look over what it says about yours.

Robots are kept in `sim3d/robots/NAME/`: `fixes.json` is your corrections and what was fitted (kept when the CAD is put
in again), `map.json` what was found, `mechanisms.txt` and `robot.xml` what the engine loads, `wiring.txt` the ports.

## A new CAD of V4 (the hand-made model)

When the robot changes, export it from Fusion as STEP (File > Export > STEP, the whole robot), then:

```
sh sim3d/run-all.sh --cad ROBOT.step
```

That turns the STEP into the robot's mesh (`tools/step-to-mesh.py`; how long that takes for the whole robot isn't
known yet), rebuilds the robot (`tools/build-robot.py`: shapes, masses, mechanisms, the drawing; about 20 s), and
runs every route. Your code needs nothing: each run
builds it.

What can't be automatic, and why:
- **What moves.** A CAD file has no joints (the V4 CAD has none, and STEP can't carry them), so which parts are the
  lift's stages, the claw's arms and rollers, the winch, the ratchet and the flaps, and the axes they turn about,
  is a map in `tools/build-robot.py` ("Where the mechanisms are", and `assign()`, by assembly name). A new CAD with
  the same mechanisms in the same places needs nothing. If they moved or were renamed, the build stops before
  writing anything and says which part of the model got no parts and which name or number to change.
- **Which way the robot faces.** `tools/step-to-mesh.py` finds it from the CAD: the four parts named "Omni" are the
  drive wheels, the parts named "Claw" are the front. Other names: change `WHEEL_NAME` and `FRONT_NAME` there.
- **What isn't in the CAD:** the string's drum, how far the stages slide, the claw's drag, the flaps' stiffness,
  the motors' rotors (the estimates table). A new mechanism needs code in the builder and the engine.
- **Hidden parts:** Fusion may or may not export them; the build lists every assembly and where its parts went.
- **Untested:** `step-to-mesh.py` hasn't been run on a real export of this robot yet (only on a single part, where it
  stops as it should; "Any robot" reads one without a problem). The robot here was read straight out of Fusion; its mesh is in `sim3d/cad/`, not in git
  (21 MB), and `python3 sim3d/tools/build-robot.py` rebuilds from it on this computer.

## Files

```
setup.sh              downloads MuJoCo and three.js into .deps/ (and, with "cad", Python's CAD tools)
run-sim3d.sh          builds and runs one route (like sim/run-sim.sh)
run-all.sh            builds once and runs every route, then the summary
routes.txt            the routes run-all.sh runs, with their starts
app.sh, app/          the app: its server and page ("Change anything", "Any robot")
settings.json         every number that can be changed: its value, slider, where it came from, how to measure it
run-any.sh            runs an auton on a robot built from its CAD (tools/run_any.py)
study.sh              how sure a run is, and fitting it to a real run log (tools/study.py)
engine3d.cpp          the engine: the same hooks as sim/sim-engine.cpp, with MuJoCo for the physics
any-robot.h           the engine's part for robots built from their CAD: mechanisms read from a file
plain-main.cpp        runs a PROS project that doesn't use RW-Template
viewer3d.html         the replay page (copied to out/ with the run and three.js inside)
model/world.xml       the world: includes the three below, 1 ms steps, inches
model/robot.xml       the robot                    } written by tools/build-robot.py
model/robot-render.js its drawing (every part)     }
model/field-render.js the field's drawing            written by tools/build-field-render.py
model/field.xml       the field's fixed parts      } written by tools/build-field.py
model/pieces.xml      the Cups and Pins            }
model/meshes/         collision shapes (robot_*: the robot's)
model/pieces.txt, pieces.json, shapes.json: the pieces' colours and places, the parts' outlines
tools/build-robot.py  builds the robot model from its CAD mesh
tools/step-to-mesh.py turns a STEP export of the robot into that mesh
tools/cadread.py      reads a STEP or GLB file: every part's shape, place, name and colour
tools/recognise.py    works out what each part is and what moves
tools/build_any.py    builds a robot in robots/ from that: model, mechanisms, drawing
tools/wire.py         matches the code's ports to the CAD's motors, and which way each turns
tools/build-field.py  builds the field model from the official field CAD
tools/build-field-render.py  draws the field for the replay page from the same CAD
tools/meshcut.py      cuts CAD meshes down for the two drawings
tools/field.py        what is on the field, changed: pieces added, moved, taken off, blocks
tools/summary.py      run-all.sh's table
tools/auton_speed.py  SIM3D_AUTON_SPEED: slows the autons in the simulator's copy of the code
tools/mechtest.cpp    the mechanisms on their own (mechtest.sh builds and runs it)
tests/                test_recognise.py (V4's STEP against its hand-made map), test_any.py (another robot, through the app),
                      test_settings.py (the numbers and the field, against the engine and through the app)
cad/                  the robot's CAD mesh, and files put into the app (not in git)
robots/               the robots built from their CAD (not in git)
```

### Rebuilding the field model

Only needed if the field changes. Get VEX's official Override field CAD (`v5rc-override-fieldcad.zip`, with
`276-9250-000 (2026-04-26).STEP` inside), then (after `sh sim3d/setup.sh cad`):

```
sim3d/.deps/venv/bin/python sim3d/tools/build-field.py "276-9250-000 (2026-04-26).STEP"
sim3d/.deps/venv/bin/python sim3d/tools/build-field-render.py "276-9250-000 (2026-04-26).glb"
```

The first time it turns the STEP into a GLB next to it (a few minutes); after that it takes about 20 s. It cuts
each hollow part (goal tops, cups) into slices around its axis, so a pin can drop into a goal or a cup. It writes
the model and settles the pieces where the CAD has them.
