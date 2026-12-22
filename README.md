# VEX 3D simulator

Runs a VEX V5 robot's real autons in 3D physics (MuJoCo) on a Mac, on this season's Override field, and shows a 3D replay.
Made for team 901E's V4 robot; it can also build a robot from its CAD (a STEP file) and run any PROS project's code.

```
sh sim3d/setup.sh cad     once: downloads the physics engine and the CAD tools
sh sim3d/app.sh           opens the app in your browser
```

In the app: pick an auton and run it, change any estimated number with a slider or by typing, move the Cups and Pins about,
and compare runs. Most of those numbers haven't been measured on the robot, so read the results as things to check at practice.

| Folder | What is in it |
|---|---|
| `sim3d/` | The 3D simulator. [Its README](sim3d/README.md) has everything: options, estimates, how it works |
| `sim/` | The 2D simulator. The 3D one shares its runner and its stand-ins for PROS |
| `src/`, `include/` | A copy of the V4 robot's code, which the simulators run |
| `TODO.md` | What to measure on the real robot |

The robot code here is a copy. The current one is the `vex-901e` project: put that folder in the app's code box to run it.
This repo can't build or upload to the robot.
