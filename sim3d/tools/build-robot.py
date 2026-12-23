#!/usr/bin/env python3
# Builds the 3D simulator's robot from the V4 CAD mesh, in one go:
#   sim3d/model/robot.xml           the MuJoCo model (bodies, joints, couplings, motors, masses, collision shapes)
#   sim3d/model/meshes/robot_*.stl  its collision shapes: convex hulls of the CAD parts that can touch things
#   sim3d/model/robot-render.js     the CAD mesh for the viewer, cut down to about 200k triangles
#
#   python3 sim3d/tools/build-robot.py                      from sim3d/cad/robot-v4-mesh.json and .bin
#   python3 sim3d/tools/build-robot.py --step ROBOT.step    from a STEP export of the robot (Fusion: File > Export)
#   python3 sim3d/tools/build-robot.py MESH.json MESH.bin   from another mesh in that format
#
# The mesh is the robot's CAD, every part in the robot's frame: the V4's was read straight out of Fusion
# (sim3d/cad/robot-v4-mesh-report.md says how, and how it is encoded); sim3d/tools/step-to-mesh.py makes the same from
# a STEP file. sim3d/cad/ is not in git (21 MB): on another computer, export the robot as STEP and use --step.
# Needs numpy, scipy, trimesh, fast-simplification and coacd (sh sim3d/setup.sh cad).
#
# A CAD file has no joints (the V4's has none; STEP can't carry them), so what moves and about which axis is this
# file's map of the V4: "Where the mechanisms are" (the axes) and assign() (which assembly each part is in). A new
# CAD with the same mechanisms in the same places needs nothing; check_fit() stops the build, saying what to change,
# when the CAD no longer fits the map.
#
# The robot's frame (the code's frame): x to the robot's right, y forward (toward the claw), z up, inches; (0, 0, 0)
# is the middle of the four drive wheels, on the floor. Kilograms, seconds.
# Where a number comes from: "CAD" is measured from the V4 CAD (research/cad/report.md, inventory.json); a document
# is named; ESTIMATE marks every number that is neither, with where it came from.

import argparse, base64, gzip, json, math, os, re, struct, sys
import numpy as np
from scipy.spatial import ConvexHull
import trimesh
from trimesh.triangles import mass_properties
import coacd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # (python -I leaves it out)
from meshcut import DRAW_TOL, mesh_cut, mesh_floor

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.normpath(os.path.join(HERE, "..", "model"))
CAD_DIR = os.path.normpath(os.path.join(HERE, "..", "cad"))     # the robot's CAD mesh (not in git)

# ---- Where the mechanisms are (CAD: cylinder axes and boxes, research/cad/report.md) ----
WINCH_AXIS = (0.0, -1.50, 4.488)        # winch shaft, along x
AXLE_AXIS = (0.0, -2.034, 6.414)        # ratchet axle, along x
MOTOR_SHAFT_AXIS = (0.0, -3.13, 5.39)   # ratchet motor shaft, along x (1 : 1 to the axle through two LS 36T)
TOGGLE_AXIS = (0.0, -6.296, 13.016)     # toggle shaft, along x
PIVOT = {"l": (-0.760, 3.544), "r": (0.750, 3.545)}    # claw arm pivot shafts, vertical
ROLLER = {"l": (-1.168, 7.421), "r": (1.168, 7.421)}   # claw roller shafts, vertical
CLAW_JOINT_Z = 4.0                      # height the claw's vertical joints are written at (any height is the same axis)
# The four drive wheels' centres (CAD: hub axes), for the drawing's spin groups
WHEEL_CENTRE = {"wheel_lf": (-4.981, 4.25, 1.375), "wheel_lb": (-4.981, -4.25, 1.375),
                "wheel_rf": (4.981, 4.25, 1.375), "wheel_rb": (4.981, -4.25, 1.375)}
# The lift's stages are told apart by where a part sits along y: each stage's channels are 0.874 in further forward
# than the one below (CAD: webs centred at y -0.500, 0.374, 1.248, 2.122); these are the midpoints between them.
STAGE_Y = (-0.063, 0.811, 1.685)
ON_AXIS = 0.06                          # in: a part whose box centre is this close to a shaft's axis is on that shaft

# ---- Mechanism numbers that aren't in the CAD ----
DRUM_R = 0.52           # in of string per radian of winch (a 1.04 in drum): with a piece the claw climbs 25.7 in/s, 36 in in about 1.45 s; the engine rewrites it
LIFT_TRAVEL = 12.0      # ESTIMATE: in each stage slides. Nothing in the CAD stops a stage; the carriage (5 in) on
                        # stage 2 (15 in) can rise 10 in before its top passes stage 2's top, and the equalities tie all
                        # three stages together. 12 (stage overlaps 3 and 3.25 in, claw travel 36 in) because the real
                        # robot stacks six high on an alliance goal (901E, 2026-12-23), which takes 35.1 in.
# How far the claw's arms swing, as the distance between the two rollers' axles. Measured in Ken's video of the real claw
# (~/Downloads/IMG_0953.mov, 2026-12-21), scaled by its 2 in wheels: a camera fitted to six frames, to 1 to 2 px. Shut with
# nothing in it (the wheels spinning) 2.9 to 3.3 in; open 6.0 to 6.4 in. A distance, not an angle, because the CAD's arms
# are longer (3.90 in from pivot to roller) than the real ones look (2.65 +- 0.15 in in the video): the gap a piece has to
# fit through is right either way, and stays right when the CAD's arms are corrected.
WHEELS_OPEN = 6.2
# Shut, the arms go to the CAD's pose, wheels 2.34 in apart: closer than the real ones, on purpose. The real wheels are 4.2
# to 4.6 in apart on a pin, so its arms can still close 1.2 to 1.6 in on it. With the CAD's longer arms a pin sits with the
# wheels only about 3.6 in apart, and a stop at the real 3.0 in leaves 0.6 in: an arm reaches it when the pin moves to one
# side, and the pin drops (sim3d/README.md, "The claw"). Use the real distance once the CAD's claw is measured and corrected.
ARM_SHUT_DEG = 0
NM = 1550.0031          # kg in^2 / s^2 per N m (the simulator works in inches)
ROTOR_11W = 2e-6 * NM   # ESTIMATE: kg in^2, an 11 W motor's rotor (no VEX figure; typical of a ~40 mm, ~20 g brushless rotor)
ROTOR_55W = 1e-6 * NM   # ESTIMATE: a 5.5 W motor's rotor, half the 11 W's
CARTRIDGE_GREEN = 18    # the lift motors' cartridge, 200 rpm green (src/sub/lift.cpp): rotor turns per output turn
CARTRIDGE_55W = 18      # ESTIMATE: the 5.5 W motor's fixed 200 rpm taken as the same 18 : 1 inside
ROLLER_DRAG = 0.01 * NM     # ESTIMATE: kg in^2/s^2, each claw roller's friction (flex-wheel shaft in bearing flats and
                            # its chain). It helps swing an arm shut while the motor pulls in: the arm gets twice it
ARM_DRAG = 0.005 * NM       # ESTIMATE: each claw arm's friction about its pivot (must stay under 2 x ROLLER_DRAG)
FLAP_DRAG = 0.01 * NM       # ESTIMATE: the toggle shaft's friction (bearing flats and the 150-link chain); holds the
                            # flaps where they are against their own weight (about 0.005 N m) with no motor
LIFT_DRAG = 20.0            # ESTIMATE: kg in/s^2 (about 0.5 N) of friction on each stage's slide (string and channels)
LIFT_DAMPING = 0.5          # ESTIMATE: kg/s on each stage's slide (small)
SPIN_DAMPING = 0.05         # ESTIMATE: kg in^2/s on the winch and claw shafts (small, numerical)
ARM_DAMPING = 0.1           # ESTIMATE: kg in^2/s on each claw arm's swing (small)
ROLLER_DAMPING = 0.002      # ESTIMATE: kg in^2/s on each claw roller (small)
FLAP_DAMPING = 0.05         # ESTIMATE: kg in^2/s on the toggle shaft (small)
# The flaps are rubber (notebook p.244: rubber, "another layer of rubber", zip-ties) and must bend: their tips reach
# 2.34 in from the toggle shaft, but a toggle's corner is 1.42 in from it when the robot's back is on the wall, so
# a stiff flap can't get past. Each flap's free end (past the flapper's angle and flat bars, about 1.0 in) is a
# bending beam: FLAP_HINGES sprung hinges, each at the middle of its share of the free length, so a small push on the
# tip bends it as far as beam theory says (within 2% with 4 hinges). One hinge at the root isn't enough: the free end
# is then a stiff 1 in plate, which wedged between its hinge and the toggle's bar like a strut and stalled the ratchet
# motor. Rubber pushed end-on buckles and slips past.
FLAP_HINGES = 4
FLAP_STIFF = 0.05 * NM      # ESTIMATE: kg in^2/s^2 per radian, each flap's bending stiffness, 3EI/L: a weight W on its
                            # tip lowers it by d = W L^2 / this. Two layers of 2 mm rubber, E about 5 MPa: 0.01 loose,
                            # 0.05 bonded or zip-tied into one. SIM3D_FLAP_STIFF (N m/rad)
FLAP_BEND_LAG = 0.0013      # ESTIMATE: s, each hinge's damping over its stiffness (rubber's own damping)
FLAP_BEND_DEG = 75          # ESTIMATE: how far each hinge can fold (the rubber then lies on itself)
FLAP_BEND_ARMATURE = 0.0005 # kg in^2 on each hinge: numerical only. A 0.3 g piece of flap on a stiff spring rings faster
                            # than the 1 ms step can follow; this slows it to under that, and changes nothing that
                            # happens slower than about 1 ms
CLAW_DRAG = 0.06 * NM       # kg in^2/s^2, the friction between each pivot shaft and its arm's bearings (a shaft in a bearing
                            # flat, plus the chain): what swings the arms with the shaft. From Ken's video
                            # (~/Downloads/IMG_0953.mov), two ways: the real arms swing shut in about 0.1 s (with this,
                            # and twice ROLLER_DRAG, 0.13 s here), and with nothing in the claw
                            # the wheels turn at the motor's full speed (400 rpm), so both arms together drag less than
                            # the 0.23 N m the motor still has there. SIM3D_CLAW_DRAG (N m)
PAWL_DAMPING = 0.005        # ESTIMATE: kg in^2/s between the ratchet axle and the carrier (the pawls' drag clicking)
GEARBOX_11W = 0.02 * NM     # ESTIMATE: kg in^2/s^2, the friction of an unpowered 11 W motor's gears turned from its
                            # output (two on the winch: the lift's weight, about 0.17 N m there, still lowers it)
GEARBOX_55W = 0.01 * NM     # ESTIMATE: the same for a 5.5 W motor (the ratchet motor on the axle, the claw motor)
# Gears and chains keep their ratio. MuJoCo's couplings are soft, and softest on light parts: with its default solimp the
# right pivot shaft (almost no inertia) ran up to 16 deg behind the left one it is geared to.
GEAR_SOLIMP = "0.999 0.9999 0.001"
STOP = "0.004 1"            # ESTIMATE: solref of the lift's, ratchet's and arms' stops, the string and the couplings: stiffer
                            # than MuJoCo's default 0.02 so the lift sits within 0.01 in of its bottom stop (4 steps)

# How far an arm has turned out of the CAD's pose (radians, + = open) when the rollers' axles are `apart` inches apart
def arm_opening(apart):
    dx, dy = ROLLER["r"][0] - PIVOT["r"][0], ROLLER["r"][1] - PIVOT["r"][1]
    out = (apart - (PIVOT["r"][0] - PIVOT["l"][0])) / 2
    return math.asin(out / math.hypot(dx, dy)) - math.atan2(dx, dy)


# ---- Masses ----
# Densities (g/cm^3) of the CAD's materials: handbook values. With them the mesh volumes give Fusion's own group masses
# to within 1 to 5% (checked 2026-12-21: V4 Lift 0.724 kg against Fusion's 0.727, V4 Drive 2.922 / 2.911, V4 Toggle
# 0.631 / 0.634; the coarse mesh cuts a little off curved parts). "VEX V5 Brain" and "Generic" are Fusion's own: the
# brain's 0.270 kg and the battery's 0.053 kg over their mesh volumes.
DENSITY = {
    "Steel": 7.85, "VEX Steel": 7.85, "Steel ASTM A1008": 7.87, "Steel ASTM A1008 - Zinc Plated": 7.87,
    "Steel AISI 1018 106 HR": 7.87, "Stainless Steel": 8.0, "Stainless Steel 18/8": 8.0,
    "Stainless Steel, Anodized - Black": 8.0, "Aluminum 5052 H32": 2.68, "Nylon 6": 1.14,
    "Acetal Resin, Dark Sea Green": 1.42, "ABS Plastic": 1.06, "Plastic, Opaque Black": 1.2,
    "Polycarbonate, Clear": 1.20, "VEX V5 Brain": 1.456, "Generic": 1.0,
}
POLYCARBONATE = 1.20    # g/cm^3, handbook: plates the CAD names polycarbonate but gives "Steel"
RUBBER = 1.2            # ESTIMATE: g/cm^3, the toggle flaps (the CAD says Steel; notebook p.244 says rubber)
PLASTIC_GEAR = 1.42     # ESTIMATE: g/cm^3, the plastic of the overmoulded HS gears ("OVERMOLD" in the CAD's part
                        # names; the CAD gives them Steel): the acetal the CAD uses for the LS gears
OMNI_WHEEL = 1.2        # ESTIMATE: g/cm^3, the 2.75 in omni wheels' plastic hubs and rubber rollers (CAD: Steel;
                        # no VEX weight found)
PLASTIC = 1.2           # ESTIMATE: g/cm^3, parts the CAD names "Plastic" but gives Steel (VersaHex adapters)
ACETAL_6P = 1.42        # g/cm^3: VEX's 6P sprockets (16T to 40T) and chain are acetal, only the 8T is steel
                        # (vexrobotics.com/6p-sprockets.html, checked 2026-12-22; the CAD gives them all Steel). The
                        # density is the CAD's own for its acetal parts
FLEX_WHEEL_KG = 0.018   # one 2 in x 0.5 in 30A flex wheel: 0.04 lb (VEX 217-6353, idesignsol.com listing). The
                        # half-cut one is scaled by its mesh volume (ESTIMATE)
# Whole parts whose real weight is known (or guessed) better than the CAD's: (part of the occurrence path, kg, source)
WEIGHT = [
    (r"V5 Motor Simple \(11W\)", 0.155, "V5 11 W motor 0.342 lb, VEX knowledge base (CAD: 0.032 kg, 'Generic')"),
    (r"V5 Motor Simple \(5\.5W\)", 0.114, "V5 5.5 W motor 0.25 lb, VEX knowledge base (CAD: Steel)"),
    (r"^V5 Battery Simple", 0.350, "V5 battery 0.77 lb, VEX knowledge base (CAD: 0.053 kg, 'Generic')"),
    (r"^V5 Brain Simple", 0.285, "V5 brain 0.63 lb, VEX product page 276-4810 (CAD: 0.270 kg)"),
    (r"^Reservoir", 0.150, "ESTIMATE: a VEX air tank, 0.15 kg (no VEX weight found; CAD: a 1.6 kg stainless solid); "
                           "its air at 100 psi is about 2 g more (ESTIMATE), left out"),
]
# The ratchet motor is not on the robot in the CAD (a 5.5 W model is parked 0.50 in off its shaft). One is added as
# a mass only: the parked model's box (CAD: x -3.09..-0.55, y -4.08..-2.05, z 4.28..6.71) moved so its output axis
# (CAD: y -2.866, z 5.814) lands on the ratchet motor shaft (y -3.13, z 5.39). ESTIMATE: where it really sits.
RATCHET_MOTOR_KG = 0.114    # a 5.5 W motor (VEX knowledge base); config.hpp calls it a 5.5W, the slides an 11 W
RATCHET_MOTOR_BOX = ((-3.09, -4.344, 3.856), (-0.55, -2.314, 6.286))

IN3_CM3 = 16.387064         # cm^3 per in^3

# ---- The drawing ----
TRI_BUDGET = 200000         # triangles in robot-render.js to aim for; DRAW_TOL comes first (V4: about 760k)
VEX_RED = (200, 30, 40)     # ESTIMATE colour for "VEX Red Acetal", whose CAD colour is 0,0,0 (its name says red)

# Every MuJoCo body and the drawing's groups
BODIES = ["robot", "stage1", "stage2", "carriage", "arm_l", "arm_r", "roller_l", "roller_r", "flaps"]
SPINS = {   # spin group: (channel, origin, axis)
    "winch": ("winch", WINCH_AXIS, (1, 0, 0)),
    "carrier": ("carrier", AXLE_AXIS, (1, 0, 0)),
    "axle": ("axle", AXLE_AXIS, (1, 0, 0)),
    **{w: ("wheel_" + w[6], c, (-1, 0, 0)) for w, c in WHEEL_CENTRE.items()},
}


# ---------------------------------------------------------------------------------------------------------------
# Reading the CAD mesh

# One visible body instance of the CAD
class Part:
    def __init__(self, path, e, J):
        self.path = path                                    # occurrence path, "+" between levels
        self.body = e["body"]                               # body name in its component
        self.mesh = e["mesh"]                               # id of its distinct mesh
        self.comp = J["meshes"][e["mesh"]]["component_body"]
        self.material = J["meshes"][e["mesh"]]["material"]
        self.X = np.array(e["local_in_to_code_in"])         # component frame -> robot frame, inches
        lo, hi = np.array(e["extent_code_in"])
        self.lo, self.hi, self.centre = lo, hi, (lo + hi) / 2
        self.appearance = e["appearance"]
        self.colour = colour_of(e)
        self.name = path + "/" + self.body
        self.follow = None                                  # drawing group
        self.phys = None                                    # MuJoCo body that carries its mass
        self.spin_to = None                                 # (where its spin inertia goes, axis point, axis)
        self.kg = 0.0


# A body's colour: the CAD's appearance colour, except where its name is the colour
def colour_of(e):
    name = e["appearance"]
    if re.fullmatch(r"\d+,\d+,\d+", name):
        return tuple(int(v) for v in name.split(","))       # e.g. "255,255,0", whose albedo reads 37,40,42
    if name == "VEX Red Acetal":
        return VEX_RED
    return tuple(e["color_rgba"][:3])


# The CAD mesh: the index, the binary, and the visible body instances
class Cad:
    def __init__(self, json_path, bin_path):
        self.J = json.load(open(json_path))
        self.B = open(bin_path, "rb").read()
        self.parts = [Part(p, e, self.J) for p, lst in self.J["occurrences"].items() for e in lst if e["visible"]]
        self.local = {}

    # A distinct mesh in its component frame: (vertices, triangles)
    def local_mesh(self, mid):
        if mid not in self.local:
            m = self.J["meshes"][mid]
            P = np.frombuffer(self.B, "<f4", m["verts"] * 3, m["pos_offset"]).reshape(-1, 3).astype(np.float64)
            F = np.frombuffer(self.B, "<u4", m["tris"] * 3, m["idx_offset"]).reshape(-1, 3).astype(np.int64)
            self.local[mid] = (P, F)
        return self.local[mid]

    # A part's mesh in the robot frame
    def robot_mesh(self, part):
        P, F = self.local_mesh(part.mesh)
        return P @ part.X[:3, :3].T + part.X[:3, 3], F


# ---------------------------------------------------------------------------------------------------------------
# Which MuJoCo body or spin group each part goes with

def on_x_axis(p, axis):
    return abs(p.centre[1] - axis[1]) < ON_AXIS and abs(p.centre[2] - axis[2]) < ON_AXIS


def on_z_axis(p, xy):
    return abs(p.centre[0] - xy[0]) < ON_AXIS and abs(p.centre[1] - xy[1]) < ON_AXIS


# Sets p.follow (its drawing group), p.phys (the body its mass is in) and p.spin_to (where its turning inertia goes).
# Returns False for parts that aren't the robot's.
def assign(p):
    path, last = p.path, p.path.split("+")[-1]
    p.follow = p.phys = "robot"
    if path.startswith(("Cup:", "Blue-Yellow Pin:", "Blue 2:")):
        return False                                        # field pieces and a goal saved in the robot's file
    if "2.75 Wheel Screw Joint" in path:                    # a drive wheel and what turns with it
        p.follow = min(WHEEL_CENTRE, key=lambda w: np.linalg.norm(p.centre - WHEEL_CENTRE[w]))
    elif path.startswith("V4 Winch:1"):
        if on_x_axis(p, WINCH_AXIS) and "Bearing Flat" not in last and "Motor" not in path:
            p.follow = p.phys = "winch"                     # shaft, four 24T, 48T, spacers, collar
    elif path.startswith("V4 Ratchet:1"):
        if on_x_axis(p, AXLE_AXIS) and "Bronze" in path:
            p.follow, p.spin_to = "carrier", ("winch_armature", AXLE_AXIS, (1, 0, 0))   # 48T and 36T on bronze inserts
        elif on_x_axis(p, AXLE_AXIS) and not re.search("Bearing Flat|gusset", last):
            p.follow, p.spin_to = "axle", ("ratchet_axle", AXLE_AXIS, (1, 0, 0))        # axle, 12T, 8Ts, its 36T
        elif on_x_axis(p, MOTOR_SHAFT_AXIS):
            p.spin_to = ("ratchet_axle", MOTOR_SHAFT_AXIS, (1, 0, 0))                    # drawn still; turns 1:1
        elif -0.30 < p.centre[0] < 1.75 and math.hypot(p.centre[1] - AXLE_AXIS[1], p.centre[2] - AXLE_AXIS[2]) < 1.0:
            p.follow, p.spin_to = "carrier", ("winch_armature", AXLE_AXIS, (1, 0, 0))   # standoffs, pawls, screws
    elif path.startswith("V4 Toggle:1"):
        if "Chain Link" in last:
            pass                                            # the chains stay drawn where they are
        elif on_x_axis(p, TOGGLE_AXIS) and "Bearing Flat" not in last:
            p.follow = p.phys = "flaps"                     # shaft, 16Ts, spacers, collar, hubs
        elif abs(p.centre[0]) > 4.30 and p.centre[2] < 13.7:
            p.follow = p.phys = "flaps"                     # each flapper: angle, flat bars, flaps, hardware
    elif path.startswith("V4 Lift:1"):
        y = p.centre[1]
        p.follow = p.phys = "robot" if y < STAGE_Y[0] else "stage1" if y < STAGE_Y[1] else \
            "stage2" if y < STAGE_Y[2] else "carriage"
    elif path.startswith("V4 Distance Sensors:1") and p.centre[1] > 3:
        p.follow = p.phys = "carriage"                      # the front one: its screws go through the claw mount's channel
    elif path.startswith("0.375 OD Spacer"):
        p.follow = p.phys = "carriage"                      # the 18 loose spacers join the carriage to the claw mount
    elif path.startswith("V4 Roller Claw (draft from photos):1"):
        side = "l" if "+Claw right arm:1" in path else "r" if "+Claw left arm:1" in path else None  # names mirrored
        p.follow = p.phys = "carriage"                      # claw mount, backstop, claw motor
        if side:
            if on_z_axis(p, ROLLER[side]) and "Bearing Flat" not in last:
                p.follow = p.phys = "roller_" + side
            elif on_z_axis(p, PIVOT[side]) and "Bearing Flat" not in last:
                # pivot shaft, 36T, 24T: they turn with the motor, not the arm. Drawn on the carriage; the left one's
                # mass is the claw_shaft body; the right one turns 1:1 the other way (36T:36T), so its turning
                # inertia goes to claw_shaft too and its mass stays on the carriage
                p.follow = "carriage"
                if side == "l":
                    p.phys = "claw_shaft"
                else:
                    p.phys, p.spin_to = "carriage", ("claw_shaft", (PIVOT["r"][0], PIVOT["r"][1], 0), (0, 0, 1))
            else:
                p.follow = p.phys = "arm_" + side
    return True


# ---------------------------------------------------------------------------------------------------------------
# Masses

# Each part's mass (kg), from its mesh volume, its material and the corrections above
def weigh(cad, parts, vol):
    full_flex = [p for p in parts if re.search(r"^2 Flex Wheel - 30A", p.comp)]
    flex_vol = vol[full_flex[0].mesh]
    notes = {}
    for p in parts:
        text = p.path.split("+")[-1] + "/" + p.comp         # the part's own name (not the assembly it is in)
        rho = DENSITY[p.material]
        if "Flex Wheel - 30A" in p.comp:
            p.kg = FLEX_WHEEL_KG * vol[p.mesh] / flex_vol
            continue
        if re.search("polycarbonate", text, re.I) and "Polycarbonate" not in p.material:
            rho = POLYCARBONATE
        elif "Large Flap" in text:
            rho = RUBBER
        elif "OVERMOLD" in p.comp:
            rho = PLASTIC_GEAR
        elif "2.75 AS Omni" in p.path:
            rho = OMNI_WHEEL
        elif "Plastic VersaHex" in text and p.material not in ("Nylon 6", "ABS Plastic"):
            rho = PLASTIC
        elif re.search(r"(16|24|32|40)T Sprocket - 6P|Chain Link \(6P\)", p.path) and "Acetal" not in p.material:
            rho = ACETAL_6P
        p.kg = vol[p.mesh] * IN3_CM3 * rho / 1000
    # whole parts with a known weight: scale their bodies to it
    for pattern, kg, note in WEIGHT:
        groups = {}
        for p in parts:
            levels = p.path.split("+")
            hit = [i for i, s in enumerate(levels) if re.search(pattern, s)]
            if hit:
                groups.setdefault("+".join(levels[:hit[0] + 1]), []).append(p)
        for key, ps in groups.items():
            total = sum(p.kg for p in ps)
            for p in ps:
                p.kg *= kg / total
            notes[key] = (total, kg, note)
    return notes


# A mass with its centre and inertia tensor about that centre (kg, in, kg in^2), in the robot frame
class Mass:
    def __init__(self, m=0.0, c=(0, 0, 0), I=None):
        self.m, self.c = m, np.array(c, float)
        self.I = np.zeros((3, 3)) if I is None else np.array(I, float)

    # The sum of two masses
    def __add__(self, o):
        m = self.m + o.m
        if m == 0:
            return Mass()
        c = (self.m * self.c + o.m * o.c) / m
        return Mass(m, c, shifted(self.I, self.m, self.c - c) + shifted(o.I, o.m, o.c - c))

    # Turning inertia about the line through point a along unit vector u
    def about(self, a, u):
        u = np.array(u, float) / np.linalg.norm(u)
        r = self.c - np.array(a, float)
        r_perp = r - (r @ u) * u
        return u @ self.I @ u + self.m * (r_perp @ r_perp)


# Parallel axis: inertia tensor I of mass m moved by offset d
def shifted(I, m, d):
    return I + m * ((d @ d) * np.eye(3) - np.outer(d, d))


# Each distinct mesh's volume, centroid and inertia per unit density, in its component frame
def unit_mass_props(cad, mids):
    out = {}
    for mid in mids:
        P, F = cad.local_mesh(mid)
        mp = mass_properties(P[F], density=1.0)
        out[mid] = (mp.volume, np.array(mp.center_mass), np.array(mp.inertia))
    return out


# A part's Mass in the robot frame
def part_mass(p, props):
    v, c, I = props[p.mesh]
    R, t = p.X[:3, :3], p.X[:3, 3]
    k = p.kg / v                                    # kg per in^3 (the mesh's own unit inertia is per unit density)
    return Mass(p.kg, R @ c + t, k * (R @ I @ R.T))


# A flex wheel, from a to b (in) along its shaft, as slices of its rubber. A pin is widest at a ring round its middle, 0.65 in
# tall with sloping sides, wider than a wheel is thick. One hard cylinder touches it at an edge and pushes the pin off; rubber
# folds over the ring and stays. So each slice slides sideways on the shaft against springs (the engine sets how stiff:
# WHEEL_STIFF) and squashes on its own. They are bodies, not just soft shapes: those sank into the ring, and an open claw kept
# the pin stuck between two slices.
WHEEL_SLICE = 0.125         # in
WHEEL_KG = 0.024            # ESTIMATE: the rubber that moves, per inch along the shaft, of a wheel 1 in in radius
WHEEL_GRIP = 2.0            # ESTIMATE: friction of the soft rubber on plastic. The preload stays put from 1.5 to 2.5 (WHEEL_STIFF
                            # 4 to 7); at 1.0 it slides 0.8 in in half the starts, and Ken's real claw holds it
WHEEL_HUB = 0.42            # the wheel's solid hub, and its rim's inside, in radii (CAD: six thin spokes between them): the rim
WHEEL_RIM = 0.83            # can only squash that far


def wheel_slices(a, b, thick=WHEEL_SLICE):
    n = max(1, round((b - a) / thick))
    return [(a + (b - a) * i / n, a + (b - a) * (i + 1) / n) for i in range(n)]


# A slice's Mass: the wheel's axis runs through c along the unit vector u; it is thick in along u and r in radius
def slice_mass(c, u, thick, r):
    kg, u = WHEEL_KG * thick * r * r, np.array(u, float)
    along = np.outer(u, u)
    return Mass(kg, c, kg * (r * r / 2 * along + (r * r / 4 + thick * thick / 12) * (np.eye(3) - along)))


# The V4 rollers' wheels, robot-frame heights (CAD): two 2 in Flex Wheels 30A and a half-cut one
ROLLER_WHEELS = (("low", (1.189, 1.689)), ("mid", (3.508, 4.008)), ("top", (6.738, 6.988)))
ROLLER_SLICES = sum(len(wheel_slices(*z)) for _, z in ROLLER_WHEELS)


# A slice's body: its two sideways slides, weight and shape (geom: the <geom> line)
def slice_body(name, mass, u, r, geom):
    x = np.cross(u, (0.0, 1.0, 0.0) if abs(u[1]) < 0.9 else (1.0, 0.0, 0.0))
    x /= np.linalg.norm(x)
    y, v = np.cross(u, x), lambda a: " ".join("%.6g" % (k + 0.0) for k in a)
    I, give = mass.I, (WHEEL_RIM - WHEEL_HUB) * r
    stop = f'limited="true" range="{v((-give, give))}" solreflimit="{STOP}"'
    return (f'<body name="{name}"><joint name="{name}_x" type="slide" axis="{v(x)}" {stop}/><joint name="{name}_y" type="slide" axis="{v(y)}" {stop}/>'
            f'<inertial pos="{v(mass.c)}" mass="{mass.m:.5g}" fullinertia="{v((I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]))}"/>'
            f'{geom}</body>')


# A solid box's Mass
def box_mass(kg, lo, hi):
    lo, hi = np.array(lo, float), np.array(hi, float)
    s = hi - lo
    I = kg / 12 * np.diag([s[1] ** 2 + s[2] ** 2, s[0] ** 2 + s[2] ** 2, s[0] ** 2 + s[1] ** 2])
    return Mass(kg, (lo + hi) / 2, I)


# ---------------------------------------------------------------------------------------------------------------
# Collision shapes. Each rule: (name, which parts (regex on "path/body"), how). Only parts that can touch the field
# or a piece; no fasteners, nuts, washers, collars, small spacers, chains or electronics inside the frame.
#   each:  a convex hull per part      merge: one hull of all the parts in each matched occurrence
#   coacd: a convex decomposition (the goal aligner's U, whose hull would fill the notch a goal seats in)
#   box:   an axis-aligned box (the flaps lie flat along the axes)
COLLIDE = [
    ("rail", r"V4 Frame:1\+26 - 2x C-Chan", "each"),
    ("rail_inner", r"^V4 Drive:1\+26 - 2x C-Chan:", "each"),
    ("rear_brace", r"V4 rear brace", "each"),
    ("end_brace", r"end brace:", "each"),
    ("skid", r"rear corner skid", "each"),
    ("ramp", r"^V4 Ramp:1\+(Ramp plate|1 - 1x1 Angle)", "each"),
    ("aligner", r"^V4 Aligner:1\+Goal aligner", "coacd"),
    ("bracing", r"^V4 Bracing:1\+(\d+ - (2x C-Chan|1x1 Angle)|1\.000 Standoff)", "each"),
    ("brain_plate", r"Brain mount plate", "each"),
    ("brain", r"^(V5 Brain Simple:1)", "merge"),
    ("radio", r"^(V5 Radio Simple:1)", "merge"),
    ("reservoir", r"^Reservoir:1", "each"),
    ("distance", r"^(V4 Distance Sensors:1\+V5 Distance Sensor:\d+)", "merge"),
    ("lift", r"^V4 Lift:1\+(\d+ - 2x C-Chan|\d\.000 Standoff)", "each"),
    ("winch_motor", r"^(V4 Winch:1\+V5 Motor Simple \(11W\):\d+)", "merge"),
    ("winch_side", r"winch side", "each"),
    ("ratchet_guard", r"Ratchet gear guard|Ratchet axle gusset", "each"),
    ("toggle_support", r"^V4 Toggle:1\+(8|17) - 1x1 Angle", "each"),
    ("defense", r"^V4 Toggle Defense:1\+.*(C-Chan|1x1 Angle|Defense cylinder)", "each"),
    ("claw_mount", r"Claw mount \(bars.*\+(12 - 2x C-Chan|12 - 1x1 Angle)", "each"),
    ("backstop", r"Backstop plate", "each"),
    ("claw_motor", r"^(V4 Roller Claw \(draft from photos\):1\+V5 Motor Simple \(5\.5W\):\d+)", "merge"),
    ("arm", r"Claw (left|right) arm:1\+(7 - 1x1 Angle|30 Degree Flat Gusset|Bearing Flat:|1\.500 Standoff)", "each"),
    ("flapper", r"^V4 Toggle:1\+(5 - 1x1 Angle|\d - Aluminum Flat Bar)", "each"),
    ("hub", r"^(V4 Toggle:1\+36T HS Gear, Pinion Insert[^+]*)", "merge"),
    ("flap", r"^V4 Toggle:1\+Large Flap", "box"),
]


# Rules whose parts are of several kinds: their shapes are named by kind too
KINDS = [("C-Chan", "channel"), ("1x1 Angle", "angle"), ("Standoff", "standoff"), ("Gusset", "gusset"),
         ("Bearing Flat", "bearing"), ("Flat Bar", "bar"), ("cylinder barrel", "cylinder"), ("cylinder rod", "rod"),
         ("Ramp plate", "plate")]


# A collision shape's geom name: [body_]what[_kind][_side]; the robot-left/right side from its centre
def shape_name(s):
    rule, owner, ps = s[0], s[1], s[4]
    kind = next((k for pat, k in KINDS if pat in ps[0].path.split("+")[-1]), "")
    lo, hi = s[3] if s[2] == "box" else (s[3][0].min(0), s[3][0].max(0))
    cx = (lo[0] + hi[0]) / 2
    side = "_l" if cx < -0.3 else "_r" if cx > 0.3 else ""
    if rule == "lift":
        label = ("tower_" if owner == "robot" else "") + kind
    elif rule in ("ramp", "bracing", "defense", "claw_mount", "arm", "flapper"):
        label = rule + "_" + kind
    else:
        label = rule
    if rule == "arm":
        return owner + "_" + kind                           # the body's name says which side
    if rule in ("backstop", "flap") or owner == "robot":
        return label + side
    return owner + "_" + label + side


# A toggle flap's free end: the part past the flapper's metal (its angle and flat bars, the "flapper" rule). Returns
# (long axis index, outward sign, inner end, root, outer end) along that axis
def flap_split(p, parts):
    lo, hi = p.lo, p.hi
    a = 0 if hi[0] - lo[0] > hi[1] - lo[1] else 1           # x for the side flaps, y for the fore and aft ones
    centre = (lo + hi) / 2
    d = 1 if centre[a] - (0 if a == 0 else TOGGLE_AXIS[1]) > 0 else -1
    inner, outer = (lo[a], hi[a]) if d > 0 else (hi[a], lo[a])
    flapper = next(pat for rule, pat, how in COLLIDE if rule == "flapper")
    root = inner
    for q in parts:
        if q.phys != "flaps" or not re.search(flapper, q.name):
            continue
        others = [i for i in range(3) if i != a]
        if all(q.lo[i] < hi[i] + 0.1 and q.hi[i] > lo[i] - 0.1 for i in others) and q.lo[a] < hi[a] and q.hi[a] > lo[a]:
            end = q.hi[a] if d > 0 else q.lo[a]
            if d * (end - root) > 0:
                root = end
    root = min(max(root, lo[a]), hi[a])
    return a, d, inner, root, outer


# Its bending free end: (where each hinge is along the flap, each hinge's piece lo, hi, the bolted part with the stub up
# to the first hinge lo, hi). Hinges at the middle of each 1/FLAP_HINGES of the free length
def flap_chain(p, split):
    a, d, inner, root, outer = split
    step = (outer - root) / FLAP_HINGES
    at = [root + (i + 0.5) * step for i in range(FLAP_HINGES)]

    def box(x0, x1):
        lo, hi = p.lo.copy(), p.hi.copy()
        lo[a], hi[a] = sorted((x0, x1))
        return lo, hi
    return at, [box(x, y) for x, y in zip(at, at[1:] + [outer])], box(inner, at[0])


# A flap's bodies: flap_l1 at its first hinge, then flap_l1_2, flap_l1_3... each on the one before
def flap_names(name):
    return [name] + [f"{name}_{i}" for i in range(2, FLAP_HINGES + 1)]


# Convex hull (vertices, triangles facing out) of a point set
def hull_of(V):
    h = ConvexHull(V)
    P = V[h.vertices]
    remap = {v: i for i, v in enumerate(h.vertices)}
    F = np.array([[remap[v] for v in s] for s in h.simplices])
    c = P.mean(0)                                           # make every triangle face out
    n = np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]])
    flip = ((P[F[:, 0]] - c) * n).sum(1) < 0
    F[flip] = F[flip][:, ::-1]
    return P, F


# The collision shapes: [(geom name, MuJoCo body, kind, data)]; kind "mesh" (vertices, triangles) or "box" (lo, hi)
def collision_shapes(cad, parts):
    shapes, used = [], set()
    for rule, pattern, how in COLLIDE:
        hits = [p for p in parts if p.phys is not None and re.search(pattern, p.name)]
        groups = {}
        for p in hits:
            key = re.search(pattern, p.name).group(1) if how == "merge" else p.name
            groups.setdefault(key, []).append(p)
        for key, ps in groups.items():
            owner = {p.follow if p.follow in BODIES else "robot" for p in ps}
            assert len(owner) == 1, (rule, key, owner)
            owner = owner.pop()
            used.update(p.name for p in ps)
            if how == "box":
                shapes.append([rule, owner, "box", (ps[0].lo, ps[0].hi), ps])
                continue
            V = np.vstack([cad.robot_mesh(p)[0] for p in ps])
            if how == "coacd":
                P, F = cad.robot_mesh(ps[0])
                m = trimesh.Trimesh(P, F)
                m.merge_vertices()
                coacd.set_log_level("error")
                pieces = coacd.run_coacd(coacd.Mesh(m.vertices, m.faces), threshold=0.05, seed=0)
                for v, f in pieces:
                    shapes.append([rule, owner, "mesh", hull_of(np.array(v)), ps])
            else:
                shapes.append([rule, owner, "mesh", hull_of(V), ps])
    for s in shapes:
        s.append(shape_name(s))
    count = {}
    for s in shapes:
        count[s[5]] = count.get(s[5], 0) + 1
    seen = {}
    for s in shapes:
        if count[s[5]] > 1:
            seen[s[5]] = seen.get(s[5], 0) + 1
            s[5] = f"{s[5]}{seen[s[5]]}"
    return shapes


# Binary STL of a triangle mesh
def write_stl(path, V, F):
    T = V[F].astype(np.float32)
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(F), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, T
    with open(path, "wb") as f:
        f.write(b"sim3d robot collision hull, written by sim3d/tools/build-robot.py".ljust(80, b" "))
        f.write(struct.pack("<I", len(F)))
        f.write(rec.tobytes())


# ---------------------------------------------------------------------------------------------------------------
# The drawing (robot-render.js)

# Each distinct mesh cut down so the whole drawing has about `budget` triangles: more for big meshes and big
# parts, fewer for small hardware; but never further from the CAD than DRAW_TOL (a mesh that can't be cut that far
# keeps more triangles, and the rest share what is left). The meshes are cut and checked in parallel.
def simplified_meshes(cad, parts, budget):
    from concurrent.futures import ProcessPoolExecutor
    uses, size = {}, {}
    for p in parts:
        uses[p.mesh] = uses.get(p.mesh, 0) + 1
        size[p.mesh] = np.linalg.norm(p.hi - p.lo)
    tris = {mid: cad.J["meshes"][mid]["tris"] for mid in uses}
    local = {mid: cad.local_mesh(mid) for mid in uses}
    cache, floor = {}, {}
    workers = max(1, min(6, (os.cpu_count() or 2) - 2))
    with ProcessPoolExecutor(max_workers=workers) as ex:
        big_first = sorted(uses, key=lambda mid: -tris[mid])
        for mid, t, res in ex.map(mesh_floor, [(mid, *local[mid], tris[mid]) for mid in big_first]):
            floor[mid] = t
            cache[(mid, t)] = res

        def targets(C):
            return {mid: int(min(tris[mid], max(floor[mid], C * math.sqrt(tris[mid]) * math.sqrt(max(size[mid], 0.2)))))
                    for mid in uses}

        lo, hi = 0.0, 200.0
        for _ in range(40):                                 # bisect for the scale that meets the budget
            C = (lo + hi) / 2
            total = sum(uses[mid] * t for mid, t in targets(C).items())
            lo, hi = (C, hi) if total < budget else (lo, C)
        want = targets(lo)
        jobs = [(mid, *local[mid], tris[mid], t) for mid, t in want.items() if (mid, t) not in cache]
        for mid, t, res in ex.map(mesh_cut, jobs):
            cache[(mid, t)] = res
    small, worst = {}, []
    for mid, t in want.items():
        (V, G), err = cache[(mid, t)]
        if err > DRAW_TOL and t > floor[mid]:               # a bigger target can come out worse: use the floor's
            (V, G), err = cache[(mid, floor[mid])]
        small[mid] = (V, G)
        worst.append((err, mid))
    worst.sort(reverse=True)
    return small, worst


# Packs the drawing: groups of (follow, positions uint16 in the group's box, colours uint8, indices uint32)
def render_asset(cad, parts, budget, json_path, flaps):
    small, worst = simplified_meshes(cad, parts, budget)
    order = BODIES + sorted(b for n, _ in flaps.values() for b in flap_names(n)) + list(SPINS)
    groups = {g: ([], [], []) for g in order}
    base = {g: 0 for g in order}
    for p in parts:
        V, F = small[p.mesh]
        Vr = V @ p.X[:3, :3].T + p.X[:3, 3]
        pieces = [(p.follow, Vr, F)]
        if p.name in flaps:                                 # a flap: cut where it leaves the metal; its free end bends
            name, split = flaps[p.name]
            a, d = split[:2]
            pieces, rest = [], (Vr, F)
            for owner, at in zip([p.follow] + flap_names(name), flap_chain(p, split)[0]):
                n, o = np.zeros(3), np.zeros(3)
                n[a], o[a] = d, at
                pieces.append((owner, *cut_mesh(*rest, o, -n)))
                rest = cut_mesh(*rest, o, n)
            pieces.append((flap_names(name)[-1], *rest))
        for g, Vx, Fx in pieces:
            if len(Fx) == 0:
                continue
            Vs, Cs, Fs = groups[g]
            Vs.append(Vx)
            Cs.append(np.tile(np.array(p.colour, np.uint8), (len(Vx), 1)))
            Fs.append(Fx + base[g])
            base[g] += len(Vx)
    blob, meta, tri_total = bytearray(), [], 0
    for g in order:
        Vs, Cs, Fs = groups[g]
        if not Vs:
            continue
        V, C, F = np.vstack(Vs), np.vstack(Cs), np.vstack(Fs)
        b0, b1 = V.min(0) - 1e-4, V.max(0) + 1e-4
        q = np.round((V - b0) / (b1 - b0) * 65535).clip(0, 65535).astype("<u2")
        entry = {"name": g, "follow": follow_of(g), "b0": [round(float(v), 5) for v in b0],
                 "b1": [round(float(v), 5) for v in b1], "nv": int(len(V)), "ni": int(F.size)}
        for field, data in (("pos", q.tobytes()), ("col", C.astype(np.uint8).tobytes()),
                            ("idx", F.astype("<u4").tobytes())):
            entry[field] = len(blob)
            blob += data
            blob += b"\0" * (-len(blob) % 4)
        meta.append(entry)
        tri_total += len(F)
    packed = base64.b64encode(gzip.compress(bytes(blob), 9, mtime=0)).decode()
    out = {"version": 1, "source": "Fusion design 'Override Season V4', CAD mesh " + os.path.basename(json_path) +
           ", cut down by sim3d/tools/build-robot.py", "triangles": tri_total, "groups": meta, "data": packed}
    return out, len(blob), worst


# The triangles of a mesh on the + side of a plane, cut along it
def cut_mesh(V, F, origin, normal):
    part = trimesh.intersections.slice_mesh_plane(trimesh.Trimesh(V, F, process=False), normal, origin, cap=False)
    return np.asarray(part.vertices, float), np.asarray(part.faces, np.int64).reshape(-1, 3)


# A drawing group's "follow"
def follow_of(g):
    if g not in SPINS:
        return {"type": "body", "body": g}
    channel, origin, axis = SPINS[g]
    return {"type": "spin", "channel": channel, "origin": list(origin), "axis": list(axis), "body": "robot"}


# ---------------------------------------------------------------------------------------------------------------
# robot.xml

def f(v, d=4):
    s = f"{v:.{d}f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def vec(v, d=4):
    return " ".join(f(x, d) for x in v)


# An <inertial> for a Mass, in a body whose frame origin is at `origin` (axes as the robot's)
def inertial(ms, origin=(0, 0, 0), extra=None):
    I = ms.I.copy()
    if extra is not None:
        I = I + extra
    c = ms.c - np.array(origin)
    full = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
    return f'<inertial pos="{vec(c)}" mass="{f(ms.m, 5)}" fullinertia="{" ".join("%.5g" % v for v in full)}"/>'


def write_xml(path, shapes, mass, spin, notes, totals, flaps):
    L = []
    w = L.append
    geoms = {b: [s for s in shapes if s[1] == b] for b in BODIES}

    def geom_lines(body, ind):
        for s in geoms[body]:
            if s[0] == "flap":
                continue                                    # written with their free ends (below)
            if s[2] == "box":
                lo, hi = s[3]
                cls = "flap" if s[0] == "flap" else "frame"
                w(f'{ind}<geom name="{s[5]}" class="{cls}" type="box" pos="{vec((lo + hi) / 2)}" size="{vec((hi - lo) / 2)}"/>')
            elif s[5] == "carriage_distance":
                # The front distance sensor: 0.1 in ahead of the backstop in the CAD, behind its window. Its corner caught a
                # Cup's rim as the claw let go, and flipped the Cup and Pin forward; the real ones drop straight down
                # (901E, 2026-12-23), so it touches nothing. Drawn, and its beam still starts there.
                w(f'{ind}<geom name="{s[5]}" class="frame" type="mesh" mesh="robot_{s[5]}" contype="0" conaffinity="0"/>')
            else:
                w(f'{ind}<geom name="{s[5]}" class="frame" type="mesh" mesh="robot_{s[5]}"/>')

    def mass_comment(body):
        ms = mass[body]
        return f"{f(ms.m, 3)} kg, centre of mass ({vec(ms.c, 2).replace(' ', ', ')})"

    w("<!-- Written by sim3d/tools/build-robot.py from the V4 CAD mesh (Fusion design \"Override Season V4\", taken")
    w("     out 2026-12-21: research/mesh/report.md). Do not edit by hand: change the script and run it again.")
    w("     Inches, kilograms, seconds; angles in degrees (sim3d/model/world.xml's compiler has angle=\"degree\").")
    w("     The robot's frame: x to its right, y forward (toward the claw), z up from the tiles; (0, 0) is the middle")
    w("     of the four drive wheels, the point RW tracks. With every joint at 0 the model is the CAD's pose: lift down,")
    w("     claw arms as drawn (shut), flaps flat. Every body with shapes has its frame on the robot's frame in that")
    w("     pose (pos 0), so a body's pose relative to the robot is how far it has moved from the CAD.")
    w("     ESTIMATE marks a number that isn't measured from the CAD or read from a document; the script says where")
    w("     each comes from.")
    w("")
    w("     The wheels are four frictionless balls that carry the weight; sim3d/engine3d.cpp works out the wheels'")
    w("     grip and pushes the robot with it. Everything else that can touch the field or a piece is a convex hull")
    w("     of a CAD part (meshes/robot_*.stl), the claw's flex wheels are cylinders and the flaps boxes.")
    w("     Collision bits: robot parts contype 2 conaffinity 5 (they touch the field's fixed parts 1 and pieces 4,")
    w("     never each other or the tiles); the wheels 32 / 16 (only the tiles).")
    w(f"     Stops and couplings (the lift's, ratchet's and arms' limits, the string, the equalities) use solref")
    w(f"     \"{STOP}\" (ESTIMATE: stiffer than MuJoCo's default 0.02 s so the lift sits within 0.01 in of its stop).")
    w("")
    w(f"     Masses (from the CAD's mesh volumes and materials, corrected where the CAD's material is wrong):")
    for b in ["robot", "winch", "stage1", "stage2", "carriage", "claw_shaft", "arm_l", "arm_r", "roller_l",
              "roller_r", "flaps"]:
        w(f"       {b:11s} {mass_comment(b)}")
    w(f"       total       {f(totals['all'], 3)} kg ({f(totals['all'] / 0.45359237, 1)} lb), centre of mass "
      f"({vec(totals['com'], 2).replace(' ', ', ')}). Not weighed: the robot's real weight is still to measure.")
    w("     Corrected weights:")
    for key, (cad_kg, kg, note) in notes.items():
        w(f"       {key.split('+')[-1][:40]:40s} {f(kg, 3)} kg: {note}")
    w(f"       ratchet motor (not in the CAD): {RATCHET_MOTOR_KG} kg, a 5.5 W motor (VEX knowledge base), added as a mass")
    w(f"         only, on its shaft (ESTIMATE: where)")
    w("       flex wheels 0.018 kg each (VEX 217-6353 listing), polycarbonate plates 1.20 g/cm^3, the flaps (rubber)")
    w("       1.2 g/cm^3 ESTIMATE, overmoulded HS gears 1.42 ESTIMATE, omni wheels 1.2 ESTIMATE, 6P sprockets (not the")
    w("       8T) and chain acetal 1.42 (VEX's 6P page) (the CAD: all Steel). Bearing flats and nut retainers keep the")
    w("       CAD's Steel (not checked) -->")
    w('<mujoco model="robot">')
    w("  <default>")
    w('    <default class="frame">')
    w("      <!-- ESTIMATE: metal and polycarbonate on the field's plastic -->")
    w('      <geom type="mesh" contype="2" conaffinity="5" group="2" friction="0.3" solref="0.004 1" rgba=".75 .1 .1 1"/>')
    w("    </default>")
    w('    <default class="roller">')
    w(f"      <!-- The claw's flex wheels, each cut into slices {f(WHEEL_SLICE, 3)} in thick that squash on their own (the engine sets")
    w(f"           how much: WHEEL_STIFF in engine3d.cpp). ESTIMATE: friction {f(WHEEL_GRIP, 2)}, soft rubber on plastic -->")
    w(f'      <geom type="cylinder" contype="2" conaffinity="5" group="2" friction="{f(WHEEL_GRIP, 2)}" condim="3" priority="2" solref="{STOP}" rgba=".85 .85 .85 1"/>')
    w("    </default>")
    w('    <default class="flap">')
    w("      <!-- The toggle's flaps and flappers. ESTIMATE: friction 1.0, rubber (notebook p.244) on plastic")
    w("           (this priority is above the toggles', so its solref is what a flap on a toggle uses: stiff, like theirs.")
    w("           With MuJoCo's default 0.02 a flap sank 0.3 in into the bar and stuck there) -->")
    w(f'      <geom contype="2" conaffinity="5" group="2" friction="1.0" condim="3" priority="2" solref="{STOP}" rgba=".3 .3 .3 1"/>')
    w("    </default>")
    w('    <default class="wheel">')
    w("      <!-- Frictionless (condim 1, and priority 3, above the tiles' 2, so the tiles' friction isn't used) -->")
    w('      <geom type="sphere" size="1.375" contype="32" conaffinity="16" condim="1" priority="3" group="2" rgba=".1 .1 .1 1"/>')
    w("    </default>")
    w("  </default>")
    w("")
    w("  <asset>")
    for s in shapes:
        if s[2] == "mesh":
            w(f'    <mesh name="robot_{s[5]}" file="robot_{s[5]}.stl"/>')
    w("  </asset>")
    w("")
    w("  <worldbody>")
    w('    <body name="robot" sleep="never">')
    w('      <freejoint name="robot"/>')
    w("      <!-- The chassis: drive, frame, the lift's fixed tower (stage 0), winch motors, the ratchet's fixed parts,")
    w("           toggle supports, electronics, ramp, aligners, end braces, bracing, the toggle defense (folded, fixed).")
    w("           Also the drive wheels', ratchet carrier's and axle's masses where they are (the carrier's and axle's")
    w("           turning inertia is on the winch and axle joints; the wheels' is in the engine) and the ratchet motor.")
    w(f"           {mass_comment('robot')} -->")
    w(f"      {inertial(mass['robot'])}")
    w("")
    w("      <!-- Wheels: 2.75 in omni wheels, the drivetrain's track 9.96 in (rw-config.cpp), 4.25 in ahead of and")
    w("           behind the centre (CAD: 2.95 to 5.55 in) -->")
    w('      <geom name="wheel_lf" class="wheel" pos="-4.98 4.25 1.375"/>')
    w('      <geom name="wheel_lb" class="wheel" pos="-4.98 -4.25 1.375"/>')
    w('      <geom name="wheel_rf" class="wheel" pos="4.98 4.25 1.375"/>')
    w('      <geom name="wheel_rb" class="wheel" pos="4.98 -4.25 1.375"/>')
    w("")
    w("      <!-- The frame, tower, motors and other fixed parts that stick out (convex hulls of the CAD parts) -->")
    geom_lines("robot", "      ")
    w("")
    w("      <!-- The winch: its shaft, four 24T sprockets, the 48T that meshes the ratchet's carrier, spacers and")
    w(f"           collar (CAD). {f(mass['winch'].m, 3)} kg. Armature: the two 11 W motors' rotors (ESTIMATE"
      f" {f(ROTOR_11W, 4)} kg in^2 each, x {CARTRIDGE_GREEN}^2 through")
    w(f"           the green cartridge = {f(2 * ROTOR_11W * CARTRIDGE_GREEN ** 2, 3)}) and the ratchet carrier (48T and"
      f" 36T on bronze inserts, standoffs, pawls; CAD")
    w(f"           {f(spin['winch_armature_kg'], 3)} kg, {f(spin['winch_armature'], 4)} kg in^2 about the axle),"
      f" which turns 1 : 1 with the winch (48T : 48T).")
    w(f"           Friction {f(2 * GEARBOX_11W, 3)}: the two unpowered motors' gearboxes (ESTIMATE {f(GEARBOX_11W, 3)} kg in^2/s^2"
      f" each, 0.02 N m) -->")
    w(f'      <body name="winch" pos="{vec(WINCH_AXIS)}">')
    w(f'        <joint name="winch" type="hinge" axis="1 0 0" damping="{f(SPIN_DAMPING)}" frictionloss="{f(2 * GEARBOX_11W, 3)}" '
      f'armature="{f(2 * ROTOR_11W * CARTRIDGE_GREEN ** 2 + spin["winch_armature"], 4)}"/>')
    w(f"        {inertial(mass['winch'], WINCH_AXIS)}")
    w("      </body>")
    w("")
    w("      <!-- The ratchet's axle on its own axis (no shapes: physics only; its parts are drawn by the engine's")
    w("           \"axle\" channel). Its joint \"axle\" is its turn on the robot; the pawls on the carrier (which turns")
    w("           1 : 1 with the winch) are the tendon \"pawl\" (axle - winch), whose upper limit the engine moves a")
    w("           tooth at a time. Its turning inertia: the axle, HS 12T, two 8T and its LS 36T, with the motor")
    w(f"           shaft's set (CAD, {f(spin['ratchet_axle_parts'], 4)} kg in^2); sideways about half that (ESTIMATE: as a"
      f" disc; it doesn't")
    w("           matter, the axle can only turn). Their mass is in the robot body, where they are; the 1 g here only")
    w(f"           lets MuJoCo accept the body. Armature: the ratchet motor's rotor (ESTIMATE {f(ROTOR_55W, 4)} x"
      f" {CARTRIDGE_55W}^2); friction")
    w(f"           {f(GEARBOX_55W, 3)}: its unpowered gearbox (ESTIMATE) -->")
    w(f'      <body name="ratchet_axle" pos="{vec(AXLE_AXIS)}">')
    w(f'        <joint name="axle" type="hinge" axis="1 0 0" frictionloss="{f(GEARBOX_55W, 3)}" '
      f'armature="{f(ROTOR_55W * CARTRIDGE_55W ** 2, 4)}"/>')
    ia = spin["ratchet_axle_parts"]
    w(f'        <inertial pos="0 0 0" mass="0.001" diaginertia="{"%.5g %.5g %.5g" % (ia, 0.51 * ia, 0.51 * ia)}"/>')
    w("      </body>")
    w("")
    w("      <!-- The cascade lift. Each stage slides straight up on the one below; the equalities below make all")
    w(f"           three slide the same (a cascade: the claw rises 3 x lift1). ESTIMATE: each slides 0 to"
      f" {f(LIFT_TRAVEL)} in (nothing")
    w(f"           in the CAD stops a stage; the carriage's 5 in on stage 2's 15 in allow 10), friction"
      f" {f(LIFT_DRAG)} kg in/s^2 (about")
    w(f"           0.5 N, string and channels) and damping {f(LIFT_DAMPING)} kg/s on each -->")

    def slide(name, ind):
        w(f'{ind}<joint name="{name}" type="slide" axis="0 0 1" range="0 {f(LIFT_TRAVEL)}" '
          f'solreflimit="{STOP}" frictionloss="{f(LIFT_DRAG)}" damping="{f(LIFT_DAMPING)}"/>')

    w(f"      <!-- Stage 1: two 15 in channels and two 4 in standoffs (CAD). {mass_comment('stage1')} -->")
    w('      <body name="stage1">')
    slide("lift1", "        ")
    w(f"        {inertial(mass['stage1'])}")
    geom_lines("stage1", "        ")
    w(f"        <!-- Stage 2: two 15 in channels and two 6 in standoffs (CAD). {mass_comment('stage2')} -->")
    w('        <body name="stage2">')
    slide("lift2", "          ")
    w(f"          {inertial(mass['stage2'])}")
    geom_lines("stage2", "          ")
    w("          <!-- The carriage: two 5 in channels, the claw mount, the backstop plate, the claw motor and the 18")
    w(f"               spacers that join them (CAD). {mass_comment('carriage')} -->")
    w('          <body name="carriage">')
    slide("lift3", "            ")
    w(f"            {inertial(mass['carriage'])}")
    geom_lines("carriage", "            ")
    w("")
    w("            <!-- The claw. One 5.5 W motor turns the robot-left pivot shaft; the two pivots' 36T gears mesh, so")
    w("                 the right one turns the other way; on each arm a 24T -> 12T chain turns the roller 2 x the")
    w("                 pivot shaft relative to the arm. Each arm hangs on its pivot shaft: its joint slip_l / slip_r is")
    w("                 how far it has turned on the shaft, and the shaft's friction in the arm's bearings (CLAW_DRAG)")
    w("                 drags the arm round with it. So pulling in (claw_shaft +) swings open arms shut, then the arms")
    w("                 stop and the shaft slips in them, spinning the rollers inward (roller = 2 x slip); with the")
    w("                 rollers held by their one-way ratchets (the engine moves their lower limits) claw_shaft - swings")
    w("                 the arms open. Each arm's opening (+ = open, 0 = the CAD's pose) is the tendon arm_l / arm_r.")
    w("                 Built this way every coupling joins two joints, which MuJoCo can put to sleep with the field. -->")
    for s_, sign, cad_name in (("l", 1, "Claw right arm"), ("r", -1, "Claw left arm")):
        side = "left" if s_ == "l" else "right"
        shaft = "claw_shaft" if s_ == "l" else "claw_shaft_r"
        px, py = PIVOT[s_]
        if s_ == "l":
            w("            <!-- The robot-left pivot shaft (virtual: no shapes) with its 36T, 24T and spacers (CAD). Armature:")
            w(f"                 the 5.5 W motor's rotor (ESTIMATE {f(ROTOR_55W, 4)} x {CARTRIDGE_55W}^2), half on each of the two"
              " geared shafts; friction"
              f" {f(GEARBOX_55W, 3)}: its gearbox (ESTIMATE) -->")
            w(f'            <body name="{shaft}">')
            w(f'              <joint name="{shaft}" type="hinge" pos="{f(px, 3)} {f(py, 3)} {f(CLAW_JOINT_Z)}" axis="0 0 -1" '
              f'damping="{f(SPIN_DAMPING)}" frictionloss="{f(GEARBOX_55W, 3)}" armature="{f(ROTOR_55W * CARTRIDGE_55W ** 2 / 2, 4)}"/>')
            w(f"              {inertial(mass['claw_shaft'])}")
        else:
            w("            <!-- The robot-right pivot shaft (virtual), turning the other way through the 36T mesh (the")
            w(f"                 equality claw_gears). Its turning inertia (CAD, {f(spin['claw_shaft_right'], 4)} kg in^2);"
              f" its mass is in the carriage -->")
            w(f'            <body name="{shaft}">')
            w(f'              <joint name="{shaft}" type="hinge" pos="{f(px, 3)} {f(py, 3)} {f(CLAW_JOINT_Z)}" axis="0 0 1" '
              f'damping="{f(SPIN_DAMPING)}" armature="{f(ROTOR_55W * CARTRIDGE_55W ** 2 / 2, 4)}"/>')
            ir = max(spin["claw_shaft_right"], 1e-6)
            w(f'              <inertial pos="{f(px, 3)} {f(py, 3)} {f(CLAW_JOINT_Z)}" mass="0.001" '
              f'diaginertia="{"%.5g %.5g %.5g" % (0.51 * ir, 0.51 * ir, ir)}"/>')
        w(f"              <!-- The robot-{side} arm (CAD \"{cad_name}\": the CAD's names are mirrored): two 7-hole angles,"
          f" two 30 deg")
        w(f"                   gussets, bearing flats, standoffs. slip_{s_}: its turn on the pivot shaft; friction"
          f" {f(CLAW_DRAG, 2)} (CLAW_DRAG,")
        w(f"                   ESTIMATE). {mass_comment('arm_' + s_)} -->")
        w(f'              <body name="arm_{s_}">')
        w(f'                <joint name="slip_{s_}" type="hinge" pos="{f(px, 3)} {f(py, 3)} {f(CLAW_JOINT_Z)}" '
          f'axis="0 0 {sign}" frictionloss="{f(CLAW_DRAG, 3)}"/>')
        w(f"                {inertial(mass['arm_' + s_])}")
        geom_lines("arm_" + s_, "                ")
        w(f"                <!-- Its roller: shaft, two 2 in Flex Wheels 30A and a half-cut one, 12T sprocket, LS 12T,"
          f" adapters")
        w(f"                     (CAD). + spins it inward (pulls a piece back toward the backstop). The engine moves the")
        w(f"                     lower limit (its one-way ratchet). ESTIMATE: friction {f(ROLLER_DRAG, 2)} kg in^2/s^2."
          f" {mass_comment('roller_' + s_)} -->")
        w(f'                <body name="roller_{s_}">')
        w(f'                  <joint name="roller_{s_}" type="hinge" pos="{f(ROLLER[s_][0], 3)} {f(ROLLER[s_][1], 3)} {f(CLAW_JOINT_Z)}" '
          f'axis="0 0 {-sign}" limited="true" range="-1e6 1e6" frictionloss="{f(ROLLER_DRAG, 3)}" damping="{f(ROLLER_DAMPING, 4)}"/>')
        x, y = ROLLER[s_]
        hub, slices = mass["roller_" + s_], []
        for name, (z0, z1) in ROLLER_WHEELS:
            for i, (a, b) in enumerate(wheel_slices(z0, z1)):
                n, sm = f"roller_{s_}_{name}{i + 1}", slice_mass((x, y, (a + b) / 2), (0, 0, 1), b - a, 1.0)
                hub = hub + Mass(-sm.m, sm.c, -sm.I)
                slices.append(slice_body(n, sm, (0, 0, 1), 1.0, f'<geom name="{n}" class="roller" pos="{f(x, 3)} {f(y, 3)} {f((a + b) / 2, 4)}" '
                                                           f'size="1.0 {f((b - a) / 2, 4)}"/>'))
        w(f"                  {inertial(hub)}")
        for line in slices:
            w("                  " + line)
        w("                </body>")
        w("              </body>")
        w("            </body>")
    w("          </body>")
    w("        </body>")
    w("      </body>")
    w("")
    w("      <!-- The toggle: its 9.80 in shaft and both flappers (hub, angle, two flat bars, three flaps each) (CAD).")
    w("           The chain 8T -> 16T turns it at half the ratchet axle's speed. Flaps: boxes from the CAD, rubber;")
    w(f"           ESTIMATE friction {f(FLAP_DRAG, 2)} kg in^2/s^2 on the shaft. {mass_comment('flaps')} -->")
    w('      <body name="flaps">')
    w(f'        <joint name="flaps" type="hinge" pos="{vec(TOGGLE_AXIS)}" axis="1 0 0" frictionloss="{f(FLAP_DRAG, 3)}" damping="{f(FLAP_DAMPING)}"/>')
    w(f"        {inertial(mass['flaps'])}")
    geom_lines("flaps", "        ")
    k = FLAP_STIFF * FLAP_HINGES / 3                        # each hinge: EI over its share of the length
    w(f"        <!-- The six rubber flaps. Each one's bolted end is on the flapper; its free end (past the angle and flat")
    w(f"             bars) is a beam of {FLAP_HINGES} sprung hinges. ESTIMATE: stiffness 3EI/L {f(FLAP_STIFF, 2)} kg in^2/s^2 per radian")
    w(f"             ({f(FLAP_STIFF / NM, 3)} N m/rad), so {f(k, 2)} on each hinge, each folding up to {FLAP_BEND_DEG} deg either way. The")
    w("             engine replaces the stiffness from SIM3D_FLAP_STIFF -->")
    for sh in shapes:
        if sh[0] != "flap":
            continue
        p = sh[4][0]
        name, split = flaps[p.name]
        a = split[0]
        hinges, boxes, (b_lo, b_hi) = flap_chain(p, split)
        w(f'        <geom name="{name}_root" class="flap" type="box" pos="{vec((b_lo + b_hi) / 2)}" size="{vec((b_hi - b_lo) / 2)}"/>')
        axis = "1 0 0" if a == 1 else "0 1 0"
        for i, (body, x, (lo, hi)) in enumerate(zip(flap_names(name), hinges, boxes)):
            ind = "        " + "  " * i
            at = (p.lo + p.hi) / 2
            at[a] = x
            w(f'{ind}<body name="{body}">')
            w(f'{ind}  <joint name="{body}" type="hinge" pos="{vec(at)}" axis="{axis}" stiffness="{f(k, 3)}" '
              f'damping="{f(k * FLAP_BEND_LAG)}" armature="{f(FLAP_BEND_ARMATURE)}" limited="true" range="-{FLAP_BEND_DEG} {FLAP_BEND_DEG}"/>')
            w(f"{ind}  {inertial(mass[body])}")
            w(f'{ind}  <geom name="{body}" class="flap" type="box" pos="{vec((lo + hi) / 2)}" size="{vec((hi - lo) / 2)}"/>')
        for i in reversed(range(FLAP_HINGES)):
            w("        " + "  " * i + "</body>")
    w("      </body>")
    w("    </body>")
    w("  </worldbody>")
    w("")
    w("  <tendon>")
    w(f"    <!-- The string: lift1 - {DRUM_R} x winch can't go below 0, so winding the winch (+) pulls the lift up and the")
    w(f"         string goes slack if something holds the lift up. {DRUM_R} in per radian (a {2 * DRUM_R} in drum: with a piece the claw climbs 25.7 in/s, 36 in in about 1.45 s); the engine")
    w("         rewrites it from SIM3D_LIFT_IN_PER_DEG (claw travel = 3 x lift1) -->")
    w(f'    <fixed name="string" limited="true" range="0 1000" solreflimit="{STOP}"><joint joint="lift1" coef="1"/><joint joint="winch" coef="{f(-DRUM_R)}"/></fixed>')
    w(f"    <!-- The pawls: the axle can't turn ahead of the carrier (the winch) past the tooth a pawl sits behind")
    w("         (the upper limit, which the engine moves; it starts at 0) -->")
    w(f'    <fixed name="pawl" limited="true" range="-1e6 0" solreflimit="{STOP}" damping="{f(PAWL_DAMPING, 4)}"><joint joint="axle" coef="1"/><joint joint="winch" coef="-1"/></fixed>')
    shut, wide = math.radians(ARM_SHUT_DEG), arm_opening(WHEELS_OPEN)
    w(f"    <!-- Each claw arm's opening on the carriage: its turn on its shaft plus the shaft's turn. + = open, 0 = the")
    w(f"         CAD's pose (rollers' axles 2.34 in apart). From {f(math.degrees(shut), 1)} deg (ARM_SHUT_DEG) to {f(math.degrees(wide), 1)} deg (axles {f(WHEELS_OPEN)} in")
    w("         apart: measured in Ken's video of the real claw). ESTIMATE:")
    w(f"         friction {f(ARM_DRAG, 2)} kg in^2/s^2 (must stay under 2 x the rollers' {f(ROLLER_DRAG, 2)} plus CLAW_DRAG)"
      f" and damping {f(ARM_DAMPING)} -->")
    for s_, shaft in (("l", "claw_shaft"), ("r", "claw_shaft_r")):
        w(f'    <fixed name="arm_{s_}" limited="true" range="{f(shut, 6)} {f(wide, 6)}" solreflimit="{STOP}" '
          f'frictionloss="{f(ARM_DRAG, 3)}" damping="{f(ARM_DAMPING)}"><joint joint="slip_{s_}" coef="1"/><joint joint="{shaft}" coef="-1"/></fixed>')
    w("  </tendon>")
    w("")
    w("  <equality>")
    w("    <!-- The cascade: every stage slides as far on the one below as stage 1 does on the tower -->")
    w(f'    <joint name="cascade2" joint1="lift2" joint2="lift1" polycoef="0 1 0 0 0" solref="{STOP}"/>')
    w(f'    <joint name="cascade3" joint1="lift3" joint2="lift1" polycoef="0 1 0 0 0" solref="{STOP}"/>')
    w("    <!-- The flap chain, 8T -> 16T: the flaps turn at half the axle's speed (the engine may flip the sign to")
    w("         choose which way they sweep, SIM3D_FLAP_SWEEP) -->")
    w(f'    <joint name="flap_chain" joint1="flaps" joint2="axle" polycoef="0 -0.5 0 0 0" solref="{STOP}"/>')
    w("    <!-- The claw: the pivots' 36T gears (1 : 1, the other way), and each arm's chain, 24T -> 12T: the roller")
    w("         turns 2 x its pivot shaft relative to the arm. Stiff (solimp), so that they can't slip under load -->")
    w(f'    <joint name="claw_gears" joint1="claw_shaft_r" joint2="claw_shaft" polycoef="0 1 0 0 0" solref="{STOP}" solimp="{GEAR_SOLIMP}"/>')
    w(f'    <joint name="claw_chain_l" joint1="roller_l" joint2="slip_l" polycoef="0 2 0 0 0" solref="{STOP}" solimp="{GEAR_SOLIMP}"/>')
    w(f'    <joint name="claw_chain_r" joint1="roller_r" joint2="slip_r" polycoef="0 2 0 0 0" solref="{STOP}" solimp="{GEAR_SOLIMP}"/>')
    w("  </equality>")
    w("")
    w("  <actuator>")
    w("    <!-- The engine sets each one's gain, bias and force range every step (the motors' torque-speed lines); these are")
    w("         placeholders -->")
    for name, target in (("lift_motors", 'joint="winch"'), ("ratchet_motor", 'joint="axle"'),
                         ("claw_motor", 'joint="claw_shaft"')):
        w(f'    <general name="{name}" {target} gainprm="1" biastype="affine" biasprm="0 0 0" forcelimited="true" forcerange="-1 1"/>')
    w("  </actuator>")
    w("</mujoco>")
    open(path, "w").write("\n".join(L) + "\n")


# ---------------------------------------------------------------------------------------------------------------

# Stops the build if the CAD doesn't fit this file's map of the mechanisms: every moving part of the model must get
# parts. Prints where each of the CAD's top assemblies went, so a renamed or new assembly shows up.
def check_fit(cad, parts):
    phys, follow, where = {}, {}, {}
    for p in parts:
        phys[p.phys] = phys.get(p.phys, 0) + 1
        follow[p.follow] = follow.get(p.follow, 0) + 1
        top = p.path.split("+")[0]
        where.setdefault(top, {})
        where[top][p.phys] = where[top].get(p.phys, 0) + 1
    print("The CAD's assemblies, and the model's bodies their parts went to:")
    for top in sorted(where):
        print(f"  {top[:60]:60s} " + ", ".join(f"{b} {n}" for b, n in sorted(where[top].items())))
    need = {
        "winch": ("winch", "the winch shaft and its gears: assign()'s \"V4 Winch:1\" and WINCH_AXIS"),
        "stage1": ("stage1", "the lift's first stage: assign()'s \"V4 Lift:1\" and STAGE_Y"),
        "stage2": ("stage2", "the lift's second stage: assign()'s \"V4 Lift:1\" and STAGE_Y"),
        "carriage": ("carriage", "the lift's carriage and the claw's mount: \"V4 Lift:1\", STAGE_Y and the claw's assembly"),
        "claw_shaft": ("claw_shaft", "the claw's left pivot shaft: \"V4 Roller Claw (draft from photos):1\" and PIVOT"),
        "arm_l": ("arm_l", "the claw's left arm: the claw's assembly, its \"Claw right arm:1\" (the CAD's names are mirrored)"),
        "arm_r": ("arm_r", "the claw's right arm: the claw's assembly, its \"Claw left arm:1\""),
        "roller_l": ("roller_l", "the left roller: ROLLER"),
        "roller_r": ("roller_r", "the right roller: ROLLER"),
        "flaps": ("flaps", "the toggle's flaps: assign()'s \"V4 Toggle:1\" and TOGGLE_AXIS"),
    }
    missing = [why for key, (body, why) in need.items() if not phys.get(body)]
    missing += [f"the {w[6:]} drive wheel: \"2.75 Wheel Screw Joint\" parts near WHEEL_CENTRE" for w in WHEEL_CENTRE
                if not follow.get(w)]
    if not follow.get("axle"):
        missing.append("the ratchet axle: assign()'s \"V4 Ratchet:1\" and AXLE_AXIS")
    if missing:
        print("\nThis CAD doesn't fit the map of the mechanisms in sim3d/tools/build-robot.py. No part went to:")
        for why in missing:
            print("  - " + why)
        print("Change those names or numbers in build-robot.py (the list above shows the CAD's assemblies), then run it")
        print("again. Nothing was written.")
        sys.exit(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mesh_json", nargs="?", default=os.path.join(CAD_DIR, "robot-v4-mesh.json"))
    ap.add_argument("mesh_bin", nargs="?", default=os.path.join(CAD_DIR, "robot-v4-mesh.bin"))
    ap.add_argument("--step", help="a STEP export of the robot: turned into sim3d/cad/robot-step-mesh.json and .bin first")
    ap.add_argument("--out", default=MODEL_DIR, help="model folder (default sim3d/model)")
    ap.add_argument("--triangles", type=int, default=TRI_BUDGET, help="triangles in the drawing")
    args = ap.parse_args()

    if args.step:
        import subprocess
        os.makedirs(CAD_DIR, exist_ok=True)
        prefix = os.path.join(CAD_DIR, "robot-step-mesh")
        if subprocess.run([sys.executable, "-I", os.path.join(HERE, "step-to-mesh.py"), args.step, prefix]).returncode:
            sys.exit("The STEP file couldn't be turned into the robot's mesh (above). Nothing was written.")
        args.mesh_json, args.mesh_bin = prefix + ".json", prefix + ".bin"
    for path in (args.mesh_json, args.mesh_bin):
        if not os.path.exists(path):
            sys.exit(f"No robot CAD mesh at {path}. Export the robot from Fusion as STEP (File > Export), then:\n"
                     f"  sh sim3d/run-all.sh --cad ROBOT.step")
    cad = Cad(args.mesh_json, args.mesh_bin)
    parts = [p for p in cad.parts if assign(p)]
    skipped = len(cad.parts) - len(parts)
    check_fit(cad, parts)

    # masses
    props = unit_mass_props(cad, {p.mesh for p in parts})
    vol = {mid: v[0] for mid, v in props.items()}
    notes = weigh(cad, parts, vol)
    shapes = collision_shapes(cad, parts)
    flaps = {s[4][0].name: (s[5], flap_split(s[4][0], parts)) for s in shapes if s[0] == "flap"}
    mass = {b: Mass() for b in BODIES + ["winch", "claw_shaft"] + [b for n, _ in flaps.values() for b in flap_names(n)]}
    spin = {"winch_armature": 0.0, "winch_armature_kg": 0.0, "ratchet_axle_parts": 0.0, "claw_shaft_right": 0.0}
    for p in parts:
        if p.name in flaps:                                 # a flap: its bolted end on the flapper, its free end bends
            name, split = flaps[p.name]
            a, _, inner, root, outer = split
            _, boxes, bolted = flap_chain(p, split)
            for body, (lo, hi) in [("flaps", bolted)] + list(zip(flap_names(name), boxes)):
                mass[body] = mass[body] + box_mass(p.kg * (hi[a] - lo[a]) / abs(outer - inner), lo, hi)
            continue
        ms = part_mass(p, props)
        mass[p.phys] = mass[p.phys] + ms
        if p.spin_to:
            target, point, axis = p.spin_to
            key = "claw_shaft_right" if target == "claw_shaft" else "ratchet_axle_parts" if target == "ratchet_axle" \
                else "winch_armature"
            spin[key] += ms.about(point, axis)
            if key == "winch_armature":
                spin["winch_armature_kg"] += ms.m
    mass["robot"] = mass["robot"] + box_mass(RATCHET_MOTOR_KG, *RATCHET_MOTOR_BOX)
    total = Mass()
    for ms in mass.values():
        total = total + ms
    totals = {"all": total.m + 0.001, "com": total.c}

    # collision shapes
    mesh_dir = os.path.join(args.out, "meshes")
    os.makedirs(mesh_dir, exist_ok=True)
    for old in os.listdir(mesh_dir):
        if old.startswith("robot_") and old.endswith(".stl"):
            os.remove(os.path.join(mesh_dir, old))
    for s in shapes:
        if s[2] == "mesh":
            write_stl(os.path.join(mesh_dir, f"robot_{s[5]}.stl"), *s[3])

    write_xml(os.path.join(args.out, "robot.xml"), shapes, mass, spin, notes, totals, flaps)

    # the drawing
    asset, raw, worst = render_asset(cad, parts, args.triangles, args.mesh_json, flaps)
    js = ("// Written by sim3d/tools/build-robot.py from the V4 CAD mesh. Do not edit by hand.\n"
          "// The robot's CAD mesh for the 3D viewer: groups that follow a MuJoCo body or turn about an axis.\n"
          "window.ROBOT_MESH = " + json.dumps(asset, separators=(",", ":")) + ";\n")
    open(os.path.join(args.out, "robot-render.js"), "w").write(js)

    # the report
    print(f"CAD parts: {len(cad.parts)} visible, {skipped} skipped (field pieces), {len(parts)} on the robot")
    print(f"\n{'drawing group':14s} {'parts':>6s} {'CAD tris':>9s} {'drawn':>8s} {'kg':>7s}")
    drawn = {g["name"]: g["ni"] // 3 for g in asset["groups"]}
    for g in BODIES + list(SPINS):
        ps = [p for p in parts if p.follow == g]
        tris = sum(cad.J["meshes"][p.mesh]["tris"] for p in ps)
        print(f"{g:14s} {len(ps):6d} {tris:9d} {drawn.get(g, 0):8d} {sum(p.kg for p in ps):7.3f}")
    print(f"{'all':14s} {len(parts):6d} {sum(cad.J['meshes'][p.mesh]['tris'] for p in parts):9d} "
          f"{asset['triangles']:8d} {sum(p.kg for p in parts):7.3f}")
    print(f"\n{'MuJoCo body':14s} {'parts':>6s} {'kg':>7s}  centre of mass (in)   collision shapes")
    for b in ["robot", "winch", "stage1", "stage2", "carriage", "claw_shaft", "arm_l", "arm_r", "roller_l",
              "roller_r", "flaps"] + sorted(b for n, _ in flaps.values() for b in flap_names(n)):
        n = sum(1 for p in parts if p.phys == b)
        ng = sum(1 for s in shapes if s[1] == b) + (4 if b == "robot" else ROLLER_SLICES if b.startswith("roller") else 0)
        print(f"{b:14s} {n:6d} {mass[b].m:7.3f}  ({vec(mass[b].c, 2).replace(' ', ', ')}) {ng:6d}")
    print(f"{'total':14s} {len(parts):6d} {totals['all']:7.3f}  ({vec(totals['com'], 2).replace(' ', ', ')})"
          f"  incl. the ratchet motor {RATCHET_MOTOR_KG} kg (ESTIMATE place) and 1 g virtual ratchet_axle")
    print(f"turning inertia (kg in^2): carrier on the winch {spin['winch_armature']:.4f}, axle set "
          f"{spin['ratchet_axle_parts']:.4f}, right pivot {spin['claw_shaft_right']:.4f}")
    print("\ncorrected weights (CAD kg -> used kg):")
    for key, (cad_kg, kg, note) in notes.items():
        print(f"  {key[:70]:70s} {cad_kg:6.3f} -> {kg:.3f}")
    size = os.path.getsize(os.path.join(args.out, "robot-render.js"))
    print(f"\nrobot-render.js: {asset['triangles']} triangles, {raw / 1e6:.2f} MB raw, {size / 1e6:.2f} MB file")
    names = {}
    for p in parts:
        names.setdefault(p.mesh, p.path.split("+")[-1])
    print(f"  farthest from the CAD (of {len(worst)} meshes; limit {DRAW_TOL} in): " +
          ", ".join(f"{names[mid][:28]} {err:.3f}" for err, mid in worst[:4]))
    xml = open(os.path.join(args.out, "robot.xml")).read()
    print(f"robot.xml: {xml.count('<geom ')} geoms ({sum(1 for s in shapes if s[2] == 'mesh')} hull meshes)")
    print("\nflaps (free end past the flapper's metal, which bends):")
    for pname, (name, (a, d, inner, root, outer)) in sorted(flaps.items(), key=lambda kv: kv[1][0]):
        print(f"  {name:8s} along {'xy'[a]}: bolted {inner:+.3f}..{root:+.3f}, free {root:+.3f}..{outer:+.3f} "
              f"({abs(outer - root):.3f} in, {FLAP_HINGES} hinges), past the first hinge {sum(mass[b].m for b in flap_names(name)) * 1000:.1f} g")


if __name__ == "__main__":
    main()
    # Round shapes where the robot meets a goal, in sim3d/model (smooth-goal-contact.py says why)
    import subprocess, sys
    subprocess.run([sys.executable, '-I', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'smooth-goal-contact.py')], check=True)
