#!/usr/bin/env python3
# Round shapes for where the robot meets a goal: one smooth shape for an alliance goal's base, and round "beads"
# along the edge of V4's goal aligner. Changes model/field.xml and model/robot.xml in place and writes
# model/meshes/goal_base_round.stl. Running it again changes nothing more. build-field.py and build-robot.py run
# it when they finish, so a rebuilt model keeps it.
#
#   python3 sim3d/tools/smooth-goal-contact.py
#
# Why. A collision shape has to be convex, so build-field.py cuts a goal into 24 slices round its axis (its bore
# has to stay open for a pin) and build-robot.py cuts the aligner's U into 8 blocks. Those pieces have flat faces
# INSIDE the real part, where one piece meets the next, and a rim pressed 0.03 in into the aligner could be pushed
# out through such a face: sideways along the rim, not away from it. The base and the aligner then held each other
# like gear teeth (36 kgf across the aligner with the motors off, the robot unable to back off the goal), and how
# a run went depended on which face the robot happened to land on. Real parts have no such faces.
#   - A goal's base is a rounded square (a 3.197 in circle cut by a square 2.775 in from the centre to each
#     side): convex, so ONE shape does for all the robot can touch of it. Its 24 slices stay for the pieces (a
#     pin still drops into the bore); V4 meets the one shape instead (goal_base_*, its own bit), and the engine
#     takes the slices (*_rim_*) away from it (engine3d.cpp setupV4()). A black or centre goal's stand is one convex shape already.
#   - The aligner's edge (an arc of 3.306 in about a point 6.331 in ahead of the robot's centre, fitted to the
#     CAD's points within 0.03 in, its flared ends and its outer sides) becomes upright cylinders 0.15 in apart:
#     the base then slides round a round edge. The 8 blocks stay for the pieces (a cup or pin on the tiles).
import math
import os
import re
import sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, '..', 'model')

BASE_R = 3.197        # the base's rounded corners, in from its axis (the slices' rim below its top edge)
BASE_FLAT = 2.775     # its flat sides, in from its axis
BASE_TOP = 0.40       # in tall; the top edge is rounded off as the slices' is:
BASE_EDGE = [(0.0, 0.0), (0.36, 0.0), (0.38, 0.014), (0.39, 0.043), (0.40, 0.225)]  # (height, in from the rim)
RIM_SLICES = 24       # goal_top_00 .. goal_top_23 are the base's slices (0 to 0.40 in up)

ARC_CENTRE_Y = 6.331  # the aligner's arc, in the robot's frame (x right, y ahead), in
ARC_R = 3.306
ARC_HALF_DEG = 68.8   # it runs this far either side of straight back
PLATE_Z = (0.377, 0.440)  # the aligner plate, in off the tiles (CAD)
BEAD_R = 0.25
BEAD_EVERY = 0.15
EDGE_BEAD_R = 0.13    # along the flared ends and outer sides, where the plate is narrow
# The right-hand end of the arc, its flare, the tip and the outer side (the left is its mirror image), from the CAD
FLARE = [(3.105, 5.128), (3.76, 5.632)]
TIP = (3.86, 5.53)
SIDE_X, SIDE_Y = 3.87, (5.35, 3.45)


def base_mesh():
    pts = []
    for h, inset in BASE_EDGE:
        r, flat = BASE_R - inset, BASE_FLAT - inset
        for deg in np.arange(0, 360, 0.5):
            x, y = r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
            pts.append((max(-flat, min(flat, x)), max(-flat, min(flat, y)), h))
    # Clamping a circle's points to the square moves them along the square's sides: the hull of all of them is the
    # circle cut by the square
    return trimesh.convex.convex_hull(np.array(pts))


def beads():
    out = []
    n = int(round(2 * math.radians(ARC_HALF_DEG) * (ARC_R + BEAD_R) / BEAD_EVERY))
    for i in range(n + 1):
        a = math.radians(-ARC_HALF_DEG + 2 * ARC_HALF_DEG * i / n)
        out.append((BEAD_R, (ARC_R + BEAD_R) * math.sin(a), ARC_CENTRE_Y - (ARC_R + BEAD_R) * math.cos(a)))
    for side in (1, -1):
        (x0, y0), (x1, y1) = FLARE
        length = math.hypot(x1 - x0, y1 - y0)
        dx, dy = (x1 - x0) / length, (y1 - y0) / length
        nx, ny = dy, -dx                        # into the plate: outward and back
        for k in range(int(length / BEAD_EVERY) + 1):
            t = min(length, k * BEAD_EVERY)
            out.append((EDGE_BEAD_R, side * (x0 + dx * t + nx * EDGE_BEAD_R), y0 + dy * t + ny * EDGE_BEAD_R))
        out.append((EDGE_BEAD_R, side * TIP[0], TIP[1]))
        y = SIDE_Y[0]
        while y >= SIDE_Y[1] - 1e-9:
            out.append((EDGE_BEAD_R, side * SIDE_X, y))
            y -= 0.19
    return out


def field():
    path = os.path.join(MODEL, 'field.xml')
    s = open(path).read()
    s = re.sub(r'\n *<mesh name="goal_base_round"[^\n]*', '', s)
    s = re.sub(r'\n *<geom name="goal_base_\d+"[^\n]*', '', s)
    s = re.sub(r' name="goal_top_\d+_rim_\d+"', '', s)
    base_mesh().export(os.path.join(MODEL, 'meshes', 'goal_base_round.stl'))
    s = s.replace('    <mesh name="goal_top_00"', '    <mesh name="goal_base_round" file="goal_base_round.stl"/>\n    <mesh name="goal_top_00"', 1)
    out, body, done = [], None, 0
    for line in s.split('\n'):
        m = re.match(r'\s*<body name="(goal_top_\d+)">', line)
        if m:
            body = m.group(1)
        elif '</body>' in line:
            body = None
        g = re.match(r'(\s*)<geom class="field" mesh="goal_top_(\d+)" pos="(\S+) (\S+) (\S+)"', line)
        if body and g and float(g.group(5)) < 0.1 and int(g.group(2)) < RIM_SLICES:   # an alliance goal: on the tiles
            k = int(g.group(2))
            line = line.replace('<geom class="field"', '<geom name="%s_rim_%02d" class="field"' % (body, k), 1)
            if k == 0:
                # Bit 256: only shapes that look for it meet it (V4's, in robot.xml). It has to be set here and not
                # by the engine: MuJoCo leaves a shape that meets nothing when the model is read out for good
                out.append('%s<geom name="goal_base_%s" class="field" mesh="goal_base_round" contype="256" conaffinity="0" pos="%s %s %s"/>'
                           % (g.group(1), body.split('_')[-1], g.group(3), g.group(4), g.group(5)))
                done += 1
        out.append(line)
    open(path, 'w').write('\n'.join(out))
    return done


def robot():
    path = os.path.join(MODEL, 'robot.xml')
    s = open(path).read()
    s = re.sub(r'\n *<!-- The goal aligner\'s edge as round beads[^\n]*', '', s)
    s = re.sub(r'\n *<geom name="aligner_bead_\d+"[^\n]*', '', s)
    # Bit 256: a goal's smooth base. The robot's shapes meet it; the aligner's 8 blocks meet only the pieces (4),
    # and its beads (their own bit, 512, which nothing looks for) only the field (1) and that base (256)
    s = s.replace('contype="2" conaffinity="5"', 'contype="2" conaffinity="261"')
    s = re.sub(r'(<geom name="aligner_[rl]\d" class="frame" type="mesh")( contype="2" conaffinity="4")?', r'\1 contype="2" conaffinity="4"', s)
    z, half = sum(PLATE_Z) / 2, (PLATE_Z[1] - PLATE_Z[0]) / 2
    lines = ["      <!-- The goal aligner's edge as round beads (sim3d/tools/smooth-goal-contact.py): what meets a goal's base and the field -->"]
    for i, (r, x, y) in enumerate(beads()):
        lines.append('      <geom name="aligner_bead_%03d" type="cylinder" size="%.3f %.4f" pos="%.3f %.3f %.4f" contype="512" conaffinity="257" group="2" friction="0.3" solref="0.004 1" rgba=".75 .1 .1 1"/>'
                     % (i, r, half, x, y, z))
    last = [m for m in re.finditer(r'\n *<geom name="aligner_[rl]\d"[^\n]*', s)][-1]
    s = s[:last.end()] + '\n' + '\n'.join(lines) + s[last.end():]
    open(path, 'w').write(s)
    return len(lines) - 1


if __name__ == '__main__':
    goals = field()
    n = robot()
    print('smooth-goal-contact: %d alliance goals given a round base, %d beads along the aligner' % (goals, n))
    sys.exit(0 if goals and n else 1)
