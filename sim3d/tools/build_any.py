#!/usr/bin/env python3
"""Builds a simulated robot from any robot's CAD: STEP file in, a folder sim3d/robots/NAME out, which sim3d/run-any.sh
runs auton code on.

  sim3d/.deps/venv/bin/python -I sim3d/tools/build_any.py ROBOT.step [--name NAME]

  robot.xml            the MuJoCo robot: bodies, joints, couplings, masses, collision shapes (meshes/)
  world.xml            the field (sim3d/model's) with this robot on it
  mechanisms.txt       what sim3d/engine3d.cpp needs to know: wheels, gear trains, motors and what each turns
  robot-render.js      the CAD drawing, for the replay and the app
  map.json             everything that was worked out, for the app and for wire.py (which code port is which motor)
  fixes.json           the person's corrections (written by the app or by hand; kept when the CAD is built again)

recognise.py works out the mechanisms. This turns them into the fewest joints that move the same way: gears and shafts
that turn with something else aren't bodies of their own, only drawn turning, with their inertia added where it is
felt. Then it finds how far each arm can swing before something touches, from the CAD's own shapes.

ESTIMATE marks numbers no CAD file has (friction, a string's spool). They are the ones V4's model uses
(build-robot.py says where each comes from)."""
import argparse
import base64
import gzip
import importlib.util
import json
import math
import os
import re
import sys

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import meshcut                                          # welding and cutting meshes
import recognise
from recognise import Body

if 'build_robot' not in sys.modules:                    # V4's builder: its numbers are used here (also in worker processes)
    _spec = importlib.util.spec_from_file_location('build_robot', os.path.join(HERE, 'build-robot.py'))
    _mod = importlib.util.module_from_spec(_spec)
    sys.modules['build_robot'] = _mod
    _spec.loader.exec_module(_mod)
import build_robot as v4

ROBOTS = os.path.normpath(os.path.join(HERE, '..', 'robots'))
NM = v4.NM
ROTOR = {11: v4.ROTOR_11W, 5.5: v4.ROTOR_55W}           # ESTIMATE: a motor's own rotor, kg in^2
GEARBOX = {11: v4.GEARBOX_11W, 5.5: v4.GEARBOX_55W}     # ESTIMATE: its gears' friction, at its output
CARTRIDGE = 18                                          # rotor turns per output turn (200 rpm; the engine corrects it for the code's gearset)
SPIN_DRAG = 0.005 * NM                                  # ESTIMATE: a turning shaft's friction in its bearings
WHEEL_DRAG = v4.ROLLER_DRAG                             # ESTIMATE: a roller's (flex wheels on a shaft and its chain)
ARM_DRAG = v4.ARM_DRAG                                  # ESTIMATE: an arm's friction about its pivot
SHAFT_DRAG = v4.CLAW_DRAG                               # ESTIMATE: an arm hung on a turning shaft: how hard the shaft drags it round
STOP = v4.STOP
TOUCHES = {'wheel', 'channel', 'angle', 'plate', 'other', 'rod', 'barrel', 'motor', 'electronics'}  # what can bump into things
SOFT = re.compile(r'rubber|silicone|\bflaps?\b(?!er)|anti.?slip|\bband\b|\bmesh\b', re.I)


def slug(name):
    return re.sub(r'[^a-z0-9]+', '_', name.lower()).strip('_') or 'part'


# ---------------------------------------------------------------------------------------------------------------
# The fewest joints

class Joint:
    def __init__(self, G, name):
        self.G, self.name = G, name
        self.type = G.joint['type']
        self.axis, self.point = np.array(G.joint['axis'], float), np.array(G.joint['point'], float)
        self.armature = self.friction = 0.0
        self.range = None


class Model:
    """The robot as joints. expr[body] = {joint: how much the body's own turn is of it}; trains: the drive's gears,
    which the engine turns itself."""

    def __init__(self, robot, fixes):
        self.robot, self.fixes, self.notes = robot, fixes, robot.notes
        self.names = {}
        for G in robot.groups:
            n, k = slug(G.name), 2
            while n in self.names.values():
                n, k = slug(G.name) + '_%d' % k, k + 1
            self.names[id(G)] = 'robot' if G is robot.root else n
        self.make_trains()
        self.reduce()
        self.place_masses()

    def touches(self, G):
        return any(k in TOUCHES for k in G.kinds)

    def make_trains(self):
        robot, self.trains, self.in_train = self.robot, [], {}
        for w in robot.wheels:
            G = w['body']
            if id(G) in self.in_train:
                continue
            r = recognise.ratios(robot, G)
            wheels = [v for v in robot.wheels if id(v['body']) in r]
            if len({v['side'] for v in wheels}) > 1:
                raise SystemExit('The left and right wheels are geared together in this CAD: this simulator only knows tank drives.')
            t = {'name': '%s%d' % (w['side'][0], sum(x['side'] == w['side'] for x in self.trains) + 1), 'side': w['side'], 'wheels': wheels,
                 'ratio': r, 'inertia': 0.0, 'motors': [m for m in robot.motors if id(m['body']) in r]}
            for B in robot.groups:
                if id(B) in r:
                    t['inertia'] += B.body.about(B.joint['point'], B.joint['axis']) * r[id(B)] ** 2
                    self.in_train[id(B)] = t
                    if self.touches(B) and not any(v['body'] is B for v in robot.wheels):
                        self.notes.append('"%s" is geared to the %s drive wheels: it is drawn turning with them, but what it touches isn\'t simulated.' % (B.name, w['side']))
            self.trains.append(t)

    def reduce(self):
        robot = self.robot
        self.expr, self.joints = {}, []
        rotors = [G for G in robot.groups if G.joint and id(G) not in self.in_train]

        def own(G):
            j = Joint(G, self.names[id(G)])
            self.joints.append(j)
            self.expr[id(G)] = {j.name: 1.0}
        for G in rotors:
            if self.touches(G) or not G.is_rotor:
                own(G)
        links = [l for l in robot.links if l['type'] != 'ratchet' and not any(id(G) in self.in_train for G, _ in l['terms'])]
        used = set()
        motorised = {id(m['body']) for m in robot.motors}

        def spread(most):
            grew = True
            while grew:
                grew = False
                for n, l in enumerate(links):
                    open_ = [(G, k) for G, k in l['terms'] if id(G) not in self.expr]
                    if n in used or len(open_) != 1 or len(l['terms']) > most:
                        continue
                    G, k = open_[0]
                    e = {}
                    for H, c in l['terms']:
                        if H is not G:
                            for j, v in self.expr[id(H)].items():
                                e[j] = e.get(j, 0.0) - c / k * v
                    self.expr[id(G)] = e
                    used.add(n)
                    grew = True
        spread(2)
        while True:
            left = [G for G in rotors if id(G) not in self.expr]
            if not left:
                break
            motors = [G for G in left if id(G) in motorised]
            if motors:
                own(motors[0])
            else:
                n = len(self.expr)
                spread(9)
                if len(self.expr) == n:
                    own(left[0])
            spread(2)
        # The links left over hold joints together
        self.couplings = []
        for n, l in enumerate(links):
            if n in used:
                continue
            e = {}
            for G, c in l['terms']:
                for j, v in self.expr[id(G)].items():
                    e[j] = e.get(j, 0.0) + c * v
            big = max([abs(v) for v in e.values()] + [0])
            e = {j: v / big for j, v in e.items() if big > 1e-9 and abs(v) > 1e-6 * big}
            if len(e) == 1:
                self.notes.append('The gears or chain between "%s" and "%s" can\'t turn with the others they mesh with: left out.' % (l['a'].name, l['b'].name))
            elif e and not any(e.keys() == f.keys() and all(abs(e[j] - f[j]) < 1e-3 for j in e) for f in self.couplings):
                self.couplings.append(e)
        self.by_name = {j.name: j for j in self.joints}
        # A shaft's drag on an arm that hangs on it
        self.drags = []
        for j in self.joints:
            S = j.G.joint.get('on')
            if j.type == 'hinge' and S is not None and S.joint and id(S) in self.expr and S is not j.G:
                e = {j.name: 1.0}
                sign = float(np.sign(S.joint['axis'] @ j.axis))
                for k, v in self.expr[id(S)].items():
                    e[k] = e.get(k, 0.0) - sign * v
                self.drags.append(e)
        self.stages = [[self.by_name[self.names[id(G)]] for G in s['stages']] for s in robot.strings]

    def body_of(self, G):
        """The MuJoCo body G's mass and shape go with."""
        while G.parent is not None and self.names[id(G)] not in self.by_name:
            G = G.parent
        return G

    def place_masses(self):
        robot = self.robot
        self.mass = {id(j.G): Body() for j in self.joints}
        self.mass[id(robot.root)] = Body()
        for G in robot.groups:
            H = self.body_of(G)
            self.mass[id(H)] = self.mass[id(H)] + G.body
            if H is not G and id(G) in self.expr:
                spin = G.body.about(G.joint['point'], G.joint['axis'])
                for j, k in self.expr[id(G)].items():
                    self.by_name[j].armature += spin * k * k
        for j in self.joints:
            if j.type == 'slide':
                j.friction = v4.LIFT_DRAG
            else:
                j.friction = WHEEL_DRAG if 'wheel' in j.G.kinds else SPIN_DRAG if j.G.is_rotor else ARM_DRAG
        for n, m in enumerate(robot.motors):
            m['id'] = 'm%d' % (n + 1)
            if m['unit'] is None:                       # not in the CAD: its weight, on its shaft
                H = self.body_of(m['host'])
                s = 2.2
                self.mass[id(H)] = self.mass[id(H)] + Body(0.114, m['at'], 0.114 / 6 * s * s * np.eye(3))
            for j, k in (self.expr.get(id(m['body'])) or {}).items():
                self.by_name[j].armature += ROTOR[m['watts']] * CARTRIDGE ** 2 * k * k
                self.by_name[j].friction += GEARBOX[m['watts']] * abs(k)
        want = self.fixes.get('total_kg')
        total = sum(b.m for b in self.mass.values())
        if want and want > total * 0.5:                 # weighed: the difference goes on the chassis where its weight is
            root = self.mass[id(robot.root)]
            k = (root.m + want - total) / root.m
            self.mass[id(robot.root)] = Body(root.m * k, root.c, root.I * k)
        self.total = sum((b for b in self.mass.values()), Body())

    # ---- Where everything is when the joints are turned: for how far they can go, and the app's sliders

    def spool(self):
        """Inches the first stage rises per radian of the winch."""
        lift = self.fixes.get('lift') or {}
        if lift.get('in_per_deg') and self.robot.strings:
            return lift['in_per_deg'] * 180 / math.pi / len(self.robot.strings[0]['stages'])
        return float(lift.get('spool_radius') or 0.25)

    def constraints(self):
        rows = [dict(c) for c in self.couplings]
        for s, st in zip(self.robot.strings, self.stages):
            for j in st[1:]:
                rows.append({j.name: 1.0, st[0].name: -1.0})
            e = {st[0].name: 1.0}
            for j, k in self.expr[id(s['winch'])].items():
                e[j] = -k * self.spool() * s.get('up', 1.0)
            rows.append(e)
        return rows

    def transforms(self, q):
        out = {id(self.robot.root): (np.eye(3), np.zeros(3))}
        for G in self.robot.groups:                     # parents come first
            if G.parent is None:
                continue
            H = self.body_of(G)
            if H is not G:
                continue
            j = self.by_name[self.names[id(G)]]
            R, t = out[id(self.body_of(G.parent))]
            v = q.get(j.name, 0.0)
            if j.type == 'slide':
                out[id(G)] = (R, t + R @ (j.axis * v))
            else:
                K = np.array([[0, -j.axis[2], j.axis[1]], [j.axis[2], 0, -j.axis[0]], [-j.axis[1], j.axis[0], 0]])
                M = np.eye(3) + math.sin(v) * K + (1 - math.cos(v)) * K @ K
                out[id(G)] = (R @ M, t + R @ (j.point - M @ j.point))
        return out

    def solve(self, held, q):
        """The joints when some are held at given values: the rest move as the gears, chains and linkages make them."""
        names = [j.name for j in self.joints]
        ease = np.array([0.0 if n in held else 1.0 if self.by_name[n].G.is_rotor else 0.02 for n in names])
        rows = self.constraints()
        x = np.array([held.get(n, q.get(n, 0.0)) for n in names])
        loops = self.robot.loops

        def residual(x):
            v = dict(zip(names, x))
            r = [sum(c * v[j] for j, c in e.items()) for e in rows]
            if loops:
                T = self.transforms(v)
                for l in loops:
                    (Ra, ta), (Rb, tb) = T[id(self.body_of(l['a']))], T[id(self.body_of(l['b']))]
                    r += list(Ra @ l['point'] + ta - Rb @ l['point'] - tb)
            return np.array(r)
        for _ in range(12):
            r = residual(x)
            if len(r) == 0 or np.abs(r).max() < 1e-6:
                break
            J = np.zeros((len(r), len(names)))
            for k in range(len(names)):
                if ease[k]:
                    y = x.copy()
                    y[k] += 1e-5
                    J[:, k] = (residual(y) - r) / 1e-5
            x = x - ease * (J.T @ np.linalg.lstsq((J * ease) @ J.T + 1e-9 * np.eye(len(r)), r, rcond=None)[0])
        r = residual(x)
        return dict(zip(names, x)), float(np.abs(r).max()) if len(r) else 0.0

    def drivers(self):
        """The joints a person could move one at a time, everything else following: lifts, then arms, then shafts."""
        driven = {j for m in self.robot.motors for j in self.expr.get(id(m['body']), {})}
        order = [st[0] for st in self.stages]
        order += sorted((j for j in self.joints if j.type == 'hinge' and not j.G.is_rotor), key=lambda j: j.name not in driven)
        order += sorted((j for j in self.joints if j.G.is_rotor), key=lambda j: j.name not in driven)
        order += [j for j in self.joints if j.type == 'slide']
        out, moved = [], set()
        for j in order:
            if j.name in moved:
                continue
            q, err = self.solve({j.name: 0.05}, {})
            # (a tenth: a joint only nudged by the solver, like a claw's other arm through its rollers, isn't following)
            moved |= {n for n, v in q.items() if abs(v) > 0.005 and (not self.by_name[n].G.is_rotor or j.G.is_rotor or n == j.name)}
            out.append(j)
        return out

    def sweep(self):
        """How far each driver can go: arms until something touches."""
        robot, units = self.robot, self.robot.units
        rng = np.random.default_rng(2)
        bodies = [robot.root] + [j.G for j in self.joints]
        solid = {}
        for G in robot.groups:                          # each body's points, with what is fixed to it or turns in it
            H = self.body_of(G)
            for i in G.members:
                if units[i].kind not in ('chain', 'screw', 'nut', 'washer', 'spacer', 'insert', 'gear', 'sprocket', 'collar') and id(G) not in self.in_train:
                    solid.setdefault(id(H), []).append(units[i].P)
        solid = {k: np.vstack(v) for k, v in solid.items()}
        trees = {k: cKDTree(v) for k, v in solid.items()}
        fixed = self.fixes.get('joints') or {}
        self.tables = []
        for j in self.drivers():
            want = (fixed.get(j.G.name) or {}).get('range')
            if j.type == 'slide':
                hi = want[1] if want else j.G.joint['range'][1]
                steps = [np.linspace(0, hi, 11)[1:]]
                limit = False
            elif j.G.is_rotor:
                steps = [np.radians(np.arange(15, 361, 15))]
                limit = False
            else:
                lo, hi = want or (-135, 135)
                steps = [np.radians(np.arange(1.5, hi + 0.01, 1.5)), -np.radians(np.arange(1.5, -lo + 0.01, 1.5))]
                limit = want is None
            q1, _ = self.solve({j.name: 0.02 if j.type == 'hinge' else 0.2}, {})
            T = self.transforms(q1)
            moving = [G for G in bodies if id(G) in solid and not (np.allclose(T[id(G)][0], np.eye(3), atol=1e-7) and np.allclose(T[id(G)][1], 0, atol=1e-5))]
            pairs = []
            if limit:
                for A in moving:
                    P = solid[id(A)]
                    P = P[rng.permutation(len(P))[:2500]]
                    for B in bodies:
                        if B is A or id(B) not in solid or (B in moving and id(B) < id(A)):
                            continue
                        near = P[trees[id(B)].query(P, distance_upper_bound=0.09)[0] > 0.089]    # not already touching
                        for k in (self.by_name.get(self.names[id(A)]), self.by_name.get(self.names[id(B)])):
                            if k is not None and k.type == 'hinge':      # what sits round a pivot is always close
                                d = near - k.point
                                near = near[np.linalg.norm(d - (d @ k.axis)[:, None] * k.axis, axis=1) > 0.9]
                        for l in robot.loops:
                            d = near - l['point']
                            near = near[np.linalg.norm(d - (d @ l['axis'])[:, None] * l['axis'], axis=1) > 0.9]
                        if len(near) > 10:
                            pairs.append((A, B, near))
            rows, ends = [(0.0, {k.name: 0.0 for k in self.joints})], []
            for direction in steps:
                q, end, why = {k.name: 0.0 for k in self.joints}, 0.0, None
                for v in direction:
                    q, err = self.solve({j.name: float(v)}, q)
                    if err > 0.02:
                        why = 'the linkage locks'
                        break
                    if pairs:
                        T = self.transforms(q)
                        for A, B, P in pairs:
                            (Ra, ta), (Rb, tb) = T[id(A)], T[id(B)]
                            Q = (P @ Ra.T + ta - tb) @ Rb
                            b = trees[id(B)]
                            box = np.all((Q > b.mins - 0.05) & (Q < b.maxes + 0.05), axis=1)
                            if box.sum() >= 3 and (b.query(Q[box], distance_upper_bound=0.045)[0] < 0.045).sum() >= 3:
                                why = '"%s" meets "%s"' % (A.name, B.name)
                                break
                    if why:
                        break
                    end = float(v)
                    rows.append((end, dict(q)))
                ends.append((end, why))
            rows.sort(key=lambda r: r[0])
            if j.type == 'slide':
                j.range = (0.0, float(ends[0][0]))
            elif not j.G.is_rotor:
                hi, lo = ends[0], ends[1]
                j.range = (lo[0], hi[0])
                if limit:
                    say = lambda e: '%.0f deg (%s)' % (math.degrees(e[0]), e[1] or 'nothing in the way')
                    self.notes.append('"%s" can swing from %s to %s by its shapes. The CAD shows no stops: check it.' % (j.G.name, say(lo), say(hi)))
            self.tables.append({'joint': j.name, 'label': j.G.name, 'type': j.type, 'spins': j.G.is_rotor,
                                'rows': rows if len(rows) < 60 else rows[::max(1, len(rows) // 45)] + [rows[-1]]})
        for j in self.joints:                           # set by hand, on a joint that follows another
            want = (fixed.get(j.G.name) or {}).get('range')
            if want and j.range is None and not j.G.is_rotor:
                j.range = tuple(want) if j.type == 'slide' else (math.radians(want[0]), math.radians(want[1]))
        for st in self.stages:
            for k in st:
                k.range = st[0].range


# ---------------------------------------------------------------------------------------------------------------
# Collision shapes

def shapes_of(model):
    """[(name, body group (or a bending part's body name), 'mesh' or 'cylinder' or 'box', data, class)]"""
    robot, units = model.robot, model.robot.units
    out, used = [], {}

    def name(u):
        n = slug(recognise.tidy(u.name))[:40]
        used[n] = used.get(n, 0) + 1
        return n if used[n] == 1 else '%s_%d' % (n, used[n])
    model.bends, model.slices = {}, []
    # At most 64 slices or so on a robot with many wheels, so that its runs stay quick
    wide = sum(units[i].s1 - units[i].s0 for G in robot.groups if id(G) not in model.in_train for i in G.members if units[i].kind == 'wheel')
    thick = max(v4.WHEEL_SLICE, wide / 64)
    for G in robot.groups:
        if id(G) in model.in_train:
            continue
        H = model.body_of(G)
        for i in G.members:
            u = units[i]
            size = np.sort(u.hi - u.lo)
            bend = bend_of(units, G, i) if SOFT.search(u.name) and u.kind in TOUCHES else None
            if bend:
                n = name(u)
                bend.update(name=n + '_bend', body=H)
                model.bends[i] = bend
                b = bend['mass']
                model.mass[id(H)] = model.mass[id(H)] + Body(-b.m, b.c, -b.I)
                for part, key in ((n, 'root'), (n + '_bend', 'free')):
                    out.append((part, H if key == 'root' else bend['name'], 'box', (bend[key].mean(0), bend['frame'], np.ptp(bend[key] @ bend['frame'].T, axis=0) / 2), 'soft'))
                continue
            if u.kind == 'wheel':
                # In slices that squash one by one, each a body on springs (build-robot.py, wheel_slices())
                n, s0, s1 = name(u), u.s0 + 0.01, u.s1 - 0.01
                light = min(1.0, 0.6 * u.body.m / max(v4.WHEEL_KG * (s1 - s0) * u.r ** 2, 1e-9))     # not heavier than the wheel
                for k, (a, b) in enumerate(v4.wheel_slices(s0, s1, thick)):
                    s, sm = '%s_%d' % (n, k + 1), v4.slice_mass(u.c + (a + b) / 2 * u.u, u.u, b - a, u.r)
                    sm = Body(sm.m * light, sm.c, sm.I * light)
                    model.mass[id(H)] = model.mass[id(H)] + Body(-sm.m, sm.c, -sm.I)
                    model.slices.append((H, s, sm, u.u, u.r))
                    out.append((s, s, 'cylinder', (u.c + a * u.u, u.c + b * u.u, u.r), 'roller'))
                continue
            if u.kind == 'standoff' or u.kind == 'shaft':
                if size[2] < 3.5 or (u.kind == 'shaft' and G.is_rotor):
                    continue
            elif u.kind not in TOUCHES:
                continue
            if size[2] < 0.7:
                continue
            kind = 'soft' if SOFT.search(u.name) else 'frame'
            pieces = [u.P]
            if u.kind in ('plate', 'other', 'barrel'):
                pieces = convex_pieces(u, robot)
            n = name(u)
            for k, P in enumerate(pieces):
                try:
                    V, F = v4.hull_of(P)
                except Exception:                       # flat: give it a little thickness
                    V, F = v4.hull_of(np.vstack([P + d for d in np.vstack([np.eye(3), -np.eye(3)]) * 0.01]))
                out.append((n if len(pieces) == 1 else '%s_part%d' % (n, k + 1), H, 'mesh', (V, F), kind))
    return out


# ESTIMATE: what V4's hand-made model uses for a rubber flap 0.636 in wide, 0.079 thick and 0.995 long past its bolts
# (0.05 N m per radian); any other size bends as a strip does, by width x thickness^3 / length
BEND_STIFF, BEND_SIZE = 77.5, 0.6356 * 0.0788 ** 3 / 0.995


def bend_of(units, G, i):
    """A thin rubber part bolted to stiff ones: its root, and its free end on a sprung hinge where it leaves them."""
    u = units[i]
    c = u.P.mean(0)
    A = np.linalg.svd(u.P - c, full_matrices=False)[2]
    # In its plane, along its edges: the turn that makes the smallest rectangle
    flat = (u.P - c) @ A[:2].T
    turns = np.radians(np.arange(0, 90, 0.5))
    box = lambda t: np.ptp(flat @ np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]]), axis=0).prod()
    t = min(turns, key=box)
    a, b = math.cos(t) * A[0] + math.sin(t) * A[1], -math.sin(t) * A[0] + math.cos(t) * A[1]
    F = np.array([a, b, np.cross(a, b)])
    Q = (u.P - c) @ F.T
    lo, hi = Q.min(0), Q.max(0)
    thick = hi[2] - lo[2]
    if thick > 0.2 or (hi - lo)[:2].min() < 0.3:
        return None
    clamps = []                                         # what it is bolted to, in its own frame
    for k in G.members:
        v = units[k]
        if k == i or SOFT.search(v.name) or v.kind not in ('channel', 'angle', 'plate', 'other', 'rod', 'gear', 'wheel'):
            continue
        W = (v.P - c) @ F.T
        l, h = W.min(0), W.max(0)
        if np.all(l < hi + [-0.05, -0.05, 0.06]) and np.all(h > lo - [-0.05, -0.05, 0.06]):
            clamps.append((l, h))
    if not clamps:
        return None
    l, h = np.min([x[0] for x in clamps], 0), np.max([x[1] for x in clamps], 0)
    length, k, way = max((hi[0] - h[0], 0, 1), (l[0] - lo[0], 0, -1), (hi[1] - h[1], 1, 1), (l[1] - lo[1], 1, -1))
    if length < 0.3 or length > (hi - lo)[k] - 0.05:
        return None
    fold = h[k] if way > 0 else l[k]
    width = (hi - lo)[1 - k]
    corners = lambda f0, f1: np.array([[*(np.array([x, y]) if k == 0 else np.array([y, x])), z] for x in (f0, f1) for y in (lo[1 - k], hi[1 - k]) for z in (lo[2], hi[2])]) @ F + c
    end = hi[k] if way > 0 else lo[k]
    mid = np.zeros(3)
    mid[k], mid[1 - k], mid[2] = fold, (lo[1 - k] + hi[1 - k]) / 2, (lo[2] + hi[2]) / 2
    free = corners(fold, end)
    m = u.body.m * length / (hi - lo)[k]
    size = np.zeros(3)
    size[k], size[1 - k], size[2] = length, width, thick
    I = F.T @ np.diag(m / 12 * ((size ** 2).sum() - size ** 2)) @ F
    return {'point': mid @ F + c, 'axis': F[1 - k], 'out': way * F[k], 'root': corners(lo[k] if way > 0 else hi[k], fold), 'free': free, 'frame': F,
            'mass': Body(m, free.mean(0), I), 'stiffness': BEND_STIFF * width * thick ** 3 / length / BEND_SIZE}


def convex_pieces(u, robot):
    """A part as convex pieces: itself, or cut up if its hull would fill a notch or bend it really has."""
    try:
        V, F = v4.hull_of(u.P)
    except Exception:
        return [u.P]
    T = V[F]
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    rng = np.random.default_rng(3)
    f = rng.choice(len(F), 600, p=area / area.sum())
    a, b = np.sqrt(rng.random(600)), rng.random(600)
    Q = (1 - a)[:, None] * T[f, 0] + (a * (1 - b))[:, None] * T[f, 1] + (a * b)[:, None] * T[f, 2]
    gap = cKDTree(u.P).query(Q)[0]
    if (gap > 0.5).mean() < 0.08:
        return [u.P]
    import coacd
    import fast_simplification
    Vs, Fs, n = [], [], 0
    for k in u.parts:
        p = robot.parts[k]
        m = robot.meshes[p.mesh]
        X = robot.X @ p.X
        P, G = meshcut.weld(m.V, m.F)
        if len(G) > 3000:
            P, G = fast_simplification.simplify(P.astype(np.float32), G.astype(np.int32), target_reduction=1 - 3000 / len(G))
        Vs.append(np.asarray(P, float) @ X[:3, :3].T + X[:3, 3])
        Fs.append(np.asarray(G, np.int64) + n)
        n += len(P)
    coacd.set_log_level('error')
    try:
        parts = coacd.run_coacd(coacd.Mesh(np.vstack(Vs), np.vstack(Fs)), threshold=0.1, max_convex_hull=8, seed=1)
        return [np.asarray(P, float) for P, _ in parts if len(P) > 3] or [u.P]
    except Exception:
        return [u.P]


# ---------------------------------------------------------------------------------------------------------------
# Writing it

num = lambda v, d=4: ('%.*f' % (d, float(v))).rstrip('0').rstrip('.') if abs(float(v)) > 0.5 * 10 ** -d else '0'
vec = lambda v, d=4: ' '.join(num(x, d) for x in v)


def inertial(b):
    I = b.I + 1e-6 * np.eye(3)
    s = lambda v: '%.6g' % v
    return '<inertial pos="%s" mass="%.6g" fullinertia="%s"/>' % (vec(b.c), max(b.m, 1e-4), ' '.join(
        s(v) for v in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])))


def write_xml(folder, model, shapes, source):
    robot = model.robot
    mesh_dir = os.path.join(folder, 'meshes')
    os.makedirs(mesh_dir, exist_ok=True)
    for old in os.listdir(mesh_dir):
        if old.endswith('.stl'):
            os.remove(os.path.join(mesh_dir, old))
    rel = os.path.relpath(mesh_dir, os.path.join(HERE, '..', 'model', 'meshes'))
    assets, geoms = [], {}
    for name, G, kind, data, cls in shapes:
        if kind == 'mesh':
            v4.write_stl(os.path.join(mesh_dir, name + '.stl'), *data)
            assets.append('    <mesh name="r_%s" file="%s/%s.stl" maxhullvert="40"/>' % (name, rel, name))
            g = '<geom name="r_%s" class="r_%s" type="mesh" mesh="r_%s"/>' % (name, cls, name)
        elif kind == 'box':
            at, F, half = data
            g = '<geom name="r_%s" class="r_%s" type="box" pos="%s" xyaxes="%s %s" size="%s"/>' % (name, cls, vec(at), vec(F[0], 6), vec(F[1], 6), vec(half))
        else:
            a, b, r = data
            g = '<geom name="r_%s" class="r_%s" type="cylinder" fromto="%s %s" size="%s"/>' % (name, cls, vec(a), vec(b), num(r))
        geoms.setdefault(G if isinstance(G, str) else id(G), []).append(g)
    lines = []

    def body(G, pad):
        n = model.names[id(G)]
        if G is robot.root:
            lines.append(pad + '<body name="robot" sleep="never">')
            lines.append(pad + '  <freejoint name="robot"/>')
            for w in robot.wheels:
                lines.append(pad + '  <geom name="w_%s" class="r_drive" size="%s" pos="%s"/>' % (slug(w['body'].name), num(w['r']), vec((w['at'][0], w['at'][1], w['r']))))
        else:
            j = model.by_name[n]
            lines.append(pad + '<body name="%s">' % n)
            limit = ''
            if j.range is not None:
                a = j.range if j.type == 'slide' else [math.degrees(v) for v in j.range]
                limit = ' range="%s" solreflimit="%s"' % (vec(a, 2), STOP)
            at = '' if j.type == 'slide' else ' pos="%s"' % vec(j.point)
            damping = v4.LIFT_DAMPING if j.type == 'slide' else v4.SPIN_DAMPING
            lines.append(pad + '  <joint name="%s" type="%s"%s axis="%s"%s frictionloss="%s" damping="%s" armature="%s"/>' % (
                n, j.type, at, vec(j.axis, 6), limit, num(j.friction, 3), num(damping), num(max(j.armature, 0.002), 5)))
        lines.append(pad + '  ' + inertial(model.mass[id(G)]))
        lines.extend(pad + '  ' + g for g in geoms.get(id(G), []))
        for b in model.bends.values():
            if b['body'] is G:
                lines.append(pad + '  <body name="%s">' % b['name'])
                lines.append(pad + '    <joint name="%s" type="hinge" pos="%s" axis="%s" range="-150 150" stiffness="%s" damping="%s" armature="0.002"/>' % (
                    b['name'], vec(b['point']), vec(b['axis'], 6), num(b['stiffness'], 2), num(max(0.1 * b['stiffness'] / BEND_STIFF, 0.02))))
                lines.append(pad + '    ' + inertial(b['mass']))
                lines.extend(pad + '    ' + g for g in geoms.get(b['name'], []))
                lines.append(pad + '  </body>')
        lines.extend(pad + '  ' + v4.slice_body(s, sm, u, r, geoms[s][0]) for H, s, sm, u, r in model.slices if H is G)
        for j in model.joints:
            if model.body_of(j.G.parent) is G:
                body(j.G, pad + '  ')
        lines.append(pad + '</body>')
    body(robot.root, '    ')

    tendons, equal, acts = [], [], []
    fixed = lambda name, e, extra='': '    <fixed name="%s"%s>%s</fixed>' % (name, extra, ''.join('<joint joint="%s" coef="%.8g"/>' % kv for kv in e.items()))
    for n, e in enumerate(model.couplings):
        js = list(e)
        if len(js) == 2:                                # the bigger-coefficient joint follows the other
            a, b = sorted(js, key=lambda k: -abs(e[k]))
            equal.append('    <joint name="gear%d" joint1="%s" joint2="%s" polycoef="0 %.8g 0 0 0" solref="%s" solimp="%s"/>' % (n + 1, a, b, -e[b] / e[a], STOP, v4.GEAR_SOLIMP))
        else:
            # Three joints or more (a chain along an arm that swings): a tendon held at 0. As two limits with a hair of
            # slack between them, since MuJoCo's tendon equalities don't work with sleeping field pieces
            tendons.append(fixed('gear%d' % (n + 1), e, ' limited="true" range="-0.001 0.001" solreflimit="%s" solimplimit="%s"' % (STOP, v4.GEAR_SOLIMP)))
    for n, l in enumerate(robot.loops):
        a, b = (model.names[id(model.body_of(l[k]))] for k in 'ab')
        equal.append('    <connect name="pin%d" body1="%s" body2="%s" anchor="%s" solref="%s"/>' % (n + 1, a, b, vec(l['point']), STOP))
    for n, e in enumerate(model.drags):
        tendons.append(fixed('drag%d' % (n + 1), e, ' frictionloss="%s"' % num(SHAFT_DRAG)))
    for n, (s, st) in enumerate(zip(robot.strings, model.stages)):
        for j in st[1:]:
            equal.append('    <joint name="cascade_%s" joint1="%s" joint2="%s" polycoef="0 1 0 0 0" solref="%s"/>' % (j.name, j.name, st[0].name, STOP))
        e = {st[0].name: 1.0}
        for j, k in model.expr[id(s['winch'])].items():
            e[j] = -k * model.spool() * s.get('up', 1.0)
        tendons.append(fixed('string%d' % (n + 1), e, ' limited="true" range="0 1000" solreflimit="%s"' % STOP))
    for n, e in enumerate(model.ratchets):
        tendons.append(fixed('ratchet%d' % (n + 1), e['terms'], ' limited="true" range="-1e6 0" solreflimit="%s" damping="%s"' % (STOP, num(v4.PAWL_DAMPING))))
    for j in sorted({k for m in robot.motors for k in model.expr.get(id(m['body']), {})}):
        acts.append('    <general name="act_%s" joint="%s" gainprm="1" biastype="affine" biasprm="0 0 0" forcelimited="true" forcerange="-1 1"/>' % (j, j))

    xml = '''<!-- Written by sim3d/tools/build_any.py from %s. Do not edit by hand: correct it in the app (sh sim3d/app.sh) or in
     fixes.json, and it is built again. Inches, kilograms, seconds; angles in degrees. The robot's frame: x right, y
     forward, z up; (0, 0, 0) on the floor under the middle of the drive wheels. With every joint at 0 it is the CAD's
     pose, and every body's frame is the robot's. sim3d/model/robot.xml explains the collision classes and stops.
     %.3f kg in all, centre of mass (%s). -->
<mujoco model="robot">
  <default>
    <default class="r_frame"><geom contype="2" conaffinity="5" group="2" friction="0.3" solref="%s" rgba=".7 .7 .72 1"/></default>
    <default class="r_roller"><geom contype="2" conaffinity="5" group="2" friction="%s" condim="3" priority="2" solref="%s" rgba=".85 .85 .85 1"/></default>
    <default class="r_soft"><geom contype="2" conaffinity="5" group="2" friction="1.0" condim="3" priority="2" rgba=".3 .3 .3 1"/></default>
    <default class="r_drive"><geom type="sphere" contype="32" conaffinity="16" condim="1" priority="3" group="2" rgba=".1 .1 .1 1"/></default>
  </default>
  <asset>
%s
  </asset>
  <worldbody>
%s
  </worldbody>
  <tendon>
%s
  </tendon>
  <equality>
%s
  </equality>
  <actuator>
%s
  </actuator>
</mujoco>
''' % (source.replace('--', '- -'), model.total.m, vec(model.total.c, 2), STOP, num(v4.WHEEL_GRIP), STOP, '\n'.join(assets), '\n'.join(lines), '\n'.join(tendons), '\n'.join(equal), '\n'.join(acts))
    for tag in ('tendon', 'equality', 'actuator', 'asset'):
        xml = xml.replace('  <%s>\n\n  </%s>\n' % (tag, tag), '')
    open(os.path.join(folder, 'robot.xml'), 'w').write(xml)
    base = os.path.relpath(os.path.join(HERE, '..', 'model'), folder)
    world = open(os.path.join(HERE, '..', 'model', 'world.xml')).read()
    world = world[world.index('<mujoco'):]
    world = world.replace('meshdir="meshes"', 'meshdir="%s/meshes" balanceinertia="true"' % base)
    world = re.sub(r'(<compiler[^>]*/>)', r'\1\n  <size memory="256M"/>', world, count=1)     # room for a robot with many touching parts
    world = world.replace('file="field.xml"', 'file="%s/field.xml"' % base).replace('file="pieces.xml"', 'file="%s/pieces.xml"' % base)
    open(os.path.join(folder, 'world.xml'), 'w').write('<!-- The field (sim3d/model) with this robot. Written by sim3d/tools/build_any.py. -->\n' + world)


def find_ratchets(model):
    """Each one-way coupling as a tendon the engine moves the limit of: what it drives can run ahead of it, never behind."""
    robot = model.robot
    model.ratchets = []
    winch = robot.strings[0] if robot.strings else None
    up = {}
    if winch:
        up = {j: k * winch.get('up', 1.0) for j, k in model.expr[id(winch['winch'])].items()}
    for l in robot.links:
        if l['type'] != 'ratchet':
            continue
        S, C = l['a'], l['b']
        if id(S) not in model.expr or id(C) not in model.expr:
            continue
        same = float(np.sign(S.joint['axis'] @ C.joint['axis']))
        c = {j: same * k for j, k in model.expr[id(C)].items()}
        lift = sum(k * up.get(j, 0.0) for j, k in c.items())
        way = 1.0 if lift >= 0 else -1.0
        if (model.fixes.get('ratchets') or {}).get(C.name) == 'other way':
            way = -way
        e = {j: way * k for j, k in model.expr[id(S)].items()}
        for j, k in c.items():
            e[j] = e.get(j, 0.0) - way * k
        model.ratchets.append({'terms': e, 'clicks': l['clicks'], 'way': way, 'shaft': S, 'driven': C})


def write_mechanisms(folder, model):
    """The engine's list (sim3d/engine3d.cpp loadMechanisms() reads it). Names have no spaces."""
    robot, fixes = model.robot, model.fixes
    out = ['# What moves on this robot, for sim3d/engine3d.cpp. Written by sim3d/tools/build_any.py from its CAD.',
           '# train NAME SIDE INERTIA(kg in^2, at the wheels)', '# wheel GEOM TRAIN RADIUS SIDE_GRIP(omni = its rollers, or full)',
           '# motor ID WATTS drive|joint TRAIN|JOINT TURNS(+ = with the V5 motor\'s own +, per turn of the train or radian of the joint)',
           '# channel NAME (JOINT|TRAIN:NAME COEF)...', '# ratchet TENDON CLICKS', '# lift JOINT (its stages, bottom up) and string TENDON WINCH_JOINT',
           '# start JOINT VALUE (radians or inches)', '# follow JOINT (JOINT COEF)... (what it is when the others are set by hand)', '# oneway JOINT SIGN', '# sensor X Y Z BODY (a distance sensor in the CAD)', '# arm BODY JOINT (what can close on a piece)']
    for t in model.trains:
        out.append('train %s %s %.6g' % (t['name'], t['side'], t['inertia']))
        for w in t['wheels']:
            out.append('wheel w_%s %s %.4f %s' % (slug(w['body'].name), t['name'], w['r'], 'full' if re.search('traction', w['kind'], re.I) else 'omni'))
    for m in robot.motors:
        t = model.in_train.get(id(m['body']))
        if t:
            out.append('motor %s %g drive %s %.8g' % (m['id'], m['watts'], t['name'], m['faces'] * t['ratio'][id(m['body'])]))
        else:
            for j, k in model.expr[id(m['body'])].items():
                out.append('motor %s %g joint %s %.8g' % (m['id'], m['watts'], j, m['faces'] * k))
    channels = []
    for G in robot.groups:
        n = model.names[id(G)]
        t = model.in_train.get(id(G))
        if t:
            channels.append((n, G, 'train:%s %.8g' % (t['name'], t['ratio'][id(G)])))
        elif id(G) in model.expr and n not in model.by_name:
            channels.append((n, G, ' '.join('%s %.8g' % kv for kv in model.expr[id(G)].items())))
    out += ['channel %s %s' % (n, e) for n, _, e in channels]
    out += ['ratchet ratchet%d %d' % (n + 1, r['clicks']) for n, r in enumerate(model.ratchets)]
    for n, (s, st) in enumerate(zip(robot.strings, model.stages)):
        out += ['lift %s' % j.name for j in st]
        out.append('string string%d %s' % (n + 1, next(iter(model.expr[id(s['winch'])]))))
    held = {}
    for name, f in (fixes.get('joints') or {}).items():
        j = next((j for j in model.joints if j.G.name == name), None)
        if j and f.get('start') is not None:
            held[j.name] = float(f['start']) if j.type == 'slide' else math.radians(f['start'])
        if j and f.get('one_way') in ('+', '-'):
            out.append('oneway %s %s1' % (j.name, f['one_way']))
    if held:                                            # and everything that turns with them
        out += ['start %s %.6g' % (n, v) for n, v in model.solve(held, {})[0].items() if abs(v) > 1e-5]
    motorised = {j for m in robot.motors for j in model.expr.get(id(m['body']), {})}
    follow = {}
    for e in model.couplings:                           # what a chain or gear turns when the arm it is on is moved
        j = next((j for j in e if model.by_name[j].G.is_rotor and j not in motorised and j not in follow), None)
        if j:
            follow[j] = ' '.join('%s %.8g' % (k, -v / e[j]) for k, v in e.items() if k != j)
    out += ['follow %s %s' % kv for kv in follow.items()]
    for u in robot.units:
        if u.kind == 'electronics' and re.search('distance', u.name, re.I):
            G = model.body_of(robot.group_of[[i for i, v in enumerate(robot.units) if v is u][0]])
            out.append('sensor %.3f %.3f %.3f %s' % (*((u.lo + u.hi) / 2), model.names[id(G)]))
    for j in model.joints:
        if j.type == 'hinge' and not j.G.is_rotor:
            out.append('arm %s %s' % (j.name, j.name))
    open(os.path.join(folder, 'mechanisms.txt'), 'w').write('\n'.join(out) + '\n')
    return channels


# ---------------------------------------------------------------------------------------------------------------
# The drawing

DRAW_TOL = 0.03                                         # in: how far the drawing may be from the CAD


def cut_job(job):
    """(in a worker) one shape and colour, with the fewest triangles that keep 97% of it within DRAW_TOL of the CAD's,
    and never more than `most` (a motor's or the brain's insides can't be seen anyway)"""
    key, V, F, start, most = job
    import fast_simplification
    P, G = meshcut.weld(V, F)
    if len(G) == 0:
        return key, V, F
    rng = np.random.default_rng(4)
    W = P if len(P) <= 800 else P[rng.permutation(len(P))[:800]]
    t = start
    while t < len(G):
        A, B = fast_simplification.simplify(P.astype(np.float32), G.astype(np.int32), target_reduction=1 - t / len(G))
        if len(B) >= 4 and (t >= most or np.percentile(meshcut.to_mesh(W, np.asarray(A, float), np.asarray(B, np.int64)), 97) < DRAW_TOL):
            return (key, *meshcut.split_creases(np.asarray(A, float), np.asarray(B, np.int64)))
        t *= 2
    return (key, *meshcut.split_creases(P, G))


def draw(folder, model, channels, source, cache, say):
    robot = model.robot
    keys = sorted({robot.parts[n].mesh for u in robot.units for n in u.parts})
    small = {}
    if cache and os.path.exists(cache):
        z = np.load(cache)
        small = {k: (z['v' + k], z['f' + k]) for k in (n[1:] for n in z.files if n[0] == 'v')}
    jobs = []
    for mid in keys:
        m = robot.meshes[mid]
        for c in range(len(m.colours)):
            F = m.F[m.colour_of_face == c]
            k = '%d_%d' % (mid, c)
            if k not in small and len(F):
                size = float(np.linalg.norm(m.hi - m.lo))
                jobs.append((k, m.V, F, int(np.clip(60 * size, 40, 1500)), int(max(200, 700 * size))))
    if jobs:
        say('Making the drawing (%d shapes)...' % len(jobs))
        from concurrent.futures import ProcessPoolExecutor
        jobs.sort(key=lambda j: -len(j[2]))
        with ProcessPoolExecutor(max_workers=max(1, min(4, (os.cpu_count() or 2) - 2))) as ex:
            for k, V, F in ex.map(cut_job, jobs):
                small[k] = (V, F)
        if cache:
            np.savez(cache, **{p + k: v for k, vf in small.items() for p, v in zip('vf', vf)})
    spin = {id(G): n for n, G, _ in channels}
    groups = []
    for G in robot.groups:
        Vs, Cs, Fs, n = [], [], [], 0
        for i in G.members:
            if i in model.bends:                        # its free end is drawn with the hinge it bends on
                b = model.bends[i]
                got = []
                for k in robot.units[i].parts:
                    p = robot.parts[k]
                    X, m = robot.X @ p.X, robot.meshes[p.mesh]
                    for c, colour in enumerate(m.colours):
                        if '%d_%d' % (p.mesh, c) in small:
                            V, F = small['%d_%d' % (p.mesh, c)]
                            got.append((V @ X[:3, :3].T + X[:3, 3], F, colour))
                for V, F, colour in got:
                    past = ((V[F].mean(1) - b['point']) @ b['out']) > 0
                    for sel, to in ((~past, None), (past, b['name'])):
                        if not sel.any():
                            continue
                        C = np.tile(np.array(colour, np.uint8), (len(V), 1))
                        if to is None:
                            Vs.append(V); Cs.append(C); Fs.append(F[sel] + n)
                            n += len(V)
                        else:
                            groups.append((to, {'type': 'body', 'body': to}, V, C, F[sel]))
                continue
            for k in robot.units[i].parts:
                p = robot.parts[k]
                X = robot.X @ p.X
                m = robot.meshes[p.mesh]
                for c, colour in enumerate(m.colours):
                    if '%d_%d' % (p.mesh, c) not in small:
                        continue
                    V, F = small['%d_%d' % (p.mesh, c)]
                    Vs.append(V @ X[:3, :3].T + X[:3, 3])
                    Cs.append(np.tile(np.array(colour, np.uint8), (len(V), 1)))
                    Fs.append(F + n)
                    n += len(V)
        if not Vs:
            continue
        body = model.names[id(model.body_of(G))]
        follow = {'type': 'body', 'body': body}
        if id(G) in spin:
            follow = {'type': 'spin', 'channel': spin[id(G)], 'origin': [round(float(v), 4) for v in G.joint['point']],
                      'axis': [round(float(v), 6) for v in G.joint['axis']], 'body': body}
        groups.append((model.names[id(G)], follow, np.vstack(Vs), np.vstack(Cs), np.vstack(Fs)))
    blob, meta, tris = bytearray(), [], 0
    for name, follow, V, C, F in groups:
        b0, b1 = V.min(0) - 1e-4, V.max(0) + 1e-4
        q = np.round((V - b0) / (b1 - b0) * 65535).clip(0, 65535).astype('<u2')
        entry = {'name': name, 'follow': follow, 'b0': [round(float(v), 5) for v in b0], 'b1': [round(float(v), 5) for v in b1], 'nv': len(V), 'ni': int(F.size)}
        for field, data in (('pos', q.tobytes()), ('col', C.tobytes()), ('idx', F.astype('<u4').tobytes())):
            entry[field] = len(blob)
            blob += data + b'\0' * (-len(data) % 4)
        meta.append(entry)
        tris += len(F)
    asset = {'version': 1, 'source': source, 'triangles': tris, 'groups': meta, 'data': base64.b64encode(gzip.compress(bytes(blob), 6, mtime=0)).decode()}
    open(os.path.join(folder, 'robot-render.js'), 'w').write(
        '// Written by sim3d/tools/build_any.py from the robot\'s CAD.\nwindow.ROBOT_MESH = ' + json.dumps(asset, separators=(',', ':')) + ';\n')
    return tris


def write_map(folder, model, source, channels):
    """map.json: what was worked out, in the robot's own names."""
    robot = model.robot
    r3 = lambda v: [round(float(x), 4) for x in v]
    data = {
        'source': source, 'kg': round(model.total.m, 3), 'com': r3(model.total.c), 'notes': robot.notes,
        'bodies': [{'name': G.name, 'id': model.names[id(G)], 'parts': len(G.members), 'kg': round(G.body.m, 4),
                    'parent': G.parent.name if G.parent else None, 'joint': model.names[id(G)] in model.by_name,
                    'type': G.joint['type'] if G.joint else None, 'axis': r3(G.joint['axis']) if G.joint else None,
                    'point': r3(G.joint['point']) if G.joint else None} for G in robot.groups],
        'joints': [{'name': j.name, 'label': j.G.name, 'type': j.type, 'axis': r3(j.axis), 'point': r3(j.point), 'parent': model.names[id(model.body_of(j.G.parent))],
                    'range': [round(math.degrees(v) if j.type == 'hinge' else v, 2) for v in j.range] if j.range else None, 'rotor': j.G.is_rotor} for j in model.joints],
        'channels': [{'name': n, 'body': model.names[id(model.body_of(G))], 'terms': e} for n, G, e in channels],
        'moves': [{**t, 'rows': [[round(v, 4), {k: round(x, 4) for k, x in q.items() if abs(x) > 1e-5}] for v, q in t['rows']]} for t in model.tables],
        'cad': robot.path, 'bends': [{'name': b['name'], 'body': model.names[id(b['body'])]} for b in model.bends.values()],
        'motors': [], 'wheels': [{'name': w['body'].name, 'side': w['side'], 'at': r3(w['at']), 'radius': round(w['r'], 4), 'kind': w['kind']} for w in robot.wheels],
        'ratchets': [{'name': r['driven'].name, 'shaft': r['shaft'].name, 'clicks': r['clicks']} for r in model.ratchets],
        'lifts': [{'winch': s['winch'].name, 'stages': [j.G.name for j in st], 'spool_radius': model.spool(), 'in_per_deg': round(model.spool() * math.pi / 180 * len(st), 5)}
                  for s, st in zip(robot.strings, model.stages)],
        'sensors': [{'name': recognise.tidy(u.name), 'at': r3((u.lo + u.hi) / 2)} for u in robot.units if u.kind == 'electronics' and re.search('sensor', u.name, re.I)],
        'corrected': {k: [round(a, 3), round(b, 3)] for k, (a, b) in sorted(robot.corrected.items())},
        'box': [r3(np.min([G.lo for G in robot.groups], 0)), r3(np.max([G.hi for G in robot.groups], 0))],
    }
    for m in robot.motors:
        t = model.in_train.get(id(m['body']))
        locks = next((r for r in model.ratchets if r['shaft'] is m['body'] or any(H is r['shaft'] for H, _ in m['drives'])), None)
        lock = None
        if locks:                                       # which way this motor turns to push through the ratchet
            lock = locks['way'] * next((k for H, k in m['drives'] if H is locks['shaft']), 1.0) * m['faces']
        words = [u.name for u in (robot.units[i] for i in m['body'].members) if u.kind == 'shaft'] + [m['body'].name] + [G.name for G, _ in m['drives']]
        if m['role'] == 'lift':
            words += ['lift']
        data['motors'].append({
            'id': m['id'], 'watts': m['watts'], 'role': 'drive' if t else m['role'], 'side': t['side'] if t else None, 'body': m['body'].name, 'words': words,
            'turns': m['faces'] * (t['ratio'][id(m['body'])] if t else 1.0), 'guessed': m['unit'] is None, 'locks': lock, 'at': r3(m['at']),
            'joints': dict((k, m['faces'] * v) for k, v in model.expr[id(m['body'])].items()) if not t else {},
            'moves': [G.name for G, _ in m['drives'] if G is not m['body'] and model.touches(G)] or [m['body'].name]})
    json.dump(data, open(os.path.join(folder, 'map.json'), 'w'), indent=1)
    return data


def build(cad, folder, fixes=None, say=print):
    """CAD file -> robot folder. Returns map.json's contents."""
    import cadread
    fixes = fixes or {}
    robot = recognise.read(cad, fixes, say)
    robot.path = os.path.abspath(cad)
    say('Working out how far things can move...')
    model = Model(robot, fixes)
    find_ratchets(model)
    model.sweep()
    say('Making the collision shapes...')
    shapes = shapes_of(model)
    os.makedirs(folder, exist_ok=True)
    source = os.path.basename(cad)
    write_xml(folder, model, shapes, source)
    channels = write_mechanisms(folder, model)
    cache = os.path.join(cadread.CACHE, 'draw-%s-%g.npz' % (cadread.sha(cad), DRAW_TOL))
    os.makedirs(cadread.CACHE, exist_ok=True)
    tris = draw(folder, model, channels, source, cache, say)
    data = write_map(folder, model, source, channels)
    say('Built %s: %d moving bodies, %d motors, %d collision shapes, %d triangles, %.2f kg' % (
        os.path.relpath(folder), len(model.joints), len(robot.motors), len(shapes), tris, model.total.m))
    return data


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('cad')
    ap.add_argument('--name', help='the robot\'s name (default: the file\'s)')
    args = ap.parse_args()
    if not os.path.exists(args.cad):
        sys.exit('No file %s' % args.cad)
    name = slug(args.name or os.path.splitext(os.path.basename(args.cad))[0])
    folder = os.path.join(ROBOTS, name)
    path = os.path.join(folder, 'fixes.json')
    fixes = json.load(open(path)) if os.path.exists(path) else {}
    data = build(args.cad, folder, fixes)
    print('\nTo check:')
    for n in data['notes']:
        print('  - ' + n)
    print('\nNext:  sh sim3d/run-any.sh %s "Auton Name" --start X,Y,HEADING' % name)


if __name__ == '__main__':
    main()
