"""Works out a robot's mechanisms from its CAD alone, for sim3d/tools/build-any.py: which parts are fixed together,
which turn or slide, about which axis, what drives what and by what ratio.

A STEP file has no joints. What it has is every part, by name, in its place, and robots are put together in ways that
show what can move. The rules, in the order they are used (each is a function below):

  kinds     What each part is, from its name (VEX's part names, in Fusion or SolidWorks libraries), with a gear's or
            sprocket's teeth and a motor's watts. Bought assemblies (a motor, an omni wheel) count as one part.
  frame     The drive wheels stand on the floor: their axles say which way is right, their lowest points where the
            floor is, their middle where the robot's centre is.
  fixed     A screw fixes together everything it passes through. A square shaft turns with every gear, sprocket, wheel
            and collar on it, unless that has a round insert (then it turns freely on the shaft). A screw through the
            middle of a gear or wheel is an axle, not a fastener.
  turning   A shaft turns in its bearings. A frame that hangs on a shaft by its bearings, and is fixed to nothing
            else, swings about it. A gear bolted to a frame turns it.
  sliding   Channels of two frames that lie side by side, with nothing fixing one to the other, slide along each other.
  drives    Gears whose teeth meet (their centres are (T1 + T2) / 48 in apart), sprockets with a chain round them (or
            in line with each other, if the chain isn't drawn), and motors on the end of a shaft.

Everything else is fixed: a part moves only if there is a reason in the CAD for it to move. What was guessed, and
what the CAD can't say (which way a string winds, a spool's size), is listed in the map's "notes" for the person to
check in the app.

Units: inches, kilograms, degrees in the map. The robot's frame: x right, y forward, z up, (0, 0, 0) on the floor
under the middle of the drive wheels."""
import json
import math
import re

import numpy as np
from scipy.spatial import cKDTree

SAMPLE = 0.05                   # in: how close together the points on each part's surface are
TOUCH = 0.05                    # in: parts nearer than this touch (the points' spacing is most of it)
DP = 24.0                       # VEX's gears are all 24 teeth per inch of pitch diameter
SPROCKET_PITCH = {'6P': 0.25, '3P': 0.1475, 'HS': 0.385}  # chain link length, in
IN3_M3 = 1.6387064e-5
UP = np.array([0.0, 0.0, 1.0])

# ---------------------------------------------------------------------------------------------------------------
# Kinds

NOT_ON_ROBOT = re.compile(r'not on (the )?robot|\bparked\b|\bspare\b', re.I)
FIELD_PIECE = re.compile(r'^((red|blue|yellow|clear|black|alliance|neutral)\b.*\b(pin|cup|goal|ball|ring|block|stake|triball)s?'
                         r'|cups?|pins?|goals?|triball|field|game (element|object|piece)s?|override field.*)( ?\(?\d*\)?)?$', re.I)
FIELD_PART = re.compile(r'276-9250')                    # Override's field and game pieces

TEETH = re.compile(r'(\d+)\s*-?\s*(?:T\b|Tooth|Teeth)', re.I)

# Bought assemblies that count as one part
BOUGHT = [
    ('motor', re.compile(r'\bV5 (Smart )?Motor\b|Smart Motor|\bMotor\b[^:]*\b(11|5\.5) ?W|276-484[02]\b', re.I)),
    ('electronics', re.compile(r'\bV5 (Robot )?Brain\b|\bV5 (Robot )?Battery\b|\bBattery Clip|\bV5 (Robot )?Radio\b|\bInertial Sensor'
                               r'|\bDistance Sensor(?!s)|\bRotation Sensor|\bOptical Sensor|\bGPS Sensor|\b(AI )?Vision Sensor'
                               r'|\bLimit Switch|\bPotentiometer|\bSolenoid', re.I)),
    ('wheel', re.compile(r'\bomni\b|\bmecanum\b|\bflex ?wheel|\bwheel\b|\btraction\b|\bintake roller\b', re.I)),
    ('sprocket', re.compile(r'\bsprocket', re.I)),
    ('gear', re.compile(r'\bgears?\b|\bpinion\b', re.I)),
]
NOT_A_WHEEL = re.compile(r'\bjoint|\bassembl|\bassy|\bside\b|\bdrive|\bmount|\bscrew|\bgear|\bshaft|\bbearing|\bspacer|\bguard|\bcover|\barm\b', re.I)
NOT_A_GEAR = re.compile(r'\bguard|\bbox\b|\bplate\b|\bcover|\bassembl|\bmount|\bshield', re.I)

LEAF = [
    ('chain', re.compile(r'\bchain\b|\btank tread\b', re.I)),
    ('collar', re.compile(r'\bcollar', re.I)),
    ('bearing', re.compile(r'\bbearing|\bpillow', re.I)),
    ('spacer', re.compile(r'\bspacer|\bbushing|\bstand-?in', re.I)),
    ('washer', re.compile(r'\bwasher|\bretainer', re.I)),
    ('insert', re.compile(r'\binsert\b|\bversa ?hex|\badapter', re.I)),
    ('nut', re.compile(r'\bnuts?\b|\bnylock|\bkeps', re.I)),
    ('standoff', re.compile(r'\bstand-?off|\bcoupler', re.I)),
    ('screw', re.compile(r'\bscrew|\bbolt\b|\btorx\b|\b8-32\b', re.I)),
    ('shaft', re.compile(r'\bshaft\b|\baxle\b(?!.*gusset)', re.I)),
    ('rod', re.compile(r'\b(cylinder|piston|pneumatic).*\brod\b|\brod\b.*(cylinder|piston)', re.I)),
    ('barrel', re.compile(r'\b(cylinder|piston|pneumatic).*\b(barrel|body|housing)\b', re.I)),
    ('channel', re.compile(r'\bc-?chan|\bchannel\b|\bu-?chan|\blinear slide|\brail\b', re.I)),
    ('angle', re.compile(r'\bangle\b|\bflat bar\b|\bbar\b|\bgusset|\bbracket', re.I)),
    ('plate', re.compile(r'\bplate|\bpolycarb|\blexan|\bacetal|\bdelrin|\bsheet', re.I)),
]
FREE_INSERT = re.compile(r'\bround\b|\bbronze\b|\bfree', re.I)
STRUCTURE = {'channel', 'angle', 'plate', 'other', 'barrel'}
ROUND = {'gear', 'sprocket', 'wheel'}                   # what turns with, or on, an axle


def base(name):
    return re.sub(r':\d+$', '', name)


def leaf_kind(name):
    m = TEETH.search(name)
    if m and re.search(r'sprocket', name, re.I):
        return 'sprocket'
    if m and re.search(r'gear|pinion', name, re.I) and not NOT_A_GEAR.search(name):
        return 'gear'
    for kind, pattern in LEAF:
        if pattern.search(name):
            return kind
    return None


class Unit:
    """One part as the rules see it: a CAD part, or a whole bought assembly."""

    def __init__(self, key, kind):
        self.key, self.kind, self.parts = key, kind, []
        self.name = base(key[-1])
        self.teeth = self.pitch = self.watts = None
        self.free = False                               # turns freely on its shaft (a round insert)


def bought_kind(path, below):
    """The kind of the assembly `path` ends in, if it is one bought thing. below: the leaf names inside it."""
    name = base(path[-1])
    for kind, pattern in BOUGHT:
        if not pattern.search(name):
            continue
        if kind == 'motor' and re.search(r'\bshaft\b|\bmount|\bscrew|\bgear\b|\bcap\b.*\bscrew', name, re.I):
            continue
        if kind == 'wheel' and NOT_A_WHEEL.search(name):
            continue
        if kind in ('gear', 'sprocket'):
            if NOT_A_GEAR.search(name) or not any(TEETH.search(n) for n in [name] + below):
                continue
        if kind in ROUND and any(leaf_kind(n) in ('screw', 'nut', 'shaft', 'channel', 'collar') for n in below):
            continue                                    # an assembly someone built, not one bought part
        return kind
    return None


def make_units(parts):
    """The parts as units, what isn't on the robot, and names nothing here knows."""
    below = {}
    for p in parts:
        for i in range(1, len(p.path) + 1):
            below.setdefault(tuple(p.path[:i]), []).append(p.component)
    units, left_out, unknown = {}, [], {}
    for n, p in enumerate(parts):
        names = [base(s) for s in p.path]
        if any(NOT_ON_ROBOT.search(s) for s in names) or FIELD_PIECE.match(names[0]) or any(FIELD_PART.search(s) for s in names + [p.component]):
            left_out.append(n)
            continue
        key, kind = None, None
        for i in range(1, len(p.path) + 1):
            kind = bought_kind(p.path[:i], below[tuple(p.path[:i])])
            if kind:
                key = tuple(p.path[:i])
                break
        if not key:
            key = tuple(p.path)
            kind = leaf_kind(p.component) or leaf_kind(names[-1])
            if not kind:
                kind = 'other'
                unknown[p.component] = unknown.get(p.component, 0) + 1
            key = key + ('#%d' % n,) if key in units else key
        u = units.get(key)
        if not u:
            u = units[key] = Unit(key, kind)
        u.parts.append(n)
    out = list(units.values())
    for u in out:
        text = ' '.join([base(s) for s in u.key] + [parts[n].component for n in u.parts])
        if u.kind in ('gear', 'sprocket'):
            m = TEETH.search(u.name) or TEETH.search(text)
            u.teeth = int(m.group(1)) if m else None
        if u.kind in ('sprocket', 'chain'):
            u.pitch = '6P' if re.search(r'\b6P\b', text) else '3P' if re.search(r'\b3P\b|\bLS\b', text) else 'HS'
        if u.kind == 'motor':
            u.watts = 5.5 if re.search(r'5\.5|276-4842', text) else 11
        if u.kind in ROUND:
            inside = [parts[n].component for n in u.parts]
            u.free = (bool(FREE_INSERT.search(u.name) and re.search('insert', u.name, re.I)) or
                      any(FREE_INSERT.search(s) and re.search('insert', s, re.I) for s in inside))
        if u.kind == 'insert':
            u.free = bool(FREE_INSERT.search(u.name))
    return out, left_out, unknown


# ---------------------------------------------------------------------------------------------------------------
# Weights. A CAD file's materials are often wrong for VEX's plastic parts (Fusion's VEX library makes most of them
# steel), so parts whose real material or weight is known get that. kg and kg/m^3; sources in build-robot.py's
# "Masses" (VEX's knowledge base and product pages, handbooks); ESTIMATE where marked there

KNOWN_KG = [                                            # whole bought things
    ('motor', None, {11: 0.155, 5.5: 0.114}),
    ('electronics', re.compile(r'battery(?! clip)', re.I), 0.350),
    ('electronics', re.compile(r'brain', re.I), 0.285),
    ('other', re.compile(r'reservoir|air tank', re.I), 0.150),
]
METAL = re.compile(r'\b(steel|metal|iron|alumin(i)?um|brass)\b', re.I)
PLASTIC = [                                             # (kind, name, density): only ever makes a part lighter
    ('wheel', re.compile(r'flex', re.I), 1150), ('wheel', None, 1200),
    ('gear', None, 1420), ('sprocket', None, 1420), ('chain', None, 1420), ('bearing', None, 1420),
    ('insert', re.compile(r'^(?!.*bronze)', re.I), 1200), ('washer', re.compile(r'retainer|nylon|plastic|teflon', re.I), 1420),
    ('spacer', None, 1140), ('electronics', None, 1200),
    (None, re.compile(r'polycarb|lexan', re.I), 1200), (None, re.compile(r'\b(plastic|nylon|delrin|acetal|abs|pla)\b', re.I), 1300),
    (None, re.compile(r'rubber|silicone|\bflaps?\b(?!er)|anti.?slip|\bband\b', re.I), 1200),
]
DENSITY = {'channel': 2700, 'angle': 2700, 'plate': 1200, 'standoff': 2700, 'other': 1200, 'spacer': 1140, 'screw': 7850, 'nut': 7850,
           'washer': 7850, 'shaft': 7850, 'collar': 7850, 'motor': 1000, 'electronics': 1000, 'insert': 1200, 'rod': 7850, 'barrel': 2700}


def weigh(units, parts, meshes):
    """Gives every part its kg (p.kg). Returns what was corrected: {name: (CAD kg, used kg)}"""
    changed = {}
    for u in units:
        text = ' '.join([u.name] + [parts[n].component for n in u.parts])
        cad = used = 0.0
        for n in u.parts:
            p = parts[n]
            cm3 = meshes[p.mesh].volume * IN3_M3
            rho = p.density or DENSITY.get(u.kind, 1420)
            name = u.name + ' ' + p.component
            for kind, pattern, light in PLASTIC:
                if (kind is None or kind == u.kind) and (pattern is None or pattern.search(name)) and rho > light:
                    small = u.kind in ('gear', 'sprocket') and (u.teeth or 99) <= 12
                    if not METAL.search(name) and not small:
                        rho = light
                    break
            p.kg = cm3 * rho
            cad += cm3 * (p.density or rho)
            used += p.kg
        for kind, pattern, kg in KNOWN_KG:
            if u.kind == kind and (pattern is None or pattern.search(text)):
                kg = kg[u.watts] if isinstance(kg, dict) else kg
                for n in u.parts:
                    parts[n].kg *= kg / max(used, 1e-9)
                used = kg
                break
        if abs(used - cad) > 0.005:
            a, b = changed.get(tidy(u.name), (0.0, 0.0))
            changed[tidy(u.name)] = (a + cad, b + used)
    return changed


# ---------------------------------------------------------------------------------------------------------------
# Shapes: points on each part, its box, its axis, its mass

def sample(mesh, rng):
    """Points on a mesh about SAMPLE apart: its corners and random points on its faces, thinned to a grid."""
    n = int(mesh.area / SAMPLE ** 2 * 3) + 30
    f = rng.choice(len(mesh.F), n, p=mesh.face_area / max(mesh.face_area.sum(), 1e-12))
    a, b = np.sqrt(rng.random(n)), rng.random(n)
    T = mesh.V[mesh.F[f]]
    P = np.vstack([mesh.V, (1 - a)[:, None] * T[:, 0] + (a * (1 - b))[:, None] * T[:, 1] + (a * b)[:, None] * T[:, 2]])
    cell = np.floor(P / (SAMPLE * 0.6)).astype(np.int64)
    _, keep = np.unique(cell[:, 0] * 73856093 ^ cell[:, 1] * 19349663 ^ cell[:, 2] * 83492791, return_index=True)
    return P[keep]


class Body:
    """A mass (kg), its centre and its inertia about its centre (kg in^2)."""

    def __init__(self, m=0.0, c=(0, 0, 0), I=None):
        self.m, self.c, self.I = m, np.array(c, float), np.zeros((3, 3)) if I is None else np.array(I, float)

    def __add__(self, o):
        m = self.m + o.m
        if m <= 0:
            return Body()
        c = (self.m * self.c + o.m * o.c) / m

        def shift(b):
            d = b.c - c
            return b.I + b.m * (d @ d * np.eye(3) - np.outer(d, d))
        return Body(m, c, shift(self) + shift(o))

    def about(self, p, u):
        r = self.c - np.asarray(p, float)
        r = r - (r @ u) * u
        return float(u @ self.I @ u + self.m * (r @ r))


def round_axis(I):
    """The axis a round part's inertia is symmetric about: the odd one out of its three principal moments."""
    w, V = np.linalg.eigh(I)
    return V[:, 2] if w[1] - w[0] <= w[2] - w[1] else V[:, 0]


def shape_units(units, parts, meshes, X):
    """Each unit's points, box, mass and axis in the frame X takes the file's frame to."""
    rng = np.random.default_rng(1)
    cache = {}
    for u in units:
        clouds, body = [], Body()
        for n in u.parts:
            p = parts[n]
            m = meshes[p.mesh]
            if p.mesh not in cache:
                cache[p.mesh] = sample(m, rng)
            T = X @ p.X
            clouds.append(cache[p.mesh] @ T[:3, :3].T + T[:3, 3])
            kg = p.kg
            R = T[:3, :3]
            body = body + Body(kg, R @ m.centroid + T[:3, 3], kg / m.volume * R @ m.inertia @ R.T)
        u.P = np.vstack(clouds)
        u.lo, u.hi = u.P.min(0), u.P.max(0)
        u.body = body
        u.c = body.c
        u.u = round_axis(body.I)
        s = (u.P - u.c) @ u.u
        u.s0, u.s1 = float(s.min()), float(s.max())     # how far it reaches along its axis, from its centre
        u.length = u.s1 - u.s0
        rho = np.linalg.norm((u.P - u.c) - s[:, None] * u.u, axis=1)
        u.r = float(rho.max())


# ---------------------------------------------------------------------------------------------------------------
# The robot's frame

DRIVE_WHEEL = re.compile(r'\bomni\b|\bmecanum\b|\btraction\b|\banti-?static\b|\bAS\b|\bwheel\b', re.I)
FRONT_WORDS = re.compile(r'\bclaw\b|\bintake\b|\bclamp\b|\bgripper\b|\bfront\b|\bscoop\b', re.I)
BACK_WORDS = re.compile(r'\brear\b|\bback\b', re.I)


def find_frame(units, notes, flip=False):
    """The 4x4 that takes the file's frame to the robot's, and the drive wheels."""
    wheels = [u for u in units if u.kind == 'wheel' and DRIVE_WHEEL.search(u.name) and not re.search('flex', u.name, re.I)]
    if len(wheels) < 3:
        raise SystemExit('Found %d drive wheels in this CAD (parts named omni, traction, mecanum or wheel); a robot needs at '
                         'least 3. Wheels found: %s' % (len(wheels), ', '.join(u.name for u in wheels) or 'none'))
    # The drive's are the biggest set with one axle direction that all touch one plane: the floor
    best = None
    for a in wheels:
        same = [w for w in wheels if abs(w.u @ a.u) > 0.995]
        if len(same) < 3:
            continue
        C = np.array([w.c for w in same])
        for i in range(len(same)):
            for j in range(i + 1, len(same)):
                d = C[j] - C[i]
                d = d - (d @ a.u) * a.u
                if np.linalg.norm(d) < 2:
                    continue
                y = d / np.linalg.norm(d)
                z = np.cross(a.u, y)
                h = C @ z
                for sign in (1, -1):
                    floor = np.array([sign * hh - w.r for hh, w in zip(h, same)])
                    f = floor[i]
                    if abs(floor[j] - f) > 0.15:
                        continue
                    on = [w for w, fl in zip(same, floor) if abs(fl - f) < 0.15]
                    score = len(on) - 0.01 * abs(floor[i] - floor[j])
                    if best is None or score > best[0] + 1e-9:
                        best = (score, on, a.u, y, sign * z)
        break
    if best is None:
        raise SystemExit("The wheels in this CAD don't stand on one floor: %s" % ', '.join(sorted({u.name for u in wheels})))
    _, drive, x, y, z = best
    everything = np.vstack([u.P[::20] for u in units])
    mid = np.mean([w.c for w in drive], axis=0)
    # Up: the side of the wheels' plane most of the robot is on
    if np.median((everything - mid) @ z) < 0:
        z = -z
    y = np.cross(z, x)
    # Forward: toward the parts named after what is at a robot's front
    score = 0.0
    for u in units:
        text = ' '.join(u.key)
        w = np.sign((u.c - mid) @ y) * u.body.m
        score += w * bool(FRONT_WORDS.search(text)) - w * bool(BACK_WORDS.search(text))
    if abs(score) < 0.02:
        notes.append('Which end is the front is a guess: no part is named claw, intake or front. If the robot drives '
                     'backward, turn it round (the app\'s "Front is the other end").')
    if (score < 0) != flip:
        y = -y
    x = np.cross(y, z)
    floor = min(float(((w.P - mid) @ z).min()) for w in drive)
    left = [w for w in drive if (w.c - mid) @ x < 0]
    right = [w for w in drive if (w.c - mid) @ x > 0]
    if len(left) < 2 or len(right) < 2:
        raise SystemExit('Found %d drive wheels on the left and %d on the right: %s' % (len(left), len(right), ', '.join(w.name for w in drive)))
    centre = mid.copy()
    centre += ((np.mean([w.c @ x for w in left]) + np.mean([w.c @ x for w in right])) / 2 - mid @ x) * x
    ys = [w.c @ y for w in drive]
    centre += ((min(ys) + max(ys)) / 2 - mid @ y) * y
    origin = centre + floor * z
    X = np.eye(4)
    X[:3, :3] = np.vstack([x, y, z])
    X[:3, 3] = -X[:3, :3] @ origin
    return X, drive


# ---------------------------------------------------------------------------------------------------------------
# What passes through what

class Boxes:
    """Finds the units whose boxes meet a box."""

    def __init__(self, units):
        self.lo = np.array([u.lo for u in units])
        self.hi = np.array([u.hi for u in units])

    def near(self, lo, hi, gap):
        return np.nonzero(np.all((self.lo <= hi + gap) & (self.hi >= lo - gap), axis=1))[0]


def around(u, q, R):
    """Does unit q surround unit u's axis (within R of it, along u's length)? It does if its points there have no gap
    of 150 degrees: then u passes through a hole in it."""
    d = q.P - u.c
    s = d @ u.u
    near = (s > u.s0) & (s < u.s1)
    if not near.any():
        return False
    d, s = d[near] - s[near][:, None] * u.u, s[near]
    rho = np.linalg.norm(d, axis=1)
    hole = (rho < R) & (rho > 0.03)
    d, s = d[hole], s[hole]
    if len(d) < 4 or s.max() - s.min() < 0.02:          # it only reaches the face, not into the hole
        return False
    e = np.cross(u.u, UP if abs(u.u @ UP) < 0.9 else np.array([1.0, 0, 0]))
    e /= np.linalg.norm(e)
    a = np.sort(np.arctan2(d @ np.cross(u.u, e), d @ e))
    gaps = np.diff(np.append(a, a[0] + 2 * math.pi))
    return gaps.max() < math.radians(150)


def coaxial(u, q, off=0.08):
    """Is round part q centred on u's axis, somewhere along u?"""
    if abs(u.u @ q.u) < 0.99:
        return False
    d = q.c - u.c
    s = d @ u.u
    if np.linalg.norm(d - s * u.u) > off:
        return False
    return s + q.length / 2 > u.s0 - 0.02 and s - q.length / 2 < u.s1 + 0.02


class Union:
    def __init__(self, n):
        self.up = list(range(n))

    def find(self, i):
        while self.up[i] != i:
            self.up[i] = self.up[self.up[i]]
            i = self.up[i]
        return i

    def join(self, *items):
        items = list(items)
        for i in items[1:]:
            a, b = self.find(items[0]), self.find(i)
            if a != b:
                self.up[b] = a


SHAFT_REACH = {'screw': 0.155}                          # a screw's hole: 0.182 in square, 0.129 to its corners


def fix_together(units):
    """What the CAD's own hardware fixes together. Returns the union, each axle (a shaft or a screw with something
    round on it) with what is on it, and which units each shaft or screw passes through."""
    boxes = Boxes(units)
    join = Union(len(units))
    index = {id(u): i for i, u in enumerate(units)}
    axles, through, screws = [], {}, []
    for i, u in enumerate(units):
        if u.kind not in ('screw', 'shaft'):
            continue
        near = [j for j in boxes.near(u.lo, u.hi, 0.3) if j != i]
        on = [j for j in near if units[j].kind in ROUND and coaxial(u, units[j])]
        R = SHAFT_REACH.get(u.kind, 0.155 if u.r < 0.12 else 0.26)
        thru = [j for j in near if j not in on and units[j].kind not in ('screw', 'shaft', 'chain') and
                (around(u, units[j], R) or (units[j].kind in ('collar', 'insert', 'spacer', 'washer', 'bearing') and coaxial(u, units[j], 0.12)))]
        through[i] = thru + on
        if u.kind == 'shaft' or on:
            axles.append({'axle': i, 'on': on, 'through': thru})
        if u.kind == 'screw' and not on:
            # The end of a screw in a motor's or a sensor's thread
            for j in near:
                if units[j].kind in ('motor', 'electronics') and j not in thru:
                    tips = [u.c + u.s0 * u.u, u.c + u.s1 * u.u]
                    if any(np.all(t > units[j].lo - 0.02) and np.all(t < units[j].hi + 0.02) for t in tips):
                        thru.append(j)
            screws.append((i, thru))
    pivots = fasten(units, join, screws, axles)
    for a in axles:
        u = units[a['axle']]
        inserts = [j for j in a['through'] if units[j].kind == 'insert']
        for j in a['on']:
            q = units[j]
            mine = [k for k in inserts if abs((units[k].c - q.c) @ u.u) < (q.length + units[k].length) / 2 - 0.02]
            for k in mine:
                q.free = q.free or units[k].free
                join.join(j, k)
        if u.kind == 'shaft':
            for j in a['on']:
                if not units[j].free:
                    join.join(a['axle'], j)
            for j in a['through']:
                if units[j].kind in ('collar', 'spacer', 'washer') or (units[j].kind == 'insert' and join.find(j) == j):
                    # A spacer or washer on a shaft turns or not, it makes no difference: it goes with the shaft
                    if join.find(j) == j or units[j].kind == 'collar':
                        join.join(a['axle'], j)
        else:
            # A screw as an axle: what holds the screw is fixed together, what is round on it turns together if it is
            # side by side (a wheel and its gear, a compound gear)
            join.join(a['axle'], *[j for j in a['through'] if units[j].kind not in ('insert',)])
            row = sorted(a['on'], key=lambda j: units[j].c @ u.u)
            for j, k in zip(row, row[1:]):
                gap = abs((units[k].c - units[j].c) @ u.u) - (units[j].length + units[k].length) / 2
                if gap < 0.15:
                    join.join(j, k)
    return join, axles, through, pivots


def same_line(u, v, off=0.12):
    """Are two screws or shafts on one line?"""
    return abs(u.u @ v.u) > 0.99 and np.linalg.norm(np.cross(v.c - u.c, u.u)) < off


def fasten(units, join, screws, axles):
    """What screws hold rigidly, and which of them are pivots instead. Two pieces held by screws on two lines or more
    can't move against each other. Held by one screw, a piece could turn about it: it does if a gear or sprocket
    fixed to it sits round that screw, or if it is a bar of a linkage (a four-bar) that such a gear moves. Otherwise
    it is taken as fixed (a brace, a bracket). Joins the rigid ones; returns [(screw, a unit of one piece, a unit of the
    other)] for the pivots."""
    FRAME = STRUCTURE
    solid = Union(len(units))
    lines = []                                          # (axle unit, [units it holds], is a shaft)
    for i, thru in screws:
        hold = [j for j in thru if units[j].kind not in ('nut', 'washer', 'spacer', 'collar', 'insert')]
        join.join(i, *[j for j in thru if units[j].kind in ('nut', 'washer', 'spacer', 'collar', 'insert')])
        if hold:
            lines.append((i, hold, False))
        # A piece that isn't a frame (a bearing, a motor, a gear, a standoff) goes with the frame it is screwed to
        frames = [j for j in hold if units[j].kind in FRAME]
        small = [j for j in hold if units[j].kind not in FRAME]
        for j in small:
            if frames:
                near = min(frames, key=lambda f: abs((units[f].c - units[j].c) @ units[i].u))
                solid.join(near, j)
            else:
                solid.join(small[0], j)
    for a in axles:                                     # frames on a shaft can turn about it: a line too
        if units[a['axle']].kind == 'shaft':
            hold = [j for j in a['through'] + a['on'] if units[j].kind in FRAME or units[j].kind in ('bearing', 'gear', 'sprocket')]
            if hold:
                lines.append((a['axle'], hold, True))
    while True:
        between = {}
        for n, (i, hold, shaft) in enumerate(lines):
            if shaft:
                continue
            sets = sorted({solid.find(j) for j in hold})
            for x in range(len(sets)):
                for y in range(x + 1, len(sets)):
                    seen = between.setdefault((sets[x], sets[y]), [])
                    if not any(same_line(units[i], units[k]) for k in seen):
                        seen.append(i)
        rigid = [k for k, seen in between.items() if len(seen) > 1]
        if not rigid:
            break
        for a, b in rigid:
            solid.join(a, b)
    has_frame = {solid.find(j) for j, u in enumerate(units) if u.kind in FRAME}
    # The lines two frames share: (piece, piece, axle, is it driven)
    edges = []
    for i, hold, shaft in lines:
        sets = sorted({solid.find(j) for j in hold} & has_frame)
        toothed = {solid.find(j) for j, q in enumerate(units) if q.kind in ('gear', 'sprocket') and q.teeth and not q.free
                   and solid.find(j) in sets and coaxial(units[i], q, 0.1)} if len(sets) > 1 else set()
        for x in range(len(sets)):
            for y in range(x + 1, len(sets)):
                edges.append([sets[x], sets[y], i, bool({sets[x], sets[y]} & toothed), shaft])
    moving = {k for k, e in enumerate(edges) if e[3]}
    at = {}
    for k, (a, b, *_) in enumerate(edges):
        at.setdefault(a, []).append((b, k))
        at.setdefault(b, []).append((a, k))
    grew = True
    while grew:                                         # a loop of four pivots round a moving one: they all move
        grew = False
        for k in list(moving):
            a, b, i = edges[k][:3]
            u = units[i]
            for c, k1 in at[a]:
                if k1 == k or c in (a, b):
                    continue
                for d, k2 in at[c]:
                    if k2 in (k, k1) or d in (a, b, c):
                        continue
                    for e, k3 in at[d]:
                        if e != b or k3 in (k, k1, k2):
                            continue
                        loop = [units[edges[q][2]] for q in (k, k1, k2, k3)]
                        if all(abs(u.u @ v.u) > 0.99 for v in loop) and not any(
                                same_line(v, w, 0.4) for n, v in enumerate(loop) for w in loop[n + 1:]):
                            if not {k1, k2, k3} <= moving:
                                moving |= {k1, k2, k3}
                                grew = True
    apart = {}
    for k in moving:
        a, b, i, _, shaft = edges[k]
        apart[frozenset((a, b))] = i
    pivots, seen = [], []
    for k in sorted(moving):
        a, b, i, _, shaft = edges[k]
        if not shaft and not any(p[1:] == (a, b) and same_line(units[p[0]], units[i]) for p in seen):
            seen.append((i, a, b))
            pivots.append((i, a, b))
    # The rest are held still: joined, unless that would lock a pivot
    whole = Union(len(units))
    for j in range(len(units)):
        whole.join(solid.find(j), j)
    locked = [(a, b) for a, b in (tuple(f) for f in apart)]
    for i, hold, shaft in lines:
        if shaft:
            continue
        for x in hold:
            for y in hold:
                a, b = whole.find(x), whole.find(y)
                if a != b and not any({whole.find(p), whole.find(q)} == {a, b} for p, q in locked):
                    whole.join(a, b)
    for i, hold, shaft in lines:
        if not shaft:
            join.join(i, hold[0])
    for j in range(len(units)):
        if whole.find(j) != j:
            join.join(whole.find(j), j)
    return pivots


# ---------------------------------------------------------------------------------------------------------------
# Joints

class Group:
    """Parts fixed together: one body of the robot."""

    def __init__(self, members, units):
        self.members = sorted(members)
        self.kinds = {}
        for i in self.members:
            self.kinds[units[i].kind] = self.kinds.get(units[i].kind, 0) + 1
        self.parent = self.joint = None
        self.is_rotor = False
        self.refresh(units)

    def refresh(self, units):
        self.P = np.vstack([units[i].P for i in self.members])
        self.tree = None
        self.body = Body()
        for i in self.members:
            self.body = self.body + units[i].body
        self.lo, self.hi = self.P.min(0), self.P.max(0)

    def touching(self, P, gap=TOUCH):
        """Which of the points P are within `gap` of this group."""
        inside = np.all((P > self.lo - gap) & (P < self.hi + gap), axis=1)
        out = np.zeros(len(P), bool)
        if inside.any():
            if self.tree is None:
                self.tree = cKDTree(self.P)
            d, _ = self.tree.query(P[inside], distance_upper_bound=gap)
            out[np.nonzero(inside)[0][np.isfinite(d)]] = True
        return out

    def distance(self, o):
        if self.tree is None:
            self.tree = cKDTree(self.P)
        return float(self.tree.query(o.P[::7])[0].min())


def long_axis(u):
    """The long direction of a channel or angle, and its length: from its points' spread."""
    w, V = np.linalg.eigh(np.cov((u.P - u.P.mean(0)).T))
    a = V[:, 2]
    a = a * np.sign(a[np.argmax(np.abs(a))])
    s = u.P @ a
    return a, float(s.min()), float(s.max())


def side_by_side(units, A, B):
    """Channels of group A lying along channels of group B, close enough to slide on them: [(a, b, axis)]"""
    out = []
    for i in A.members:
        if units[i].kind != 'channel':
            continue
        a, a0, a1 = units[i].long
        if a1 - a0 < 3.5:
            continue
        for j in B.members:
            if units[j].kind != 'channel':
                continue
            b, b0, b1 = units[j].long
            if abs(a @ b) < 0.999 or b1 - b0 < 3.5 or min(a1, b1) - max(a0, b0) < 3:
                continue
            u, v = units[i], units[j]
            gap = np.maximum(np.maximum(u.lo - v.hi, v.lo - u.hi), 0)
            gap[np.argmax(np.abs(a))] = 0
            if np.linalg.norm(gap) < 0.1:
                out.append((i, j, a))
    return out


def tidy(name):
    """A part's name as a person would say it: without the version numbers and counters a CAD library adds."""
    name = base(name)
    if ' - ' in name and re.search(r'\bcut\b|\bin\)', name):
        name = name.split(' - ', 1)[1]
    name = re.sub(r'\s*\((draft|modelled|cut|polycarbonate|one piece)[^)]*\)', '', name)
    name = re.sub(r'\s+v\d+\b.*$|_+$', '', name)
    return name.strip() or 'part'


def group_name(units, G):
    """A body's name: its shaft's, or the assembly most of it is in."""
    shafts = [units[i] for i in G.members if units[i].kind == 'shaft']
    if G.is_rotor and shafts:
        s = max(shafts, key=lambda u: u.length)
        t = tidy(s.key[-1])
        if not re.match(r'^(LS|HS|Low|High)\b.*[Ss]haft|^shaft', t):
            return t
        return tidy(s.key[-2]) + ' shaft' if len(s.key) > 1 else t
    if G.is_rotor:
        wheels = [units[i] for i in G.members if units[i].kind == 'wheel']
        if wheels:
            return tidy(wheels[0].name)
        gears = sorted({'%dT' % units[i].teeth for i in G.members if units[i].kind in ('gear', 'sprocket') and units[i].teeth}, key=lambda t: -int(t[:-1]))
        top = tidy(units[G.members[0]].key[0]) + ' ' if units[G.members[0]].key else ''
        return top + '+'.join(gears) + (' gears' if len(gears) > 1 else ' gear')
    # The deepest assembly that holds most of its weight
    weight = {}
    total = sum(units[i].body.m for i in G.members)
    for i in G.members:
        for n in range(1, len(units[i].key)):
            weight[units[i].key[:n]] = weight.get(units[i].key[:n], 0) + units[i].body.m
    deep = [k for k, w in weight.items() if w > 0.6 * total]
    if deep:
        return tidy(max(deep, key=len)[-1])
    return tidy(max((units[i] for i in G.members), key=lambda u: u.body.m).key[0])


class Robot:
    """What the CAD says about how the robot moves (build() fills it)."""

    def __init__(self, units, X, drive, notes):
        self.units, self.X, self.drive, self.notes = units, X, drive, notes
        self.groups, self.links, self.motors, self.strings = [], [], [], []


def build(units, X, drive, notes, fixes=None):
    """All of it: units placed in the robot's frame -> Robot. fixes: the person's corrections (sim3d/README.md)."""
    fixes = fixes or {}
    join, axles, through, pivots = fix_together(units)
    for u in units:
        if u.kind in ('channel', 'angle'):
            u.long = long_axis(u)
    robot = Robot(units, X, drive, notes)
    index = {id(u): i for i, u in enumerate(units)}

    def groups_now():
        sets = {}
        for i in range(len(units)):
            sets.setdefault(join.find(i), []).append(i)
        return {k: Group(v, units) for k, v in sets.items()}
    groups = groups_now()

    # Rotors: what turns with a shaft in bearings, or turns freely on a shaft or a screw
    rotor_axis = {}                                     # group -> (axle unit, how)
    for a in axles:
        u = units[a['axle']]
        if u.kind == 'shaft' and (a['on'] or any(units[j].kind == 'bearing' for j in a['through']) or drives_shaft(units, u)):
            if a['on'] or drives_shaft(units, u):
                rotor_axis.setdefault(join.find(a['axle']), (a['axle'], 'shaft'))
    for a in axles:
        for j in a['on']:
            g = join.find(j)
            if g != join.find(a['axle']) and g not in rotor_axis:
                rotor_axis[g] = (a['axle'], 'free')
    arms = {}                                           # frames fixed to a shaft: they swing (or spin) with it
    for g in list(rotor_axis):
        if rotor_axis[g][1] == 'shaft' and any(units[i].kind == 'channel' for i in groups[g].members):
            arms[rotor_axis[g][0]] = g
            del rotor_axis[g]
    for g in rotor_axis:
        groups[g].is_rotor = True

    # The chassis: what holds the drive wheels, with the biggest frame
    wheel_groups = {join.find(index[id(w)]) for w in drive}
    holders = set()
    for g in wheel_groups:
        if g not in rotor_axis:
            continue
        axle, how = rotor_axis[g]
        if units[axle].kind == 'screw':
            holders.add(join.find(axle))
        else:
            holders |= {join.find(j) for j in through[axle] if units[j].kind == 'bearing'}
    frames = [g for g, G in groups.items() if not G.is_rotor and any(k in STRUCTURE for k in G.kinds) and g not in arms.values()]
    if not frames:
        raise SystemExit('No channels, angles or plates in this CAD: only bought parts.')
    biggest = max(frames, key=lambda g: groups[g].body.m)
    chassis = [biggest] + [h for h in holders if h != biggest and any(k in STRUCTURE for k in groups[h].kinds)]
    join.join(*[groups[g].members[0] for g in chassis])

    # Loose hardware (a bearing, spacer or standoff whose screw isn't drawn) goes with the frame it touches most;
    # hardware that touches two frames holds them together, unless those two can slide or swing
    def settle():
        nonlocal groups
        for _ in range(6):
            groups = groups_now()
            for g in rotor_axis:
                groups[join.find(g)].is_rotor = True
            big = {g: G for g, G in groups.items() if G.is_rotor or is_frame(units, G)}
            moved = False
            for g, G in groups.items():
                if g in big or set(G.kinds) == {'chain'}:
                    continue
                score = {}
                for h, H in big.items():
                    if np.any(G.lo > H.hi + TOUCH) or np.any(G.hi < H.lo - TOUCH):
                        continue
                    n = int(H.touching(G.P).sum())
                    if n:
                        score[h] = n * (0.02 if H.is_rotor else 1)
                if score:
                    join.join(groups[max(score, key=score.get)].members[0], G.members[0])
                    moved = True
            if not moved:
                break
        groups = groups_now()
        for g in rotor_axis:
            groups[join.find(g)].is_rotor = True
    bridges = find_bridges(units, groups)
    settle()

    # The tree, from the chassis out
    base_g = join.find(biggest)
    root = groups[base_g]
    robot.root = root
    placed = [root]
    frames = [G for G in groups.values() if G is not root and not G.is_rotor and any(k in STRUCTURE or k in ('motor', 'electronics') for k in G.kinds)]
    leftovers = [G for G in groups.values() if G is not root and not G.is_rotor and G not in frames and set(G.kinds) != {'chain'}]
    group_of = {}
    for G in groups.values():
        for i in G.members:
            group_of[i] = G
    keep_still = {t.lower() for t in fixes.get('fixed', [])}

    # Which frames hold each shaft: by a bearing on it, or a motor
    holds = {}
    for a in axles:
        if units[a['axle']].kind != 'shaft':
            continue
        S = group_of[a['axle']]
        hosts = []
        for j in a['through']:
            if units[j].kind == 'bearing' and group_of[j] is not S and group_of[j] not in hosts:
                hosts.append(group_of[j])
        for j, _ in motors_on(units, units[a['axle']]):
            if group_of[j] is not S and group_of[j] not in hosts:
                hosts.append(group_of[j])
        if not hosts:
            for j in a['through']:
                if units[j].kind in STRUCTURE and group_of[j] is not S and group_of[j] not in hosts:
                    hosts.append(group_of[j])
        if a['axle'] in arms and S not in hosts:
            hosts.append(S)
        holds[a['axle']] = hosts
    proven = set()
    for i, a, b in pivots:
        if group_of[a] is not group_of[b]:
            holds[i] = [group_of[a], group_of[b]]
            proven.add(i)
    proven |= set(arms)

    def weld(G, H, why=None):
        for i in G.members:
            group_of[i] = H
        H.members = sorted(H.members + G.members)
        for k, n in G.kinds.items():
            H.kinds[k] = H.kinds.get(k, 0) + n
        H.refresh(units)
        for hosts in holds.values():
            if G in hosts:
                hosts[:] = [h for h in dict.fromkeys(H if x is G else x for x in hosts)]
        if why:
            notes.append(why)

    waiting = list(frames)
    while waiting:
        best = None
        for G in waiting:
            still = group_name(units, G).lower() in keep_still
            for H in placed:
                if H.is_rotor:
                    continue
                options = []
                near = np.all(G.lo < H.hi + TOUCH) and np.all(G.hi > H.lo - TOUCH)
                touch = H.touching(G.P) if near else np.zeros(len(G.P), bool)
                slides = side_by_side(units, G, H) if near else []
                # A pair of channels on each side, or two channels one lift stage is made of
                spread = 0
                if slides:
                    a = slides[0][2]
                    C = np.array([units[i].c for i, _, _ in slides])
                    C = C - np.outer(C @ a, a)
                    spread = max(np.linalg.norm(p - q) for p in C for q in C)
                named = re.search(r'\blift|\bstage|\bslide|\belevator|\bcascade', ' '.join(' '.join(units[i].key) for i in G.members[:40]), re.I)
                hinge = next((s for s, hosts in holds.items() if G in hosts and H in hosts and s in proven), None)
                if hinge is not None and not still:
                    options.append((5, 'hinge', hinge))
                hinge = next((s for s, hosts in holds.items() if G in hosts and H in hosts), None)
                if not still and slides and (spread > 2 or named):
                    options.append((4 + 0.001 * len(slides), 'slide', slides[0][2]))
                if not still and hinge is not None and is_frame(units, G):
                    s = units[hinge]
                    P = G.P[touch]
                    far = 0
                    if len(P):
                        d = P - s.c
                        far = int((np.linalg.norm(d - (d @ s.u)[:, None] * s.u, axis=1) > 0.8).sum())
                    if far < 6:
                        options.append((3, 'hinge', hinge))
                shared = [units[s] for s, hosts in holds.items() if G in hosts and H in hosts]
                if any(abs(p.u @ q.u) < 0.99 or np.linalg.norm(np.cross(p.c - q.c, p.u)) > 0.3 for p in shared for q in shared):
                    options.append((3.5, 'weld', None))     # two axles in both: they can't swing on either
                if frozenset((G.members[0], H.members[0])) in bridges:
                    options.append((2, 'weld', None))
                if touch.any():
                    options.append((1 + min(touch.sum(), 5000) / 10000, 'weld', None))
                for o in options:
                    if best is None or o[0] > best[0]:
                        best = (o[0], G, H, o[1], o[2])
        if best is None:
            # Nothing touches what is placed: the nearest pair (its screws or spacers aren't drawn)
            d, _, G, H = min(((G.distance(H), k, G, H) for k, G in enumerate(waiting) for H in placed if not H.is_rotor), key=lambda t: t[:2])
            what = group_name(units, G)
            if G.body.m > 0.02:
                notes.append('"%s" touches nothing in the CAD (%.2f in from the nearest part): taken as fixed to "%s".' % (what, d, group_name(units, H) if H is not root else 'the chassis'))
            weld(G, H)
            waiting.remove(G)
            continue
        _, G, H, how, x = best
        waiting.remove(G)
        if how == 'weld':
            weld(G, H)
            continue
        G.parent = H
        if how == 'slide':
            a = x * np.sign(x[np.argmax(np.abs(x))])
            G.joint = {'type': 'slide', 'axis': a, 'point': G.body.c.copy(), 'range': slide_range(units, G, H, a)}
        else:
            s = units[x]
            G.joint = {'type': 'hinge', 'axis': turn_axis(s.u), 'point': s.c.copy(), 'range': None, 'on': group_of[x]}
        placed.append(G)

    # Axles the tree didn't use that two bodies share: they close a loop (a four-bar's last pivot)
    robot.loops = []
    for i in proven:
        hosts = holds.get(i, [])
        for x in range(len(hosts)):
            for y in range(x + 1, len(hosts)):
                A, B = hosts[x], hosts[y]
                if A is B or any(C.parent is D and C.joint and C.joint['type'] == 'hinge' and np.linalg.norm(
                        np.cross(C.joint['point'] - units[i].c, units[i].u)) < 0.12 for C, D in ((A, B), (B, A))):
                    continue
                if not any(l['a'] is A and l['b'] is B and np.linalg.norm(np.cross(l['point'] - units[i].c, units[i].u)) < 0.12 for l in robot.loops):
                    robot.loops.append({'a': A, 'b': B, 'point': units[i].c.copy(), 'axis': turn_axis(units[i].u)})

    # The rotors: each turns in the frame nearest the chassis that holds its axle
    order = {id(G): n for n, G in enumerate(placed)}
    rotors = []
    for G in {id(group_of[groups[join.find(g)].members[0]]): group_of[groups[join.find(g)].members[0]] for g in rotor_axis}.values():
        g = next(k for k in rotor_axis if groups[join.find(k)] is G or group_of[units_index(k, join, groups)] is G)
        axle, how = rotor_axis[g]
        s = units[axle]
        if s.kind == 'screw':
            hosts = [group_of[axle]]
        else:
            hosts = [h for h in holds.get(axle, []) if id(h) in order]
        hosts = [h for h in hosts if id(h) in order]
        if not hosts:
            near = min(placed, key=lambda H: G.distance(H))
            notes.append('Nothing holds the "%s" shaft in the CAD (no bearing): taken as turning in "%s".' % (group_name(units, G), group_name(units, near) if near is not root else 'the chassis'))
            hosts = [near]
        H = min(hosts, key=lambda h: order[id(h)])
        G.parent, G.is_rotor = H, True
        G.joint = {'type': 'hinge', 'axis': turn_axis(s.u), 'point': s.c.copy(), 'range': None, 'free_on': group_of[axle] if how == 'free' and s.kind == 'shaft' else None}
        rotors.append(G)
    for G in leftovers:
        if group_of[G.members[0]] is G:
            H = min(placed + rotors, key=lambda H: H.distance(G))
            weld(G, H)
    robot.groups = placed + rotors
    for n, G in enumerate(robot.groups):
        G.name = 'chassis' if G is root else group_name(units, G)
    same = {}
    for G in robot.groups:                              # one name each: left and right if that tells them apart
        same.setdefault(G.name, []).append(G)
    for name, Gs in same.items():
        if len(Gs) == 1:
            continue
        x = lambda G: float((G.joint or {}).get('point', G.body.c)[0]) if G.joint and G.joint['type'] == 'hinge' and abs(G.joint['axis'][0]) < 0.9 else float(G.body.c[0])
        sides = {}
        for G in Gs:
            sides.setdefault('left' if x(G) < -0.3 else 'right' if x(G) > 0.3 else '', []).append(G)
        for side, Hs in sides.items():
            depth = lambda G: 0 if G.parent is None else 1 + depth(G.parent)
            Hs.sort(key=lambda G: (depth(G), -round(float(G.body.c[1]), 1), float(G.body.c[2])))
            if re.search(r'\b(left|right)\b', name, re.I):
                side = ''
            for n, G in enumerate(Hs):
                G.name = ' '.join(t for t in (side, name, str(n + 1) if len(Hs) > 1 else '') if t)
    robot.group_of = group_of
    robot.axles, robot.through = axles, through
    find_links(robot)
    find_motors(robot, fixes)
    find_strings(robot)
    return robot


def units_index(g, join, groups):
    return groups[join.find(g)].members[0]


def is_frame(units, G):
    """Big enough to be a body of its own: it has a channel, angle or plate (not only bearings and hardware)."""
    return any(k in STRUCTURE for k in G.kinds) and G.body.m > 0.008


def turn_axis(u):
    return u * np.sign(u[np.argmax(np.abs(u))])


def motors_on(units, s):
    """Motors a shaft's end is in: [(motor unit index, which end)]. A motor turns one shaft: of those that reach into
    its box, the one nearest the box's middle (its output is near there; another shaft may only brush past)."""
    out = []
    for j, q in enumerate(units):
        if q.kind != 'motor':
            continue
        if not hasattr(q, 'drives'):
            q.drives, best = None, 1e9
            for v in units:
                if v.kind != 'shaft':
                    continue
                for end, t in ((-1, v.c + v.s0 * v.u), (1, v.c + v.s1 * v.u)):
                    if np.all(t > q.lo - 0.05) and np.all(t < q.hi + 0.05):
                        d = (q.lo + q.hi) / 2 - v.c
                        off = np.linalg.norm(d - (d @ v.u) * v.u)
                        if off < best:
                            best, q.drives = off, (v, end)
        if q.drives and q.drives[0] is s:
            out.append((j, q.drives[1]))
    return out


def drives_shaft(units, s):
    return bool(motors_on(units, s))


def find_bridges(units, groups):
    """Pairs of frames that loose hardware (spacers, standoffs, washers) joins end to end."""
    frames = [G for G in groups.values() if not G.is_rotor and is_frame(units, G)]
    loose = [G for G in groups.values() if not G.is_rotor and not is_frame(units, G) and set(G.kinds) <= {'spacer', 'standoff', 'washer', 'screw', 'nut'}]
    # Loose pieces that touch each other are one stack
    left, stacks = list(loose), []
    while left:
        stack = [left.pop()]
        grew = True
        while grew:
            grew = False
            for G in list(left):
                if any(np.all(G.lo < S.hi + TOUCH) and np.all(G.hi > S.lo - TOUCH) and S.touching(G.P).any() for S in stack):
                    stack.append(G)
                    left.remove(G)
                    grew = True
        stacks.append(stack)
    out = set()
    for stack in stacks:
        hit = [F for F in frames if any(np.all(G.lo < F.hi + TOUCH) and np.all(G.hi > F.lo - TOUCH) and F.touching(G.P).any() for G in stack)]
        for a in range(len(hit)):
            for b in range(a + 1, len(hit)):
                out.add(frozenset((hit[a].members[0], hit[b].members[0])))
    return out


def slide_range(units, G, H, a):
    """How far a stage can slide: until its top passes the top of what it slides on, or, when it is as long as that,
    until 5 in of it is still beside it."""
    mine = [units[i].long for i in G.members if units[i].kind == 'channel' and abs(units[i].long[0] @ a) > 0.99]
    theirs = [units[i].long for i in H.members if units[i].kind == 'channel' and abs(units[i].long[0] @ a) > 0.99]
    top, bottom = max(m[2] for m in mine), min(m[1] for m in mine)
    their_top = max(t[2] for t in theirs)
    return [0.0, round(max(their_top - top if their_top - top > 3 else top - bottom - 5, 1.0), 2)]


# ---------------------------------------------------------------------------------------------------------------
# What drives what

def common_frame(A, B):
    """The body both axes stay still in, and each one's turn there as joint turns: (frame, [(body, k)], [(body, k)]).
    Usually both turn in the same frame. Or B turns on an arm that swings about A's own axis (a chain or gears along
    an arm): then the arm is the frame, and A's turn seen from it is A's less the arm's."""
    if A.parent is not None and A.parent is B.parent:
        return A.parent, [(A, 1.0)], [(B, 1.0)]
    for P, Q, swap in ((A, B, False), (B, A, True)):
        F = Q.parent
        if F is None or F.joint is None or F.joint['type'] != 'hinge' or F.parent is not P.parent or P.joint is None:
            continue
        a, b = P.joint, F.joint
        off = np.linalg.norm(np.cross(a['point'] - b['point'], a['axis']))
        if abs(a['axis'] @ b['axis']) > 0.99 and off < 0.1:
            mine, other = [(P, 1.0), (F, -float(np.sign(a['axis'] @ b['axis'])))], [(Q, 1.0)]
            return (F, other, mine) if swap else (F, mine, other)
    # A gear or sprocket that is part of a frame the other turns in (it stands still)
    if B.parent is A:
        return A, [], [(B, 1.0)]
    if A.parent is B:
        return B, [(A, 1.0)], []
    return None


def find_links(robot):
    units, group_of = robot.units, robot.group_of
    links = {}

    def link(kind, i, j, sense):
        """Units i and j roll together: their surface speeds are equal (sense +1: a chain, the same way round) or
        opposite (-1: gears)."""
        A, B = group_of[i], group_of[j]
        if A is B or (id(A), id(B)) in links or (id(B), id(A)) in links:
            return
        frame = common_frame(A, B)
        if frame is None:
            if A.parent is not B and B.parent is not A:
                robot.notes.append('"%s" and "%s" have %s that meet, but turn in different bodies: left unlinked.' % (A.name, B.name, 'gears' if kind == 'gear' else 'a chain'))
            return
        F, mine, other = frame
        if not mine or not other:
            return                                      # rolls on something that stands still in its own frame
        same = float(np.sign(A.joint['axis'] @ B.joint['axis']))
        Ta, Tb = units[i].teeth, units[j].teeth
        # Ta wa = sense Tb wb, about one direction
        terms = [(G, k * Ta) for G, k in mine] + [(G, -sense * same * k * Tb) for G, k in other]
        links[(id(A), id(B))] = {'type': kind, 'a': A, 'b': B, 'teeth': (Ta, Tb), 'terms': terms}

    gears = [i for i, u in enumerate(units) if u.kind == 'gear' and u.teeth]
    for n, i in enumerate(gears):
        for j in gears[n + 1:]:
            u, v = units[i], units[j]
            if abs(u.u @ v.u) < 0.99:
                continue
            d = v.c - u.c
            along = d @ u.u
            if abs(along) > (u.length + v.length) / 2 - 0.04:
                continue
            if abs(np.linalg.norm(d - along * u.u) - (u.teeth + v.teeth) / (2 * DP)) < 0.07:
                link('gear', i, j, -1)

    # Chains: links that touch are one chain; a sprocket is in it if links lie round its rim, in its plane
    sprockets = [i for i, u in enumerate(units) if u.kind == 'sprocket' and u.teeth]
    chained = set()
    chain = [i for i, u in enumerate(units) if u.kind == 'chain']
    if chain:
        C = np.array([units[i].c for i in chain])
        reach = 1.6 * np.median(cKDTree(C).query(C, k=2)[0][:, 1]) if len(chain) > 2 else 1
        loops = Union(len(chain))
        for a, b in cKDTree(C).query_pairs(reach):
            loops.join(a, b)
        sets = {}
        for k in range(len(chain)):
            sets.setdefault(loops.find(k), []).append(k)
        for ks in sets.values():
            on = []
            for i in sprockets:
                u = units[i]
                d = C[ks] - u.c
                along = d @ u.u
                rho = np.linalg.norm(d - along[:, None] * u.u, axis=1)
                if ((np.abs(along) < 0.25) & (rho < u.r + 0.2)).sum() >= 3:
                    on.append(i)
            for i, j in zip(on, on[1:]):
                link('chain', i, j, 1)
            chained |= set(on)
    # Sprockets in line with no chain drawn between them
    driven = powered(robot, links.values())
    bare = [i for i in sprockets if i not in chained and group_of[i].joint]
    for i in bare:
        A = group_of[i]
        if id(A) in driven or A.joint['type'] != 'hinge':
            continue
        u, best = units[i], None
        for j in bare:
            B, v = group_of[j], units[j]
            if B is A or v.pitch != u.pitch or abs(u.u @ v.u) < 0.99 or id(B) not in driven:
                continue
            d = v.c - u.c
            along = abs(d @ u.u)
            dist = np.linalg.norm(d - (d @ u.u) * u.u)
            if along < 0.12 and dist > (u.r + v.r) and (best is None or dist < best[0]) and common_frame(A, B):
                best = (dist, j)
        if best:
            n = len(links)
            link('chain', best[1], i, 1)
            if len(links) > n:
                robot.notes.append('No chain is drawn between the %dT sprocket on "%s" and the %dT on "%s", which are in line: taken as chained together.' % (
                    units[best[1]].teeth, group_of[best[1]].name, u.teeth, A.name))
    robot.links = list(links.values())
    # A ratchet: something that turns freely on a shaft, in an assembly named for it
    for G in robot.groups:
        S = G.joint and G.joint.get('free_on')
        if S is not None and any(re.search(r'ratchet|\bpawl|one.?way', ' '.join(units[i].key), re.I) for i in G.members):
            teeth = [units[i].teeth for i in S.members if units[i].kind == 'gear' and units[i].teeth and G.touching(units[i].P, 0.1).any()]
            clicks = min(teeth) if teeth else 12
            robot.links.append({'type': 'ratchet', 'a': S, 'b': G, 'clicks': clicks, 'sense': 1.0,
                                'terms': [(S, 1.0), (G, -float(np.sign(S.joint['axis'] @ G.joint['axis'])))]})
            robot.notes.append('"%s" turns freely on "%s" and is named a ratchet: taken as a one-way drive, %d clicks a turn, that locks the way that raises the lift. The CAD doesn\'t show which way its pawls catch.' % (G.name, S.name, clicks))


def powered(robot, links):
    """The bodies a motor turns, directly or through these links (ids)."""
    units, group_of = robot.units, robot.group_of
    on = set()
    for a in robot.axles:
        if units[a['axle']].kind == 'shaft' and motors_on(units, units[a['axle']]):
            on.add(id(group_of[a['axle']]))
    grew = True
    while grew:
        grew = False
        for l in links:
            if l['type'] == 'ratchet':
                continue
            a, b = id(l['a']), id(l['b'])
            if (a in on) != (b in on):
                on |= {a, b}
                grew = True
    return on


def ratios(robot, G):
    """How much every body turns for one turn of G, through gears and chains (arms held still): {id(body): ratio}"""
    out = {id(G): 1.0}
    grew = True
    while grew:
        grew = False
        for l in robot.links:
            if l['type'] == 'ratchet':
                continue
            ka = next(k for g, k in l['terms'] if g is l['a'])
            kb = next(k for g, k in l['terms'] if g is l['b'])
            a, b = id(l['a']), id(l['b'])
            if a in out and b not in out:
                out[b] = -ka / kb * out[a]
                grew = True
            elif b in out and a not in out:
                out[a] = -kb / ka * out[b]
                grew = True
    return out


def find_motors(robot, fixes):
    units, group_of = robot.units, robot.group_of
    used = set()
    for a in robot.axles:
        s = units[a['axle']]
        if s.kind != 'shaft':
            continue
        G = group_of[a['axle']]
        if not G.joint or G.joint['type'] != 'hinge':
            continue
        for j, end in motors_on(units, s):
            if j in used:
                continue
            used.add(j)
            out = float(np.sign((s.c - units[j].c) @ G.joint['axis'])) or 1.0
            robot.motors.append({'unit': j, 'watts': units[j].watts, 'body': G, 'faces': out, 'host': group_of[j], 'at': units[j].c})
    for j, u in enumerate(units):
        if u.kind == 'motor' and j not in used:
            robot.notes.append('A %g W motor at (%.1f, %.1f, %.1f) in has no shaft in it: it drives nothing.' % (u.watts, *u.c))
    # A shaft named after a motor that isn't there
    for a in robot.axles:
        s = units[a['axle']]
        G = group_of[a['axle']]
        if s.kind == 'shaft' and G.joint and re.search(r'\bmotor', s.name, re.I) and not any(m['body'] is G for m in robot.motors):
            robot.motors.append({'unit': None, 'watts': 5.5, 'body': G, 'faces': 1.0, 'host': G.parent, 'at': s.c})
            robot.notes.append('The shaft "%s" has no motor on it in the CAD: a 5.5 W motor was put on it. Its weight is included.' % tidy(s.key[-1]))
    # Which side of the drive each wheel is, and each motor's part in it
    wheels = {id(robot.group_of[i]): robot.group_of[i] for i, u in enumerate(units) if any(u is w for w in robot.drive)}
    robot.wheels = []
    for G in wheels.values():
        w = max((units[i] for i in G.members if any(units[i] is d for d in robot.drive)), key=lambda u: u.r)
        # + turns it forward: a wheel rolls ahead when it turns about -x
        G.joint['axis'] = np.array([-1.0, 0, 0])
        G.joint['point'] = w.c.copy()
        robot.wheels.append({'body': G, 'side': 'left' if w.c[0] < 0 else 'right', 'at': w.c, 'r': w.r, 'kind': w.name})
    for side in ('left', 'right'):
        row = sorted((w for w in robot.wheels if w['side'] == side), key=lambda w: -w['at'][1])
        for n, w in enumerate(row):
            where = 'front' if n == 0 else 'back' if n == len(row) - 1 else 'middle %d' % n if len(row) > 3 else 'middle'
            w['body'].name = '%s %s wheel' % (side, where)
    # The wheels' axes may have been turned round: the links are in joint turns, so work them out again
    old = [l for l in robot.links if l['type'] == 'ratchet']
    robot.links = []
    robot.notes[:] = [n for n in robot.notes if 'taken as a one-way drive' not in n and 'taken as chained together' not in n]
    del old
    find_links(robot)
    for m in robot.motors:
        r = ratios(robot, m['body'])
        m['wheels'] = [(w, r[id(w['body'])]) for w in robot.wheels if id(w['body']) in r]
        m['drives'] = [(G, r[id(G)]) for G in robot.groups if id(G) in r]
        m['role'] = 'drive' if m['wheels'] else 'mechanism'
    for w in robot.wheels:
        if not any(x is w for m in robot.motors for x, _ in m['wheels']):
            robot.notes.append('No motor drives the %s in the CAD.' % w['body'].name)
    left_out = [G for G in robot.groups if G.joint and G.joint['type'] == 'hinge' and G.is_rotor and not any(G is d for m in robot.motors for d, _ in m['drives'])]
    robot.idle = left_out


def find_strings(robot):
    """A lift's stages with nothing drawn that moves them: a string or chain from a motor's winch."""
    stages = [G for G in robot.groups if G.joint and G.joint['type'] == 'slide']
    robot.strings = []
    for first in [G for G in stages if not (G.parent.joint and G.parent.joint['type'] == 'slide')]:
        chain = [first]
        while True:
            nxt = next((G for G in stages if G.parent is chain[-1]), None)
            if nxt is None:
                break
            chain.append(nxt)
        spools = [m for m in robot.motors if m['role'] == 'mechanism']
        named = [m for m in spools if re.search(r'winch|spool|lift|drum', ' '.join(' '.join(robot.units[i].key) for i in m['body'].members), re.I)]
        pick = named or [m for m in spools if m['body'].parent is robot.root]
        travel = min(G.joint['range'][1] for G in chain)
        for G in chain:
            G.joint['range'] = [0.0, travel]
        if not pick:
            robot.notes.append('The lift ("%s") has no motor that could raise it in the CAD: it stays down.' % first.name)
            continue
        body = pick[0]['body']
        robot.strings.append({'winch': body, 'stages': chain, 'radius': 0.25})
        for m in pick:
            if m['body'] is body:
                m['role'] = 'lift'
        robot.notes.append('The lift has %d moving stage%s, raised by "%s". The CAD doesn\'t show the string: a 0.25 in spool radius and %.0f in of travel a stage are guesses. Measure them (the lift\'s height at two readings).' % (
            len(chain), 's' if len(chain) > 1 else '', body.name, travel))


def read(path, fixes=None, say=print):
    """A CAD file -> the Robot. path: a STEP file, a .glb of one, or V4's own mesh index (.json)."""
    import cadread
    fixes = fixes or {}
    meshes, parts = cadread.load_fusion_mesh(path) if path.endswith('.json') else cadread.load(path, say)
    notes = []
    say('Working out what each part is...')
    units, left_out, unknown = make_units(parts)
    if not units:
        raise SystemExit('No parts in this CAD file.')
    corrected = weigh(units, parts, meshes)
    shape_units(units, parts, meshes, np.eye(4))
    X, drive = find_frame(units, notes, fixes.get('front_other_end', False))
    shape_units(units, parts, meshes, X)
    say('Working out what moves (%d parts)...' % len(units))
    robot = build(units, X, drive, notes, fixes)
    robot.meshes, robot.parts, robot.left_out, robot.corrected = meshes, parts, left_out, corrected
    if left_out:
        notes.append('Left out, as not on the robot: %s.' % ', '.join(sorted({base(parts[n].path[0]) for n in left_out})))
    if unknown:
        notes.append('Parts whose names mean nothing here (taken as plain solid parts): %s.' % ', '.join('%s%s' % (tidy(k), ' x%d' % n if n > 1 else '') for k, n in sorted(unknown.items())))
    return robot


def show(robot):
    """The robot in words."""
    print('%-28s %5s %8s  %-26s %s' % ('body', 'parts', 'kg', 'moves in', 'how'))
    for G in robot.groups:
        j = G.joint
        how = '' if not j else '%s along (%s) %s' % (j['type'], ', '.join('%g' % round(v, 2) for v in j['axis'] + 0.0),
                                                    '0 to %g in' % j['range'][1] if j['type'] == 'slide' else 'at (%s)' % ', '.join('%.2f' % v for v in j['point']))
        print('%-28s %5d %8.3f  %-26s %s' % (G.name, len(G.members), G.body.m, G.parent.name if G.parent else '-', how))
    print('\nMotors:')
    for m in robot.motors:
        print('  %4gW on "%s" (%s): %s' % (m['watts'], m['body'].name, m['role'], ', '.join('%s x%.3g' % (G.name, r) for G, r in m['drives'] if G is not m['body']) or 'nothing else'))
    for l in robot.loops:
        print('Linkage: "%s" and "%s" are also pinned together at (%s)' % (l['a'].name, l['b'].name, ', '.join('%.2f' % v for v in l['point'])))
    if robot.idle:
        print('Turn freely, with no motor: ' + ', '.join(G.name for G in robot.idle))
    print('\nTo check:')
    for n in robot.notes:
        print('  - ' + n)


if __name__ == '__main__':
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    if len(sys.argv) < 2:
        sys.exit('Usage: recognise.py ROBOT.step')
    show(read(sys.argv[1]))
