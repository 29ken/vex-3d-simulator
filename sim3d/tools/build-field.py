# Builds the 3D simulator's field (sim3d/model/) from the official Override field CAD.
#   python3 sim3d/tools/build-field.py "~/Downloads/276-9250-000 (2026-04-26).STEP"
# Needs: pip install cascadio trimesh scipy shapely mujoco==4.2.0 (in a virtual environment). Only needed when the field CAD changes:
# the files it writes are committed, so running the simulator never needs it.
#
# Writes:
#   sim3d/model/field.xml      MuJoCo model of everything that doesn't move: floor, walls, goals, stands,
#                              loaders, toggle bars. Goals are solid on the outside (their convex hull).
#   sim3d/model/meshes/*.stl   the hulls it uses, in inches
#   sim3d/model/pieces.json    every Cup and Pin on the field at the start: which half is which colour, and
#                              where each half is (4x4, field inches)
#   sim3d/model/shapes.json    the outline of each part type (for the viewer): radius by height for the
#                              round ones, the hull for the rest
#
# Field frame (the code's): x to the right, y up the field, z up from the tile top, inches; the walls' inner
# faces are about 70.25 in from the centre. The CAD is Y up in metres: x = X, y = -Z, z = Y + 11.60 in.
import json, os, re, sys, collections
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, '..', 'model')
CACHE = os.path.join(HERE, '.cache')
INCH = 39.37007874  # inches per metre
TO_CODE = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 11.60], [0, 0, 0, 1.0]])

# CAD part numbers -> our names. Pieces move; the rest is fixed to the field.
PIECES = {'276-9250-002_PMS 425c - Dark Gray': ('cup', 'gray'), '276-9250-002_Clear': ('cup', 'clear'),
          '276-9250-001_Yellow': ('pin', 'yellow'), '276-9250-001_PMS 299c (Bright Blue)': ('pin', 'blue'),
          '276-9250-001_PMS 199c (Bright Red)': ('pin', 'red')}
FIXED = {'276-9250-003_Master': 'goal_top', '276-9250-004': 'stand_black', '276-9250-005': 'stand_centre',
         '276-9250-031_Red Loader': 'loader', '276-9250-031_Blue Loader': 'loader', '276-9250-032': 'loader_side',
         '276-9250-034': 'loader_bar', '276-9250-021': 'toggle_mount', '276-9250-022': 'toggle_mount',
         '276-9250-023_GREY': 'toggle_bar', '276-9250-024': 'toggle_cap'}


def load_scene(path):
    path = os.path.expanduser(path)
    if path.lower().endswith(('.step', '.stp')):
        glb = os.path.splitext(path)[0] + '.glb'
        if not os.path.exists(glb):
            import cascadio
            print('Converting the STEP to meshes (a few minutes)...')
            cascadio.step_to_glb(path, glb, 0.5, 0.5)
        path = glb
    return trimesh.load(path, force='scene')


def to_field(T):
    # The part's own frame (inches) -> field inches
    S = np.diag([INCH, INCH, INCH, 1.0])
    return TO_CODE @ S @ T @ np.linalg.inv(S)


def quat(R):
    # MuJoCo order: w x y z
    q = trimesh.transformations.quaternion_from_matrix(np.vstack([np.hstack([R, [[0], [0], [0]]]), [0, 0, 0, 1]]))
    return q / np.linalg.norm(q)


def revolution_profile(mesh, steps=60):
    # Round parts: inner and outer radius by height along the part's own axis (the one whose two
    # cross directions are the same size). For the viewer only.
    v = mesh.vertices
    lo, hi = v.min(0), v.max(0)
    size = hi - lo
    axis = min(range(3), key=lambda a: abs(size[(a + 1) % 3] - size[(a + 2) % 3]))
    o = [(axis + 1) % 3, (axis + 2) % 3]
    c = (lo + hi) / 2
    pts, _ = trimesh.sample.sample_surface(mesh, 200000, seed=1)
    r = np.hypot(pts[:, o[0]] - c[o[0]], pts[:, o[1]] - c[o[1]])
    h = pts[:, axis] - lo[axis]
    rows = []
    for z in np.linspace(0, size[axis], steps):
        m = np.abs(h - z) < size[axis] / steps
        if m.sum() > 10:
            rows.append([round(float(z), 3), round(float(np.percentile(r[m], 2)), 3), round(float(np.percentile(r[m], 98)), 3)])
    return dict(axis=int(axis), axis_low=float(lo[axis]), centre=[float(x) for x in c], profile=rows)


ROUND = ('goal_top', 'stand_black', 'stand_centre', 'cup_half', 'pin_half')
# Hollow parts, cut into this many slices round their axis, and across at these heights (in, from the part's
# lower end in its own frame). A slice's hull is flat on the inside, so the inside comes in by
# r * (1 - cos(180 / slices)) at its middle: 0.013 in for a goal's mouth, 0.029 in for a cup's rim. A cup half is
# also cut 0.39 in short of its waist: its hull would otherwise run straight from the rim to the small lip at the
# waist, up to 0.05 in inside the wall, and hold a pin in a cup half an inch high.
SLICES = {'goal_top': (24, []), 'cup_half': (16, [3.0])}
# Pins: the tabs, the short skirt under them and the cone, a hull each (heights along the half from its flange end, in)
SPLIT_AT = {'pin_half': [0.32, 0.62]}
# Where the two halves of a piece meet: a cup's halves at their narrow ends, a pin's at their flanges
JOIN_END = {'cup_half': 'high', 'pin_half': 'low'}
# The 3D simulator works in inches, kilograms and seconds (gravity 386.09 in/s^2), so every length in its
# model files reads the same as in the robot's code.
# ESTIMATE: molded plastic, 1.05 g/cm^3. Weigh a Cup and a Pin to check (sim3d/README.md).
PLASTIC_DENSITY = 1050.0 * 0.0254 ** 3  # kg/in^3


def axis_frame(info):
    # Rotation from a round part's own frame to one with its axis as z (rows are the new axes), and its centre
    a = info['axis']
    R = np.zeros((3, 3))
    R[0, (a + 1) % 3] = R[1, (a + 2) % 3] = R[2, a] = 1
    c = np.array(info['centre'])
    c[a] = info['axis_low']
    return R, c


def to_part(points, R, c):
    return np.asarray(points) @ R + c


def sector_hulls(mesh, info, slices, bands=1, cuts=None):
    R, c = axis_frame(info)
    m = mesh.copy()
    m.apply_translation(-c)
    m.apply_transform(np.vstack([np.hstack([R, [[0], [0], [0]]]), [0, 0, 0, 1]]))
    hulls = []
    for k in range(slices):
        a0, a1 = 2 * np.pi * k / slices, 2 * np.pi * (k + 1) / slices
        part = trimesh.intersections.slice_mesh_plane(m, [-np.sin(a0), np.cos(a0), 0], [0, 0, 0], cap=False)
        part = trimesh.intersections.slice_mesh_plane(part, [np.sin(a1), -np.cos(a1), 0], [0, 0, 0], cap=False)
        top = m.vertices[:, 2].max()
        edges = [top * b / bands for b in range(bands + 1)] if cuts is None else [-1.0] + list(cuts) + [99.0]
        for lo, hi in zip(edges[:-1], edges[1:]):
            band = part
            if len(edges) > 2:
                band = trimesh.intersections.slice_mesh_plane(band, [0, 0, 1], [0, 0, lo], cap=False)
                band = trimesh.intersections.slice_mesh_plane(band, [0, 0, -1], [0, 0, hi], cap=False)
                if len(band.vertices) < 4:
                    continue
            hull = trimesh.convex.convex_hull(band.vertices)
            hulls.append(trimesh.Trimesh(to_part(hull.vertices, R, c), hull.faces))
    return hulls


def height_hulls(mesh, info, cuts):
    R, c = axis_frame(info)
    m = mesh.copy()
    m.apply_translation(-c)
    m.apply_transform(np.vstack([np.hstack([R, [[0], [0], [0]]]), [0, 0, 0, 1]]))
    edges = [-1.0] + list(cuts) + [99.0]
    hulls = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        part = trimesh.intersections.slice_mesh_plane(m, [0, 0, 1], [0, 0, lo - 0.02], cap=False)
        part = trimesh.intersections.slice_mesh_plane(part, [0, 0, -1], [0, 0, hi + 0.02], cap=False)
        hull = trimesh.convex.convex_hull(part.vertices)
        hulls.append(trimesh.Trimesh(to_part(hull.vertices, R, c), hull.faces))
    return hulls


def fewer_corners(hull, most=128):
    # A hull with very many corners (rounded edges in the CAD) slows collisions down. Keep the corners that reach
    # furthest in 160 directions spread over a sphere: the shape loses well under 0.05 in.
    if len(hull.vertices) <= most:
        return hull
    n = 160
    i = np.arange(n) + 0.5
    phi, theta = np.arccos(1 - 2 * i / n), np.pi * (1 + 5 ** 0.5) * i
    dirs = np.column_stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)])
    keep = np.unique(np.argmax(hull.vertices @ dirs.T, axis=0))
    return trimesh.convex.convex_hull(hull.vertices[keep])


def mesh_assets(collision, names):
    return ['    <mesh name="%s" file="%s.stl"/>' % (f, f) for n in names for f in collision[n]]


def geoms(collision, name, T, cls, prefix):
    # The geoms for one part placed at T (4x4, inches) in its body's frame
    q = quat(T[:3, :3])
    p = T[:3, 3]
    return ['%s<geom class="%s" mesh="%s" pos="%.6g %.6g %.6g" quat="%.6g %.6g %.6g %.6g"/>' %
            (prefix, cls, f, p[0], p[1], p[2], q[0], q[1], q[2], q[3]) for f in collision[name]]


def write_field(fixed, collision):
    out = ['<!-- Written by sim3d/tools/build-field.py from the official field CAD. Do not edit by hand. -->',
           '<mujoco model="override-field">',
           '  <default>',
           '    <!-- Collision bits (contype, conaffinity): field 1, robot frame 2, pieces 4, a piece the claw holds 8,',
           '         tiles 16, the robot\'s wheels 32. Two shapes touch if either one\'s contype shares a bit with the',
           '         other\'s conaffinity. sim3d/model/robot.xml and sim3d/engine3d.cpp use the same bits. -->',
           '    <default class="field"><geom type="mesh" contype="1" conaffinity="14" group="0" rgba=".2 .2 .22 1"/></default>',
           '    <default class="wall"><geom type="box" contype="1" conaffinity="14" group="0" rgba=".8 .85 .9 .25"/></default>',
           '  </default>',
           '  <asset>'] + mesh_assets(collision, sorted(fixed)) + ['  </asset>', '  <worldbody>',
           '    <geom name="tiles" type="plane" size="72 72 1" contype="16" conaffinity="46" group="0" rgba=".35 .35 .38 1"/>']
    # Walls: rails 0-2.5 and 9.04-11.54 in up with their faces 70.20 in out; clear panels 2.0-9.4 in up at 70.28
    for side, (sx, sy) in enumerate([(1, 0), (-1, 0), (0, 1), (0, -1)]):
        for name, z0, z1, face in (('rail_low', 0, 2.5, 70.20), ('panel', 2.0, 9.4, 70.28), ('rail_high', 9.04, 11.54, 70.20)):
            t = 1.0
            cx, cy = sx * (face + t / 2), sy * (face + t / 2)
            hx, hy = (t / 2, 72) if sx else (72, t / 2)
            out.append('    <geom name="wall%d_%s" class="wall" pos="%g %g %g" size="%g %g %g"/>' %
                       (side, name, cx, cy, (z0 + z1) / 2, hx, hy, (z1 - z0) / 2))
    for name in sorted(fixed):
        for k, W in enumerate(fixed[name]):
            out.append('    <body name="%s_%d">' % (name, k))
            out += geoms(collision, name, W, 'field', '      ')
            out.append('    </body>')
    out += ['  </worldbody>', '</mujoco>']
    open(os.path.join(MODEL, 'field.xml'), 'w').write('\n'.join(out) + '\n')


def write_pieces(pieces, collision, meshes):
    out = ['<!-- Written by sim3d/tools/build-field.py from the official field CAD. Do not edit by hand. -->',
           '<!-- Every Cup and Pin on the field at the start, plus "preload" (the robot puts it in its claw). -->',
           '<mujoco model="override-pieces">',
           '  <default>',
           '    <!-- ESTIMATE: plastic on plastic and on the tiles. solref: stiff, for the tight fits (0.02 in). -->',
           '    <default class="piece"><geom type="mesh" contype="4" conaffinity="31" group="1" friction="0.4 0.005 0.0001"',
           '      solref="0.004 1" solimp="0.95 0.99 0.02" density="0" rgba=".6 .6 .6 1"/></default>',
           '  </default>',
           '  <asset>'] + mesh_assets(collision, ['cup_half', 'pin_half']) + ['  </asset>', '  <worldbody>']
    # Mass and inertia of each half from its real mesh
    half = {}
    for name in ('cup_half', 'pin_half'):
        # (kg, in, kg in^2) The CAD's meshes have holes, so their volume is that of small hulls round the walls (a little over)
        slices = sector_hulls(meshes[name], revolution_profile(meshes[name]), 24, 24)
        mass = sum(h.volume for h in slices) * PLASTIC_DENSITY
        com = sum(h.volume * h.center_mass for h in slices) / sum(h.volume for h in slices)
        inertia = np.zeros((3, 3))
        for h in slices:
            d = h.center_mass - com
            inertia += h.moment_inertia + h.volume * (d @ d * np.eye(3) - np.outer(d, d))
        half[name] = (mass, com, inertia * PLASTIC_DENSITY, True)
        print('  %s: %.0f g (ESTIMATE)' % (name, mass * 1000))
    shapes = {n: revolution_profile(meshes[n]) for n in ('cup_half', 'pin_half')}

    def ends(name, T):
        # The half's join end and far end on the field
        R, c = axis_frame(shapes[name])
        top = shapes[name]['profile'][-1][0]
        low, high = to_part([[0, 0, 0]], R, c)[0], to_part([[0, 0, top]], R, c)[0]
        join, far = (high, low) if JOIN_END[name] == 'high' else (low, high)
        return (T @ np.append(join, 1))[:3], (T @ np.append(far, 1))[:3]

    preload = None
    for i, p in enumerate(pieces):
        name = p['kind'] + '_half'
        Ts = [np.array(h['T']) for h in p['halves']]
        e = [ends(name, T) for T in Ts]
        # The body's z axis runs from a cup's gray half to its clear half (cups stand either way up on the field:
        # a wall stack's pin is in the gray half), and up a pin
        b = 0 if (p['kind'] == 'cup' and p['halves'][0]['colour'] == 'gray') or (p['kind'] == 'pin' and e[0][1][2] <= e[1][1][2]) else 1
        if p['kind'] == 'cup' and p['halves'][1]['colour'] == 'gray':
            b = 1
        origin = (e[0][0] + e[1][0]) / 2
        z = e[1 - b][1] - e[b][1]
        z /= np.linalg.norm(z)
        x = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
        x -= z * (x @ z)
        x /= np.linalg.norm(x)
        B = np.eye(4)
        B[:3, :3] = np.column_stack([x, np.cross(z, x), z])
        B[:3, 3] = origin
        p['name'] = '%s%02d' % (p['kind'], i)
        p['body'] = B.round(5).tolist()
        p['bottom_half'] = b  # the half on the body's -z side
        # Inertia of both halves about the body's origin, in the body's frame
        mass, com, inertia = 0.0, np.zeros(3), np.zeros((3, 3))
        parts = []
        for T in Ts:
            rel = np.linalg.inv(B) @ T
            m, c, I, _ = half[name]
            cb = (rel @ np.append(c, 1))[:3]
            Rr = rel[:3, :3]
            mass += m
            com += m * cb
            parts.append((m, cb, Rr @ I @ Rr.T))
        com /= mass
        for m, cb, I in parts:
            d = cb - com
            inertia += I + m * (d @ d * np.eye(3) - np.outer(d, d))
        ev = np.linalg.eigvalsh(inertia)
        q = quat(B[:3, :3])
        out.append('    <body name="%s" pos="%.6g %.6g %.6g" quat="%.6g %.6g %.6g %.6g" sleep="init">' %
                   (p['name'], origin[0], origin[1], origin[2], q[0], q[1], q[2], q[3]))
        out.append('      <freejoint/>')
        out.append('      <inertial pos="%.6g %.6g %.6g" mass="%.6g" fullinertia="%.6g %.6g %.6g %.6g %.6g %.6g"/>' %
                   (com[0], com[1], com[2], mass, inertia[0, 0], inertia[1, 1], inertia[2, 2], inertia[0, 1], inertia[0, 2], inertia[1, 2]))
        for T in Ts:
            out += geoms(collision, name, np.linalg.inv(B) @ T, 'piece', '      ')
        out.append('    </body>')
        if p['kind'] == 'pin' and B[2, 2] > 0.99 and not preload:
            preload = out[-(3 + len(Ts) * len(collision[name])):-1]  # its joint, inertia and shapes
    # The preload: one red pin (an inference: see sim3d/README.md), standing off the field until the robot takes it
    out.append('    <body name="preload" pos="-90 0 3.3">')
    out += preload
    out.append('    </body>')
    out.append('  </worldbody>')
    # One weld per piece for the claw (off until it takes that piece; sim3d/engine3d.cpp sets where it holds it)
    out.append('  <equality>')
    for name in [p['name'] for p in pieces] + ['preload']:
        out.append('    <weld name="hold_%s" body1="carriage" body2="%s" active="false" solref="0.01 1"/>' % (name, name))
    out += ['  </equality>', '</mujoco>']
    open(os.path.join(MODEL, 'pieces.xml'), 'w').write('\n'.join(out) + '\n')


def settle(pieces, seconds=1.5):
    # Lets every piece settle onto what it stands on, and writes where it came to rest into pieces.xml: the
    # collision shapes are a little bigger than the real parts in places (the slots for a pin's tabs aren't
    # there, so a pin sits on its tabs), so a piece placed exactly as in the CAD would start a little inside
    # its neighbour and jump when the robot wakes it.
    import mujoco
    world = os.path.join(CACHE, 'settle.xml')
    # (the pieces without their claw welds: there's no robot here)
    alone = os.path.join(CACHE, 'pieces-alone.xml')
    open(alone, 'w').write(re.sub(r'  <equality>.*</equality>\n', '', open(os.path.join(MODEL, 'pieces.xml')).read(), flags=re.S))
    open(world, 'w').write('<mujoco><compiler meshdir="%s"/><option timestep="0.001" gravity="0 0 -386.09" integrator="implicitfast" cone="elliptic"/>'
                           '<include file="%s"/><include file="%s"/></mujoco>' % (
                               os.path.abspath(os.path.join(MODEL, 'meshes')), os.path.abspath(os.path.join(MODEL, 'field.xml')),
                               os.path.abspath(alone)))
    m = mujoco.MjModel.from_xml_path(world)
    d = mujoco.MjData(m)
    ids = [m.body(p['name']).id for p in pieces]
    mujoco.mj_forward(m, d)
    start = np.array([d.xpos[i] for i in ids])
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    rest_pos = np.array([d.xpos[i] for i in ids])
    rest_quat = np.array([d.xquat[i] for i in ids])
    rest_mat = np.array([d.xmat[i].reshape(3, 3) for i in ids])
    for _ in range(500):
        mujoco.mj_step(m, d)
    drift = np.linalg.norm(np.array([d.xpos[i] for i in ids]) - rest_pos, axis=1)
    moved = np.linalg.norm(rest_pos - start, axis=1)
    print('  Settled: pieces moved up to %.2f in from the CAD (median %.3f); in the next 0.5 s up to %.3f in' %
          (moved.max(), np.median(moved), drift.max()))
    path = os.path.join(MODEL, 'pieces.xml')
    xml = open(path).read()
    for k, p in enumerate(pieces):
        B = np.eye(4)
        B[:3, :3] = rest_mat[k]
        B[:3, 3] = rest_pos[k]
        p['body'] = B.round(5).tolist()
        p['settled_in'] = round(float(moved[k]), 3)
        xml = re.sub(r'<body name="%s" pos="[^"]*" quat="[^"]*"' % p['name'],
                     '<body name="%s" pos="%.6g %.6g %.6g" quat="%.6g %.6g %.6g %.6g"' % (p['name'], *rest_pos[k], *rest_quat[k]), xml)
    open(path, 'w').write(xml)


def main():
    scene = load_scene(sys.argv[1])
    os.makedirs(os.path.join(MODEL, 'meshes'), exist_ok=True)
    halves = []
    fixed = collections.defaultdict(list)
    meshes = {}
    for node in scene.graph.nodes_geometry:
        T, g = scene.graph[node]
        key = re.sub(r'_\d+$', '', g)
        if key not in PIECES and key not in FIXED:
            continue
        mesh = scene.geometry[g].copy()
        mesh.apply_scale(INCH)
        W = to_field(T)
        if key in PIECES:
            kind, colour = PIECES[key]
            meshes.setdefault(kind + '_half', mesh)
            centre = W @ np.append((mesh.bounds[0] + mesh.bounds[1]) / 2, 1)
            if abs(centre[0]) > 70.25 or abs(centre[1]) > 70.25:
                continue  # match loads outside the field
            halves.append(dict(kind=kind, colour=colour, T=W.round(5).tolist(), centre=centre[:3].round(3).tolist()))
        else:
            name = FIXED[key]
            meshes.setdefault(name, mesh)
            fixed[name].append(W)

    # Pieces: two halves stacked on one axis make one Cup or one Pin
    pieces, used = [], set()
    for i, a in enumerate(halves):
        if i in used:
            continue
        best = None
        for j, b in enumerate(halves):
            if j == i or j in used or b['kind'] != a['kind']:
                continue
            d = np.subtract(a['centre'], b['centre'])
            gap = np.linalg.norm(d)
            if 2.5 < gap < 4.0 and (best is None or gap < best[0]):
                best = (gap, j)
        if best is None:
            raise SystemExit('A %s half at %s has no other half' % (a['kind'], a['centre']))
        used |= {i, best[1]}
        pieces.append(dict(kind=a['kind'], halves=[a, halves[best[1]]]))
    print('%d cups and %d pins on the field' % (sum(p['kind'] == 'cup' for p in pieces), sum(p['kind'] == 'pin' for p in pieces)))

    # The parts' full meshes, for checking the collision shapes (not committed)
    os.makedirs(CACHE, exist_ok=True)
    for name, mesh in meshes.items():
        mesh.export(os.path.join(CACHE, name + '.stl'))

    # Collision shapes. MuJoCo collides convex shapes only, so a hollow part is cut into slices around its axis,
    # each slice replaced by its convex hull: the inside stays open (a pin can drop into a goal or a cup, a cup
    # can drop over a pin), only a little smaller than the real part (see SLICES). A pin is solid from the outside:
    # its flange and its cone are a hull each. Everything else is its whole convex hull.
    shapes, collision, hulls = {}, {}, {}
    for name, mesh in meshes.items():
        info = revolution_profile(mesh) if name in ROUND else None
        if info:
            shapes[name] = info
        if name in SLICES:
            parts = sector_hulls(mesh, info, SLICES[name][0], cuts=SLICES[name][1])
        elif name in SPLIT_AT:
            parts = height_hulls(mesh, info, SPLIT_AT[name])
        else:
            parts = [mesh.convex_hull]
        parts = [fewer_corners(part) for part in parts]
        if name not in ROUND:
            # The viewer draws the other parts (loaders, toggles) from their collision shapes
            hulls[name] = [dict(v=part.vertices.round(3).flatten().tolist(), f=part.faces.flatten().tolist()) for part in parts]
        collision[name] = []
        for k, part in enumerate(parts):
            file = '%s_%02d.stl' % (name, k) if len(parts) > 1 else name + '.stl'
            part.export(os.path.join(MODEL, 'meshes', file))
            collision[name].append(file[:-4])
        print('  %-13s %2d convex shapes, up to %d corners' % (name, len(parts), max(len(p.vertices) for p in parts)))
    for old in os.listdir(os.path.join(MODEL, 'meshes')):
        if old[:-4] not in sum(collision.values(), []):
            os.remove(os.path.join(MODEL, 'meshes', old))

    write_field(fixed, collision)
    write_pieces(pieces, collision, meshes)
    settle(pieces)

    # Where each fixed part is, for the viewer and the score check
    placed = {name: [W.round(4).tolist() for W in Ws] for name, Ws in fixed.items()}
    json.dump(dict(fixed=placed, shapes=shapes, hulls=hulls), open(os.path.join(MODEL, 'shapes.json'), 'w'))
    json.dump(dict(pieces=pieces), open(os.path.join(MODEL, 'pieces.json'), 'w'))
    # For sim3d/engine3d.cpp: each piece's body name, kind, and the colours of its halves: first the one on the
    # body's -z side, then the +z side (a cup's body runs from its gray half to its clear half; a pin's halves
    # can differ: yellow-red, red-blue, ...)
    with open(os.path.join(MODEL, 'pieces.txt'), 'w') as f:
        f.write('# name kind colour(-z) colour(+z)   (written by sim3d/tools/build-field.py)\n')
        for p in pieces:
            b = p['bottom_half']
            f.write('%s %s %s %s\n' % (p['name'], p['kind'], p['halves'][b]['colour'], p['halves'][1 - b]['colour']))
        f.write('preload pin red red\n')
    print('Wrote sim3d/model/field.xml, pieces.xml, pieces.txt, shapes.json, pieces.json and the meshes')


if __name__ == '__main__':
    main()
