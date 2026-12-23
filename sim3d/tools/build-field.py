# Builds the 3D simulator's field (sim3d/model/) from the official Override field CAD.
#   python3 sim3d/tools/build-field.py "~/Downloads/276-9250-000 (2026-04-26).STEP" [--out DIR] [--settle SECONDS]
# Needs: pip install cascadio trimesh scipy shapely mujoco==4.2.0 (in a virtual environment). Only needed when the field
# CAD changes: the files it writes are committed, so running the simulator never needs it.
#
# Writes (into sim3d/model/, or DIR):
#   field.xml      MuJoCo model of the field: tiles, walls, goals, stands, loaders, toggle mounts (fixed), and the
#                  four toggles (movable: each slides up its mounts' slots and turns about its own axis)
#   meshes/*.stl   the convex shapes it uses, in inches (not the robot_* ones: sim3d/tools/build-robot.py writes those)
#   pieces.xml     every Cup and Pin on the field at the start, plus "preload"
#   pieces.json    every piece: which half is which colour, where each half is (4x4, field inches), the body pose
#   pieces.txt     for sim3d/engine3d.cpp: "name kind colour(-z) colour(+z)", one line per piece, then the preload
#   shapes.json    for the viewer: the outline of each round part (radius by height), the hulls of the other fixed
#                  parts and where they are, and the movable parts ("movable": hulls and coloured faces in each
#                  body's own frame)
#
# Field frame (the code's): x to the right, y up the field, z up from the tile top, inches; the walls' inner
# faces are about 70.2 in from the centre. The CAD is Y up in metres: x = X, y = -Z, z = Y + 11.60 in.
#
# Collision bits (contype / conaffinity), the same in sim3d/model/robot.xml and sim3d/engine3d.cpp: two shapes touch
# if either one's contype shares a bit with the other's conaffinity.
#   fixed field parts 1 / 70 (2+4+64)   tiles 16 / 36 (4+32)   pieces 4 / 23 (1+2+4+16)   toggles 64 / 7 (1+2+4)
#   robot parts 2 / 5 (1+4)             drive wheels 32 / 16
# Fixed parts are in group 0, pieces in group 1 (the robot's ray sensors see groups 0 and 1).
import argparse, json, os, re, collections
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, '..', 'model')
CACHE = os.path.join(HERE, '.cache')
INCH = 39.37007874  # inches per metre
TO_CODE = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 11.60], [0, 0, 0, 1.0]])

# CAD part numbers -> our names. Pieces move; the toggles (bar, end caps, end discs) turn; the rest is fixed.
PIECES = {'276-9250-002_PMS 425c - Dark Gray': ('cup', 'gray'), '276-9250-002_Clear': ('cup', 'clear'),
          '276-9250-001_Yellow': ('pin', 'yellow'), '276-9250-001_PMS 299c (Bright Blue)': ('pin', 'blue'),
          '276-9250-001_PMS 199c (Bright Red)': ('pin', 'red')}
FIXED = {'276-9250-003_Master': 'goal_top', '276-9250-004': 'stand_black', '276-9250-005': 'stand_centre',
         '276-9250-031_Red Loader': 'loader', '276-9250-031_Blue Loader': 'loader', '276-9250-032': 'loader_side',
         '276-9250-034': 'loader_bar',
         # The toggle's two mounts are mirror images of each other, so each part number has its own mesh
         '276-9250-021': 'toggle_mount_021', '276-9250-022': 'toggle_mount_022'}
TOGGLE_PARTS = {'276-9250-023_GREY': 'bar', '276-9250-024': 'cap', '276-9250-027': 'disc'}
# The four toggles, by the wall they're on: the wall's normal into the field
TOGGLES = {'toggle_px': (-1, 0), 'toggle_nx': (1, 0), 'toggle_py': (0, -1), 'toggle_ny': (0, 1)}
# The faces' colours at the start: the game manual v1.1, Appendix A, "Toggle Assembly - Starting Orientation" (p. A15).
# "Red Alliance-side Toggles: Yellow facing up and into the field. Red facing out of the field", and the same with blue
# on the blue side; the third colour rests on the mounts. The drawing shows the two toggles beside the red goals (the
# -x and -y walls) as the red side's. Ken's video of a real flip agrees (~/Downloads/toggle test.mp4: by the red goals,
# rolling the field's side up takes it from blue to red to yellow).
FACE_COLOURS = {'toggle_nx': {'up': 'yellow', 'out': 'red', 'down': 'blue'}, 'toggle_ny': {'up': 'yellow', 'out': 'red', 'down': 'blue'},
                'toggle_px': {'up': 'yellow', 'out': 'blue', 'down': 'red'}, 'toggle_py': {'up': 'yellow', 'out': 'blue', 'down': 'red'}}

# The 3D simulator works in inches, kilograms and seconds (gravity 386.09 in/s^2), so every length in its
# model files reads the same as in the robot's code.
# ESTIMATE: molded plastic, 1.05 g/cm^3. Weigh a Cup and a Pin to check (sim3d/README.md).
PLASTIC_DENSITY = 1050.0 * 0.0254 ** 3  # kg/in^3
# ESTIMATE: the toggle's bar, end caps and discs are plastic of the same density (the CAD and the notebook give no
# material; the caps take thread-cutting screws for plastic). Its steel screws and nuts (about 10 small parts) are
# left out.
TOGGLE_DENSITY = PLASTIC_DENSITY
# In the CAD the cap's bosses sit on the bottoms of the mounts' slots (lift 0) with the bar's resting face 0.0055 in
# above the mounts' plates. The lift's range starts LIFT_BELOW under that, so the bar comes down onto the plates and
# rests on its face (it can't turn without lifting), not on the bottoms of the slots. A model choice, not a measurement.
LIFT_BELOW = 0.01
# Stiffness of the toggles' contacts and of their slots' top ends (MuJoCo solref): ESTIMATE, stiff like the pieces'.
# MuJoCo's default 0.02 s let a hard spin push the bar 0.4 in past the top of its slot and 0.2 in into a mount plate.
TOGGLE_SOLREF = "0.004 1"
# The bar's friction on its mounts, fitted to Ken's video of a real flip (~/Downloads/toggle test.mp4, 30 frames/s). The
# widths of its coloured faces give the bar's angle in each frame: 30.0, 30.0, 26.5, 16.5 and 0 degrees past its seat
# at 3.867, 3.900, 3.933, 3.967 and 4.000 s. The same drop here fits best at 0.07 (0.2 degrees rms), within 1.1 from 0.00
# to 0.16, 5 degrees off at 0.20; at 0.3 and above the bar never falls: its rounded corners (0.5 in radius) let friction
# hold it up at any angle from about 25 degrees, which a real one doesn't do. It covers the caps in their slots too (the
# lift joint has no friction of its own). The robot's arms still touched the bar as it fell, so it isn't a clean test.
MOUNT_FRICTION = 0.07
# The foam tiles' friction for the pieces: ESTIMATE. No measured value for plastic on the tiles' EVA foam was found
# (dry EVA is grippy: a study measured about 1.2 against a surface its summary doesn't name; PMC9571719). It matters:
# with the claw pulling a standing pin in, the pin stays up and is held from 0.6 up, and tips over at 0.5 and below
# (sim3d/tools/mechtest claw). Measure it: sim3d/README.md, "Estimates".
TILE_FRICTION = 0.8

ROUND = ('goal_top', 'stand_black', 'stand_centre', 'cup_half', 'pin_half')
# Hollow round parts are cut into slices round their axis, and across into bands, and each piece is replaced by
# its convex hull, so the inside stays open (a pin drops into a goal or a cup, a cup drops over a pin).
#  - The bands are cut where the part's outline bends the wrong way for a hull (a step, a flange, a lip), chosen
#    from the part's own outline (choose_cuts): within a band, the hull reaches no more than TOL (outside, bore)
#    past the part's outline (its largest radius at each height) or into its bore (the bore's smallest radius).
#  - A slice's hull is flat on the inside, which would make a round bore narrower by r * (1 - cos(180 / slices)).
#    So the bore's points are moved out by 1 / cos(180 / slices): the hull's flat face then touches the real bore
#    at the middle of each slice, and the bore is nowhere narrower than the real one (up to that much wider at the
#    slices' edges: 0.006 in at a goal's narrowest, 0.013 in at its mouth with 24 slices).
#  - The CAD's meshes are themselves flat between points on the real surface, up to 0.016 in inside a goal's bore.
#    Where the bore is round (all directions within 0.03 in at that height), its points are first put on the real
#    bore (the largest innermost crossing): without this, a pin on a goal sat 0.13-0.19 in too high, because the
#    pin's cone and the goal's bore have about the same slope (a radius 0.03 in too small lifts the pin 0.15 in).
#    A cup's lobed bore is not round: its points only move out by 1 / cos(180 / slices).
#  - Slices: (in the first band, in the others). A cup's first band is its rim, where a pin's flange sits.
# A pin is solid from the outside: it's cut into bands only, a hull each.
SLICES = {'goal_top': (24, 24), 'cup_half': (16, 12)}
TOL = {'goal_top': (0.01, 0.01), 'cup_half': (0.02, 0.01), 'pin_half': (0.004, None)}
MIN_BAND = 0.01
# Where the two halves of a piece meet: a cup's halves at their narrow ends, a pin's at their flanges. Each half
# reaches a little past the join into the other one (a pin's tabs, a cup's socket); its collision shape stops at
# the join, where the other half's takes over.
# The match loads' row, outside the left wall by red's corner loader (field inches)
MATCH_LOADS = 7
MATCH_LOAD_ROW_X, MATCH_LOAD_ROW_Y, MATCH_LOAD_ROW_STEP = -82.0, -64.0, 4.0
JOIN_END = {'cup_half': 'high', 'pin_half': 'low'}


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


def h4(R, p=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def outline_centroid(segs):
    # The middle of a section's outline (its edges weighted by length): on the axis for a part with 3- or 4-fold
    # symmetry round it. (The middle of the bounding box isn't, for a pin: 0.069 in off.)
    L = np.linalg.norm(segs[:, 0] - segs[:, 1], axis=1)
    return ((segs[:, 0] + segs[:, 1]) / 2 * L[:, None]).sum(0) / L.sum()


def revolution_profile(mesh, steps=60):
    # Round parts: inner and outer radius by height along the part's own axis (the one whose two cross directions
    # are the same size), and where the axis is. The radii are for the viewer only.
    v = mesh.vertices
    lo, hi = v.min(0), v.max(0)
    size = hi - lo
    axis = min(range(3), key=lambda a: abs(size[(a + 1) % 3] - size[(a + 2) % 3]))
    o = [(axis + 1) % 3, (axis + 2) % 3]
    c = (lo + hi) / 2
    normal = np.eye(3)[axis]
    cs = []
    for f in (0.3, 0.5, 0.7):
        s = trimesh.intersections.mesh_plane(mesh, normal, c * (1 - normal) + normal * (lo[axis] + f * size[axis]))
        if len(s):
            cs.append(outline_centroid(s)[o])
    c[o] = np.mean(cs, axis=0)
    pts, _ = trimesh.sample.sample_surface(mesh, 200000, seed=1)
    r = np.hypot(pts[:, o[0]] - c[o[0]], pts[:, o[1]] - c[o[1]])
    h = pts[:, axis] - lo[axis]
    rows = []
    for z in np.linspace(0, size[axis], steps):
        m = np.abs(h - z) < size[axis] / steps
        if m.sum() > 10:
            rows.append([round(float(z), 3), round(float(np.percentile(r[m], 2)), 3), round(float(np.percentile(r[m], 98)), 3)])
    return dict(axis=int(axis), axis_low=float(lo[axis]), centre=[float(x) for x in c], profile=rows)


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


def in_axis_frame(mesh, info):
    R, c = axis_frame(info)
    m = mesh.copy()
    m.apply_translation(-c)
    m.apply_transform(h4(R))
    return m


def radial_profile(m, heights):
    # For a part in its axis frame: at each height, the bore (the innermost crossing of rays from the axis, the
    # smallest over 360 directions, and the largest), and the outside (the outermost crossing, the largest over the
    # directions). The CAD's meshes are flat between points on the real surface (up to 0.016 in inside it on a goal's
    # bore), so for a round bore the largest innermost crossing is the real bore.
    angs = np.radians(np.arange(0, 360, 1) + 0.37)  # (0.37: a ray along a slice boundary can miss the faces on it)
    D = np.column_stack([np.cos(angs), np.sin(angs)])
    r_in, r_out, r_in_max = [], [], []
    for z in heights:
        s = trimesh.intersections.mesh_plane(m, [0, 0, 1], [0, 0, z])
        if not len(s):
            r_in.append(np.nan)
            r_out.append(np.nan)
            r_in_max.append(np.nan)
            continue
        a, ed = s[:, 0, :2], s[:, 1, :2] - s[:, 0, :2]
        den = -D[:, :1] * ed[None, :, 1] + D[:, 1:] * ed[None, :, 0]
        with np.errstate(all='ignore'):
            r = (-a[None, :, 0] * ed[None, :, 1] + a[None, :, 1] * ed[None, :, 0]) / den
            u = (D[:, :1] * a[None, :, 1] - D[:, 1:] * a[None, :, 0]) / den
        ok = (np.abs(den) > 1e-12) & (u >= 0) & (u <= 1) & (r > 0.02)
        hit = ok.any(1)
        r_in.append(np.where(ok, r, np.inf).min(1)[hit].min())
        r_in_max.append(np.where(ok, r, np.inf).min(1)[hit].max())
        r_out.append(np.where(ok, r, -np.inf).max(1)[hit].max())
    return np.array(r_in), np.array(r_out), np.array(r_in_max)


def envelope_error(h, r, upper):
    # How far the convex hull of the points (h, r) reaches past them: above (upper) or below
    pts = sorted(zip(h, r if upper else -np.asarray(r)))
    hull = []
    for p in pts:  # upper hull, monotone chain
        while len(hull) >= 2 and (hull[-1][0] - hull[-2][0]) * (p[1] - hull[-2][1]) - (hull[-1][1] - hull[-2][1]) * (p[0] - hull[-2][0]) >= 0:
            hull.pop()
        hull.append(p)
    hx, hy = zip(*hull)
    return float(np.max(np.interp([p[0] for p in pts], hx, hy) - np.array([p[1] for p in pts])))


def choose_cuts(m, lo, hi, tol):
    # Heights (in the axis frame) to cut a part into bands, going up from lo, so that each band's hull reaches no more
    # than tol[0] outside the part's outline and (with a bore) tol[1] into its bore, where it can: no band is under
    # MIN_BAND tall.
    h = np.arange(lo + 0.001, hi - 0.0005, 0.005)
    r_in, r_out, r_in_max = radial_profile(m, h)
    ok = np.isfinite(r_out)
    h, r_in, r_out, r_in_max = h[ok], r_in[ok], r_out[ok], r_in_max[ok]

    def err(s, e):  # band from sample s to sample e
        x = envelope_error(h[s:e + 1], r_out[s:e + 1], True) / tol[0]
        return x if tol[1] is None else max(x, envelope_error(h[s:e + 1], r_in[s:e + 1], False) / tol[1])
    ends, s = [], 0
    for e in range(2, len(h)):
        if err(s, e) > 1 and h[e - 1] - h[s] >= MIN_BAND:
            ends.append(e - 1)
            s = e - 1
    if ends and h[-1] - h[ends[-1]] < MIN_BAND:
        ends.pop()
    # Then move each cut to where its two bands come out best (a cut at a step goes to the step's top or bottom)
    k = int(round(MIN_BAND / 0.005))
    for _ in range(2):
        for i in range(len(ends)):
            s = ends[i - 1] if i else 0
            e = ends[i + 1] if i + 1 < len(ends) else len(h) - 1
            ends[i] = min(range(max(s + k, ends[i] - 12), min(e - k, ends[i] + 12) + 1), key=lambda c: (max(err(s, c), err(c, e)), abs(c - ends[i])))
    cuts = [round(float(h[c]), 4) for c in ends]
    edges = [0] + ends + [len(h) - 1]
    worst = [round(err(a, b) * t, 4) for a, b in zip(edges[:-1], edges[1:]) for t in [tol[0]]]
    return cuts, (h, r_in, r_out, r_in_max), worst


def sector_hulls(mesh, info, slices, lo, hi, tol):
    # A hollow round part: slices round its axis, bands across; the bore's points moved out (see SLICES)
    m = in_axis_frame(mesh, info)
    cuts, (ph, p_in, p_out, p_in_max), worst = choose_cuts(m, lo, hi, tol)
    # The real bore at each height (p_in_max), and the smallest of it at the next samples up and down (0.005 in
    # apart): at a step (a cup's lip) a point on the narrow side must not be pushed out to the wide side's bore
    near_min = lambda x: np.min([np.r_[x[:1], x[:-1]], x, np.r_[x[1:], x[-1:]]], axis=0)
    real_low, bore_low = near_min(p_in_max), near_min(p_in)
    edges = [lo] + cuts + [hi]
    hulls = []
    for j, (b0, b1) in enumerate(zip(edges[:-1], edges[1:])):
        n = slices[0] if j == 0 else slices[1]
        band = trimesh.intersections.slice_mesh_plane(m, [0, 0, 1], [0, 0, b0], cap=False)
        band = trimesh.intersections.slice_mesh_plane(band, [0, 0, -1], [0, 0, b1], cap=False)
        for k in range(n):
            a0, a1 = 2 * np.pi * k / n, 2 * np.pi * (k + 1) / n
            part = trimesh.intersections.slice_mesh_plane(band, [-np.sin(a0), np.cos(a0), 0], [0, 0, 0], cap=False)
            part = trimesh.intersections.slice_mesh_plane(part, [np.sin(a1), -np.cos(a1), 0], [0, 0, 0], cap=False)
            if len(part.vertices) < 4:
                continue
            v = trimesh.convex.convex_hull(part.vertices).vertices.copy()
            r = np.hypot(v[:, 0], v[:, 1])
            bore = np.interp(v[:, 2], ph, p_in)
            on_bore = r < bore + 0.02
            # A round bore (all directions within 0.03 in): its points onto the real bore (never inward), then out by
            # 1 / cos. Else (a cup's lobes): just out by 1 / cos.
            real = np.minimum(np.interp(v[:, 2], ph, p_in_max), np.interp(v[:, 2], ph, real_low) + 0.005)
            round_ = real - np.interp(v[:, 2], ph, bore_low) < 0.03
            grow = np.where(round_, np.maximum(real / r, 1), 1) / np.cos(np.pi / n)
            v[on_bore, :2] *= grow[on_bore, None]
            hull = trimesh.convex.convex_hull(v)
            hulls.append(trimesh.Trimesh(to_part(hull.vertices, *axis_frame(info)), hull.faces))
    return hulls, (cuts, worst)


def band_hulls(mesh, info, lo, hi, tol):
    # A solid round part (a pin): bands across, a hull each
    m = in_axis_frame(mesh, info)
    cuts, _, worst = choose_cuts(m, lo, hi, tol)
    edges = [lo] + cuts + [hi]
    hulls = []
    for b0, b1 in zip(edges[:-1], edges[1:]):
        part = trimesh.intersections.slice_mesh_plane(m, [0, 0, 1], [0, 0, b0], cap=False)
        part = trimesh.intersections.slice_mesh_plane(part, [0, 0, -1], [0, 0, b1], cap=False)
        hull = trimesh.convex.convex_hull(part.vertices)
        hulls.append(trimesh.Trimesh(to_part(hull.vertices, *axis_frame(info)), hull.faces))
    return hulls, (cuts, worst)


def fewer_corners(hull, most=128, n=160):
    # A hull with very many corners (rounded edges in the CAD) slows collisions down. Keep the corners that reach
    # furthest in n directions spread over a sphere.
    if len(hull.vertices) <= most:
        return hull
    i = np.arange(n) + 0.5
    phi, theta = np.arccos(1 - 2 * i / n), np.pi * (1 + 5 ** 0.5) * i
    dirs = np.column_stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)])
    keep = np.unique(np.argmax(hull.vertices @ dirs.T, axis=0))
    return trimesh.convex.convex_hull(hull.vertices[keep])


def hull_json(part):
    return dict(v=np.asarray(part.vertices).round(4).flatten().tolist(), f=np.asarray(part.faces).flatten().tolist())


def mesh_assets(collision, names):
    return ['    <mesh name="%s" file="%s.stl"/>' % (f, f) for n in names for f in collision[n]]


def geoms(collision, name, T, cls, prefix):
    # The geoms for one part placed at T (4x4, inches) in its body's frame
    q = quat(T[:3, :3])
    p = T[:3, 3]
    return ['%s<geom class="%s" mesh="%s" pos="%.6g %.6g %.6g" quat="%.6g %.6g %.6g %.6g"/>' %
            (prefix, cls, f, p[0], p[1], p[2], q[0], q[1], q[2], q[3]) for f in collision[name]]


# ------------------------------------------------------------------------------------------------- the toggles

def build_toggles(found, mount_meshes):
    # found: TOGGLE_PARTS name -> [(mesh in its own frame, W)], plus the mounts' placements.
    # Each toggle's body: origin on its axis, x along the wall (x cross y = up), y into the field, z up.
    # Returns the toggles, the mounts' two convex pieces (plate and legs; end ear) in each mount's own frame, and
    # what was measured.
    bars = found['bar']
    toggles = {}
    for name, (nx, ny) in TOGGLES.items():
        n_in = np.array([nx, ny, 0.0])
        a = np.cross(n_in, [0, 0, 1.0])
        R = np.column_stack([a, n_in, [0, 0, 1.0]])
        # The bar's own origin is on its axis (measured: the bar's, both end caps' and both axial screws' origins
        # lie on one line along the wall; it is the middle of the bar's triangle and of the caps' round bosses)
        mesh, W = min(bars, key=lambda b: np.linalg.norm(b[1][:3, 3][:2] + n_in[:2] * 71.45))
        P = W[:3, 3].copy()
        B = h4(R, P)
        Binv = np.linalg.inv(B)

        def local(mesh, W):
            return mesh.vertices @ (Binv @ W)[:3, :3].T + (Binv @ W)[:3, 3]
        near = lambda W: np.linalg.norm(W[:3, 3] - P) < 20
        bar_v = local(mesh, W)
        caps = [local(m, Wc) for m, Wc in found['cap'] if near(Wc)]
        discs = [local(m, Wd) for m, Wd in found['disc'] if near(Wd)]
        assert len(caps) == 2 and len(discs) == 2, name
        toggles[name] = dict(B=B, bar=bar_v, bar_faces=mesh.faces, caps=caps, discs=discs)
    # The mounts: split each part's mesh into the plate with its legs (the bar rests on the plate) and the end ear
    # with the slot the cap's boss runs in. Both are fixed; the ear doesn't touch its own toggle (the slide joint
    # stands in for the slot). The split is just past the end of the cap's flange (measured: the flange ends 12.996 in
    # along, the mount's plate bends up into the ear from 13.003), so the plate's hull stays flat under the bar.
    t0 = next(iter(toggles.values()))
    bar_v, caps, discs = t0['bar'], t0['caps'], t0['discs']
    flange_end = max(float(np.abs(c[:, 0])[np.hypot(c[:, 1], c[:, 2]) > 0.6].max()) for c in caps)
    split = flange_end + 0.003  # a model choice: 0.003 in past the flange, before the plate bends up
    Binv0 = np.linalg.inv(t0['B'])
    mounts = {}
    for name, (mesh, Ws) in mount_meshes.items():
        W = min(Ws, key=lambda W: np.linalg.norm(W[:3, 3] - t0['B'][:3, 3]))
        v = mesh.vertices @ (Binv0 @ W)[:3, :3].T + (Binv0 @ W)[:3, 3]  # in toggle t0's body frame
        along = np.abs(v[:, 0])
        mounts[name] = dict(plate=trimesh.convex.convex_hull(mesh.vertices[along < split]),
                            ear=trimesh.convex.convex_hull(mesh.vertices[along >= split]),
                            ear_face=float(along[v[:, 2] > 0.3].min()), slot=v)
    # Shapes in the body frame (from the first toggle; the others are the same to 0.01 in, checked below)
    ear_from = min(m['ear_face'] for m in mounts.values())  # the ear's inside face
    flange = np.vstack([c[np.abs(c[:, 0]) <= flange_end] for c in caps])
    bar_hull = trimesh.convex.convex_hull(np.vstack([bar_v, flange]))
    disc_from = min(np.abs(d[:, 0]).min() for d in discs)
    bosses = [trimesh.convex.convex_hull(c[np.abs(c[:, 0]) > flange_end]) for c in caps]
    boss_r = max(float(np.hypot(c[:, 1], c[:, 2])[(np.abs(c[:, 0]) > ear_from + 0.02) & (np.abs(c[:, 0]) < disc_from - 0.02)].max()) for c in caps)
    disc_hulls = [trimesh.convex.convex_hull(d) for d in discs]
    # (the red-side and blue-side bars are turned differently in the CAD, so compare their outsides: how far each
    # reaches in 500 directions)
    dirs = trimesh.sample.sample_surface_sphere(500) if hasattr(trimesh.sample, 'sample_surface_sphere') else \
        np.random.default_rng(1).normal(size=(500, 3))
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    for name, t in toggles.items():
        d = np.abs((t['bar'] @ dirs.T).max(0) - (bar_v @ dirs.T).max(0)).max()
        assert d < 0.01, (name, d)
    # The slot: the boss (radius boss_r) sits at its round bottom; find the straight line it can slide up furthest
    # (sections of the ear half-way through it)
    m = mounts['toggle_mount_021']
    mm = trimesh.Trimesh(m['slot'], mount_meshes['toggle_mount_021'][0].faces, process=False)
    side = 1 if mm.vertices[:, 0].mean() > 0 else -1
    segs = trimesh.intersections.mesh_plane(mm, [1, 0, 0], [side * (m['ear_face'] + 0.05), 0, 0])[:, :, 1:]
    mid = segs.mean(1)
    segs = segs[np.hypot(mid[:, 0], mid[:, 1]) < 1.0]
    a, b = segs[:, 0], segs[:, 1]

    def clearance(p):
        ab = b - a
        t = np.clip(((p - a) * ab).sum(1) / ((ab * ab).sum(1) + 1e-12), 0, 1)
        return np.hypot(*(a + t[:, None] * ab - p).T).min() - boss_r
    best = (0, 0)
    for lean in np.radians(np.arange(-25, 25.01, 0.25)):
        d = np.array([-np.sin(lean), np.cos(lean)])  # (into the field, up): + lean = leaning out of the field
        t = 0.0
        while t < 1.0 and clearance(d * (t + 0.005)) > -0.004:
            t += 0.005
        if t > best[0]:
            best = (t, lean)
    travel, lean = best
    measured = dict(boss_r=boss_r, ear_from=ear_from, flange_end=flange_end, split=split, slot_lean_deg=float(np.degrees(lean)), slot_travel=float(travel),
                    clearance_at_rest=float(clearance(np.zeros(2))))
    # The faces: the bar's three flats (from its outline across the axis)
    from scipy.spatial import ConvexHull
    pts = bar_v[:, 1:]
    hull2 = ConvexHull(pts)
    half_len = float(np.abs(bar_v[:, 0]).max())
    faces = []
    for eq in hull2.equations:
        n2, off = eq[:2], -eq[2]
        on = pts[np.abs(pts @ n2 - off) < 0.003]
        tdir = np.array([-n2[1], n2[0]])
        w = on @ tdir
        if w.max() - w.min() < 0.8 or any(np.allclose(n2, f['n2'], atol=1e-3) for f in faces):
            continue
        kind = 'up' if n2[1] > 0.3 else 'down' if n2[1] < -0.3 else 'out'
        faces.append(dict(n2=n2, off=off, w=(w.min(), w.max()), kind=kind, tdir=tdir))
    assert sorted(f['kind'] for f in faces) == ['down', 'out', 'up'], [f['kind'] for f in faces]
    face_json = []
    for f in faces:
        c = f['n2'] * (f['off'] + 0.01)  # drawn 0.01 in proud of the face, so it shows over the hull
        quad = [[s * half_len, *(c + f['tdir'] * f['w'][k])] for s, k in ((-1, 0), (1, 0), (1, 1), (-1, 1))]
        face_json.append(dict(kind=f['kind'], quad=np.round(quad, 4).tolist()))
        measured['face_' + f['kind']] = dict(normal=np.round([0, *f['n2']], 4).tolist(), from_axis=round(float(f['off']), 4),
                                             centre=np.round([0, *(f['n2'] * f['off'] + f['tdir'] * np.mean(f['w']))], 4).tolist(),
                                             width=round(float(f['w'][1] - f['w'][0]), 4))
    measured['half_length'] = half_len
    measured['corner_r'] = float(np.hypot(pts[:, 0], pts[:, 1]).max())
    # Mass and inertia (ESTIMATE: TOGGLE_DENSITY). The bar is a hollow tube: its section at the middle, extruded.
    import shapely
    # (its section's outside and inside are both convex: the shell between them)
    sec = trimesh.intersections.mesh_plane(trimesh.Trimesh(bar_v, t0['bar_faces'], process=False), [1, 0, 0], [0, 0, 0])
    pts = sec.reshape(-1, 3)[:, 1:]
    outer = shapely.MultiPoint(pts).convex_hull
    inner_pts = pts[shapely.distance(outer.exterior, shapely.points(pts)) > 0.05]
    shell = outer.difference(shapely.MultiPoint(inner_pts).convex_hull)
    area = shell.area
    step = 0.004  # a grid over the section, about the axis (the section's frame has the axis at 0, 0)
    xs = np.arange(-1.4, 1.4, step)
    X, Y = np.meshgrid(xs, xs)
    inside = shapely.contains_xy(shell, X, Y)
    X, Y = X[inside], Y[inside]
    J2 = float((X ** 2 + Y ** 2).sum() * step ** 2)  # polar second moment about the axis (in^4)
    L = 2 * half_len
    m_bar = TOGGLE_DENSITY * area * L
    vol = lambda v_, f_: abs(trimesh.Trimesh(v_, f_, process=False).volume)
    cap_f = found['cap'][0][0].faces
    disc_f = found['disc'][0][0].faces
    m_caps = [TOGGLE_DENSITY * vol(c, cap_f) for c in caps]
    m_discs = [TOGGLE_DENSITY * vol(d, disc_f) for d in discs]
    k2 = J2 / area  # the caps' material, spread round the axis like the bar's (ESTIMATE)
    disc_r = max(float(np.hypot(d[:, 1], d[:, 2]).max()) for d in discs)
    I = np.zeros(3)
    # (the section is the same every 120 degrees round the axis, so it has the same second moment, J2 / 2, about
    # every line across it)
    # (the discs as solid discs of their largest radius: ESTIMATE, they weigh 2 g in all)
    I[0] = TOGGLE_DENSITY * L * J2 + sum(m_caps) * k2 + sum(md * disc_r ** 2 / 2 for md in m_discs)
    I[1] = I[2] = m_bar * L ** 2 / 12 + TOGGLE_DENSITY * L * J2 / 2
    for mc, c in zip(m_caps + m_discs, caps + discs):
        xc = float(c[:, 0].mean())
        I[1] += mc * xc ** 2
        I[2] += mc * xc ** 2
    mass = m_bar + sum(m_caps) + sum(m_discs)
    measured.update(mass=mass, mass_bar=m_bar, mass_caps=sum(m_caps), mass_discs=sum(m_discs), inertia=I.tolist(),
                    bar_section_area=area)
    shapes = dict(bar=bar_hull, boss_a=bosses[0], boss_b=bosses[1], disc_a=disc_hulls[0], disc_b=disc_hulls[1])
    return toggles, mounts, shapes, face_json, measured


# ------------------------------------------------------------------------------------------------- writing

def write_field(out_dir, fixed, collision, toggles, tshapes, tmeasured, mount_bodies):
    m = tmeasured
    lean = np.radians(m['slot_lean_deg'])
    out = ['<!-- Written by sim3d/tools/build-field.py from the official field CAD. Do not edit by hand. -->',
           '<mujoco model="override-field">',
           '  <default>',
           '    <!-- Collision bits (contype, conaffinity): fixed field parts 1 / 70, tiles 16 / 36, pieces 4 / 23,',
           '         toggles 64 / 7, robot parts 2 / 5, drive wheels 32 / 16. Two shapes touch if either one\'s contype',
           '         shares a bit with the other\'s conaffinity. sim3d/model/robot.xml and sim3d/engine3d.cpp use the same',
           '         bits. -->',
           '    <default class="field"><geom type="mesh" contype="1" conaffinity="70" group="0" rgba=".2 .2 .22 1"/></default>',
           '    <!-- The toggles\' mounts. Friction %g: fitted to a video of a real flip (MOUNT_FRICTION in build-field.py).' % MOUNT_FRICTION,
           '         priority 2, above the toggles\' and the pieces\', so it is what they use here; a flap (2 as well) keeps its own,',
           '         larger one -->',
           '    <default class="mount"><geom type="mesh" contype="1" conaffinity="70" group="0" friction="%g 0.005 0.0001"' % MOUNT_FRICTION,
           '      solref="%s" priority="2" rgba=".2 .2 .22 1"/></default>' % TOGGLE_SOLREF,
           '    <default class="wall"><geom type="box" contype="1" conaffinity="70" group="0" rgba=".8 .85 .9 .25"/></default>',
           '    <!-- The toggles. ESTIMATE: friction 0.4, the same as the pieces (the CAD and the notebook give no',
           '         material for the bar or the mounts), and stiff contacts (solref %s). priority 1: a contact with a' % TOGGLE_SOLREF,
           '         part of lower priority (the field\'s parts, default friction 1.0) uses the toggle\'s friction and solref;',
           '         a part with priority 2 (the robot\'s rollers and flaps) uses its own. -->',
           '    <default class="toggle"><geom type="mesh" contype="64" conaffinity="7" group="0" friction="0.4 0.005 0.0001"',
           '      solref="%s" priority="1" rgba=".36 .39 .44 1"/></default>' % TOGGLE_SOLREF,
           '  </default>',
           '  <asset>'] + mesh_assets(collision, sorted(fixed)) + \
          ['    <mesh name="toggle_%s" file="toggle_%s.stl"/>' % (k, k) for k in tshapes] + ['  </asset>', '  <worldbody>',
           '    <!-- The tiles: only the pieces and the robot\'s wheels touch them. priority 2: a piece on them uses this friction',
           '         (ESTIMATE %g, foam) and the pieces\' stiffness; the wheels (priority 3) stay frictionless -->' % TILE_FRICTION,
           '    <geom name="tiles" type="plane" size="72 72 1" contype="16" conaffinity="36" group="0" friction="%g 0.005 0.0001"' % TILE_FRICTION,
           '      solref="0.004 1" solimp="0.95 0.99 0.02" priority="2" rgba=".35 .35 .38 1"/>']
    # Walls: rails 0-2.5 and 9.04-11.54 in up with their faces 70.20 in out; clear panels 2.0-9.4 in up at 70.28
    for side, (sx, sy) in enumerate([(1, 0), (-1, 0), (0, 1), (0, -1)]):
        for name, z0, z1, face in (('rail_low', 0, 2.5, 70.20), ('panel', 2.0, 9.4, 70.28), ('rail_high', 9.04, 11.54, 70.20)):
            t = 1.0
            cx, cy = sx * (face + t / 2), sy * (face + t / 2)
            hx, hy = (t / 2, 72) if sx else (72, t / 2)
            out.append('    <geom name="wall%d_%s" class="wall" pos="%g %g %g" size="%g %g %g"/>' %
                       (side, name, cx, cy, (z0 + z1) / 2, hx, hy, (z1 - z0) / 2))
    for name in sorted(fixed):
        if name.startswith('toggle_mount'):
            continue
        for k, W in enumerate(fixed[name]):
            out.append('    <body name="%s_%d">' % (name, k))
            out += geoms(collision, name, W, 'field', '      ')
            out.append('    </body>')
    # The toggle mounts: the plate and legs, and the end ear, each its own body (so the ear can be kept off its
    # toggle: the slide joint stands in for the slot)
    for body, kind, W, piece in mount_bodies:
        out.append('    <body name="%s">' % body)
        out += geoms({kind: [collision[kind][piece]]}, kind, W, 'mount', '      ')
        out.append('    </body>')
    # The toggles
    I = m['inertia']
    out.append('    <!-- The toggles (measured from the CAD: %s). Each rests on its two mounts\' sloping plates; it can turn' % (
        'bar %.3f in long, flats %.4f in from its axis, corners %.4f' % (2 * m['half_length'], m['face_up']['from_axis'], m['corner_r'])))
    out.append('         about its axis and its caps\' bosses (radius %.3f) can slide up the mounts\' slots, %.3f in, leaning %.1f deg' % (
        m['boss_r'], m['slot_travel'], m['slot_lean_deg']))
    out.append('         out of the field. Mass %.3f kg ESTIMATE (CAD volume x %.2f g/cm^3, plastic: see build-field.py). -->' % (
        m['mass'], TOGGLE_DENSITY / 0.0254 ** 3 / 1000))
    for name, t in toggles.items():
        B = t['B']
        q = quat(B[:3, :3])
        out.append('    <body name="%s" pos="%.6g %.6g %.6g" quat="%.6g %.6g %.6g %.6g" sleep="init">' % (name, *B[:3, 3], *q))
        out.append('      <!-- mass and inertia ESTIMATE (the plastic\'s density); the lift range starts %g below the CAD pose' % LIFT_BELOW)
        out.append('           (a model choice: so the bar comes down onto its plates); the face sites\' colours: the game manual, p. A15 -->')
        out.append('      <inertial pos="0 0 0" mass="%.6g" diaginertia="%.6g %.6g %.6g"/>' % (m['mass'], *I))
        out.append('      <joint name="%s_lift" type="slide" axis="0 %.6g %.6g" range="%g %.4g" limited="true" solreflimit="%s"/>' % (
            name, -np.sin(lean), np.cos(lean), -LIFT_BELOW, m['slot_travel'], TOGGLE_SOLREF))
        out.append('      <joint name="%s_turn" type="hinge" axis="1 0 0" limited="false"/>' % name)
        for k in tshapes:
            out.append('      <geom name="%s_%s" class="toggle" mesh="toggle_%s"/>' % (name, k, k))
        # A site at the middle of each face, named by its colour (sim3d/engine3d.cpp: the highest is the colour on top)
        for kind in ('up', 'down', 'out'):
            out.append('      <site name="%s_face_%s" pos="%.6g %.6g %.6g" size="0.05" group="5"/>' % (
                name, FACE_COLOURS[name][kind], *m['face_' + kind]['centre']))
        out.append('    </body>')
    out.append('  </worldbody>')
    out.append('  <contact>')
    for body, kind, W, piece in mount_bodies:
        if piece == 1:
            out.append('    <exclude body1="%s" body2="%s"/>' % (body_toggle(body), body))
    out += ['  </contact>', '</mujoco>']
    open(os.path.join(out_dir, 'field.xml'), 'w').write('\n'.join(out) + '\n')


def body_toggle(body):
    # toggle_ear_px_021 -> toggle_px
    return 'toggle_' + body.split('_')[2]


def write_pieces(out_dir, pieces, collision, meshes, shapes):
    out = ['<!-- Written by sim3d/tools/build-field.py from the official field CAD. Do not edit by hand. -->',
           '<!-- Every Cup and Pin on the field at the start, plus "preload" (the robot puts it in its claw). -->',
           '<mujoco model="override-pieces">',
           '  <default>',
           '    <!-- ESTIMATE: plastic on plastic, and on the robot\'s metal. solref: stiff, for the tight fits (0.02 in). priority 1:',
           '         against the field\'s parts and the robot\'s frame (friction 1.0 and 0.3, solref 0.02) these are what apply;',
           '         on the tiles (priority 2) the tiles\' friction;',
           '         against a toggle (priority 1 too) the larger friction and the mean solref; the robot\'s rollers and',
           '         flaps (priority 2) use their own. -->',
           '    <default class="piece"><geom type="mesh" contype="4" conaffinity="23" group="1" friction="0.4 0.005 0.0001"',
           '      solref="0.004 1" solimp="0.95 0.99 0.02" priority="1" density="0" rgba=".6 .6 .6 1"/></default>',
           '  </default>',
           '  <asset>'] + mesh_assets(collision, ['cup_half', 'pin_half']) + ['  </asset>', '  <worldbody>']
    # Mass and inertia of each half from its real mesh
    half = {}
    for name in ('cup_half', 'pin_half'):
        # (kg, in, kg in^2) The CAD's meshes have holes, so their volume is that of small hulls round the walls (a little over)
        m = in_axis_frame(meshes[name], shapes[name])
        slices = []
        top = m.vertices[:, 2].max()
        for k in range(24):
            a0, a1 = 2 * np.pi * k / 24, 2 * np.pi * (k + 1) / 24
            part = trimesh.intersections.slice_mesh_plane(m, [-np.sin(a0), np.cos(a0), 0], [0, 0, 0], cap=False)
            part = trimesh.intersections.slice_mesh_plane(part, [np.sin(a1), -np.cos(a1), 0], [0, 0, 0], cap=False)
            for b in range(24):
                band = trimesh.intersections.slice_mesh_plane(part, [0, 0, 1], [0, 0, top * b / 24 - (1 if b == 0 else 0)], cap=False)
                band = trimesh.intersections.slice_mesh_plane(band, [0, 0, -1], [0, 0, top * (b + 1) / 24], cap=False)
                if len(band.vertices) >= 4:
                    hh = trimesh.convex.convex_hull(band.vertices)
                    slices.append(trimesh.Trimesh(to_part(hh.vertices, *axis_frame(shapes[name])), hh.faces))
        mass = sum(h.volume for h in slices) * PLASTIC_DENSITY
        com = sum(h.volume * h.center_mass for h in slices) / sum(h.volume for h in slices)
        inertia = np.zeros((3, 3))
        for h in slices:
            d = h.center_mass - com
            inertia += h.moment_inertia + h.volume * (d @ d * np.eye(3) - np.outer(d, d))
        half[name] = (mass, com, inertia * PLASTIC_DENSITY)
        print('  %s: %.1f g (ESTIMATE)' % (name, mass * 1000))

    def ends(name, T):
        # The half's join end and far end on the field (on its axis)
        R, c = axis_frame(shapes[name])
        top = shapes[name]['profile'][-1][0]
        low, high = to_part([[0, 0, 0]], R, c)[0], to_part([[0, 0, top]], R, c)[0]
        join, far = (high, low) if JOIN_END[name] == 'high' else (low, high)
        return (T @ np.append(join, 1))[:3], (T @ np.append(far, 1))[:3]

    preload = loadcup = None
    loadcup_z = 3.238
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
        p['cad_body'] = B.round(5).tolist()  # where the CAD has it (body stays here; settle() moves 'body')
        p['bottom_half'] = b  # the half on the body's -z side
        # Inertia of both halves about the body's origin, in the body's frame
        mass, com, inertia = 0.0, np.zeros(3), np.zeros((3, 3))
        parts = []
        for T in Ts:
            rel = np.linalg.inv(B) @ T
            m, c, I = half[name]
            cb = (rel @ np.append(c, 1))[:3]
            Rr = rel[:3, :3]
            mass += m
            com += m * cb
            parts.append((m, cb, Rr @ I @ Rr.T))
        com /= mass
        for m, cb, I in parts:
            d = cb - com
            inertia += I + m * (d @ d * np.eye(3) - np.outer(d, d))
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
        if p['kind'] == 'cup' and B[2, 2] > 0.99 and b == 0 and not loadcup:
            loadcup = out[-(3 + len(Ts) * len(collision[name])):-1]  # a cup standing gray half down
            loadcup_z = origin[2]
    # The preload: a red/yellow pin (game manual <SG5>; the engine makes it blue/yellow for a blue auton), standing
    # off the field until the robot takes it
    out.append('    <body name="preload" pos="-90 0 3.3">')
    out += preload
    out.append('    </body>')
    # The match loads (game manual: 7 pins and 7 cups, brought in through the loaders): standing in a row outside
    # the left wall by red's corner loader, asleep, until the engine's loading team member hands them out (skills)
    for k in range(MATCH_LOADS):
        y = MATCH_LOAD_ROW_Y + MATCH_LOAD_ROW_STEP * k
        out.append('    <body name="cup_ml%d" pos="%g %g %.6g" sleep="init">' % (k + 1, MATCH_LOAD_ROW_X, y, loadcup_z))
        out += loadcup
        out.append('    </body>')
        out.append('    <body name="pin_ml%d" pos="%g %g 3.3" sleep="init">' % (k + 1, MATCH_LOAD_ROW_X - 4, y))
        out += preload
        out.append('    </body>')
    out += ['  </worldbody>', '</mujoco>']
    open(os.path.join(out_dir, 'pieces.xml'), 'w').write('\n'.join(out) + '\n')


def settle(out_dir, pieces, seconds=1.5):
    # Lets every piece settle onto what it stands on, and writes where it came to rest into pieces.xml: the
    # collision shapes differ a little from the real parts (a slice's hull, a band's hull), so a piece placed exactly
    # as in the CAD could start a little inside its neighbour or above it and jump when the robot wakes it.
    import mujoco
    os.makedirs(CACHE, exist_ok=True)
    world = os.path.join(CACHE, 'settle.xml')
    open(world, 'w').write('<mujoco><compiler meshdir="%s"/><option timestep="0.001" gravity="0 0 -386.09" integrator="implicitfast" cone="elliptic"/>'
                           '<include file="%s"/><include file="%s"/></mujoco>' % (
                               os.path.abspath(os.path.join(out_dir, 'meshes')), os.path.abspath(os.path.join(out_dir, 'field.xml')),
                               os.path.abspath(os.path.join(out_dir, 'pieces.xml'))))
    m = mujoco.MjModel.from_xml_path(world)
    d = mujoco.MjData(m)
    ids = [m.body(p['name']).id for p in pieces]
    tids = [m.body(t).id for t in TOGGLES]
    mujoco.mj_forward(m, d)
    start = np.array([d.xpos[i] for i in ids])
    tstart = np.array([d.xpos[i] for i in tids])
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    rest_pos = np.array([d.xpos[i] for i in ids])
    rest_quat = np.array([d.xquat[i] for i in ids])
    rest_mat = np.array([d.xmat[i].reshape(3, 3) for i in ids])
    for _ in range(500):
        mujoco.mj_step(m, d)
    drift = np.linalg.norm(np.array([d.xpos[i] for i in ids]) - rest_pos, axis=1)
    moved = np.linalg.norm(rest_pos - start, axis=1)
    tmoved = np.linalg.norm(np.array([d.xpos[i] for i in tids]) - tstart, axis=1)
    worst = int(np.argmax(moved))
    print('  Settled: pieces moved up to %.3f in from the CAD (%s; median %.3f); in the next 0.5 s up to %.4f in' %
          (moved.max(), pieces[worst]['name'], np.median(moved), drift.max()))
    print('  Toggles moved up to %.4f in in %.1f s (they stay where the CAD has them)' % (tmoved.max(), seconds + 0.5))
    path = os.path.join(out_dir, 'pieces.xml')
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
    ap = argparse.ArgumentParser()
    ap.add_argument('cad', help='the field CAD: the STEP, or the .glb converted from it')
    ap.add_argument('--out', default=MODEL, help='where to write (default sim3d/model)')
    ap.add_argument('--settle', type=float, default=1.5, help='seconds to let the pieces settle (0: not at all)')
    args = ap.parse_args()
    out_dir = args.out
    scene = load_scene(args.cad)
    os.makedirs(os.path.join(out_dir, 'meshes'), exist_ok=True)
    halves = []
    fixed = collections.defaultdict(list)
    meshes = {}
    found = collections.defaultdict(list)
    for node in scene.graph.nodes_geometry:
        T, g = scene.graph[node]
        key = re.sub(r'_\d+$', '', g)
        if key not in PIECES and key not in FIXED and key not in TOGGLE_PARTS:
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
        elif key in FIXED:
            name = FIXED[key]
            meshes.setdefault(name, mesh)
            fixed[name].append(W)
        else:
            found[TOGGLE_PARTS[key]].append((mesh, W))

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

    shapes = {name: revolution_profile(mesh) for name, mesh in meshes.items() if name in ROUND}
    # Where a piece's two halves meet, as a height above the half's lower end along its axis
    join_h = {}
    for name in ('cup_half', 'pin_half'):
        hs = []
        for p in pieces:
            if p['kind'] + '_half' != name:
                continue
            R, c = axis_frame(shapes[name])
            top = shapes[name]['profile'][-1][0]
            T0, T1 = (np.array(h['T']) for h in p['halves'])
            e = to_part([[0, 0, top if JOIN_END[name] == 'high' else 0]], R, c)[0]
            j = ((T0 @ np.append(e, 1))[:3] + (T1 @ np.append(e, 1))[:3]) / 2  # the middle of the two join ends
            loc = (np.linalg.inv(T0) @ np.append(j, 1))[:3]
            hs.append((loc - c) @ R[2])
        join_h[name] = float(np.median(hs))
        print('  %s: the halves meet %.4f in from its lower end (spread %.4f)' % (name, join_h[name], np.ptp(hs)))
        shapes[name]['join'] = round(join_h[name], 4)

    # Collision shapes. MuJoCo collides convex shapes only (see SLICES above). Everything else is its whole convex
    # hull, apart from the toggle mounts (two pieces, see build_toggles).
    collision, hulls = {}, {}
    mount_meshes = {n: (meshes[n], fixed[n]) for n in ('toggle_mount_021', 'toggle_mount_022')}
    toggles, mounts, tshapes, tfaces, tm = build_toggles(found, mount_meshes)
    for name, mesh in meshes.items():
        info = shapes.get(name)
        cuts = None
        if name in SLICES:
            top = mesh.vertices[:, info['axis']].max() - info['axis_low']
            lo, hi = (0.0, join_h[name]) if name == 'cup_half' else (0.0, top)
            parts, cuts = sector_hulls(mesh, info, SLICES[name], lo, hi, TOL[name])
        elif name == 'pin_half':
            top = mesh.vertices[:, info['axis']].max() - info['axis_low']
            parts, cuts = band_hulls(mesh, info, join_h[name], top, TOL[name])
        elif name in mounts:
            parts = [mounts[name]['plate'], mounts[name]['ear']]
        else:
            parts = [mesh.convex_hull]
        most = 400 if name == 'pin_half' else 128
        parts = [fewer_corners(part, most, 1200 if name == 'pin_half' else 160) for part in parts]
        if name not in ROUND:
            # The viewer draws the other parts (loaders, toggle mounts) from their collision shapes
            hulls[name] = [hull_json(part) for part in parts]
        collision[name] = []
        for k, part in enumerate(parts):
            file = '%s_%02d.stl' % (name, k) if len(parts) > 1 else name + '.stl'
            part.export(os.path.join(out_dir, 'meshes', file))
            collision[name].append(file[:-4])
        print('  %-16s %3d convex shapes, up to %3d corners%s' % (name, len(parts), max(len(p.vertices) for p in parts),
              ', cut across at %s in (bands\' worst error / tolerance: %s)' % (cuts[0], [round(w / TOL[name][0], 2) for w in cuts[1]]) if cuts else ''))
    for k, part in tshapes.items():
        part.export(os.path.join(out_dir, 'meshes', 'toggle_%s.stl' % k))
    keep = set(sum(collision.values(), [])) | {'toggle_' + k for k in tshapes}
    for old in os.listdir(os.path.join(out_dir, 'meshes')):
        if old.endswith('.stl') and not old.startswith('robot_') and old[:-4] not in keep:
            os.remove(os.path.join(out_dir, 'meshes', old))
    print('  toggles: %.3f kg each (ESTIMATE: bar %.3f, caps %.3f, discs %.3f); boss radius %.4f; slot %.3f in long, '
          'leaning %.2f deg out of the field; boss clearance at rest %.4f; flats %s' % (
              tm['mass'], tm['mass_bar'], tm['mass_caps'], tm['mass_discs'], tm['boss_r'], tm['slot_travel'],
              tm['slot_lean_deg'], tm['clearance_at_rest'], {k[5:]: v for k, v in tm.items() if k.startswith('face_')}))

    # The mounts' bodies: which toggle each belongs to
    mount_bodies = []
    for name in ('toggle_mount_021', 'toggle_mount_022'):
        for W in fixed[name]:
            t = min(toggles, key=lambda t: np.linalg.norm(toggles[t]['B'][:3, 3] - W[:3, 3]))
            part = name.split('_')[-1]
            mount_bodies.append(('toggle_mount_%s_%s' % (t.split('_')[1], part), name, W, 0))
            mount_bodies.append(('toggle_ear_%s_%s' % (t.split('_')[1], part), name, W, 1))
    write_field(out_dir, fixed, collision, toggles, tshapes, tm, mount_bodies)
    write_pieces(out_dir, pieces, collision, meshes, shapes)
    if args.settle > 0:
        settle(out_dir, pieces, args.settle)

    # Where each fixed part is, for the viewer and the score check; the movable parts' shapes in their own frames
    placed = {name: [W.round(4).tolist() for W in Ws] for name, Ws in fixed.items()}
    movable = {}
    for name, t in toggles.items():
        movable[name] = dict(parts=[hull_json(p) for p in tshapes.values()],
                             faces=[dict(kind=f['kind'], colour=FACE_COLOURS[name][f['kind']], quad=f['quad']) for f in tfaces],
                             pos=t['B'][:3, 3].round(4).tolist(), quat=quat(t['B'][:3, :3]).round(6).tolist())
    json.dump(dict(fixed=placed, shapes=shapes, hulls=hulls, movable=movable), open(os.path.join(out_dir, 'shapes.json'), 'w'))
    json.dump(dict(pieces=pieces), open(os.path.join(out_dir, 'pieces.json'), 'w'))
    # For sim3d/engine3d.cpp: each piece's body name, kind, and the colours of its halves: first the one on the
    # body's -z side, then the +z side (a cup's body runs from its gray half to its clear half; a pin's halves
    # can differ: yellow-red, red-blue, ...)
    with open(os.path.join(out_dir, 'pieces.txt'), 'w') as f:
        f.write('# name kind colour(-z) colour(+z)   (written by sim3d/tools/build-field.py)\n')
        for p in pieces:
            b = p['bottom_half']
            f.write('%s %s %s %s\n' % (p['name'], p['kind'], p['halves'][b]['colour'], p['halves'][1 - b]['colour']))
        f.write('preload pin yellow red\n')
        # The match loads: 3 red/yellow pins and 4 blue/yellow (game manual, skills), and 7 cups
        for k in range(MATCH_LOADS):
            f.write('cup_ml%d cup gray clear\n' % (k + 1))
            f.write('pin_ml%d pin %s yellow\n' % (k + 1, 'red' if k < 3 else 'blue'))
    print('Wrote field.xml, pieces.xml, pieces.txt, shapes.json, pieces.json and the meshes to %s' % os.path.abspath(out_dir))


if __name__ == '__main__':
    main()
    # Round shapes where the robot meets a goal, in sim3d/model (smooth-goal-contact.py says why)
    import subprocess, sys
    subprocess.run([sys.executable, '-I', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'smooth-goal-contact.py')], check=True)
