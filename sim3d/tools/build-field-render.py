# Draws the field for the replay page: sim3d/model/field-render.js, from the official field CAD (276-9250-000) and the
# field model beside it (shapes.json and pieces.json, which build-field.py writes: run that first if the CAD changed).
#
#   sim3d/.deps/venv/bin/python -I sim3d/tools/build-field-render.py "sim3d/cad/field/276-9250-000 (2026-04-26).glb"
#
# Looks only: the physics uses field.xml's shapes. Needs the same Python packages as build-field.py. Units: inches.
#
# Shapes: the CAD's parts, cut down but within DRAW_TOL (0.02 in) of the CAD (meshcut.py).
# Colours: the CAD file has none (every part is the same light blue), so they come from
#  - the CAD's part names, where they give one (Yellow, PMS 425c, PMS 299c, PMS 199c, Clear, Red/Blue Loader),
#  - the game manual v1.1's drawings, Appendix A: p. A2 and A4 (the whole field), A7 (goals, tags), A8 (toggles, the
#    walls' checks), A9 (loaders), A11 (tape), A15 (which way up the toggles start).
# Where one part has several colours, they change at the CAD's own face edges (the tags' cells, the checks, the
# toggles' three faces, the stands' outlines). The exact shades are ESTIMATES read off the manual's pictures.
import argparse, base64, collections, gzip, hashlib, json, os, re, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import trimesh
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)  # (python -I leaves it out)
from meshcut import DRAW_TOL, mesh_floor

MODEL = os.path.normpath(os.path.join(HERE, '..', 'model'))
INCH = 39.37007874
TO_FIELD = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 11.60], [0, 0, 0, 1.0]]) @ np.diag([INCH, INCH, INCH, 1])  # as build-field.py

# How each material looks: colour (sRGB), roughness, opacity
LOOKS = {
    'yellow': ('#f2dc1e', 0.5, 1), 'red': ('#d50032', 0.5, 1), 'blue': ('#00a3e0', 0.5, 1),  # PMS 199c and 299c, as named in the CAD
    'gray': ('#54585a', 0.55, 1),        # PMS 425c, as named in the CAD (a Cup's gray half)
    'clear': ('#eef4fa', 0.15, 0.28),    # a Cup's clear half
    'black': ('#202326', 0.6, 1),        # goals, stands, toggle caps, loader backs
    'mount': ('#3a3d40', 0.6, 1),        # the toggles' mounts and the black goals' tag holders: a lighter black (A7, A8)
    'tag black': ('#050505', 0.7, 1), 'tag white': ('#f4f4f2', 0.7, 1),
    'outline': ('#d9bf1f', 0.6, 1),      # the thin yellow lines on the black stands (A7)
    'white': ('#ecebe7', 0.6, 1),        # the walls' rails
    'check': ('#1d2022', 0.6, 1),        # the walls' black checks
    'sheet': ('#d5d9dc', 0.25, 0.38),    # the walls' sheets: see-through gray (A4)
    'loader clear': ('#e6ecf0', 0.2, 0.3),
    'loader red': ('#d50032', 0.35, 0.8), 'loader blue': ('#00a3e0', 0.35, 0.8),
    'tape white': ('#f6f6f4', 0.8, 1), 'tape red': ('#e01b3c', 0.8, 1), 'tape blue': ('#22a7e8', 0.8, 1),
    'tile': ('#85868a', 0.95, 1),        # gray foam
    'seam': ('#5f6063', 1, 1),           # the lines where the tiles meet
    'steel': ('#3b3d40', 0.4, 1),        # screws, black (A4)
}

# Not drawn: what can't be seen (inside the walls' posts, under the tiles) and what isn't on the field (the match loads
# and the alliance stations' tape outside the walls)
HIDDEN = ('276-7596-003', '276-7596-004', '276-7596-005', '276-7596-006', '276-7596-010', 'SPTM3', '276-4847-011', '276-8354-404', 'SBT0832_276-5006',
          'THF0832', 'Wall Alliance Stations')
WHITE_WALL = ('276-7596-008', '276-7596-009', '276-7596-316', '276-7596-317', '276-7596-351')
SCREWS = ('SBT0832', '94629A270', 'NNY_Imperial')

# Red and blue goals (A2, A10): the two in each alliance's corner; the other five are black
ALLIANCE_GOALS = {(-23.5, -47.1): 'red', (-47.1, -23.5): 'red', (23.5, 47.1): 'blue', (47.1, 23.5): 'blue'}


def goal_colour(x, y):
    for (gx, gy), c in ALLIANCE_GOALS.items():
        if np.hypot(x - gx, y - gy) < 6:
            return c
    return 'black'


# Which of the CAD's faces each triangle is in (0, 1, ...): the CAD's meshes share points only within a face
def cad_faces(F, n):
    r, c = np.r_[F[:, 0], F[:, 1]], np.r_[F[:, 1], F[:, 2]]
    comp = connected_components(coo_matrix((np.ones(len(r)), (r, c)), shape=(n, n)), directed=False)[1]
    return np.unique(comp[F[:, 0]], return_inverse=True)[1].ravel()


def tri_normals(V, F):
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    area = np.linalg.norm(n, axis=1) / 2
    return n / np.maximum(2 * area, 1e-12)[:, None], area


# ---- Parts with more than one colour: a colour per triangle, from the part's mesh in inches on the field ----

# A tag (A7): "circle 21h7": a black ring of cells, inside it a white ring, inside that 3 x 3 cells, and 3 cells outside
# each side of the black ring. The CAD joins neighbouring cells of one colour into one face, so: the ring's faces and
# the ones inside the white ring are black; the white ring's face, the other cells and the number are white; the
# face round them all is the holder.
def colour_tag(V, F, holder):
    look = np.full(len(F), holder, object)
    lab = cad_faces(F, len(V))
    n, area = tri_normals(V, F)
    sizes = np.bincount(lab, area)
    m = V[F].mean(1)
    mean = np.array([m[lab == k].mean(0) for k in range(len(sizes))])
    way = np.array([n[lab == k].mean(0) for k in range(len(sizes))])

    def level_with(b):                                                   # the faces in the same plane as face b
        return [k for k in range(len(sizes)) if k != b and way[k] @ way[b] > 0.99 and abs((mean[k] - mean[b]) @ way[b]) < 0.02]
    big = max(np.argsort(-sizes)[:4], key=lambda b: len(level_with(b)))  # the holder's front, not its back
    front, on = way[big] / np.linalg.norm(way[big]), level_with(big)
    # (the CAD has each cell twice in one place, on the holder and on the sticker: the second isn't drawn)
    ends = lambda k: np.array([V[F[lab == k]].reshape(-1, 3).min(0), V[F[lab == k]].reshape(-1, 3).max(0)])
    first = {}
    for k in on:
        twin = next((j for j in first if abs(ends(j) - ends(k)).max() < 0.01 and abs(sizes[j] - sizes[k]) < 0.002), None)
        if twin is None:
            first[k] = k
        else:
            look[lab == k] = None
    on = list(first)
    side = np.cross([0, 0, 1], front)
    side /= np.linalg.norm(side)
    up = np.cross(front, side)
    P = np.c_[V @ side, V @ up]
    box = lambda k: (P[F[lab == k]].reshape(-1, 2).min(0), P[F[lab == k]].reshape(-1, 2).max(0))
    ring = max(on, key=lambda k: sizes[k] if np.min(box(k)[1] - box(k)[0]) > 0.9 else 0)  # 7 to 9 cells (0.139 in) across
    white = min((k for k in on if k != ring and np.min(box(k)[1] - box(k)[0]) > 0.6),
                key=lambda k: np.linalg.norm(sum(box(k)) - sum(box(ring))))               # 5 cells across, inside it
    lo, hi = box(white)
    for k in on:
        a, b = box(k)
        inside = k != white and (a > lo + 0.05).all() and (b < hi - 0.05).all()
        look[lab == k] = 'tag black' if k == ring or inside else 'tag white'
    return look


# A wall's top rail (A8): white with black checks, two rows of faces 1.1 in high, standing out of the rail's inner side
def colour_rail(V, F):
    look = np.full(len(F), 'white', object)
    lab = cad_faces(F, len(V))
    n, area = tri_normals(V, F)
    lo, hi = V.min(0), V.max(0)
    a = int(np.argmin((hi - lo)[:2]))                                    # across the wall
    inward = -np.sign((lo + hi)[a])
    for k in range(lab.max() + 1):
        f = lab == k
        z = V[F[f]].reshape(-1, 3)
        if (n[f][:, a] * inward).mean() > 0.95 and 1.0 < np.ptp(z[:, 2]) < 1.2 and np.ptp(z[:, 1 - a]) < 6:
            look[f] = 'check'
    return look


# A black stand (A7): its outlines are the 0.04 in wide strips round its shapes
def colour_stand(V, F):
    look = np.full(len(F), 'black', object)
    lab = cad_faces(F, len(V))
    _, area = tri_normals(V, F)
    E = np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), 1)
    _, inv, count = np.unique(E[:, 0] * len(V) + E[:, 1], return_inverse=True, return_counts=True)
    rim = count[inv.ravel()] == 1
    length = np.bincount(np.repeat(lab, 3)[rim], np.linalg.norm(V[E[rim, 0]] - V[E[rim, 1]], axis=1), minlength=lab.max() + 1) / 2
    width = np.bincount(lab, area) / np.maximum(length, 1e-9)
    P = V[F].reshape(-1, 3)
    flat = np.array([np.ptp(P[np.repeat(lab, 3) == k][:, :2], axis=0).max() for k in range(lab.max() + 1)])
    # (the corners' upright strips, as wide, are black)
    look[((width > 0.036) & (width < 0.045) & (length > 0.9) & (flat > 0.2))[lab]] = 'outline'
    return look


# A toggle's bar (A8, A15): each face with half of the round corners beside it is one colour. V: the toggle's own frame
FACE_DIRECTION = {'up': (0.5, 0.866), 'down': (0.5, -0.866), 'out': (-1.0, 0.0)}  # (into the field, up), as build-field.py's faces


def colour_bar(V, F, colours):
    look = np.empty(len(F), object)
    lab = cad_faces(F, len(V))
    _, area = tri_normals(V, F)
    m = V[F].mean(1)
    for k in range(lab.max() + 1):
        f = lab == k
        c = (m[f] * area[f][:, None]).sum(0)[1:] if area[f].sum() > 0 else m[f][0, 1:]
        look[f] = colours[max(FACE_DIRECTION, key=lambda d: c @ np.array(FACE_DIRECTION[d]))]
    return look


# A loader (A9): clear, with its top 0.87 in and everything below 4.0 in tinted red or blue (read off the drawing)
LOADER_TINT = (4.0, 13.5)


def cut_at(V, F, z):
    parts = [trimesh.intersections.slice_mesh_plane(trimesh.Trimesh(V, F, process=False), [0, 0, s], [0, 0, z], cap=False) for s in (1, -1)]
    return np.vstack([p.vertices for p in parts]), np.vstack([parts[0].faces, parts[1].faces + len(parts[0].vertices)])


def quat_matrix(q):
    w, x, y, z = np.array(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('cad', help='the field CAD as .glb (build-field.py makes it from the STEP)')
    ap.add_argument('--out', default=MODEL, help='model folder (default sim3d/model)')
    args = ap.parse_args()
    shapes = json.load(open(os.path.join(args.out, 'shapes.json')))
    pieces = json.load(open(os.path.join(args.out, 'pieces.json')))['pieces']
    scene = trimesh.load(os.path.expanduser(args.cad), force='scene')

    toggles = {}
    for name, t in shapes['movable'].items():
        B = np.eye(4)
        B[:3, :3], B[:3, 3] = quat_matrix(t['quat']), t['pos']
        toggles[name] = (np.linalg.inv(B), {f['kind']: f['colour'] for f in t['faces']})

    # Everything to draw: groups of (look, where) -> meshes. Where: ('fixed',), ('toggle', name) in the toggle's own
    # frame, or ('half', cup or pin, which half) in the piece's own frame. A mesh used many times (a tile, a goal) is kept
    # once with its places.
    jobs, places = {}, collections.OrderedDict()
    lines = {}
    left_out = collections.Counter()

    def add(where, look, V, F, T, reduce=True):
        F = np.asarray(F, np.int64)
        used, inv = np.unique(F, return_inverse=True)
        V, F = np.round(np.asarray(V, float)[used], 5), inv.reshape(-1, 3)
        key = hashlib.md5(V.tobytes() + F.tobytes()).hexdigest()
        jobs[key] = (V, F, reduce)
        places.setdefault((where, look, key), []).append(np.asarray(T, float))

    def by_colour(where, look, V, F, T, reduce_look=None):
        for c in sorted(set(look) - {None}):
            add(where, c, V, F[look == c], T, reduce=c == reduce_look)

    for node in scene.graph.nodes_geometry:
        T, g = scene.graph[node]
        m = scene.geometry[g]
        F = np.asarray(m.faces, np.int64)
        W = TO_FIELD @ T                                                 # the mesh's own frame (metres) -> field inches
        V = trimesh.transform_points(m.vertices, W)
        lo, hi = V.min(0), V.max(0)
        mid = (lo + hi) / 2
        S = np.diag([INCH] * 3 + [1.0])
        own, Tin = np.asarray(m.vertices) * INCH, W @ np.linalg.inv(S)   # the same in inches, and its place
        I = np.eye(4)
        near = next((n for n, (inv, _) in toggles.items() if np.hypot(*(trimesh.transform_points([mid], inv)[0][1:])) < 1.25
                     and abs(trimesh.transform_points([mid], inv)[0][0]) < 14), None)
        if g.startswith(('276-9250-001', '276-9250-002')):
            continue                                                     # Pins and Cups: below, from pieces.json
        if g.startswith(HIDDEN) or hi[2] < 0 and not g.startswith('276-6904-001'):
            left_out[re.sub(r'_\d+$', '', g)] += 1
        elif g.startswith('276-6904-001'):                               # a tile: its top, and its edge as a line
            n, _ = tri_normals(V, F)
            top = F[(n[:, 2] > 0.9) & (V[F][:, :, 2].min(1) > -0.05)]
            add(('fixed',), 'tile', own, top, Tin, reduce=False)
            E = np.sort(top[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), 1)
            u, count = np.unique(E, axis=0, return_counts=True)
            rim = u[count == 1]
            P = np.round(own[rim.ravel()], 4)
            lines.setdefault(hashlib.md5(P.tobytes()).hexdigest(), (P, []))[1].append(Tin)
        elif g.startswith('Tape- Toggle'):
            n, _ = tri_normals(V, F)
            add(('fixed',), 'tape white', V, F[n[:, 2] > 0.9], I, reduce=False)
        elif g.startswith('Tape- Corner'):
            n, _ = tri_normals(V, F)
            add(('fixed',), 'tape red' if 'Red' in g else 'tape blue', V, F[n[:, 2] > 0.9], I, reduce=False)
        elif g.startswith('276-9250-006'):
            c = goal_colour(mid[0], mid[1])
            by_colour(('fixed',), colour_tag(V, F, 'mount' if c == 'black' else c), V, F, I)
        elif g.startswith('276-9250-003'):
            add(('fixed',), goal_colour(mid[0], mid[1]), own, F, Tin)
        elif g.startswith(('276-9250-004', '276-9250-005')):
            by_colour(('fixed',), colour_stand(V, F), own, F, Tin, reduce_look='black')
        elif g.startswith('276-7596-350'):
            by_colour(('fixed',), colour_rail(V, F), V, F, I)
        elif g.startswith(('276-7596-014', '276-7596-015')):
            add(('fixed',), 'sheet', V, F, I, reduce=False)
        elif g.startswith('276-9250-031'):
            c = 'loader red' if 'Red' in g else 'loader blue'
            for z in LOADER_TINT:
                V, F = cut_at(V, F, lo[2] + z)
            z = V[F].mean(1)[:, 2] - lo[2]
            look = np.where((z < LOADER_TINT[0]) | (z > LOADER_TINT[1]), c, 'loader clear').astype(object)
            by_colour(('fixed',), look, V, F, I)
        elif g.startswith('276-9250-023'):
            inv, colours = toggles[near]
            Vt = trimesh.transform_points(V, inv)
            by_colour(('toggle', near), colour_bar(Vt, F, colours), Vt, F, I)
        elif near and g.startswith(('276-9250-024', '276-9250-027') + SCREWS):
            add(('toggle', near), 'black' if g.startswith('276-9250') else 'steel', trimesh.transform_points(V, toggles[near][0]), F, I)
        elif g.startswith(('276-9250-021', '276-9250-022')):
            add(('fixed',), 'mount', own, F, Tin)
        elif g.startswith(WHITE_WALL):
            # (a wall's 47 in rails keep all their triangles: few, and mostly long slivers, which are slow to check)
            add(('fixed',), 'white', own, F, Tin, reduce=np.ptp(own, axis=0).max() < 10)
        elif g.startswith(SCREWS):
            add(('fixed',), 'steel', own, F, Tin)
        elif g.startswith('276-9250-03'):                                # the loaders' sides, bars and knobs
            add(('fixed',), 'black', own, F, Tin)
        else:
            sys.exit('A part this script has no colour for: ' + g)

    # Pins and Cups: one half's mesh in the piece's frame, for each kind and each end
    for kind, part in (('cup', '276-9250-002_Clear'), ('pin', '276-9250-001_Yellow')):
        g = next(n for n in scene.geometry if n.startswith(part))
        p = next(p for p in pieces if p['kind'] == kind)
        B = np.array(p['cad_body'])
        for end in (0, 1):                                               # 0: the half on the body's -z side
            h = p['halves'][p['bottom_half'] if end == 0 else 1 - p['bottom_half']]
            add(('half', kind, end), None, trimesh.transform_points(np.asarray(scene.geometry[g].vertices) * INCH, np.linalg.inv(B) @ np.array(h['T'])),
                scene.geometry[g].faces, np.eye(4))

    # Cut the meshes down, big ones first, in parallel
    done, worst = {}, 0.0
    todo = [(k, V, F, len(F)) for k, (V, F, reduce) in jobs.items() if reduce and len(F) > 64]
    todo.sort(key=lambda j: -j[3])
    for k, (V, F, reduce) in jobs.items():
        done[k] = (V, F)
    with ProcessPoolExecutor(max_workers=max(1, min(6, (os.cpu_count() or 2) - 2))) as ex:
        for k, t, ((V, F), err) in ex.map(mesh_floor, todo):
            done[k] = (V, F)
            worst = max(worst, err)

    # Pack: each group's points as uint16 in its box, triangles as uint32 corners (as robot-render.js), gzip, base64.
    # Meshes at one place and of one look are joined; meshes used more than once keep their places instead.
    blob, groups, drawn = bytearray(), [], 0

    def put(data):
        at = len(blob)
        blob.extend(data)
        blob.extend(b'\0' * (-len(blob) % 4))
        return at

    def group(where, look, V, I, Ts, kind='mesh'):
        nonlocal drawn
        b0, b1 = V.min(0) - 1e-4, V.max(0) + 1e-4
        q = np.round((V - b0) / (b1 - b0) * 65535).clip(0, 65535).astype('<u2')
        e = dict(kind=kind, look=look, at=list(where), b0=b0.round(5).tolist(), b1=b1.round(5).tolist(), nv=len(V), pos=put(q.tobytes()))
        if kind == 'mesh':
            e.update(ni=int(I.size), idx=put(I.astype('<u4').tobytes()))
            drawn += len(I) * len(Ts)
        if len(Ts) > 1 or not np.allclose(Ts[0], np.eye(4)):
            e['places'] = [[round(float(x), 5) for x in T[:3].ravel()] for T in Ts]  # row by row, 3 x 4
        groups.append(e)

    joined = collections.OrderedDict()
    for (where, look, key), Ts in places.items():
        V, F = done[key]
        if len(Ts) > 1:
            group(where, look, V, F, Ts)
        else:
            Vs, Fs = joined.setdefault((where, look), ([], []))
            Fs.append(F + sum(len(v) for v in Vs))
            Vs.append(trimesh.transform_points(V, Ts[0]))
    for (where, look), (Vs, Fs) in joined.items():
        group(where, look, np.vstack(Vs), np.vstack(Fs), [np.eye(4)])
    for P, Ts in lines.values():
        group(('fixed',), 'seam', P, None, Ts, kind='lines')

    out = dict(version=1, source='official field CAD ' + os.path.basename(args.cad) + ', cut down by sim3d/tools/build-field-render.py',
               triangles=drawn, looks={k: dict(colour=c, rough=r, opacity=o) for k, (c, r, o) in LOOKS.items()}, groups=groups,
               data=base64.b64encode(gzip.compress(bytes(blob), 9, mtime=0)).decode())
    path = os.path.join(args.out, 'field-render.js')
    with open(path, 'w') as f:
        f.write('window.FIELD_MESH=' + json.dumps(out, separators=(',', ':')) + ';\n')
    print('field-render.js: %d groups, %d triangles drawn, %.1f MB; farthest from the CAD %.3f in (limit %g)' % (
        len(groups), drawn, os.path.getsize(path) / 1e6, worst, DRAW_TOL))
    print('  by look: ' + ', '.join('%s %d' % (k, v) for k, v in collections.Counter(
        {l or 'pins and cups': sum(g.get('ni', 0) // 3 * len(g.get('places', [0])) for g in groups if g['look'] == l) for l in {g['look'] for g in groups}}).most_common()))
    print('  not drawn (out of sight, or off the field): ' + ', '.join('%s x%d' % kv for kv in sorted(left_out.items())))


if __name__ == '__main__':
    main()
