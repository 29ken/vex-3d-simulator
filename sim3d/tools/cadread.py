"""Reads any robot's CAD for sim3d/tools/recognise.py: a STEP file (or a .glb made from one) as a list of parts, each
with its name, its place in the assembly, its shape, its transform, its colour and its density.

  STEP -> mesh is OpenCASCADE's work (the cascadio package), done once per file and kept in sim3d/tools/.cache.
  A STEP file from Fusion names every part by its occurrence ("V4 Lift:1"); one from SolidWorks numbers them
  ("NAUO12"), so those are looked up as the names of the parts themselves. Both carry each part's density when its
  material has one. Parts hidden in Fusion are not in its export.

Everything here is in the file's own frame, in inches; recognise.py finds the robot's frame."""
import hashlib
import json
import os
import re
import struct
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, '.cache')
INCH = 39.37007874              # inches per metre (the .glb is in metres)
DEFLECTION_MM = 0.2             # how far the mesh may be from the CAD's curved faces, mm, and its angle, radians
DEFLECTION_RAD = 0.3


class Mesh:
    """One distinct shape, in its own frame (inches): V vertices, F triangles, and which colour each triangle has."""

    def __init__(self, V, F, colours, colour_of_face):
        self.V, self.F, self.colours, self.colour_of_face = V, F, colours, colour_of_face
        T = V[F]
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        self.face_area = np.linalg.norm(n, axis=1) / 2
        self.area = float(self.face_area.sum())
        self.lo, self.hi = V.min(0), V.max(0)
        # Volume, centroid and inertia about the centroid for density 1 (divergence theorem). A mesh whose surface
        # isn't closed can give nonsense: then its box, a third full
        v6 = np.einsum('ij,ij->i', T[:, 0], np.cross(T[:, 1], T[:, 2]))
        vol = v6.sum() / 6
        box = float(np.prod(np.maximum(self.hi - self.lo, 1e-3)))
        if not (1e-9 < abs(vol) <= box * 1.001):
            self.volume, self.closed = box / 3, False
            self.centroid = (self.lo + self.hi) / 2
            s = np.maximum(self.hi - self.lo, 1e-3)
            self.inertia = self.volume / 12 * np.diag([s[1] ** 2 + s[2] ** 2, s[0] ** 2 + s[2] ** 2, s[0] ** 2 + s[1] ** 2])
            return
        self.closed = True
        c = (v6[:, None] * T.sum(1)).sum(0) / 24 / vol
        S = np.zeros((3, 3))
        T0 = T - c
        w = np.einsum('ij,ij->i', T0[:, 0], np.cross(T0[:, 1], T0[:, 2]))
        s = T0.sum(1)
        S = (np.einsum('i,ij,ik->jk', w, s, s) + sum(np.einsum('i,ij,ik->jk', w, T0[:, k], T0[:, k]) for k in range(3))) / 120
        if vol < 0:
            S, vol = -S, -vol
        self.volume, self.centroid = float(vol), c
        self.inertia = np.trace(S) * np.eye(3) - S


class Part:
    """One placed shape. path: the names from the top assembly down to it. X: its frame -> the file's frame (4x4,
    inches)."""

    def __init__(self, path, component, mesh, X, density):
        self.path, self.component, self.mesh, self.X, self.density = path, component, mesh, X, density


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 24), b''):
            h.update(block)
    return h.hexdigest()[:16]


def convert(step, say=print):
    """The STEP file as a .glb in the cache (made once). Runs in its own process: OpenCASCADE can take 2 minutes and
    3 GB for a whole robot, and prints notes of its own."""
    os.makedirs(CACHE, exist_ok=True)
    glb = os.path.join(CACHE, 'cad-%s-%g-%g.glb' % (sha(step), DEFLECTION_MM, DEFLECTION_RAD))
    if not os.path.exists(glb):
        say('Reading the STEP file (about 2 minutes for a whole robot; only the first time)...')
        code = ('import cascadio,sys; sys.exit(cascadio.step_to_glb(sys.argv[1], sys.argv[2], %r, %r))'
                % (DEFLECTION_MM, DEFLECTION_RAD))
        part = glb + '.part.glb'
        r = subprocess.run([sys.executable, '-I', '-c', code, os.path.abspath(step), part],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.returncode or not os.path.exists(part):
            raise SystemExit('This file could not be read as STEP: %s\n%s' % (step, r.stdout[-1500:]))
        os.replace(part, glb)
    return glb


RECORD = re.compile(rb'#(\d+)\s*=\s*(NEXT_ASSEMBLY_USAGE_OCCURRENCE|PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE|'
                    rb'PRODUCT_DEFINITION_FORMATION|PRODUCT_DEFINITION|PRODUCT|PROPERTY_DEFINITION_REPRESENTATION|'
                    rb'PROPERTY_DEFINITION|MEASURE_REPRESENTATION_ITEM|REPRESENTATION)\s*\(((?:[^;\']|\'[^\']*\')*)\)\s*;')
STRING = re.compile(rb"'((?:[^']|'')*)'")
REF = re.compile(rb'#(\d+)')


def step_text(raw):
    """A STEP string as text: \\X2\\4e00\\X0\\ is UTF-16, \\X\\e9 one Latin-1 letter, '' a quote."""
    s = raw.decode('utf-8', 'replace').replace("''", "'").replace('\n', '')
    s = re.sub(r'\\X2\\([0-9A-Fa-f]+)\\X0\\', lambda m: bytes.fromhex(m.group(1)).decode('utf-16-be', 'replace'), s)
    return re.sub(r'\\X\\([0-9A-Fa-f]{2})', lambda m: bytes.fromhex(m.group(1)).decode('latin-1'), s)


def step_info(step):
    """From the STEP file's text: each part's density by its name (kg/m^3), and each numbered occurrence's part name."""
    data = open(step, 'rb').read()
    rec = {}
    for m in RECORD.finditer(data):
        rec[int(m.group(1))] = (m.group(2), m.group(3))
    refs = {i: [int(r) for r in REF.findall(STRING.sub(b'', body))] for i, (_, body) in rec.items()}

    def product_of(pd):
        kind, body = rec.get(pd, (b'', b''))
        if kind != b'PRODUCT_DEFINITION':
            return None
        for f in refs[pd]:
            if rec.get(f, (b'',))[0].startswith(b'PRODUCT_DEFINITION_FORMATION'):
                for p in refs[f]:
                    if rec.get(p, (b'',))[0] == b'PRODUCT':
                        s = STRING.findall(rec[p][1])
                        return step_text(s[1] if len(s) > 1 and s[1].strip() else s[0]) if s else None
        return None

    occurrence, density = {}, {}
    for i, (kind, body) in rec.items():
        if kind == b'NEXT_ASSEMBLY_USAGE_OCCURRENCE' and len(refs[i]) >= 2:
            s = STRING.findall(body)
            name = product_of(refs[i][1])
            if s and name:
                occurrence[step_text(s[0])] = name
        elif kind == b'PROPERTY_DEFINITION_REPRESENTATION' and len(refs[i]) == 2:
            prop, rep = refs[i]
            if rec.get(prop, (b'',))[0] != b'PROPERTY_DEFINITION' or b'density' not in rec[prop][1]:
                continue
            for item in refs.get(rep, []):
                k, b = rec.get(item, (b'', b''))
                m = re.search(rb'MEASURE\s*\(\s*([0-9.eE+-]+)\s*\)', b)
                if k == b'MEASURE_REPRESENTATION_ITEM' and m and refs[prop]:
                    name = product_of(refs[prop][0])
                    if name:
                        density[name] = float(m.group(1))
    return occurrence, density


def srgb(c):
    """glTF colours are linear; the drawing's are what is seen (sRGB), 0-255."""
    c = np.clip(np.asarray(c[:3], float), 0, 1)
    return tuple(int(round(255 * v)) for v in np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055))


def read_glb(path):
    """(json, binary) of a .glb"""
    with open(path, 'rb') as f:
        magic, _, _ = struct.unpack('<4sII', f.read(12))
        if magic != b'glTF':
            raise SystemExit('Not a .glb file: ' + path)
        n, _ = struct.unpack('<II', f.read(8))
        J = json.loads(f.read(n))
        n, _ = struct.unpack('<II', f.read(8))
        return J, f.read(n)


def local_matrix(node):
    if 'matrix' in node:
        return np.array(node['matrix'], float).reshape(4, 4).T
    M = np.eye(4)
    if 'rotation' in node:
        x, y, z, w = node['rotation']
        M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    if 'scale' in node:
        M[:3, :3] = M[:3, :3] * np.array(node['scale'], float)
    if 'translation' in node:
        M[:3, 3] = node['translation']
    return M


TYPES = {5120: '<i1', 5121: '<u1', 5122: '<i2', 5123: '<u2', 5125: '<u4', 5126: '<f4'}


def load(path, say=print):
    """Every part in a STEP or .glb file: (meshes, parts)"""
    occurrence, density = {}, {}
    if path.lower().endswith('.glb'):
        glb = path
    else:
        glb = convert(path, say)
        info = glb[:-4] + '.json'
        if os.path.exists(info):
            occurrence, density = json.load(open(info))
        else:
            occurrence, density = step_info(path)
            json.dump([occurrence, density], open(info, 'w'))
    J, B = read_glb(glb)

    def accessor(i, width):
        a = J['accessors'][i]
        v = J['bufferViews'][a['bufferView']]
        dt = np.dtype(TYPES[a['componentType']])
        off = v.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = v.get('byteStride', 0)
        if stride and stride != dt.itemsize * width:
            raw = np.frombuffer(B, np.uint8, stride * (a['count'] - 1) + dt.itemsize * width, off)
            rows = np.lib.stride_tricks.as_strided(raw, (a['count'], dt.itemsize * width), (stride, 1))
            return np.frombuffer(rows.tobytes(), dt).reshape(-1, width)
        return np.frombuffer(B, dt, a['count'] * width, off).reshape(-1, width)

    materials = [srgb(m.get('pbrMetallicRoughness', {}).get('baseColorFactor', [.75, .75, .75, 1]))
                 for m in J.get('materials', [])]
    meshes, mesh_of = [], {}

    # The same component placed many times shares its shape (its accessors)
    def mesh(i):
        prims = [p for p in J['meshes'][i]['primitives'] if p.get('mode', 4) == 4]
        key = tuple((p['attributes']['POSITION'], p.get('indices', -1), p.get('material', -1)) for p in prims)
        if not prims:
            return None
        if key not in mesh_of:
            Vs, Fs, cs, colours, n = [], [], [], [], 0
            for p in prims:
                V = accessor(p['attributes']['POSITION'], 3).astype(np.float64) * INCH
                F = (accessor(p['indices'], 1).reshape(-1, 3) if 'indices' in p else np.arange(len(V)).reshape(-1, 3)).astype(np.int64)
                colour = materials[p['material']] if 'material' in p else (191, 191, 191)
                if colour not in colours:
                    colours.append(colour)
                Vs.append(V)
                Fs.append(F + n)
                cs.append(np.full(len(F), colours.index(colour), np.uint8))
                n += len(V)
            F = np.vstack(Fs)
            if len(F) == 0:
                return None
            mesh_of[key] = len(meshes)
            meshes.append(Mesh(np.vstack(Vs), F, colours, np.concatenate(cs)))
        return mesh_of[key]

    S = np.diag([INCH, INCH, INCH, 1.0])
    unscale = np.diag([1 / INCH] * 3 + [1.0])
    parts = []

    def real_name(name):
        if re.fullmatch(r'NAUO\d+(_\d+)?', name) and name in occurrence:
            return '%s:%s' % (occurrence[name], name[4:])
        return name

    stack = [(n, np.eye(4), []) for n in J['scenes'][J.get('scene', 0)]['nodes']]
    while stack:
        i, M, up = stack.pop()
        node = J['nodes'][i]
        M = M @ local_matrix(node)
        path_here = up + [real_name(node.get('name') or 'part %d' % i)]
        if 'mesh' in node:
            mid = mesh(node['mesh'])
            if mid is not None:
                component = J['meshes'][node['mesh']].get('name') or re.sub(r':\d+$', '', path_here[-1])
                parts.append(Part(path_here, component, mid, S @ M @ unscale, density.get(component)))
        for c in reversed(node.get('children', [])):
            stack.append((c, M, path_here))
    # The file's own top name is on every part: it says nothing
    if parts and all(len(p.path) > 1 and p.path[0] == parts[0].path[0] for p in parts):
        for p in parts:
            p.path = p.path[1:]
    return meshes, parts


def load_fusion_mesh(json_path):
    """The V4 mesh taken straight out of Fusion (sim3d/cad/robot-v4-mesh.json and .bin): the same, for testing."""
    J = json.load(open(json_path))
    B = open(json_path[:-5] + '.bin', 'rb').read()
    density = {'Steel': 7850, 'Aluminum 5052 H32': 2680, 'Nylon 6': 1120, 'ABS Plastic': 1060}
    meshes, mesh_of, parts = [], {}, []
    for path, entries in J['occurrences'].items():
        for e in entries:
            if not e['visible']:
                continue
            key = (e['mesh'], tuple(e['color_rgba'][:3]))
            if key not in mesh_of:
                m = J['meshes'][e['mesh']]
                V = np.frombuffer(B, '<f4', m['verts'] * 3, m['pos_offset']).reshape(-1, 3).astype(np.float64)
                F = np.frombuffer(B, '<u4', m['tris'] * 3, m['idx_offset']).reshape(-1, 3).astype(np.int64)
                mesh_of[key] = len(meshes)
                meshes.append(Mesh(V, F, [key[1]], np.zeros(len(F), np.uint8)))
            m = J['meshes'][e['mesh']]
            parts.append(Part(path.split('+'), m['component_body'].split('#')[0], mesh_of[key],
                              np.array(e['local_in_to_code_in'], float), density.get(m['material'])))
    return meshes, parts
