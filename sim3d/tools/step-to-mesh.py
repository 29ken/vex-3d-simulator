"""Turns a STEP export of the robot from Fusion (File > Export > STEP) into the mesh files
sim3d/tools/build-robot.py reads: <out>.json (every part, by its place in the assembly, with its colour and its
transform into the robot's frame) and <out>.bin (the shapes). The same format as the read straight from Fusion
(sim3d/README.md, "A new CAD").

Usage: python sim3d/tools/step-to-mesh.py ROBOT.step OUT_PREFIX   (or a .glb in metres)
Needs: sh sim3d/setup.sh cad (cascadio, trimesh, numpy in sim3d/.deps/venv).

The robot's frame (x right, y forward toward the claw, z up, inches; the origin on the floor under the middle of the
four drive wheels) is found from the CAD itself, so it doesn't matter where the robot sits in the file:
  - the drive wheels: the four parts whose names contain WHEEL_NAME;
  - left/right: the wheels' axle direction (each wheel's thinnest direction);
  - up: away from the floor, the side most of the robot is on;
  - forward: toward the parts whose names contain FRONT_NAME (the claw).
What a STEP file can't carry (sim3d/README.md): joints (the V4 CAD has none either; robot-map.json says what
moves), and whether a part was hidden in Fusion (Fusion may or may not export hidden parts: check the list it
prints)."""
import hashlib
import json
import os
import sys

import numpy as np
import trimesh

WHEEL_NAME = 'Omni'          # the drive's omni wheels (V4: "2.75 AS Omni")
FRONT_NAME = 'Claw'          # what is at the robot's front (V4: "V4 Roller Claw (draft from photos)")
INCH = 39.37007874           # inches per metre (cascadio writes metres)
HERE = os.path.dirname(os.path.abspath(__file__))


def load(step):
    """The STEP as a trimesh scene, through a GLB cached under sim3d/tools/.cache (by the file's contents). A .glb
    (metres) is read as it is."""
    if step.lower().endswith('.glb'):
        return trimesh.load(step, force='scene')
    digest = hashlib.sha256(open(step, 'rb').read()).hexdigest()[:16]
    cache = os.path.join(HERE, '.cache')
    os.makedirs(cache, exist_ok=True)
    glb = os.path.join(cache, 'robot-%s.glb' % digest)
    if not os.path.exists(glb):
        import cascadio
        print('Converting the STEP to meshes (can take a few minutes)...')
        cascadio.step_to_glb(step, glb, 0.2, 0.3)  # linear deflection (mm), angular (rad): about Fusion's coarse mesh
    return trimesh.load(glb, force='scene')


def instances(scene):
    """Every shape placed in the scene: (path of node names, geometry name, 4x4 transform to the file's frame in
    inches)."""
    g = scene.graph
    parents = g.transforms.parents
    S = np.diag([INCH, INCH, INCH, 1.0])
    out = []
    for node in g.nodes_geometry:
        T, geom = g[node]
        path, n = [], node
        while n in parents:
            path.append(n)
            n = parents[n]
        path.reverse()
        out.append((path, geom, S @ np.asarray(T)))
    return out


def find_frame(scene, items):
    """The 4x4 transform from the file's frame (inches) to the robot's frame, from the drive wheels."""
    wheels = {}
    for path, geom, T in items:
        k = next((i for i, name in enumerate(path) if WHEEL_NAME.lower() in name.lower()), None)
        if k is None:
            continue
        key = '+'.join(path[:k + 1])
        v = trimesh.transform_points(scene.geometry[geom].vertices * INCH, T @ np.diag([1 / INCH] * 3 + [1]))
        wheels.setdefault(key, []).append(v)
    if len(wheels) != 4:
        sys.exit('Found %d parts named "%s" (the drive wheels), not 4: set WHEEL_NAME in %s to a word in your wheels\' '
                 'names.\nFound: %s' % (len(wheels), WHEEL_NAME, __file__, ', '.join(sorted(wheels)) or 'none'))
    centres, axles, clouds = [], [], []
    for pts in wheels.values():
        pts = np.vstack(pts)
        centres.append((pts.min(0) + pts.max(0)) / 2)
        # Its axle: the direction it is thinnest in (from the spread of its points)
        axles.append(np.linalg.svd(pts - pts.mean(0), full_matrices=False)[2][-1])
        clouds.append(pts)
    centres = np.array(centres)
    x = axles[0] / np.linalg.norm(axles[0])
    for a in axles[1:]:
        if abs(np.dot(a, x)) < 0.99:
            sys.exit('The four drive wheels\' axles aren\'t parallel: is "%s" only on the drive wheels?' % WHEEL_NAME)
    x = sum(a * np.sign(np.dot(a, x)) for a in axles)
    x /= np.linalg.norm(x)
    middle = centres.mean(0)
    # Front and back: the two pairs of wheels along the robot (split across the line through the middle that is
    # farthest from every wheel's offset, i.e. by the offsets' main direction off the axle)
    rel = centres - middle
    rel -= np.outer(rel @ x, x)
    main = np.linalg.svd(rel, full_matrices=False)[2][0]
    side = rel @ main > 0
    if side.sum() != 2:
        sys.exit('Couldn\'t tell the front wheels from the back ones.')
    y = centres[side].mean(0) - centres[~side].mean(0)
    y -= np.dot(y, x) * x
    y /= np.linalg.norm(y)
    z = np.cross(x, y)
    everything = np.vstack([trimesh.transform_points(scene.geometry[geom].vertices * INCH, T @ np.diag([1 / INCH] * 3 + [1]))[::50]
                            for _, geom, T in items])
    if np.median((everything - middle) @ z) < 0:
        z = -z
    # Forward: toward the front parts
    front = [trimesh.transform_points(scene.geometry[geom].vertices * INCH, T @ np.diag([1 / INCH] * 3 + [1]))
             for path, geom, T in items if any(FRONT_NAME.lower() in n.lower() for n in path)]
    if not front:
        sys.exit('No part named "%s" (the robot\'s front): set FRONT_NAME in %s.' % (FRONT_NAME, __file__))
    if np.mean((np.vstack(front) - middle) @ y) < 0:
        y = -y
    x = np.cross(y, z)
    # The floor: the wheels' lowest point
    floor = min(float(((c - middle) @ z).min()) for c in clouds)
    origin = middle + floor * z
    R = np.vstack([x, y, z])
    F = np.eye(4)
    F[:3, :3] = R
    F[:3, 3] = -R @ origin
    radius = -floor
    wheel_code = trimesh.transform_points(centres, F)
    return F, wheel_code, float(radius)


def main():
    step, out = sys.argv[1], sys.argv[2]
    scene = load(step)
    items = instances(scene)
    F, wheel_code, radius = find_frame(scene, items)
    meshes, mesh_of, occurrences = [], {}, {}
    blob = bytearray()
    for path, geom, T in items:
        g = scene.geometry[geom]
        if geom not in mesh_of:
            v = np.asarray(g.vertices, dtype=np.float64) * INCH  # its own frame, inches
            f = np.asarray(g.faces, dtype=np.uint32)
            pos = v.astype('<f4').tobytes()
            idx = f.astype('<u4').tobytes()
            mesh_of[geom] = len(meshes)
            meshes.append({'id': len(meshes), 'component_body': '%s#0' % (path[-1] if path else geom), 'material': '',
                           'tris': int(len(f)), 'verts': int(len(v)), 'pos_offset': len(blob), 'pos_bytes': len(pos),
                           'idx_offset': len(blob) + len(pos), 'idx_bytes': len(idx),
                           'extent_local_in': [v.min(0).round(4).tolist(), v.max(0).round(4).tolist()]})
            blob += pos + idx
        colour = [191, 191, 191, 255]
        mat = getattr(getattr(g, 'visual', None), 'material', None)
        base = getattr(mat, 'baseColorFactor', None)
        if base is not None:
            colour = [int(c) for c in np.asarray(base).ravel()[:4]]
            if max(colour[:3]) <= 1 and len(colour) == 4 and colour[3] <= 1:
                colour = [int(round(c * 255)) for c in colour]
        M = F @ T @ np.diag([1 / INCH] * 3 + [1])  # its own frame in inches -> the robot's frame in inches
        v = trimesh.transform_points(np.asarray(g.vertices) * INCH, M)
        key = '+'.join(path[:-1]) if len(path) > 1 else (path[0] if path else geom)
        occurrences.setdefault(key, []).append({
            'body': path[-1] if path else geom, 'body_index': len(occurrences.get(key, [])), 'mesh': mesh_of[geom],
            'visible': True, 'occ_lightbulb': True, 'body_lightbulb': True, 'appearance': '', 'color_rgba': colour,
            'color_source': 'step', 'local_in_to_code_in': np.round(M, 6).tolist(),
            'extent_code_in': [v.min(0).round(4).tolist(), v.max(0).round(4).tolist()]})
    allv = np.vstack([trimesh.transform_points(np.asarray(scene.geometry[geom].vertices) * INCH,
                                               F @ T @ np.diag([1 / INCH] * 3 + [1]))[::20]
                      for _, geom, T in items])
    summary = {'source': 'STEP export %s' % os.path.basename(step), 'frame': 'code frame, found from the drive wheels',
               'unique_meshes': len(meshes), 'instances': len(items), 'visible_instances': len(items),
               'hidden_instances': 0, 'wheel_centres_code_in': np.round(wheel_code, 3).tolist(), 'wheel_radius_in': round(radius, 3)}
    json.dump({'summary': summary, 'appearances': {}, 'meshes': meshes, 'occurrences': occurrences}, open(out + '.json', 'w'))
    open(out + '.bin', 'wb').write(bytes(blob))
    lo, hi = allv.min(0), allv.max(0)
    print('%d shapes (%d distinct), %d triangles placed' % (len(items), len(meshes), sum(len(scene.geometry[g].faces) for _, g, _ in items)))
    print('Drive wheels at (robot frame, in): ' + '  '.join('(%.2f, %.2f, %.2f)' % tuple(c) for c in wheel_code) + '  radius %.3f' % radius)
    print('The robot spans x %.2f..%.2f, y %.2f..%.2f, z %.2f..%.2f in' % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    tops = sorted(set(p[0] for p, _, _ in items if p))
    print('Top-level parts (%d): %s' % (len(tops), ', '.join(tops)))
    print('Check: anything here that was hidden in Fusion (a parked motor, an old claw) is in the file and will be on '
          'the robot; hide it with "skip" in sim3d/robot-map.json.')


if __name__ == '__main__':
    main()
