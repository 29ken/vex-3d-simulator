# Cutting the CAD's meshes down for the drawings (robot-render.js, field-render.js): fewer triangles, but never further
# from the CAD than DRAW_TOL. Used by build-robot.py and build-field-render.py.
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import trimesh
import fast_simplification

DRAW_TOL = 0.02             # in: every cut-down mesh stays this close to the CAD's (it gets more triangles until it does)
WELD_TOL = 0.003            # in: mesh nodes this close are joined before cutting the mesh down
CREASE_DEG = 40             # faces meeting at more than this keep a sharp edge in the drawing


# Splits vertices where faces meet at a sharp edge, so the viewer's computed normals keep the edge
def split_creases(V, F):
    if len(F) == 0:
        return V, F
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    E = np.sort(np.stack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]], 1).reshape(-1, 2), axis=1)
    face = np.repeat(np.arange(len(F)), 3)
    key = E[:, 0] * len(V) + E[:, 1]
    order = np.argsort(key, kind="stable")
    same = key[order][1:] == key[order][:-1]
    a, b = face[order[:-1][same]], face[order[1:][same]]
    smooth = (n[a] * n[b]).sum(1) > math.cos(math.radians(CREASE_DEG))
    graph = coo_matrix((np.ones(smooth.sum()), (a[smooth], b[smooth])), shape=(len(F), len(F)))
    _, comp = connected_components(graph, directed=False)
    pair = F.reshape(-1).astype(np.int64) * len(F) + np.repeat(comp, 3)
    uniq, inv = np.unique(pair, return_inverse=True)
    return V[uniq // len(F)], inv.reshape(-1, 3)


# Joins a triangle soup's vertices that are within tol of each other (Fusion meshes each B-rep face on its own,
# so its edges have repeated, slightly different nodes); drops triangles that collapse
def weld(P, F, tol=WELD_TOL):
    pairs = cKDTree(P).query_pairs(tol, output_type="ndarray")
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(P), len(P)))
    n, label = connected_components(graph, directed=False)
    V = np.zeros((n, 3))
    np.add.at(V, label, P)
    V /= np.bincount(label)[:, None]
    G = label[F]
    keep = (G[:, 0] != G[:, 1]) & (G[:, 1] != G[:, 2]) & (G[:, 0] != G[:, 2])
    return V, G[keep]


# A distinct mesh cut down to about `target` triangles (welded first, sharp edges split after)
def simplified(P, F, target):
    V, G = weld(P, F)
    if target < len(G) and len(G) > 64:
        try:
            V2, G2 = fast_simplification.simplify(V.astype(np.float32), G.astype(np.int32),
                                                  target_reduction=1 - target / len(G))
            if len(G2) >= 8:
                V, G = np.asarray(V2, float), np.asarray(G2, np.int64)
        except Exception:
            pass
    return split_creases(V, G)


# Distance from each point to the nearest of a mesh's triangles. The mesh is first cut into small triangles (no
# edge over 0.1 in, same surface), so the few whose centres are nearest a point include the closest one; it is never
# less than the true distance
def to_mesh(Q, V, F, k=12):
    V, F = trimesh.remesh.subdivide_to_size(V, F, max_edge=0.1, max_iter=20)
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    k = min(k, len(F))
    _, idx = cKDTree((A + B + C) / 3).query(Q, k)
    idx = idx.reshape(len(Q), k)
    best = np.full(len(Q), np.inf)
    for col in range(k):
        t = idx[:, col]
        best = np.minimum(best, point_triangle(Q, A[t], B[t], C[t]))
    return best


# Distance from points to triangles, one each (Ericson, Real-Time Collision Detection 5.1.5)
def point_triangle(P, A, B, C):
    ab, ac, ap = B - A, C - A, P - A
    d1, d2 = (ab * ap).sum(1), (ac * ap).sum(1)
    bp = P - B
    d3, d4 = (ab * bp).sum(1), (ac * bp).sum(1)
    cp = P - C
    d5, d6 = (ab * cp).sum(1), (ac * cp).sum(1)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    den = va + vb + vc
    den = np.where(np.abs(den) < 1e-30, 1e-30, den)
    v, w = vb / den, vc / den
    X = A + ab * v[:, None] + ac * w[:, None]              # inside the face
    with np.errstate(divide="ignore", invalid="ignore"):
        e_ab = np.clip(d1 / (d1 - d3), 0, 1)
        e_ac = np.clip(d2 / (d2 - d6), 0, 1)
        e_bc = np.clip((d4 - d3) / ((d4 - d3) + (d5 - d6)), 0, 1)
    cases = [
        ((d1 <= 0) & (d2 <= 0), A),
        ((d3 >= 0) & (d4 <= d3), B),
        ((d6 >= 0) & (d5 <= d6), C),
        ((vc <= 0) & (d1 >= 0) & (d3 <= 0), A + ab * np.nan_to_num(e_ab)[:, None]),
        ((vb <= 0) & (d2 >= 0) & (d6 <= 0), A + ac * np.nan_to_num(e_ac)[:, None]),
        ((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0), B + (C - B) * np.nan_to_num(e_bc)[:, None]),
    ]
    done = np.zeros(len(P), bool)
    for cond, Y in cases:
        use = cond & ~done
        X[use] = Y[use]
        done |= use
    return np.linalg.norm(P - X, axis=1)


# One mesh cut down to about t triangles, and how far the cut one is from the CAD's (W: the CAD's points)
def cut_with_error(P, F, W, t, tris):
    V, G = simplified(P, F, t)
    return (V, G), (0.0 if t >= tris else float(to_mesh(W, V, G).max()))


# (in a worker process) the fewest triangles, doubling from 24, that keep one mesh within DRAW_TOL, and that cut
def mesh_floor(job):
    mid, P, F, tris = job
    W = weld(P, F)[0]
    t = 24
    while True:
        res = cut_with_error(P, F, W, t, tris)
        if t >= tris or res[1] <= DRAW_TOL:
            return mid, t, res
        t = min(tris, t * 2)


# (in a worker process) one mesh cut to t triangles, and its error
def mesh_cut(job):
    mid, P, F, tris, t = job
    return mid, t, cut_with_error(P, F, weld(P, F)[0], t, tris)
