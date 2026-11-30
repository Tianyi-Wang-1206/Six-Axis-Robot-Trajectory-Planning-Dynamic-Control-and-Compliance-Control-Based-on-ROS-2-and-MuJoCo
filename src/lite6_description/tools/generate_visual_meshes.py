#!/usr/bin/env python3
"""Build the refined visual OBJ meshes from the source STL files.

The source STL files under mujoco/assets/visual are coarse CAD tessellations with one
flat normal per triangle. Two of them (link4, link5) also contain doubled surfaces: the
same skin is stored twice, partly with identical triangles and partly re-triangulated.
MuJoCo draws a doubled surface twice in its additive shadow-light pass, which shows up as
over-bright patches next to normally lit ones once cast shadows are enabled.

For every mesh this tool
1. welds identical vertices and drops degenerate and duplicate triangles;
2. keeps one visible copy of every doubled skin: a triangle loses the part that a
   same-facing triangle covers within COPLANAR_TOL or from up to HIDDEN_DEPTH outside, by
   exact 2D polygon clipping, so every point stays covered and no hole can open;
3. marks sharp edges (dihedral angle above CREASE_ANGLE_DEG, open or non-manifold edges)
   and gives every smooth group of corners one normal weighted by corner angle and face
   area, so large flat faces stay flat where they meet small fillet facets;
4. turns every curved triangle into a cubic PN patch (Vlachos et al., 2001). A boundary
   curve depends only on its shared edge, so the refined surface stays watertight. Smooth
   edges bend along the vertex normals and crease edges along the crease tangent. Faces at
   open edges and seams between skins keep their source geometry, and a patch that would
   fold is sampled again with straight edges;
5. samples each curved patch on a uniform LEVEL x LEVEL grid (flat triangles stay as they
   are or are fanned to match subdivided neighbors) and writes positions, per-corner
   normals and triangles to OBJ.

The STL files remain the source of truth (the URDFs reference them) and the collision
meshes are untouched. Requires numpy and scipy. Run after a source STL changes:

    python3 tools/generate_visual_meshes.py
"""

import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

MESHES = (
    "link_base", "link1", "link2", "link3", "link4", "link5", "link6",
    "gripper_lite_body", "gripper_lite_left_finger_wide", "gripper_lite_right_finger_wide",
)
LEVEL = 3                   # Curved triangles are split into LEVEL**2 triangles.
CREASE_ANGLE_DEG = 38.0     # The source meshes have a clear gap in dihedral angles here.
CREASE_TURN_DEG = 38.0      # A crease line that turns more than this has a corner there.
CURVE_TOL = 2e-6            # [m] Control points closer than this to the chord: straight edge.
CREASE_BEND_LIMIT = 0.25    # Max crease bend as a fraction of the adjacent triangle heights.
# Doubled skins: same-facing triangles within 3 deg that overlap along the normal, either
# coincident (the two copies of a curved skin are triangulated differently and cross each
# other) or one just under the other. In a solid, distinct same-facing surfaces never overlap
# this closely (a step or an engraving leaves a hole in the surface around it).
COPLANAR_TOL = 1e-4         # [m] Distance between the copies where they overlap.
COPLANAR_COS = 1.0 - 1.5e-3  # Normal agreement (~3 deg).
HIDDEN_DEPTH = 5e-4         # [m] A same-facing skin this close under another is hidden.
CANDIDATE_OFFSET = 2e-3     # [m] Plane offset window when searching doubled surfaces.
SLIVER_WIDTH = 1e-5         # [m] Uncovered leftovers narrower than this count as covered.
SEAM_GAP = 1e-5             # [m] Distinct vertices this close lie on a seam between skins.


def load_stl(path):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"Invalid binary STL: {path}")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f"Invalid binary STL size: {path}")
    record = np.dtype([("normal", "<3f4"), ("vertices", "<9f4"), ("attribute", "<u2")])
    triangles = np.frombuffer(data, dtype=record, count=count, offset=84)["vertices"]
    if not np.isfinite(triangles).all():
        raise ValueError(f"Non-finite STL data: {path}")
    return triangles.reshape(-1, 3, 3)


def unit(vectors):
    length = np.linalg.norm(vectors, axis=-1, keepdims=True)
    return vectors / np.where(length > 0.0, length, 1.0)


def weld(triangles):
    """Merge bit-identical vertices; drop degenerate and duplicate triangles."""
    vertices, inverse = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    vertices = vertices.astype(np.float64)
    faces = inverse.reshape(-1, 3)
    area2 = np.linalg.norm(np.cross(vertices[faces[:, 1]] - vertices[faces[:, 0]],
                                    vertices[faces[:, 2]] - vertices[faces[:, 0]]), axis=1)
    valid = ((faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) &
             (faces[:, 2] != faces[:, 0]) & (area2 > 1e-14))
    faces = faces[valid]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    duplicates = len(faces) - len(first)
    return vertices, faces[np.sort(first)], int((~valid).sum()), duplicates


def _clip(polygon, a, b, keep_left):
    """Clip a convex 2D polygon by the line a->b, keeping its left (or right) side."""
    if len(polygon) == 0:
        return polygon
    d = (b[0] - a[0]) * (polygon[:, 1] - a[1]) - (b[1] - a[1]) * (polygon[:, 0] - a[0])
    if not keep_left:
        d = -d
    d = np.where(np.abs(d) < 1e-15, 0.0, d)
    out = []
    for k in range(len(polygon)):
        j = (k + 1) % len(polygon)
        if d[k] >= 0.0:
            out.append(polygon[k])
        if (d[k] > 0.0 and d[j] < 0.0) or (d[k] < 0.0 and d[j] > 0.0):
            out.append(polygon[k] + (polygon[j] - polygon[k]) * (d[k] / (d[k] - d[j])))
    return np.array(out).reshape(-1, 2)


def _area2d(polygon):
    if len(polygon) < 3:
        return 0.0
    x, y = polygon[:, 0], polygon[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def _barycentric(points, triangle):
    """Barycentric coordinates (N,3) of 2D points in a 2D triangle."""
    a, b, c = triangle
    m = np.array([[b[0] - a[0], c[0] - a[0]], [b[1] - a[1], c[1] - a[1]]])
    beta_gamma = np.linalg.solve(m, (points - a).T).T
    return np.column_stack([1.0 - beta_gamma.sum(axis=1), beta_gamma])


def _wide(polygon):
    """False for slivers narrower than SLIVER_WIDTH (float noise between doubled skins)."""
    longest = np.linalg.norm(polygon - np.roll(polygon, 1, axis=0), axis=1).max()
    return 2.0 * _area2d(polygon) > SLIVER_WIDTH * longest


def _subtract(polygon, triangle, min_area):
    """Convex pieces of polygon minus a counter-clockwise triangle."""
    pieces, rest = [], polygon
    for k in range(3):
        a, b = triangle[k], triangle[(k + 1) % 3]
        outside = _clip(rest, a, b, keep_left=False)
        if _area2d(outside) > min_area:
            pieces.append(outside)
        rest = _clip(rest, a, b, keep_left=True)
        if _area2d(rest) <= min_area:
            break
    return pieces


def resolve_doubled_surfaces(vertices, faces, min_area=1e-12):
    """Keep exactly one visible copy of every doubled skin.

    A same-facing triangle j covers triangle i where they overlap along the normal and j is
    either coincident with i (within COPLANAR_TOL) or lies outside it by at most
    HIDDEN_DEPTH (a skin just under another one). Pass 1 drops, latest first, every
    triangle that kept triangles cover completely; this removes whole doubled skins without
    touching the rest. Pass 2 replaces each remaining partly covered triangle by a
    triangulation of its uncovered part; of two coincident copies the earlier one stays.
    Every point stays covered by a kept triangle, so no hole can open. Returns vertices,
    faces, a mask of the replacement faces and the numbers of removed and clipped triangles.
    """
    p = vertices[faces]
    normal = unit(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]))
    offset = np.einsum("ij,ij->i", normal, p[:, 0])
    # Candidates: nearly parallel planes. The plane offset is measured at the origin, where
    # a tiny tilt is amplified, so the search is loose and the distance is checked locally.
    descriptor = np.column_stack([normal / math.sqrt(2.0 * (1.0 - COPLANAR_COS)),
                                  offset / CANDIDATE_OFFSET])
    nearby = {}
    for i, j in cKDTree(descriptor).query_pairs(1.0, output_type="ndarray"):
        nearby.setdefault(int(i), []).append(int(j))
        nearby.setdefault(int(j), []).append(int(i))

    def difference(i, others, earlier_only):
        """Convex 2D pieces of triangle i minus the parts that `others` cover."""
        origin, axis_u = p[i, 0], unit(p[i, 1] - p[i, 0])
        axis_v = np.cross(normal[i], axis_u)
        to2d = lambda q: np.column_stack([(q - origin) @ axis_u, (q - origin) @ axis_v])
        polygon = to2d(p[i])
        pieces, changed = [polygon], False
        for j in sorted(others):
            cover = to2d(p[j])
            height = (p[j] - origin) @ normal[i]
            if _area2d(cover) < 0.0:
                cover, height = cover[::-1], height[::-1]
            overlap = polygon
            for k in range(3):
                overlap = _clip(overlap, cover[k], cover[(k + 1) % 3], keep_left=True)
            # Narrow overlaps along an edge are float noise, unless the triangle itself is a
            # sliver that the other copy covers.
            if _area2d(overlap) <= min_area or (
                    not _wide(overlap) and _area2d(overlap) < 0.5 * _area2d(polygon)):
                continue
            # Height of triangle j above triangle i where they overlap.
            above = _barycentric(overlap, cover) @ height
            coincident = np.abs(above).max() <= COPLANAR_TOL
            outside = above.min() >= -COPLANAR_TOL and above.max() <= HIDDEN_DEPTH
            if not (outside if not coincident else (j < i or not earlier_only)):
                continue
            changed = True
            pieces = [piece for current in pieces for piece in _subtract(current, cover, min_area)]
            if not pieces:
                break
        if sum(_area2d(piece) for piece in pieces) > _area2d(polygon) * (1.0 + 1e-6):
            raise RuntimeError(f"Clipping grew triangle {i}")
        # Slivers between two copies of the same skin are float noise: treat them as covered.
        pieces = [piece for piece in pieces if _wide(piece)]
        return [origin + piece[:, :1] * axis_u + piece[:, 1:] * axis_v for piece in pieces], changed

    keep = np.ones(len(faces), dtype=bool)
    for i in sorted(nearby, reverse=True):
        pieces, changed = difference(i, [j for j in nearby[i] if keep[j]], earlier_only=False)
        if changed and not pieces:
            keep[i] = False
    removed = int((~keep).sum())

    original = cKDTree(vertices)
    new_vertices, new_index, new_faces = [], {}, []

    def vertex_id(point):
        distance, nearest = original.query(point)
        if distance < 1e-9:                         # Reuse existing vertices.
            return int(nearest)
        key = tuple(np.round(point / 1e-9).astype(np.int64))
        if key not in new_index:
            new_index[key] = len(vertices) + len(new_vertices)
            new_vertices.append(point)
        return new_index[key]

    clipped = 0
    survivors = keep.copy()
    for i in sorted(nearby):
        if not survivors[i]:
            continue
        pieces, changed = difference(i, [j for j in nearby[i] if survivors[j]], earlier_only=True)
        if not changed:
            continue
        keep[i] = False
        clipped += 1
        for piece in pieces:
            ids = [vertex_id(point) for point in piece]
            for k in range(1, len(ids) - 1):
                tri = (ids[0], ids[k], ids[k + 1])
                if len(set(tri)) == 3:
                    new_faces.append(tri)
    if new_vertices:
        vertices = np.vstack([vertices, np.array(new_vertices)])
    added = np.array(new_faces, dtype=np.int64).reshape(-1, 3)
    faces = np.vstack([faces[keep], added])
    replacement = np.r_[np.zeros(int(keep.sum()), bool), np.ones(len(added), bool)]
    q = vertices[faces]
    area2 = np.linalg.norm(np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]), axis=1)
    valid = area2 > 1e-15                           # Drop slivers left by the clipping.
    return vertices, faces[valid], replacement[valid], removed, clipped


class Topology:
    """Half-edge view of a triangle list. Half-edge k of a face runs corner k -> k+1."""

    def __init__(self, vertices, faces, fixed):
        self.vertices, self.faces, self.fixed = vertices, faces, fixed
        count = len(faces)
        p = vertices[faces]
        cross = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
        self.face_normal = unit(cross)
        half = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
        self.half_face = np.tile(np.arange(count), 3)
        self.half_corner = np.repeat(np.arange(3), count)
        self.half = half
        self.edges, self.half_edge, edge_count = np.unique(
            np.sort(half, axis=1), axis=0, return_inverse=True, return_counts=True)
        self.half_edge = self.half_edge.reshape(-1)
        order = np.argsort(self.half_edge, kind="stable")
        starts = np.r_[0, np.cumsum(edge_count)[:-1]]
        self.edge_halves = [order[s:s + n] for s, n in zip(starts, edge_count)]

        # Smooth edges: exactly two consistently oriented faces at a small dihedral angle.
        smooth = np.zeros(len(self.edges), dtype=bool)
        pairs = edge_count == 2
        first = order[starts[pairs]]
        second = order[starts[pairs] + 1]
        opposite = (half[first, 0] == half[second, 1]) & (half[first, 1] == half[second, 0])
        cosine = np.einsum("ij,ij->i", self.face_normal[self.half_face[first]],
                           self.face_normal[self.half_face[second]])
        crease = np.zeros(len(self.edges), dtype=bool)
        limit = math.cos(math.radians(CREASE_ANGLE_DEG))
        smooth[np.flatnonzero(pairs)] = opposite & (cosine > limit)
        crease[np.flatnonzero(pairs)] = opposite & (cosine <= limit)
        self.smooth, self.crease = smooth, crease
        # Faces at open or non-manifold edges (seams left by removed doubled skins, where the
        # neighbor is geometric but not topological) and clipped replacement faces keep their
        # source geometry: a curved patch there could bend into the unconnected neighbor.
        frozen = fixed.copy()
        loose = np.zeros(len(vertices), dtype=bool)
        loose[self.edges[~(smooth | crease)].ravel()] = True
        # Distinct vertices closer than SEAM_GAP mark a seam between unconnected skins.
        loose[cKDTree(vertices).query_pairs(SEAM_GAP, output_type="ndarray").ravel()] = True
        frozen |= loose[faces].any(axis=1)
        straight = ~(smooth | crease)
        straight[self.half_edge[np.flatnonzero(np.tile(frozen, 3))]] = True
        self.straight = straight

        # Corner groups: corners around a vertex joined across smooth edges.
        a, b = first[smooth[pairs]], second[smooth[pairs]]
        corner = lambda h, step: (self.half_face[h] * 3 + (self.half_corner[h] + step) % 3)
        rows = np.concatenate([corner(a, 0), corner(a, 1)])
        cols = np.concatenate([corner(b, 1), corner(b, 0)])
        graph = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(3 * count, 3 * count))
        _, self.corner_group = connected_components(graph, directed=False)

        # Group normals weighted by corner angle and face area.
        angle = np.empty((count, 3))
        for k in range(3):
            e1 = p[:, (k + 1) % 3] - p[:, k]
            e2 = p[:, (k + 2) % 3] - p[:, k]
            angle[:, k] = np.arctan2(np.linalg.norm(np.cross(e1, e2), axis=1),
                                     np.einsum("ij,ij->i", e1, e2))
        # Area weighting keeps large flat faces flat where they meet small fillet facets.
        weight = angle * np.linalg.norm(cross, axis=1)[:, None]
        weighted = (weight[:, :, None] * self.face_normal[:, None, :]).reshape(-1, 3)
        sums = np.zeros((self.corner_group.max() + 1, 3))
        np.add.at(sums, self.corner_group, weighted)
        self.corner_normal = unit(sums)[self.corner_group].reshape(count, 3, 3)

        # Crease tangents at vertices with exactly two crease edges, no other sharp edge
        # and a gentle turn.
        incident = {}
        for e in np.flatnonzero(~smooth):
            for v in self.edges[e]:
                incident.setdefault(int(v), []).append(int(e))
        self.tangent = {}
        cos_turn = math.cos(math.radians(CREASE_TURN_DEG))
        for v, edges in incident.items():
            if len(edges) != 2 or not crease[edges].all():
                continue
            others = [int(self.edges[e][0] if self.edges[e][1] == v else self.edges[e][1])
                      for e in edges]
            e1 = vertices[others[0]] - vertices[v]
            e2 = vertices[others[1]] - vertices[v]
            if -np.dot(unit(e1), unit(e2)) < cos_turn:
                continue
            # Chord between both neighbors: exact on evenly split arcs, and dominated by the
            # long side where a straight crease runs into a small rounded corner.
            t = e1 - e2
            if np.linalg.norm(t) > 0.0:
                self.tangent[v] = unit(t)

        # Smallest height of the triangles on each edge, measured from that edge.
        length = np.linalg.norm(vertices[half[:, 1]] - vertices[half[:, 0]], axis=1)
        height = np.linalg.norm(cross, axis=1)[self.half_face] / length
        self.edge_height = np.full(len(self.edges), np.inf)
        np.minimum.at(self.edge_height, self.half_edge, height)


def edge_controls(topo, straight):
    """Inner cubic Bezier control points of every edge: (ctrl near lo, ctrl near hi)."""
    v = topo.vertices
    lo, hi = topo.edges[:, 0], topo.edges[:, 1]
    p_lo, p_hi = v[lo], v[hi]
    c_lo = (2.0 * p_lo + p_hi) / 3.0
    c_hi = (2.0 * p_hi + p_lo) / 3.0
    for e in np.flatnonzero(topo.smooth & ~straight):
        h = topo.edge_halves[e][0]
        f, k = topo.half_face[h], topo.half_corner[h]
        n_from, n_to = topo.corner_normal[f, k], topo.corner_normal[f, (k + 1) % 3]
        n_lo, n_hi = (n_from, n_to) if topo.half[h, 0] == lo[e] else (n_to, n_from)
        d = p_hi[e] - p_lo[e]
        c_lo[e] = (2.0 * p_lo[e] + p_hi[e] - np.dot(d, n_lo) * n_lo) / 3.0
        c_hi[e] = (2.0 * p_hi[e] + p_lo[e] + np.dot(d, n_hi) * n_hi) / 3.0
    for e in np.flatnonzero(topo.crease & ~straight):
        d = p_hi[e] - p_lo[e]
        t = topo.tangent.get(int(lo[e]))
        if t is not None:
            c_lo[e] = p_lo[e] + np.dot(d, t) * t / 3.0
        t = topo.tangent.get(int(hi[e]))
        if t is not None:
            c_hi[e] = p_hi[e] - np.dot(d, t) * t / 3.0
    chord = unit(p_hi - p_lo)
    deviation = np.maximum(
        np.linalg.norm(np.cross(c_lo - p_lo, chord), axis=1),
        np.linalg.norm(np.cross(c_hi - p_lo, chord), axis=1))
    # A crease bends within the faces' planes; keep it straight where the bend would reach
    # across a thin adjacent triangle (tiny holes and slivers) and fold the surface.
    too_bent = topo.crease & (deviation > CREASE_BEND_LIMIT * topo.edge_height)
    c_lo[too_bent] = (2.0 * p_lo[too_bent] + p_hi[too_bent]) / 3.0
    c_hi[too_bent] = (2.0 * p_hi[too_bent] + p_lo[too_bent]) / 3.0
    return c_lo, c_hi, (deviation > CURVE_TOL) & ~too_bent


def pn_normals(p, n, bary):
    """Quadratic PN normals of faces p/n (F,3,3) at barycentric points (M,3) -> (F,M,3)."""
    mids = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        d = p[:, j] - p[:, i]
        s = n[:, i] + n[:, j]
        scale = 2.0 * np.einsum("ij,ij->i", d, s) / np.einsum("ij,ij->i", d, d)
        mid = s - scale[:, None] * d
        fallback = np.linalg.norm(mid, axis=1) < 1e-9
        mid[fallback] = s[fallback]
        mids.append(unit(mid))
    u, v, w = bary[:, 0], bary[:, 1], bary[:, 2]
    result = (n[:, None, 0] * (u * u)[None, :, None] + n[:, None, 1] * (v * v)[None, :, None] +
              n[:, None, 2] * (w * w)[None, :, None] + mids[0][:, None] * (u * v)[None, :, None] +
              mids[1][:, None] * (v * w)[None, :, None] + mids[2][:, None] * (w * u)[None, :, None])
    return unit(result)


def refine(topo, level):
    """Refine all faces; patches that fold get straight edges and are sampled again."""
    straight = topo.straight.copy()
    face_edges = topo.half_edge.reshape(3, len(topo.faces)).T
    while True:
        result, folded = _refine(topo, level, straight)
        if folded.size == 0:
            return result
        straight[face_edges[folded].ravel()] = True


def _refine(topo, level, straight):
    v, faces = topo.vertices, topo.faces
    count = len(faces)
    c_lo, c_hi, curved_edge = edge_controls(topo, straight)
    face_edges = topo.half_edge.reshape(3, count).T          # edge of half-edge k, per face
    curved_face = curved_edge[face_edges].any(axis=1)
    split_edge = np.zeros(len(topo.edges), dtype=bool)
    split_edge[face_edges[curved_face].ravel()] = True

    positions = [v]
    edge_base = np.full(len(topo.edges), -1, dtype=np.int64)
    next_id = len(v)
    split = np.flatnonzero(split_edge)
    if split.size:
        t = np.arange(1, level) / level
        b0, b1, b2, b3 = (1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3
        p0, p3 = v[topo.edges[split, 0]], v[topo.edges[split, 1]]
        pts = (b0[None, :, None] * p0[:, None] + b1[None, :, None] * c_lo[split][:, None] +
               b2[None, :, None] * c_hi[split][:, None] + b3[None, :, None] * p3[:, None])
        edge_base[split] = next_id + np.arange(split.size) * (level - 1)
        positions.append(pts.reshape(-1, 3))
        next_id += split.size * (level - 1)

    def edge_point(e, start, k):
        """Vertex id of the k-th of `level` steps along edge e, counted from vertex `start`."""
        step = np.where(topo.edges[e, 0] == start, k, level - k)
        return edge_base[e] + step - 1

    out_faces, out_normals = [], []
    p = v[faces]
    n = topo.corner_normal

    # Curved faces: uniform PN grid.
    cf = np.flatnonzero(curved_face)
    grid = [(a, b) for b in range(level + 1) for a in range(level + 1 - b)]
    index = {ab: i for i, ab in enumerate(grid)}
    bary = np.array([((level - a - b) / level, a / level, b / level) for a, b in grid])
    if cf.size:
        e01, e12, e20 = face_edges[cf, 0], face_edges[cf, 1], face_edges[cf, 2]
        f0, f1, f2 = faces[cf, 0], faces[cf, 1], faces[cf, 2]

        def ctrl(e, start):
            return np.where((topo.edges[e, 0] == start)[:, None], c_lo[e], c_hi[e])

        b300, b030, b003 = p[cf, 0], p[cf, 1], p[cf, 2]
        b210, b120 = ctrl(e01, f0), ctrl(e01, f1)
        b021, b012 = ctrl(e12, f1), ctrl(e12, f2)
        b102, b201 = ctrl(e20, f2), ctrl(e20, f0)
        mean_edge = (b210 + b120 + b021 + b012 + b102 + b201) / 6.0
        b111 = mean_edge + (mean_edge - (b300 + b030 + b003) / 3.0) / 2.0
        ids = np.empty((cf.size, len(grid)), dtype=np.int64)
        interior = [(a, b) for a, b in grid if a > 0 and b > 0 and a + b < level]
        for a, b in grid:
            i = index[(a, b)]
            if (a, b) == (0, 0):
                ids[:, i] = f0
            elif (a, b) == (level, 0):
                ids[:, i] = f1
            elif (a, b) == (0, level):
                ids[:, i] = f2
            elif b == 0:
                ids[:, i] = edge_point(e01, f0, a)
            elif a + b == level:
                ids[:, i] = edge_point(e12, f1, b)
            elif a == 0:
                ids[:, i] = edge_point(e20, f0, b)
        if interior:
            ib = bary[[index[ab] for ab in interior]]
            u, s, w = ib[:, 0], ib[:, 1], ib[:, 2]
            basis = [u ** 3, s ** 3, w ** 3, 3 * u * u * s, 3 * u * s * s, 3 * s * s * w,
                     3 * s * w * w, 3 * u * w * w, 3 * u * u * w, 6 * u * s * w]
            control = [b300, b030, b003, b210, b120, b021, b012, b102, b201, b111]
            pts = sum(c[:, None, :] * k[None, :, None] for c, k in zip(control, basis))
            ids[:, [index[ab] for ab in interior]] = (
                next_id + np.arange(cf.size * len(interior)).reshape(cf.size, -1))
            positions.append(pts.reshape(-1, 3))
            next_id += cf.size * len(interior)
        normals = pn_normals(p[cf], n[cf], bary)
        tris = []
        for b in range(level):
            for a in range(level - b):
                tris.append((index[(a, b)], index[(a + 1, b)], index[(a, b + 1)]))
                if a + b < level - 1:
                    tris.append((index[(a + 1, b)], index[(a + 1, b + 1)], index[(a, b + 1)]))
        tris = np.array(tris)
        out_faces.append(ids[:, tris].reshape(-1, 3))
        out_normals.append(normals[:, tris].reshape(-1, 3, 3))
        # A sub-triangle facing away from its interpolated normals means the patch folded.
        q = np.concatenate(positions)[out_faces[-1]]
        facing = np.einsum("ij,ij->i", np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]),
                           out_normals[-1].sum(axis=1))
        folded = np.unique(cf[np.flatnonzero(facing <= 0.0) // len(tris)])
        if folded.size:
            return None, folded

    # Flat faces: unchanged, or fanned around the centroid to meet split neighbors.
    flat = np.flatnonzero(~curved_face)
    fan = flat[split_edge[face_edges[flat]].any(axis=1)]
    plain = np.setdiff1d(flat, fan)
    out_faces.append(faces[plain])
    out_normals.append(n[plain])
    for f in fan:
        ring, ring_bary = [], []
        for k in range(3):
            start, e = faces[f, k], face_edges[f, k]
            ring.append(start)
            ring_bary.append(np.eye(3)[k])
            if split_edge[e]:
                for step in range(1, level):
                    ring.append(int(edge_point(np.array([e]), start, step)[0]))
                    weight = np.zeros(3)
                    weight[k], weight[(k + 1) % 3] = 1 - step / level, step / level
                    ring_bary.append(weight)
        positions.append(p[f].mean(axis=0, keepdims=True))
        center = next_id
        next_id += 1
        ring_bary.append(np.full(3, 1.0 / 3.0))
        normals = pn_normals(p[f][None], n[f][None], np.array(ring_bary))[0]
        m = len(ring)
        out_faces.append(np.array([(ring[i], ring[(i + 1) % m], center) for i in range(m)]))
        out_normals.append(np.stack([np.stack([normals[i], normals[(i + 1) % m], normals[m]])
                                     for i in range(m)]))

    return (np.concatenate(positions), np.concatenate(out_faces),
            np.concatenate(out_normals), int(curved_face.sum())), np.empty(0, dtype=np.int64)


def quantize(positions, faces, corner_normals):
    """Round positions as written to OBJ, weld equal ones, drop collapsed triangles."""
    text = np.array([f"{x:.7g} {y:.7g} {z:.7g}" for x, y, z in positions])
    text, first, inverse = np.unique(text, return_index=True, return_inverse=True)
    positions = np.array([[float(c) for c in t.split()] for t in text])
    faces = inverse.reshape(-1)[faces]
    q = positions[faces]
    valid = np.linalg.norm(np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]), axis=1) > 1e-16
    return positions, faces[valid], corner_normals[valid]


def write_obj(path, source, positions, faces, corner_normals, summary):
    # Drop unused positions (none expected) and share identical normals.
    used, faces = np.unique(faces, return_inverse=True)
    faces = faces.reshape(-1, 3)
    positions = positions[used]
    rounded = np.round(corner_normals.reshape(-1, 3), 6)
    normals, normal_index = np.unique(rounded, axis=0, return_inverse=True)
    normal_index = normal_index.reshape(-1, 3) + 1
    faces = faces + 1
    lines = [f"# Generated from mujoco/assets/visual/{source.name} by",
             "# tools/generate_visual_meshes.py; do not edit by hand.",
             f"# {summary}"]
    lines += [f"v {x:.7g} {y:.7g} {z:.7g}" for x, y, z in positions]
    lines += [f"vn {x:.6g} {y:.6g} {z:.6g}" for x, y, z in normals]
    lines += [f"f {a}//{na} {b}//{nb} {c}//{nc}"
              for (a, b, c), (na, nb, nc) in zip(faces.tolist(), normal_index.tolist())]
    path.write_text("\n".join(lines) + "\n", encoding="ascii")
    return len(positions), len(normals)


def convert(source, destination, level):
    vertices, faces, degenerate, duplicates = weld(load_stl(source))
    vertices, faces, fixed, covered, partial = resolve_doubled_surfaces(vertices, faces)
    topo = Topology(vertices, faces, fixed)
    positions, out_faces, normals, curved = refine(topo, level)
    positions, out_faces, normals = quantize(positions, out_faces, normals)
    open_edges = sum(len(h) == 1 for h in topo.edge_halves)
    nonmanifold = sum(len(h) > 2 for h in topo.edge_halves)
    summary = (f"{duplicates} duplicate, {covered} doubled and {degenerate} degenerate source "
               f"triangles removed, {partial} partly doubled ones clipped; {curved} curved "
               f"patches at level {level}; {len(out_faces)} triangles")
    nv, nn = write_obj(destination, source, positions, out_faces, normals, summary)
    return (f"{source.stem}: {summary}; {nv} vertices, {nn} normals; open edges {open_edges}, "
            f"non-manifold edges {nonmanifold}")


def main(argv=None):
    package = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--output-dir", type=Path, default=package / "mujoco/assets/visual")
    parser.add_argument("--level", type=int, default=LEVEL)
    parser.add_argument("meshes", nargs="*", default=MESHES)
    args = parser.parse_args(argv)
    if args.level < 1:
        parser.error("--level must be >= 1")
    source_dir = package / "mujoco/assets/visual"
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for name in args.meshes:
        print(convert(source_dir / f"{name}.stl", args.output_dir / f"{name}.obj", args.level),
              flush=True)


if __name__ == "__main__":
    sys.exit(main())
