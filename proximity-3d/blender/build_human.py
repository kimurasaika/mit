"""build_human.py - procedural, skinned field workers for proximity-3d: worker_a (male, 1.70 m) and
worker_b (female, 1.60 m), exported as PXM (assets/models/worker_a.js, worker_b.js).

    blender.exe -b --factory-startup --python-exit-code 1 --python blender/build_human.py --
        [--only worker_a|worker_b] [--out DIR] [--blend FILE] [--voxel 0.005] [--tris 18500]

Method
------
1. The CLOTHED body is one signed distance field (SDF): ~110 anatomical primitives (lofted torso
   cross-sections, tapered capsules, ellipsoids, rounded boxes, rings) combined with smooth unions
   (organic joins: shoulders, neck, crotch, face) and hard unions (clothing edges: shirt hem, cuffs,
   collar, boot rim, sole) plus a few smooth subtractions (eye sockets, open collar).
2. The SDF is sampled on a voxel grid (5 mm) and meshed with surface nets (one continuous, closed,
   organic mesh), every vertex is projected back onto the exact SDF surface, then Blender's quadric
   decimation reduces it to the triangle budget (denser on the face, hands and joints).
3. Each face gets the material of the primitive that forms the surface there (skin / hair / shirt /
   trousers / boot / sole); colours are baked into a colour attribute together with SDF ambient
   occlusion, eyebrows, lips and field dirt (PXM v1 has no textures).
4. Skin weights are computed here (not bone heat): soft membership of every vertex in the body
   parts (torso / arms / legs, from the primitive distances) x smooth joint-plane blends along each
   bone chain, then Laplacian-smoothed on the mesh and limited to 4 influences.
5. Rigid parts are separate meshes parented to bones: hat (worker_a straw hat / worker_b cap with
   neck cloth, role "hat"), eyes, and the SafeDor armband on the LEFT upper arm (band + module +
   emissive LED, role "armband" / "armband_led") with marker "tag" at the module centre.

Conventions (MODEL-FORMAT.md): metres, Blender Z up, front +X, left +Y (three.js: left = -Z),
origin on the ground between the feet, A-pose. Bone names exactly as SPEC-3D.md. The armature node
"rig" carries px_rig (JSON): measurements + ground-contact proxy spheres for src/actors/human.js.
"""

import json
import math
import os
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True      # no __pycache__ inside the project
sys.path.insert(0, HERE)
import export_pxm  # noqa: E402
from pxm_helpers import srgb_to_linear, new_collection, link, parent_to_bone, marker, set_role, shade  # noqa: E402

PROJECT = os.path.dirname(HERE)
T0 = time.time()


def log(*a):
    print("[build_human %6.1fs]" % (time.time() - T0), *a, flush=True)


def V(*a):
    return np.array(a, dtype=np.float64)


def nrm(v):
    v = np.asarray(v, dtype=np.float64)
    return v / max(np.linalg.norm(v), 1e-12)


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


# =============================================================================================
# SDF primitives. sdf(x, y, z) takes broadcastable arrays (a grid block or flat point lists).
# =============================================================================================

class Prim:
    op = "add"          # add (smooth union, k) | hard (min) | sub (smooth subtraction, k)
    k = 0.0
    part = "torso"      # weights: torso | arm.L | arm.R | leg.L | leg.R
    layer = "skin"      # material layer
    pad = 0.0           # extra AABB padding (approximate SDFs)

    def setup(self, op="add", k=0.0, part="torso", layer="skin"):
        self.op, self.k, self.part, self.layer = op, k, part, layer
        return self

    def bounds(self):
        raise NotImplementedError

    def sdf(self, x, y, z):
        raise NotImplementedError


class Sphere(Prim):
    def __init__(self, c, r):
        self.c, self.r = V(*c), r

    def bounds(self):
        return self.c - self.r, self.c + self.r

    def sdf(self, x, y, z):
        return np.sqrt((x - self.c[0]) ** 2 + (y - self.c[1]) ** 2 + (z - self.c[2]) ** 2) - self.r


def frame_from(axis_z, hint_x=(1, 0, 0)):
    """3x3 matrix whose columns are a right-handed frame with column 2 = axis_z."""
    z = nrm(axis_z)
    hx = V(*hint_x)
    if abs(np.dot(hx, z)) > 0.95:
        hx = V(0, 1, 0) if abs(z[1]) < 0.9 else V(1, 0, 0)
    x = nrm(hx - np.dot(hx, z) * z)
    y = np.cross(z, x)
    return np.stack([x, y, z], 1)


class Xformed(Prim):
    """Base for primitives defined in a local frame: q = R^T (p - c)."""

    def local(self, x, y, z):
        R, c = self.R, self.c
        dx, dy, dz = x - c[0], y - c[1], z - c[2]
        return (R[0, 0] * dx + R[1, 0] * dy + R[2, 0] * dz,
                R[0, 1] * dx + R[1, 1] * dy + R[2, 1] * dz,
                R[0, 2] * dx + R[1, 2] * dy + R[2, 2] * dz)

    def obb_bounds(self, half):
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * half
        w = corners @ self.R.T + self.c
        return w.min(0), w.max(0)


class Ellipsoid(Xformed):
    """iq's ellipsoid distance bound; R columns = local axes (radii along them)."""

    def __init__(self, c, radii, R=None):
        self.c, self.r = V(*c), V(*radii)
        self.R = np.eye(3) if R is None else np.asarray(R, dtype=np.float64)

    def bounds(self):
        return self.obb_bounds(self.r)

    def sdf(self, x, y, z):
        qx, qy, qz = self.local(x, y, z)
        r = self.r
        k0 = np.sqrt((qx / r[0]) ** 2 + (qy / r[1]) ** 2 + (qz / r[2]) ** 2)
        k1 = np.sqrt((qx / r[0] ** 2) ** 2 + (qy / r[1] ** 2) ** 2 + (qz / r[2] ** 2) ** 2)
        return k0 * (k0 - 1.0) / np.maximum(k1, 1e-9)


class RoundCone(Prim):
    """Tapered capsule a(r1) -> b(r2) (iq, exact). Optional elliptic squash `sq` across axis `sq_axis`."""

    def __init__(self, a, b, r1, r2):
        self.a, self.b, self.r1, self.r2 = V(*a), V(*b), r1, r2

    def bounds(self):
        r = max(self.r1, self.r2)
        return np.minimum(self.a, self.b) - r, np.maximum(self.a, self.b) + r

    def sdf(self, x, y, z):
        return sd_round_cone(x - self.a[0], y - self.a[1], z - self.a[2], self.b - self.a, self.r1, self.r2)


def sd_round_cone(px, py, pz, ba, r1, r2):
    l2 = float(ba @ ba)
    rr = r1 - r2
    a2 = l2 - rr * rr
    il2 = 1.0 / l2
    yv = px * ba[0] + py * ba[1] + pz * ba[2]
    zv = yv - l2
    cx, cy, cz = px * l2 - ba[0] * yv, py * l2 - ba[1] * yv, pz * l2 - ba[2] * yv
    x2 = cx * cx + cy * cy + cz * cz
    y2 = yv * yv * l2
    z2 = zv * zv * l2
    k = math.copysign(1.0, rr) * rr * rr * x2 if rr != 0 else 0.0 * x2
    d_b = np.sqrt(x2 + z2) * il2 - r2
    d_a = np.sqrt(x2 + y2) * il2 - r1
    d_m = (np.sqrt(np.maximum(x2 * a2 * il2, 0.0)) + yv * rr) * il2 - r1
    return np.where(np.sign(zv) * a2 * z2 > k, d_b, np.where(np.sign(yv) * a2 * y2 < k, d_a, d_m))


class EllipticCone(Xformed):
    """Round cone along local z from 0 to L, cross-section squashed by `sq` along local y."""

    def __init__(self, a, b, r1, r2, ydir, sq):
        self.c = V(*a)
        ax = V(*b) - self.c
        self.L = float(np.linalg.norm(ax))
        z = nrm(ax)
        yv = nrm(V(*ydir) - np.dot(V(*ydir), z) * z)
        xv = np.cross(yv, z)
        self.R = np.stack([xv, yv, z], 1)
        self.r1, self.r2, self.sq = r1, r2, sq

    def bounds(self):
        r = max(self.r1, self.r2)
        lo, hi = self.obb_bounds(V(r, r, self.L / 2 + r))
        mid = self.R @ V(0, 0, self.L / 2)
        return lo + mid, hi + mid

    def sdf(self, x, y, z):
        qx, qy, qz = self.local(x, y, z)
        return sd_round_cone(qx, qy / self.sq, qz, V(0, 0, self.L), self.r1, self.r2) * self.sq


class RoundBox(Xformed):
    def __init__(self, c, half, R=None, r=0.0):
        self.c, self.h, self.rr = V(*c), V(*half), r
        self.R = np.eye(3) if R is None else np.asarray(R, dtype=np.float64)

    def bounds(self):
        return self.obb_bounds(self.h)

    def sdf(self, x, y, z):
        q = self.local(x, y, z)
        qx, qy, qz = [np.abs(q[i]) - self.h[i] + self.rr for i in range(3)]
        out = np.sqrt(np.maximum(qx, 0) ** 2 + np.maximum(qy, 0) ** 2 + np.maximum(qz, 0) ** 2)
        return out + np.minimum(np.maximum(qx, np.maximum(qy, qz)), 0.0) - self.rr


class Torus(Xformed):
    def __init__(self, c, axis, R, r):
        self.c, self.Rm, self.rm = V(*c), R, r
        self.R = frame_from(axis)

    def bounds(self):
        return self.obb_bounds(V(self.Rm + self.rm, self.Rm + self.rm, self.rm))

    def sdf(self, x, y, z):
        qx, qy, qz = self.local(x, y, z)
        return np.sqrt((np.sqrt(qx * qx + qy * qy) - self.Rm) ** 2 + qz * qz) - self.rm


class CatmullRom:
    """Smooth 1D interpolation through knots (clamped ends) for loft profiles."""

    def __init__(self, xs, ys):
        self.x = np.asarray(xs, dtype=np.float64)
        self.y = np.asarray(ys, dtype=np.float64)

    def __call__(self, q):
        x, y = self.x, self.y
        q = np.clip(q, x[0], x[-1])
        i = np.clip(np.searchsorted(x, q) - 1, 0, len(x) - 2)
        t = (q - x[i]) / (x[i + 1] - x[i])
        y0 = y[np.maximum(i - 1, 0)]
        y1, y2 = y[i], y[i + 1]
        y3 = y[np.minimum(i + 2, len(x) - 1)]
        # uniform Catmull-Rom (knots are roughly evenly spaced)
        return 0.5 * ((2 * y1) + (-y0 + y2) * t + (2 * y0 - 5 * y1 + 4 * y2 - y3) * t * t
                      + (-y0 + 3 * y1 - 3 * y2 + y3) * t * t * t)


class Loft(Prim):
    """Vertical loft of egg-shaped cross-sections: half-width W(z), front F(z), back B(z), centre
    x C(z). Bottom/top caps flat with rounding rb/rt (rt=None: round dome)."""

    def __init__(self, zs, W, F, B, C, rb=0.004, rt=0.03, yc=0.0):
        self.z0, self.z1 = zs[0], zs[-1]
        self.W, self.F, self.B, self.C = (CatmullRom(zs, v) for v in (W, F, B, C))
        self.rb, self.rt, self.yc = rb, rt, yc
        self.maxw, self.maxf, self.maxb = max(W), max(F), max(B)
        self.minc, self.maxc = min(C), max(C)

    def bounds(self):
        return (V(self.minc - self.maxb, self.yc - self.maxw, self.z0),
                V(self.maxc + self.maxf, self.yc + self.maxw, self.z1))

    def d2(self, x, y, z):
        zc = np.clip(z, self.z0, self.z1)
        W, F, B, C = self.W(zc), self.F(zc), self.B(zc), self.C(zc)
        u = x - C
        v = y - self.yc
        ex = np.where(u > 0, F, B)
        k0 = np.sqrt((u / ex) ** 2 + (v / W) ** 2)
        k1 = np.sqrt((u / ex ** 2) ** 2 + (v / W ** 2) ** 2)
        return k0 * (k0 - 1.0) / np.maximum(k1, 1e-9)

    def sdf(self, x, y, z):
        d2 = self.d2(x, y, z)
        # rounded extrusion between z0 and z1 (separate radii at the bottom / top)
        zmid = 0.5 * (self.z0 + self.z1)
        r = np.where(z < zmid, self.rb, self.rt)
        dz = np.where(z < zmid, self.z0 - z, z - self.z1)
        qa, qb = d2 + r, dz + r
        return np.sqrt(np.maximum(qa, 0) ** 2 + np.maximum(qb, 0) ** 2) + np.minimum(np.maximum(qa, qb), 0) - r


class Fn(Prim):
    """Prim from a function + explicit bounds (clips, shells, intersections)."""

    def __init__(self, fn, lo, hi):
        self.fn, self.lo, self.hi = fn, V(*lo), V(*hi)

    def bounds(self):
        return self.lo, self.hi

    def sdf(self, x, y, z):
        return self.fn(x, y, z)


def clip_plane(prim, p0, n):
    """prim intersected with the half-space dot(p - p0, n) <= 0."""
    p0, n = V(*p0), nrm(n)
    lo, hi = prim.bounds()

    def f(x, y, z):
        return np.maximum(prim.sdf(x, y, z), (x - p0[0]) * n[0] + (y - p0[1]) * n[1] + (z - p0[2]) * n[2])
    return Fn(f, lo, hi)


def vmax(arrs):
    """Elementwise max of broadcastable arrays."""
    out = arrs[0]
    for a in arrs[1:]:
        out = np.maximum(out, a)
    return out


def smin(a, b, k):
    if k <= 0:
        return np.minimum(a, b)
    h = np.clip(0.5 + 0.5 * (b - a) / k, 0.0, 1.0)
    return b + (a - b) * h - k * h * (1.0 - h)


def ssub(base, cut, k):
    """base minus cut, smooth."""
    if k <= 0:
        return np.maximum(base, -cut)
    h = np.clip(0.5 - 0.5 * (base + cut) / k, 0.0, 1.0)
    return base + (-cut - base) * h + k * h * (1.0 - h)


def combine(D, d, p):
    if p.op == "add":
        return smin(D, d, p.k)
    if p.op == "hard":
        return np.minimum(D, d)
    if p.op == "sub":
        return ssub(D, d, p.k)
    raise ValueError(p.op)


CAP = 0.05
DEC_FACTOR = 0.003       # decimation protection strength of the "keep" weights (face, hands, joints)


def eval_grid(prims, lo, h, shape):
    nx, ny, nz = shape
    xs = (lo[0] + h * np.arange(nx)).astype(np.float32)
    ys = (lo[1] + h * np.arange(ny)).astype(np.float32)
    zs = (lo[2] + h * np.arange(nz)).astype(np.float32)
    D = np.full(shape, CAP, np.float32)
    for p in prims:
        blo, bhi = p.bounds()
        pad = p.k + 2.5 * h + p.pad
        i0 = max(0, int(math.floor((blo[0] - pad - lo[0]) / h)))
        i1 = min(nx, int(math.ceil((bhi[0] + pad - lo[0]) / h)) + 1)
        j0 = max(0, int(math.floor((blo[1] - pad - lo[1]) / h)))
        j1 = min(ny, int(math.ceil((bhi[1] + pad - lo[1]) / h)) + 1)
        k0 = max(0, int(math.floor((blo[2] - pad - lo[2]) / h)))
        k1 = min(nz, int(math.ceil((bhi[2] + pad - lo[2]) / h)) + 1)
        if i0 >= i1 or j0 >= j1 or k0 >= k1:
            continue
        X = xs[i0:i1, None, None].astype(np.float64)
        Y = ys[None, j0:j1, None].astype(np.float64)
        Z = zs[None, None, k0:k1].astype(np.float64)
        d = np.broadcast_to(p.sdf(X, Y, Z), (i1 - i0, j1 - j0, k1 - k0)).astype(np.float32)
        blk = D[i0:i1, j0:j1, k0:k1]
        D[i0:i1, j0:j1, k0:k1] = combine(blk, d, p)
    return D


def eval_points(prims, P, detail=False):
    """SDF at points P (N x 3). detail=True also returns per-part distances and the winning layer."""
    N = len(P)
    D = np.full(N, CAP)
    parts = {}
    layers = {}
    lay_d = np.full(N, 1e3)
    lay = np.full(N, -1, np.int32)
    for pi, p in enumerate(prims):
        blo, bhi = p.bounds()
        pad = p.k + 0.012 + p.pad
        m = np.all((P >= blo - pad) & (P <= bhi + pad), axis=1)
        if not m.any():
            continue
        idx = np.nonzero(m)[0]
        d = p.sdf(P[idx, 0], P[idx, 1], P[idx, 2])
        D[idx] = combine(D[idx], d, p)
        if detail and p.op in ("add", "hard"):
            pd = parts.setdefault(p.part, np.full(N, 1e3))
            pd[idx] = np.minimum(pd[idx], d)
            ld = layers.setdefault(p.layer, np.full(N, 1e3))
            ld[idx] = np.minimum(ld[idx], d)
            better = d < lay_d[idx]
            lay_d[idx[better]] = d[better]
            lay[idx[better]] = pi
    if detail:
        return D, parts, lay, layers
    return D


def sdf_grad(prims, P, eps=0.0006):
    g = np.zeros_like(P)
    for a in range(3):
        e = np.zeros(3)
        e[a] = eps
        g[:, a] = (eval_points(prims, P + e) - eval_points(prims, P - e)) / (2 * eps)
    return g


# =============================================================================================
# Surface nets (naive dual contouring): one vertex per sign-changing cell, one quad per crossing edge.
# =============================================================================================

def surface_nets(D, lo, h):
    shape = np.array(D.shape)
    cshape = tuple(shape - 1)
    inside = D < 0
    cells, cpos, edges = [], [], []
    for axis in range(3):
        s0 = [slice(None)] * 3
        s1 = [slice(None)] * 3
        s0[axis] = slice(0, -1)
        s1[axis] = slice(1, None)
        a = inside[tuple(s0)]
        idx = np.nonzero(a != inside[tuple(s1)])
        d0 = D[tuple(s0)][idx].astype(np.float64)
        d1 = D[tuple(s1)][idx].astype(np.float64)
        t = d0 / (d0 - d1)
        pos = np.stack([lo[c] + h * idx[c].astype(np.float64) for c in range(3)], 1)
        pos[:, axis] += h * t
        o1, o2 = [c for c in range(3) if c != axis]
        for a1 in (-1, 0):
            for a2 in (-1, 0):
                ci = [idx[0], idx[1], idx[2]]
                ci = [c.copy() for c in ci]
                ci[o1] += a1
                ci[o2] += a2
                ok = (ci[o1] >= 0) & (ci[o1] < cshape[o1]) & (ci[o2] >= 0) & (ci[o2] < cshape[o2])
                ok &= (ci[axis] < cshape[axis])
                flat = np.ravel_multi_index([c[ok] for c in ci], cshape)
                cells.append(flat)
                cpos.append(pos[ok])
        edges.append((axis, idx, a[idx]))
    cells = np.concatenate(cells)
    cpos = np.concatenate(cpos)
    uniq, inv = np.unique(cells, return_inverse=True)
    cnt = np.bincount(inv)
    verts = np.stack([np.bincount(inv, weights=cpos[:, c]) for c in range(3)], 1) / cnt[:, None]
    quads = []
    for axis, idx, inside_low in edges:
        o1, o2 = [c for c in range(3) if c != axis]
        order = [(-1, -1), (0, -1), (0, 0), (-1, 0)] if axis != 1 else [(-1, -1), (-1, 0), (0, 0), (0, -1)]
        ok = (idx[o1] >= 1) & (idx[o2] >= 1) & (idx[o1] < cshape[o1]) & (idx[o2] < cshape[o2]) & (idx[axis] < cshape[axis])
        vids = []
        for a1, a2 in order:
            ci = [idx[0][ok].copy(), idx[1][ok].copy(), idx[2][ok].copy()]
            ci[o1] += a1
            ci[o2] += a2
            flat = np.ravel_multi_index(ci, cshape)
            vids.append(np.searchsorted(uniq, flat))
        q = np.stack(vids, 1)
        flip = ~inside_low[ok]
        q[flip] = q[flip][:, ::-1]
        quads.append(q)
    return verts, np.concatenate(quads)


# =============================================================================================
# Body measurements
# =============================================================================================

def body_params(kind):
    """Landmarks in metres (Blender axes). Male values are for 1.70 m; female derived."""
    male = kind == "worker_a"
    H = 1.70 if male else 1.60
    s = H / 1.70
    P = {"kind": kind, "H": H, "male": male, "s": s}
    # torso (shirt) loft
    P["torso_z"] = [0.862, 0.915, 0.985, 1.055, 1.125, 1.195, 1.265, 1.325, 1.372, 1.412, 1.452]
    if male:
        P["torso_W"] = [0.166, 0.168, 0.162, 0.153, 0.154, 0.163, 0.172, 0.177, 0.175, 0.152, 0.088]
        P["torso_F"] = [0.094, 0.094, 0.098, 0.101, 0.107, 0.117, 0.125, 0.122, 0.106, 0.080, 0.050]
        P["torso_B"] = [0.115, 0.114, 0.100, 0.093, 0.096, 0.103, 0.109, 0.110, 0.104, 0.089, 0.060]
    else:
        P["torso_W"] = [0.178, 0.182, 0.170, 0.146, 0.142, 0.150, 0.160, 0.164, 0.162, 0.142, 0.082]
        P["torso_F"] = [0.094, 0.094, 0.092, 0.090, 0.092, 0.099, 0.106, 0.104, 0.094, 0.074, 0.047]
        P["torso_B"] = [0.122, 0.124, 0.104, 0.090, 0.090, 0.094, 0.098, 0.100, 0.096, 0.084, 0.057]
    P["torso_C"] = [-0.010, -0.012, -0.010, -0.006, -0.004, -0.004, -0.006, -0.010, -0.014, -0.020, -0.026]
    # trousers pelvis loft (inside the shirt above the hem)
    P["pelvis_z"] = [0.795, 0.845, 0.900, 0.955]
    if male:
        P["pelvis_W"] = [0.148, 0.158, 0.161, 0.150]
        P["pelvis_F"] = [0.082, 0.087, 0.089, 0.089]
        P["pelvis_B"] = [0.096, 0.108, 0.108, 0.094]
    else:
        P["pelvis_W"] = [0.158, 0.170, 0.174, 0.158]
        P["pelvis_F"] = [0.080, 0.086, 0.087, 0.086]
        P["pelvis_B"] = [0.104, 0.118, 0.118, 0.100]
    P["pelvis_C"] = [-0.010, -0.012, -0.012, -0.010]
    # joints (left side, +Y)
    P["G"] = V(-0.012, 0.172 if male else 0.160, 1.362)        # shoulder joint
    P["clav0"] = V(0.020, 0.025, 1.415)                           # sternal end of the clavicle
    P["arm_angle"] = math.radians(35.0)                          # A-pose: arm 35 deg from vertical
    P["Lu"], P["Lf"] = (0.295, 0.245) if male else (0.290, 0.240)
    P["J"] = V(0.000, 0.086 if male else 0.090, 0.878)          # hip joint
    P["K"] = V(0.014, 0.093 if male else 0.094, 0.486)          # knee
    P["A"] = V(-0.004, 0.100, 0.090)                             # ankle
    P["ball"] = V(0.138, 0.103, 0.026)
    P["toe"] = V(0.218, 0.103, 0.026)
    P["neck0"], P["neck1"] = V(-0.028, 0, 1.400), V(-0.008, 0, 1.548)
    P["r_neck"] = (0.060, 0.051) if male else (0.054, 0.046)
    P["head_c"] = V(-0.012, 0, 1.600)
    P["head_r"] = V(0.096, 0.078, 0.100) if male else V(0.094, 0.077, 0.100)
    # limb radii (with clothing allowance)
    P["r_ua"] = (0.056, 0.046) if male else (0.050, 0.042)
    P["r_fa"] = (0.046, 0.037) if male else (0.042, 0.034)
    P["r_cuff"] = 0.0395 if male else 0.036
    P["r_wrist"] = (0.029, 0.028) if male else (0.026, 0.025)
    P["hand_s"] = 1.0 if male else 0.93
    P["r_thigh"] = (0.090, 0.066) if male else (0.094, 0.066)
    P["r_knee"] = 0.059 if male else 0.057
    P["r_calf"] = 0.054 if male else 0.052
    P["boot_top"] = 0.372
    P["r_boot"] = (0.057, 0.074)
    P["deltoid"] = V(0.054, 0.050, 0.080) if male else V(0.048, 0.045, 0.072)
    # colours (sRGB) and material layers
    if male:
        P["col"] = {"skin": "#a06a49", "hair": "#17130f", "shirt": "#5a6f84", "button": "#d8d4c8",
                    "trousers": "#2f343e", "boot": "#1e2023", "sole": "#141414"}
    else:
        P["col"] = {"skin": "#ae7854", "hair": "#120f0d", "shirt": "#7a2632", "button": "#e2d8c8",
                    "trousers": "#2f2b2c", "boot": "#28302a", "sole": "#141414"}
    # scale every length to the height
    if s != 1.0:
        for k, v in list(P.items()):
            if k in ("kind", "H", "male", "s", "arm_angle", "hand_s", "col"):
                continue
            if isinstance(v, np.ndarray):
                P[k] = v * s
            elif isinstance(v, tuple):
                P[k] = tuple(x * s for x in v)
            elif isinstance(v, list):
                P[k] = [x * s for x in v]
            elif isinstance(v, float):
                P[k] = v * s
    return P


def mirror(v, side):
    return V(v[0], v[1] * side, v[2])


def limb_frames(P, side):
    """Arm landmarks for side (+1 left, -1 right)."""
    a = P["arm_angle"]
    d = V(0, math.sin(a) * side, -math.cos(a))
    G = mirror(P["G"], side)
    E = G + P["Lu"] * d
    W = E + P["Lf"] * d
    f = V(1, 0, 0)
    medial = V(0, -side, 0)
    n = nrm(medial - np.dot(medial, d) * d)        # palm normal (faces the thigh)
    return G, E, W, d, f, n


# =============================================================================================
# The body SDF program
# =============================================================================================

def body_prims(P):
    s = P["s"]
    male = P["male"]
    pr = []

    def add(p, op="add", k=0.0, part="torso", layer="skin"):
        pr.append(p.setup(op, k, part, layer))
        return p

    # ---------------------------------------------------------------- legs (trousers + boots)
    for side in (1, -1):
        part = "leg.L" if side > 0 else "leg.R"
        J, K, A = mirror(P["J"], side), mirror(P["K"], side), mirror(P["A"], side)
        dT = nrm(K - J)
        dS = nrm(K - A)                          # ankle -> knee
        add(RoundCone(J + 0.03 * s * dT, K - 0.02 * s * dT, P["r_thigh"][0], P["r_thigh"][1]), "add", 0.02 * s, part, "trousers")
        # quadriceps / hamstring volume
        add(Ellipsoid(J + 0.45 * (K - J) + V(0.016, 0.004 * side, 0) * s, V(0.074, 0.074, 0.17) * s,
                      frame_from(dT)), "add", 0.03 * s, part, "trousers")
        add(Sphere(K + V(0.010, 0, 0) * s, P["r_knee"]), "add", 0.03 * s, part, "trousers")
        add(RoundCone(K, A + 0.06 * s * dS, P["r_knee"] * 0.98, 0.048 * s), "add", 0.02 * s, part, "trousers")
        add(Ellipsoid(V(K[0] - 0.024 * s, (K[1] * 0.7 + A[1] * 0.3), (P["boot_top"] + 0.006 * s)),
                      V(P["r_calf"], P["r_calf"] * 0.98, 0.10 * s), frame_from(dS)), "add", 0.03 * s, part, "trousers")
        # trousers bunched above the boot
        for i, dz in enumerate((0.016, 0.042)):
            c = V(A[0] - 0.008 * s, A[1], P["boot_top"] + dz * s)
            add(Torus(c, dS, (0.060 - 0.003 * i) * s, 0.0075 * s), "add", 0.012 * s, part, "trousers")
        # boot shaft, clipped flat at the top, rolled rim
        top_c = V(A[0] - 0.006 * s, A[1], P["boot_top"])
        shaft = RoundCone(A + V(0.004, 0, -0.012) * s, top_c + V(0, 0, 0.02) * s, P["r_boot"][0], P["r_boot"][1])
        add(clip_plane(shaft, top_c, dS), "hard", 0, part, "boot")
        add(Torus(top_c - 0.004 * s * dS, dS, P["r_boot"][1] - 0.003 * s, 0.0065 * s), "hard", 0, part, "boot")
        # boot foot: heel + instep + toe box, smooth-joined, cut above the sole
        foot = []
        foot.append(Ellipsoid(V(A[0] - 0.030 * s, A[1], 0.062 * s), V(0.058, 0.048, 0.058) * s))
        foot.append(RoundCone(V(A[0], A[1], 0.108 * s), V(A[0] + 0.115 * s, A[1] + 0.002 * side * s, 0.058 * s), 0.050 * s, 0.036 * s))
        foot.append(Ellipsoid(V(A[0] + 0.130 * s, A[1] + 0.004 * side * s, 0.044 * s), V(0.092, 0.051, 0.041) * s))
        foot.append(RoundCone(A + V(0.004, 0, -0.012) * s, A + V(0.0, 0, 0.05) * s, P["r_boot"][0], P["r_boot"][0]))

        def foot_sdf(x, y, z, foot=foot):
            d = foot[0].sdf(x, y, z)
            for f in foot[1:]:
                d = smin(d, f.sdf(x, y, z), 0.025 * s)
            return d
        flo = np.min([f.bounds()[0] for f in foot], 0)
        fhi = np.max([f.bounds()[1] for f in foot], 0)
        z_sole = 0.022 * s

        def upper(x, y, z, foot_sdf=foot_sdf):
            return np.maximum(foot_sdf(x, y, z), (z_sole - 0.002 * s) - z)
        add(Fn(upper, flo, fhi), "hard", 0, part, "boot")

        def sole(x, y, z, foot_sdf=foot_sdf):
            d2 = foot_sdf(x, y, np.full_like(x + y + z, 0.045 * s)) - 0.004 * s
            dz = np.abs(z - z_sole / 2) - z_sole / 2
            r = 0.003 * s
            qa, qb = d2 + r, dz + r
            return np.sqrt(np.maximum(qa, 0) ** 2 + np.maximum(qb, 0) ** 2) + np.minimum(np.maximum(qa, qb), 0) - r
        add(Fn(sole, V(flo[0] - 0.01, flo[1] - 0.01, -0.001), V(fhi[0] + 0.01, fhi[1] + 0.01, z_sole + 0.001)), "hard", 0, part, "sole")

    # ---------------------------------------------------------------- pelvis (trousers) + torso (shirt)
    pel = Loft(P["pelvis_z"], P["pelvis_W"], P["pelvis_F"], P["pelvis_B"], P["pelvis_C"], rb=0.05 * s, rt=0.02 * s)
    add(pel, "add", 0.035 * s, "torso", "trousers")
    torso = Loft(P["torso_z"], P["torso_W"], P["torso_F"], P["torso_B"], P["torso_C"], rb=0.004 * s, rt=0.03 * s)
    add(torso, "hard", 0, "torso", "shirt")
    if not male:  # bust under the shirt
        for side in (1, -1):
            add(Ellipsoid(V(0.050, 0.056 * side, 1.215) * s, V(0.062, 0.066, 0.064) * s), "add", 0.035 * s, "torso", "shirt")
    # trapezius slope neck -> shoulder
    for side in (1, -1):
        add(RoundCone(V(-0.040, 0.050 * side, 1.458) * s, V(-0.022, 0.150 * side, 1.408) * s, 0.038 * s, 0.040 * s),
            "add", 0.035 * s, "torso", "shirt")
    # neck
    add(RoundCone(P["neck0"], P["neck1"], P["r_neck"][0], P["r_neck"][1]), "add", 0.03 * s, "torso", "skin")

    # ---------------------------------------------------------------- arms
    for side in (1, -1):
        part = "arm.L" if side > 0 else "arm.R"
        G, E, W, d, f, n = limb_frames(P, side)
        Rarm = np.stack([f, n, d], 1)        # columns: front, palm normal, along the arm
        Rarm[:, 1] = np.cross(d, f)
        dl = P["deltoid"]
        add(Ellipsoid(G + 0.035 * s * d + V(-0.004, 0.012 * side, 0.004) * s, V(dl[0], dl[1], dl[2]), Rarm),
            "add", 0.03 * s, part, "shirt")
        add(RoundCone(G + 0.02 * s * d, E, P["r_ua"][0], P["r_ua"][1]), "add", 0.03 * s, part, "shirt")
        add(Ellipsoid(G + 0.55 * P["Lu"] * d + V(0.012, 0, 0) * s, V(0.050, 0.046, 0.09) * s * (1 if male else 0.9), Rarm),
            "add", 0.02 * s, part, "shirt")
        add(Sphere(E + V(-0.006, 0, 0) * s, P["r_ua"][1] * 0.98), "add", 0.02 * s, part, "shirt")
        cuff_end = W - 0.012 * s * d
        add(clip_plane(RoundCone(E, W - 0.04 * s * d, P["r_fa"][0], P["r_fa"][1]), cuff_end, d), "add", 0.02 * s, part, "shirt")
        add(Ellipsoid(E + 0.06 * s * d + V(0.005, 0, 0) * s, V(0.046, 0.047, 0.075) * s * (1 if male else 0.9), Rarm),
            "add", 0.02 * s, part, "shirt")
        add(clip_plane(RoundCone(W - 0.075 * s * d, W, P["r_cuff"], P["r_cuff"] * 0.98), cuff_end, d), "hard", 0, part, "shirt")
        # wrist + hand (skin)
        hs = s * P["hand_s"]
        add(EllipticCone(W - 0.055 * s * d, W + 0.014 * hs * d, P["r_wrist"][0], P["r_wrist"][1], n, 0.70),
            "add", 0.008 * s, part, "skin")
        Rh = np.stack([f, n, d], 1)
        add(RoundBox(W + 0.048 * hs * d + 0.002 * hs * n, V(0.040, 0.0130, 0.042) * hs, Rh, 0.011 * hs), "add", 0.012 * hs, part, "skin")
        add(RoundBox(W + 0.105 * hs * d + 0.004 * hs * n - 0.003 * hs * f, V(0.036, 0.0105, 0.024) * hs, Rh, 0.0098 * hs),
            "add", 0.014 * hs, part, "skin")
        cu = math.radians(32)
        u2 = math.cos(cu) * d + math.sin(cu) * n
        n2 = math.cos(cu) * n - math.sin(cu) * d
        Rh2 = np.stack([f, n2, u2], 1)
        add(RoundBox(W + 0.126 * hs * d + 0.004 * hs * n + 0.021 * hs * u2 - 0.004 * hs * f, V(0.034, 0.0095, 0.023) * hs, Rh2, 0.009 * hs),
            "add", 0.007 * hs, part, "skin")
        # knuckle ridge (back of the hand)
        add(RoundCone(W + 0.094 * hs * d - 0.006 * hs * n - 0.033 * hs * f, W + 0.094 * hs * d - 0.006 * hs * n + 0.030 * hs * f,
                      0.010 * hs, 0.010 * hs), "add", 0.008 * hs, part, "skin")
        # thumb (two segments, in front)
        t0 = W + 0.022 * hs * d + 0.030 * hs * f + 0.006 * hs * n
        t1 = W + 0.066 * hs * d + 0.052 * hs * f + 0.016 * hs * n
        t2 = W + 0.093 * hs * d + 0.054 * hs * f + 0.028 * hs * n
        add(RoundCone(t0, t1, 0.0145 * hs, 0.0115 * hs), "add", 0.010 * hs, part, "skin")
        add(RoundCone(t1, t2, 0.0115 * hs, 0.0092 * hs), "add", 0.006 * hs, part, "skin")

    # ---------------------------------------------------------------- shirt details
    # open collar: carve the throat, then a skin chest below it
    add(Ellipsoid(V(0.074, 0, 1.414) * s, V(0.026, 0.021, 0.034) * s), "sub", 0.005 * s, "torso", "shirt")
    add(Ellipsoid(V(0.022, 0, 1.405) * s, V(0.042, 0.046, 0.050) * s), "add", 0.0, "torso", "skin")
    # stand collar band around the neck base, open at the front, higher at the back
    nc = P["neck0"]
    tilt = math.radians(18)
    cax = nrm(V(math.sin(tilt), 0, math.cos(tilt)))   # leans forward: front lower than back

    def collar(x, y, z):
        dx, dy, dz = x - nc[0], y - nc[1], z - (1.442 * s)
        hgt = dx * cax[0] + dz * cax[2]
        rx, ry, rz = dx - hgt * cax[0], dy, dz - hgt * cax[2]
        rho = np.sqrt(rx * rx + ry * ry + rz * rz)
        # band >= 2 voxels thick: a thinner shell broke up into a ragged "bow tie" at the back
        d = np.maximum(np.abs(rho - (P["r_neck"][0] + 0.010 * s)) - 0.0062 * s, np.abs(hgt) - 0.016 * s)
        return np.maximum(d, dx - 0.042 * s)
    add(Fn(collar, nc + V(-0.09, -0.09, 0.0) * s, nc + V(0.08, 0.09, 0.09) * s), "hard", 0, "torso", "shirt")

    # placket + buttons + breast pocket (left chest)
    def placket(x, y, z):
        return vmax([torso.sdf(x, y, z) - 0.0025 * s, np.abs(y) - 0.016 * s, z - 1.372 * s,
                                  0.868 * s - z, -x])
    add(Fn(placket, V(0.0, -0.02, 0.86) * s, V(0.15, 0.02, 1.40) * s), "hard", 0, "torso", "shirt")
    P["_torso"] = torso
    pk_y = 0.082 * s

    def pocket(x, y, z):
        return vmax([torso.sdf(x, y, z) - 0.0028 * s, np.abs(y - pk_y) - 0.047 * s,
                                  np.abs(z - 1.262 * s) - 0.056 * s, -x])
    add(Fn(pocket, V(0.0, pk_y - 0.05 * s, 1.20 * s), V(0.15, pk_y + 0.05 * s, 1.33 * s)), "hard", 0, "torso", "shirt")

    def flap(x, y, z):
        return vmax([torso.sdf(x, y, z) - 0.0046 * s, np.abs(y - pk_y) - 0.049 * s,
                                  np.abs(z - 1.309 * s) - 0.012 * s, -x])
    add(Fn(flap, V(0.0, pk_y - 0.06 * s, 1.29 * s), V(0.16, pk_y + 0.06 * s, 1.33 * s)), "hard", 0, "torso", "shirt")

    # ---------------------------------------------------------------- head
    C, R = P["head_c"], P["head_r"]
    cran = Ellipsoid(C, R)
    add(cran, "add", 0.03 * s, "torso", "skin")
    hs = s * (1.0 if male else 0.97)
    # mid-face / maxilla + cheekbones
    add(Ellipsoid(C + V(0.056, 0, -0.050) * hs, V(0.050, 0.052, 0.062) * hs), "add", 0.034 * s, "torso", "skin")
    for side in (1, -1):
        add(Ellipsoid(C + V(0.070, 0.046 * side, -0.030) * hs, V(0.026, 0.020, 0.016) * hs), "add", 0.026 * s, "torso", "skin")
        # jaw
        add(RoundCone(C + V(-0.006, 0.040 * side, -0.058) * hs, C + V(0.068, 0.017 * side, -0.106) * hs,
                      (0.021 if male else 0.019) * hs, (0.017 if male else 0.015) * hs), "add", 0.03 * s, "torso", "skin")
    add(Ellipsoid(C + V(0.084, 0, -0.112) * hs, V(0.021, 0.026 if male else 0.022, 0.020) * hs), "add", 0.015 * s, "torso", "skin")
    # brow ridge
    add(RoundCone(C + V(0.090, -0.044, 0.003) * hs, C + V(0.090, 0.044, 0.003) * hs, (0.012 if male else 0.009) * hs,
                  (0.012 if male else 0.009) * hs), "add", 0.016 * s, "torso", "skin")
    # eye sockets
    for side in (1, -1):
        add(Sphere(C + V(0.100, 0.031 * side, -0.013) * hs, 0.0165 * hs), "sub", 0.008 * s, "torso", "skin")
    # eyelids: a skin shell over each eyeball, open in an almond-shaped slit
    for side in (1, -1):
        ec = C + V(0.088, 0.031 * side, -0.013) * hs

        def lids(x, y, z, ec=ec):
            dx, dy, dz = x - ec[0], y - ec[1], z - ec[2]
            shell = np.sqrt(dx * dx + dy * dy + dz * dz) - 0.0136 * hs
            slit = 0.0031 * hs * np.clip(1.0 - (dy / (0.0135 * hs)) ** 2, 0.0, 1.0) - np.abs(dz - 0.0006 * hs)
            return vmax([shell, slit, -dx - 0.002 * hs])
        add(Fn(lids, ec - 0.016 * hs, ec + 0.016 * hs), "add", 0.003 * s, "torso", "skin")
    # nose (bridge -> tip) + alae
    add(RoundCone(C + V(0.098, 0, -0.010) * hs, C + V(0.121, 0, -0.050) * hs, 0.0085 * hs, 0.0125 * hs), "add", 0.008 * s, "torso", "skin")
    for side in (1, -1):
        add(Sphere(C + V(0.107, 0.0158 * side, -0.054) * hs, 0.0098 * hs), "add", 0.007 * s, "torso", "skin")
    # lips
    add(Ellipsoid(C + V(0.097, 0, -0.078) * hs, V(0.009, 0.021, 0.0062) * hs), "add", 0.006 * s, "torso", "skin")
    add(Ellipsoid(C + V(0.094, 0, -0.090) * hs, V(0.0085, 0.018, 0.0058) * hs), "add", 0.006 * s, "torso", "skin")
    # ears
    for side in (1, -1):
        Re = frame_from(V(-math.sin(math.radians(15)), 0, math.cos(math.radians(15))))
        add(Ellipsoid(C + V(0.004, 0.076 * side, -0.022) * hs, V(0.017, 0.0095, 0.031) * hs, Re), "add", 0.006 * s, "torso", "skin")
        add(Ellipsoid(C + V(0.006, 0.0855 * side, -0.020) * hs, V(0.010, 0.006, 0.019) * hs, Re), "sub", 0.004 * s, "torso", "skin")
    # hair: the cranium inflated, above a hairline that runs forehead -> temples -> nape
    infl = 0.008 * s

    def hair(x, y, z):
        qx, qz = x - C[0], z - C[2]
        line = (-0.075 + 0.118 * smoothstep(-0.10 * s, 0.075 * s, qx)) * s
        # sideburns: hair comes lower just in front of the ears
        side_drop = 0.030 * s * smoothstep(0.060 * s, 0.075 * s, np.abs(y - C[1])) * smoothstep(0.04 * s, 0.0, np.abs(qx - 0.03 * s))
        hl = line - side_drop
        thick = infl * smoothstep(hl - 0.004 * s, hl + 0.012 * s, qz)
        return cran.sdf(x, y, z) - thick + 0.0006 * s
    lo, hi = cran.bounds()
    add(Fn(hair, lo - infl, hi + infl), "add", 0.002 * s, "torso", "hair")
    if not male:  # bun at the back, low
        add(Ellipsoid(C + V(-0.098, 0, -0.052) * s, V(0.040, 0.046, 0.036) * s), "add", 0.02 * s, "torso", "hair")
    return pr


# =============================================================================================
# Mesh build
# =============================================================================================

def build_body_mesh(P, prims, voxel, tri_target, coll):
    H = P["H"]
    lo = V(-0.21, -0.66, -0.012) * P["s"]
    hi = V(0.30, 0.66, H + 0.02)
    shape = tuple(int(math.ceil((hi[i] - lo[i]) / voxel)) + 1 for i in range(3))
    log("grid", shape, "= %.1f M voxels" % (np.prod(shape) / 1e6))
    D = eval_grid(prims, lo, voxel, shape)
    log("sdf grid done")
    verts, quads = surface_nets(D, lo, voxel)
    del D
    log("surface nets: %d verts, %d quads" % (len(verts), len(quads)))
    # project onto the exact surface
    for it in range(3):
        d = eval_points(prims, verts)
        g = sdf_grad(prims, verts)
        step = d / np.maximum((g * g).sum(1), 1e-6)
        step = np.clip(step, -0.6 * voxel, 0.6 * voxel)
        verts = verts - g * step[:, None]
    log("projected (max |d| %.5f)" % float(np.abs(eval_points(prims, verts)).max()))

    me = bpy.data.meshes.new(P["kind"] + "_body_dense")
    me.from_pydata(verts.tolist(), [], quads.tolist())
    me.validate(clean_customdata=False)
    me.update()
    obj = bpy.data.objects.new("body", me)
    coll.objects.link(obj)
    # decimation density: face, hands, ears, joints keep more triangles
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3)
    dens = density_weights(P, co)
    # keep material boundaries (hem, cuffs, collar, boot rim, sole, hairline) crisp through decimation
    _, _, lay, _ = eval_points(prims, co, detail=True)
    lname = np.array([LAYER_MAT[prims[i].layer] if i >= 0 else "shirt" for i in lay])
    qe = np.concatenate([quads[:, [0, 1]], quads[:, [1, 2]], quads[:, [2, 3]], quads[:, [3, 0]]])
    diff = lname[qe[:, 0]] != lname[qe[:, 1]]
    edge_v = np.unique(qe[diff].ravel())
    dens[edge_v] = np.maximum(dens[edge_v], 0.6)
    vg = obj.vertex_groups.new(name="dens")
    for w in np.unique(np.round(dens, 2)):
        ids = np.nonzero(np.abs(np.round(dens, 2) - w) < 1e-6)[0].tolist()
        if w > 0 and ids:
            vg.add(ids, float(w), "REPLACE")
    ntri = len(quads) * 2
    mod = obj.modifiers.new("dec", "DECIMATE")
    mod.decimate_type = "COLLAPSE"
    mod.ratio = min(1.0, tri_target / ntri)
    mod.use_collapse_triangulate = True
    mod.vertex_group = "dens"
    mod.invert_vertex_group = True        # Blender: weight 1 = decimate freely; we store "keep" weights
    mod.vertex_group_factor = DEC_FACTOR
    dg = bpy.context.evaluated_depsgraph_get()
    me2 = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
    obj.modifiers.remove(mod)
    old = obj.data
    obj.data = me2
    bpy.data.meshes.remove(old)
    obj.vertex_groups.clear()
    me2.name = P["kind"] + "_body"
    log("decimated: %d tris, %d verts" % (sum(len(p.vertices) - 2 for p in me2.polygons), len(me2.vertices)))
    return obj


def cut_boundaries(prims, obj):
    """Split the decimated mesh exactly along the material boundaries: every edge whose ends are
    won by different layers is split where the two layer distances are equal, then the faces are
    split between the new vertices. Gives clean hem / cuff / collar / boot / hair lines."""
    import bmesh
    me = obj.data
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.verts.ensure_lookup_table()
    bm.verts.index_update()
    co = np.array([v.co[:] for v in bm.verts])
    _, _, lay, layd = eval_points(prims, co, detail=True)
    raw = [prims[i].layer if i >= 0 else "shirt" for i in lay]
    names = np.array([LAYER_MAT[l] for l in raw])
    # distances per material layer (button -> shirt)
    md = {}
    for l, d in layd.items():
        m = LAYER_MAT[l]
        md[m] = np.minimum(md[m], d) if m in md else d
    todo = [e for e in bm.edges if names[e.verts[0].index] != names[e.verts[1].index]]
    newv = set()
    for e in todo:
        v1, v2 = e.verts
        a, b = names[v1.index], names[v2.index]
        p1 = md[a][v1.index] - md[b][v1.index]
        p2 = md[a][v2.index] - md[b][v2.index]
        t = p1 / (p1 - p2) if (p1 < 0 < p2) else 0.5
        t = float(np.clip(t, 0.12, 0.88))
        ne, nv = bmesh.utils.edge_split(e, v1, t)
        newv.add(nv)
    nsplit = 0
    for f in list(bm.faces):
        vs = [v for v in f.verts if v in newv]
        if len(vs) == 2:
            try:
                bmesh.utils.face_split(f, vs[0], vs[1])
                nsplit += 1
            except ValueError:
                pass
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    nvo = len(names)
    bm.to_mesh(me)
    bm.free()
    me.update()
    log("boundary cut: %d edges split, %d faces split" % (len(todo), nsplit))
    return names, nvo


def density_weights(P, co):
    """"Keep" weights for the decimator (inverted vertex group): 1 = densest (face), ~0.35 body,
    0.15 back of the head (under the hat). The decimation cost becomes ~ length x weight, so the
    final edge length scales ~ 1 / weight; the quadric error still keeps creases (cuffs, rims)."""
    s = P["s"]
    w = np.full(len(co), 0.35)
    C = P["head_c"]
    q = co - C
    head = (co[:, 2] > C[2] - 0.135 * s)
    w[head] = 0.18
    face = head & (q[:, 0] > 0.035 * s) & (q[:, 2] < 0.035 * s)
    w[face] = 1.0
    ears = head & (q[:, 2] > -0.07 * s) & (q[:, 2] < 0.02 * s) & (np.abs(q[:, 1]) > 0.066 * s) & (np.abs(q[:, 0]) < 0.035 * s)
    w[ears] = 0.8
    for side in (1, -1):
        G, E, W, d, f, n = limb_frames(P, side)
        dh = np.linalg.norm(co - (W + 0.07 * s * d), axis=1)
        w = np.maximum(w, 0.8 * smoothstep(0.10 * s, 0.075 * s, dh))
        for c, r, ww in ((E, 0.07 * s, 0.5), (G, 0.10 * s, 0.45), (mirror(P["K"], side), 0.09 * s, 0.5),
                         (mirror(P["A"], side) + V(0.05, 0, -0.03) * s, 0.12 * s, 0.3)):
            dd = np.linalg.norm(co - c, axis=1)
            w = np.maximum(w, ww * smoothstep(r, r * 0.5, dd))
    return np.clip(w, 0, 1)


# =============================================================================================
# Materials, colours, weights
# =============================================================================================

LAYER_MAT = {"skin": "skin", "hair": "hair", "shirt": "shirt", "button": "shirt", "trousers": "trousers",
             "boot": "boot", "sole": "sole"}
MAT_PROPS = {"skin": dict(roughness=0.52), "hair": dict(roughness=0.62), "shirt": dict(roughness=0.86),
             "trousers": dict(roughness=0.9), "boot": dict(roughness=0.38), "sole": dict(roughness=0.85)}


def vc_material(name, roughness=0.6, metallic=0.0):
    """Principled material whose Base Color reads the colour attribute 'Col' (exported as vertexColors)."""
    m = bpy.data.materials.new(name)
    if m.node_tree is None:
        m.use_nodes = True
    nt = m.node_tree
    b = next(n for n in nt.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
    b.inputs["Roughness"].default_value = roughness
    b.inputs["Metallic"].default_value = metallic
    vc = nt.nodes.new("ShaderNodeVertexColor")
    vc.layer_name = "Col"
    nt.links.new(vc.outputs["Color"], b.inputs["Base Color"])
    return m


def plain_material(name, color, roughness=0.5, metallic=0.0, emission=None, strength=0.0, **px):
    m = bpy.data.materials.new(name)
    if m.node_tree is None:
        m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
    b.inputs["Base Color"].default_value = (*srgb_to_linear(color), 1.0)
    b.inputs["Roughness"].default_value = roughness
    b.inputs["Metallic"].default_value = metallic
    if emission is not None:
        b.inputs["Emission Color"].default_value = (*srgb_to_linear(emission), 1.0)
        b.inputs["Emission Strength"].default_value = strength
    for k, v in px.items():
        m["px_" + k] = v
    return m


def lin(hexcol):
    return np.array(srgb_to_linear(hexcol))


def paint_body(P, prims, obj, vlay=None):
    """Face materials from the surface-forming primitive, corner colours (base x AO x details)."""
    s = P["s"]
    me = obj.data
    nv = len(me.vertices)
    co = np.empty(nv * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3)
    nf = len(me.polygons)
    # face centroids -> winning layer
    fc = np.empty(nf * 3)
    me.polygons.foreach_get("center", fc)
    fc = fc.reshape(-1, 3)
    _, _, lay, _ = eval_points(prims, fc, detail=True)
    layers = np.array([LAYER_MAT[prims[i].layer] if i >= 0 else "shirt" for i in lay])
    if vlay is not None:
        # a face takes the layer of its original (not boundary-cut) vertices -> follows the cut lines
        names, nvo = vlay
        pv = np.empty(len(me.loops), np.int64)
        me.loops.foreach_get("vertex_index", pv)
        ps = np.empty(nf, np.int64)
        me.polygons.foreach_get("loop_start", ps)
        pt = np.empty(nf, np.int64)
        me.polygons.foreach_get("loop_total", pt)
        for fi in range(nf):
            vs = [v for v in pv[ps[fi]:ps[fi] + pt[fi]] if v < nvo]
            if vs:
                ls = [names[v] for v in vs]
                layers[fi] = max(set(ls), key=ls.count)
    mats = {}
    for mname in ("skin", "hair", "shirt", "trousers", "boot", "sole"):
        mats[mname] = vc_material(mname, **MAT_PROPS[mname])
        me.materials.append(mats[mname])
    order = ["skin", "hair", "shirt", "trousers", "boot", "sole"]
    mi = np.array([order.index(LAYER_MAT[l]) for l in layers], np.int32)
    me.polygons.foreach_set("material_index", mi)

    # vertex normals from the SDF gradient + ambient occlusion
    g = sdf_grad(prims, co, 0.001)
    nrmv = g / np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-9)
    occ = np.zeros(nv)
    for i, (hd, wt) in enumerate(((0.008, 1.0), (0.016, 0.7), (0.032, 0.45), (0.06, 0.25), (0.10, 0.12))):
        dd = eval_points(prims, co + nrmv * hd * s)
        occ += wt * np.maximum(hd * s - dd, 0) / (hd * s)
    ao = np.clip(1.0 - 0.33 * occ, 0.45, 1.0)

    # per-vertex detail multipliers (linear RGB)
    mul = np.ones((nv, 3))
    C = P["head_c"]
    q = co - C
    hs = s * (1.0 if P["male"] else 0.97)
    # eyebrows (darker band above the eye sockets)
    for side in (1, -1):
        e = np.exp(-(((q[:, 1] - 0.032 * side * hs) / (0.017 * hs)) ** 2) - (((q[:, 2] - 0.0045 * hs) / (0.0045 * hs)) ** 2))
        e *= (q[:, 0] > 0.07 * hs)
        mul *= (1.0 - 0.72 * e)[:, None]
    # fake finger separation: three thin dark lines along the finger block
    for side in (1, -1):
        G, E, Wr, d, f, n = limb_frames(P, side)
        hsz = s * P["hand_s"]
        rel = co - Wr
        u = rel @ d
        v = rel @ f + 0.003 * hsz
        near = np.linalg.norm(rel, axis=1) < 0.2 * s
        for vk in (-0.0185, 0.0, 0.0185):
            g = np.exp(-((v - vk * hsz) / (0.0028 * hsz)) ** 2) * smoothstep(0.088 * hsz, 0.102 * hsz, u) * near
            mul *= (1.0 - 0.32 * g)[:, None]
    # lips: a little darker and redder
    lip = np.exp(-((q[:, 1] / (0.022 * hs)) ** 2) - (((q[:, 2] + 0.084 * hs) / (0.010 * hs)) ** 2)) * (q[:, 0] > 0.085 * hs)
    mul *= (1.0 - lip[:, None] * np.array([0.18, 0.38, 0.36]))
    # eye socket shadow
    for side in (1, -1):
        e = np.exp(-(((q[:, 1] - 0.031 * side * hs) / (0.016 * hs)) ** 2) - (((q[:, 2] + 0.013 * hs) / (0.010 * hs)) ** 2))
        e *= (q[:, 0] > 0.075 * hs)
        mul *= (1.0 - 0.14 * e)[:, None]
    # field dirt: dusty boots and trouser hems, dusty knees
    z = co[:, 2]
    dust = lin("#8a6f52")
    boot_dirt = smoothstep(0.16 * s, 0.02 * s, z)
    knee_dirt = np.zeros(nv)
    for side in (1, -1):
        Kp = mirror(P["K"], side)
        dk = np.linalg.norm(co - (Kp + V(0.05, 0, 0) * s), axis=1)
        knee_dirt = np.maximum(knee_dirt, smoothstep(0.08 * s, 0.0, dk) * 0.35)
    trouser_hem = smoothstep(0.55 * s, P["boot_top"], z) * 0.25
    # low-frequency fabric variation (deterministic)
    var = 1.0 + 0.04 * np.sin(co[:, 0] * 41.0 + co[:, 2] * 23.0) * np.sin(co[:, 1] * 37.0 - co[:, 2] * 17.0)

    # corner colours
    nl = len(me.loops)
    lv = np.empty(nl, np.int64)
    me.loops.foreach_get("vertex_index", lv)
    pstart = np.empty(nf, np.int64)
    me.polygons.foreach_get("loop_start", pstart)
    ptot = np.empty(nf, np.int64)
    me.polygons.foreach_get("loop_total", ptot)
    loop_face = np.repeat(np.arange(nf), ptot)
    base = {l: lin(P["col"][l]) for l in P["col"]}
    loop_layer = layers[loop_face]
    cols = np.zeros((nl, 4))
    cols[:, 3] = 1.0
    for l in np.unique(loop_layer):
        m = loop_layer == l
        v = lv[m]
        c = np.tile(base[l], (m.sum(), 1))
        if l in ("skin",):
            c = c * mul[v]
        if l in ("boot", "sole"):
            t = boot_dirt[v][:, None] * (0.55 if l == "boot" else 0.3)
            c = c * (1 - t) + dust * 0.45 * t
        if l == "trousers":
            t = np.maximum(knee_dirt[v], trouser_hem[v])[:, None]
            c = c * (1 - t) + dust * 0.35 * t
        if l in ("shirt", "trousers"):
            c = c * var[v][:, None]
        c = c * ao[v][:, None]
        cols[m, :3] = c
    attr = me.color_attributes.new(name="Col", type="FLOAT_COLOR", domain="CORNER")
    attr.data.foreach_set("color", cols.ravel().astype(np.float32))
    me.color_attributes.active_color = attr
    log("painted: layers", {l: int((layers == l).sum()) for l in np.unique(layers)})
    return layers


def chain_blend(co, joints):
    """Weights along a chain of k+1 segments split by k joint planes [(point, normal, radius)]."""
    n = len(co)
    w = []
    prev = np.ones(n)
    for j in joints:
        if callable(j[0]):
            dd, r = j[0](co), j[1]
        else:
            p, nn, r = j
            dd = (co - p) @ nn
        t = smoothstep(-r, r, dd)
        w.append(prev * (1 - t))
        prev = prev * t
    w.append(prev)
    return w


def skin_weights(P, prims, obj, bones):
    """Vertex groups for the deform bones: part membership x joint-plane chain blends, smoothed."""
    s = P["s"]
    me = obj.data
    nv = len(me.vertices)
    co = np.empty(nv * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3)
    _, parts, _, _ = eval_points(prims, co, detail=True)
    names = ["torso", "arm.L", "arm.R", "leg.L", "leg.R"]
    dist = np.stack([parts.get(k, np.full(nv, 1e3)) for k in names], 1)
    # temperatures: wider for the hip / groin than for the armpit
    tau = np.array([0.012, 0.012, 0.012, 0.022, 0.022]) * s
    dmin = dist.min(1, keepdims=True)
    mem = np.exp(-(dist - dmin) / tau[None, :])
    mem /= mem.sum(1, keepdims=True)
    W = {b: np.zeros(nv) for b in bones}

    def B(name):
        return bones[name]

    # torso chain: hips | spine | chest | neck | head (horizontal planes, the neck/head planes tilted)
    up = V(0, 0, 1)
    nb = B("neck")["head"]
    hb = B("head")["head"]
    nfront = nrm(V(0.7, 0, 0.71))

    def neck_cut(c):
        # neck above the plane, but only near the neck axis: the shoulders / trapezius stay on the chest
        rho = np.sqrt((c[:, 0] - nb[0]) ** 2 + c[:, 1] ** 2)
        return np.minimum((c - nb) @ nrm(V(0.25, 0, 1)), (0.085 * s - rho) * 0.8)

    def head_cut(c):
        # jaw line (tilted plane) in front, nearly horizontal at the back of the skull
        return np.maximum((c - (hb + V(0.0, 0, -0.012) * s)) @ nfront, c[:, 2] - 1.522 * s)
    tj = [(B("spine")["head"], up, 0.06 * s), (B("chest")["head"], up, 0.07 * s),
          (neck_cut, 0.03 * s), (head_cut, 0.025 * s)]
    tw = chain_blend(co, tj)
    for b, ww in zip(["hips", "spine", "chest", "neck", "head"], tw):
        W[b] += mem[:, 0] * ww
    for side, sl in ((1, "L"), (-1, "R")):
        # arm chain: chest | shoulder | upperarm | forearm | hand
        G, E, Wr, d, f, n = limb_frames(P, side)
        clav = nrm(G - mirror(P["clav0"], side))
        aj = [(mirror(P["clav0"], side) + 0.05 * s * clav, clav, 0.05 * s),
              (G, nrm(clav + d), 0.065 * s), (E, d, 0.045 * s), (Wr + 0.005 * s * d, d, 0.028 * s)]
        aw = chain_blend(co, aj)
        k = 1 if side > 0 else 2
        for b, ww in zip(["chest", "shoulder." + sl, "upperarm." + sl, "forearm." + sl, "hand." + sl], aw):
            W[b] += mem[:, k] * ww
        # leg chain: hips | thigh | shin | foot | toe
        J, K, A = mirror(P["J"], side), mirror(P["K"], side), mirror(P["A"], side)
        dT, dS = nrm(K - J), nrm(A - K)
        ball = mirror(P["ball"], side)
        lj = [(J - 0.005 * s * dT, dT, 0.06 * s), (K, nrm(dT + dS), 0.05 * s),
              (A + V(0, 0, 0.012) * s, nrm(V(0.35, 0, -1)), 0.035 * s), (ball, V(1, 0, 0), 0.022 * s)]
        lw = chain_blend(co, lj)
        k = 3 if side > 0 else 4
        for b, ww in zip(["hips", "thigh." + sl, "shin." + sl, "foot." + sl, "toe." + sl], lw):
            W[b] += mem[:, k] * ww
    names_b = list(bones)
    M = np.stack([W[b] for b in names_b], 1)
    # Laplacian smoothing over the mesh edges (keeps topology: no bleeding across gaps)
    ne = len(me.edges)
    ev = np.empty(ne * 2, np.int64)
    me.edges.foreach_get("vertices", ev)
    ev = ev.reshape(-1, 2)
    deg = np.bincount(ev.ravel(), minlength=nv).astype(np.float64)
    for it in range(4):
        acc = np.zeros_like(M)
        np.add.at(acc, ev[:, 0], M[ev[:, 1]])
        np.add.at(acc, ev[:, 1], M[ev[:, 0]])
        M = 0.5 * M + 0.5 * acc / np.maximum(deg, 1)[:, None]
    # top 4, normalised
    order = np.argsort(-M, axis=1)
    keep = np.zeros_like(M, dtype=bool)
    np.put_along_axis(keep, order[:, :4], True, axis=1)
    M = np.where(keep & (M > 0.003), M, 0.0)
    M /= np.maximum(M.sum(1, keepdims=True), 1e-9)
    for bi, b in enumerate(names_b):
        vg = obj.vertex_groups.new(name=b)
        ids = np.nonzero(M[:, bi] > 0)[0]
        ws = M[ids, bi]
        # group by rounded weight -> far fewer API calls
        q = np.round(ws, 3)
        for wv in np.unique(q):
            sel = ids[q == wv].tolist()
            vg.add(sel, float(wv), "REPLACE")
    log("weights done")


# =============================================================================================
# Skeleton
# =============================================================================================

def bone_layout(P):
    s = P["s"]
    L = {}
    L["hips"] = (V(-0.010, 0, 0.950) * s, V(-0.015, 0, 1.050) * s, None)
    L["spine"] = (V(-0.015, 0, 1.050) * s, V(-0.025, 0, 1.210) * s, "hips")
    L["chest"] = (V(-0.025, 0, 1.210) * s, V(-0.030, 0, 1.430) * s, "spine")
    L["neck"] = (V(-0.030, 0, 1.430) * s, V(-0.010, 0, 1.545) * s, "chest")
    L["head"] = (V(-0.010, 0, 1.545) * s, V(-0.010, 0, P["H"]), "neck")
    for side, sl in ((1, "L"), (-1, "R")):
        G, E, W, d, f, n = limb_frames(P, side)
        L["shoulder." + sl] = (mirror(P["clav0"], side), G, "chest")
        L["upperarm." + sl] = (G, E, "shoulder." + sl)
        L["forearm." + sl] = (E, W, "upperarm." + sl)
        L["hand." + sl] = (W, W + 0.10 * s * P["hand_s"] * d, "forearm." + sl)
        L["thigh." + sl] = (mirror(P["J"], side), mirror(P["K"], side), "hips")
        L["shin." + sl] = (mirror(P["K"], side), mirror(P["A"], side), "thigh." + sl)
        L["foot." + sl] = (mirror(P["A"], side), mirror(P["ball"], side), "shin." + sl)
        L["toe." + sl] = (mirror(P["ball"], side), mirror(P["toe"], side), "foot." + sl)
    return L


BONE_ORDER = ["hips", "spine", "chest", "neck", "head", "shoulder.L", "upperarm.L", "forearm.L", "hand.L",
              "shoulder.R", "upperarm.R", "forearm.R", "hand.R", "thigh.L", "shin.L", "foot.L", "toe.L",
              "thigh.R", "shin.R", "foot.R", "toe.R"]


def build_armature(P, coll):
    L = bone_layout(P)
    ad = bpy.data.armatures.new(P["kind"] + "_rig")
    rig = bpy.data.objects.new("rig", ad)
    coll.objects.link(rig)
    for o in bpy.context.view_layer.objects:
        o.select_set(False)
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    eb = {}
    for name in BONE_ORDER:
        h, t, parent = L[name]
        b = ad.edit_bones.new(name)
        b.head, b.tail = Vector(h), Vector(t)
        b.roll = 0.0
        if parent:
            b.parent = eb[parent]
            b.use_connect = False
        eb[name] = b
    bpy.ops.object.mode_set(mode="OBJECT")
    return rig, {n: {"head": V(*L[n][0]), "tail": V(*L[n][1])} for n in BONE_ORDER}


# =============================================================================================
# Rigid parts
# =============================================================================================

def mesh_from(name, verts, faces, coll, mats=None, mat_idx=None, smooth=True):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    me.validate(clean_customdata=False)
    me.update()
    o = bpy.data.objects.new(name, me)
    coll.objects.link(o)
    for m in mats or []:
        me.materials.append(m)
    if mat_idx is not None:
        me.polygons.foreach_set("material_index", np.asarray(mat_idx, np.int32))
    for p in me.polygons:
        p.use_smooth = smooth
    return o


def lathe(profile, segs, closed=True, center=(0, 0, 0), sy=1.0):
    """Revolve [(r, z)] around +Z. Returns verts, quads (faces point outward for a CCW profile)."""
    verts = []
    for i in range(segs):
        a = 2 * math.pi * i / segs
        ca, sa = math.cos(a), math.sin(a)
        for r, z in profile:
            verts.append((center[0] + r * ca, center[1] + r * sa * sy, center[2] + z))
    n = len(profile)
    faces = []
    for i in range(segs):
        j = (i + 1) % segs
        for k in range(n - 1 if not closed else n):
            k2 = (k + 1) % n
            faces.append((i * n + k, j * n + k, j * n + k2, i * n + k2))
    return np.array(verts), faces


def build_hat_a(P, coll, rig):
    """Wide-brim woven straw hat with a dark band. Closed shell (outer + inner surface)."""
    s = P["s"]
    straw = vc_material("straw", roughness=0.78)
    band = plain_material("hat_band", "#3a2a1f", roughness=0.7)
    # (r, z) outer profile from the brim edge over the crown, then back inside
    outer = [(0.232, -0.030), (0.226, -0.022), (0.205, -0.012), (0.170, -0.004), (0.135, 0.001), (0.108, 0.004),
             (0.101, 0.012), (0.100, 0.040), (0.098, 0.068), (0.090, 0.090), (0.072, 0.104), (0.045, 0.111),
             (0.015, 0.113), (0.0005, 0.113)]
    inner = [(0.0005, 0.105), (0.040, 0.103), (0.068, 0.096), (0.086, 0.083), (0.093, 0.060), (0.094, 0.030),
             (0.094, 0.0), (0.104, -0.004), (0.135, -0.006), (0.170, -0.010), (0.205, -0.018), (0.224, -0.028),
             (0.230, -0.034)]
    prof = [(r * s, z * s) for r, z in outer + inner]
    segs = 56
    verts, faces = lathe(prof, segs, closed=True, sy=0.93)
    n = len(prof)
    # faces whose profile segment is on the crown's lower outer wall (z 0.004..0.04) = band
    mi = []
    for i in range(segs):
        for k in range(n):
            r0, z0 = prof[k]
            r1, z1 = prof[(k + 1) % n]
            mi.append(1 if (k < len(outer) - 1 and 0.003 * s <= min(z0, z1) and max(z0, z1) <= 0.041 * s and r0 > 0.095 * s) else 0)
    o = mesh_from(P["kind"] + "_hat", verts, faces, coll, [straw, band], mi)
    me = o.data
    # woven straw: concentric braid rings + radial weave variation baked into colours
    base = lin("#c9a865")
    nl = len(me.loops)
    lv = np.empty(nl, np.int64)
    me.loops.foreach_get("vertex_index", lv)
    co = np.array([v.co[:] for v in me.vertices])
    r = np.sqrt(co[:, 0] ** 2 + (co[:, 1] / 0.93) ** 2)
    a = np.arctan2(co[:, 1] / 0.93, co[:, 0])
    along = np.where(co[:, 2] > 0.006 * s, (r * 0.0 + co[:, 2]) + 0.12 * s, 0.12 * s - r)  # crown height / brim radius
    ring = 0.5 + 0.5 * np.sin(along / (0.0062 * s) * 2 * math.pi)
    weave = 0.5 + 0.5 * np.sin(a * 90.0 + along * 400.0)
    shade_v = 0.82 + 0.12 * ring + 0.06 * weave
    under = (co[:, 2] < 0.0) & (r < 0.2 * s)
    shade_v = np.where(under, shade_v * 0.8, shade_v)
    cols = np.zeros((nl, 4))
    cols[:, :3] = base * shade_v[lv][:, None]
    cols[:, 3] = 1
    attr = me.color_attributes.new(name="Col", type="FLOAT_COLOR", domain="CORNER")
    attr.data.foreach_set("color", cols.ravel().astype(np.float32))
    me.color_attributes.active_color = attr
    shade(o, 40)
    # sit on the head, tilted back a little
    C = P["head_c"]
    o.location = Vector((C[0] - 0.004 * s, 0.0, C[2] + 0.034 * s))
    o.rotation_euler = (0.0, math.radians(-7.0), 0.0)
    bpy.context.view_layer.update()
    parent_to_bone(o, rig, "head")
    set_role(o, "hat")
    top = o.matrix_world @ Vector((0, 0, 0.113 * s))
    return o, top


def build_hat_b(P, coll, rig):
    """Soft cap with a visor and a neck cloth (sun flap) hanging from the back."""
    s = P["s"]
    cloth = vc_material("cap_cloth", roughness=0.92)
    cloth["px_side"] = "double"
    C = P["head_c"]
    hr = P["head_r"]
    # crown: half ellipsoid shell (closed: outer + inner), lathe
    outer = [(0.0005, 0.097), (0.030, 0.096), (0.060, 0.088), (0.083, 0.070), (0.099, 0.044), (0.105, 0.018),
             (0.106, -0.002)]
    inner = [(0.100, -0.002), (0.099, 0.018), (0.093, 0.042), (0.078, 0.065), (0.056, 0.082), (0.028, 0.090),
             (0.0005, 0.091)]
    prof = [(r * s, z * s) for r, z in list(reversed(outer)) + list(reversed(inner))]
    verts, faces = lathe(prof, 48, closed=True, sy=0.85)
    verts = list(map(tuple, verts))
    faces = list(faces)
    # visor: a curved plate in front (two surfaces)
    vi = len(verts)
    nu, nv_ = 12, 6
    for j in range(nv_):
        t = j / (nv_ - 1)
        for i in range(nu):
            u = (i / (nu - 1) - 0.5) * 2
            ang = u * math.radians(62)
            r0 = 0.103 * s
            rad = r0 + t * 0.072 * s * math.cos(u * 1.2) ** 0.5
            x, y = rad * math.cos(ang), rad * math.sin(ang) * 0.86
            z = -0.002 * s - t * t * 0.018 * s - (1 - math.cos(u * 1.4)) * 0.006 * s
            verts.append((x, y, z + 0.003 * s))
    for j in range(nv_):
        t = j / (nv_ - 1)
        for i in range(nu):
            x, y, z = verts[vi + j * nu + i]
            verts.append((x, y, z - 0.005 * s))
    top0, bot0 = vi, vi + nu * nv_
    for j in range(nv_ - 1):
        for i in range(nu - 1):
            a, b, c, d = j * nu + i, j * nu + i + 1, (j + 1) * nu + i + 1, (j + 1) * nu + i
            faces.append((top0 + d, top0 + c, top0 + b, top0 + a))
            faces.append((bot0 + a, bot0 + b, bot0 + c, bot0 + d))
    for i in range(nu - 1):   # front edge
        a, b = (nv_ - 1) * nu + i, (nv_ - 1) * nu + i + 1
        faces.append((top0 + a, bot0 + a, bot0 + b, top0 + b))
    # neck cloth: single double-sided sheet around the back, hanging and flaring
    ci = len(verts)
    na, nh = 22, 7
    for j in range(nh):
        t = j / (nh - 1)
        for i in range(na):
            u = i / (na - 1)
            ang = math.radians(100 + 160 * u)          # around the back (x < 0)
            rad = (0.104 + 0.05 * t * t + 0.004 * math.sin(u * math.pi * 7) * t) * s
            x, y = rad * math.cos(ang), rad * math.sin(ang) * 0.88
            z = (0.004 - 0.165 * t) * s
            verts.append((x, y, z))
    for j in range(nh - 1):
        for i in range(na - 1):
            a, b, c, d = j * na + i, j * na + i + 1, (j + 1) * na + i + 1, (j + 1) * na + i
            faces.append((ci + a, ci + d, ci + c, ci + b))
    o = mesh_from(P["kind"] + "_cap", np.array(verts), faces, coll, [cloth], None)
    me = o.data
    nl = len(me.loops)
    lv = np.empty(nl, np.int64)
    me.loops.foreach_get("vertex_index", lv)
    co = np.array([v.co[:] for v in me.vertices])
    a = np.arctan2(co[:, 1] / 0.85, co[:, 0])
    crown = (np.arange(len(co)) < ci) & (np.arange(len(co)) < vi)
    seam = np.exp(-(np.sin(3 * a) / 0.05) ** 2) * (co[:, 2] > 0.012 * s) * crown
    base = np.where((np.arange(len(co)) >= ci)[:, None], lin("#cbbf9f"), lin("#b3a27b"))
    visor_under = (np.arange(len(co)) >= bot0) & (np.arange(len(co)) < ci)
    shade_v = (1.0 - 0.22 * seam) * np.where(visor_under, 0.7, 1.0)
    cols = np.ones((nl, 4))
    cols[:, :3] = (base * shade_v[:, None])[lv]
    attr = me.color_attributes.new(name="Col", type="FLOAT_COLOR", domain="CORNER")
    attr.data.foreach_set("color", cols.ravel().astype(np.float32))
    me.color_attributes.active_color = attr
    shade(o, 50)
    o.location = Vector((C[0] + 0.002 * s, 0.0, C[2] + 0.008 * s))
    o.rotation_euler = (0.0, math.radians(-5.0), 0.0)
    bpy.context.view_layer.update()
    parent_to_bone(o, rig, "head")
    set_role(o, "hat")
    top = o.matrix_world @ Vector((0, 0, 0.097 * s))
    return o, top


def build_buttons(P, coll, rig):
    """Shirt buttons: small rigid discs on the placket, each on the torso bone at its height."""
    s = P["s"]
    torso = P["_torso"]
    m = plain_material("button", P["col"]["button"], roughness=0.35)
    out = []
    for i, zb in enumerate((1.345, 1.258, 1.171, 1.084, 0.997, 0.910)):
        z = zb * s
        zq = np.array([z])
        xf = float(torso.C(zq)[0] + torso.F(zq)[0]) + 0.0025 * s
        r, th, segs = 0.0056 * s, 0.0026 * s, 10
        verts = [(0.0, 0.0, 0.0), (th * 1.15, 0.0, 0.0)]
        for k in range(segs):
            a = 2 * math.pi * k / segs
            verts.append((0.0, r * math.cos(a), r * math.sin(a)))
            verts.append((th, r * 0.92 * math.cos(a), r * 0.92 * math.sin(a)))
        faces = []
        for k in range(segs):
            k2 = (k + 1) % segs
            b0, t0, b1, t1 = 2 + 2 * k, 3 + 2 * k, 2 + 2 * k2, 3 + 2 * k2
            faces.append((b0, b1, t1, t0))
            faces.append((1, t0, t1))
            faces.append((0, b1, b0))
        o = mesh_from("button.%d" % i, np.array(verts), faces, coll, [m])
        o.location = Vector((xf - 0.0006 * s, 0.0, z))
        bpy.context.view_layer.update()
        bone = "hips" if z < 1.03 * s else ("spine" if z < 1.20 * s else "chest")
        parent_to_bone(o, rig, bone)
        set_role(o, "button")
        shade(o, 50)
        out.append(o)
    return out


def build_eyes(P, coll, rig):
    s = P["s"]
    hs = s * (1.0 if P["male"] else 0.97)
    sclera = plain_material("eye_white", "#a39282", roughness=0.3)
    iris = plain_material("eye_iris", "#24170f", roughness=0.2)
    C = P["head_c"]
    out = []
    for side, sl in ((1, "L"), (-1, "R")):
        r = 0.0118 * hs
        verts, faces, mi = [], [], []
        nu, nvv = 16, 10
        for j in range(nvv + 1):
            th = math.pi * j / nvv
            for i in range(nu):
                ph = 2 * math.pi * i / nu
                # pole along +X (gaze)
                verts.append((r * math.cos(th), r * math.sin(th) * math.cos(ph), r * math.sin(th) * math.sin(ph)))
        for j in range(nvv):
            for i in range(nu):
                a, b = j * nu + i, j * nu + (i + 1) % nu
                c, d = (j + 1) * nu + (i + 1) % nu, (j + 1) * nu + i
                faces.append((a, d, c, b))
                mi.append(1 if j < 2 else 0)
        o = mesh_from("eye." + sl, np.array(verts), faces, coll, [sclera, iris], mi)
        o.location = Vector(C + V(0.088, 0.031 * side, -0.013) * hs)
        o.rotation_euler = (0, math.radians(4), math.radians(-3 * side))
        bpy.context.view_layer.update()
        parent_to_bone(o, rig, "head")
        out.append(o)
    return out


def build_armband(P, coll, rig, prims):
    """SafeDor armband on the LEFT upper arm: elastic band + module + LED (rigid, on upperarm.L)."""
    s = P["s"]
    G, E, W, d, f, n = limb_frames(P, 1)
    c = G + 0.135 * s * d                     # band centre on the arm axis
    # arm radius there: distance from the axis to the surface (probe 8 directions)
    R = frame_from(d)
    rs = []
    for k in range(16):
        a = 2 * math.pi * k / 16
        dirv = R[:, 0] * math.cos(a) + R[:, 1] * math.sin(a)
        ts = np.linspace(0.02, 0.09, 141) * s
        pts = c[None, :] + ts[:, None] * dirv[None, :]
        dd = eval_points(prims, pts)
        i = int(np.argmax(dd > 0))
        rs.append(float(ts[i]))
    r_in = max(rs) + 0.0012 * s
    band_m = plain_material("armband_band", "#1b1d20", roughness=0.75)
    mod_m = plain_material("armband_module", "#2b2f35", roughness=0.42, metallic=0.1)
    face_m = plain_material("armband_face", "#0f1214", roughness=0.18)
    led_m = plain_material("armband_led", "#04262c", roughness=0.25, emission="#12c8f0", strength=2.0)
    hw = 0.022 * s
    th = 0.0042 * s
    prof = [(r_in, -hw), (r_in + th * 0.6, -hw - 0.0012 * s), (r_in + th, -hw + 0.001 * s), (r_in + th, hw - 0.001 * s),
            (r_in + th * 0.6, hw + 0.0012 * s), (r_in, hw)]
    verts, faces = lathe(prof, 40, closed=True)
    band = mesh_from("armband", verts, faces, coll, [band_m])
    M = Matrix(np.c_[np.r_[R, np.zeros((1, 3))], np.r_[c, 1.0]].tolist())
    band.matrix_world = M
    shade(band, 50)
    # module on the outer side (lateral = +Y for the left arm), slightly forward
    lat = nrm(V(0, 1, 0) - np.dot(V(0, 1, 0), d) * d)
    lat = nrm(lat + 0.25 * V(1, 0, 0))
    mc = c + lat * (r_in + th + 0.0072 * s)
    bpy.ops.mesh.primitive_cube_add(size=1.0)
    mod = bpy.context.active_object
    mod.name = "armband_module"
    link(mod, coll)
    mod.scale = (0.044 * s, 0.014 * s, 0.056 * s)   # (around, thickness, along)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bev = mod.modifiers.new("bev", "BEVEL")
    bev.width = 0.0045 * s
    bev.segments = 3
    mod.data.materials.append(mod_m)
    # orientation: local x = around (tangent), y = outward (lat), z = along the arm
    tan = np.cross(lat, d)
    Rm = np.stack([tan, lat, d], 1)
    mod.matrix_world = Matrix(np.c_[np.r_[Rm, np.zeros((1, 3))], np.r_[mc, 1.0]].tolist())
    shade(mod, 40)
    # dark glass face + LED lens
    bpy.ops.mesh.primitive_cube_add(size=1.0)
    fc = bpy.context.active_object
    fc.name = "armband_face"
    link(fc, coll)
    fc.scale = (0.034 * s, 0.002 * s, 0.044 * s)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    b2 = fc.modifiers.new("bev", "BEVEL")
    b2.width = 0.003 * s
    b2.segments = 2
    fc.data.materials.append(face_m)
    fcc = mc + lat * (0.007 * s + 0.0006 * s)
    fc.matrix_world = Matrix(np.c_[np.r_[Rm, np.zeros((1, 3))], np.r_[fcc, 1.0]].tolist())
    shade(fc, 40)
    bpy.ops.mesh.primitive_uv_sphere_add(segments=16, ring_count=8, radius=0.0062 * s)
    led = bpy.context.active_object
    led.name = "armband_led"
    link(led, coll)
    led.scale = (1, 0.5, 1)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    led.data.materials.append(led_m)
    lc = fcc + lat * 0.0016 * s + d * 0.009 * s
    led.matrix_world = Matrix(np.c_[np.r_[Rm, np.zeros((1, 3))], np.r_[lc, 1.0]].tolist())
    shade(led, 60)
    for o in (band, mod, fc, led):
        parent_to_bone(o, rig, "upperarm.L")
    set_role(band, "armband")
    set_role(mod, "armband")
    set_role(fc, "armband")
    set_role(led, "armband_led")
    return mc, Rm


# =============================================================================================
# Main
# =============================================================================================

def proxies(P, prims, bones):
    """Ground-contact spheres for the JS animator: [bone, [x,y,z] offset from the bone head (three.js
    axes), radius]. Radius = inscribed radius of the body at that point (SDF)."""
    out = []
    pts, owners = [], []
    for name in BONE_ORDER:
        h, t = bones[name]["head"], bones[name]["tail"]
        L = np.linalg.norm(t - h)
        nseg = 1 if L < 0.12 else (2 if L < 0.25 else 4)
        for i in range(nseg + 1):
            p = h + (t - h) * (i / nseg)
            pts.append(p)
            owners.append(name)
    pts = np.array(pts)
    D = eval_points(prims, pts)
    for p, o, d in zip(pts, owners, D):
        r = max(0.01, -float(d))
        rel = p - bones[o]["head"]
        out.append([o, [round(rel[0], 4), round(rel[2], 4), round(-rel[1], 4)], round(r, 4)])
    s = P["s"]
    C = P["head_c"]
    hb = bones["head"]["head"]
    for off, r in ((V(0.112, 0, -0.045), 0.014), (V(0.0, 0.075, -0.02), 0.022), (V(0.0, -0.075, -0.02), 0.022),
                   (V(-0.09, 0, 0.0), 0.02)):
        rel = C + off * s - hb
        out.append(["head", [round(rel[0], 4), round(rel[2], 4), round(-rel[1], 4)], round(r * s, 4)])
    for sl, side in (("L", 1), ("R", -1)):
        G, E, W, d, f, n = limb_frames(P, side)
        tip = W + 0.18 * s * P["hand_s"] * d
        rel = tip - bones["hand." + sl]["head"]
        out.append(["hand." + sl, [round(rel[0], 4), round(rel[2], 4), round(-rel[1], 4)], 0.016])
    return out


def build(kind, out_dir, voxel, tri_target):
    log("=== %s" % kind)
    P = body_params(kind)
    coll = new_collection(kind)
    prims = body_prims(P)
    log("%d primitives" % len(prims))
    body = build_body_mesh(P, prims, voxel, tri_target, coll)
    vlay = cut_boundaries(prims, body)
    layers = paint_body(P, prims, body, vlay)
    rig, bones = build_armature(P, coll)
    skin_weights(P, prims, body, bones)
    shade(body, 55)
    body.parent = rig
    body.matrix_parent_inverse = Matrix.Identity(4)
    am = body.modifiers.new("Armature", "ARMATURE")
    am.object = rig
    hat, top = (build_hat_a if P["male"] else build_hat_b)(P, coll, rig)
    build_eyes(P, coll, rig)
    build_buttons(P, coll, rig)
    mc, Rm = build_armband(P, coll, rig, prims)
    marker("tag", Vector(mc), coll, parent=rig, bone="upperarm.L")
    marker("head_top", Vector((float(bones["head"]["head"][0]), 0.0, float(top.z))), coll, parent=rig, bone="head")
    s = P["s"]
    A = P["A"]
    foot_lo = A[0] - 0.092 * s     # heel back of the boot (sole)
    rig_info = {
        "kind": kind, "height": P["H"], "sex": "m" if P["male"] else "f",
        "sole": round(0.022 * s, 4),
        "heel_x": round(float(foot_lo - A[0]), 4),               # heel back relative to the ankle (x)
        "ball_x": round(float(P["ball"][0] - A[0]), 4),          # ball (toe joint) relative to the ankle
        "toe_x": round(float(P["toe"][0] - A[0]), 4),            # toe tip relative to the ankle
        "foot_half_width": round(0.055 * s, 4),
        "hat_top": round(float(top.z), 4),
        "proxies": proxies(P, prims, bones),
    }
    rig["px_rig"] = json.dumps(rig_info, separators=(",", ":"))
    os.makedirs(out_dir, exist_ok=True)
    stats = export_pxm.export_collection(coll, kind, os.path.join(out_dir, kind + ".js"), {"bone_axes": "model"})
    log("exported", stats["triangles"], "tris", stats["vertices"], "verts", "%.0f KB" % (stats["bytes"] / 1024.0),
        "warnings:", stats["warnings"])
    return stats


def args():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    o = {"only": None, "out": os.path.join(PROJECT, "assets", "models"), "blend": None, "voxel": 0.005, "tris": 16800,
         "dfac": DEC_FACTOR}
    i = 0
    while i < len(a):
        k = a[i].lstrip("-")
        if k in o:
            o[k] = a[i + 1]
            i += 2
        else:
            i += 1
    o["voxel"] = float(o["voxel"])
    o["tris"] = int(o["tris"])
    o["dfac"] = float(o["dfac"])
    return o


def main():
    global DEC_FACTOR
    a = args()
    DEC_FACTOR = a["dfac"]
    kinds = [a["only"]] if a["only"] else ["worker_a", "worker_b"]
    for k in kinds:
        bpy.ops.wm.read_factory_settings(use_empty=True)   # fresh data: material names stay unique per model
        build(k, a["out"], a["voxel"], a["tris"])
    if a["blend"]:
        bpy.ops.wm.save_as_mainfile(filepath=a["blend"])
    log("done")


try:
    main()
except SystemExit:
    raise
except Exception:
    import traceback
    traceback.print_exc()
    sys.exit(1)
