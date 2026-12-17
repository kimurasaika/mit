"""build_props.py - procedural scene props for proximity-3d, exported as PXM v1 models:
anchor_pole, shed, tree_a, tree_b, hay_bale, fence_post, water_tank.

    blender.exe -b --factory-startup --python-exit-code 1 --python blender/build_props.py -- \
        [--only shed,tree_a] [--out <dir>] [--preview <dir>] [--blend <dir>]

Same conventions and command-line options as build_vehicles.py (whose geometry helpers this
script reuses): Blender Z up, metres, front +X, origin on the ground at the footprint centre.
Budget: < 5k triangles per prop (repeat them with InstancedMesh + pxmMeshParts in the app).

Roles / markers:
  anchor_pole  role "uwb_receiver anchor" (module), "led" (status LED dome), "rx_led" (module LED);
               markers rx (antenna), led, solar (panel centre)
  fence_post   markers wire_1..wire_3 (wire heights on the post axis)
  shed         marker door (centre of the open side, on the slab), roof_top
  tree_a/b     marker crown (canopy centre)
"""

import math
import os
import sys

import bmesh
import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import build_vehicles as bv  # noqa: E402
from build_vehicles import (PI, R, S, T, V, add_box, add_box_mm, add_cyl, add_cyl_between, add_ico,  # noqa: E402
                            add_prism, add_revolve, add_sweep, add_torus, bevel, build_uwb_module, circle2d,
                            fillet, hash01, join, lin, mix3, new_obj, rrect2d, set_bevel_weights, smooth01,
                            vc_mat, vcol_attr, ROT_Z_TO_X, ROT_Z_TO_Y)
from pxm_helpers import mat, marker, parent_keep, set_role  # noqa: E402

PROJECT = os.path.dirname(HERE)


def noise3(x, y, z, seed=0):
    """Cheap smooth value noise (trilinear over a hashed lattice), -1..1."""
    xi, yi, zi = math.floor(x), math.floor(y), math.floor(z)
    xf, yf, zf = x - xi, y - yi, z - zi
    u, v, w = xf * xf * (3 - 2 * xf), yf * yf * (3 - 2 * yf), zf * zf * (3 - 2 * zf)

    def h(i, j, k):
        return hash01(xi + i, yi + j, zi + k, seed) * 2 - 1
    x00 = h(0, 0, 0) + (h(1, 0, 0) - h(0, 0, 0)) * u
    x10 = h(0, 1, 0) + (h(1, 1, 0) - h(0, 1, 0)) * u
    x01 = h(0, 0, 1) + (h(1, 0, 1) - h(0, 0, 1)) * u
    x11 = h(0, 1, 1) + (h(1, 1, 1) - h(0, 1, 1)) * u
    y0 = x00 + (x10 - x00) * v
    y1 = x01 + (x11 - x01) * v
    return y0 + (y1 - y0) * w


def fbm(p, seed=0, octaves=3):
    a, f, s = 0.5, 1.0, 0.0
    for o in range(octaves):
        s += a * noise3(p.x * f, p.y * f, p.z * f, seed + o * 17)
        f *= 2.03
        a *= 0.5
    return s


# =============================================================================== anchor pole

def build_anchor_pole(coll):
    m = {}
    m["concrete"] = mat("concrete", "#a8a49b", roughness=0.92)
    m["galv"] = mat("galvanised", "#b3b8bb", metallic=0.9, roughness=0.42)
    m["red"] = mat("reflect_red", "#c3221b", roughness=0.35, coat=0.6)
    m["white"] = mat("reflect_white", "#f1f1ee", roughness=0.3, coat=0.6)
    m["box"] = mat("enclosure_grey", "#d4d7d5", roughness=0.45)
    m["black"] = mat("black_plastic", "#151617", roughness=0.55)
    m["cells"] = mat("solar_cells", "#1a2747", metallic=0.35, roughness=0.12, coat=1.0, coat_roughness=0.03)
    m["alu"] = mat("aluminium", "#c4c8cc", metallic=1.0, roughness=0.3)
    m["led"] = mat("led_green", "#7dffa8", roughness=0.25, emission="#20ff6a", strength=2.5)
    m["uwb_white"] = mat("uwb_white", "#eef1f3", roughness=0.38, coat=0.3)
    m["uwb_teal"] = mat("uwb_teal", "#0f9ea3", roughness=0.35, coat=0.3)
    m["uwb_led"] = mat("uwb_led", "#5ff4ff", roughness=0.2, emission="#29e6ff", strength=2.2)
    m["label_dark"] = mat("label_dark", "#22313a", roughness=0.3)
    m["black_plastic"] = m["black"]
    H = 3.0
    parts = []
    bm = bmesh.new()
    add_revolve(bm, [(0.0, -0.05), (0.19, -0.05), (0.19, 0.06), (0.17, 0.08), (0.0, 0.08)], 20, mi=0)
    foot = new_obj("footing", bm, coll, [m["concrete"]], smooth_angle=40.0)
    parts.append(foot)
    bm = bmesh.new()
    add_cyl(bm, 0.03, H - 0.08, 16, T(0, 0, 0.08 + (H - 0.08) / 2), mi=0)
    add_cyl(bm, 0.085, 0.012, 20, T(0, 0, 0.086), mi=0)
    for k in range(4):
        a = PI / 4 + k * PI / 2
        add_cyl(bm, 0.009, 0.03, 6, T(0.062 * math.cos(a), 0.062 * math.sin(a), 0.095), mi=0)
    add_cyl(bm, 0.036, 0.02, 16, T(0, 0, H + 0.01), mi=0)              # pole cap
    for k in range(4):                                                     # reflective bands
        z0 = 1.0 + 0.1 * k
        add_cyl(bm, 0.0315, 0.1, 16, T(0, 0, z0 + 0.05), mi=1 if k % 2 == 0 else 2)
    # controller / battery box with U-clamps
    add_box_mm(bm, 0.035, 0.155, -0.11, 0.11, 1.50, 1.78, mi=3)
    for zc in (1.55, 1.73):
        add_torus(bm, 0.034, 0.005, 16, 5, T(0, 0, zc), mi=0)
    add_cyl_between(bm, (0.095, 0.0, 1.50), (0.095, 0.0, 1.46), 0.012, 8, mi=4)  # cable gland
    # solar panel on a tilted bracket (faces +X, 25 deg)
    add_box_mm(bm, 0.03, 0.24, -0.02, 0.02, 2.62, 2.66, mi=0)
    add_box_mm(bm, -0.02, 0.03, -0.04, 0.04, 2.55, 2.65, mi=0)
    pm = T(0.27, 0.0, 2.70) @ R(math.radians(20), "Y")
    add_box_mm(bm, -0.215, 0.215, -0.165, 0.165, -0.018, 0.0, mi=5, M=pm)
    cable = [(0.04, 0.0, 1.78), (0.045, 0.0, 2.2), (0.04, 0.0, 2.55), (0.10, 0.0, 2.62)]
    add_sweep(bm, fillet(cable, 0.05, 3), circle2d(0.006, 6), mi=4)
    cable2 = [(-0.035, 0.0, 1.78), (-0.036, 0.0, 2.9), (-0.03, 0.0, H + 0.02)]
    add_sweep(bm, fillet(cable2, 0.05, 3), circle2d(0.005, 6), mi=4)
    pole = new_obj("pole", bm, coll, [m["galv"], m["red"], m["white"], m["box"], m["black"], m["alu"]],
                   smooth_angle=40.0)
    bevel(pole, 0.004, 1, angle=40)
    parts.append(pole)
    bm = bmesh.new()
    add_box_mm(bm, -0.2, 0.2, -0.15, 0.15, 0.0, 0.004, mi=0, M=pm)
    for k in range(1, 4):                                                 # cell grid lines
        add_box_mm(bm, -0.2 + 0.1 * k - 0.002, -0.2 + 0.1 * k + 0.002, -0.15, 0.15, 0.004, 0.006, mi=1, M=pm)
    for k in range(1, 3):
        add_box_mm(bm, -0.2, 0.2, -0.15 + 0.1 * k - 0.002, -0.15 + 0.1 * k + 0.002, 0.004, 0.006, mi=1, M=pm)
    cells = new_obj("solar_cells", bm, coll, [m["cells"], m["alu"]], smooth_angle=30.0)
    parts.append(cells)
    marker("solar", pm @ V((0, 0, 0.01)), coll)
    # UWB anchor module on the cap + status LED dome
    mod, led, tip = build_uwb_module(coll, None, m, (0.0, 0.0, H + 0.02), 0.0, 0)
    mod.name = "uwb_anchor"
    set_role(mod, "uwb_receiver anchor rx_0")
    set_role(led, "rx_led")
    bm = bmesh.new()
    add_revolve(bm, [(0.0, 0.0), (0.022, 0.0), (0.022, 0.01), (0.017, 0.024), (0.0, 0.03)], 16, mi=0)
    sled = new_obj("status_led", bm, coll, [m["led"]], smooth_angle=60.0)
    sled.location = (0.045, 0.06, 1.78)
    set_role(sled, "led")
    marker("rx", tip, coll)
    marker("led", (0.045, 0.06, 1.80), coll)
    join(parts, "body")


# =============================================================================== shed

def corrugated_strip(bm, x0, x1, pitch, depth, P0, P1, mi, axis_dir=None):
    """Corrugated sheet surface: trapezoid ribs along the line x0..x1 (local x), swept from the
    straight edge P0(x) to P1(x) (functions returning world points for a given x). One surface."""
    pts = []
    n = max(1, int(round((x1 - x0) / pitch)))
    p = (x1 - x0) / n
    for k in range(n):
        xa = x0 + k * p
        pts += [(xa, 0.0), (xa + p * 0.30, 0.0), (xa + p * 0.42, depth), (xa + p * 0.58, depth), (xa + p * 0.70, 0.0)]
    pts.append((x1, 0.0))
    row0 = [bm.verts.new(P0(x, d)) for (x, d) in pts]
    row1 = [bm.verts.new(P1(x, d)) for (x, d) in pts]
    fs = []
    for i in range(len(pts) - 1):
        f = bm.faces.new([row0[i], row0[i + 1], row1[i + 1], row1[i]])
        f.material_index = mi
        fs.append(f)
    return row0 + row1, fs


def build_shed(coll):
    m = {}
    m["concrete"] = mat("concrete", "#a39f96", roughness=0.92)
    m["steel"] = mat("steel_frame", "#4a4f54", metallic=0.6, roughness=0.5)
    # galvanised sheet: mostly diffuse, so the walls read mid-grey on a projector, not as a black mirror
    m["sheet"] = vc_mat("sheet_metal", roughness=0.55, metallic=0.3, side="double")
    m["sack"] = mat("sack_woven", "#c9bc96", roughness=0.9, sheen=0.3)
    m["drum"] = mat("drum_blue", "#1f4f8a", metallic=0.3, roughness=0.45, coat=0.4)
    L, W, EAVE, RIDGE = 8.0, 5.0, 3.15, 4.0
    hx, hy = L / 2, W / 2 - 0.1           # posts at y = +-2.4
    ov = 0.3                               # roof overhang (sides)
    ovx = 0.25                             # roof overhang (ends)
    slope = (RIDGE - EAVE) / hy
    parts = []
    bm = bmesh.new()
    add_box_mm(bm, -hx - 0.2, hx + 0.2, -W / 2 - 0.2, W / 2 + 0.2, -0.08, 0.10, mi=0)
    slab = new_obj("slab", bm, coll, [m["concrete"]])
    bevel(slab, 0.03, 2)
    parts.append(slab)
    bm = bmesh.new()
    xs = (-hx + 0.05, 0.0, hx - 0.05)
    for x in xs:
        for s in (-1, 1):
            add_box_mm(bm, x - 0.05, x + 0.05, s * hy - 0.05, s * hy + 0.05, 0.10, EAVE, mi=0)
            add_box_mm(bm, x - 0.11, x + 0.11, s * hy - 0.11, s * hy + 0.11, 0.10, 0.115, mi=0)
            # rafter: post top -> ridge
            add_sweep(bm, [(x, s * (hy + ov * 0.9), EAVE + 0.02 - ov * 0.9 * slope + 0.06),
                           (x, 0.0, RIDGE - 0.06)], rrect2d(0.14, 0.05, 0.005, 1), mi=0, up=(0, 0, 1))
            # truss web
            add_cyl_between(bm, (x, s * hy * 0.5, EAVE + 0.02), (x, s * hy * 0.5, EAVE + 0.02 + hy * 0.5 * slope),
                            0.022, 6, mi=0)
            add_cyl_between(bm, (x, s * hy * 0.5, EAVE + 0.02), (x, s * 0.05, RIDGE - 0.12), 0.02, 6, mi=0)
        add_box_mm(bm, x - 0.03, x + 0.03, -hy, hy, EAVE - 0.03, EAVE + 0.06, mi=0)          # tie beam
    for s in (-1, 1):
        add_box_mm(bm, -hx - 0.02, hx + 0.02, s * hy - 0.04, s * hy + 0.04, EAVE - 0.06, EAVE + 0.04, mi=0)
        for k in range(4):                                                                     # purlins
            yy = s * (0.25 + (hy + ov * 0.6 - 0.25) * k / 3)
            zz = RIDGE - abs(yy) * slope - 0.06
            add_box_mm(bm, -hx - ovx * 0.8, hx + ovx * 0.8, yy - 0.03, yy + 0.03, zz - 0.07, zz, mi=0)
    # wall girts (back + ends)
    for zz in (1.1, 2.2):
        add_box_mm(bm, -hx, hx, hy - 0.03, hy + 0.03, zz - 0.04, zz + 0.04, mi=0)
        for sx in (-1, 1):
            add_box_mm(bm, sx * (hx - 0.05) - 0.03, sx * (hx - 0.05) + 0.03, -hy, hy, zz - 0.04, zz + 0.04, mi=0)
    frame = new_obj("frame", bm, coll, [m["steel"]], smooth_angle=30.0)
    parts.append(frame)

    # roof sheets: ribs run down the slope, the profile varies along x
    bm = bmesh.new()
    for s in (-1, 1):
        y_e = s * (hy + ov)
        z_e = RIDGE - (hy + ov) * slope
        nrm = V((0.0, s * slope, 1.0)).normalized()

        def P0(x, d, s=s, nrm=nrm):
            return V((x, 0.0, RIDGE + 0.005)) + nrm * d

        def P1(x, d, s=s, nrm=nrm, y_e=y_e, z_e=z_e):
            return V((x, y_e, z_e + 0.005)) + nrm * d
        corrugated_strip(bm, -hx - ovx, hx + ovx, 0.19, 0.022, P0, P1, 0)
    # ridge cap
    for s in (-1, 1):
        corrugated_strip(bm, -hx - ovx, hx + ovx, 8.5, 0.0,
                         lambda x, d: V((x, 0.0, RIDGE + 0.04)),
                         lambda x, d, s=s: V((x, s * 0.22, RIDGE + 0.04 - 0.22 * slope + 0.01)), 0)
    # back wall (+Y) and end walls, vertical ribs
    yb = hy + 0.06

    def BW0(x, d):
        return V((x, yb + d, 0.12))

    def BW1(x, d):
        return V((x, yb + d, EAVE + 0.02))
    corrugated_strip(bm, -hx, hx, 0.19, 0.022, BW0, BW1, 0)
    for sx in (-1, 1):
        xw = sx * (hx + 0.06)

        def E0(y, d, xw=xw, sx=sx):
            return V((xw + sx * d, y, 0.12))

        def E1(y, d, xw=xw, sx=sx):
            return V((xw + sx * d, y, RIDGE - abs(y) * slope - 0.03))
        corrugated_strip(bm, -hy - 0.06, hy + 0.06, 0.19, 0.022, E0, E1, 0)
    sheets = new_obj("sheets", bm, coll, [m["sheet"]], smooth_angle=None, recalc=False, smooth=False)
    galv = lin("#a7adb1")
    galv2 = lin("#8f969b")
    rust = lin("#7b4a2c")
    dirt = lin("#6e655a")

    def sheet_fn(co, n, i):
        # sheet-by-sheet tint, rust bloom near the low edges, dust on the walls
        if co.z > EAVE - 0.3 or abs(co.y) < hy and co.z > EAVE:
            key = math.floor((co.x + 10) / 0.76)
        else:
            key = math.floor((co.x + co.y + 20) / 0.76)
        k = hash01(key, 7)
        c = mix3(galv, galv2, k)
        low = smooth01(1.0 - (co.z - 0.12) / 0.9) if co.z < 1.2 else 0.0
        eave = smooth01((abs(co.y) - (hy - 0.3)) / 0.6) if co.z > EAVE - 0.4 else 0.0
        streak = hash01(round(co.x * 5.2), round(co.y * 5.2), 3)
        c = mix3(c, rust, 0.55 * eave * (0.4 + 0.6 * streak))
        c = mix3(c, dirt, 0.6 * low)
        if streak > 0.86 and co.z < EAVE:
            c = mix3(c, rust, 0.35)
        return c
    vcol_attr(sheets, sheet_fn)
    # contents: stacked rice sacks + a blue drum (scene life)
    bm = bmesh.new()
    for k, (x, y, z, rz) in enumerate(((-2.6, 1.6, 0.21, 0.05), (-2.0, 1.65, 0.21, -0.08), (-2.3, 1.62, 0.43, 0.1),
                                       (-1.4, 1.7, 0.21, 0.0))):
        add_box(bm, (0.55, 0.85, 0.22), T(x, y, z) @ R(rz, "Z"), mi=0)
    sacks = new_obj("sacks", bm, coll, [m["sack"]])
    bevel(sacks, 0.07, 2, angle=30)
    parts.append(sacks)
    bm = bmesh.new()
    add_revolve(bm, [(0.0, 0.1), (0.28, 0.1), (0.29, 0.12), (0.29, 0.40), (0.3, 0.42), (0.29, 0.44), (0.29, 0.72),
                     (0.3, 0.74), (0.29, 0.76), (0.29, 1.0), (0.27, 1.02), (0.0, 1.02)], 24, T(2.9, 1.7, 0), mi=0)
    drum = new_obj("drum", bm, coll, [m["drum"]], smooth_angle=40.0)
    parts.append(drum)
    body = join(parts, "body")
    sh = join([sheets], "sheets")
    if "Col" in sh.data.color_attributes:
        sh.data.color_attributes.active_color = sh.data.color_attributes["Col"]
    marker("door", (0.0, -W / 2, 0.10), coll)
    marker("roof_top", (0.0, 0.0, RIDGE + 0.05), coll)


# =============================================================================== trees

def foliage_blob(bm, c, r, seed, squash=0.8, subdiv=2, rough=0.28):
    vs = add_ico(bm, 1.0, subdiv, T(0, 0, 0))
    for v in vs:
        d = v.co.normalized()
        k = 1.0 + rough * fbm(d * 1.7 + V((seed * 3.1, seed * 1.7, seed * 0.9)), seed)
        v.co = V((c[0], c[1], c[2])) + V((d.x * r * k, d.y * r * k, d.z * r * k * squash))
    return vs


def build_tree_a(coll, seed=3):
    """Broadleaf farm tree (mango / rain-tree look): flared trunk, 6 limbs into a lumpy crown of
    26 leaf clusters (vertex colours: dark inside / below, sunlit top)."""
    m = {}
    m["bark"] = vc_mat("bark", roughness=0.9)
    m["leaf"] = vc_mat("foliage", roughness=0.95)
    CC = V((0.0, 0.0, 4.9))                     # crown centre
    RX, RZ = 2.55, 1.35                         # crown radii
    # leaf cluster centres on the crown shell (+ a few inside), deterministic
    clusters = []
    n = 22
    for k in range(n):
        u = (k + 0.5) / n
        zc = 1.0 - 1.55 * u                         # top -> slightly below the equator
        rr = math.sqrt(max(0.0, 1.0 - min(1.0, zc * zc)))
        a = k * 2.39996 + 0.6 * hash01(k, seed)
        jitter = 0.85 + 0.25 * hash01(k, seed + 1)
        p = V((RX * rr * math.cos(a) * jitter, RX * rr * math.sin(a) * jitter, RZ * zc * jitter))
        clusters.append((CC + p, 0.78 + 0.42 * hash01(k, seed + 2)))
    for k in range(4):
        a = k * PI / 2 + 0.4
        clusters.append((CC + V((1.1 * math.cos(a), 1.1 * math.sin(a), -0.2)), 1.15))
    bm = bmesh.new()
    trunk = [V((0, 0, 0.0)), V((0.06, 0.02, 0.9)), V((0.0, 0.07, 1.8)), V((-0.05, 0.03, 2.5))]
    tp = fillet(trunk, 0.4, 4)
    sc = [1.55 if i == 0 else 1.0 - 0.28 * (i / (len(tp) - 1)) for i in range(len(tp))]
    add_sweep(bm, tp, circle2d(0.25, 10), mi=0, scales=sc)
    # limbs: from the fork toward six of the lower / outer clusters
    fork = V((-0.05, 0.03, 2.4))
    ends = sorted(clusters[:n], key=lambda c: (c[0] - CC).z)[:10:2] + [clusters[1]]
    for k, (c, r) in enumerate(ends):
        d = (c - fork)
        mid = fork + d * 0.45 + V((0, 0, 0.35))
        p = fillet([fork, mid, c - d.normalized() * (r * 0.4)], 0.5, 3)
        add_sweep(bm, p, circle2d(0.14, 7), mi=0,
                  scales=[1.0 - 0.6 * i / (len(p) - 1) for i in range(len(p))])
    tr = new_obj("trunk", bm, coll, [m["bark"]], smooth_angle=70.0)
    bark_a = lin("#5b4a3b")
    bark_b = lin("#2f261f")
    vcol_attr(tr, lambda co, nr, i: mix3(bark_a, bark_b, 0.5 + 0.5 * noise3(co.x * 6, co.y * 6, co.z * 2.5, 11)))
    bm = bmesh.new()
    for k, (c, r) in enumerate(clusters):
        foliage_blob(bm, (c.x, c.y, c.z), r, seed * 31 + k, squash=0.82, subdiv=2, rough=0.36)
    leaf = new_obj("canopy", bm, coll, [m["leaf"]], smooth_angle=None, recalc=True, smooth=True)
    me = leaf.data
    nn = []
    for v in me.vertices:
        d = (v.co - CC)
        d.z *= 1.6
        nn.append((v.normal * 0.5 + d.normalized() * 0.5).normalized())
    me.normals_split_custom_set_from_vertices(nn)
    g_deep = lin("#1d3314")
    g_dark = lin("#2f4c1c")
    g_mid = lin("#4b6d27")
    g_lite = lin("#7d9638")

    def leaf_fn(co, nr, i):
        d = co - CC
        e = math.sqrt((d.x / RX) ** 2 + (d.y / RX) ** 2 + (d.z / RZ) ** 2)
        out = smooth01((e - 0.55) / 0.6)
        up = smooth01((d.z + 0.4) / 1.8)
        c = mix3(g_deep, g_dark, out)
        c = mix3(c, g_mid, out * (0.35 + 0.65 * up))
        c = mix3(c, g_lite, 0.6 * up * out * out)
        v = 0.82 + 0.36 * (0.5 + 0.5 * noise3(co.x * 2.6, co.y * 2.6, co.z * 2.6, 5))
        return tuple(x * v for x in c)
    vcol_attr(leaf, leaf_fn)
    marker("crown", (CC.x, CC.y, CC.z), coll)


def build_tree_b(coll, seed=5):
    """Coconut palm: curved ringed trunk, drooping pinnate fronds, coconut cluster."""
    m = {}
    m["bark"] = vc_mat("palm_bark", roughness=0.88)
    m["frond"] = vc_mat("frond", roughness=0.6, sheen=0.3, side="double")
    m["nut"] = mat("coconut", "#5c6a22", roughness=0.55)
    H = 7.2
    bm = bmesh.new()
    path = []
    n = 28
    for i in range(n + 1):
        t = i / n
        path.append(V((0.9 * t * t + 0.15 * t, 0.12 * math.sin(t * 2.0), H * t)))
    sc = []
    for i in range(n + 1):
        t = i / n
        base = 1.0 + 0.6 * smooth01(1 - t * 8)
        ring = 1.0 + (0.06 if i % 2 == 0 else 0.0)
        sc.append((0.82 - 0.18 * t) * base * ring)
    add_sweep(bm, path, circle2d(0.17, 10), mi=0, scales=sc)
    trunk = new_obj("trunk", bm, coll, [m["bark"]], smooth_angle=60.0)
    ba = lin("#7d7466")
    bb = lin("#4e463c")
    vcol_attr(trunk, lambda co, nr, i: mix3(ba, bb, 0.5 + 0.5 * math.sin(co.z * 25.0) * 0.6
                                            + 0.3 * noise3(co.x * 9, co.y * 9, co.z * 3, 3)))
    top = path[-1]
    bm = bmesh.new()
    add_revolve(bm, [(0.0, -0.35), (0.20, -0.30), (0.26, -0.05), (0.18, 0.15), (0.0, 0.22)], 12, T(*top), mi=1)
    for k in range(6):
        a = 2 * PI * k / 6 + 0.3
        add_ico(bm, 0.11, 1, T(top.x + 0.2 * math.cos(a), top.y + 0.2 * math.sin(a), top.z - 0.28), mi=2)
    # fronds
    nf = 15
    for k in range(nf):
        a = 2 * PI * k / nf + 0.37 * hash01(k, seed)
        lift = 0.55 - 0.9 * (k % 3) / 2.0 + 0.2 * hash01(k, seed + 1)    # some up, some drooping
        Lf = 3.6 + 0.8 * hash01(k, seed + 2)
        d = V((math.cos(a), math.sin(a), 0.0))
        side = V((-d.y, d.x, 0.0))
        segs = 12
        spine = []
        for j in range(segs + 1):
            t = j / segs
            horiz = Lf * t * math.cos(lift * (1 - t) - 0.9 * t * t)
            vert = Lf * (math.sin(lift) * t - 0.55 * t * t)
            spine.append(V((top.x, top.y, top.z + 0.05)) + d * (0.15 + horiz) + V((0, 0, vert)))
        for sgn in (-1, 1):
            prev_in = None
            prev_out = None
            for j in range(segs + 1):
                t = j / segs
                w = 0.75 * math.sin(PI * min(1.0, t * 1.08)) ** 0.7 * (1.0 if j % 2 == 0 else 0.62)
                vin = bm.verts.new(spine[j])
                p_out = spine[j] + side * (sgn * w) + V((0, 0, -0.30 * w)) + d * (0.12 * w)
                vout = bm.verts.new(p_out)
                if prev_in is not None:
                    f = bm.faces.new([prev_in, vin, vout, prev_out] if sgn > 0 else [prev_in, prev_out, vout, vin])
                    f.material_index = 3
                prev_in, prev_out = vin, vout
    crown = new_obj("crown", bm, coll, [m["bark"], m["bark"], m["nut"], m["frond"]], smooth_angle=None,
                    recalc=False)
    fa = lin("#4f7a24")
    fb = lin("#8a9a3a")
    fc = lin("#a08a4a")

    def crown_fn(co, nr, i):
        r = math.hypot(co.x - top.x, co.y - top.y)
        t = smooth01(r / 3.6)
        c = mix3(fa, fb, t)
        if co.z < top.z - 1.4:
            c = mix3(c, fc, 0.55)
        if r < 0.3:
            c = mix3(lin("#6e604c"), c, r / 0.3)
        return c
    vcol_attr(crown, crown_fn)
    me = crown.data
    me.normals_split_custom_set_from_vertices([(v.normal * 0.4 + (v.co - V((top.x, top.y, top.z - 0.8))).normalized() * 0.6).normalized()
                                               for v in me.vertices])
    marker("crown", top, coll)


# =============================================================================== hay bale

def build_hay_bale(coll):
    """Round straw bale, 1.2 m diameter x 1.2 m long, lying on its side (axis = Y)."""
    m = {"straw": vc_mat("straw", roughness=0.92, sheen=0.35)}
    Rb, Wb = 0.6, 1.2
    bm = bmesh.new()
    prof = [(0.0, -Wb / 2 + 0.01)]
    for k in range(1, 7):
        prof.append((Rb * k / 7.0, -Wb / 2 + (0.006 if k % 2 else -0.004)))
    prof += [(Rb - 0.03, -Wb / 2 + 0.005), (Rb - 0.005, -Wb / 2 + 0.03)]
    nr = 14
    for k in range(nr + 1):
        z = -Wb / 2 + 0.06 + (Wb - 0.12) * k / nr
        prof.append((Rb + (0.0 if k % 2 == 0 else -0.008), z))
    prof += [(Rb - 0.005, Wb / 2 - 0.03), (Rb - 0.03, Wb / 2 - 0.005)]
    for k in range(6, 0, -1):
        prof.append((Rb * k / 7.0, Wb / 2 - (0.006 if k % 2 else -0.004)))
    prof.append((0.0, Wb / 2 - 0.01))
    add_revolve(bm, prof, 40, mi=0)
    # sag: flatten the bottom
    for v in bm.verts:
        x, y, z = v.co
        r = math.hypot(x, y)
        a = math.atan2(y, x)
        k = 1.0 + 0.025 * fbm(V((math.cos(a) * 2, math.sin(a) * 2, z * 2)), 4)
        v.co.x *= k
        v.co.y *= k
    ob = new_obj("bale", bm, coll, [m["straw"]], smooth_angle=55.0)
    ob.data.transform(ROT_Z_TO_Y)
    me = ob.data
    for v in me.vertices:
        if v.co.z < -0.45:
            v.co.z = -0.45 - (v.co.z + 0.45) * 0.35
    me.transform(T(0, 0, 0.6 - (0.6 - 0.45) * 0.35 + 0.0))
    zmin = min(v.co.z for v in me.vertices)
    me.transform(T(0, 0, -zmin))
    me.update()
    sa = lin("#c8a052")
    sb = lin("#9c7634")
    sc = lin("#ddc27c")
    gr = lin("#8d8675")

    def fn(co, n, i):
        k = noise3(co.x * 9, co.y * 9, co.z * 9, 21)
        c = mix3(sb, sa, 0.55 + 0.45 * k)
        r = math.hypot(co.x, co.z - 0.6)
        if abs(co.y) > Wb / 2 - 0.035:
            ring = 0.5 + 0.5 * math.sin(r * 70.0 + 2.0 * k)
            c = mix3(c, sc if ring > 0.5 else sb, 0.45)
        top = smooth01((co.z - 0.9) / 0.35)
        c = mix3(c, gr, 0.35 * top)
        return c
    vcol_attr(ob, fn)


# =============================================================================== fence post

def build_fence_post(coll):
    m = {"wood": vc_mat("wood_weathered", roughness=0.85), "steel": mat("galvanised", "#b3b8bb", metallic=0.9, roughness=0.45)}
    bm = bmesh.new()
    sec = []
    for k in range(8):
        a = 2 * PI * k / 8
        r = 0.058 + 0.008 * hash01(k, 9)
        sec.append((r * math.cos(a), r * math.sin(a)))
    path = [V((0, 0, -0.05)), V((0.004, 0.002, 0.7)), V((0.0, 0.006, 1.38))]
    add_sweep(bm, path, sec, mi=0)
    # slanted top cut
    for v in bm.verts:
        if v.co.z > 1.3:
            v.co.z = 1.38 + 0.05 * (v.co.x / 0.06)
    post = new_obj("post", bm, coll, [m["wood"]], smooth_angle=50.0)
    wa = lin("#8b7f6c")
    wb = lin("#5e5445")
    wd = lin("#4a3f33")

    def fn(co, n, i):
        g = 0.5 + 0.5 * noise3(co.x * 30, co.y * 30, co.z * 3.0, 2)
        c = mix3(wb, wa, g)
        c = mix3(c, wd, 0.5 * smooth01(1 - co.z / 0.25))
        return c
    vcol_attr(post, fn)
    bm = bmesh.new()
    for k, z in enumerate((0.40, 0.80, 1.20)):
        add_torus(bm, 0.012, 0.0025, 8, 4, T(0.062, 0.0, z) @ ROT_Z_TO_Y, mi=0, arc=(0, PI))
        marker("wire_%d" % (k + 1), (0.0, 0.0, z), coll)
    st = new_obj("staples", bm, coll, [m["steel"]])
    join([post, st], "post")
    p = bpy.data.objects["post"]
    p.data.color_attributes.active_color = p.data.color_attributes["Col"]


# =============================================================================== water tank

def build_water_tank(coll):
    """Stainless water tank (Thai farm style) on a steel stand, blue PVC outlet pipe + valve."""
    m = {}
    m["ss"] = mat("stainless", "#c9cdd1", metallic=1.0, roughness=0.22)
    m["steel"] = mat("steel_frame", "#4a4f54", metallic=0.6, roughness=0.5)
    m["pvc"] = mat("pvc_blue", "#2a68b5", roughness=0.4, coat=0.3)
    m["concrete"] = mat("concrete", "#a39f96", roughness=0.92)
    m["red"] = mat("valve_red", "#c42218", roughness=0.4)
    m["black"] = mat("black_plastic", "#151617", roughness=0.55)
    SH = 0.75                                    # stand height
    TR_, TH = 0.52, 1.45                         # tank radius, cylinder height
    parts = []
    bm = bmesh.new()
    for sx in (-1, 1):
        for sy in (-1, 1):
            add_box_mm(bm, sx * 0.5 - 0.11, sx * 0.5 + 0.11, sy * 0.5 - 0.11, sy * 0.5 + 0.11, -0.05, 0.08, mi=1)
    pads = new_obj("pads", bm, coll, [m["steel"], m["concrete"]])
    bevel(pads, 0.015, 1)
    parts.append(pads)
    bm = bmesh.new()
    for sx in (-1, 1):
        for sy in (-1, 1):
            add_box_mm(bm, sx * 0.5 - 0.025, sx * 0.5 + 0.025, sy * 0.5 - 0.025, sy * 0.5 + 0.025, 0.08, SH, mi=0)
    for s in (-1, 1):
        add_box_mm(bm, -0.53, 0.53, s * 0.5 - 0.025, s * 0.5 + 0.025, SH - 0.05, SH, mi=0)
        add_box_mm(bm, s * 0.5 - 0.025, s * 0.5 + 0.025, -0.53, 0.53, SH - 0.05, SH, mi=0)
        add_cyl_between(bm, (-0.5, s * 0.5, 0.15), (0.5, s * 0.5, SH - 0.08), 0.012, 6, mi=0)
        add_cyl_between(bm, (s * 0.5, -0.5, 0.15), (s * 0.5, 0.5, SH - 0.08), 0.012, 6, mi=0)
    add_box_mm(bm, -0.5, 0.5, -0.025, 0.025, SH - 0.05, SH, mi=0)
    add_box_mm(bm, -0.025, 0.025, -0.5, 0.5, SH - 0.05, SH, mi=0)
    stand = new_obj("stand", bm, coll, [m["steel"]])
    bevel(stand, 0.004, 1)
    parts.append(stand)
    bm = bmesh.new()
    z0 = SH + 0.08
    prof = [(0.0, SH + 0.02), (0.30, SH + 0.03), (TR_ - 0.03, z0 - 0.03), (TR_, z0)]
    for k in range(4):
        zb = z0 + 0.15 + k * (TH - 0.3) / 3
        prof += [(TR_, zb - 0.03), (TR_ + 0.012, zb - 0.015), (TR_ + 0.012, zb + 0.015), (TR_, zb + 0.03)]
    zt = z0 + TH
    prof += [(TR_, zt), (TR_ - 0.03, zt + 0.04), (0.36, zt + 0.12), (0.2, zt + 0.18), (0.16, zt + 0.19)]
    prof += [(0.16, zt + 0.25), (0.165, zt + 0.26), (0.0, zt + 0.27)]
    add_revolve(bm, prof, 40, mi=0)
    tank = new_obj("tank", bm, coll, [m["ss"]], smooth_angle=35.0)
    parts.append(tank)
    bm = bmesh.new()
    pipe = [(0.30, 0.0, SH + 0.05), (0.30, 0.0, SH - 0.10), (0.62, 0.0, SH - 0.10), (0.62, 0.0, 0.12),
            (0.62, 0.30, 0.12), (0.62, 0.30, 0.0)]
    add_sweep(bm, fillet(pipe, 0.06, 3), circle2d(0.024, 10), mi=0)
    add_cyl_between(bm, (0.62, 0.0, 0.48), (0.62, 0.0, 0.58), 0.04, 12, mi=0)              # valve body
    add_cyl_between(bm, (0.62, 0.0, 0.53), (0.70, 0.0, 0.53), 0.01, 8, mi=2)
    add_box_mm(bm, 0.70, 0.72, -0.07, 0.07, 0.515, 0.545, mi=1)                          # red handle
    over = [(-TR_ - 0.01, 0.0, zt - 0.05), (-TR_ - 0.08, 0.0, zt - 0.05), (-TR_ - 0.08, 0.0, 0.25)]
    add_sweep(bm, fillet(over, 0.05, 3), circle2d(0.016, 8), mi=0)
    add_cyl_between(bm, (-0.20, 0.0, zt + 0.10), (-0.20, 0.0, zt + 0.30), 0.02, 8, mi=0)
    pipes = new_obj("pipes", bm, coll, [m["pvc"], m["red"], m["black"]])
    parts.append(pipes)
    join(parts, "body")
    marker("top", (0.0, 0.0, zt + 0.27), coll)


BUILDERS = {
    "anchor_pole": build_anchor_pole,
    "shed": build_shed,
    "tree_a": build_tree_a,
    "tree_b": build_tree_b,
    "hay_bale": build_hay_bale,
    "fence_post": build_fence_post,
    "water_tank": build_water_tank,
}

if __name__ == "__main__":
    bv.run(BUILDERS, os.path.join(PROJECT, "assets", "models"))
