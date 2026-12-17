"""build_vehicles.py - procedural vehicles for proximity-3d (tractor, tractor_orange, tractor_loader,
pickup, robot, and the construction machines backhoe_loader + wrecking_crane), exported as PXM v1
models to assets/models/<name>.js.

    blender.exe -b --factory-startup --python-exit-code 1 --python blender/build_vehicles.py -- \
        [--only tractor,pickup] [--out <dir>] [--preview <dir>] [--blend <dir>]

  --only     comma list of model names (default: all seven)
  --out      output folder for the model scripts (default: <proximity-3d>/assets/models)
  --preview  also render Eevee previews (3/4 front, side, 3/4 rear) of every model into <dir>
             (QA only: use a folder under $TEMP, never the project)
  --blend    also save <dir>/<name>.blend per model (QA only, $TEMP)

Conventions (MODEL-FORMAT.md): Blender Z up, metres, model FRONT = +X, left side = +Y, origin on the
ground at the footprint centre. Every model is built in a fresh empty scene, so material names are
the same in every model ("paint" is always the main body paint).

Moving parts and roles (see MODEL-FORMAT.md section 5):
  wheel_RL / wheel_RR / wheel_FL / wheel_FR   role "wheel wheel_<pos>", px_radius = tyre radius
  steer_FL / steer_FR                         role "steer_front_left|right" (empty at the wheel centre)
  steering_wheel                              role "steering_wheel", px_axis = column axis (three.js)
  beacon (+ beacon_light empty)               role "beacon" (lens with an emissive material)
  uwb_rx_<i> (+ uwb_led_<i>)                  role "uwb_receiver rx_<i>" (+ "rx_led rx_led_<i>")
  exhaust_outlet                              role "exhaust" (empty, smoke emitter)
  pendulum_pivot -> cable, load               tractor_loader, wrecking_crane (px_swing_min -3.14)
  fan_rotor, fan_led, status light            robot
  tool (px_tool a|b|c, px_axis, px_min/max)   backhoe_loader: hoe_boom (a) > hoe_knuckle (c) >
                                              hoe_dipper (b) > hoe_bucket (b); stabiliser_l/r (c)
Markers: rx_<i> and rx_fl / rx_fr / rx_rc (tractors), beacon, exhaust, hitch, hook, cam_seat, mist;
seat_hip / seat_foot (construction machines: seated operator hip joint and ankle point).
Receiver mounts follow proxsim (data meta.vehicles[].receivers): tractor (1.65, +-0.9), (-1.65, 0);
robot (0.3, 0) (+ one extra rear module); backhoe (2.71, +-1.075), (-2.71, 0); crane (5.65, +-1.2),
(-5.65, 0).
"""

import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True      # no __pycache__ inside the project
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import export_pxm  # noqa: E402
from pxm_helpers import mat, marker, parent_keep, set_role, srgb_to_linear  # noqa: E402

PROJECT = os.path.dirname(HERE)
PI = math.pi
V = Vector
EXPORT_OPTS = {"uvs": False, "verbose": True}


# =============================================================================== small math

def T(x=0.0, y=0.0, z=0.0):
    return Matrix.Translation((x, y, z))


def R(angle, axis):
    return Matrix.Rotation(angle, 4, axis)


def S(x, y=None, z=None):
    if y is None:
        y = z = x
    return Matrix.Diagonal((x, y, z, 1.0))


ROT_Z_TO_Y = R(-PI / 2, "X")     # local +Z -> +Y (wheel axles, lateral tubes)
ROT_Z_TO_X = R(PI / 2, "Y")      # local +Z -> +X


def frame_to(axis_vec):
    """Rotation matrix taking local +Z to the direction axis_vec."""
    a = V(axis_vec).normalized()
    q = V((0, 0, 1)).rotation_difference(a)
    return q.to_matrix().to_4x4()


def lerp(a, b, t):
    return a + (b - a) * t


def smooth01(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def hash01(*k):
    """Deterministic pseudo-random 0..1 from integers/floats (no random module state)."""
    h = 2166136261
    for v in k:
        h ^= int(v * 1000003) & 0xFFFFFFFF
        h = (h * 16777619) & 0xFFFFFFFF
    h ^= h >> 13
    h = (h * 1274126177) & 0xFFFFFFFF
    return (h & 0xFFFFFF) / float(0xFFFFFF)


# =============================================================================== bmesh primitives
# Every primitive adds geometry to an existing bmesh `bm`, transformed by matrix M, with material
# index mi. Objects are made with new_obj(); several primitives can share one bmesh / object.

def _faces_of(verts):
    fs = set()
    for v in verts:
        fs.update(v.link_faces)
    return fs


def _set_mi(faces, mi):
    for f in faces:
        f.material_index = mi


def add_box(bm, size, M=None, mi=0):
    r = bmesh.ops.create_cube(bm, size=1.0)
    vs = r["verts"]
    m = (M or Matrix()) @ S(size[0], size[1], size[2])
    bmesh.ops.transform(bm, matrix=m, verts=vs)
    _set_mi(_faces_of(vs), mi)
    return vs


def add_box_mm(bm, x0, x1, y0, y1, z0, z1, mi=0, M=None):
    """Axis-aligned box from min/max coordinates (then M)."""
    c = T((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    return add_box(bm, (abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)), (M or Matrix()) @ c, mi)


def add_cyl(bm, r, h, segs=24, M=None, mi=0, r2=None, caps=True):
    """Cylinder (or cone with r2) along local Z, centred on the origin (z -h/2..h/2)."""
    res = bmesh.ops.create_cone(bm, cap_ends=caps, cap_tris=False, segments=segs, radius1=r,
                                radius2=r if r2 is None else r2, depth=h)
    vs = res["verts"]
    bmesh.ops.transform(bm, matrix=(M or Matrix()), verts=vs)
    _set_mi(_faces_of(vs), mi)
    return vs


def add_cyl_between(bm, p0, p1, r, segs=16, mi=0, r2=None, caps=True):
    p0, p1 = V(p0), V(p1)
    d = p1 - p0
    M = T(*((p0 + p1) / 2)) @ frame_to(d)
    return add_cyl(bm, r, d.length, segs, M, mi, r2, caps)


def add_sphere(bm, r, M=None, mi=0, u=16, v=8):
    res = bmesh.ops.create_uvsphere(bm, u_segments=u, v_segments=v, radius=r)
    vs = res["verts"]
    bmesh.ops.transform(bm, matrix=(M or Matrix()), verts=vs)
    _set_mi(_faces_of(vs), mi)
    return vs


def add_ico(bm, r, subdiv=2, M=None, mi=0):
    res = bmesh.ops.create_icosphere(bm, subdivisions=subdiv, radius=r)
    vs = res["verts"]
    bmesh.ops.transform(bm, matrix=(M or Matrix()), verts=vs)
    _set_mi(_faces_of(vs), mi)
    return vs


def add_revolve(bm, prof, segs=32, M=None, mi=0, phase=0.0, cap0=False, cap1=False, mis=None,
                arc=None):
    """Lathe: prof = [(radius, z), ...] revolved about local Z. radius 0 = pole vertex.
    mis: optional per-profile-segment material index list (len(prof)-1).
    arc: (a0, a1) partial revolve in radians (open, segs steps), default full circle.
    Profile order: walk so the surface normal points outward when going bottom -> top on the
    outside (the caller recomputes normals for closed shells anyway)."""
    M = M or Matrix()
    full = arc is None
    n = segs if full else segs + 1
    rings = []
    allv = []
    for (r, z) in prof:
        if r < 1e-7:
            v = bm.verts.new(M @ V((0, 0, z)))
            rings.append([v] * n)
            allv.append(v)
        else:
            ring = []
            for i in range(n):
                if full:
                    a = phase + 2 * PI * i / segs
                else:
                    a = arc[0] + (arc[1] - arc[0]) * i / segs
                v = bm.verts.new(M @ V((r * math.cos(a), r * math.sin(a), z)))
                ring.append(v)
                allv.append(v)
            rings.append(ring)
    faces = []
    for k in range(len(rings) - 1):
        a, b = rings[k], rings[k + 1]
        kmi = mi if mis is None else mis[k]
        steps = segs if full else segs
        for i in range(steps):
            j = (i + 1) % n if full else i + 1
            quad = [a[i], a[j], b[j], b[i]]
            uniq = []
            for q in quad:
                if q not in uniq:
                    uniq.append(q)
            if len(uniq) < 3:
                continue
            try:
                f = bm.faces.new(uniq)
                f.material_index = kmi
                faces.append(f)
            except ValueError:
                pass
    if full:
        for k, cap in ((0, cap0), (len(rings) - 1, cap1)):
            if cap and prof[k][0] > 1e-7:
                try:
                    f = bm.faces.new(rings[k] if k else list(reversed(rings[k])))
                    f.material_index = mi if mis is None else mis[min(k, len(mis) - 1)]
                    faces.append(f)
                except ValueError:
                    pass
    return allv, faces


def fillet(points, radius, segs=4):
    """Round the inner corners of a polyline with arcs of `radius`."""
    pts = [V(p) for p in points]
    if len(pts) < 3 or radius <= 0:
        return pts
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        p, a, c = pts[i], pts[i - 1], pts[i + 1]
        d1 = (a - p)
        d2 = (c - p)
        l1, l2 = d1.length, d2.length
        d1.normalize()
        d2.normalize()
        cosang = max(-1.0, min(1.0, d1.dot(d2)))
        ang = math.acos(cosang)
        if ang < 1e-3 or abs(ang - PI) < 1e-3:
            out.append(p)
            continue
        td = radius / math.tan(ang / 2)
        td = min(td, l1 * 0.49, l2 * 0.49)
        r = td * math.tan(ang / 2)
        s = p + d1 * td
        e = p + d2 * td
        bis = (d1 + d2).normalized()
        ctr = p + bis * (r / math.sin(ang / 2))
        v0 = s - ctr
        v1 = e - ctr
        for k in range(segs + 1):
            t = k / segs
            q = v0.slerp(v1, t) if v0.length > 1e-9 else v0
            q = q.normalized() * r
            out.append(ctr + q)
    out.append(pts[-1])
    return out


def sweep_frames(path, up=(0, 0, 1)):
    n = len(path)
    Ts = []
    for i in range(n):
        if i == 0:
            t = path[1] - path[0]
        elif i == n - 1:
            t = path[-1] - path[-2]
        else:
            t = (path[i + 1] - path[i]).normalized() + (path[i] - path[i - 1]).normalized()
        Ts.append(t.normalized())
    upv = V(up)
    N0 = upv - upv.dot(Ts[0]) * Ts[0]
    if N0.length < 1e-6:
        alt = V((1, 0, 0)) if abs(Ts[0].x) < 0.9 else V((0, 1, 0))
        N0 = alt - alt.dot(Ts[0]) * Ts[0]
    Ns = [N0.normalized()]
    for i in range(1, n):
        q = Ts[i - 1].rotation_difference(Ts[i])
        nn = q @ Ns[i - 1]
        nn = nn - nn.dot(Ts[i]) * Ts[i]
        Ns.append(nn.normalized())
    Bs = [Ts[i].cross(Ns[i]) for i in range(n)]
    return Ts, Ns, Bs


def add_sweep(bm, path, section, mi=0, up=(0, 0, 1), caps=True, scales=None, closed_path=False):
    """Sweep a closed 2D section [(u, v)] along a 3D polyline (u along the frame normal, which
    starts as `up` projected, v along the binormal). scales: optional per-point section scale."""
    path = [V(p) for p in path]
    Ts, Ns, Bs = sweep_frames(path, up)
    rings = []
    for i, p in enumerate(path):
        s = 1.0 if scales is None else scales[i]
        ring = [bm.verts.new(p + Ns[i] * (u * s) + Bs[i] * (v * s)) for (u, v) in section]
        rings.append(ring)
    m = len(section)
    faces = []
    nseg = len(rings) if closed_path else len(rings) - 1
    for k in range(nseg):
        a, b = rings[k], rings[(k + 1) % len(rings)]
        for i in range(m):
            j = (i + 1) % m
            f = bm.faces.new([a[i], a[j], b[j], b[i]])
            f.material_index = mi
            faces.append(f)
    if caps and not closed_path:
        f0 = bm.faces.new(list(reversed(rings[0])))
        f1 = bm.faces.new(rings[-1])
        f0.material_index = f1.material_index = mi
        faces += [f0, f1]
    return [v for r in rings for v in r], faces


def circle2d(r, n=12, phase=0.0):
    return [(r * math.cos(phase + 2 * PI * i / n), r * math.sin(phase + 2 * PI * i / n)) for i in range(n)]


def rrect2d(w, h, r, seg=3):
    """Rounded rectangle centred on 0, counter-clockwise, w along u, h along v."""
    r = min(r, w / 2 - 1e-4, h / 2 - 1e-4)
    pts = []
    corners = [(w / 2 - r, h / 2 - r, 0), (-w / 2 + r, h / 2 - r, PI / 2), (-w / 2 + r, -h / 2 + r, PI),
               (w / 2 - r, -h / 2 + r, 3 * PI / 2)]
    for cx, cy, a0 in corners:
        for k in range(seg + 1):
            a = a0 + (PI / 2) * k / seg
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def add_prism(bm, poly, d0, d1, plane="XZ", mi=0, M=None):
    """Extrude a 2D polygon. plane "XZ": poly (x, z), extruded along Y from d0 to d1.
    "XY": poly (x, y) along Z. "YZ": poly (y, z) along X."""
    M = M or Matrix()

    def P(a, b, d):
        if plane == "XZ":
            return V((a, d, b))
        if plane == "XY":
            return V((a, b, d))
        return V((d, a, b))
    bot = [bm.verts.new(M @ P(a, b, d0)) for (a, b) in poly]
    top = [bm.verts.new(M @ P(a, b, d1)) for (a, b) in poly]
    faces = [bm.faces.new(bot), bm.faces.new(list(reversed(top)))]
    n = len(poly)
    for i in range(n):
        j = (i + 1) % n
        faces.append(bm.faces.new([bot[i], bot[j], top[j], top[i]]))
    _set_mi(faces, mi)
    bmesh.ops.recalc_face_normals(bm, faces=faces)
    return bot + top, faces


def add_torus(bm, R0, r0, segs=24, rsegs=8, M=None, mi=0, arc=None):
    """Torus around local Z (ring in the XY plane). arc=(a0, a1) for a partial ring (open)."""
    M = M or Matrix()
    full = arc is None
    n = segs if full else segs + 1
    rings = []
    for i in range(n):
        a = 2 * PI * i / segs if full else arc[0] + (arc[1] - arc[0]) * i / segs
        c, s = math.cos(a), math.sin(a)
        ring = []
        for k in range(rsegs):
            b = 2 * PI * k / rsegs
            rr = R0 + r0 * math.cos(b)
            ring.append(bm.verts.new(M @ V((rr * c, rr * s, r0 * math.sin(b)))))
        rings.append(ring)
    faces = []
    for i in range(segs if full else segs):
        a, b = rings[i], rings[(i + 1) % n]
        for k in range(rsegs):
            kk = (k + 1) % rsegs
            f = bm.faces.new([a[k], b[k], b[kk], a[kk]])
            f.material_index = mi
            faces.append(f)
    return [v for r in rings for v in r], faces


# =============================================================================== objects

def new_obj(name, bm, coll, mats, smooth_angle=35.0, recalc=True, smooth=True):
    if recalc:
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for m in mats:
        me.materials.append(m)
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    for p in me.polygons:
        p.use_smooth = smooth
    if smooth and smooth_angle is not None:
        me.set_sharp_from_angle(angle=math.radians(smooth_angle))
    return ob


def bevel(ob, width, segs=2, angle=35.0, limit="ANGLE", harden=True, name="bevel"):
    m = ob.modifiers.new(name, "BEVEL")
    m.width = width
    m.segments = segs
    m.limit_method = limit
    if limit == "ANGLE":
        m.angle_limit = math.radians(angle)
    m.harden_normals = harden
    m.use_clamp_overlap = True
    m.miter_outer = "MITER_ARC"
    return m


def set_bevel_weights(ob, pred):
    """Bevel weight 0..1 for every edge: pred(co_a, co_b) -> weight (or None for 0)."""
    me = ob.data
    bm = bmesh.new()
    bm.from_mesh(me)
    lay = bm.edges.layers.float.get("bevel_weight_edge") or bm.edges.layers.float.new("bevel_weight_edge")
    for e in bm.edges:
        w = pred(e.verts[0].co, e.verts[1].co)
        e[lay] = float(w or 0.0)
    bm.to_mesh(me)
    bm.free()


def empty(name, coll, loc=(0, 0, 0), rot=(0, 0, 0), size=0.1):
    e = bpy.data.objects.new(name, None)
    e.empty_display_type = "PLAIN_AXES"
    e.empty_display_size = size
    e.location = loc
    e.rotation_euler = rot
    coll.objects.link(e)
    return e


def apply_mods(ob):
    """Bake modifiers into the mesh (custom normals and attributes kept)."""
    if ob.type != "MESH" or not ob.modifiers:
        return ob
    dg = bpy.context.evaluated_depsgraph_get()
    ev = ob.evaluated_get(dg)
    me = bpy.data.meshes.new_from_object(ev, preserve_all_data_layers=True, depsgraph=dg)
    ob.modifiers.clear()
    old = ob.data
    ob.data = me
    if old.users == 0:
        bpy.data.meshes.remove(old)
    return ob


def join(objs, name):
    """Join mesh objects (modifiers applied first) into one object called name."""
    objs = [o for o in objs if o is not None and o.type == "MESH"]
    if not objs:
        return None
    for o in objs:
        apply_mods(o)
    bpy.context.view_layer.update()
    tgt = objs[0]
    if len(objs) > 1:
        with bpy.context.temp_override(active_object=tgt, object=tgt, selected_objects=objs,
                                       selected_editable_objects=objs):
            bpy.ops.object.join()
    tgt.name = name
    tgt.data.name = name
    return tgt


def vcol_attr(ob, fn, name="Col"):
    """Add a POINT colour attribute: fn(local_co Vector, normal Vector, index) -> (r, g, b) LINEAR."""
    me = ob.data
    if name in me.color_attributes:
        me.color_attributes.remove(me.color_attributes[name])
    a = me.color_attributes.new(name, "FLOAT_COLOR", "POINT")
    for i, v in enumerate(me.vertices):
        c = fn(v.co, v.normal, i)
        a.data[i].color = (c[0], c[1], c[2], 1.0)
    me.color_attributes.active_color = a
    try:
        me.color_attributes.render_color_index = me.color_attributes.active_color_index
    except Exception:
        pass
    return a


def vc_mat(name, roughness=0.6, metallic=0.0, sheen=0.0, side=None, attr="Col", coat=0.0):
    """Material whose Base Color comes from the colour attribute (exported as vertexColors)."""
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    m = bpy.data.materials.new(name)
    if m.node_tree is None:
        m.use_nodes = True
    nt = m.node_tree
    b = next(n for n in nt.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
    vc = nt.nodes.new("ShaderNodeVertexColor")
    vc.layer_name = attr
    nt.links.new(vc.outputs["Color"], b.inputs["Base Color"])
    b.inputs["Roughness"].default_value = roughness
    b.inputs["Metallic"].default_value = metallic
    b.inputs["Sheen Weight"].default_value = sheen
    b.inputs["Coat Weight"].default_value = coat
    if side:
        m["px_side"] = side
    return m


def lin(hexc):
    return srgb_to_linear(hexc)


def mix3(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))


# =============================================================================== shared parts

def build_uwb_module(coll, M_name, mats, loc, rot_z=0.0, idx=0, post=None):
    """A small UWB receiver module: white IP67 housing with a teal band, stub antenna, LED.
    loc = bottom centre of the housing. Returns (module_obj, led_obj, antenna_tip_world)."""
    bm = bmesh.new()
    add_box_mm(bm, -0.05, 0.05, -0.065, 0.065, 0.0, 0.05, mi=0)
    o = new_obj("uwb_rx_%d" % idx, bm, coll, [mats["uwb_white"]])
    bevel(o, 0.008, 2)
    bm = bmesh.new()
    add_box_mm(bm, -0.0515, 0.0515, -0.0665, 0.0665, 0.018, 0.026, mi=0)              # teal band
    add_cyl(bm, 0.009, 0.075, 10, T(-0.025, 0.0, 0.085), mi=1)                         # antenna
    add_sphere(bm, 0.011, T(-0.025, 0.0, 0.124), mi=1, u=10, v=5)
    add_cyl(bm, 0.012, 0.012, 10, T(-0.025, 0.0, 0.055), mi=1)                         # antenna base
    add_box_mm(bm, 0.0495, 0.0525, -0.035, 0.012, 0.031, 0.044, mi=2)                 # label plate
    band = new_obj("uwb_band_%d" % idx, bm, coll, [mats["uwb_teal"], mats["black_plastic"], mats["label_dark"]])
    band = join([o, band], "uwb_rx_%d" % idx)
    band.location = loc
    band.rotation_euler = (0, 0, rot_z)
    bm = bmesh.new()
    add_sphere(bm, 0.0065, T(0.0, 0.0, 0.0), mi=0, u=10, v=5)
    led = new_obj("uwb_led_%d" % idx, bm, coll, [mats["uwb_led"]])
    bpy.context.view_layer.update()
    led.location = band.matrix_world @ V((0.051, 0.045, 0.037))
    parent_keep(led, band)
    set_role(band, "uwb_receiver rx_%d" % idx)
    set_role(led, "rx_led rx_led_%d" % idx)
    tip = band.matrix_world @ V((-0.025, 0.0, 0.10))
    return band, led, tip


def materials_common(paint_hex, variant):
    """Material palette shared by the tractor variants."""
    m = {}
    m["paint"] = mat("paint", paint_hex, metallic=0.08, roughness=0.32, coat=0.85, coat_roughness=0.08)
    m["chassis"] = mat("chassis", "#2c2f32", metallic=0.35, roughness=0.55)
    m["engine"] = mat("engine_grey", "#3a3d40", metallic=0.4, roughness=0.5)
    m["rim"] = mat("rim_paint", "#c8c8c2" if variant != "orange" else "#3b3e41", metallic=0.25,
                   roughness=0.38, coat=0.4, coat_roughness=0.15)
    m["rops"] = mat("rops_black", "#1d1f21" if variant != "orange" else "#4a4d50", metallic=0.2,
                    roughness=0.42, coat=0.3, coat_roughness=0.2)
    m["steel"] = mat("steel", "#a4a9ae", metallic=1.0, roughness=0.32)
    m["chrome"] = mat("chrome", "#e6e8ea", metallic=1.0, roughness=0.08)
    m["black_plastic"] = mat("black_plastic", "#161718", roughness=0.55)
    m["exhaust_black"] = mat("exhaust_black", "#232120", metallic=0.55, roughness=0.62)
    m["dash"] = mat("dash_black", "#202224", roughness=0.6)
    m["seat"] = mat("seat_vinyl", "#1c1e20", roughness=0.5, sheen=0.25)
    m["mat"] = mat("rubber_mat", "#18191a", roughness=0.95)
    m["grille"] = mat("grille_dark", "#0e0f10", metallic=0.2, roughness=0.6)
    m["trim"] = mat("trim_dark", "#2a2d30", metallic=0.6, roughness=0.32)
    m["stripe"] = mat("stripe", "#f2f1ea" if variant != "orange" else "#1b1c1e", roughness=0.35, coat=0.6)
    m["lens"] = mat("lens_clear", "#e8f0f4", roughness=0.04, alpha=0.32, ior=1.5)
    m["lens_red"] = mat("lens_red", "#b0140e", roughness=0.18, emission="#ff2010", strength=0.15, coat=0.8)
    m["lens_amber"] = mat("lens_amber", "#e88a12", roughness=0.18, emission="#ff9a10", strength=0.15, coat=0.8)
    m["beacon"] = mat("beacon_lens", "#ffa31a", roughness=0.25, emission="#ff9500", strength=1.6, coat=0.5)
    m["hitch_yellow"] = mat("guard_yellow", "#e0a91c", metallic=0.1, roughness=0.4, coat=0.4)
    m["filter"] = mat("filter_white", "#d9d7cf", roughness=0.4)
    m["uwb_white"] = mat("uwb_white", "#eef1f3", roughness=0.38, coat=0.3)
    m["uwb_teal"] = mat("uwb_teal", "#0f9ea3", roughness=0.35, coat=0.3)
    m["uwb_led"] = mat("uwb_led", "#5ff4ff", roughness=0.2, emission="#29e6ff", strength=2.2)
    m["label_dark"] = mat("label_dark", "#22313a", roughness=0.3)
    m["canopy"] = mat("canopy", "#e7e5de", roughness=0.45, coat=0.4)
    m["tyre"] = vc_mat("tyre_rubber", roughness=0.86)
    m["straw"] = vc_mat("straw", roughness=0.9, sheen=0.3)
    m["sling"] = mat("sling", "#d8b21e", roughness=0.7, sheen=0.3)
    m["wire"] = mat("wire_rope", "#5d6166", metallic=0.9, roughness=0.45)
    m["gauge"] = mat("gauge_glass", "#0c1216", roughness=0.08, metallic=0.2)
    return m


# =============================================================================== tyres + rims

def tyre_colors(R_out, tread_band):
    rubber = lin("#151515")
    dust = lin("#4d4438")
    side_dust = lin("#29241f")

    def fn(co, n, i):
        r = math.sqrt(co.x * co.x + co.y * co.y)       # tyre built around local Z
        t = smooth01((r - (R_out - tread_band)) / tread_band)
        c = mix3(rubber, side_dust, 0.35 * smooth01((r - R_out * 0.55) / (R_out * 0.3)))
        c = mix3(c, dust, 0.75 * t)
        k = 0.9 + 0.2 * hash01(round(co.x * 37), round(co.y * 37), round(co.z * 37))
        return tuple(x * k for x in c)
    return fn


def build_ag_tyre(coll, mats, name, R=0.70, W=0.40, rim_r=0.31, lug_h=0.055, n_lugs=22, segs=72,
                  sweep_ang=0.30):
    """R-1 agricultural tyre around local Z (axle = Z here, rotated later), chevron lugs.
    Built for the LEFT side (outer face toward +Z local = +Y world after ROT_Z_TO_Y)."""
    bm = bmesh.new()
    h = W / 2
    base = R - lug_h
    prof = [
        (rim_r + 0.010, -h * 0.78),
        (rim_r + 0.045, -h * 0.93),
        (rim_r + 0.120, -h * 0.995),
        (0.5 * (rim_r + base) + 0.04, -h * 1.0),
        (base - 0.055, -h * 0.97),
        (base - 0.022, -h * 0.90),
        (base - 0.004, -h * 0.76),
        (base, -h * 0.45),
        (base + 0.004, 0.0),
        (base, h * 0.45),
        (base - 0.004, h * 0.76),
        (base - 0.022, h * 0.90),
        (base - 0.055, h * 0.97),
        (0.5 * (rim_r + base) + 0.04, h * 1.0),
        (rim_r + 0.120, h * 0.995),
        (rim_r + 0.045, h * 0.93),
        (rim_r + 0.010, h * 0.78),
    ]
    add_revolve(bm, prof, segs, mi=0)

    def carcass_r(zz):
        a = abs(zz)
        pts = [(abs(p[1]), p[0]) for p in prof[: len(prof) // 2 + 1]]
        pts.sort()
        for k in range(len(pts) - 1):
            z0, r0 = pts[k]
            z1, r1 = pts[k + 1]
            if z0 <= a <= z1:
                t = (a - z0) / max(z1 - z0, 1e-9)
                return r0 + (r1 - r0) * t
        return pts[-1][1]
    us = [0.0, 0.10, 0.30, 0.55, 0.80, 1.0]
    for side in (-1, 1):
        for k in range(n_lugs):
            th0 = 2 * PI * k / n_lugs + (PI / n_lugs if side > 0 else 0.0)
            secs = []
            for u in us:
                zz = side * (h * 1.0 - u * (h + 0.025))
                rb = carcass_r(zz) - 0.008
                rt = min(R, carcass_r(zz) + lug_h) if u > 0.05 else carcass_r(zz) + lug_h * 0.65
                th = th0 - sweep_ang * (u + 0.25 * u * (1 - u))
                wb = 0.060 / rb
                wt = 0.044 / rt
                quad = [(rb, th - wb / 2), (rb, th + wb / 2), (rt, th + wt / 2), (rt, th - wt / 2)]
                secs.append([bm.verts.new(V((r * math.cos(a), r * math.sin(a), zz))) for (r, a) in quad])
            for s in range(len(secs) - 1):
                a, b = secs[s], secs[s + 1]
                for i in range(4):
                    j = (i + 1) % 4
                    bm.faces.new([a[i], a[j], b[j], b[i]])
            bm.faces.new(list(reversed(secs[0])))
            bm.faces.new(secs[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    ob = new_obj(name, bm, coll, [mats["tyre"]], smooth_angle=38.0, recalc=False)
    vcol_attr(ob, tyre_colors(R, lug_h + 0.03))
    return ob


def build_rib_tyre(coll, mats, name, R=0.40, W=0.22, rim_r=0.205, segs=56, ribs=3):
    """Front F-2 tyre: circumferential ribs (local Z axle)."""
    bm = bmesh.new()
    h = W / 2
    g = 0.018      # groove depth
    prof = [(rim_r + 0.008, -h * 0.80), (rim_r + 0.03, -h * 0.95), (rim_r + 0.08, -h * 1.0),
            (R - 0.06, -h * 0.98), (R - 0.025, -h * 0.90), (R - 0.006, -h * 0.74)]
    # ribs across the tread: alternate top / groove
    n = ribs * 2 + 1
    xs = [-h * 0.74 + (h * 1.48) * (i / n) for i in range(n + 1)]
    for i in range(n):
        top = (i % 2 == 1)
        r = R if top else R - g
        prof.append((r, xs[i] + 0.004))
        prof.append((r, xs[i + 1] - 0.004))
    prof += [(R - 0.006, h * 0.74), (R - 0.025, h * 0.90), (R - 0.06, h * 0.98), (rim_r + 0.08, h * 1.0),
             (rim_r + 0.03, h * 0.95), (rim_r + 0.008, h * 0.80)]
    add_revolve(bm, prof, segs, mi=0)
    ob = new_obj(name, bm, coll, [mats["tyre"]], smooth_angle=40.0)
    vcol_attr(ob, tyre_colors(R, 0.04))
    return ob


def build_disc_rim(coll, mats, name, rim_r=0.31, W=0.36, disc_off=0.02, holes=8, nuts=8, segs=48,
                   hub_r=0.11, hole_r=0.035, hole_ring=None):
    """Steel disc rim around local Z (outer face toward +Z). rim_r = bead seat radius."""
    bm = bmesh.new()
    h = W / 2
    # barrel (single surface pair: outer + inner, flanges)
    prof = [
        (rim_r - 0.02, -h + 0.004), (rim_r + 0.022, -h), (rim_r + 0.028, -h + 0.012),
        (rim_r + 0.004, -h + 0.03), (rim_r, -h + 0.06), (rim_r - 0.05, -h + 0.10),
        (rim_r - 0.05, h - 0.10), (rim_r, h - 0.06), (rim_r + 0.004, h - 0.03), (rim_r + 0.028, h - 0.012),
        (rim_r + 0.022, h), (rim_r - 0.02, h - 0.004),
        (rim_r - 0.035, h - 0.06), (rim_r - 0.065, h - 0.10), (rim_r - 0.065, -h + 0.10), (rim_r - 0.035, -h + 0.06),
    ]
    add_revolve(bm, prof + [prof[0]], segs, mi=0)
    barrel = new_obj(name + "_barrel", bm, coll, [mats["rim"]], smooth_angle=50.0)
    # disc (closed solid, holes by boolean)
    bm = bmesh.new()
    dz = disc_off
    dprof = [(rim_r - 0.06, dz - 0.008), (hub_r + 0.05, dz - 0.008), (hub_r + 0.01, dz + 0.035),
             (hub_r - 0.012, dz + 0.04), (0.0, dz + 0.04)]
    dprof2 = [(0.0, dz + 0.052), (hub_r - 0.012, dz + 0.052), (hub_r + 0.016, dz + 0.046),
              (hub_r + 0.056, dz + 0.004), (rim_r - 0.06, dz + 0.004)]
    add_revolve(bm, dprof + dprof2 + [dprof[0]], segs, mi=0)
    disc = new_obj(name + "_disc", bm, coll, [mats["rim"]], smooth_angle=40.0)
    ring = hole_ring or (hub_r + rim_r - 0.06) / 2 + 0.01
    if holes:
        bm = bmesh.new()
        for k in range(holes):
            a = 2 * PI * (k + 0.5) / holes
            add_cyl(bm, hole_r, 0.2, 16, T(ring * math.cos(a), ring * math.sin(a), dz), mi=0)
        cut = new_obj(name + "_cut", bm, coll, [mats["rim"]], smooth_angle=None)
        cut.hide_render = True
        bo = disc.modifiers.new("holes", "BOOLEAN")
        bo.operation = "DIFFERENCE"
        bo.object = cut
        bo.solver = "EXACT"
        apply_mods(disc)
        bpy.data.objects.remove(cut, do_unlink=True)
        disc.data.set_sharp_from_angle(angle=math.radians(40))
    # hub: centre cap + nuts
    bm = bmesh.new()
    add_cyl(bm, hub_r * 0.55, 0.06, 20, T(0, 0, dz + 0.08), mi=0)
    add_cyl(bm, hub_r * 0.38, 0.03, 20, T(0, 0, dz + 0.12), mi=0)
    for k in range(nuts):
        a = 2 * PI * k / nuts
        rr = hub_r * 0.78
        add_cyl(bm, 0.013, 0.025, 6, T(rr * math.cos(a), rr * math.sin(a), dz + 0.064), mi=1)
    hub = new_obj(name + "_hub", bm, coll, [mats["rim"], mats["steel"]], smooth_angle=40.0)
    return [barrel, disc, hub]


def make_wheel(coll, mats, name, kind):
    """Returns a wheel object (mesh around its own origin, axle along world Y, outer side +Y)."""
    if kind == "rear":
        parts = [build_ag_tyre(coll, mats, name + "_tyre", R=0.70, W=0.40, rim_r=0.31)]
        parts += build_disc_rim(coll, mats, name + "_rim", rim_r=0.31, W=0.36, disc_off=0.0, holes=8,
                                nuts=8, hub_r=0.12)
    else:
        parts = [build_rib_tyre(coll, mats, name + "_tyre", R=0.40, W=0.22, rim_r=0.205)]
        parts += build_disc_rim(coll, mats, name + "_rim", rim_r=0.205, W=0.19, disc_off=0.01, holes=6,
                                nuts=6, hub_r=0.06, hole_r=0.018)
    ob = join(parts, name)
    ob.data.transform(ROT_Z_TO_Y)
    ob.data.update()
    me = ob.data
    if "Col" in me.color_attributes:
        me.color_attributes.active_color = me.color_attributes["Col"]
    return ob


def place_wheel_pair(coll, mesh_obj, name_l, name_r, x, y, z, role_l, role_r, radius):
    """Left wheel uses the mesh as built (outer face +Y); right wheel = mirrored linked duplicate."""
    wl = mesh_obj
    wl.name = name_l
    wl.location = (x, y, z)
    wr = bpy.data.objects.new(name_r, wl.data)
    coll.objects.link(wr)
    wr.location = (x, -y, z)
    wr.scale = (1, -1, 1)
    set_role(wl, role_l, radius=radius)
    set_role(wr, role_r, radius=radius)
    return wl, wr


# =============================================================================== tractor

TR = {
    "L": 3.5, "W": 1.9,
    "rw": (-0.80, 0.73, 0.70), "rR": 0.70,
    "fw": (1.05, 0.62, 0.40), "fR": 0.40,
    "rops_x": -1.28, "rops_y": 0.44, "rops_top": 2.40,
    "rx": [(1.65, 0.90), (1.65, -0.90), (-1.65, 0.0)],
}


def fender_bm(bm, side, mi, cx=-0.80, cz=0.70, r_in=0.80, phi0=38.0, phi1=178.0, y_in=0.50, y_out=0.955, segs=26):
    """Rear fender shell swept along an arc around the rear axle (side = +1 left, -1 right)."""
    sec = [(r_in + 0.016, y_in), (r_in + 0.016, y_out - 0.03), (r_in + 0.008, y_out - 0.004),
           (r_in - 0.012, y_out + 0.008), (r_in - 0.052, y_out + 0.010), (r_in - 0.058, y_out - 0.004),
           (r_in - 0.020, y_out - 0.012), (r_in, y_out - 0.03), (r_in, y_in)]
    rings = []
    for i in range(segs + 1):
        ph = math.radians(phi0 + (phi1 - phi0) * i / segs)
        c, s = math.cos(ph), math.sin(ph)
        rings.append([bm.verts.new(V((cx + rr * c, side * yy, cz + rr * s))) for (rr, yy) in sec])
    n = len(sec)
    fs = []
    for i in range(segs):
        a, b = rings[i], rings[i + 1]
        for k in range(n):
            j = (k + 1) % n
            fs.append(bm.faces.new([a[k], a[j], b[j], b[k]]))
    fs.append(bm.faces.new(rings[0]))
    fs.append(bm.faces.new(list(reversed(rings[-1]))))
    _set_mi(fs, mi)
    bmesh.ops.recalc_face_normals(bm, faces=fs)
    # inner plate (vertical, closes the fender toward the seat)
    pts = []
    for i in range(segs + 1):
        ph = math.radians(phi0 + (phi1 - phi0) * i / segs)
        pts.append((cx + r_in * math.cos(ph), cz + r_in * math.sin(ph)))
    zb = 0.74
    poly = pts + [(pts[-1][0], zb), (pts[0][0], zb)]
    y0, y1 = (y_in - 0.004, y_in + 0.014)
    if side < 0:
        y0, y1 = -y1, -y0
    add_prism(bm, poly, y0, y1, "XZ", mi=mi)


def build_tractor(coll, variant="green"):
    """variant: green | orange (sun canopy, dark rims) | loader (green + front loader + hanging load)."""
    paint_hex = {"green": "#2f7a2c", "orange": "#e2621b", "loader": "#2f7a2c"}[variant]
    M = materials_common(paint_hex, variant)
    rw, fw = TR["rw"], TR["fw"]
    body_parts = []
    glass_parts = []

    # ---------------------------------------------------------------- hood
    bm = bmesh.new()
    hood_prof = [(-0.02, 0.80), (1.66, 0.80), (1.58, 1.27), (1.44, 1.315), (0.60, 1.345), (-0.02, 1.37)]
    add_prism(bm, hood_prof, -0.34, 0.34, "XZ", mi=0)
    hood = new_obj("hood", bm, coll, [M["paint"]], smooth_angle=30.0)

    def hood_w(a, b):
        top = a.z > 1.25 and b.z > 1.25
        if top and abs(a.y) > 0.33 and abs(b.y) > 0.33 and abs(a.y - b.y) < 1e-4:
            return 1.0                                 # long top edges -> big round
        if top and abs(a.x - b.x) < 1e-4 and a.x > 1.5:
            return 0.45                                # front top edge
        return 0.0
    set_bevel_weights(hood, hood_w)
    bevel(hood, 0.11, 6, limit="WEIGHT", name="round")
    bevel(hood, 0.012, 2, angle=30)
    body_parts.append(hood)

    # grille / headlights on the leaning front face (local frame: u out, y, w up the face)
    lean = math.atan2(0.08, 0.47)
    F = T(1.66, 0, 0.80) @ R(-lean, "Y")
    bm = bmesh.new()
    add_box_mm(bm, -0.012, 0.004, -0.255, 0.255, 0.05, 0.33, mi=0, M=F)              # grille insert
    for k in range(6):
        w0 = 0.07 + 0.045 * k
        add_box_mm(bm, 0.0, 0.013, -0.25, 0.25, w0, w0 + 0.014, mi=1, M=F)           # slats
    add_box_mm(bm, 0.0, 0.016, -0.012, 0.012, 0.05, 0.33, mi=1, M=F)                # centre bar
    for s in (-1, 1):
        add_box_mm(bm, -0.004, 0.012, s * 0.095, s * 0.285, 0.345, 0.465, mi=2, M=F)  # lamp housing
        add_box_mm(bm, 0.004, 0.013, s * 0.105, s * 0.275, 0.355, 0.455, mi=3, M=F)  # reflector
    grille = new_obj("grille", bm, coll, [M["grille"], M["trim"], M["black_plastic"], M["chrome"]],
                     smooth_angle=30.0)
    bevel(grille, 0.003, 1, angle=40)
    body_parts.append(grille)
    bm = bmesh.new()
    for s in (-1, 1):
        add_box_mm(bm, 0.012, 0.019, s * 0.103, s * 0.277, 0.353, 0.457, mi=0, M=F)
    lenses = new_obj("head_lenses", bm, coll, [M["lens"]])
    bevel(lenses, 0.004, 2, angle=40)
    glass_parts.append(lenses)

    # hood side vents + stripe
    bm = bmesh.new()
    for s in (-1, 1):
        y_s = s * 0.341
        add_box_mm(bm, 1.04, 1.44, y_s - 0.002, y_s + 0.002, 0.90, 1.12, mi=0)
        for k in range(5):
            z0 = 0.915 + k * 0.042
            add_box_mm(bm, 1.05, 1.43, y_s - 0.006, y_s + 0.006, z0, z0 + 0.016, mi=1)
        add_box_mm(bm, 0.06, 1.42, y_s - 0.0015, y_s + 0.0015, 1.165, 1.19, mi=2)
        add_box_mm(bm, 0.06, 0.98, y_s - 0.0015, y_s + 0.0015, 1.145, 1.152, mi=2)
    vents = new_obj("hood_vents", bm, coll, [M["grille"], M["paint"], M["stripe"]], smooth_angle=30.0)
    bevel(vents, 0.0025, 1, angle=40)
    body_parts.append(vents)

    # ---------------------------------------------------------------- chassis, engine, axles
    bm = bmesh.new()
    add_box_mm(bm, 0.18, 1.26, -0.26, 0.26, 0.42, 0.80, mi=1)                 # engine block
    add_box_mm(bm, 1.18, 1.66, -0.22, 0.22, 0.30, 0.80, mi=0)                 # front bolster
    add_box_mm(bm, 1.60, 1.75, -0.30, 0.30, 0.28, 0.62, mi=0)                 # front weight / bumper
    for k in range(5):                                                         # suitcase weight seams
        yk = -0.24 + 0.12 * k
        add_box_mm(bm, 1.744, 1.752, yk - 0.004, yk + 0.004, 0.31, 0.59, mi=2)
    add_box_mm(bm, 0.98, 1.12, -0.46, 0.46, 0.32, 0.46, mi=0)                 # front axle beam
    add_cyl(bm, 0.065, 0.32, 16, T(1.05, 0, 0.44) @ ROT_Z_TO_X, mi=0)        # axle pivot
    add_cyl_between(bm, (0.15, 0, 0.36), (1.0, 0, 0.40), 0.032, 12, mi=3)   # front drive shaft
    add_box_mm(bm, -1.20, 0.24, -0.27, 0.27, 0.30, 0.72, mi=0)                # transmission
    add_cyl(bm, 0.30, 0.20, 24, T(0.16, 0, 0.58) @ ROT_Z_TO_X, mi=0)         # clutch housing
    for s in (-1, 1):
        add_cyl_between(bm, (rw[0], s * 0.25, rw[2]), (rw[0], s * 0.71, rw[2]), 0.10, 20, mi=0)
        add_cyl_between(bm, (rw[0], s * 0.27, rw[2]), (rw[0], s * 0.36, rw[2]), 0.17, 24, mi=0, r2=0.11)
        # oil filter / starter / alternator details
    add_cyl_between(bm, (0.70, 0.26, 0.56), (0.70, 0.36, 0.56), 0.045, 16, mi=4)
    add_cyl_between(bm, (0.34, -0.26, 0.50), (0.34, -0.31, 0.50), 0.05, 14, mi=3)
    add_cyl_between(bm, (0.30, -0.31, 0.50), (0.52, -0.31, 0.50), 0.038, 14, mi=0)
    add_cyl_between(bm, (1.10, -0.26, 0.70), (1.10, -0.33, 0.70), 0.06, 18, mi=3)
    add_cyl_between(bm, (0.50, 0.26, 0.70), (0.50, 0.33, 0.70), 0.03, 12, mi=1)
    add_cyl_between(bm, (0.50, 0.33, 0.70), (0.50, 0.33, 0.60), 0.035, 12, mi=4)
    # platform + steps
    add_box_mm(bm, -1.20, -0.10, -0.50, 0.50, 0.72, 0.76, mi=0)
    for s in (-1, 1):
        add_box_mm(bm, -0.08, 0.16, s * 0.50, s * 0.70, 0.40, 0.43, mi=0)
        for xh in (-0.06, 0.13):
            add_box_mm(bm, xh, xh + 0.03, s * 0.50, s * 0.52, 0.42, 0.74, mi=0)
    chassis = new_obj("chassis", bm, coll, [M["chassis"], M["engine"], M["black_plastic"], M["steel"], M["filter"]],
                      smooth_angle=35.0)
    bevel(chassis, 0.012, 2, angle=35)
    body_parts.append(chassis)
    bm = bmesh.new()
    add_box_mm(bm, -1.16, -0.14, -0.46, 0.46, 0.76, 0.772, mi=0)
    floor_mat = new_obj("floor_mat", bm, coll, [M["mat"]])
    body_parts.append(floor_mat)

    # ---------------------------------------------------------------- fenders
    bm = bmesh.new()
    for s in (-1, 1):
        fender_bm(bm, s, 0)
    fenders = new_obj("fenders", bm, coll, [M["paint"]], smooth_angle=40.0, recalc=False)
    bevel(fenders, 0.006, 1, angle=50)
    body_parts.append(fenders)
    bm = bmesh.new()
    cx, cz = rw[0], rw[2]
    for s in (-1, 1):
        for (ph, mi) in ((166.0, 0), (48.0, 1)):
            a = math.radians(ph)
            pr = 0.80 + 0.03
            P = V((cx + pr * math.cos(a), s * 0.86, cz + pr * math.sin(a)))
            add_box(bm, (0.10, 0.07, 0.03), T(*P) @ frame_to((math.cos(a), 0, math.sin(a))), mi)
        # grab handle on the fender top
        hp = []
        for ph in (62.0, 66.0, 84.0, 88.0):
            a = math.radians(ph)
            rr = 0.83 if ph in (62.0, 88.0) else 0.90
            hp.append((cx + rr * math.cos(a), s * 0.58, cz + rr * math.sin(a)))
        add_sweep(bm, fillet(hp, 0.03, 3), circle2d(0.012, 8), mi=2)
    flights = new_obj("fender_lights", bm, coll, [M["lens_red"], M["lens_amber"], M["black_plastic"]])
    bevel(flights, 0.006, 2, angle=40)
    body_parts.append(flights)

    # ---------------------------------------------------------------- console, steering, seat
    bm = bmesh.new()
    add_box_mm(bm, -0.18, 0.0, -0.25, 0.25, 0.76, 1.30, mi=0)
    add_prism(bm, [(-0.18, 1.29), (0.0, 1.29), (0.0, 1.405), (-0.06, 1.41)], -0.25, 0.25, "XZ", mi=0)
    col_a = V((-0.17, 0, 1.24))
    col_b = V((-0.36, 0, 1.455))
    add_cyl_between(bm, col_a, col_b, 0.032, 14, mi=0)
    add_cyl_between(bm, col_a - (col_b - col_a).normalized() * 0.02, col_a + (col_b - col_a).normalized() * 0.08,
                    0.06, 14, mi=0, r2=0.035)
    nrm = V((-0.735, 0, 0.678))
    for yy in (-0.09, 0.09):
        c = V((-0.12, yy, 1.35)) + nrm * 0.004
        add_cyl(bm, 0.045, 0.012, 20, T(*c) @ frame_to(nrm), mi=1)
    # levers (hand throttle, hydraulics)
    add_cyl_between(bm, (-0.05, -0.27, 1.20), (-0.12, -0.33, 1.36), 0.008, 8, mi=2)
    add_sphere(bm, 0.02, T(-0.12, -0.33, 1.37), mi=0, u=10, v=6)
    add_cyl_between(bm, (-0.70, -0.48, 1.05), (-0.76, -0.46, 1.25), 0.009, 8, mi=2)
    add_sphere(bm, 0.022, T(-0.76, -0.46, 1.265), mi=0, u=10, v=6)
    add_cyl_between(bm, (-0.82, -0.48, 1.05), (-0.88, -0.46, 1.22), 0.009, 8, mi=2)
    add_sphere(bm, 0.022, T(-0.88, -0.46, 1.235), mi=3, u=10, v=6)
    console = new_obj("console", bm, coll, [M["dash"], M["gauge"], M["steel"], M["lens_red"]])
    bevel(console, 0.012, 2, angle=35)
    body_parts.append(console)

    bm = bmesh.new()
    add_box_mm(bm, -1.02, -0.80, -0.16, 0.16, 0.77, 0.97, mi=1)
    seat_base = new_obj("seat_base", bm, coll, [M["seat"], M["chassis"]])
    bevel(seat_base, 0.01, 1)
    bm = bmesh.new()
    add_box_mm(bm, -1.10, -0.66, -0.25, 0.25, 0.96, 1.10, mi=0)
    add_box(bm, (0.09, 0.46, 0.45), T(-1.12, 0, 1.33) @ R(-0.21, "Y"), mi=0)
    seat = new_obj("seat", bm, coll, [M["seat"]])
    bevel(seat, 0.04, 3, angle=35)
    body_parts += [seat_base, seat]

    # steering wheel (separate node, turns with the steering)
    bm = bmesh.new()
    add_torus(bm, 0.19, 0.017, 36, 8, mi=0)
    add_cyl(bm, 0.042, 0.05, 16, T(0, 0, 0.0), mi=0)
    for k in range(3):
        a = PI / 2 + 2 * PI * k / 3
        p0 = V((0.03 * math.cos(a), 0.03 * math.sin(a), 0.0))
        p1 = V((0.18 * math.cos(a), 0.18 * math.sin(a), -0.018))
        add_sweep(bm, [p0, p1], rrect2d(0.012, 0.03, 0.005, 2), mi=0, up=(0, 0, 1))
    ka = math.radians(-35)
    add_cyl(bm, 0.013, 0.05, 10, T(0.19 * math.cos(ka), 0.19 * math.sin(ka), 0.03), mi=0)
    swheel = new_obj("steering_wheel", bm, coll, [M["black_plastic"]])
    d = (col_b - col_a).normalized()
    swheel.matrix_world = T(*(col_b + d * 0.012)) @ frame_to(d)
    set_role(swheel, "steering_wheel", axis=[round(d.x, 4), round(d.z, 4), round(-d.y, 4)], ratio=12.0)

    # ---------------------------------------------------------------- ROPS (+ canopy)
    rx, ry, rtop = TR["rops_x"], TR["rops_y"], TR["rops_top"]
    bm = bmesh.new()
    path = fillet([(rx, ry, 0.77), (rx, ry, rtop), (rx, -ry, rtop), (rx, -ry, 0.77)], 0.13, 5)
    add_sweep(bm, path, rrect2d(0.09, 0.07, 0.016, 2), mi=0, up=(1, 0, 0))
    for s in (-1, 1):
        add_box_mm(bm, rx - 0.075, rx + 0.075, s * ry - 0.06, s * ry + 0.06, 0.765, 0.79, mi=0)  # foot
        add_box_mm(bm, rx - 0.07, rx + 0.07, s * ry - 0.055, s * ry + 0.055, 1.58, 1.68, mi=0)    # hinge
        add_cyl_between(bm, (rx, s * (ry + 0.06), 1.63), (rx, s * (ry - 0.06), 1.63), 0.012, 8, mi=1)
        for zb in (1.60, 1.66):
            add_cyl_between(bm, (rx + 0.072, s * ry, zb), (rx + 0.085, s * ry, zb), 0.009, 6, mi=1)
    # work lights on the top bar (2 front, 1 rear) + rear sensor arm
    for yy in (-0.30, 0.30):
        add_box_mm(bm, rx + 0.045, rx + 0.11, yy - 0.055, yy + 0.055, rtop - 0.075, rtop - 0.005, mi=2)
    add_box_mm(bm, rx - 0.11, rx - 0.045, -0.35, -0.24, rtop - 0.075, rtop - 0.005, mi=2)
    add_box_mm(bm, -1.68, rx - 0.03, -0.02, 0.02, rtop - 0.02, rtop + 0.02, mi=0)            # rear rx arm
    add_box_mm(bm, rx - 0.12, rx - 0.04, -0.05, 0.05, rtop - 0.035, rtop + 0.035, mi=0)       # clamp
    if variant == "orange":
        # sun canopy on two rails
        for yy in (-0.42, 0.42):
            add_box_mm(bm, -1.55, -0.42, yy - 0.025, yy + 0.025, rtop + 0.035, rtop + 0.075, mi=0)
    rops = new_obj("rops", bm, coll, [M["rops"], M["steel"], M["black_plastic"]])
    bevel(rops, 0.006, 1, angle=40)
    body_parts.append(rops)
    bm = bmesh.new()
    for yy in (-0.30, 0.30):
        add_box_mm(bm, rx + 0.108, rx + 0.114, yy - 0.045, yy + 0.045, rtop - 0.068, rtop - 0.012, mi=0)
    add_box_mm(bm, rx - 0.114, rx - 0.108, -0.34, -0.25, rtop - 0.068, rtop - 0.012, mi=0)
    wl = new_obj("worklight_lenses", bm, coll, [M["lens"]])
    glass_parts.append(wl)
    if variant == "orange":
        bm = bmesh.new()
        add_box_mm(bm, -1.62, -0.30, -0.62, 0.62, rtop + 0.075, rtop + 0.125, mi=0)
        canopy = new_obj("canopy", bm, coll, [M["canopy"]])
        set_bevel_weights(canopy, lambda a, b: 1.0 if (a.z > rtop + 0.1 and b.z > rtop + 0.1) else 0.0)
        bevel(canopy, 0.035, 4, limit="WEIGHT", name="round")
        bevel(canopy, 0.006, 1, angle=40)
        body_parts.append(canopy)

    # ---------------------------------------------------------------- beacon (status light)
    if variant == "orange":
        bx, by, bz = -1.45, 0.40, rtop + 0.125
    else:
        bx, by, bz = rx, 0.30, rtop + 0.035
    bm = bmesh.new()
    add_box_mm(bm, bx - 0.06, bx + 0.06, by - 0.06, by + 0.06, bz, bz + 0.01, mi=0)
    add_cyl(bm, 0.058, 0.04, 24, T(bx, by, bz + 0.03), mi=0)
    bbase = new_obj("beacon_base", bm, coll, [M["black_plastic"]])
    bevel(bbase, 0.004, 1)
    body_parts.append(bbase)
    bm = bmesh.new()
    add_revolve(bm, [(0.0, 0.0), (0.050, 0.0), (0.050, 0.07), (0.046, 0.10), (0.034, 0.123),
                     (0.016, 0.134), (0.0, 0.137)], 28, mi=0)
    beacon = new_obj("beacon", bm, coll, [M["beacon"]], smooth_angle=50.0)
    beacon.location = (bx, by, bz + 0.05)
    set_role(beacon, "beacon")
    bl = empty("beacon_light", coll, (bx, by, bz + 0.12))
    set_role(bl, "beacon_light")
    parent_keep(bl, beacon)
    marker("beacon", (bx, by, bz + 0.12), coll)

    # ---------------------------------------------------------------- exhaust + air intake
    ex, ey = 0.30, -0.25
    bm = bmesh.new()
    add_cyl_between(bm, (ex, ey, 1.25), (ex, ey, 1.44), 0.032, 16, mi=0)
    add_revolve(bm, [(0.0, 1.42), (0.034, 1.42), (0.058, 1.46), (0.058, 1.76), (0.034, 1.80), (0.0, 1.80)],
                20, T(ex, ey, 0), mi=0)
    add_cyl_between(bm, (ex, ey, 1.79), (ex, ey, 2.01), 0.031, 16, mi=0)
    add_revolve(bm, [(0.072, 1.46), (0.072, 1.76), (0.067, 1.76), (0.067, 1.46), (0.072, 1.46)], 14, T(ex, ey, 0),
                mi=1, arc=(math.radians(-150), math.radians(30)))
    for k in range(6):
        zz = 1.49 + 0.045 * k
        add_revolve(bm, [(0.0735, zz), (0.0735, zz + 0.012), (0.0715, zz + 0.012), (0.0715, zz), (0.0735, zz)], 10,
                    T(ex, ey, 0), mi=2, arc=(math.radians(-130), math.radians(10)))
    # air intake (left)
    ax_, ay_ = 0.42, 0.24
    add_cyl_between(bm, (ax_, ay_, 1.25), (ax_, ay_, 1.58), 0.036, 16, mi=2)
    add_revolve(bm, [(0.0, 1.57), (0.05, 1.57), (0.062, 1.60), (0.062, 1.66), (0.05, 1.685), (0.0, 1.69)],
                20, T(ax_, ay_, 0), mi=2)
    stack = new_obj("exhaust_stack", bm, coll, [M["exhaust_black"], M["steel"], M["black_plastic"]], smooth_angle=45.0)
    body_parts.append(stack)
    eo = empty("exhaust_outlet", coll, (ex, ey, 2.015))
    set_role(eo, "exhaust")
    marker("exhaust", (ex, ey, 2.015), coll)

    # ---------------------------------------------------------------- 3-point hitch + PTO
    bm = bmesh.new()
    add_cyl_between(bm, (-1.06, -0.25, 1.02), (-1.06, 0.25, 1.02), 0.055, 16, mi=0)
    for s in (-1, 1):
        add_sweep(bm, [(-1.06, s * 0.21, 1.02), (-1.47, s * 0.24, 0.97)], rrect2d(0.06, 0.045, 0.01, 2), mi=0)
        add_cyl_between(bm, (-1.45, s * 0.25, 0.97), (-1.42, s * 0.34, 0.48), 0.016, 10, mi=1)
        add_sweep(bm, [(-0.96, s * 0.26, 0.46), (-1.72, s * 0.40, 0.42)], rrect2d(0.08, 0.03, 0.01, 2), mi=0)
        add_sphere(bm, 0.035, T(-1.72, s * 0.40, 0.42), mi=1, u=12, v=6)
    add_box_mm(bm, -1.24, -1.12, -0.07, 0.07, 0.92, 1.06, mi=0)
    add_cyl_between(bm, (-1.20, 0, 0.99), (-1.40, 0, 0.93), 0.028, 12, mi=1)
    add_cyl_between(bm, (-1.38, 0, 0.935), (-1.52, 0, 0.895), 0.038, 12, mi=1)
    add_cyl_between(bm, (-1.50, 0, 0.90), (-1.64, 0, 0.86), 0.026, 12, mi=1)
    add_box_mm(bm, -1.76, -1.10, -0.05, 0.05, 0.37, 0.42, mi=1)                  # drawbar
    add_cyl_between(bm, (-1.70, 0, 0.35), (-1.70, 0, 0.46), 0.015, 8, mi=1)
    add_cyl_between(bm, (-1.20, 0, 0.62), (-1.31, 0, 0.62), 0.019, 12, mi=1)       # PTO stub
    add_revolve(bm, [(0.0, 0.0), (0.06, 0.0), (0.10, 0.03), (0.12, 0.09), (0.12, 0.13), (0.114, 0.13),
                     (0.114, 0.09), (0.095, 0.036), (0.057, 0.006), (0.0, 0.006)], 16,
                T(-1.20, 0, 0.62) @ R(-PI / 2, "Y"), mi=2, arc=(-PI / 2, PI / 2))
    hitch = new_obj("hitch", bm, coll, [M["chassis"], M["steel"], M["hitch_yellow"]], smooth_angle=40.0)
    bevel(hitch, 0.005, 1, angle=40)
    body_parts.append(hitch)
    marker("hitch", (-1.75, 0, 0.42), coll)

    # ---------------------------------------------------------------- receiver mounts + modules
    bm = bmesh.new()
    add_box_mm(bm, 1.625, 1.675, -0.93, 0.93, 0.62, 0.668, mi=0)
    for s in (-1, 1):
        add_box_mm(bm, 1.63, 1.67, s * 0.90 - 0.02, s * 0.90 + 0.02, 0.668, 0.975, mi=0)
        add_box_mm(bm, 1.615, 1.685, s * 0.90 - 0.035, s * 0.90 + 0.035, 0.97, 0.98, mi=0)
        add_box_mm(bm, 1.615, 1.685, s * 0.28 - 0.04, s * 0.28 + 0.04, 0.61, 0.676, mi=0)
    add_box_mm(bm, -1.685, -1.615, -0.035, 0.035, rtop + 0.02, rtop + 0.03, mi=0)
    mounts = new_obj("rx_mounts", bm, coll, [M["steel"]])
    bevel(mounts, 0.004, 1, angle=40)
    body_parts.append(mounts)
    rx_heights = [0.98, 0.98, rtop + 0.03]
    rx_names = ["rx_fl", "rx_fr", "rx_rc"]
    for i, (mx, my) in enumerate(TR["rx"]):
        mod, led, tip = build_uwb_module(coll, None, M, (mx, my, rx_heights[i]),
                                         rot_z=(PI if i == 2 else 0.0), idx=i)
        c = V((mx, my, rx_heights[i] + 0.05))
        marker("rx_%d" % i, c, coll)
        marker(rx_names[i], c, coll)

    # ---------------------------------------------------------------- loader + hanging load
    if variant == "loader":
        build_loader(coll, M, body_parts)

    # ---------------------------------------------------------------- wheels
    rear = make_wheel(coll, M, "wheel_RL", "rear")
    place_wheel_pair(coll, rear, "wheel_RL", "wheel_RR", rw[0], rw[1], rw[2],
                     "wheel wheel_rear_left", "wheel wheel_rear_right", TR["rR"])
    front = make_wheel(coll, M, "wheel_FL", "front")
    fl, fr = place_wheel_pair(coll, front, "wheel_FL", "wheel_FR", fw[0], fw[1], fw[2],
                              "wheel wheel_front_left", "wheel wheel_front_right", TR["fR"])
    for (wobj, s, role) in ((fl, 1, "steer_front_left"), (fr, -1, "steer_front_right")):
        st = empty("steer_" + wobj.name[-2:], coll, (fw[0], s * fw[1], fw[2]))
        set_role(st, role)
        # knuckle + hub carrier (turns with the wheel, does not spin)
        bm = bmesh.new()
        add_cyl(bm, 0.05, 0.20, 14, T(fw[0], s * 0.47, fw[2] + 0.02), mi=0)
        add_cyl_between(bm, (fw[0], s * 0.47, fw[2]), (fw[0], s * 0.55, fw[2]), 0.065, 16, mi=0)
        add_box_mm(bm, fw[0] - 0.16, fw[0] - 0.02, s * 0.45 - 0.02, s * 0.45 + 0.02, fw[2] - 0.03, fw[2] + 0.01, mi=0)
        kn = new_obj("knuckle_" + wobj.name[-2:], bm, coll, [M["chassis"]])
        bevel(kn, 0.006, 1)
        apply_mods(kn)
        parent_keep(kn, st)
        parent_keep(wobj, st)

    # ---------------------------------------------------------------- finalize
    body = join(body_parts, "body")
    glass = join(glass_parts, "glass")
    set_role(glass, "glass")
    marker("cam_seat", (-0.90, 0.0, 1.88), coll)
    return {"body": body}


def build_loader(coll, M, body_parts):
    """Front loader with raised arms, jib, and a hanging straw bale on a wire rope."""
    bm = bmesh.new()
    for s in (-1, 1):
        y0 = s * 0.40
        y1 = s * 0.46
        tower = [(0.12, 0.44), (0.66, 0.44), (0.56, 1.30), (0.46, 1.58), (0.30, 1.58), (0.22, 1.20)]
        add_prism(bm, tower, min(y0, y1), max(y0, y1), "XZ", mi=0)
        add_box_mm(bm, 0.20, 0.58, min(s * 0.26, s * 0.40), max(s * 0.26, s * 0.40), 0.46, 0.66, mi=0)
        # arm: pivot -> knee -> tip
        arm = fillet([(0.38, s * 0.47, 1.50), (1.12, s * 0.47, 2.40), (2.08, s * 0.47, 2.80)], 0.22, 6)
        add_sweep(bm, arm, rrect2d(0.15, 0.075, 0.02, 2), mi=0, up=(0, 0, 1))
        add_cyl_between(bm, (0.38, s * 0.39, 1.50), (0.38, s * 0.53, 1.50), 0.032, 12, mi=2)
        add_cyl_between(bm, (2.08, s * 0.39, 2.80), (2.08, s * 0.53, 2.80), 0.028, 12, mi=2)
        # lift cylinder (barrel + rod)
        p0 = V((0.56, s * 0.47, 0.82))
        p1 = V((1.02, s * 0.47, 2.18))
        mid = p0.lerp(p1, 0.58)
        add_cyl_between(bm, p0, mid, 0.042, 14, mi=1)
        add_cyl_between(bm, mid, p1, 0.024, 12, mi=3)
        # tilt cylinder
        q0 = V((1.42, s * 0.47, 2.62))
        q1 = V((2.07, s * 0.47, 3.07))
        qm = q0.lerp(q1, 0.55)
        add_cyl_between(bm, q0, qm, 0.036, 12, mi=1)
        add_cyl_between(bm, qm, q1, 0.021, 12, mi=3)
        # hydraulic hose along the arm
        hose = [(0.50, s * 0.52, 1.40), (1.10, s * 0.52, 2.30), (1.70, s * 0.52, 2.62), (2.02, s * 0.50, 2.95)]
        add_sweep(bm, fillet(hose, 0.2, 4), circle2d(0.011, 8), mi=2)
    # crossmember
    add_cyl_between(bm, (1.68, -0.47, 2.64), (1.68, 0.47, 2.64), 0.05, 16, mi=0)
    # quick-attach frame + jib
    add_box_mm(bm, 2.08, 2.15, -0.52, 0.52, 2.70, 2.76, mi=0)
    add_box_mm(bm, 2.08, 2.15, -0.52, 0.52, 3.04, 3.10, mi=0)
    for yy in (-0.47, 0.0, 0.47):
        add_box_mm(bm, 2.08, 2.15, yy - 0.04, yy + 0.04, 2.70, 3.10, mi=0)
    add_sweep(bm, [(2.12, 0, 2.92), (2.60, 0, 3.24)], rrect2d(0.09, 0.09, 0.012, 2), mi=0, up=(0, 0, 1))
    add_prism(bm, [(2.12, 2.80), (2.40, 3.02), (2.12, 3.04)], -0.012, 0.012, "XZ", mi=0)
    add_box_mm(bm, 2.46, 2.54, -0.04, 0.04, 3.17, 3.21, mi=0)                        # clevis plate
    for s in (-1, 1):
        add_box_mm(bm, 2.47, 2.53, s * 0.022 - 0.006, s * 0.022 + 0.006, 3.13, 3.18, mi=0)
    add_cyl_between(bm, (2.50, -0.035, 3.15), (2.50, 0.035, 3.15), 0.011, 10, mi=2)
    loader = new_obj("loader", bm, coll, [M["paint"], M["chassis"], M["black_plastic"], M["chrome"]],
                     smooth_angle=40.0)
    bevel(loader, 0.008, 2, angle=40)
    body_parts.append(loader)

    # pendulum: pivot at the jib tip (proxsim pivot_x 2.5, cable L 2.5 to the load centre)
    PZ = 3.15
    L = 2.5
    piv = empty("pendulum_pivot", coll, (2.50, 0, PZ))
    set_role(piv, "pendulum_pivot", L=L)
    marker("hook", (2.50, 0, PZ), coll)
    attach = 0.63                      # load centre -> cable end
    cable_len = L - attach
    bm = bmesh.new()
    add_torus(bm, 0.022, 0.007, 16, 6, T(2.50, 0, PZ - 0.02) @ ROT_Z_TO_X, mi=1)           # shackle
    add_cyl_between(bm, (2.50, 0, PZ - 0.04), (2.50, 0, PZ - cable_len), 0.009, 8, mi=0)
    cable = new_obj("cable", bm, coll, [M["wire"], M["steel"]])
    parent_keep(cable, piv)
    set_role(cable, "cable", length=round(cable_len, 4))
    # load: hook block + 2 slings + round straw bale (axis lateral)
    lz = PZ - L
    bm = bmesh.new()
    hz = lz + attach
    add_cyl(bm, 0.035, 0.06, 14, T(2.50, 0, hz - 0.03), mi=1)                         # swivel
    add_torus(bm, 0.045, 0.014, 18, 8, T(2.50, 0, hz - 0.11) @ ROT_Z_TO_Y, mi=1,
              arc=(math.radians(-250), math.radians(70)))                                # hook
    rr = 0.305
    d = (hz - 0.11) - lz
    alpha = math.acos(rr / d)
    for yy in (-0.17, 0.17):
        # hook -> right tangent point -> around the bottom of the bale -> left tangent -> hook
        a0 = PI / 2 - alpha
        arc_pts = []
        n = 18
        start = a0
        end = a0 - (2 * PI - 2 * alpha)
        for k in range(n + 1):
            a = start + (end - start) * k / n
            arc_pts.append(V((2.50 + rr * math.cos(a), yy, lz + rr * math.sin(a))))
        path = [V((2.50, yy * 0.3, hz - 0.12))] + arc_pts + [V((2.50, yy * 0.3, hz - 0.12))]
        add_sweep(bm, path, rrect2d(0.006, 0.05, 0.002, 1), mi=2, up=(1, 0, 0), caps=True)
    hookparts = new_obj("load_rigging", bm, coll, [M["steel"], M["hitch_yellow"], M["sling"]], smooth_angle=50.0)
    # bale
    bm = bmesh.new()
    prof = [(0.0, -0.30), (0.20, -0.30), (0.27, -0.295), (0.295, -0.28)]
    nrid = 9
    for k in range(nrid + 1):
        z = -0.26 + 0.52 * k / nrid
        prof.append((0.30 if k % 2 == 0 else 0.292, z))
    prof += [(0.295, 0.28), (0.27, 0.295), (0.20, 0.30), (0.0, 0.30)]
    add_revolve(bm, prof, 36, mi=0)
    bale = new_obj("bale", bm, coll, [M["straw"]], smooth_angle=60.0)
    straw_a = lin("#c9a253")
    straw_b = lin("#a07a35")
    straw_c = lin("#dcc07a")

    def straw_fn(co, n, i):
        r = math.sqrt(co.x * co.x + co.y * co.y)
        ring = 0.5 + 0.5 * math.sin(r * 90.0)
        k = hash01(round(co.x * 41), round(co.y * 41), round(co.z * 41))
        c = mix3(straw_b, straw_a, 0.55 + 0.45 * k)
        if abs(co.z) > 0.29:
            c = mix3(c, straw_c if ring > 0.5 else straw_b, 0.35)
        return c
    vcol_attr(bale, straw_fn)
    bale.data.transform(ROT_Z_TO_Y)
    bale.location = (2.50, 0, lz)
    apply_mods(hookparts)
    load = join([bale, hookparts], "load")
    # origin at the load centre
    bpy.context.view_layer.update()
    mw = load.matrix_world.copy()
    off = V((2.50, 0, lz)) - mw.translation
    load.data.transform(T(*(-off)))
    load.location = mw.translation + off
    set_role(load, "load", attach=attach, radius=0.30)
    if "Col" in load.data.color_attributes:
        load.data.color_attributes.active_color = load.data.color_attributes["Col"]
    parent_keep(load, piv)


# =============================================================================== robot

def build_robot(coll):
    m = {}
    m["shell"] = mat("paint", "#eef0ee", roughness=0.35, coat=0.6, coat_roughness=0.12)
    m["teal"] = mat("robot_teal", "#0f9ea3", roughness=0.35, coat=0.4)
    m["alu"] = mat("aluminium", "#b9bdc1", metallic=1.0, roughness=0.3)
    m["dark"] = mat("dark_grey", "#2a2d30", metallic=0.3, roughness=0.5)
    m["black"] = mat("black_plastic", "#141516", roughness=0.55)
    m["rubber"] = mat("rubber", "#141414", roughness=0.85)
    m["tyre"] = vc_mat("tyre_rubber", roughness=0.86)
    m["hub"] = mat("hub_yellow", "#f2b71f", roughness=0.4, coat=0.3)
    m["red"] = mat("estop_red", "#d01a12", roughness=0.35, coat=0.5)
    m["yellow"] = mat("estop_yellow", "#f2c21a", roughness=0.45)
    m["screen"] = mat("screen", "#0a1318", roughness=0.1, emission="#14394a", strength=0.6)
    m["water"] = mat("tank_blue", "#5aa8d8", roughness=0.15, alpha=0.55)
    m["status"] = mat("beacon_lens", "#7dff9a", roughness=0.25, emission="#22ff55", strength=2.0)
    m["fanled"] = mat("fan_led", "#9ff6ff", roughness=0.25, emission="#29e6ff", strength=0.0)
    m["blade"] = mat("fan_blade", "#d9dde0", roughness=0.35, coat=0.3)
    m["brass"] = mat("brass", "#c49a3a", metallic=1.0, roughness=0.3)
    m["globe"] = mat("globe_black", "#0d0d0d", roughness=0.25, coat=0.4)
    m["uwb_white"] = mat("uwb_white", "#eef1f3", roughness=0.38, coat=0.3)
    m["uwb_teal"] = mat("uwb_teal", "#0f9ea3", roughness=0.35, coat=0.3)
    m["uwb_led"] = mat("uwb_led", "#5ff4ff", roughness=0.2, emission="#29e6ff", strength=2.2)
    m["label_dark"] = mat("label_dark", "#22313a", roughness=0.3)
    m["black_plastic"] = m["black"]
    m["steel"] = mat("steel", "#a4a9ae", metallic=1.0, roughness=0.32)
    parts = []
    # chassis frame + motors
    bm = bmesh.new()
    add_box_mm(bm, -0.27, 0.27, -0.16, 0.16, 0.10, 0.165, mi=0)
    for sx in (-1, 1):
        for sy in (-1, 1):
            add_cyl_between(bm, (sx * 0.20, sy * 0.10, 0.10), (sx * 0.20, sy * 0.175, 0.10), 0.032, 14, mi=1)
    frame = new_obj("frame", bm, coll, [m["alu"], m["dark"]])
    bevel(frame, 0.006, 1)
    parts.append(frame)
    # body shell (battery box) with bumpers
    bm = bmesh.new()
    add_box_mm(bm, -0.28, 0.28, -0.165, 0.165, 0.16, 0.42, mi=0)
    shell = new_obj("shell", bm, coll, [m["shell"]])
    set_bevel_weights(shell, lambda a, b: 1.0 if (a.z > 0.41 and b.z > 0.41) or (abs(a.x - b.x) < 1e-4 and abs(a.y - b.y) < 1e-4) else 0.0)
    bevel(shell, 0.045, 4, limit="WEIGHT", name="round")
    bevel(shell, 0.008, 2, angle=35)
    parts.append(shell)
    bm = bmesh.new()
    for sx in (-1, 1):
        add_box_mm(bm, sx * 0.30 - 0.025, sx * 0.30 + 0.025, -0.15, 0.15, 0.17, 0.23, mi=0)
    for sy in (-1, 1):                                                          # teal side bands
        add_box_mm(bm, -0.24, 0.24, sy * 0.166 - 0.002, sy * 0.166 + 0.002, 0.30, 0.325, mi=1)
        for k in range(6):                                                      # vents
            add_box_mm(bm, -0.20 + 0.03 * k, -0.20 + 0.03 * k + 0.012, sy * 0.166 - 0.003, sy * 0.166 + 0.003,
                       0.20, 0.28, mi=2)
    bump = new_obj("bumpers", bm, coll, [m["rubber"], m["teal"], m["black"]])
    bevel(bump, 0.01, 2)
    parts.append(bump)
    # top deck: water tank, screen, e-stop, mast
    bm = bmesh.new()
    add_box_mm(bm, -0.25, -0.06, -0.14, 0.14, 0.42, 0.56, mi=0)                 # water tank
    tank = new_obj("tank", bm, coll, [m["water"]])
    bevel(tank, 0.03, 3)
    parts.append(tank)
    bm = bmesh.new()
    add_cyl(bm, 0.03, 0.03, 12, T(-0.11, 0.075, 0.575), mi=1)                    # tank cap
    add_box(bm, (0.10, 0.16, 0.012), T(0.18, 0.0, 0.445) @ R(-0.5, "Y"), mi=2)   # screen bezel
    add_cyl(bm, 0.03, 0.03, 16, T(0.06, -0.12, 0.425), mi=3)                     # e-stop base
    add_revolve(bm, [(0.0, 0.0), (0.028, 0.0), (0.032, 0.012), (0.03, 0.024), (0.0, 0.03)], 16,
                T(0.06, -0.12, 0.44), mi=4)                                      # e-stop mushroom
    add_box_mm(bm, -0.035, 0.005, -0.02, 0.02, 0.42, 0.80, mi=5)                 # mast
    add_box_mm(bm, -0.06, 0.03, -0.045, 0.045, 0.415, 0.44, mi=5)                # mast foot
    # fan yoke
    add_sweep(bm, fillet([(-0.015, -0.20, 0.86), (-0.015, -0.20, 0.79), (-0.015, 0.20, 0.79), (-0.015, 0.20, 0.86)],
                         0.04, 4), rrect2d(0.025, 0.03, 0.006, 2), mi=5, up=(1, 0, 0))
    # sensor post above the fan: radiation shield + globe thermometer
    add_box_mm(bm, -0.028, -0.008, -0.01, 0.01, 1.03, 1.09, mi=5)
    for k in range(5):
        add_cyl(bm, 0.045 - 0.002 * k, 0.008, 16, T(-0.018, 0.0, 1.035 + 0.012 * k), mi=6)
    add_cyl_between(bm, (-0.018, 0.0, 1.06), (-0.018, 0.08, 1.06), 0.005, 8, mi=5)
    add_sphere(bm, 0.025, T(-0.018, 0.105, 1.06), mi=7, u=14, v=8)
    add_cyl(bm, 0.02, 0.012, 12, T(-0.018, 0.0, 1.10), mi=1)                     # status light base
    deck = new_obj("deck", bm, coll, [m["shell"], m["black"], m["screen"], m["yellow"], m["red"], m["alu"],
                                      m["shell"], m["globe"]], smooth_angle=40.0)
    bevel(deck, 0.004, 1, angle=40)
    parts.append(deck)
    # SafeDor name plate (own product; text geometry)
    for sy in (-1, 1):
        cu = bpy.data.curves.new("safedor_txt", "FONT")
        cu.body = "SafeDor"
        cu.size = 0.055
        cu.extrude = 0.0015
        cu.align_x = "CENTER"
        cu.align_y = "CENTER"
        tx = bpy.data.objects.new("safedor_%d" % (sy + 1), cu)
        coll.objects.link(tx)
        tx.data.materials.append(m["teal"])
        tx.location = (0.0, sy * 0.1675, 0.345)
        tx.rotation_euler = (PI / 2, 0, 0 if sy < 0 else PI)
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        me = bpy.data.meshes.new_from_object(tx.evaluated_get(dg), depsgraph=dg)
        to = bpy.data.objects.new("safedor_m%d" % (sy + 1), me)
        coll.objects.link(to)
        to.matrix_world = tx.matrix_world
        bpy.data.objects.remove(tx, do_unlink=True)
        parts.append(to)
    # fan: housing ring + guards (static), rotor (spins), mist ring
    FX, FZ, FR = 0.0, 0.86, 0.165
    FM = T(FX, 0, FZ) @ ROT_Z_TO_X
    bm = bmesh.new()
    add_revolve(bm, [(FR - 0.004, -0.045), (FR + 0.012, -0.05), (FR + 0.016, -0.03), (FR + 0.016, 0.03),
                     (FR + 0.012, 0.05), (FR - 0.004, 0.045), (FR - 0.004, -0.045)], 40, FM, mi=0)
    for gx in (-0.05, 0.05):
        for rr in (0.04, 0.085, 0.13):
            add_torus(bm, rr, 0.0035, 32, 5, T(FX + gx, 0, FZ) @ ROT_Z_TO_X, mi=1)
        for k in range(12):
            a = 2 * PI * k / 12
            add_cyl_between(bm, (FX + gx, 0.02 * math.cos(a), FZ + 0.02 * math.sin(a)),
                            (FX + gx, (FR + 0.002) * math.cos(a), FZ + (FR + 0.002) * math.sin(a)), 0.003, 5, mi=1)
        add_cyl(bm, 0.022, 0.012, 14, T(FX + gx, 0, FZ) @ ROT_Z_TO_X, mi=1)
    add_cyl_between(bm, (FX - 0.05, 0, FZ), (FX - 0.13, 0, FZ), 0.045, 18, mi=2)     # motor
    for k in range(6):                                                                 # mist nozzles
        a = 2 * PI * (k + 0.5) / 6
        p = V((FX + 0.055, FR * 0.98 * math.cos(a), FZ + FR * 0.98 * math.sin(a)))
        add_cyl_between(bm, p - V((0.012, 0, 0)), p + V((0.018, 0, 0)), 0.006, 8, mi=3)
    fanframe = new_obj("fan_frame", bm, coll, [m["shell"], m["alu"], m["dark"], m["brass"]], smooth_angle=45.0)
    parts.append(fanframe)
    bm = bmesh.new()
    add_torus(bm, FR + 0.006, 0.006, 40, 6, T(FX + 0.051, 0, FZ) @ ROT_Z_TO_X, mi=0)
    fan_led = new_obj("fan_led", bm, coll, [m["fanled"]])
    set_role(fan_led, "fan_led")
    # rotor: hub + 5 twisted blades, around local X
    bm = bmesh.new()
    add_revolve(bm, [(0.0, -0.02), (0.03, -0.02), (0.034, 0.0), (0.028, 0.02), (0.0, 0.03)], 20, ROT_Z_TO_X, mi=1)
    for k in range(5):
        a0 = 2 * PI * k / 5
        secs = []
        for j, rr in enumerate((0.028, 0.07, 0.11, 0.145)):
            chord = 0.05 + 0.03 * (rr / 0.145)
            twist = math.radians(38 - 18 * (rr / 0.145))
            half = chord / (2 * rr)
            sec = []
            for (da, dx) in ((-half, -math.sin(twist) * chord / 2), (half, math.sin(twist) * chord / 2)):
                aa = a0 + da
                sec.append(V((dx, rr * math.cos(aa), rr * math.sin(aa))))
            secs.append(sec)
        vs = []
        for sec in secs:
            vs.append([bm.verts.new(p) for p in sec])
        for j in range(len(vs) - 1):
            f = bm.faces.new([vs[j][0], vs[j][1], vs[j + 1][1], vs[j + 1][0]])
            f.material_index = 0
    rotor = new_obj("fan_rotor", bm, coll, [m["blade"], m["dark"]], smooth_angle=60.0, recalc=False)
    m["blade"]["px_side"] = "double"
    rotor.location = (FX, 0, FZ)
    set_role(rotor, "fan_rotor")
    marker("mist", (FX + 0.08, 0, FZ), coll)
    # status light on top
    bm = bmesh.new()
    add_revolve(bm, [(0.0, 0.0), (0.018, 0.0), (0.018, 0.012), (0.012, 0.026), (0.0, 0.03)], 18, mi=0)
    st = new_obj("status_light", bm, coll, [m["status"]], smooth_angle=60.0)
    st.location = (-0.018, 0, 1.106)
    set_role(st, "beacon status_light")
    marker("beacon", (-0.018, 0, 1.12), coll)
    # wheels (skid steer, no steering)
    bm = bmesh.new()
    prof = [(0.055, -0.035), (0.07, -0.037), (0.082, -0.036), (0.090, -0.03), (0.092, -0.015), (0.092, 0.015),
            (0.090, 0.03), (0.082, 0.036), (0.07, 0.037), (0.055, 0.035)]
    add_revolve(bm, prof, 36, mi=0)
    for k in range(18):                                                           # tread blocks
        a = 2 * PI * k / 18
        for zz in ((-0.018,) if k % 2 else (0.018,)):
            Mb = R(a, "Z") @ T(0.0945, 0, zz)
            add_box(bm, (0.011, 0.022, 0.026), Mb, mi=0)
    tyre = new_obj("robot_tyre", bm, coll, [m["tyre"]], smooth_angle=40.0)
    vcol_attr(tyre, tyre_colors(0.10, 0.02))
    bm = bmesh.new()
    add_revolve(bm, [(0.0, 0.04), (0.03, 0.04), (0.05, 0.035), (0.056, 0.02), (0.056, -0.03), (0.0, -0.03)], 24, mi=0)
    for k in range(5):
        a = 2 * PI * k / 5
        add_cyl(bm, 0.006, 0.012, 6, T(0.025 * math.cos(a), 0.025 * math.sin(a), 0.043), mi=1)
    hub = new_obj("robot_hub", bm, coll, [m["hub"], m["steel"]])
    wmesh = join([tyre, hub], "wheel_robot")
    wmesh.data.transform(ROT_Z_TO_Y)
    wmesh.data.color_attributes.active_color = wmesh.data.color_attributes["Col"]
    wfl, wfr = place_wheel_pair(coll, wmesh, "wheel_FL", "wheel_FR", 0.20, 0.215, 0.10,
                                "wheel wheel_front_left", "wheel wheel_front_right", 0.10)
    wrl = bpy.data.objects.new("wheel_RL", wmesh.data)
    coll.objects.link(wrl)
    wrl.location = (-0.20, 0.215, 0.10)
    set_role(wrl, "wheel wheel_rear_left", radius=0.10)
    wrr = bpy.data.objects.new("wheel_RR", wmesh.data)
    coll.objects.link(wrr)
    wrr.location = (-0.20, -0.215, 0.10)
    wrr.scale = (1, -1, 1)
    set_role(wrr, "wheel wheel_rear_right", radius=0.10)
    # UWB modules: rx_0 at proxsim mount (0.3, 0), rx_1 rear on the deck
    bm = bmesh.new()
    add_box_mm(bm, 0.21, 0.29, -0.03, 0.03, 0.42, 0.445, mi=0)
    add_box_mm(bm, -0.245, -0.155, -0.035, 0.035, 0.556, 0.566, mi=0)              # pad on the tank lid
    br = new_obj("rx_brackets", bm, coll, [m["alu"]])
    parts.append(br)
    build_uwb_module(coll, None, m, (0.25, 0.0, 0.445), 0.0, 0)
    build_uwb_module(coll, None, m, (-0.20, 0.0, 0.566), PI, 1)
    marker("rx_0", (0.30, 0.0, 0.495), coll)
    marker("rx_1", (-0.20, 0.0, 0.616), coll)
    join(parts, "body")


# =============================================================================== pickup

def build_pickup(coll):
    """Parked farm pickup, single cab, white, ~5.2 x 1.85 x 1.8 m."""
    m = {}
    m["paint"] = mat("paint", "#e9e9e4", metallic=0.05, roughness=0.28, coat=1.0, coat_roughness=0.06)
    m["glass"] = mat("glass_tint", "#10161a", metallic=0.1, roughness=0.04, coat=1.0, coat_roughness=0.02)
    m["black"] = mat("black_plastic", "#151617", roughness=0.6)
    m["trim"] = mat("trim_dark", "#222528", metallic=0.4, roughness=0.35)
    m["chrome"] = mat("chrome", "#e6e8ea", metallic=1.0, roughness=0.08)
    m["lens"] = mat("lens_clear", "#e8f0f4", roughness=0.04, alpha=0.32)
    m["lens_red"] = mat("lens_red", "#b0140e", roughness=0.15, coat=0.8)
    m["lens_amber"] = mat("lens_amber", "#e88a12", roughness=0.15, coat=0.8)
    m["tyre"] = vc_mat("tyre_rubber", roughness=0.86)
    m["alloy"] = mat("alloy", "#b8bcc0", metallic=1.0, roughness=0.25)
    m["under"] = mat("underbody", "#1a1b1c", roughness=0.8)
    m["plate"] = mat("plate_white", "#f4f4f0", roughness=0.4)
    m["bedliner"] = mat("bedliner", "#1c1d1e", roughness=0.9)
    m["sack"] = mat("sack_woven", "#c9bc96", roughness=0.9, sheen=0.3)
    parts = []
    glass = []
    XF, XR = 1.70, -1.38          # wheel centres
    WR = 0.38
    # ---- cab + front lower body: side profile extruded, rounded with bevels
    prof = [(2.50, 0.36), (2.60, 0.44), (2.62, 0.62), (2.57, 0.70), (2.52, 0.98), (2.42, 1.05), (1.80, 1.10),
            (1.28, 1.13), (-0.45, 1.15), (-0.47, 0.42), (2.10, 0.40)]
    bm = bmesh.new()
    add_prism(bm, prof, -0.90, 0.90, "XZ", mi=0)
    front = new_obj("cab_lower", bm, coll, [m["paint"]], smooth_angle=30.0)

    def fw(a, b):
        # profile edges on the side faces: plan-view front corners, shoulder line, the rest
        same_pt = abs(a.x - b.x) < 1e-4 and abs(a.z - b.z) < 1e-4
        if same_pt:
            return 0.0
        if abs(abs(a.y) - 0.90) < 1e-4 and abs(abs(b.y) - 0.90) < 1e-4:
            if a.x > 2.3 and b.x > 2.3:
                return 1.0                       # front corners in plan
            if a.z > 0.97 and b.z > 0.97:
                return 0.5                       # shoulder line
            return 0.15
        return 0.0
    set_bevel_weights(front, fw)
    bevel(front, 0.16, 6, limit="WEIGHT", name="round")
    bevel(front, 0.012, 2, angle=30)
    parts.append(front)
    # wheel arch cut
    bm = bmesh.new()
    add_cyl(bm, 0.46, 2.2, 40, T(XF, 0, 0.40) @ ROT_Z_TO_Y, mi=0)
    cut = new_obj("arch_cut_f", bm, coll, [m["under"]], smooth_angle=None)
    cut.hide_render = True
    bo = front.modifiers.new("arch", "BOOLEAN")
    bo.operation = "DIFFERENCE"
    bo.object = cut
    bo.solver = "EXACT"
    bo.material_mode = "TRANSFER"
    apply_mods(front)
    bpy.data.objects.remove(cut, do_unlink=True)

    # ---- greenhouse: loft from beltline to roof (tinted glass) + roof + pillars
    belt = 1.15
    roof = 1.78
    bm = bmesh.new()
    lo = [(1.28, -0.84), (1.28, 0.84), (-0.45, 0.86), (-0.45, -0.86)]
    hi = [(0.58, -0.66), (0.58, 0.66), (-0.36, 0.68), (-0.36, -0.68)]
    lv = [bm.verts.new(V((x, y, belt))) for (x, y) in lo]
    hv = [bm.verts.new(V((x, y, roof - 0.04))) for (x, y) in hi]
    fs = []
    for i in range(4):
        j = (i + 1) % 4
        fs.append(bm.faces.new([lv[i], lv[j], hv[j], hv[i]]))
    fs.append(bm.faces.new(list(reversed(lv))))
    fs.append(bm.faces.new(hv))
    bmesh.ops.recalc_face_normals(bm, faces=fs)
    gh = new_obj("greenhouse", bm, coll, [m["glass"]], smooth_angle=20.0, recalc=False)
    bevel(gh, 0.05, 4, angle=20)
    glass.append(gh)
    bm = bmesh.new()
    add_box_mm(bm, -0.40, 0.66, -0.72, 0.72, roof - 0.06, roof, mi=0)
    roofo = new_obj("roof", bm, coll, [m["paint"]])
    set_bevel_weights(roofo, lambda a, b: 1.0 if (a.z > roof - 0.01 and b.z > roof - 0.01) else 0.35)
    bevel(roofo, 0.06, 5, limit="WEIGHT", name="round")
    parts.append(roofo)
    # pillars: A (paint) and B (black) as sweeps on the greenhouse edges
    bm = bmesh.new()
    for s in (-1, 1):
        a0 = V((1.28, s * 0.84, belt))
        a1 = V((0.58, s * 0.66, roof - 0.04))
        d = (a1 - a0).normalized()
        nrm = V((0.55, s * 0.40, 0.0)).normalized()
        add_sweep(bm, [a0 + nrm * 0.008, a1 + nrm * 0.008], rrect2d(0.05, 0.07, 0.015, 2), mi=0, up=nrm)
        b0 = V((-0.45, s * 0.86, belt))
        b1 = V((-0.36, s * 0.68, roof - 0.04))
        n2 = V((-0.3, s * 1.0, 0.0)).normalized()
        add_sweep(bm, [b0 + n2 * 0.006, b1 + n2 * 0.006], rrect2d(0.02, 0.10, 0.008, 2), mi=1, up=n2)
        # door frame / B-pillar centre
        c0 = V((0.05, s * 0.855, belt))
        c1 = V((0.02, s * 0.678, roof - 0.04))
        n3 = V((0.0, s * 1.0, 0.2)).normalized()
        add_sweep(bm, [c0 + V((0, s * 0.006, 0)), c1 + V((0, s * 0.006, 0))], rrect2d(0.02, 0.08, 0.006, 2), mi=1, up=n3)
        # belt trim
        add_box_mm(bm, -0.44, 1.26, s * 0.902 - 0.006, s * 0.902 + 0.006, belt - 0.012, belt + 0.01, mi=1)
    pillars = new_obj("pillars", bm, coll, [m["paint"], m["black"]])
    parts.append(pillars)

    # ---- bed (separate box with an inner cut), tailgate
    bm = bmesh.new()
    add_box_mm(bm, -2.58, -0.51, -0.90, 0.90, 0.46, 1.13, mi=0)
    bed = new_obj("bed", bm, coll, [m["paint"], m["bedliner"]])
    set_bevel_weights(bed, lambda a, b: 1.0 if (abs(a.x - b.x) < 1e-4 and abs(a.y - b.y) < 1e-4 and a.x < -2.5
                                                 and abs(a.y) > 0.89) else 0.0)
    bevel(bed, 0.08, 4, limit="WEIGHT", name="round")
    bm = bmesh.new()
    add_box_mm(bm, -2.53, -0.56, -0.85, 0.85, 0.80, 1.4, mi=1)
    cut = new_obj("bed_cut", bm, coll, [m["bedliner"]], smooth_angle=None)
    cut.hide_render = True
    bo = bed.modifiers.new("hollow", "BOOLEAN")
    bo.operation = "DIFFERENCE"
    bo.object = cut
    bo.solver = "EXACT"
    bo.material_mode = "TRANSFER"
    bm = bmesh.new()
    for s in (-1, 1):
        add_cyl(bm, 0.46, 0.60, 40, T(XR, s * 0.88, 0.40) @ ROT_Z_TO_Y, mi=0)
    cut2 = new_obj("arch_cut_r", bm, coll, [m["under"]], smooth_angle=None)
    cut2.hide_render = True
    bo2 = bed.modifiers.new("arch", "BOOLEAN")
    bo2.operation = "DIFFERENCE"
    bo2.object = cut2
    bo2.solver = "EXACT"
    bo2.material_mode = "TRANSFER"
    bevel(bed, 0.01, 2, angle=30)
    apply_mods(bed)
    bpy.data.objects.remove(cut, do_unlink=True)
    bpy.data.objects.remove(cut2, do_unlink=True)
    parts.append(bed)
    # wheel-well humps inside the bed (cover the arch openings)
    bm = bmesh.new()
    for s in (-1, 1):
        add_box_mm(bm, XR - 0.50, XR + 0.50, s * 0.56, s * 0.86, 0.79, 0.93, mi=0)
    humps = new_obj("wheel_wells", bm, coll, [m["bedliner"]])
    bevel(humps, 0.05, 3, angle=30)
    parts.append(humps)

    # ---- details: fender flares, bumpers, grille, lights, mirrors, handles, sport bar, sacks
    bm = bmesh.new()
    for xc in (XF, XR):
        for s in (-1, 1):
            arc = []
            for k in range(17):
                a = math.radians(0 + 180 * k / 16)
                arc.append(V((xc + 0.475 * math.cos(a), s * 0.905, 0.40 + 0.475 * math.sin(a))))
            add_sweep(bm, arc, rrect2d(0.06, 0.035, 0.012, 2), mi=0, up=(0, s, 0))
    add_box_mm(bm, 2.40, 2.65, -0.92, 0.92, 0.36, 0.60, mi=0)                       # front bumper
    add_box_mm(bm, -2.66, -2.52, -0.92, 0.92, 0.40, 0.56, mi=1)                     # rear step bumper
    add_box_mm(bm, -2.67, -2.55, -0.30, 0.30, 0.545, 0.565, mi=0)
    add_box_mm(bm, 2.645, 2.66, -0.17, 0.17, 0.43, 0.56, mi=3)                      # plate
    add_box_mm(bm, -2.675, -2.66, -0.17, 0.17, 0.42, 0.53, mi=3)
    # grille
    add_box_mm(bm, 2.53, 2.585, -0.45, 0.45, 0.71, 0.96, mi=1)
    for k in range(4):
        z0 = 0.735 + 0.055 * k
        add_box_mm(bm, 2.575, 2.595, -0.44, 0.44, z0, z0 + 0.018, mi=2)
    # side mirrors
    for s in (-1, 1):
        add_box(bm, (0.10, 0.20, 0.17), T(1.20, s * 1.0, 1.30), mi=0)
        add_box_mm(bm, 1.17, 1.24, s * 0.84, s * 0.92, 1.18, 1.24, mi=0)
        add_box_mm(bm, 0.25, 0.39, s * 0.904 - 0.012, s * 0.904 + 0.012, 0.96, 0.995, mi=0)   # door handle
        add_box_mm(bm, -0.30, 1.30, s * 0.906 - 0.004, s * 0.906 + 0.004, 0.44, 0.50, mi=0)    # side skirt
        add_box_mm(bm, 0.03, 0.045, s * 0.902 - 0.003, s * 0.902 + 0.003, 0.48, 1.13, mi=0)    # door gap
        add_box_mm(bm, 1.25, 1.265, s * 0.902 - 0.003, s * 0.902 + 0.003, 0.62, 1.10, mi=0)
        add_box_mm(bm, -2.40, -2.26, s * 0.91 - 0.03, s * 0.91, 0.18, 0.40, mi=0)              # mud flap
    # sport bar
    for s in (-1, 1):
        add_cyl_between(bm, (-0.62, s * 0.80, 1.13), (-0.66, s * 0.74, 1.70), 0.035, 14, mi=4)
        add_cyl_between(bm, (-0.66, s * 0.74, 1.70), (-1.10, s * 0.80, 1.13), 0.03, 12, mi=4)
    add_cyl_between(bm, (-0.66, -0.74, 1.70), (-0.66, 0.74, 1.70), 0.035, 16, mi=4)
    # underbody
    add_box_mm(bm, -2.45, 2.30, -0.70, 0.70, 0.26, 0.46, mi=5)
    det = new_obj("details", bm, coll, [m["black"], m["trim"], m["chrome"], m["plate"], m["black"], m["under"]])
    bevel(det, 0.01, 2, angle=35)
    parts.append(det)
    FL = T(2.575, 0, 0.70) @ R(-math.atan2(0.05, 0.28), "Y")
    bm = bmesh.new()
    for s in (-1, 1):
        add_box_mm(bm, -0.004, 0.016, s * 0.47, s * 0.70, 0.115, 0.235, mi=0, M=FL)          # headlamp lens
        add_box_mm(bm, -0.004, 0.012, s * 0.50, s * 0.70, 0.055, 0.095, mi=2, M=FL)          # indicator
        add_box_mm(bm, -2.62, -2.58, s * 0.80, s * 0.885, 0.78, 1.08, mi=1)                  # tail lights
        add_box_mm(bm, -2.622, -2.598, s * 0.80, s * 0.885, 0.84, 0.88, mi=2)
        add_box(bm, (0.04, 0.12, 0.05), T(2.645, s * 0.62, 0.48), mi=0)                      # fog light
    lamps = new_obj("lamps", bm, coll, [m["lens"], m["lens_red"], m["lens_amber"]])
    bevel(lamps, 0.012, 2, angle=35)
    glass.append(lamps)
    bm = bmesh.new()
    for s in (-1, 1):
        add_box_mm(bm, -0.012, 0.006, s * 0.46, s * 0.71, 0.105, 0.245, mi=0, M=FL)          # lamp bezel
        add_box_mm(bm, -0.012, 0.004, s * 0.49, s * 0.71, 0.048, 0.102, mi=1, M=FL)
        add_cyl(bm, 0.045, 0.012, 16, FL @ T(0.002, s * 0.53, 0.175) @ ROT_Z_TO_X, mi=2)     # projector
        add_cyl(bm, 0.045, 0.012, 16, FL @ T(0.002, s * 0.64, 0.175) @ ROT_Z_TO_X, mi=2)
    refl = new_obj("headlight_reflectors", bm, coll, [m["black"], m["black"], m["chrome"]])
    parts.append(refl)
    # sacks in the bed
    bm = bmesh.new()
    for k, (x, y, z, rz) in enumerate(((-1.30, -0.25, 0.91, 0.06), (-1.32, 0.26, 0.91, -0.08),
                                       (-1.34, 0.0, 1.12, 0.45), (-2.05, 0.05, 0.91, 1.45))):
        add_box(bm, (0.85, 0.48, 0.22), T(x, y, z) @ R(rz, "Z"), mi=0)
    sacks = new_obj("sacks", bm, coll, [m["sack"]])
    bevel(sacks, 0.08, 3, angle=30)
    parts.append(sacks)
    # wheels: AT tyre + 6-spoke alloy
    bm = bmesh.new()
    prof = [(0.22, -0.11), (0.25, -0.124), (0.32, -0.128), (0.36, -0.12), (0.375, -0.10), (0.38, -0.06),
            (0.372, -0.055), (0.372, -0.045), (0.38, -0.04), (0.38, 0.04), (0.372, 0.045), (0.372, 0.055),
            (0.38, 0.06), (0.375, 0.10), (0.36, 0.12), (0.32, 0.128), (0.25, 0.124), (0.22, 0.11)]
    add_revolve(bm, prof, 56, mi=0)
    for k in range(28):
        a = 2 * PI * k / 28
        for zz in (-0.085, 0.085):
            add_box(bm, (0.012, 0.05, 0.05), R(a + (0.05 if zz > 0 else 0), "Z") @ T(0.374, 0, zz), mi=0)
    ptyre = new_obj("pickup_tyre", bm, coll, [m["tyre"]], smooth_angle=40.0)
    vcol_attr(ptyre, tyre_colors(0.385, 0.03))
    bm = bmesh.new()
    add_revolve(bm, [(0.215, -0.10), (0.225, -0.105), (0.225, 0.10), (0.215, 0.105), (0.20, 0.09), (0.20, -0.09),
                     (0.215, -0.10)], 40, mi=0)
    add_revolve(bm, [(0.0, 0.07), (0.06, 0.07), (0.07, 0.06), (0.07, 0.03), (0.0, 0.03)], 24, mi=0)
    for k in range(6):
        a = 2 * PI * k / 6
        add_sweep(bm, [V((0.06 * math.cos(a), 0.06 * math.sin(a), 0.055)),
                       V((0.205 * math.cos(a), 0.205 * math.sin(a), 0.08))],
                  rrect2d(0.022, 0.05, 0.01, 2), mi=0, up=(0, 0, 1))
    add_revolve(bm, [(0.0, 0.0), (0.2, 0.0)], 32, T(0, 0, -0.02), mi=1, cap0=False)
    alloy = new_obj("alloy", bm, coll, [m["alloy"], m["under"]])
    wheel = join([ptyre, alloy], "wheel_FL")
    wheel.data.transform(ROT_Z_TO_Y)
    wheel.data.color_attributes.active_color = wheel.data.color_attributes["Col"]
    a, b = place_wheel_pair(coll, wheel, "wheel_FL", "wheel_FR", XF, 0.775, WR,
                            "wheel wheel_front_left", "wheel wheel_front_right", WR)
    for nm, x, y, sc, role in (("wheel_RL", XR, 0.775, 1, "wheel wheel_rear_left"),
                               ("wheel_RR", XR, -0.775, -1, "wheel wheel_rear_right")):
        o = bpy.data.objects.new(nm, wheel.data)
        coll.objects.link(o)
        o.location = (x, y, WR)
        o.scale = (1, sc, 1)
        set_role(o, role, radius=WR)
    join(parts, "body")
    g = join(glass, "glass")
    set_role(g, "glass")


# =============================================================================== construction machines
# backhoe_loader (rear hoe digs, front loader bucket static) and wrecking_crane (rough-terrain crane
# with a hanging wrecking ball). Contract: wf-construction SPEC sections 3.1, 3.2 and 6.4.
#   * Sizes from proxsim (BACKHOE_*, CRANE_*): backhoe 5.62 x 2.35 m, cab roof 2.87 m; crane carrier
#     11.5 x 2.6 m (body without the boom), boom head (pendulum pivot) x = +6.5 m, about 7.0 m high.
#   * Receivers rx_0..rx_2 at the proxsim mounts (sim (x, y) -> Blender (x, y), heights 3D only).
#   * Generic tool rig: nodes with role "tool" + px_tool ("a" | "b" | "c"), px_axis (three.js
#     model axis "x" | "y" | "z"), px_min / px_max (rad); the app sets
#     rotateFromRest(node, axis, lerp(min, max, tool_<px_tool>)). Rest pose = every tool value 0.
#   * Seat markers seat_hip (hip joint of the seated operator) and seat_foot (ankle point on the cab
#     floor, operator centre line; feet at +-0.15 m across) + cam_seat (eye).
#   * Draw-call economy: UWB modules merged into the body (empties uwb_rx_<i> keep the role), all
#     module LEDs in one node "uwb_leds" (role rx_led), each wheel = one vertex-coloured mesh.

def materials_site(paint_hex, stripe_hex=None):
    """Material palette of the construction machines (names shared with the tractors where the app
    animates them: paint, beacon_lens, uwb_led)."""
    m = {}
    m["paint"] = mat("paint", paint_hex, metallic=0.08, roughness=0.36, coat=0.6, coat_roughness=0.12)
    m["dark"] = mat("chassis", "#222427", metallic=0.3, roughness=0.6)
    m["steel"] = mat("steel", "#b9bec2", metallic=1.0, roughness=0.24)
    m["black_plastic"] = mat("black_plastic", "#151617", roughness=0.6)
    m["seat"] = mat("seat_vinyl", "#1c1e20", roughness=0.5, sheen=0.25)
    m["lens_red"] = mat("lens_red", "#b0140e", roughness=0.18, emission="#ff2010", strength=0.15, coat=0.8)
    m["lens_amber"] = mat("lens_amber", "#e88a12", roughness=0.18, emission="#ff9a10", strength=0.15, coat=0.8)
    m["beacon"] = mat("beacon_lens", "#ffa31a", roughness=0.25, emission="#ff9500", strength=1.6, coat=0.5)
    m["uwb_white"] = mat("uwb_white", "#eef1f3", roughness=0.38, coat=0.3)
    m["uwb_teal"] = mat("uwb_teal", "#0f9ea3", roughness=0.35, coat=0.3)
    m["uwb_led"] = mat("uwb_led", "#5ff4ff", roughness=0.2, emission="#29e6ff", strength=2.2)
    m["glass"] = mat("cab_glass", "#a9c0cc", metallic=0.1, roughness=0.04, alpha=0.26)
    m["lens"] = mat("lens_clear", "#e8f0f4", roughness=0.04, alpha=0.32, ior=1.5)
    m["tyre"] = vc_mat("tyre_rubber", roughness=0.86)
    m["stripe"] = mat("stripe", stripe_hex or "#1b1c1e", roughness=0.4, coat=0.5)
    return m


def at_pivot(ob, pivot):
    """Move an object's origin to `pivot` (world) without moving its geometry."""
    pv = V(pivot)
    ob.data.transform(T(*(-pv)))
    ob.data.update()
    ob.location = pv
    return ob


def site_wheel(coll, M, name, R, W, rim_r, lug_h, n_lugs, segs, sweep, rim_hex):
    """Lugged tyre + simple steel rim, ONE mesh with one vertex-coloured material (axle = world Y,
    outer face +Y). The rim colour is baked into the colour attribute (one draw call per wheel)."""
    tyre = build_ag_tyre(coll, M, name + "_tyre", R=R, W=W, rim_r=rim_r, lug_h=lug_h, n_lugs=n_lugs,
                         segs=segs, sweep_ang=sweep)
    bm = bmesh.new()
    h = W / 2 - 0.02
    prof = [(rim_r - 0.015, -h), (rim_r + 0.02, -h + 0.01), (rim_r, -h + 0.05), (rim_r - 0.04, -h + 0.09),
            (rim_r - 0.04, h - 0.09), (rim_r, h - 0.05), (rim_r + 0.02, h - 0.01), (rim_r - 0.015, h)]
    add_revolve(bm, prof, 32, mi=0)
    dz = h * 0.35
    add_revolve(bm, [(rim_r - 0.04, dz - 0.012), (rim_r * 0.42, dz - 0.012), (rim_r * 0.30, dz + 0.03),
                     (0.0, dz + 0.03)], 32, mi=0)
    add_revolve(bm, [(0.0, dz + 0.042), (rim_r * 0.30, dz + 0.042), (rim_r * 0.42, dz + 0.0),
                     (rim_r - 0.04, dz + 0.0)], 32, mi=0)
    add_cyl(bm, rim_r * 0.22, 0.07, 16, T(0, 0, dz + 0.07), mi=0)
    for k in range(8):
        a = 2 * PI * k / 8
        rr = rim_r * 0.33
        add_cyl(bm, 0.016, 0.03, 6, T(rr * math.cos(a), rr * math.sin(a), dz + 0.05), mi=0)
    rim = new_obj(name + "_rim", bm, coll, [M["tyre"]], smooth_angle=45.0)
    rc = lin(rim_hex)

    def rim_fn(co, n, i):
        k = 0.92 + 0.1 * hash01(round(co.x * 29), round(co.y * 29), round(co.z * 29))
        r = math.sqrt(co.x * co.x + co.y * co.y)
        if r < rim_r * 0.2:
            return (0.08, 0.08, 0.085)
        return tuple(c * k for c in rc)
    vcol_attr(rim, rim_fn)
    ob = join([tyre, rim], name)
    ob.data.transform(ROT_Z_TO_Y)
    ob.data.update()
    me = ob.data
    if "Col" in me.color_attributes:
        me.color_attributes.active_color = me.color_attributes["Col"]
    return ob


def site_steering_wheel(coll, M, col_a, col_b):
    """Steering column (into `parts`) + wheel node (role steering_wheel, rim radius 0.19 m)."""
    col_a, col_b = V(col_a), V(col_b)
    bm = bmesh.new()
    add_cyl_between(bm, col_a, col_b, 0.032, 12, mi=0)
    column = new_obj("steering_column", bm, coll, [M["black_plastic"]])
    bm = bmesh.new()
    add_torus(bm, 0.19, 0.017, 32, 8, mi=0)
    add_cyl(bm, 0.042, 0.05, 14, T(0, 0, 0.0), mi=0)
    for k in range(3):
        a = PI / 2 + 2 * PI * k / 3
        p0 = V((0.03 * math.cos(a), 0.03 * math.sin(a), 0.0))
        p1 = V((0.18 * math.cos(a), 0.18 * math.sin(a), -0.018))
        add_sweep(bm, [p0, p1], rrect2d(0.012, 0.03, 0.005, 2), mi=0, up=(0, 0, 1))
    sw = new_obj("steering_wheel", bm, coll, [M["black_plastic"]])
    d = (col_b - col_a).normalized()
    sw.matrix_world = T(*(col_b + d * 0.012)) @ frame_to(d)
    set_role(sw, "steering_wheel", axis=[round(d.x, 4), round(d.z, 4), round(-d.y, 4)], ratio=12.0)
    return column, sw


def site_beacon(coll, M, loc, parts):
    bx, by, bz = loc
    bm = bmesh.new()
    add_box_mm(bm, bx - 0.07, bx + 0.07, by - 0.07, by + 0.07, bz, bz + 0.012, mi=0)
    add_cyl(bm, 0.062, 0.04, 20, T(bx, by, bz + 0.032), mi=0)
    base = new_obj("beacon_base", bm, coll, [M["black_plastic"]])
    parts.append(base)
    bm = bmesh.new()
    add_revolve(bm, [(0.0, 0.0), (0.055, 0.0), (0.055, 0.08), (0.05, 0.11), (0.037, 0.135),
                     (0.017, 0.147), (0.0, 0.15)], 24, mi=0)
    beacon = new_obj("beacon", bm, coll, [M["beacon"]], smooth_angle=50.0)
    beacon.location = (bx, by, bz + 0.052)
    set_role(beacon, "beacon")
    bl = empty("beacon_light", coll, (bx, by, bz + 0.13))
    set_role(bl, "beacon_light")
    parent_keep(bl, beacon)
    marker("beacon", (bx, by, bz + 0.13), coll)
    return beacon


def site_uwb(coll, M, i, loc, rot_z, parts, leds):
    """UWB receiver module (housing merged into the body), LED collected into `leds`, empty
    uwb_rx_<i> (role uwb_receiver rx_<i>) and marker rx_<i> at the module centre."""
    x, y, z = loc
    Mx = T(x, y, z) @ R(rot_z, "Z")
    bm = bmesh.new()
    add_box_mm(bm, -0.05, 0.05, -0.065, 0.065, 0.0, 0.05, mi=0, M=Mx)
    add_box_mm(bm, -0.0515, 0.0515, -0.0665, 0.0665, 0.018, 0.026, mi=1, M=Mx)
    add_cyl(bm, 0.009, 0.075, 8, Mx @ T(-0.025, 0.0, 0.085), mi=2)
    add_sphere(bm, 0.011, Mx @ T(-0.025, 0.0, 0.124), mi=2, u=8, v=4)
    mod = new_obj("uwb_mod_%d" % i, bm, coll, [M["uwb_white"], M["uwb_teal"], M["black_plastic"]])
    bevel(mod, 0.006, 1, angle=40)
    parts.append(mod)
    bm = bmesh.new()
    add_sphere(bm, 0.0065, Mx @ T(0.051, 0.045, 0.037), mi=0, u=8, v=4)
    leds.append(new_obj("uwb_led_%d" % i, bm, coll, [M["uwb_led"]]))
    e = empty("uwb_rx_%d" % i, coll, (x, y, z + 0.05))
    set_role(e, "uwb_receiver rx_%d" % i)
    marker("rx_%d" % i, (x, y, z + 0.05), coll)


def site_wheels(coll, M, rear, front, rim_hex, rear_args, front_args):
    """4 wheels: rear pair fixed, front pair under steer pivots. rear/front = (x, y, R)."""
    rw = site_wheel(coll, M, "wheel_RL", rear[2], *rear_args, rim_hex)
    place_wheel_pair(coll, rw, "wheel_RL", "wheel_RR", rear[0], rear[1], rear[2],
                     "wheel wheel_rear_left", "wheel wheel_rear_right", rear[2])
    fw = site_wheel(coll, M, "wheel_FL", front[2], *front_args, rim_hex)
    fl, fr = place_wheel_pair(coll, fw, "wheel_FL", "wheel_FR", front[0], front[1], front[2],
                              "wheel wheel_front_left", "wheel wheel_front_right", front[2])
    for (wobj, s, role) in ((fl, 1, "steer_front_left steer_front_l"), (fr, -1, "steer_front_right steer_front_r")):
        st = empty("steer_" + wobj.name[-2:], coll, (front[0], s * front[1], front[2]))
        set_role(st, role)
        parent_keep(wobj, st)


def arc_pts(cx, cz, r, a0, a1, n, y=0.0):
    return [V((cx + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)), y,
               cz + r * math.sin(math.radians(a0 + (a1 - a0) * k / n)))) for k in range(n + 1)]


def mudguard(bm, cx, cz, r, a0, a1, y0, y1, mi, thick=0.025):
    """Curved mudguard over a wheel (axle along Y): an arc band from y0 to y1."""
    w = abs(y1 - y0)
    yc = (y0 + y1) / 2
    add_sweep(bm, arc_pts(cx, cz, r, a0, a1, 14, yc), rrect2d(w, thick, 0.008, 1), mi=mi, up=(0, 1, 0))


def ram(bm, p0, p1, r, mi_barrel, mi_rod, split=0.58):
    """Hydraulic ram: barrel from p0, chrome rod to p1."""
    p0, p1 = V(p0), V(p1)
    m = p0.lerp(p1, split)
    add_cyl_between(bm, p0, m, r, 12, mi=mi_barrel)
    add_cyl_between(bm, m - (p1 - p0).normalized() * 0.04, p1, r * 0.55, 10, mi=mi_rod)
    for p in (p0, p1):
        add_sphere(bm, r * 0.9, T(*p), mi=mi_rod, u=8, v=4)


BH = {
    "rw": (-0.75, 0.94, 0.72), "rW": 0.46,
    "fw": (1.45, 0.93, 0.54), "fW": 0.36,
    "rx": [(2.71, 1.075), (2.71, -1.075), (-2.71, 0.0)],
    "rx_z": [1.05, 1.05, 2.90],                # module base heights (marker = base + 0.05)
    "cab": (-1.05, 0.69, 0.69, 1.25, 2.80),    # x0, x1, half width, floor z, roof underside z
    "hoe_y": -0.60,                            # hoe on its sideshift carriage, right of centre
    # hoe rig (XZ angles in degrees, 0 = +X front, 90 = up). Verified collision-free over the whole
    # proxsim dig cycle (SPEC 3.3) and the driving pose (tool_b 0.15) with a 2D sweep.
    "P": (-2.03, 1.10), "Lb": 2.20, "phi0": 88.0, "bulge": 0.30, "knee": 0.70,
    "Ld": 1.80, "psi0": 250.0, "horn": 0.20, "chi0": 295.0,
    "A": 76.0,      # tool_a: boom lowered into the pit (boom pin)
    "C": 80.0,      # tool_c: knuckle opens the dipper away from the boom (stabilisers down = working)
    "B": 45.0,      # tool_b: dipper crowd
    "Bb": 95.0,     # tool_b: bucket curl
    "stab": (-1.74, 1.02, 1.05), "stab_len": 1.18, "stab_deg": 150.0,
    "seat_hip": (-0.50, 0.0, 1.653), "seat_foot": (0.055, 0.0, 1.343),
}


def dir2(a):
    return V((math.cos(math.radians(a)), 0.0, math.sin(math.radians(a))))


def build_backhoe_loader(coll):
    """Backhoe loader (generic, no brand): front loader bucket in carry pose (static), rear hoe on a
    sideshift carriage, A-frame stabilisers, ROPS cab with glass.
    Tool nodes (role "tool", px_tool / px_axis / px_min / px_max):
      hoe_boom (a)  > hoe_knuckle (c, empty at the boom nose) > hoe_dipper (b) > hoe_bucket (b);
      stabiliser_l / stabiliser_r (c). Axis "z" = three.js model Z (lateral), "x" = model X."""
    M = materials_site("#f2b705")
    parts, glass, leds = [], [], []
    rw, fw = BH["rw"], BH["fw"]
    cx0, cx1, chw, cfl, croof = BH["cab"]

    # ---------------------------------------------------------------- frame, axles, side boxes
    bm = bmesh.new()
    add_box_mm(bm, -1.80, 1.90, -0.46, 0.46, 0.50, 1.05, mi=1)                # main frame
    add_box_mm(bm, -1.80, -1.30, -0.62, 0.62, 0.62, 1.42, mi=0)               # rear frame (painted)
    add_box_mm(bm, 1.80, 2.06, -0.64, 0.64, 0.48, 0.92, mi=1)                 # front weight
    add_box_mm(bm, 2.05, 2.07, -0.56, 0.56, 0.52, 0.88, mi=3)
    for k in range(5):
        zk = 0.56 + 0.065 * k
        add_box_mm(bm, 2.065, 2.078, -0.52, 0.52, zk, zk + 0.025, mi=1)
    add_cyl_between(bm, (rw[0], -0.72, rw[2]), (rw[0], 0.72, rw[2]), 0.11, 16, mi=1)
    add_cyl_between(bm, (fw[0], -0.74, fw[2]), (fw[0], 0.74, fw[2]), 0.09, 16, mi=1)
    add_box_mm(bm, fw[0] - 0.12, fw[0] + 0.12, -0.30, 0.30, fw[2] - 0.05, 0.62, mi=1)
    for s in (-1, 1):
        add_cyl_between(bm, (rw[0], s * 0.60, rw[2]), (rw[0], s * 0.74, rw[2]), 0.20, 20, mi=1, r2=0.14)
        add_cyl_between(bm, (fw[0], s * 0.62, fw[2]), (fw[0], s * 0.76, fw[2]), 0.14, 16, mi=1, r2=0.10)
        # loader tower braces
        add_box_mm(bm, cx1 - 0.22, cx1 + 0.12, min(s * 0.46, s * 1.05), max(s * 0.46, s * 1.05), 0.95, 1.08, mi=1)
        # stabiliser brackets
        add_box_mm(bm, -1.86, -1.62, min(s * 0.62, s * 0.94), max(s * 0.62, s * 0.94), 0.92, 1.20, mi=0)
    add_box_mm(bm, 0.05, 0.85, -0.95, -0.64, 0.58, 1.10, mi=1)                # fuel tank / toolbox
    add_box_mm(bm, 0.07, 0.83, -0.955, -0.945, 0.70, 0.98, mi=0)
    add_box_mm(bm, 0.50, 0.85, 0.62, 0.84, 0.58, 0.95, mi=1)                  # battery box
    add_box_mm(bm, 0.10, 0.45, 0.66, 0.98, 0.55, 0.59, mi=2)                  # steps
    add_box_mm(bm, 0.10, 0.45, 0.66, 0.98, 0.93, 0.97, mi=2)
    add_box_mm(bm, 0.10, 0.14, 0.66, 0.98, 0.55, 0.97, mi=1)
    frame = new_obj("frame", bm, coll, [M["paint"], M["dark"], M["steel"], M["black_plastic"]])
    bevel(frame, 0.01, 1, angle=40)
    parts.append(frame)

    # ---------------------------------------------------------------- hood, grille, lamps, exhaust
    bm = bmesh.new()
    add_prism(bm, [(cx1 - 0.02, 1.02), (2.03, 1.02), (2.03, 1.47), (1.95, 1.55), (cx1 + 0.25, 1.76),
                   (cx1 - 0.02, 1.78)], -0.52, 0.52, "XZ", mi=0)
    hood = new_obj("hood", bm, coll, [M["paint"]], smooth_angle=30.0)
    set_bevel_weights(hood, lambda a, b: 1.0 if (abs(abs(a.y) - 0.52) < 1e-4 and abs(abs(b.y) - 0.52) < 1e-4
                                                  and a.z > 1.4 and b.z > 1.4) else 0.0)
    bevel(hood, 0.08, 4, limit="WEIGHT", name="round")
    bevel(hood, 0.012, 1, angle=30)
    parts.append(hood)
    bm = bmesh.new()
    add_box_mm(bm, 2.025, 2.045, -0.40, 0.40, 1.10, 1.44, mi=1)
    for k in range(6):
        zk = 1.13 + 0.05 * k
        add_box_mm(bm, 2.04, 2.055, -0.38, 0.38, zk, zk + 0.02, mi=3)
    for s in (-1, 1):
        for k in range(4):
            zk = 1.20 + 0.06 * k
            add_box_mm(bm, 1.30, 1.75, s * 0.52 - 0.006, s * 0.52 + 0.006, zk, zk + 0.025, mi=1)
        add_box_mm(bm, 1.92, 2.05, min(s * 0.36, s * 0.50), max(s * 0.36, s * 0.50), 1.30, 1.42, mi=3)
        add_box_mm(bm, 1.95, 2.06, min(s * 0.40, s * 0.48), max(s * 0.40, s * 0.48), 1.04, 1.09, mi=5)
        add_box_mm(bm, -1.815, -1.80, min(s * 0.36, s * 0.52), max(s * 0.36, s * 0.52), 1.20, 1.32, mi=4)
    add_cyl_between(bm, (1.05, -0.30, 1.70), (1.05, -0.30, 2.40), 0.05, 14, mi=3)
    add_revolve(bm, [(0.0, 2.40), (0.06, 2.40), (0.065, 2.44), (0.0, 2.45)], 14, T(1.05, -0.30, 0), mi=3)
    add_cyl_between(bm, (1.05, 0.30, 1.70), (1.05, 0.30, 2.05), 0.07, 14, mi=3)
    add_cyl(bm, 0.10, 0.16, 16, T(1.05, 0.30, 2.12), mi=3)
    trim = new_obj("hood_trim", bm, coll, [M["paint"], M["dark"], M["steel"], M["black_plastic"],
                                           M["lens_red"], M["lens_amber"]])
    parts.append(trim)
    bm = bmesh.new()
    for s in (-1, 1):
        add_box_mm(bm, 2.05, 2.062, min(s * 0.375, s * 0.485), max(s * 0.375, s * 0.485), 1.315, 1.405, mi=0)
    glass.append(new_obj("head_lenses", bm, coll, [M["lens"]]))
    eo = empty("exhaust_outlet", coll, (1.05, -0.30, 2.46))
    set_role(eo, "exhaust")
    marker("exhaust", (1.05, -0.30, 2.46), coll)

    # ---------------------------------------------------------------- mudguards
    bm = bmesh.new()
    for s in (-1, 1):
        mudguard(bm, rw[0], rw[2], 0.80, 12.0, 168.0, min(s * 0.70, s * 1.17), max(s * 0.70, s * 1.17), 0)
        mudguard(bm, fw[0], fw[2], 0.63, 25.0, 155.0, min(s * 0.74, s * 1.12), max(s * 0.74, s * 1.12), 0)
        add_box_mm(bm, fw[0] - 0.05, fw[0] + 0.05, min(s * 0.58, s * 0.76), max(s * 0.58, s * 0.76), 0.62, 1.15, mi=1)
    guards = new_obj("mudguards", bm, coll, [M["paint"], M["dark"]], smooth_angle=40.0, recalc=False)
    parts.append(guards)

    # ---------------------------------------------------------------- cab (ROPS) + interior
    bm = bmesh.new()
    add_box_mm(bm, cx0, cx1, -chw, chw, cfl - 0.05, cfl, mi=1)
    for xx in (cx0 + 0.035, -0.30, cx1 - 0.035):
        for s in (-1, 1):
            add_box_mm(bm, xx - 0.035, xx + 0.035, min(s * chw, s * (chw - 0.07)), max(s * chw, s * (chw - 0.07)),
                       cfl, croof, mi=1)
    for s in (-1, 1):
        add_box_mm(bm, cx0, cx1, min(s * chw, s * (chw - 0.02)), max(s * chw, s * (chw - 0.02)), cfl, cfl + 0.22, mi=1)
        add_box_mm(bm, cx0, cx1, min(s * chw, s * (chw - 0.04)), max(s * chw, s * (chw - 0.04)), 2.02, 2.05, mi=1)
    add_box_mm(bm, cx1 - 0.04, cx1, -chw, chw, cfl, cfl + 0.30, mi=1)
    add_box_mm(bm, cx0, cx0 + 0.04, -chw, chw, cfl, cfl + 0.45, mi=1)
    add_box_mm(bm, cx0 - 0.07, cx1 + 0.07, -chw - 0.07, chw + 0.07, croof, croof + 0.07, mi=0)
    add_box_mm(bm, cx0 - 0.02, cx1 + 0.02, -chw - 0.02, chw + 0.02, croof - 0.04, croof, mi=1)
    for s in (-1, 1):
        add_cyl_between(bm, (cx1, s * (chw + 0.03), 2.25), (cx1 + 0.12, s * (chw + 0.22), 2.30), 0.012, 6, mi=1)
        add_box(bm, (0.04, 0.12, 0.20), T(cx1 + 0.13, s * (chw + 0.24), 2.30), mi=3)
    for (xx, d) in ((cx1 + 0.02, 1), (cx0 - 0.02, -1)):
        for s in (-1, 1):
            add_box_mm(bm, min(xx, xx + 0.08 * d), max(xx, xx + 0.08 * d), s * 0.42 - 0.06, s * 0.42 + 0.06,
                       croof + 0.07, croof + 0.15, mi=3)
    hx, hy, hz = BH["seat_hip"]
    add_box_mm(bm, hx - 0.12, hx + 0.12, -0.14, 0.14, cfl, hz - 0.20, mi=1)
    add_box_mm(bm, hx - 0.20, hx + 0.22, -0.25, 0.25, hz - 0.20, hz - 0.075, mi=4)
    add_box(bm, (0.10, 0.48, 0.55), T(hx - 0.25, 0, hz + 0.20) @ R(-0.18, "Y"), mi=4)
    for s in (-1, 1):
        add_box_mm(bm, hx - 0.12, hx + 0.20, min(s * 0.27, s * 0.31), max(s * 0.27, s * 0.31), hz - 0.03, hz + 0.02, mi=4)
    add_box_mm(bm, 0.16, cx1 - 0.04, -0.30, 0.30, cfl, 1.66, mi=3)
    add_prism(bm, [(0.16, 1.66), (cx1 - 0.04, 1.66), (cx1 - 0.04, 1.72), (0.24, 1.74)], -0.30, 0.30, "XZ", mi=3)
    for (xx, yy) in ((-0.20, -0.42), (-0.30, -0.42), (-0.20, 0.42)):
        add_cyl_between(bm, (xx, yy, cfl + 0.30), (xx - 0.03, yy, cfl + 0.55), 0.01, 6, mi=2)
        add_sphere(bm, 0.025, T(xx - 0.03, yy, cfl + 0.56), mi=3, u=8, v=5)
        add_box_mm(bm, xx - 0.08, xx + 0.08, yy - 0.06, yy + 0.06, cfl, cfl + 0.30, mi=3)
    cab = new_obj("cab", bm, coll, [M["paint"], M["dark"], M["steel"], M["black_plastic"], M["seat"]])
    bevel(cab, 0.008, 1, angle=40)
    parts.append(cab)
    col, sw = site_steering_wheel(coll, M, (0.315, 0.0, 1.715), (0.125, 0.0, 1.93))
    parts.append(col)
    bm = bmesh.new()
    gz1 = croof - 0.03
    add_box_mm(bm, cx1 - 0.012, cx1 + 0.002, -chw + 0.03, chw - 0.03, cfl + 0.30, gz1, mi=0)
    add_box_mm(bm, cx0 - 0.002, cx0 + 0.012, -chw + 0.03, chw - 0.03, cfl + 0.45, gz1, mi=0)
    for s in (-1, 1):
        add_box_mm(bm, cx0 + 0.03, cx1 - 0.03, min(s * chw, s * (chw - 0.012)), max(s * chw, s * (chw - 0.012)),
                   cfl + 0.22, gz1, mi=0)
    glass.append(new_obj("cab_glass", bm, coll, [M["glass"]]))
    bm = bmesh.new()
    for (xx, d) in ((cx1 + 0.02, 1), (cx0 - 0.02, -1)):
        for s in (-1, 1):
            x0 = xx + 0.08 * d
            add_box_mm(bm, min(x0, x0 + 0.006 * d), max(x0, x0 + 0.006 * d), s * 0.42 - 0.05, s * 0.42 + 0.05,
                       croof + 0.08, croof + 0.14, mi=0)
    glass.append(new_obj("worklight_lenses", bm, coll, [M["lens"]]))
    site_beacon(coll, M, (cx0 + 0.12, 0.55, croof + 0.07), parts)

    # ---------------------------------------------------------------- front loader (static carry pose)
    bm = bmesh.new()
    T0 = (cx1 - 0.05, 1.98)
    BP = (2.28, 0.62)
    for s in (-1, 1):
        yy = s * 0.98
        add_prism(bm, [(cx1 - 0.22, 1.05), (cx1 + 0.12, 1.05), (cx1 + 0.06, 2.05), (cx1 - 0.16, 2.08)],
                  min(yy - 0.07, yy + 0.07), max(yy - 0.07, yy + 0.07), "XZ", mi=0)
        arm = fillet([(T0[0], yy, T0[1]), (1.78, yy, 1.62), (BP[0], yy, BP[1])], 0.45, 6)
        add_sweep(bm, arm, rrect2d(0.12, 0.26, 0.03, 2), mi=0, up=(0, 1, 0))
        for (px, pz) in (T0, BP):
            add_cyl_between(bm, (px, yy - 0.10, pz), (px, yy + 0.10, pz), 0.045, 12, mi=2)
        ram(bm, (cx1 + 0.08, yy, 1.18), (1.42, yy, 1.70), 0.06, 0, 2)
        ram(bm, (1.62, yy * 0.86, 1.78), (2.18, yy * 0.86, 1.30), 0.045, 0, 2)
    add_cyl_between(bm, (2.15, -0.98, 0.83), (2.15, 0.98, 0.83), 0.065, 16, mi=0)
    add_cyl_between(bm, (1.66, -0.98, 1.66), (1.66, 0.98, 1.66), 0.05, 14, mi=0)
    shell = [(2.30, 1.36), (2.20, 1.24), (2.17, 0.95), (2.17, 0.55), (2.22, 0.36), (2.34, 0.29),
             (2.60, 0.34), (2.81, 0.42)]
    nrm = [(0.7, -0.7), (1, 0), (1, 0), (1, 0), (0.7, 0.7), (0.3, 1), (0, 1), (-0.2, 1)]
    inner = [(x + 0.028 * nx, z + 0.028 * nz) for (x, z), (nx, nz) in zip(shell, nrm)]
    add_prism(bm, shell + list(reversed(inner)), -1.15, 1.15, "XZ", mi=0)
    side = shell + [(2.50, 1.32)]
    for s in (-1, 1):
        add_prism(bm, side, min(s * 1.150, s * 1.175), max(s * 1.150, s * 1.175), "XZ", mi=0)
    add_box_mm(bm, 2.24, 2.36, -1.15, 1.15, 1.32, 1.40, mi=0)
    add_prism(bm, [(2.58, 0.33), (2.815, 0.41), (2.815, 0.44), (2.58, 0.37)], -1.15, 1.15, "XZ", mi=2)
    # UWB posts on the bucket's top corners (rx_0 / rx_1 at x 2.71)
    for (mx, my) in BH["rx"][:2]:
        add_cyl_between(bm, (mx, my, 0.68), (mx, my, BH["rx_z"][0] - 0.005), 0.022, 8, mi=1)
        add_box_mm(bm, mx - 0.06, mx + 0.06, my - 0.075, my + 0.075, BH["rx_z"][0] - 0.015, BH["rx_z"][0], mi=1)
    loader = new_obj("loader", bm, coll, [M["paint"], M["dark"], M["steel"]], smooth_angle=40.0)
    bevel(loader, 0.008, 1, angle=40)
    parts.append(loader)

    # ---------------------------------------------------------------- sideshift rail, kingpost, rear mast
    hyo = BH["hoe_y"]
    Px, Pz = BH["P"]
    bm = bmesh.new()
    for (z0, z1) in ((0.95, 1.10), (1.40, 1.55)):
        add_box_mm(bm, -1.92, -1.80, -1.00, 1.00, z0, z1, mi=0)
    for s in (-1, 1):
        add_box_mm(bm, -1.92, -1.80, s * 1.00 - 0.04, s * 1.00 + 0.04, 0.95, 1.55, mi=0)
    add_box_mm(bm, -2.10, -1.92, hyo - 0.24, hyo + 0.24, 0.82, 1.50, mi=0)   # swing casting
    add_cyl(bm, 0.15, 0.10, 16, T(-2.00, hyo, 1.55), mi=1)
    for s in (-1, 1):
        add_box_mm(bm, -2.16, -1.95, hyo + s * 0.15 - 0.025, hyo + s * 0.15 + 0.025, 0.90, 1.24, mi=0)
    add_cyl_between(bm, (Px, hyo - 0.20, Pz), (Px, hyo + 0.20, Pz), 0.055, 12, mi=1)
    # rear UWB post (centre line, left of the hoe): bracket off the rail, post up to the receiver
    add_box_mm(bm, -2.76, -1.92, -0.05, 0.05, 1.42, 1.52, mi=2)
    add_cyl_between(bm, (-2.71, 0, 1.50), (-2.71, 0, BH["rx_z"][2] - 0.005), 0.035, 10, mi=2)
    add_box_mm(bm, -2.77, -2.65, -0.075, 0.075, BH["rx_z"][2] - 0.02, BH["rx_z"][2], mi=2)
    rearp = new_obj("rear_frame", bm, coll, [M["paint"], M["steel"], M["dark"]])
    bevel(rearp, 0.008, 1, angle=40)
    parts.append(rearp)

    # ---------------------------------------------------------------- UWB receivers
    for i, (mx, my) in enumerate(BH["rx"]):
        site_uwb(coll, M, i, (mx, my, BH["rx_z"][i]), PI if i == 2 else 0.0, parts, leds)

    # ---------------------------------------------------------------- hoe (tool rig)
    P = V((Px, hyo, Pz))
    phi0, psi0, chi0 = BH["phi0"], BH["psi0"], BH["chi0"]
    ub = dir2(phi0)
    nf = dir2(phi0 - 90.0)                   # boom front (hump) side at rest
    K = P + ub * BH["Lb"]
    ud = dir2(psi0)
    D = K + ud * BH["Ld"]
    knee = P + ub * (BH["Lb"] * BH["knee"]) + nf * BH["bulge"]
    # boom: banana sweep (hump toward the cab), rams along its front
    bm = bmesh.new()
    path = fillet([P - ub * 0.10, knee, K + (K - knee).normalized() * 0.12], 0.7, 8)
    n = len(path)
    scales = [1.0 - 0.18 * (k / (n - 1)) for k in range(n)]
    add_sweep(bm, path, rrect2d(0.22, 0.40, 0.05, 2), mi=0, up=(0, 1, 0), scales=scales)
    for c in (P, K):
        add_cyl_between(bm, c + V((0, -0.16, 0)), c + V((0, 0.16, 0)), 0.065, 12, mi=1)
    ram(bm, P + ub * 0.12 + nf * 0.24, P + ub * 1.05 + nf * 0.42, 0.065, 0, 1, split=0.55)          # boom ram
    ram(bm, P + ub * 1.30 + nf * 0.50, K + ub * 0.10 + nf * 0.16, 0.055, 0, 1, split=0.55)          # crowd ram
    boom = new_obj("hoe_boom", bm, coll, [M["paint"], M["steel"]], smooth_angle=40.0)
    at_pivot(boom, P)
    set_role(boom, "tool", tool="a", axis="z", min=0.0, max=round(math.radians(BH["A"]), 4))
    knuckle = empty("hoe_knuckle", coll, tuple(K))
    set_role(knuckle, "tool", tool="c", axis="z", min=0.0, max=round(-math.radians(BH["C"]), 4))
    parent_keep(knuckle, boom)
    # dipper (stick) with a short horn above the nose pin, bucket ram and link on its outer side
    nd = dir2(psi0 - 90.0)                   # dipper outer side (away from the boom)
    bm = bmesh.new()
    horn = K - ud * BH["horn"] + nd * 0.04
    add_sweep(bm, [horn, K, D + ud * 0.06], rrect2d(0.20, 0.28, 0.04, 2), mi=0, up=(0, 1, 0),
              scales=[0.9, 1.0, 0.78])
    add_cyl_between(bm, D + V((0, -0.15, 0)), D + V((0, 0.15, 0)), 0.05, 12, mi=1)
    ram(bm, horn + nd * 0.16, D - ud * 0.34 + nd * 0.20, 0.05, 0, 1, split=0.6)                      # bucket ram
    for s in (-1, 1):
        add_cyl_between(bm, D - ud * 0.30 + nd * 0.20 + V((0, s * 0.07, 0)), D - ud * 0.02 + nd * 0.17 + V((0, s * 0.07, 0)),
                        0.022, 8, mi=1)
    dipper = new_obj("hoe_dipper", bm, coll, [M["paint"], M["steel"]], smooth_angle=40.0)
    at_pivot(dipper, K)
    set_role(dipper, "tool", tool="b", axis="z", min=0.0, max=round(math.radians(BH["B"]), 4))
    parent_keep(dipper, knuckle)
    # bucket (0.6 m wide): shell polygon in (s along pivot->teeth, t toward the mouth)
    e1 = dir2(chi0)
    e2 = dir2(chi0 + 90.0)

    def B2(s, t):
        p = D + e1 * s + e2 * t
        return (p.x, p.z)
    outer = [(0.02, 0.16), (-0.02, -0.06), (0.10, -0.30), (0.36, -0.42), (0.62, -0.34), (0.80, -0.14), (0.86, -0.04)]
    inner_ = [(0.05, 0.13), (0.02, -0.05), (0.12, -0.27), (0.36, -0.385), (0.60, -0.31), (0.77, -0.13), (0.83, -0.04)]
    bm = bmesh.new()
    y0, y1 = hyo - 0.30, hyo + 0.30
    add_prism(bm, [B2(*q) for q in outer] + [B2(*q) for q in reversed(inner_)], y0, y1, "XZ", mi=0)
    sidep = [B2(*q) for q in outer] + [B2(0.40, 0.10)]
    for (a0, a1) in ((y0 - 0.02, y0), (y1, y1 + 0.02)):
        add_prism(bm, sidep, a0, a1, "XZ", mi=0)
    tdir = (e1 * 0.8 + e2 * 0.6).normalized()
    tp = D + e1 * 0.85 + e2 * -0.03
    for k in range(5):
        ty = y0 + 0.06 + k * (0.48 / 4)
        add_cyl_between(bm, (tp.x, ty, tp.z), (tp.x + tdir.x * 0.13, ty, tp.z + tdir.z * 0.13), 0.035, 6, mi=1,
                        r2=0.012)
    for s in (-1, 1):                                                          # ears
        add_box_mm(bm, -0.07, 0.07, -0.012, 0.012, -0.08, 0.10,
                   M=T(D.x, hyo + s * 0.10, D.z) @ R(-math.radians(chi0 - 270.0), "Y"), mi=0)
    bucket = new_obj("hoe_bucket", bm, coll, [M["paint"], M["dark"]], smooth_angle=40.0)
    at_pivot(bucket, D)
    set_role(bucket, "tool", tool="b", axis="z", min=0.0, max=round(math.radians(BH["Bb"]), 4))
    parent_keep(bucket, dipper)

    # ---------------------------------------------------------------- stabilisers (tool c)
    sx, sy, sz = BH["stab"]
    Ls = BH["stab_len"]
    dep = math.radians(BH["stab_deg"])
    for s, nm in ((1, "stabiliser_l"), (-1, "stabiliser_r")):
        S0 = V((sx, s * sy, sz))
        bm = bmesh.new()
        add_box_mm(bm, sx - 0.08, sx + 0.08, s * sy - 0.08, s * sy + 0.08, sz - 0.10, sz + Ls - 0.05, mi=0)
        add_cyl_between(bm, (sx - 0.12, s * sy, sz + 0.25), (sx - 0.12, s * sy, sz + Ls - 0.25), 0.04, 10, mi=1)
        add_cyl_between(bm, (sx - 0.15, s * sy, sz), (sx + 0.15, s * sy, sz), 0.07, 12, mi=1)
        pad_rot = R(s * dep - s * PI, "X")
        pc = V((sx, s * sy, sz + Ls))
        add_box(bm, (0.36, 0.30, 0.05), T(*pc) @ pad_rot, mi=1)
        add_box(bm, (0.12, 0.12, 0.10), T(*(pc + (pad_rot @ V((0, 0, 0.06))))) @ pad_rot, mi=0)
        leg = new_obj(nm, bm, coll, [M["paint"], M["dark"]], smooth_angle=40.0)
        bevel(leg, 0.008, 1, angle=40)
        at_pivot(leg, S0)
        set_role(leg, "tool", tool="c", axis="x", min=0.0, max=round(-s * dep, 4))

    # ---------------------------------------------------------------- wheels
    site_wheels(coll, M, (rw[0], rw[1], rw[2]), (fw[0], fw[1], fw[2]), "#e3ab14",
                (BH["rW"], 0.33, 0.05, 18, 52, 0.28), (BH["fW"], 0.24, 0.04, 16, 44, 0.12))

    # ---------------------------------------------------------------- finalize
    join(parts, "body")
    g = join(glass, "glass")
    set_role(g, "glass")
    lj = join(leds, "uwb_leds")
    set_role(lj, "rx_led")
    marker("seat_hip", BH["seat_hip"], coll)
    marker("seat_foot", BH["seat_foot"], coll)
    marker("cam_seat", (hx + 0.085, 0.0, hz + 0.705), coll)


CR = {
    "rw": (-2.45, 0.995, 0.78), "fw": (2.55, 0.995, 0.78), "W": 0.60,
    "rx": [(5.65, 1.20), (5.65, -1.20), (-5.65, 0.0)],
    "rx_z": 3.45,                                  # module base (marker = 3.50 m, SPEC 3.2)
    "boom_foot": (-1.90, 3.00), "pivot": (6.50, 7.00), "L": 4.0, "attach": 1.25,
    "cab": (-0.35, 1.95, 0.48, 1.26, 2.18, 3.42),    # x0, x1, y0, y1, floor z, roof z
    "seat_hip": (0.55, 0.87, 2.60), "seat_foot": (1.10, 0.87, 2.27),
}


def build_wrecking_crane(coll):
    """Rough-terrain crane (generic, white with orange stripes): 2-axle carrier, superstructure with
    an offset cab, telescopic box boom over the front (static node "boom"), hoist rope to a hanging
    steel wrecking ball. pendulum_pivot at the boom head (x 6.5, z 7.0), L 4.0 m, swing_min -3.14."""
    M = materials_site("#e4e2da", "#ec6a1c")
    parts, glass, leds = [], [], []
    rw, fw = CR["rw"], CR["fw"]
    mats = [M["paint"], M["dark"], M["steel"], M["black_plastic"], M["stripe"]]   # 0..4

    # ---------------------------------------------------------------- carrier
    bm = bmesh.new()
    add_box_mm(bm, -4.70, 5.05, -0.56, 0.56, 0.72, 1.45, mi=1)
    add_box_mm(bm, -4.70, 5.10, -1.28, 1.28, 1.62, 1.80, mi=0)
    add_box_mm(bm, -4.70, 5.10, -1.30, 1.30, 1.56, 1.62, mi=4)
    for xc in (rw[0], fw[0]):
        for s in (-1, 1):
            mudguard(bm, xc, rw[2], 0.92, 12.0, 168.0, min(s * 0.66, s * 1.30), max(s * 0.66, s * 1.30), 4, 0.03)
    for s in (-1, 1):
        add_box_mm(bm, -1.45, 1.55, min(s * 0.62, s * 1.27), max(s * 0.62, s * 1.27), 0.80, 1.56, mi=0)
        add_box_mm(bm, -1.40, 1.50, min(s * 1.27, s * 1.29), max(s * 1.27, s * 1.29), 1.20, 1.28, mi=4)
        for xx in (-0.70, 0.40):
            add_box_mm(bm, xx, xx + 0.40, min(s * 1.27, s * 1.285), max(s * 1.27, s * 1.285), 1.00, 1.04, mi=3)
        add_box_mm(bm, -1.40, 1.50, min(s * 1.29, s * 1.30), max(s * 1.29, s * 1.30), 0.86, 0.90, mi=2)  # step
    for xc in (4.05, -3.95):
        add_box_mm(bm, xc - 0.32, xc + 0.32, -1.24, 1.24, 0.82, 1.50, mi=0)
        add_box_mm(bm, xc - 0.33, xc + 0.33, -1.25, 1.25, 1.30, 1.38, mi=4)
        for s in (-1, 1):
            add_cyl_between(bm, (xc, s * 1.10, 0.50), (xc, s * 1.10, 1.55), 0.10, 14, mi=1)
            add_cyl(bm, 0.19, 0.05, 16, T(xc, s * 1.10, 0.47), mi=1)
    add_box_mm(bm, 5.05, 5.75, -1.22, 1.22, 0.78, 1.32, mi=1)
    add_box_mm(bm, 5.10, 5.70, -1.20, 1.20, 1.32, 1.62, mi=0)
    add_box_mm(bm, 5.70, 5.75, -1.10, 1.10, 1.36, 1.56, mi=4)
    for s in (-1, 1):
        add_box_mm(bm, 5.70, 5.75, min(s * 0.50, s * 0.90), max(s * 0.50, s * 0.90), 1.10, 1.22, mi=3)
        add_box_mm(bm, -5.12, -5.08, min(s * 0.70, s * 1.00), max(s * 0.70, s * 1.00), 1.00, 1.12, mi=3)
    add_box_mm(bm, -5.10, -4.70, -1.20, 1.20, 0.78, 1.30, mi=1)
    for xc in (rw[0], fw[0]):
        add_cyl_between(bm, (xc, -0.72, rw[2]), (xc, 0.72, rw[2]), 0.12, 16, mi=1)
        for s in (-1, 1):
            add_cyl_between(bm, (xc, s * 0.62, rw[2]), (xc, s * 0.72, rw[2]), 0.24, 20, mi=1, r2=0.17)
    # front receiver masts on the deck corners (SPEC 3.2: receivers at 3.5 m)
    for (mx, my) in CR["rx"][:2]:
        add_box_mm(bm, mx - 0.08, mx + 0.08, my - 0.08, my + 0.08, 1.62, 1.68, mi=1)
        add_cyl_between(bm, (mx, my, 1.68), (mx, my, CR["rx_z"] - 0.005), 0.032, 10, mi=1)
        add_box_mm(bm, mx - 0.06, mx + 0.06, my - 0.075, my + 0.075, CR["rx_z"] - 0.02, CR["rx_z"], mi=1)
    carrier = new_obj("carrier", bm, coll, mats, smooth_angle=40.0)
    bevel(carrier, 0.012, 1, angle=40)
    parts.append(carrier)

    # ---------------------------------------------------------------- superstructure + counterweight
    bm = bmesh.new()
    add_cyl(bm, 1.05, 0.20, 32, T(-0.60, 0, 1.90), mi=1)
    add_box_mm(bm, -4.00, 1.10, -1.18, 1.18, 2.00, 2.18, mi=0)
    add_box_mm(bm, -3.95, -1.00, -1.18, -0.45, 2.18, 3.05, mi=0)
    add_box_mm(bm, -3.90, -1.05, -1.19, -1.18, 2.50, 2.62, mi=4)
    for k in range(6):
        add_box_mm(bm, -3.6 + 0.3 * k, -3.45 + 0.3 * k, -1.195, -1.18, 2.30, 2.45, mi=3)
    for s in (-1, 1):
        add_prism(bm, [(-2.60, 2.18), (-1.20, 2.18), (-1.55, 3.30), (-2.25, 3.35)],
                  min(s * 0.40, s * 0.46), max(s * 0.40, s * 0.46), "XZ", mi=0)
    bx, bz = CR["boom_foot"]
    add_cyl_between(bm, (bx, -0.50, bz), (bx, 0.50, bz), 0.08, 14, mi=2)
    add_cyl_between(bm, (-3.00, -0.36, 2.70), (-3.00, 0.36, 2.70), 0.36, 24, mi=1)
    for s in (-1, 1):
        add_cyl_between(bm, (-3.00, s * 0.36, 2.70), (-3.00, s * 0.40, 2.70), 0.46, 24, mi=0)
    add_box_mm(bm, -5.75, -3.95, -1.16, 1.16, 2.10, 3.28, mi=0)                # counterweight
    for k in range(5):
        yc = -0.92 + 0.46 * k
        add_prism(bm, [(yc - 0.12, 2.25), (yc + 0.08, 2.25), (yc + 0.26, 3.12), (yc + 0.06, 3.12)],
                  -5.758, -5.748, "YZ", mi=4)
    add_cyl_between(bm, (-5.65, 0, 3.28), (-5.65, 0, CR["rx_z"] - 0.005), 0.032, 10, mi=1)   # rear rx post
    add_box_mm(bm, -5.71, -5.59, -0.075, 0.075, CR["rx_z"] - 0.02, CR["rx_z"], mi=1)
    ram(bm, (0.70, 0, 2.18), (1.45, 0, 4.22), 0.16, 0, 2, split=0.55)            # luffing ram (static)
    add_box_mm(bm, 0.45, 0.95, -0.30, 0.30, 2.08, 2.30, mi=1)
    sup = new_obj("superstructure", bm, coll, mats, smooth_angle=40.0)
    bevel(sup, 0.012, 1, angle=40)
    parts.append(sup)

    # ---------------------------------------------------------------- cab: lower shell, posts, roof, glass
    cx0, cx1, cy0, cy1, cfl, croof = CR["cab"]
    wz0 = cfl + 0.55                         # window line
    fb, ft = (cx1 + 0.08, wz0), (cx1 - 0.08, croof - 0.10)      # windscreen bottom / top (leaning)
    bm = bmesh.new()
    lower = [(cx0, cfl - 0.12), (cx1 - 0.10, cfl - 0.12), fb, (cx0, wz0)]
    for (a0, a1) in ((cy0, cy0 + 0.03), (cy1 - 0.03, cy1)):                                  # hollow lower body
        add_prism(bm, lower, a0, a1, "XZ", mi=0)
    add_box_mm(bm, cx0, cx1 - 0.10, cy0, cy1, cfl - 0.12, cfl, mi=1)                          # floor
    add_prism(bm, [(cx1 - 0.10, cfl - 0.12), fb, (fb[0] - 0.03, fb[1]), (cx1 - 0.13, cfl - 0.12)], cy0, cy1, "XZ",
              mi=0)                                                                           # front panel
    add_box_mm(bm, cx0, cx0 + 0.04, cy0, cy1, cfl - 0.12, wz0, mi=0)                          # rear lower wall
    add_prism(bm, [(cx0, croof - 0.10), ft, (ft[0] - 0.10, croof), (cx0, croof)], cy0 - 0.02, cy1 + 0.02, "XZ", mi=0)
    for yy in (cy0, cy1):
        add_sweep(bm, [V((fb[0] - 0.02, yy, fb[1])), V((ft[0] - 0.02, yy, ft[1]))], rrect2d(0.06, 0.06, 0.01, 1),
                  mi=0, up=(0, 1, 0))
        add_box_mm(bm, cx0, cx0 + 0.06, yy - 0.03, yy + 0.03, wz0, croof - 0.10, mi=0)
        add_box_mm(bm, 0.75, 0.81, yy - 0.03, yy + 0.03, wz0, croof - 0.10, mi=0)               # door post
    add_box_mm(bm, cx0, cx0 + 0.04, cy0, cy1, wz0, croof - 0.10, mi=0)                        # rear wall
    add_box_mm(bm, cx0 + 0.05, cx1 - 0.10, cy1 - 0.002, cy1 + 0.004, wz0 - 0.10, wz0 - 0.04, mi=4)
    add_box_mm(bm, cx0 + 0.05, cx1 - 0.10, cy0 - 0.004, cy0 + 0.002, wz0 - 0.10, wz0 - 0.04, mi=4)
    add_cyl_between(bm, (cx1 - 0.12, cy1, 2.95), (cx1 + 0.06, cy1 + 0.0, 3.00), 0.012, 6, mi=1)
    add_box(bm, (0.04, 0.07, 0.22), T(cx1 + 0.08, cy1 + 0.0, 3.00), mi=3)                    # mirror
    hx, hy, hz = CR["seat_hip"]
    add_box_mm(bm, hx - 0.12, hx + 0.12, hy - 0.14, hy + 0.14, cfl, hz - 0.20, mi=1)
    add_box_mm(bm, hx - 0.20, hx + 0.22, hy - 0.24, hy + 0.24, hz - 0.20, hz - 0.075, mi=5)
    add_box(bm, (0.10, 0.46, 0.55), T(hx - 0.25, hy, hz + 0.20) @ R(-0.18, "Y"), mi=5)
    add_box_mm(bm, cx1 - 0.50, cx1 - 0.08, hy - 0.30, hy + 0.30, cfl, wz0 - 0.02, mi=3)        # dash
    for (xx, yy) in ((hx + 0.05, hy - 0.30), (hx + 0.05, hy + 0.30)):                       # joysticks
        add_box_mm(bm, xx - 0.12, xx + 0.12, yy - 0.05, yy + 0.05, cfl, hz - 0.02, mi=3)
        add_cyl_between(bm, (xx + 0.05, yy, hz - 0.02), (xx + 0.05, yy, hz + 0.12), 0.012, 6, mi=2)
        add_sphere(bm, 0.025, T(xx + 0.05, yy, hz + 0.14), mi=3, u=8, v=5)
    cab = new_obj("cab", bm, coll, [M["paint"], M["dark"], M["steel"], M["black_plastic"], M["stripe"], M["seat"]],
                  smooth_angle=35.0)
    bevel(cab, 0.012, 1, angle=35)
    parts.append(cab)
    col, sw = site_steering_wheel(coll, M, (hx + 0.815, hy, hz + 0.062), (hx + 0.625, hy, hz + 0.277))
    parts.append(col)
    bm = bmesh.new()
    add_prism(bm, [(fb[0] - 0.01, fb[1]), (fb[0] + 0.004, fb[1]), (ft[0] + 0.004, ft[1]), (ft[0] - 0.01, ft[1])],
              cy0 + 0.03, cy1 - 0.03, "XZ", mi=0)
    for yy in (cy0, cy1):
        add_prism(bm, [(cx0 + 0.06, wz0), (fb[0] - 0.05, wz0), (ft[0] - 0.05, ft[1]), (cx0 + 0.06, croof - 0.10)],
                  yy - 0.004, yy + 0.004, "XZ", mi=0)
    glass.append(new_obj("cab_glass", bm, coll, [M["glass"]]))
    bm = bmesh.new()
    for s in (-1, 1):
        add_box_mm(bm, 5.75, 5.758, min(s * 0.52, s * 0.88), max(s * 0.52, s * 0.88), 1.12, 1.20, mi=0)
    glass.append(new_obj("head_lenses", bm, coll, [M["lens"]]))
    site_beacon(coll, M, (cx0 + 0.25, cy1 - 0.18, croof), parts)
    eo = empty("exhaust_outlet", coll, (-1.40, -1.00, 3.62))
    set_role(eo, "exhaust")
    marker("exhaust", (-1.40, -1.00, 3.62), coll)
    bm = bmesh.new()
    add_cyl_between(bm, (-1.40, -1.00, 3.05), (-1.40, -1.00, 3.60), 0.055, 12, mi=0)
    add_revolve(bm, [(0.0, 3.58), (0.07, 3.58), (0.075, 3.62), (0.0, 3.63)], 12, T(-1.40, -1.00, 0), mi=0)
    parts.append(new_obj("exhaust_stack", bm, coll, [M["black_plastic"]]))

    # ---------------------------------------------------------------- boom (static node)
    B0 = V((bx, 0.0, bz))
    PV = V((CR["pivot"][0], 0.0, CR["pivot"][1]))
    SH = PV - V((0.28, 0.0, 0.0))                       # head sheave centre (rope leaves at x = 6.5)
    ub = (SH - B0).normalized()
    Lb = (SH - B0).length
    nb = V((-ub.z, 0.0, ub.x))
    bm = bmesh.new()
    secs = [(0.00, 4.60, 0.78, 0.68), (4.40, 7.30, 0.64, 0.56), (7.10, Lb - 0.40, 0.52, 0.46)]
    for (s0, s1, hh, ww) in secs:
        add_sweep(bm, [B0 + ub * s0, B0 + ub * s1], rrect2d(ww, hh, 0.07, 2), mi=0, up=(0, 1, 0))
    for (s0, hh, ww) in ((4.25, 0.80, 0.70), (7.15, 0.66, 0.58)):
        p = B0 + ub * s0
        add_sweep(bm, [p, p + ub * 0.14], rrect2d(ww, hh, 0.07, 2), mi=1, up=(0, 1, 0))
    add_sweep(bm, [B0 + ub * (Lb - 0.45), SH + ub * 0.05], rrect2d(0.50, 0.56, 0.05, 2), mi=1, up=(0, 1, 0))
    for yy in (-0.10, 0.10):
        add_cyl_between(bm, SH + V((0, yy - 0.035, 0)), SH + V((0, yy + 0.035, 0)), 0.29, 24, mi=2)
    for yy in (-0.25, 0.25):
        add_prism(bm, [(SH.x - 0.40, SH.z - 0.25), (SH.x + 0.12, SH.z - 0.12), (SH.x + 0.12, SH.z + 0.12),
                       (SH.x - 0.40, SH.z + 0.25)], yy - 0.02, yy + 0.02, "XZ", mi=1)
    add_cyl_between(bm, SH + V((0, -0.27, 0)), SH + V((0, 0.27, 0)), 0.05, 10, mi=2)
    add_cyl_between(bm, (-3.00, 0, 3.06), SH + nb * 0.29, 0.012, 6, mi=3)            # hoist rope
    boom = new_obj("boom", bm, coll, [M["paint"], M["stripe"], M["steel"], M["dark"]], smooth_angle=40.0)
    bevel(boom, 0.01, 1, angle=40)
    marker("hook", tuple(PV), coll)

    # ---------------------------------------------------------------- pendulum: rope + wrecking ball
    L = CR["L"]
    attach = CR["attach"]
    piv = empty("pendulum_pivot", coll, tuple(PV))
    set_role(piv, "pendulum_pivot", L=L, swing_min=-3.14)
    cable_len = L - attach
    bm = bmesh.new()
    for yy in (-0.05, 0.05):
        add_cyl_between(bm, (PV.x, yy, PV.z), (PV.x, yy * 0.6, PV.z - cable_len), 0.011, 6, mi=0)
    cable = new_obj("cable", bm, coll, [M["dark"]])
    parent_keep(cable, piv)
    set_role(cable, "cable", length=round(cable_len, 4))
    lz = PV.z - L                                       # ball centre
    hz2 = lz + attach                                   # rope end (top of the hook block)
    bm = bmesh.new()
    add_cyl(bm, 0.10, 0.10, 14, T(PV.x, 0, hz2 - 0.05), mi=1)
    add_sphere(bm, 0.19, T(PV.x, 0, hz2 - 0.27), mi=1, u=18, v=10)
    add_cyl(bm, 0.03, 0.10, 8, T(PV.x, 0, hz2 - 0.48), mi=0)
    add_torus(bm, 0.07, 0.022, 16, 8, T(PV.x, 0, hz2 - 0.60) @ ROT_Z_TO_Y, mi=0,
              arc=(math.radians(-250), math.radians(70)))
    for k in range(3):
        zc = hz2 - 0.69 - 0.105 * k
        add_torus(bm, 0.045, 0.013, 12, 6, T(PV.x, 0, zc) @ (ROT_Z_TO_Y if k % 2 == 0 else ROT_Z_TO_X), mi=0)
    add_box_mm(bm, PV.x - 0.05, PV.x + 0.05, -0.02, 0.02, lz + 0.24, lz + 0.38, mi=0)
    add_sphere(bm, 0.30, T(PV.x, 0, lz), mi=2, u=28, v=16)
    load = new_obj("load", bm, coll, [M["steel"], M["stripe"], M["dark"]], smooth_angle=55.0)
    at_pivot(load, (PV.x, 0.0, lz))
    set_role(load, "load", attach=attach, radius=0.30)
    parent_keep(load, piv)

    # ---------------------------------------------------------------- UWB receivers
    for i, (mx, my) in enumerate(CR["rx"]):
        site_uwb(coll, M, i, (mx, my, CR["rx_z"]), PI if i == 2 else 0.0, parts, leds)

    # ---------------------------------------------------------------- wheels (big RT tyres)
    site_wheels(coll, M, (rw[0], rw[1], rw[2]), (fw[0], fw[1], fw[2]), "#d8d8d0",
                (CR["W"], 0.34, 0.06, 20, 52, 0.10), (CR["W"], 0.34, 0.06, 20, 52, 0.10))

    # ---------------------------------------------------------------- finalize
    join(parts, "body")
    g = join(glass, "glass")
    set_role(g, "glass")
    lj = join(leds, "uwb_leds")
    set_role(lj, "rx_led")
    marker("seat_hip", CR["seat_hip"], coll)
    marker("seat_foot", CR["seat_foot"], coll)
    marker("cam_seat", (hx + 0.085, hy, hz + 0.705), coll)


# =============================================================================== previews (QA)

def preview(coll, name, outdir, ref=True):
    """Eevee previews: 3/4 front, side (left), 3/4 rear. QA only."""
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    try:
        scene.eevee.taa_render_samples = 32
    except Exception:
        pass
    scene.view_settings.view_transform = "AgX"
    w = bpy.data.worlds.new("pv_world")
    scene.world = w
    w.use_nodes = True
    bg = w.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (0.46, 0.60, 0.80, 1)
    bg.inputs["Strength"].default_value = 0.9
    sun = bpy.data.lights.new("pv_sun", "SUN")
    sun.energy = 4.0
    sun.angle = math.radians(3)
    so = bpy.data.objects.new("pv_sun", sun)
    scene.collection.objects.link(so)
    so.rotation_euler = (math.radians(40), math.radians(15), math.radians(35))
    gm = mat("pv_ground", "#8a7a62", roughness=0.95)
    bm = bmesh.new()
    add_box_mm(bm, -40, 40, -40, 40, -0.02, 0.0)
    g = new_obj("pv_ground", bm, scene.collection, [gm], smooth=False)
    for m in bpy.data.materials:
        if m.get("px_side", "front") != "double":
            m.use_backface_culling = True
    bpy.context.view_layer.update()
    lo = V((1e9, 1e9, 1e9))
    hi = V((-1e9, -1e9, -1e9))
    for o in coll.all_objects:
        if o.type == "MESH" and not o.hide_render:
            for c in o.bound_box:
                p = o.matrix_world @ V(c)
                lo = V((min(lo.x, p.x), min(lo.y, p.y), min(lo.z, p.z)))
                hi = V((max(hi.x, p.x), max(hi.y, p.y), max(hi.z, p.z)))
    if ref:
        rm = mat("pv_ref", "#9a9a9a", roughness=0.8)
        bm = bmesh.new()
        add_box_mm(bm, -0.2, 0.2, -0.15, 0.15, 0.0, 1.7)
        rb = new_obj("pv_ref", bm, scene.collection, [rm], smooth=False)
        rb.location = (lo.x - 0.6, (lo.y + hi.y) / 2, 0)
        lo.x -= 0.9
    ctr = (lo + hi) / 2
    size = (hi - lo).length
    cam = bpy.data.cameras.new("pv_cam")
    cam.lens = 45
    co = bpy.data.objects.new("pv_cam", cam)
    scene.collection.objects.link(co)
    scene.camera = co
    tgt = bpy.data.objects.new("pv_tgt", None)
    scene.collection.objects.link(tgt)
    tgt.location = ctr
    c = co.constraints.new("TRACK_TO")
    c.target = tgt
    c.track_axis = "TRACK_NEGATIVE_Z"
    c.up_axis = "UP_Y"
    dist = size * 1.25
    views = {"front34": (0.75, 0.62, 0.30), "side": (0.0, 1.0, 0.14), "rear34": (-0.78, -0.55, 0.32),
             "top": (0.0, 0.001, 1.0)}
    for vn, d in views.items():
        dv = V(d).normalized()
        co.location = ctr + dv * dist
        scene.render.filepath = os.path.join(outdir, "%s_%s.png" % (name, vn))
        bpy.ops.render.render(write_still=True)


# =============================================================================== main

def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


BUILDERS = {
    "tractor": lambda c: build_tractor(c, "green"),
    "tractor_orange": lambda c: build_tractor(c, "orange"),
    "tractor_loader": lambda c: build_tractor(c, "loader"),
    "pickup": build_pickup,
    "robot": build_robot,
    "backhoe_loader": build_backhoe_loader,
    "wrecking_crane": build_wrecking_crane,
}


def parse_args():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out = {"only": None, "out": os.path.join(PROJECT, "assets", "models"), "preview": None, "blend": None}
    i = 0
    while i < len(a):
        k = a[i].lstrip("-")
        if k in out and i + 1 < len(a):
            out[k] = a[i + 1]
            i += 2
        else:
            i += 1
    if out["only"]:
        out["only"] = [s.strip() for s in out["only"].split(",") if s.strip()]
    return out


def run(builders, default_out):
    args = parse_args()
    names = args["only"] or list(builders)
    results = []
    for name in names:
        if name not in builders:
            raise SystemExit("unknown model %s (have %s)" % (name, ", ".join(builders)))
        reset_scene()
        coll = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(coll)
        builders[name](coll)
        bpy.context.view_layer.update()
        out_js = os.path.join(args["out"] or default_out, name + ".js")
        st = export_pxm.export_collection(coll, name, out_js, EXPORT_OPTS)
        results.append((name, st["triangles"], st["vertices"], st["bytes"], st["bbox"], st["warnings"]))
        if args["blend"]:
            os.makedirs(args["blend"], exist_ok=True)
            bpy.ops.wm.save_as_mainfile(filepath=os.path.join(args["blend"], name + ".blend"), check_existing=False)
        if args["preview"]:
            os.makedirs(args["preview"], exist_ok=True)
            preview(coll, name, args["preview"])
    print("\n[build] summary")
    for (n, t, v, b, bb, w) in results:
        print("[build] %-16s %6d tris %6d verts %7.1f KB  bbox min %s max %s  warnings %d"
              % (n, t, v, b / 1024.0, bb["min"], bb["max"], len(w)))
    return results


if __name__ == "__main__":
    run(BUILDERS, os.path.join(PROJECT, "assets", "models"))
