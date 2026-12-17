"""selftest_scene.py - tiny Blender scene that exercises every PXM feature, then exports it.
Also builds the two construction machines (backhoe_loader, wrecking_crane) into <out>/../site_models
and asserts their roles, tool extras, markers and budgets (wf-construction SPEC 6.4).

    blender.exe -b --factory-startup --python blender/selftest_scene.py -- --out <dir> [--blend <file>]

Writes <dir>/pxtest_box.js and <dir>/pxtest_arm.js (run by tools/selftest.mjs; output goes to
$TEMP, never into assets/). Blender axes: Z up, front +X, left +Y.

pxtest_box  : boolean hole (hidden cutter must not export) + bevel + smooth-by-angle body with two
              materials (yellow paint with clearcoat, red front face), glass cabin with an orange ball
              inside (transmission), emissive LED (role "led"), blue tag on the LEFT side (+Y), a
              wheel child (role "wheel wheel_front_left"), linked-duplicate bolts (shared mesh),
              markers MK_top (parented to Body) and MK_nose (root).
pxtest_arm  : 2-bone armature (lower 0..1 m, upper 1..2 m), 24-sided tube skinned with a smooth
              blend around the joint (+ an ignored "junk" group), a rigid band parented to bone
              "upper" with an LED child (role "armband_led"), marker MK_tip on bone "upper".
"""

import math
import os
import sys

import bmesh
import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True      # no __pycache__ inside the project
sys.path.insert(0, HERE)
import export_pxm  # noqa: E402


def args():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out = {"out": None, "blend": None}
    i = 0
    while i < len(a):
        if a[i] == "--out":
            out["out"] = a[i + 1]; i += 2
        elif a[i] == "--blend":
            out["blend"] = a[i + 1]; i += 2
        else:
            i += 1
    if not out["out"]:
        raise SystemExit("--out <dir> required")
    return out


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def mat(name, color, metallic=0.0, rough=0.5, emit=None, strength=0.0, transmission=0.0, ior=1.45,
        coat=0.0, alpha=1.0, thin=False, **props):
    m = bpy.data.materials.new(name)
    if m.node_tree is None:
        m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
    b.inputs["Base Color"].default_value = (*color, 1.0)
    b.inputs["Metallic"].default_value = metallic
    b.inputs["Roughness"].default_value = rough
    b.inputs["IOR"].default_value = ior
    b.inputs["Transmission Weight"].default_value = transmission
    b.inputs["Coat Weight"].default_value = coat
    b.inputs["Alpha"].default_value = alpha
    if thin and b.inputs.get("Thin Wall") is not None:
        b.inputs["Thin Wall"].default_value = True
    if emit is not None:
        b.inputs["Emission Color"].default_value = (*emit, 1.0)
        b.inputs["Emission Strength"].default_value = strength
    for k, v in props.items():
        m[k] = v
    return m


def link(obj, coll):
    for c in obj.users_collection:
        c.objects.unlink(obj)
    coll.objects.link(obj)


def new_coll(name):
    c = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(c)
    return c


def build_box(coll):
    yellow = mat("paint_yellow", (0.80, 0.50, 0.04), metallic=0.25, rough=0.38, coat=0.6)
    red = mat("nose_red", (0.75, 0.04, 0.03), rough=0.45)
    glass = mat("glass", (1.0, 1.0, 1.0), rough=0.04, transmission=1.0, ior=1.45, thin=False, px_thickness=0.02)
    orange = mat("ball_orange", (0.9, 0.25, 0.02), rough=0.5)
    led = mat("led_green", (0.02, 0.2, 0.02), emit=(0.1, 1.0, 0.2), strength=6.0)
    blue = mat("tag_blue", (0.03, 0.12, 0.8), rough=0.4)
    rubber = mat("rubber", (0.03, 0.03, 0.03), rough=0.85)
    steel = mat("steel", (0.8, 0.8, 0.82), metallic=1.0, rough=0.25, px_side="double", px_note="custom prop test")

    # body: cube 1.2 x 0.8 x 0.5, centre z = 0.45
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0.45))
    body = bpy.context.active_object
    body.name = "Body"
    body.scale = (1.2, 0.8, 0.5)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    body.data.materials.append(yellow)
    body.data.materials.append(red)
    for p in body.data.polygons:
        p.material_index = 1 if p.normal.x > 0.9 else 0     # +X face red = FRONT
    body["px_role"] = "body"
    link(body, coll)

    # hidden boolean cutter: round hole along Y at the back
    bpy.ops.mesh.primitive_cylinder_add(vertices=32, radius=0.12, depth=1.2, location=(-0.32, 0, 0.45),
                                        rotation=(math.pi / 2, 0, 0))
    cutter = bpy.context.active_object
    cutter.name = "Cutter"
    cutter.hide_render = True
    cutter.display_type = "WIRE"
    link(cutter, coll)
    boo = body.modifiers.new("hole", "BOOLEAN")
    boo.operation = "DIFFERENCE"
    boo.object = cutter
    bev = body.modifiers.new("bevel", "BEVEL")
    bev.width = 0.06
    bev.segments = 3
    bev.limit_method = "ANGLE"
    bpy.context.view_layer.objects.active = body
    body.select_set(True)
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35))

    # glass cabin with a ball inside
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-0.1, 0, 0.92))
    cab = bpy.context.active_object
    cab.name = "Cabin"
    cab.scale = (0.5, 0.5, 0.44)
    cab.data.materials.append(glass)
    cab["px_role"] = "glass"
    cab.parent = body
    cab.matrix_parent_inverse = body.matrix_world.inverted()
    link(cab, coll)
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.13, location=(-0.1, 0, 0.88))
    ball = bpy.context.active_object
    ball.name = "Ball"
    bpy.ops.object.shade_smooth()
    ball.data.materials.append(orange)
    ball.parent = body
    ball.matrix_parent_inverse = body.matrix_world.inverted()
    link(ball, coll)

    # LED on the front-left top corner
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.05, location=(0.5, 0.3, 0.72))
    l = bpy.context.active_object
    l.name = "LED"
    bpy.ops.object.shade_smooth()
    l.data.materials.append(led)
    l["px_role"] = "led"
    l.parent = body
    l.matrix_parent_inverse = body.matrix_world.inverted()
    link(l, coll)

    # blue tag on the LEFT side (+Y in Blender, -Z in three.js)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.1, 0.43, 0.45))
    tag = bpy.context.active_object
    tag.name = "LeftTag"
    tag.scale = (0.3, 0.06, 0.2)
    tag.data.materials.append(blue)
    tag.parent = body
    tag.matrix_parent_inverse = body.matrix_world.inverted()
    link(tag, coll)

    # wheel: axle along Y, child of Body, role tags
    bpy.ops.mesh.primitive_cylinder_add(vertices=40, radius=0.2, depth=0.1, location=(0.35, -0.47, 0.2),
                                        rotation=(math.pi / 2, 0, 0))
    wh = bpy.context.active_object
    wh.name = "Wheel_FR"
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(40))
    wh.data.materials.append(rubber)
    wh["px_role"] = "wheel wheel_front_right"
    wh["px_radius"] = 0.2
    wh.parent = body
    wh.matrix_parent_inverse = body.matrix_world.inverted()
    link(wh, coll)

    # linked-duplicate bolts on the wheel (shared mesh), double-sided steel
    bpy.ops.mesh.primitive_cylinder_add(vertices=6, radius=0.025, depth=0.03, location=(0.35, -0.53, 0.2),
                                        rotation=(math.pi / 2, 0, 0))
    b0 = bpy.context.active_object
    b0.name = "Bolt_0"
    b0.data.materials.append(steel)
    link(b0, coll)
    bolts = [b0]
    for i in range(1, 4):
        b = b0.copy()
        b.name = "Bolt_%d" % i
        coll.objects.link(b)
        bolts.append(b)
    for i, b in enumerate(bolts):
        ang = i * math.pi / 2
        b.location = (0.35 + 0.1 * math.cos(ang), -0.53, 0.2 + 0.1 * math.sin(ang))
    bpy.context.view_layer.update()
    for b in bolts:
        mw = b.matrix_world.copy()
        b.parent = wh
        b.matrix_world = mw

    # markers
    top = bpy.data.objects.new("MK_top", None)
    coll.objects.link(top)
    top.location = (0.3, -0.2, 1.0)
    bpy.context.view_layer.update()
    mw = top.matrix_world.copy()
    top.parent = body
    top.matrix_world = mw
    nose = bpy.data.objects.new("MK_nose", None)
    coll.objects.link(nose)
    nose.location = (0.75, 0.0, 0.45)
    nose.rotation_euler = (0, 0, math.radians(90))   # marker axes test: local +X points to +Y blender (left)


def build_arm(coll):
    skin = mat("skin", (0.62, 0.36, 0.24), rough=0.55)
    cap = mat("cap_blue", (0.05, 0.2, 0.7), rough=0.4)
    band = mat("band_dark", (0.03, 0.03, 0.035), rough=0.6)
    led = mat("band_led", (0.0, 0.1, 0.1), emit=(0.0, 0.9, 1.0), strength=8.0)

    # armature
    arm_data = bpy.data.armatures.new("RigData")
    rig = bpy.data.objects.new("Rig", arm_data)
    coll.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    lo = arm_data.edit_bones.new("lower")
    lo.head = (0, 0, 0)
    lo.tail = (0, 0, 1)
    up = arm_data.edit_bones.new("upper")
    up.head = (0, 0, 1)
    up.tail = (0, 0, 2)
    up.parent = lo
    up.use_connect = True
    up.roll = 0.7   # a roll that "model" bone axes must ignore
    bpy.ops.object.mode_set(mode="OBJECT")

    # tube: 21 rings x 24 sides, caps
    me = bpy.data.meshes.new("TubeMesh")
    bm = bmesh.new()
    rings = []
    for k in range(21):
        z = k * 0.1
        ring = [bm.verts.new((0.15 * math.cos(2 * math.pi * s / 24), 0.15 * math.sin(2 * math.pi * s / 24), z))
                for s in range(24)]
        rings.append(ring)
    for k in range(20):
        for s in range(24):
            bm.faces.new((rings[k][s], rings[k][(s + 1) % 24], rings[k + 1][(s + 1) % 24], rings[k + 1][s]))
    f0 = bm.faces.new(list(reversed(rings[0])))
    f1 = bm.faces.new(rings[20])
    f0.material_index = 1
    f1.material_index = 1
    bm.normal_update()
    bm.to_mesh(me)
    bm.free()
    tube = bpy.data.objects.new("Tube", me)
    coll.objects.link(tube)
    me.materials.append(skin)
    me.materials.append(cap)
    for p in me.polygons:
        p.use_smooth = True
    bpy.context.view_layer.objects.active = tube
    tube.select_set(True)
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(40))   # caps sharp, side smooth
    g_lo = tube.vertex_groups.new(name="lower")
    g_up = tube.vertex_groups.new(name="upper")
    g_junk = tube.vertex_groups.new(name="junk")
    for v in me.vertices:
        z = v.co.z
        t = min(1.0, max(0.0, (z - 0.8) / 0.4))
        t = t * t * (3 - 2 * t)
        if 1 - t > 0:
            g_lo.add([v.index], 1 - t, "REPLACE")
        if t > 0:
            g_up.add([v.index], t, "REPLACE")
        g_junk.add([v.index], 0.5, "REPLACE")
    tube.parent = rig
    am = tube.modifiers.new("Armature", "ARMATURE")
    am.object = rig

    # rigid band on bone "upper" + LED child
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 1.5))
    bd = bpy.context.active_object
    bd.name = "Band"
    bd.scale = (0.36, 0.36, 0.1)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bd.data.materials.append(band)
    link(bd, coll)
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.035, location=(0.19, 0, 1.5))
    bl = bpy.context.active_object
    bl.name = "BandLED"
    bpy.ops.object.shade_smooth()
    bl.data.materials.append(led)
    bl["px_role"] = "armband_led"
    link(bl, coll)
    tip = bpy.data.objects.new("MK_tip", None)
    coll.objects.link(tip)
    tip.location = (0, 0, 2.0)
    bpy.context.view_layer.update()

    def parent_to_bone(o, bone):
        mw = o.matrix_world.copy()
        o.parent = rig
        o.parent_type = "BONE"
        o.parent_bone = bone
        bpy.context.view_layer.update()
        o.matrix_world = mw
    parent_to_bone(bd, "upper")
    bpy.context.view_layer.update()
    mw = bl.matrix_world.copy()
    bl.parent = bd
    bl.matrix_world = mw
    parent_to_bone(tip, "upper")
    # pose something in Blender to prove the export uses the REST pose
    rig.pose.bones["upper"].rotation_mode = "XYZ"
    rig.pose.bones["upper"].rotation_euler = (0.9, 0, 0)
    bpy.context.view_layer.update()


def main():
    a = args()
    reset()
    box = new_coll("pxtest_box")
    arm = new_coll("pxtest_arm")
    build_box(box)
    build_arm(arm)
    os.makedirs(a["out"], exist_ok=True)
    s1 = export_pxm.export_collection(box, "pxtest_box", os.path.join(a["out"], "pxtest_box.js"))
    s2 = export_pxm.export_collection(arm, "pxtest_arm", os.path.join(a["out"], "pxtest_arm.js"))
    # the posed bone must be untouched after export
    pb = bpy.data.objects["Rig"].pose.bones["upper"].rotation_euler
    assert abs(pb.x - 0.9) < 1e-6, "pose changed by export"
    assert bpy.data.objects["Rig"].data.pose_position == "POSE", "pose_position not restored"
    if a["blend"]:
        bpy.ops.wm.save_as_mainfile(filepath=a["blend"])
    site = site_machines(os.path.join(os.path.dirname(os.path.abspath(a["out"])), "site_models"))
    print("[selftest_scene] OK", s1["triangles"], s2["triangles"], site)


# construction machines (wf-construction SPEC 6.4): built with the real builders into <out>/../site_models
# (NOT the test models folder: test_main.js checks exactly the two pxtest models there), then the
# exported PXM is read back and its roles, extras, markers and budgets are asserted.
SITE_CHECKS = {
    "backhoe_loader": {
        "tris": 45000, "kb": 2048,
        "markers": {"rx_0": (2.71, -1.075), "rx_1": (2.71, 1.075), "rx_2": (-2.71, 0.0)},
        "more_markers": ["cam_seat", "seat_hip", "seat_foot", "beacon", "exhaust"],
        "roles": ["wheel", "wheel_front_left", "wheel_front_right", "wheel_rear_left", "wheel_rear_right",
                  "steer_front_l", "steer_front_r", "steering_wheel", "beacon", "exhaust"],
        "tools": {"hoe_boom": "a", "hoe_dipper": "b", "hoe_bucket": "b", "stabiliser_l": "c",
                  "stabiliser_r": "c"},
    },
    "wrecking_crane": {
        "tris": 55000, "kb": 2048,
        "markers": {"rx_0": (5.65, -1.2), "rx_1": (5.65, 1.2), "rx_2": (-5.65, 0.0)},
        "more_markers": ["cam_seat", "seat_hip", "seat_foot", "beacon", "exhaust", "hook"],
        "roles": ["wheel", "wheel_front_left", "wheel_front_right", "wheel_rear_left", "wheel_rear_right",
                  "steer_front_l", "steer_front_r", "steering_wheel", "beacon", "exhaust",
                  "pendulum_pivot", "cable", "load"],
        "tools": {},
    },
}


def read_pxm(path):
    import json
    txt = open(path, encoding="utf-8").read()
    i = txt.index("]=", txt.index("window.PX_MODELS[")) + 2
    return json.loads(txt[i:].rstrip().rstrip(";"))


def site_machines(out_dir):
    sys.dont_write_bytecode = True            # no __pycache__ next to the blender scripts
    import build_vehicles  # noqa: E402  (same folder; its main only runs as __main__)
    os.makedirs(out_dir, exist_ok=True)
    done = []
    for name, chk in SITE_CHECKS.items():
        build_vehicles.reset_scene()
        coll = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(coll)
        build_vehicles.BUILDERS[name](coll)
        bpy.context.view_layer.update()
        path = os.path.join(out_dir, name + ".js")
        st = export_pxm.export_collection(coll, name, path, build_vehicles.EXPORT_OPTS)
        d = read_pxm(path)
        assert st["triangles"] <= chk["tris"], "%s: %d tris > %d" % (name, st["triangles"], chk["tris"])
        assert os.path.getsize(path) <= chk["kb"] * 1024, "%s: file too big" % name
        roles = set()
        for n in d["nodes"]:
            roles.update((n.get("role") or "").split())
        for r in chk["roles"]:
            assert r in roles, "%s: role %s missing" % (name, r)
        by_name = {n["name"]: n for n in d["nodes"]}
        for node, tool in chk["tools"].items():
            ex = (by_name.get(node) or {}).get("extra") or {}
            assert "tool" in (by_name[node].get("role") or "").split(), "%s: %s has no tool role" % (name, node)
            assert ex.get("tool") == tool and ex.get("axis") in ("x", "y", "z"), "%s: %s extras %s" % (name, node, ex)
            assert "min" in ex and "max" in ex, "%s: %s needs px_min / px_max" % (name, node)
        mk = d.get("markers") or {}
        for m, (x, z) in chk["markers"].items():
            assert m in mk, "%s: marker %s missing" % (name, m)
            p = mk[m]["pos"]                  # markers: {pos, quat, node}, three.js axes
            assert abs(p[0] - x) <= 0.02 and abs(p[2] - z) <= 0.02, "%s: %s at %s" % (name, m, p)
        for m in chk["more_markers"]:
            assert m in mk, "%s: marker %s missing" % (name, m)
        if name == "wrecking_crane":
            pv = by_name["pendulum_pivot"]
            ex = pv.get("extra") or {}
            assert abs(ex.get("L", 0) - 4.0) < 1e-6 and ex.get("swing_min", 0) <= -3.0, "crane pivot extras %s" % ex
            assert abs(mk["hook"]["pos"][0] - 6.5) <= 0.02, "crane pivot x %s" % mk["hook"]
        done.append("%s %d" % (name, st["triangles"]))
    return ", ".join(done)


try:
    main()
except SystemExit:
    raise
except Exception:
    import traceback
    traceback.print_exc()
    sys.exit(1)
