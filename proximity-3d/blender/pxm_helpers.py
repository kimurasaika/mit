"""pxm_helpers.py - small helpers for the proximity-3d Blender build scripts (build_*.py).

    import sys; sys.path.insert(0, "<proximity-3d>/blender")
    from pxm_helpers import *          # mat, new_collection, link, parent_keep, parent_to_bone,
                                       # marker, shade, apply_scale, auto_weights, set_role
    import export_pxm

Conventions (MODEL-FORMAT.md): metres, Blender Z up, model FRONT = +X, left = +Y, origin on the
ground at the footprint centre (vehicles) / between the feet (people).
"""

import math

import bpy
import numpy as np
from mathutils import Matrix, Vector

__all__ = ["srgb_to_linear", "mat", "new_collection", "link", "parent_keep", "parent_to_bone", "marker",
           "shade", "apply_scale", "auto_weights", "set_role"]


def srgb_to_linear(c):
    """'#rrggbb' or (r, g, b) in sRGB 0..1 -> linear (r, g, b) for Blender colour sockets."""
    if isinstance(c, str):
        c = c.lstrip("#")
        c = tuple(int(c[i:i + 2], 16) / 255.0 for i in (0, 2, 4))
    return tuple((x / 12.92) if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c[:3])


def mat(name, color, metallic=0.0, roughness=0.5, emission=None, strength=0.0, transmission=0.0, ior=1.45,
        coat=0.0, coat_roughness=0.03, sheen=0.0, alpha=1.0, thin_wall=False, reuse=True, **px):
    """Principled material from an sRGB colour ('#rrggbb' or 0..1 tuple), as the web will show it.

    emission: sRGB colour of the glow (strength = Emission Strength = three.js emissiveIntensity;
    keep LEDs around 2-4 or they tone-map to white). px: custom props, e.g. side="double",
    thickness=0.004, flat=True (written as px_side, px_thickness, px_flat).
    reuse: return an existing material with that name unchanged.
    """
    if reuse and name in bpy.data.materials:
        return bpy.data.materials[name]
    m = bpy.data.materials.new(name)
    if m.node_tree is None:
        m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled")
    lin = srgb_to_linear(color)
    b.inputs["Base Color"].default_value = (*lin, 1.0)
    b.inputs["Metallic"].default_value = metallic
    b.inputs["Roughness"].default_value = roughness
    b.inputs["IOR"].default_value = ior
    b.inputs["Transmission Weight"].default_value = transmission
    b.inputs["Coat Weight"].default_value = coat
    b.inputs["Coat Roughness"].default_value = coat_roughness
    b.inputs["Sheen Weight"].default_value = sheen
    b.inputs["Alpha"].default_value = alpha
    if thin_wall and b.inputs.get("Thin Wall") is not None:
        b.inputs["Thin Wall"].default_value = True
    if emission is not None:
        b.inputs["Emission Color"].default_value = (*srgb_to_linear(emission), 1.0)
        b.inputs["Emission Strength"].default_value = strength
    m.diffuse_color = (*lin, alpha)
    for k, v in px.items():
        m["px_" + k] = v
    return m


def new_collection(name, parent=None):
    """Fresh collection (an old one with that name is emptied first)."""
    if name in bpy.data.collections:
        c = bpy.data.collections[name]
        for o in list(c.all_objects):
            bpy.data.objects.remove(o, do_unlink=True)
    else:
        c = bpy.data.collections.new(name)
        (parent or bpy.context.scene.collection).children.link(c)
    return c


def link(obj, coll):
    """Move obj into exactly this collection."""
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    coll.objects.link(obj)
    return obj


def parent_keep(child, parent):
    """Parent child to parent, keeping the child's world transform."""
    bpy.context.view_layer.update()
    mw = child.matrix_world.copy()
    child.parent = parent
    child.matrix_parent_inverse = Matrix.Identity(4)
    child.matrix_world = mw
    return child


def parent_to_bone(obj, armature, bone):
    """Rigidly attach obj to a bone (exports as a node under that bone), world transform kept."""
    bpy.context.view_layer.update()
    mw = obj.matrix_world.copy()
    obj.parent = armature
    obj.parent_type = "BONE"
    obj.parent_bone = bone
    obj.matrix_parent_inverse = Matrix.Identity(4)
    bpy.context.view_layer.update()
    obj.matrix_world = mw
    return obj


def marker(name, location, coll, parent=None, bone=None, rotation=(0.0, 0.0, 0.0)):
    """Empty MK_<name> at a WORLD location (+ euler rotation), optionally under an object or a bone."""
    e = bpy.data.objects.new("MK_" + name, None)
    e.empty_display_type = "ARROWS"
    e.empty_display_size = 0.1
    coll.objects.link(e)
    e.location = location
    e.rotation_euler = rotation
    bpy.context.view_layer.update()
    if bone is not None:
        parent_to_bone(e, parent, bone)
    elif parent is not None:
        parent_keep(e, parent)
    return e


def set_role(obj, role, **px):
    """obj['px_role'] = role (+ other px_* props)."""
    obj["px_role"] = role
    for k, v in px.items():
        obj["px_" + k] = v
    return obj


def shade(obj, angle_deg=35.0, smooth=True):
    """Smooth shading with sharp edges above angle (flat if smooth=False)."""
    if obj.type != "MESH":
        return obj
    for p in obj.data.polygons:
        p.use_smooth = smooth
    if smooth:
        with bpy.context.temp_override(object=obj, active_object=obj, selected_objects=[obj],
                                       selected_editable_objects=[obj]):
            bpy.ops.object.shade_smooth_by_angle(angle=math.radians(angle_deg))
    return obj


def apply_scale(obj, location=False, rotation=False, scale=True):
    """Bake object transforms into the mesh data (keeps bevel widths etc. in metres)."""
    with bpy.context.temp_override(object=obj, active_object=obj, selected_objects=[obj],
                                   selected_editable_objects=[obj]):
        bpy.ops.object.transform_apply(location=location, rotation=rotation, scale=scale)
    return obj


def auto_weights(obj, armature, method="heat", blend=0.06, power=4.0):
    """Skin obj to armature: Armature modifier + vertex groups per deform bone.

    method "heat": Blender bone-heat weights (best for one closed body mesh); falls back to
    "distance" when heat leaves vertices unweighted (separate shells: boots, hat, armband).
    method "distance": every vertex takes the nearest bone segments within `blend` metres of the
    nearest one, weight ~ 1 / d^power, normalised. Run in object mode, rest pose. Modifiers on obj
    (skin, subdivision) should be applied first for heat; distance works on the base mesh too (the
    exporter carries weights through skin / subdivision modifiers).
    Returns the method actually used.
    """
    bpy.context.view_layer.update()
    used = method
    if method == "heat":
        for o in bpy.context.view_layer.objects:
            o.select_set(False)
        obj.select_set(True)
        armature.select_set(True)
        bpy.context.view_layer.objects.active = armature
        try:
            bpy.ops.object.parent_set(type="ARMATURE_AUTO")
        except RuntimeError as e:
            print("[pxm_helpers] bone heat failed (%s), using distance weights" % e)
        unweighted = sum(1 for v in obj.data.vertices if not any(g.weight > 0 for g in v.groups))
        if unweighted:
            print("[pxm_helpers] bone heat left %d vertices of %s unweighted, using distance weights"
                  % (unweighted, obj.name))
            used = "distance"
    if used == "distance":
        bones = [b for b in armature.data.bones if b.use_deform]
        aw = armature.matrix_world
        heads = np.array([list(aw @ b.head_local) for b in bones])
        tails = np.array([list(aw @ b.tail_local) for b in bones])
        n = len(obj.data.vertices)
        co = np.empty(n * 3, np.float64)
        obj.data.vertices.foreach_get("co", co)
        co = co.reshape(-1, 3)
        mw = np.array(obj.matrix_world)
        co = co @ mw[:3, :3].T + mw[:3, 3]
        seg = tails - heads                                    # B x 3
        seg_len2 = np.maximum((seg * seg).sum(1), 1e-12)
        rel = co[:, None, :] - heads[None, :, :]               # N x B x 3
        t = np.clip((rel * seg[None]).sum(2) / seg_len2[None], 0.0, 1.0)
        closest = heads[None] + t[..., None] * seg[None]
        d = np.linalg.norm(co[:, None, :] - closest, axis=2)   # N x B
        dmin = d.min(1, keepdims=True)
        w = np.where(d <= dmin + blend, 1.0 / np.maximum(d, 1e-4) ** power, 0.0)
        w /= w.sum(1, keepdims=True)
        for vg in list(obj.vertex_groups):
            if vg.name in armature.data.bones:
                obj.vertex_groups.remove(vg)
        for bi, b in enumerate(bones):
            vg = obj.vertex_groups.new(name=b.name)
            idx = np.nonzero(w[:, bi] > 1e-4)[0]
            for i in idx:
                vg.add([int(i)], float(w[i, bi]), "REPLACE")
        if not any(m.type == "ARMATURE" for m in obj.modifiers):
            m = obj.modifiers.new("Armature", "ARMATURE")
            m.object = armature
        if obj.parent != armature:
            parent_keep(obj, armature)
    return used
