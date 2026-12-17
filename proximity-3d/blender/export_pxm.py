"""export_pxm.py - Blender -> PXM v1 exporter for proximity-3d (see ../MODEL-FORMAT.md).

Use from another Blender script:

    import sys; sys.path.insert(0, "<proximity-3d>/blender")
    import export_pxm
    stats = export_pxm.export_collection(bpy.data.collections["tractor"], "tractor",
                                         "<proximity-3d>/assets/models/tractor.js")

or from the command line:

    blender.exe -b file.blend --python export_pxm.py -- --collection tractor --name tractor \
        --out assets/models/tractor.js [--bone-axes model|blender] [--no-uvs]

What it does:
  * every object of the collection (recursive) becomes a node; the parent chain is kept;
  * mesh-like objects export their evaluated geometry (modifiers applied via the depsgraph),
    triangulated, with Blender's corner normals (sharp edges, smooth-by-angle, custom normals);
  * material slots -> index groups; Principled BSDF -> PBR material values;
  * custom props: px_role -> node.role, px_* -> extra; empties MK_<name> / px_marker -> markers;
  * one armature + skinned meshes (vertex groups named like bones, top-4 normalised weights,
    inverse bind matrices in model space), bone rest frames aligned to the model axes by default;
  * Blender (x, y, z) -> three.js (x, z, -y) everywhere (vertices, normals, nodes, bones, markers).
"""

import base64
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

EXPORTER_VERSION = "1.0"

# Axis conversion: three = C * blender.  C maps (x, y, z) -> (x, z, -y).
C = Matrix(((1.0, 0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0, 0.0),
            (0.0, -1.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 1.0)))
C_INV = C.inverted()

GEOMETRY_TYPES = {"MESH", "CURVE", "SURFACE", "FONT", "META"}

DEFAULT_OPTIONS = {
    "bone_axes": "model",    # "model": bone rest rotation = identity (local axes = model axes); "blender": keep rolls
    "uvs": True,             # export the active UV map when present
    "colors": "auto",        # "auto": only when a material reads a colour attribute; True / False to force
    "precision": 6,          # decimals for transforms in the JSON
    "max_influences": 4,     # bone influences per vertex (the format and loader use exactly 4 slots)
    "verbose": True,
}


# ----------------------------------------------------------------------------- helpers

def conv_matrix(m):
    """Blender-space 4x4 -> three-space 4x4 (same physical transform, converted axes)."""
    return C @ m @ C_INV


def conv_points(arr):
    """N x 3 numpy array of Blender vectors -> three vectors (x, z, -y)."""
    out = np.empty_like(arr)
    out[:, 0] = arr[:, 0]
    out[:, 1] = arr[:, 2]
    out[:, 2] = -arr[:, 1]
    return out


def b64(arr, dtype):
    a = np.ascontiguousarray(arr, dtype=dtype)
    return base64.b64encode(a.tobytes()).decode("ascii")


def linear_to_srgb_channel(c):
    c = max(0.0, min(1.0, float(c)))
    if c <= 0.0031308:
        return c * 12.92
    return 1.055 * (c ** (1.0 / 2.4)) - 0.055


def linear_to_hex(rgb):
    return "#" + "".join("%02x" % int(round(linear_to_srgb_channel(c) * 255.0)) for c in rgb[:3])


def rnd(values, prec):
    out = []
    for v in values:
        r = round(float(v), prec)
        out.append(0.0 if r == 0 else r)  # no "-0.0"
    return out


def decompose(m, prec):
    flip = m.determinant() < 0          # mirrored (negative scale): pull the reflection into scale.x
    if flip:
        m = m @ Matrix.Diagonal((-1.0, 1.0, 1.0, 1.0))
    loc, rot, sca = m.decompose()
    if flip:
        sca = Vector((-sca.x, sca.y, sca.z))
    q = rot.normalized()
    if q.w < 0:  # canonical sign
        q = -q
    return rnd(loc, prec), rnd((q.x, q.y, q.z, q.w), prec), rnd(sca, prec)


def shear_error(m):
    """How far m is from loc*rot*scale (0 = representable)."""
    loc, rot, sca = m.decompose()
    rebuilt = Matrix.LocRotScale(loc, rot, sca)
    return max(abs(rebuilt[i][j] - m[i][j]) for i in range(3) for j in range(3))


def px_props(idblock):
    """Custom props px_* (minus the ones the exporter interprets) -> json-safe dict, prefix removed."""
    reserved = {"px_role", "px_marker", "px_skip", "px_export", "px_visible", "px_cast_shadow",
                "px_receive_shadow", "px_side", "px_flat", "px_thickness"}
    extra = {}
    for k in idblock.keys():
        if not k.startswith("px_") or k in reserved:
            continue
        v = idblock[k]
        if hasattr(v, "to_dict"):
            v = v.to_dict()
        elif hasattr(v, "to_list"):
            v = v.to_list()
        try:
            json.dumps(v)
        except TypeError:
            v = str(v)
        extra[k[3:]] = v
    return extra


def prop_bool(idblock, key, default=None):
    if key in idblock.keys():
        return bool(idblock[key])
    return default


# ----------------------------------------------------------------------------- materials

def _socket(node, name):
    s = node.inputs.get(name)
    return s


def _socket_value(node, name, default):
    s = _socket(node, name)
    if s is None:
        return default
    try:
        v = s.default_value
    except AttributeError:
        return default
    try:
        return tuple(v)
    except TypeError:
        return float(v)


def _linked_from_color_attribute(socket):
    """True when the socket is fed (possibly through reroutes / mix nodes) by a colour attribute."""
    if socket is None or not socket.is_linked:
        return False
    seen = set()
    stack = [socket.links[0].from_node]
    while stack:
        n = stack.pop()
        if n in seen:
            continue
        seen.add(n)
        if n.bl_idname in ("ShaderNodeVertexColor", "ShaderNodeAttribute"):
            return True
        for inp in n.inputs:
            if inp.is_linked:
                stack.append(inp.links[0].from_node)
    return False


def material_record(mat, opts, warnings):
    rec = {
        "name": mat.name if mat else "default",
        "color": "#b0b0b0", "metalness": 0.0, "roughness": 0.6,
        "emissive": "#000000", "emissiveIntensity": 0.0,
        "opacity": 1.0, "transparent": False,
        "transmission": 0.0, "ior": 1.5, "thickness": 0.0,
        "clearcoat": 0.0, "clearcoatRoughness": 0.0, "sheen": 0.0,
        "side": "front", "flatShading": False, "vertexColors": False, "extra": {},
    }
    if mat is None:
        return rec
    p = 4
    bsdf = None
    if mat.node_tree is not None:
        out = None
        for n in mat.node_tree.nodes:
            if n.bl_idname == "ShaderNodeOutputMaterial" and (out is None or n.is_active_output):
                out = n
        if out is not None and out.inputs["Surface"].is_linked:
            n = out.inputs["Surface"].links[0].from_node
            if n.bl_idname == "ShaderNodeBsdfPrincipled":
                bsdf = n
        if bsdf is None:
            for n in mat.node_tree.nodes:
                if n.bl_idname == "ShaderNodeBsdfPrincipled":
                    bsdf = n
                    break
    if bsdf is None:
        dc = mat.diffuse_color
        rec["color"] = linear_to_hex(dc)
        rec["metalness"] = round(float(mat.metallic), p)
        rec["roughness"] = round(float(mat.roughness), p)
        if dc[3] < 1.0:
            rec["opacity"] = round(float(dc[3]), p)
            rec["transparent"] = True
        if mat.node_tree is not None:
            warnings.append("material %s: no Principled BSDF, used viewport display colour" % mat.name)
    else:
        base = _socket(bsdf, "Base Color")
        rec["color"] = linear_to_hex(_socket_value(bsdf, "Base Color", (0.7, 0.7, 0.7, 1)))
        if base is not None and base.is_linked:
            if _linked_from_color_attribute(base):
                rec["vertexColors"] = True
                rec["color"] = "#ffffff"   # vertex colours carry the colour
            else:
                warnings.append("material %s: Base Color is linked to a texture; PXM v1 has no textures, "
                                "exported the socket default colour" % mat.name)
        for sock in ("Metallic", "Roughness", "Alpha", "Transmission Weight", "Emission Color",
                     "Emission Strength", "Coat Weight"):
            s = _socket(bsdf, sock)
            if s is not None and s.is_linked:
                warnings.append("material %s: %s is linked, exported its default value" % (mat.name, sock))
        rec["metalness"] = round(float(_socket_value(bsdf, "Metallic", 0.0)), p)
        rec["roughness"] = round(float(_socket_value(bsdf, "Roughness", 0.5)), p)
        rec["ior"] = round(float(_socket_value(bsdf, "IOR", 1.5)), p)
        alpha = float(_socket_value(bsdf, "Alpha", 1.0))
        if alpha < 0.999:
            rec["opacity"] = round(alpha, p)
            rec["transparent"] = True
        rec["transmission"] = round(float(_socket_value(bsdf, "Transmission Weight", 0.0)), p)
        if rec["transmission"] > 0:
            thin = bool(_socket_value(bsdf, "Thin Wall", 0.0)) if _socket(bsdf, "Thin Wall") is not None else False
            rec["thickness"] = 0.0 if thin else float(mat.get("px_thickness", 0.01))
        strength = float(_socket_value(bsdf, "Emission Strength", 0.0))
        ecol = _socket_value(bsdf, "Emission Color", (0, 0, 0, 1))
        if strength > 0 and max(ecol[:3]) > 0:
            rec["emissive"] = linear_to_hex(ecol)
            rec["emissiveIntensity"] = round(strength, p)
        rec["clearcoat"] = round(float(_socket_value(bsdf, "Coat Weight", 0.0)), p)
        rec["clearcoatRoughness"] = round(float(_socket_value(bsdf, "Coat Roughness", 0.03)), p) \
            if rec["clearcoat"] > 0 else 0.0
        rec["sheen"] = round(float(_socket_value(bsdf, "Sheen Weight", 0.0)), p)
    side = str(mat.get("px_side", "front")).lower()
    rec["side"] = side if side in ("front", "double", "back") else "front"
    rec["flatShading"] = bool(mat.get("px_flat", False))
    rec["extra"] = px_props(mat)
    return rec


# ----------------------------------------------------------------------------- meshes

def mesh_record(obj, depsgraph, mat_index_of, opts, warnings, skin_ctx=None):
    """Evaluated, triangulated, indexed mesh of obj in its local space (three axes), or None."""
    obj_eval = obj.evaluated_get(depsgraph)
    try:
        me = obj_eval.to_mesh(preserve_all_data_layers=True, depsgraph=depsgraph)
    except RuntimeError:
        me = None
    if me is None:
        return None
    try:
        me.calc_loop_triangles()
        ntri = len(me.loop_triangles)
        if ntri == 0:
            return None
        nv = len(me.vertices)
        nl = len(me.loops)
        co = np.empty(nv * 3, np.float32)
        me.vertices.foreach_get("co", co)
        co = co.reshape(-1, 3)
        tri_loops = np.empty(ntri * 3, np.int32)
        me.loop_triangles.foreach_get("loops", tri_loops)
        tri_mat = np.empty(ntri, np.int32)
        me.loop_triangles.foreach_get("material_index", tri_mat)
        loop_vert = np.empty(nl, np.int32)
        me.loops.foreach_get("vertex_index", loop_vert)
        cn = np.empty(nl * 3, np.float32)
        try:
            me.corner_normals.foreach_get("vector", cn)
        except Exception:  # older API fallback
            me.loops.foreach_get("normal", cn)
        cn = cn.reshape(-1, 3)

        corner_loops = tri_loops                       # loop index of every triangle corner
        corner_verts = loop_vert[corner_loops]
        P = co[corner_verts]
        N = cn[corner_loops]
        key_cols = [corner_verts.astype(np.float64)[:, None], np.round(N.astype(np.float64) * 1e4)]

        UV = None
        if opts["uvs"] and me.uv_layers.active is not None:
            uv = np.empty(nl * 2, np.float32)
            me.uv_layers.active.data.foreach_get("uv", uv)
            UV = uv.reshape(-1, 2)[corner_loops]
            key_cols.append(np.round(UV.astype(np.float64) * 1e5))

        # material slots -> global material indices
        slot_mats = [s.material for s in obj_eval.material_slots] if len(obj_eval.material_slots) else list(me.materials)
        slot_mats = [getattr(m, "original", m) if m is not None else None for m in slot_mats]
        if not slot_mats:
            slot_mats = [None]
        tri_mat = np.clip(tri_mat, 0, len(slot_mats) - 1)
        used_slots = set(int(x) for x in np.unique(tri_mat))   # register only materials really used
        global_mat = np.array([mat_index_of(m) if i in used_slots else -1 for i, m in enumerate(slot_mats)],
                              np.int32)

        COL = None
        want_colors = opts["colors"] is True or (opts["colors"] == "auto" and any(
            m is not None and m.name in opts["_vc_mats"] for m in slot_mats))
        if want_colors and me.color_attributes.active_color is not None:
            attr = me.color_attributes.active_color
            vals = np.empty(len(attr.data) * 4, np.float32)
            attr.data.foreach_get("color", vals)
            vals = vals.reshape(-1, 4)[:, :3]
            COL = vals[corner_verts] if attr.domain == "POINT" else vals[corner_loops]
            key_cols.append(np.round(COL.astype(np.float64) * 1e3))
        elif want_colors:
            warnings.append("%s: material wants vertex colours but the mesh has no colour attribute" % obj.name)

        # dedupe corners -> vertices
        key = np.ascontiguousarray(np.hstack(key_cols))
        keyv = key.view(np.dtype((np.void, key.dtype.itemsize * key.shape[1]))).ravel()
        _, first, inverse = np.unique(keyv, return_index=True, return_inverse=True)
        order = np.argsort(first)               # keep first-seen order (cache friendly, deterministic)
        remap = np.empty_like(order)
        remap[order] = np.arange(len(order))
        uniq_first = first[order]
        index = remap[inverse.ravel()].astype(np.uint32)

        # triangles sorted by material -> groups
        tri_gmat = global_mat[tri_mat]
        tri_order = np.argsort(tri_gmat, kind="stable")
        index = index.reshape(-1, 3)[tri_order].ravel()
        sorted_mats = tri_gmat[tri_order]
        groups = []
        start = 0
        for gm in np.unique(sorted_mats):
            cnt = int(np.count_nonzero(sorted_mats == gm)) * 3
            groups.append([start, cnt, int(gm)])
            start += cnt

        pos3 = conv_points(P[uniq_first].astype(np.float64))
        nrm = N[uniq_first].astype(np.float64)
        ln = np.linalg.norm(nrm, axis=1)
        ln[ln == 0] = 1.0
        nrm3 = conv_points(nrm / ln[:, None])
        rec = {
            "name": obj.data.name if obj.data is not None else obj.name,
            "vertexCount": int(len(uniq_first)),
            "indexCount": int(len(index)),
            "positions": b64(pos3, "<f4"),
            "normals": b64(nrm3, "<f4"),
            "index": b64(index, "<u4"),
            "groups": groups,
        }
        if UV is not None:
            rec["uvs"] = b64(UV[uniq_first], "<f4")
        if COL is not None:
            rec["colors"] = b64(COL[uniq_first], "<f4")

        if skin_ctx is not None:
            j, w, unweighted = skin_weights(obj, me, skin_ctx, opts)
            rec["joints"] = b64(j[corner_verts[uniq_first]], "<u2")
            rec["weights"] = b64(w[corner_verts[uniq_first]], "<f4")
            if unweighted:
                warnings.append("%s: %d vertices had no bone weight, bound to root bone %s"
                                % (obj.name, unweighted, skin_ctx["names"][0]))
        bmin = pos3.min(axis=0)
        bmax = pos3.max(axis=0)
        return rec, int(ntri), (bmin, bmax), pos3
    finally:
        obj_eval.to_mesh_clear()


def skin_weights(obj, me, skin_ctx, opts):
    """Per-vertex top-4 joints (bone indices) and normalised weights for the evaluated mesh."""
    k = opts["max_influences"]
    bone_index = skin_ctx["index"]
    group_to_bone = {}
    for vg in obj.vertex_groups:
        if vg.name in bone_index:
            group_to_bone[vg.index] = bone_index[vg.name]
    nv = len(me.vertices)
    J = np.zeros((nv, 4), np.uint16)
    W = np.zeros((nv, 4), np.float32)
    unweighted = 0
    for v in me.vertices:
        infl = {}
        for g in v.groups:
            b = group_to_bone.get(g.group)
            if b is not None and g.weight > 0:
                infl[b] = infl.get(b, 0.0) + g.weight
        if not infl:
            J[v.index, 0] = 0
            W[v.index, 0] = 1.0
            unweighted += 1
            continue
        top = sorted(infl.items(), key=lambda kv: (-kv[1], kv[0]))[:min(k, 4)]
        s = sum(wt for _, wt in top)
        for i, (b, wt) in enumerate(top):
            J[v.index, i] = b
            W[v.index, i] = wt / s
    return J, W, unweighted


# ----------------------------------------------------------------------------- main export

def _collect_objects(collection):
    seen = []
    ids = set()
    for o in collection.all_objects:
        if o.name not in ids:
            ids.add(o.name)
            seen.append(o)
    return seen


def _is_marker(o):
    if o.type != "EMPTY":
        return False
    if o.name.startswith("MK_"):
        return True
    return isinstance(o.get("px_marker"), str) and o.get("px_marker") != ""


def _marker_name(o):
    v = o.get("px_marker")
    if isinstance(v, str) and v:
        return v
    return o.name[3:]


def _skipped(o):
    if prop_bool(o, "px_skip", False):
        return True
    if o.hide_render and not prop_bool(o, "px_export", False):
        return True
    return False


def export_collection(collection, name, out_js, options=None):
    """Export a Blender collection (recursive) as PXM v1 model `name` to the classic script `out_js`.

    collection: bpy.types.Collection (or its name). Returns a stats dict.
    """
    opts = dict(DEFAULT_OPTIONS)
    if options:
        opts.update(options)
    if isinstance(collection, str):
        collection = bpy.data.collections[collection] if collection in bpy.data.collections \
            else bpy.context.scene.collection
    prec = int(opts["precision"])
    warnings = []

    objs = _collect_objects(collection)
    in_set = {o.name for o in objs}

    # --- armature / skin discovery -----------------------------------------------------------
    armatures = [o for o in objs if o.type == "ARMATURE" and not _skipped(o)]
    if len(armatures) > 1:
        raise RuntimeError("PXM v1 supports one armature per model, found: %s" % [a.name for a in armatures])
    arm = armatures[0] if armatures else None

    def armature_of(o):
        for m in o.modifiers:
            if m.type == "ARMATURE" and m.object is not None:
                return m.object
        return None

    skinned_objs = []
    for o in objs:
        if o.type == "MESH" and not _skipped(o):
            a = armature_of(o)
            if a is not None:
                if arm is None or a != arm:
                    raise RuntimeError("%s is skinned to %s which is not the exported armature" % (o.name, a.name))
                skinned_objs.append(o)

    # --- rest pose + disable armature deformation during evaluation ---------------------------
    saved_pose = None
    saved_mods = []
    if arm is not None:
        saved_pose = arm.data.pose_position
        arm.data.pose_position = "REST"
        for o in skinned_objs:
            for m in o.modifiers:
                if m.type == "ARMATURE":
                    saved_mods.append((m, m.show_viewport, m.show_render))
                    m.show_viewport = False
                    m.show_render = False
    bpy.context.view_layer.update()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    depsgraph.update()

    try:
        return _export(collection, name, out_js, opts, prec, warnings, objs, in_set, arm,
                       skinned_objs, depsgraph)
    finally:
        for m, sv, sr in saved_mods:
            m.show_viewport = sv
            m.show_render = sr
        if arm is not None and saved_pose is not None:
            arm.data.pose_position = saved_pose
        bpy.context.view_layer.update()


def _export(collection, name, out_js, opts, prec, warnings, objs, in_set, arm, skinned_objs, depsgraph):
    world3 = {}   # object name -> three-space world matrix (rest)
    for o in objs:
        world3[o.name] = conv_matrix(o.evaluated_get(depsgraph).matrix_world.copy())

    # --- bones ---------------------------------------------------------------------------------
    bones_out = []
    bone_world3 = {}
    skin_ctx = None
    if arm is not None:
        arm_w3 = world3[arm.name]
        arm_w = arm.evaluated_get(depsgraph).matrix_world
        ordered = []

        def walk(b):
            ordered.append(b)
            for c in sorted(b.children, key=lambda x: x.name):
                walk(c)
        for b in arm.data.bones:
            if b.parent is None:
                walk(b)
        index = {b.name: i for i, b in enumerate(ordered)}
        inv_bind = []
        for b in ordered:
            if opts["bone_axes"] == "blender":
                bw3 = conv_matrix(arm_w @ b.matrix_local)
            else:
                head_w = arm_w @ b.head_local
                bw3 = Matrix.Translation(C.to_3x3() @ head_w)
            bone_world3[b.name] = bw3
            parent_w3 = bone_world3[b.parent.name] if b.parent is not None else arm_w3
            local = parent_w3.inverted_safe() @ bw3
            pos, quat, sca = decompose(local, prec)
            tail_w3 = C.to_3x3() @ (arm_w @ b.tail_local)
            tail_local = bw3.inverted_safe() @ tail_w3
            bones_out.append({
                "name": b.name,
                "parent": index[b.parent.name] if b.parent is not None else -1,
                "pos": pos, "quat": quat, "scale": sca,
                "tail": rnd(tail_local, prec),
                "length": round(float(tail_local.length), prec),
            })
            ib = bw3.inverted_safe()
            # three.js Matrix4.elements is column-major
            inv_bind.extend(ib[r][c] for c in range(4) for r in range(4))
        skin_ctx = {"index": index, "names": [b.name for b in ordered], "inverse": inv_bind}

    # --- nodes ---------------------------------------------------------------------------------
    exported = [o for o in objs if not _skipped(o) and not _is_marker(o)]
    exported_names = {o.name for o in exported}

    def has_exported_descendant(o):
        for c in o.children_recursive:
            if c.name in exported_names:
                return True
        return False

    # skipped objects that carry exported children stay as plain pivots (no mesh)
    pivots = {o.name for o in objs if _skipped(o) and not _is_marker(o) and has_exported_descendant(o)}
    node_objs = [o for o in objs if o.name in exported_names or o.name in pivots]
    node_set = {o.name for o in node_objs}

    def three_parent(o):
        """(parent node object or None, bone name or None) for o: nearest exported ancestor."""
        p = o.parent
        bone = None
        if p is not None and o.parent_type == "BONE" and arm is not None and p == arm and o.parent_bone in bone_world3:
            return arm, o.parent_bone
        while p is not None and p.name not in node_set:
            p = p.parent
        return p, bone

    # order: parents first, children sorted by name for determinism
    children = {}
    roots = []
    for o in node_objs:
        p, _ = three_parent(o)
        if p is None:
            roots.append(o)
        else:
            children.setdefault(p.name, []).append(o)
    ordered_nodes = []

    def add(o):
        ordered_nodes.append(o)
        for c in sorted(children.get(o.name, []), key=lambda x: x.name):
            add(c)
    for o in sorted(roots, key=lambda x: x.name):
        add(o)
    node_index = {o.name: i for i, o in enumerate(ordered_nodes)}

    materials = []
    mat_lookup = {}

    def mat_index_of(m):
        key = m.name if m is not None else None
        if key not in mat_lookup:
            mat_lookup[key] = len(materials)
            materials.append(m)
        return mat_lookup[key]

    # pre-scan materials for vertex-colour use (mesh_record reads opts["_vc_mats"])
    vc = set()
    for o in node_objs:
        for s in getattr(o, "material_slots", []):
            m = s.material
            if m is not None and m.node_tree is not None:
                bsdf = next((n for n in m.node_tree.nodes if n.bl_idname == "ShaderNodeBsdfPrincipled"), None)
                if bsdf is not None and _linked_from_color_attribute(bsdf.inputs.get("Base Color")):
                    vc.add(m.name)
    opts["_vc_mats"] = vc

    meshes = []
    mesh_cache = {}
    nodes = []
    total_tris = 0
    total_verts = 0
    bmin = np.array([np.inf] * 3)
    bmax = np.array([-np.inf] * 3)
    skin_mesh_nodes = []
    for o in ordered_nodes:
        p, bone = three_parent(o)
        if bone is not None:
            parent_w3 = bone_world3[bone]
        elif p is not None:
            parent_w3 = world3[p.name]
        else:
            parent_w3 = Matrix.Identity(4)
        local = parent_w3.inverted_safe() @ world3[o.name]
        if shear_error(local) > 1e-4:
            warnings.append("%s: local transform has shear (non-uniform scale under a rotated parent); "
                            "exported without it" % o.name)
        pos, quat, sca = decompose(local, prec)
        rec = {
            "name": o.name,
            "parent": node_index[p.name] if p is not None else -1,
            "pos": pos, "quat": quat, "scale": sca,
            "mesh": -1,
            "role": str(o.get("px_role", "")),
            "visible": True,
        }
        if bone is not None:
            rec["bone"] = bone
        # hidden-but-exported parts (variants, optional parts). Pivots stay visible: in three.js a
        # hidden parent also hides its children.
        if o.name not in pivots and ((o.hide_render and prop_bool(o, "px_export", False))
                                     or prop_bool(o, "px_visible", True) is False):
            rec["visible"] = False
        cs = prop_bool(o, "px_cast_shadow")
        rs = prop_bool(o, "px_receive_shadow")
        if cs is not None:
            rec["castShadow"] = cs
        if rs is not None:
            rec["receiveShadow"] = rs
        extra = px_props(o)
        if extra:
            rec["extra"] = extra

        if o.name not in pivots and o.type in GEOMETRY_TYPES:
            is_skinned = o in skinned_objs
            shareable = (o.type == "MESH" and not is_skinned and len(o.modifiers) == 0
                         and o.data is not None and o.data.users > 1)
            cache_key = None
            if shareable:
                cache_key = (o.data.name, tuple(s.material.name if s.material else "" for s in o.material_slots))
            if cache_key is not None and cache_key in mesh_cache:
                mi, ntri, nvert, mb = mesh_cache[cache_key]
                rec["mesh"] = mi
                pts = None
            else:
                res = mesh_record(o, depsgraph, mat_index_of, opts, warnings,
                                  skin_ctx if is_skinned else None)
                if res is not None:
                    mrec, ntri, mb, pts = res
                    mi = len(meshes)
                    meshes.append(mrec)
                    nvert = mrec["vertexCount"]
                    rec["mesh"] = mi
                    total_tris += ntri
                    total_verts += nvert
                    if cache_key is not None:
                        mesh_cache[cache_key] = (mi, ntri, nvert, mb)
            if rec["mesh"] >= 0 and rec["visible"]:
                # model-space bbox from the 8 local bbox corners through the rest world matrix
                lo, hi = mb
                w = world3[o.name]
                for cx in (lo[0], hi[0]):
                    for cy in (lo[1], hi[1]):
                        for cz in (lo[2], hi[2]):
                            v = w @ Vector((cx, cy, cz))
                            bmin = np.minimum(bmin, v)
                            bmax = np.maximum(bmax, v)
            if rec["mesh"] >= 0 and is_skinned:
                skin_mesh_nodes.append(node_index[o.name])
        nodes.append(rec)

    # --- markers -------------------------------------------------------------------------------
    markers = {}
    for o in objs:
        if not _is_marker(o):
            continue
        mname = _marker_name(o)
        if mname in markers:
            warnings.append("duplicate marker %s (%s), kept the first" % (mname, o.name))
            continue
        if o.children:
            warnings.append("marker %s has children; markers must be leaves (children ignored as markers' kids)" % o.name)
        p, bone = three_parent(o)
        if bone is not None:
            parent_w3 = bone_world3[bone]
        elif p is not None:
            parent_w3 = world3[p.name]
        else:
            parent_w3 = Matrix.Identity(4)
        local = parent_w3.inverted_safe() @ world3[o.name]
        pos, quat, _ = decompose(local, prec)
        mk = {"pos": pos, "quat": quat}
        if bone is not None:
            mk["bone"] = bone
        else:
            mk["node"] = node_index[p.name] if p is not None else -1
        markers[mname] = mk

    # --- assemble ------------------------------------------------------------------------------
    mat_recs = [material_record(m, opts, warnings) for m in materials]
    if not np.all(np.isfinite(bmin)):
        bmin = np.zeros(3)
        bmax = np.zeros(3)
    model = {
        "format": "pxm",
        "version": 1,
        "name": name,
        "generator": "export_pxm.py %s / Blender %s" % (EXPORTER_VERSION, bpy.app.version_string),
        "units": "m",
        "axes": "Y-up,+X-front",
        "materials": mat_recs,
        "nodes": nodes,
        "meshes": meshes,
        "markers": markers,
        "bbox": {"min": rnd(bmin, 4), "max": rnd(bmax, 4)},
    }
    if arm is not None:
        model["skin"] = {
            "armature": node_index[arm.name],
            "meshes": skin_mesh_nodes,
            "boneAxes": opts["bone_axes"],
            "bones": bones_out,
            "inverseBind": b64(np.array(skin_ctx["inverse"], np.float64), "<f4"),
        }
    model["stats"] = {
        "triangles": total_tris, "vertices": total_verts, "nodes": len(nodes), "meshes": len(meshes),
        "materials": len(mat_recs), "bones": len(bones_out), "markers": len(markers), "bytes": 0,
    }

    def render():
        body = json.dumps(model, separators=(",", ":"), ensure_ascii=True)
        return ('/* PXM v1 model "%s" - generated by blender/export_pxm.py - do not edit by hand */\n'
                "window.PX_MODELS=window.PX_MODELS||{};\n"
                "window.PX_MODELS[%s]=%s;\n") % (name, json.dumps(name), body)
    model["stats"]["bytes"] = len(render())
    text = render()          # second pass carries the (approximate, +-digits) byte count
    out_dir = os.path.dirname(os.path.abspath(out_js))
    os.makedirs(out_dir, exist_ok=True)
    with open(out_js, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)

    stats = dict(model["stats"])
    stats.update({"name": name, "out": os.path.abspath(out_js), "warnings": warnings,
                  "bbox": model["bbox"]})
    if opts["verbose"]:
        size = model["bbox"]
        dims = [round(size["max"][i] - size["min"][i], 3) for i in range(3)]
        print("[export_pxm] %s: %d tris, %d verts, %d nodes, %d meshes, %d materials, %d bones, %d markers, "
              "%.1f KB, size xyz %s -> %s" % (name, total_tris, total_verts, len(nodes), len(meshes),
                                             len(mat_recs), len(bones_out), len(markers), len(text) / 1024.0,
                                             dims, os.path.abspath(out_js)))
        for w in warnings:
            print("[export_pxm] WARNING " + w)
    return stats


# ----------------------------------------------------------------------------- CLI

def _cli(argv):
    import argparse
    ap = argparse.ArgumentParser(prog="export_pxm.py", description="Export a Blender collection as a PXM v1 model")
    ap.add_argument("--collection", default=None, help="collection name (default: the whole scene)")
    ap.add_argument("--name", required=True, help="model name, [a-z0-9_]+")
    ap.add_argument("--out", required=True, help="output .js path")
    ap.add_argument("--bone-axes", default="model", choices=["model", "blender"])
    ap.add_argument("--no-uvs", action="store_true")
    ap.add_argument("--colors", default="auto", choices=["auto", "on", "off"])
    a = ap.parse_args(argv)
    coll = bpy.data.collections[a.collection] if a.collection else bpy.context.scene.collection
    colors = {"auto": "auto", "on": True, "off": False}[a.colors]
    export_collection(coll, a.name, a.out, {"bone_axes": a.bone_axes, "uvs": not a.no_uvs, "colors": colors})


if __name__ == "__main__":
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if args:
        try:
            _cli(args)
        except SystemExit:
            raise
        except Exception as e:  # make headless runs fail loudly
            import traceback
            traceback.print_exc()
            sys.exit(1)
