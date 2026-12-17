// loader.js - PXM v1 model loader for proximity-3d (format: ../MODEL-FORMAT.md).
//
// Models are classic scripts (assets/models/<name>.js) that put plain objects into
// window.PX_MODELS. loadPXM(name) turns one into a THREE.Group. The first call for a name decodes
// the base64 arrays and builds BufferGeometry + materials once (cached); every instance after that
// (loadPXM again or clonePXM) only builds a new Object3D tree that shares them. Skinned models get
// fresh bones + a fresh Skeleton per instance, so every worker can be posed independently.

import * as THREE from '../vendor/three.module.min.js';

const cache = new Map(); // name -> { data, geoms: BufferGeometry[], mats: Material[], boneInverses: Matrix4[], bbox }

function registry() {
  return (typeof window !== 'undefined' && window.PX_MODELS) || {};
}

// ---------------------------------------------------------------- base64 -> typed arrays

function b64bytes(s) {
  if (typeof Uint8Array.fromBase64 === 'function') return Uint8Array.fromBase64(s);
  const bin = atob(s);
  const n = bin.length;
  const out = new Uint8Array(n);
  for (let i = 0; i < n; i++) out[i] = bin.charCodeAt(i);
  return out;
}

// copy into a fresh, aligned buffer (fromBase64 may return an offset view)
function typed(s, Ctor) {
  const bytes = b64bytes(s);
  const buf = new ArrayBuffer(bytes.byteLength);
  new Uint8Array(buf).set(bytes);
  return new Ctor(buf, 0, bytes.byteLength / Ctor.BYTES_PER_ELEMENT);
}

// ---------------------------------------------------------------- cache build

const SIDES = { front: THREE.FrontSide, double: THREE.DoubleSide, back: THREE.BackSide };
const SKIN_SPHERE_PAD = 2.0; // m, added to a skinned mesh's rest bounding sphere for frustum culling

function makeMaterial(m) {
  const physical = (m.transmission || 0) > 0 || (m.clearcoat || 0) > 0 || (m.sheen || 0) > 0;
  const params = {
    name: m.name,
    color: new THREE.Color(m.color || '#b0b0b0'),
    metalness: m.metalness ?? 0,
    roughness: m.roughness ?? 0.6,
    emissive: new THREE.Color(m.emissive || '#000000'),
    emissiveIntensity: m.emissiveIntensity ?? 0,
    opacity: m.opacity ?? 1,
    transparent: !!m.transparent,
    side: SIDES[m.side] ?? THREE.FrontSide,
    flatShading: !!m.flatShading,
    vertexColors: !!m.vertexColors,
  };
  let mat;
  if (physical) {
    mat = new THREE.MeshPhysicalMaterial({
      ...params,
      transmission: m.transmission || 0,
      ior: m.ior ?? 1.5,
      thickness: m.thickness ?? 0,
      clearcoat: m.clearcoat || 0,
      clearcoatRoughness: m.clearcoatRoughness || 0,
      sheen: m.sheen || 0,
    });
    if ((m.sheen || 0) > 0) mat.sheenColor = params.color.clone();
    if ((m.transmission || 0) > 0) {
      mat.transparent = false; // transmission does its own blending
      mat.depthWrite = true;
    }
  } else {
    mat = new THREE.MeshStandardMaterial(params);
  }
  if (params.transparent) mat.depthWrite = false;
  mat.userData.extra = m.extra || {};
  mat.userData.pxm = m;
  return mat;
}

function makeGeometry(mesh) {
  const g = new THREE.BufferGeometry();
  g.name = mesh.name || '';
  g.setAttribute('position', new THREE.BufferAttribute(typed(mesh.positions, Float32Array), 3));
  g.setAttribute('normal', new THREE.BufferAttribute(typed(mesh.normals, Float32Array), 3));
  if (mesh.uvs) g.setAttribute('uv', new THREE.BufferAttribute(typed(mesh.uvs, Float32Array), 2));
  if (mesh.colors) g.setAttribute('color', new THREE.BufferAttribute(typed(mesh.colors, Float32Array), 3));
  if (mesh.joints) g.setAttribute('skinIndex', new THREE.BufferAttribute(typed(mesh.joints, Uint16Array), 4));
  if (mesh.weights) g.setAttribute('skinWeight', new THREE.BufferAttribute(typed(mesh.weights, Float32Array), 4));
  g.setIndex(new THREE.BufferAttribute(typed(mesh.index, Uint32Array), 1));
  // groups index this mesh's own material list (one entry per group, see build());
  // a single-material mesh needs no groups at all
  const groups = mesh.groups || [];
  if (groups.length > 1) groups.forEach(([start, count], gi) => g.addGroup(start, count, gi));
  g.computeBoundingBox();
  g.computeBoundingSphere();
  return g;
}

function ensure(name) {
  let entry = cache.get(name);
  if (entry) return entry;
  const data = registry()[name];
  if (!data) {
    const have = Object.keys(registry()).join(', ') || '(none)';
    throw new Error(`PXM model "${name}" is not loaded (add <script src="assets/models/${name}.js">). Loaded: ${have}`);
  }
  if (data.format !== 'pxm' || data.version !== 1) throw new Error(`PXM model "${name}": unsupported format ${data.format} v${data.version}`);
  const mats = (data.materials || []).map(makeMaterial);
  const geoms = (data.meshes || []).map((mesh) => {
    const g = makeGeometry(mesh);
    // a vertex-colour material on a mesh without colours would render black: give it white colours
    if (!mesh.colors && (mesh.groups || []).some((gr) => mats[gr[2]]?.vertexColors)) {
      g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(g.attributes.position.count * 3).fill(1), 3));
    }
    return g;
  });
  let boneInverses = null;
  if (data.skin) {
    const f = typed(data.skin.inverseBind, Float32Array);
    boneInverses = data.skin.bones.map((_, i) => new THREE.Matrix4().fromArray(f, i * 16));
  }
  const bb = data.bbox || { min: [0, 0, 0], max: [0, 0, 0] };
  const bbox = new THREE.Box3(new THREE.Vector3(...bb.min), new THREE.Vector3(...bb.max));
  entry = { data, geoms, mats, boneInverses, bbox };
  cache.set(name, entry);
  return entry;
}

// ---------------------------------------------------------------- instance build

function applyOverride(mat, ov) {
  for (const [k, v] of Object.entries(ov)) {
    if (mat[k] instanceof THREE.Color) mat[k].set(v);
    else if (k in mat) mat[k] = v;
  }
  mat.needsUpdate = true;
}

function setTRS(obj, n) {
  if (n.pos) obj.position.fromArray(n.pos);
  if (n.quat) obj.quaternion.fromArray(n.quat);
  if (n.scale) obj.scale.fromArray(n.scale);
}

function instanceMaterials(entry, opts) {
  const overrides = opts.materials || {};
  const uniq = opts.uniqueMaterials;
  return entry.mats.map((m) => {
    const ov = overrides[m.name];
    const wantUnique = uniq === true || (Array.isArray(uniq) && uniq.includes(m.name));
    if (!ov && !wantUnique) return m;
    const c = m.clone();
    c.userData = { ...m.userData };
    if (ov) applyOverride(c, ov);
    return c;
  });
}

function build(name, opts = {}) {
  const entry = ensure(name);
  const d = entry.data;
  const mats = instanceMaterials(entry, opts);
  const shadows = opts.shadows !== false;

  const root = new THREE.Group();
  root.name = d.name;
  const objs = new Array(d.nodes.length);
  const nodesByName = {};
  const roles = {};
  const skinned = [];
  const skinNodes = new Set(d.skin ? d.skin.meshes : []);

  // 1. objects
  d.nodes.forEach((n, i) => {
    let obj;
    if (n.mesh >= 0) {
      const geom = entry.geoms[n.mesh];
      const groups = d.meshes[n.mesh].groups || [];
      const matList = groups.map((g) => mats[g[2]]);
      const material = matList.length === 1 ? matList[0] : matList;
      obj = skinNodes.has(i) ? new THREE.SkinnedMesh(geom, material) : new THREE.Mesh(geom, material);
      const allSeeThrough = matList.every((m) => m.transmission > 0 || (m.transparent && m.opacity < 0.6));
      obj.castShadow = shadows && (n.castShadow ?? !allSeeThrough);
      obj.receiveShadow = shadows && (n.receiveShadow ?? true);
      if (obj.isSkinnedMesh) {
        // culled against the rest-pose sphere padded by 2 m (a walk, a reach or a fall stays
        // inside it); SkinnedMesh.computeBoundingSphere would skin every vertex on the CPU
        if (!geom.boundingSphere) geom.computeBoundingSphere();
        obj.boundingSphere = geom.boundingSphere.clone();
        obj.boundingSphere.radius += SKIN_SPHERE_PAD;
        obj.frustumCulled = true;
        skinned.push(obj);
      }
    } else {
      obj = new THREE.Object3D();
    }
    obj.name = n.name;
    setTRS(obj, n);
    obj.visible = n.visible !== false;
    obj.userData.role = n.role || '';
    obj.userData.extra = n.extra || {};
    objs[i] = obj;
    nodesByName[n.name] = obj;
    for (const tag of (n.role || '').split(/[\s,]+/)) {
      if (!tag) continue;
      (roles[tag] ||= []).push(obj);
    }
  });

  // 2. bones
  const bones = [];
  const bonesByName = {};
  const restPose = {};
  if (d.skin) {
    d.skin.bones.forEach((b) => {
      const bone = new THREE.Bone();
      bone.name = b.name;
      setTRS(bone, b);
      bone.userData.tail = b.tail;
      bone.userData.length = b.length;
      bones.push(bone);
      bonesByName[b.name] = bone;
      restPose[b.name] = { pos: bone.position.clone(), quat: bone.quaternion.clone(), scale: bone.scale.clone() };
    });
    const armObj = objs[d.skin.armature] || root;
    d.skin.bones.forEach((b, i) => (b.parent >= 0 ? bones[b.parent] : armObj).add(bones[i]));
  }

  // 3. hierarchy
  d.nodes.forEach((n, i) => {
    let parent = root;
    if (n.bone && bonesByName[n.bone]) parent = bonesByName[n.bone];
    else if (n.parent >= 0) parent = objs[n.parent];
    parent.add(objs[i]);
  });

  // 4. markers
  const markers = {};
  for (const [mname, mk] of Object.entries(d.markers || {})) {
    const o = new THREE.Object3D();
    o.name = 'marker:' + mname;
    setTRS(o, mk);
    let parent = root;
    if (mk.bone && bonesByName[mk.bone]) parent = bonesByName[mk.bone];
    else if (mk.node >= 0 && objs[mk.node]) parent = objs[mk.node];
    parent.add(o);
    markers[mname] = o;
  }

  // 5. rest data for rotateFromRest() / resetPose(); the root is at identity right now, so
  // matrixWorld == model space
  root.updateMatrixWorld(true);
  for (const o of [...objs, ...bones]) {
    o.userData.restPos = o.position.clone();
    o.userData.restQuat = o.quaternion.clone();
    o.userData.restScale = o.scale.clone();
    o.userData.parentRestInv = o.parent.getWorldQuaternion(new THREE.Quaternion()).invert();
  }

  // 6. skeleton + bind
  let skeleton = null;
  if (d.skin) {
    skeleton = new THREE.Skeleton(bones, entry.boneInverses.map((m) => m.clone()));
    for (const sm of skinned) sm.bind(skeleton, sm.matrixWorld.clone());
  }

  const materialsByName = {};
  mats.forEach((m) => { materialsByName[m.name] = m; });

  root.userData = {
    pxm: { name: d.name, bbox: entry.bbox.clone(), data: d },
    nodes: nodesByName,
    roles,
    markers,
    bones: bonesByName,
    skeleton,
    skinned,
    materials: materialsByName,
    restPose,
  };
  return root;
}

// ---------------------------------------------------------------- public API

/** New instance of model `name` (decodes + caches geometry/materials on the first call). */
export function loadPXM(name, opts = {}) {
  return build(name, opts);
}

/** Cheap new instance sharing geometry/materials. `src` = model name or a group from loadPXM/clonePXM. */
export function clonePXM(src, opts = {}) {
  const name = typeof src === 'string' ? src : src?.userData?.pxm?.name;
  if (!name) throw new Error('clonePXM: pass a model name or a PXM group');
  return build(name, opts);
}

/** True when window.PX_MODELS has `name`. */
export function hasPXM(name) {
  return !!registry()[name];
}

/** Names of all models present in window.PX_MODELS. */
export function listPXM() {
  return Object.keys(registry());
}

/** Raw PXM object for `name` (read-only). */
export function pxmData(name) {
  return registry()[name] || null;
}

/**
 * Shared (cached) geometry + materials of one mesh node, for InstancedMesh (crop rows, fence posts).
 * Returns { geometry, material (single or array), materials, matrix (node's rest matrix in model
 * space; instance matrix = placement * matrix), node (raw PXM node) }. Bone-attached nodes: matrix
 * ignores the bone.
 */
export function pxmMeshParts(name, nodeName) {
  const entry = ensure(name);
  const d = entry.data;
  const n = d.nodes.find((x) => x.name === nodeName);
  if (!n || n.mesh < 0) throw new Error(`pxmMeshParts: ${name} has no mesh node ${nodeName}`);
  const groups = d.meshes[n.mesh].groups || [];
  const materials = groups.map((g) => entry.mats[g[2]]);
  const matrix = new THREE.Matrix4();
  const tmp = new THREE.Matrix4();
  for (let cur = n; cur; cur = cur.parent >= 0 ? d.nodes[cur.parent] : null) {
    tmp.compose(new THREE.Vector3(...cur.pos), new THREE.Quaternion(...cur.quat), new THREE.Vector3(...cur.scale));
    matrix.premultiply(tmp);
  }
  return { geometry: entry.geoms[n.mesh], material: materials.length === 1 ? materials[0] : materials, materials, matrix, node: n };
}

const _axis = new THREE.Vector3();
const _q = new THREE.Quaternion();
/**
 * Set a node's (or bone's) rotation to: its rest rotation, then `angle` radians about `axis`, where
 * `axis` is given in MODEL space at rest (e.g. new Vector3(0,0,1) = the model's lateral axis).
 * Independent of how the object was rotated in Blender, and absolute (call it every frame with the
 * total angle, deterministic for setTime). Wheels: rotateFromRest(w, Z, -distance / radius).
 * Steering: rotateFromRest(steer, Y, angle) (positive = toward the left, -Z). Fan: about X.
 * Pendulum: about Z (positive swings a hanging load toward +X, forward).
 * Children (a wheel under a steer pivot) follow their parent's current rotation.
 */
export function rotateFromRest(obj, axis, angle) {
  const u = obj.userData;
  _axis.copy(axis).applyQuaternion(u.parentRestInv).normalize();
  obj.quaternion.copy(_q.setFromAxisAngle(_axis, angle)).multiply(u.restQuat);
  return obj;
}

/** Put every bone AND node of a PXM instance back to its rest transform. */
export function resetPose(group) {
  const reset = (o) => {
    const u = o.userData;
    if (!u.restQuat) return;
    o.position.copy(u.restPos);
    o.quaternion.copy(u.restQuat);
    o.scale.copy(u.restScale);
  };
  Object.values(group.userData.bones || {}).forEach(reset);
  Object.values(group.userData.nodes || {}).forEach(reset);
}

/** Free cached GPU data of one model (or all). Instances already built keep working until disposed. */
export function disposePXMCache(name) {
  const names = name ? [name] : [...cache.keys()];
  for (const n of names) {
    const e = cache.get(n);
    if (!e) continue;
    e.geoms.forEach((g) => g.dispose());
    e.mats.forEach((m) => m.dispose());
    cache.delete(n);
  }
}
