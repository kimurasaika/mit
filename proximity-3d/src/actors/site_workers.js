// site_workers.js - construction-site look for the worker PXM models (wf-construction SPEC 6.5).
//
//   const g = makeSiteWorkerGroup('worker_a', 'yellow/orange');   // THREE.Group (a PXM clone)
//   new HumanActor(g, spec);                                        // HumanActor accepts a prebuilt PXM group
//
// look = "hat/vest": hat yellow | white | blue | orange; vest orange | lime | none.
//   (a) the `hat` node gets one merged procedural hard hat (shell + brim + ridge, props.hardHatGeometry)
//       placed level on the head (from the rig's head collision sphere) with a shared material per
//       colour; its bounding box is recomputed (the fall-off animation reads it, human.js:174-180);
//   (b) the body geometry is cloned once per (variant, vest) and the vertex colours of the shirt material
//       group are overwritten on the torso (hips / spine / chest bones) with the vest colour plus two
//       silver reflective bands (chest, waist); sleeves and collar keep the shirt colour;
//   (c) the 6 button meshes are hidden.
// Geometries and materials are cached per (variant, look): the same look returns the same geometry
// objects, every call returns a new group (one per actor). <= 16 draw calls per worker.

import * as THREE from '../../vendor/three.module.min.js';
import { clonePXM } from '../loader.js';
import { lin } from '../proc.js';
import { hardHatGeometry } from '../props.js';

export const HAT_COLORS = { yellow: '#f2c200', white: '#f1f2ee', blue: '#1f5fbf', orange: '#f26a1b' };
export const VEST_COLORS = { orange: '#f97316', lime: '#a3e635', none: null };
const SILVER = '#d9dde0';

const _hatGeo = new Map();     // variant -> BufferGeometry (in the hat node's local frame)
const _hatMat = new Map();     // colour -> MeshStandardMaterial (shared)
const _bodyGeo = new Map();    // `${variant}|${vest}` -> BufferGeometry (body clone with the vest)

/** parse "hat/vest" (unknown parts fall back to yellow / orange) */
export function parseLook(look) {
  const [h, v] = String(look || 'yellow/orange').toLowerCase().split('/');
  return { hat: HAT_COLORS[h] ? h : 'yellow', vest: v in VEST_COLORS ? v : 'orange' };
}

function hatMaterial(name) {
  if (!_hatMat.has(name)) {
    const m = new THREE.MeshStandardMaterial({ color: HAT_COLORS[name], roughness: 0.38, metalness: 0.0 });
    m.name = 'hard_hat_' + name;
    _hatMat.set(name, m);
  }
  return _hatMat.get(name);
}

/** largest head collision sphere of the rig (head-bone space): { c: Vector3, r } */
function headSphere(group) {
  let rig = {};
  try { rig = JSON.parse(group.userData.nodes.rig?.userData?.extra?.rig || '{}'); } catch (err) { rig = {}; }
  let best = null;
  for (const p of rig.proxies || []) {
    if (p[0] !== 'head') continue;
    if (!best || p[2] > best.r) best = { c: new THREE.Vector3().fromArray(p[1]), r: p[2] };
  }
  return best || { c: new THREE.Vector3(0, 0.0775, 0), r: 0.085 };
}

function hardHatFor(variant, group, hat) {
  if (_hatGeo.has(variant)) return _hatGeo.get(variant);
  const { c, r } = headSphere(group);
  const k = r / 0.0848;                                   // worker_a head radius = the design size
  const geo = hardHatGeometry();
  // in head-bone space: level, rim at the head centre (brow line), a touch forward
  const place = new THREE.Matrix4().compose(
    new THREE.Vector3(c.x + 0.006 * k, c.y + 0.02 * r, c.z), new THREE.Quaternion(), new THREE.Vector3(k, k, k));
  // into the hat node's frame (its parent is the head bone)
  const ud = hat.userData;
  const rest = new THREE.Matrix4().compose(ud.restPos || hat.position, ud.restQuat || hat.quaternion, ud.restScale || hat.scale);
  geo.applyMatrix4(rest.clone().invert().multiply(place));
  geo.computeVertexNormals();
  geo.computeBoundingBox();
  geo.computeBoundingSphere();
  _hatGeo.set(variant, geo);
  return geo;
}

function vestBodyFor(variant, vest, body, group) {
  const key = `${variant}|${vest}`;
  if (_bodyGeo.has(key)) return _bodyGeo.get(key);
  const src = body.geometry;
  const geo = src.clone();
  const mats = Array.isArray(body.material) ? body.material : [body.material];
  const shirtIdx = mats.findIndex((m) => m && m.name === 'shirt');
  const grp = geo.groups.find((g) => g.materialIndex === shirtIdx);
  const col = geo.attributes.color;
  if (grp && col) {
    const color = col.clone();
    geo.setAttribute('color', color);
    const bones = body.skeleton ? body.skeleton.bones.map((b) => b.name) : [];
    const torso = new Set(['hips', 'spine', 'chest']);
    const B = group.userData.bones;
    const wy = (n) => { const b = B[n]; b.updateWorldMatrix(true, false); return new THREE.Vector3().setFromMatrixPosition(b.matrixWorld).y; };
    const hipsY = wy('hips'), chestY = wy('chest'), neckY = wy('neck');
    const bandW = 0.045 * (chestY - hipsY) / 0.26;
    const chestBand = [chestY - 0.01, chestY - 0.01 + bandW], waistBand = [hipsY + 0.06, hipsY + 0.06 + bandW];
    const top = neckY - 0.07 * (chestY - hipsY) / 0.26;   // V-neck / shoulder line: shirt above
    const vc = lin(VEST_COLORS[vest]), sc = lin(SILVER);
    const idx = geo.index, pos = geo.attributes.position, si = geo.attributes.skinIndex, sw = geo.attributes.skinWeight;
    const seen = new Set();
    for (let i = grp.start; i < grp.start + grp.count; i++) {
      const v = idx.getX(i);
      if (seen.has(v)) continue;
      seen.add(v);
      let bi = 0, bw = -1;
      for (let k = 0; k < 4; k++) { const w = sw.getComponent(v, k); if (w > bw) { bw = w; bi = si.getComponent(v, k); } }
      if (!torso.has(bones[bi])) continue;
      const y = pos.getY(v);
      if (y > top) continue;
      const band = (y >= chestBand[0] && y <= chestBand[1]) || (y >= waistBand[0] && y <= waistBand[1]);
      const c = band ? sc : vc;
      color.setXYZ(v, c[0], c[1], c[2]);
    }
    color.needsUpdate = true;
  }
  _bodyGeo.set(key, geo);
  return geo;
}

/**
 * Worker PXM clone with the construction look. variant 'worker_a' | 'worker_b'; look "hat/vest".
 * Returns a THREE.Group (userData as clonePXM, plus userData.look).
 */
export function makeSiteWorkerGroup(variant = 'worker_a', look = 'yellow/orange') {
  const L = parseLook(look);
  const g = clonePXM(variant, { uniqueMaterials: ['armband_led'] });
  const ud = g.userData;
  // (a) hard hat
  const hat = ud.roles && ud.roles.hat && ud.roles.hat[0];
  if (hat) {
    hat.geometry = hardHatFor(variant, g, hat);
    hat.material = hatMaterial(L.hat);
    hat.castShadow = true;
  }
  // (b) vest on the shirt
  const body = ud.nodes && ud.nodes.body;
  if (body && L.vest !== 'none') body.geometry = vestBodyFor(variant, L.vest, body, g);
  // (c) buttons hidden (a vest is worn over the shirt)
  for (const b of (ud.roles && ud.roles.button) || []) b.visible = false;
  ud.look = `${L.hat}/${L.vest}`;
  g.name = `${variant}_site_${L.hat}_${L.vest}`;
  return g;
}

/** draw calls of a group (visible meshes x material groups), for tests */
export function countDrawCalls(group) {
  let n = 0;
  group.traverse((o) => {
    if (!o.isMesh) return;
    for (let p = o; p; p = p.parent) if (p.visible === false) return;
    n += Array.isArray(o.material) ? Math.max(1, o.geometry.groups.length) : 1;
  });
  return n;
}
