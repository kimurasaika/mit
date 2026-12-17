// site.js - the construction site (theme 'construction') built from meta.scenario_meta.site
// (proxsim site_construction.SITE, wf-construction SPEC 6.2): hoarding, gate, guard booth, worker
// barracks, toilet / store / office containers, open sheds, material piles, the excavation pit, the
// spoil heap, the 2-storey RC frame with its stair core and scaffold, signs, concrete decals.
//
//   const g = buildSite(site, seed, texFactory);   // THREE.Group, merged per material
//   const tex = siteTextures(seed);                 // browser texture factory (canvas); Node: pass null
//
// Everything that does not move is baked: each feature is built from props.js parts, then all meshes
// of the site are merged per material class (material colour -> vertex colour), so the whole site
// costs <= 110 draw calls (SPEC 7.2). Repeated parts (hoarding panels, scaffold tubes, starter bars,
// shoring props) are InstancedMeshes. Containers keep their ISO 668 sizes (never stretched).
// The pit floor sits below ground: env.js cuts the matching hole in the ground plane.
//
// Coordinates: sim (x east, y north) -> three (x, h, -y). Deterministic (seeded). No textures are made
// here without a texFactory, so Node tests can build the site without a canvas.

import * as THREE from '../vendor/three.module.min.js';
import * as P from './props.js';
import {
  mulberry32, lin, mergeGeometries, lateriteTexture, concreteTexture, excavatedSoilTexture,
} from './proc.js';

const S2T = (x, y, h = 0) => new THREE.Vector3(x, h, -y);
/** rotation.y that turns a prop's local +Z toward the sim direction angle a (rad, CCW from +x) */
const faceZ = (a) => a + Math.PI / 2;
/** rotation.y that turns a prop's local +X toward the sim direction angle a */
const faceX = (a) => a;

export const KNOWN_KINDS = ['guard_booth', 'gate', 'barracks', 'container20', 'container40', 'container_office',
  'open_shed', 'sand_pile', 'rebar_bundles', 'pipe_stack', 'pit', 'spoil_heap', 'rc_frame', 'stair_core', 'scaffold'];

// ------------------------------------------------------------------ baking (merge per material class)

const _vcMats = new Map();
function vcMaterial(metal, rough, side) {
  const k = `${metal}|${rough}|${side}`;
  if (!_vcMats.has(k)) {
    _vcMats.set(k, new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, metalness: metal, roughness: rough, side }));
  }
  return _vcMats.get(k);
}

/** world-scale box-projected UVs (texture tile `tile` m) for a geometry already in site space */
function boxUV(geo, tile = 2) {
  const p = geo.attributes.position, n = geo.attributes.normal;
  const uv = new Float32Array(p.count * 2);
  for (let i = 0; i < p.count; i++) {
    const ax = Math.abs(n.getX(i)), ay = Math.abs(n.getY(i)), az = Math.abs(n.getZ(i));
    let u, v;
    if (ay >= ax && ay >= az) { u = p.getX(i); v = p.getZ(i); } else if (ax >= az) { u = p.getZ(i); v = p.getY(i); } else { u = p.getX(i); v = p.getY(i); }
    uv[i * 2] = u / tile; uv[i * 2 + 1] = v / tile;
  }
  geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
}

class Baker {
  constructor() { this.buckets = new Map(); this.keep = []; }

  /** add every mesh under obj (obj positioned in site space; matrices updated here) */
  add(obj) {
    obj.updateMatrixWorld(true);
    const list = [];
    obj.traverse((o) => { if (o.isMesh) list.push(o); });
    for (const m of list) {
      if (m.isInstancedMesh || m.userData.keep) { this.keep.push(m); continue; }
      const mat = m.material;
      let geo = m.geometry.clone();
      geo.applyMatrix4(m.matrixWorld);
      if (!geo.attributes.normal) geo.computeVertexNormals();
      const textured = !!(mat.map || mat.userData.tile);
      const c = textured || !mat.color ? new THREE.Color(1, 1, 1) : mat.color;
      const n = geo.attributes.position.count;
      const col = new Float32Array(n * 3);
      const src = mat.vertexColors && geo.attributes.color ? geo.attributes.color : null;
      for (let i = 0; i < n; i++) {
        const k = src ? [src.getX(i), src.getY(i), src.getZ(i)] : [1, 1, 1];
        col[i * 3] = c.r * k[0]; col[i * 3 + 1] = c.g * k[1]; col[i * 3 + 2] = c.b * k[2];
      }
      geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
      let key, out;
      if (textured) {
        key = 'tex:' + mat.uuid; out = mat;
        boxUV(geo, mat.userData.tile || 2);
      } else {
        if (geo.attributes.uv) geo.deleteAttribute('uv');
        if (mat.transparent || mat.userData.decal || (mat.emissive && mat.emissiveIntensity > 0 && mat.emissive.getHex() !== 0)) {
          key = 'own:' + mat.uuid; out = mat;
        } else {
          const metal = Math.round((mat.metalness || 0) * 4) / 4, rough = Math.round((mat.roughness ?? 0.8) * 5) / 5;
          const side = mat.side === THREE.DoubleSide ? THREE.DoubleSide : THREE.FrontSide;
          key = `vc:${metal}:${rough}:${side}`; out = vcMaterial(metal, rough, side);
        }
      }
      if (geo.attributes.uv && !key.startsWith('tex:')) geo.deleteAttribute('uv');
      for (const a of Object.keys(geo.attributes)) if (!['position', 'normal', 'uv', 'color'].includes(a)) geo.deleteAttribute(a);
      if (!this.buckets.has(key)) this.buckets.set(key, { mat: out, geos: [], cast: false });
      const b = this.buckets.get(key);
      b.geos.push(geo);
      b.cast = b.cast || m.castShadow;
    }
  }

  build(group) {
    for (const [key, b] of this.buckets) {
      const geo = mergeGeometries(b.geos);
      const mat = b.mat;
      if (key.startsWith('tex:')) { mat.vertexColors = true; mat.needsUpdate = true; }
      const mesh = new THREE.Mesh(geo, mat);
      mesh.name = 'site:' + key;
      mesh.castShadow = b.cast && !mat.transparent;
      mesh.receiveShadow = true;
      if (mat.userData.decal) { mesh.castShadow = false; mesh.renderOrder = 1; }
      group.add(mesh);
    }
    for (const m of this.keep) group.attach(m);
    return group;
  }
}

// ------------------------------------------------------------------ materials needing textures

function texMaterials(tf) {
  const T = (name) => (tf && tf[name] ? tf[name]() : null);
  // tint with a texture, plain colour without one (texFactory null: Node tests have no canvas)
  const mk = (name, tint, plain, rough, tile, extra = {}) => {
    const map = T(name);
    const m = new THREE.MeshStandardMaterial({ color: map ? tint : plain, roughness: rough, metalness: 0, map, ...extra });
    m.userData.tile = tile;
    return m;
  };
  return {
    concrete: mk('concrete', '#ffffff', '#a9a69e', 0.9, 2.2),
    decal: (() => {
      const m = mk('concrete', '#f4f2ec', '#b7b4ac', 0.92, 2.6, { polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
      m.userData.decal = true;
      return m;
    })(),
    soil: mk('excavated', '#ffffff', '#5e4836', 0.97, 2.4),
    brick: mk('brick', '#ffffff', '#9e4f36', 0.85, 1.2),
    paint: (() => {
      const m = new THREE.MeshStandardMaterial({ color: '#f4f4ef', roughness: 0.6, metalness: 0, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
      m.userData.decal = true; m.userData.keepColor = true;
      return m;
    })(),
  };
}

// ------------------------------------------------------------------ features

const rectInfo = (r) => ({ x0: Math.min(r[0], r[2]), y0: Math.min(r[1], r[3]), x1: Math.max(r[0], r[2]), y1: Math.max(r[1], r[3]), cx: (r[0] + r[2]) / 2, cy: (r[1] + r[3]) / 2, lx: Math.abs(r[2] - r[0]), ly: Math.abs(r[3] - r[1]) });

function place(obj, x, y, rotY = 0, h = 0) {
  obj.position.copy(S2T(x, y, h));
  obj.rotation.y = rotY;
  return obj;
}

function boxMesh(w, h, d, material, x, y, z) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), material);
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  return m;
}

/** sim-space box [x0,y0,x1,y1] from z0 to z1 */
function simBox(x0, y0, x1, y1, z0, z1, material) {
  return boxMesh(Math.abs(x1 - x0), z1 - z0, Math.abs(y1 - y0), material, (x0 + x1) / 2, (z0 + z1) / 2, -(y0 + y1) / 2);
}

function guardBooth(f) {
  const R = rectInfo(f.rect), g = new THREE.Group();
  const h = f.h || 2.6, wall = P.pm('#f1f1ec', 0.1, 0.6), trim = P.pm('#2f63b0', 0.3, 0.5), glass = P.pm('#22303a', 0.3, 0.15);
  const w = R.lx, d = R.ly;
  g.add(boxMesh(w + 0.3, 0.15, d + 0.3, P.materials.concrete(), 0, 0.075, 0));
  g.add(boxMesh(w, 1.0, d, wall, 0, 0.65, 0));
  for (const [x, z] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) g.add(boxMesh(0.1, h - 0.4, 0.1, trim, x * (w / 2 - 0.05), 0.15 + (h - 0.4) / 2, z * (d / 2 - 0.05)));
  g.add(boxMesh(w - 0.1, h - 1.55, 0.03, glass, 0, 1.15 + (h - 1.55) / 2, d / 2 - 0.02));
  g.add(boxMesh(w - 0.1, h - 1.55, 0.03, glass, 0, 1.15 + (h - 1.55) / 2, -d / 2 + 0.02));
  g.add(boxMesh(0.03, h - 1.55, d - 0.1, glass, w / 2 - 0.02, 1.15 + (h - 1.55) / 2, 0));
  g.add(boxMesh(0.03, h - 0.4, 0.8, trim, -w / 2 + 0.02, 0.15 + (h - 0.4) / 2, 0.3));
  g.add(boxMesh(w + 0.6, 0.12, d + 0.6, trim, 0, h - 0.2, 0));
  g.add(boxMesh(w + 0.7, 0.05, d + 0.7, P.pm('#e9ecea', 0.3, 0.5), 0, h - 0.11, 0));
  return place(g, R.cx, R.cy);
}

function gate(f) {
  const R = rectInfo(f.rect), g = new THREE.Group();
  const h = f.h || 2.2, len = Math.max(R.lx, R.ly), along = R.lx >= R.ly;
  const steel = P.pm('#8b949a', 0.6, 0.45), post = P.pm('#2f8f46', 0.3, 0.5);
  // gate posts at both sides of the opening, a track, and the open leaf slid inside beyond +end
  for (const s of [-1, 1]) g.add(boxMesh(0.25, h + 0.5, 0.25, post, s * (len / 2 + 0.12), (h + 0.5) / 2, 0));
  const leaf = new THREE.Group();
  leaf.add(boxMesh(len, 0.08, 0.06, steel, 0, 0.2, 0), boxMesh(len, 0.08, 0.06, steel, 0, h - 0.05, 0));
  for (const s of [-1, 1]) leaf.add(boxMesh(0.08, h, 0.06, steel, s * (len / 2 - 0.04), h / 2, 0));
  const nb = Math.round(len / 0.12);
  for (let i = 1; i < nb; i++) leaf.add(boxMesh(0.02, h - 0.3, 0.02, steel, -len / 2 + (i * len) / nb, h / 2 + 0.07, 0));
  for (const x of [-len / 2 + 0.4, len / 2 - 0.4]) {
    const w = new THREE.Mesh(new THREE.CylinderGeometry(0.1, 0.1, 0.06, 12).rotateX(Math.PI / 2), P.materials.rubber());
    w.position.set(x, 0.1, 0); leaf.add(w);
  }
  if (f.open !== false) leaf.position.set(len + 0.3, 0, -0.35); else leaf.position.set(0, 0, 0);
  g.add(leaf);
  return place(g, R.cx, R.cy, along ? 0 : Math.PI / 2);
}

function barracksF(f, site, seed) {
  const R = rectInfo(f.rect);
  const camp = (site.zones || []).find((z) => z.id === 'camp');
  const target = camp ? rectInfo(camp.rect).cy : R.cy - 1;
  const southFacing = target < R.cy;                       // walkway toward the camp street
  const h = f.h || 5.6, storeys = f.storeys || 2;
  const g = P.barracks(R.lx, R.ly, { storeys, h, seed, wallHex: f.walls === 'galvanised' ? '#a9b2b8' : '#2f6db3' });
  // the prop's walkway is on local +Z: +Z -> sim -y (south) at rotation 0
  const out = place(g, R.cx, R.cy, southFacing ? 0 : Math.PI);
  if (f.laundry && storeys > 1) {                     // washing hung along the upper walkway
    const line = P.laundryLine(Math.min(8, R.lx * 0.35), seed + 3);
    line.position.set(R.lx * 0.12, 0.2 + (h - 0.5) / storeys + 0.05, R.ly / 2 - 0.6);
    line.scale.setScalar(0.85);
    g.add(line);
  }
  return out;
}

function containerF(f, L, seed) {
  const R = rectInfo(f.rect);
  const colors = ['#8b3a2b', '#2d5a8a', '#3c6b4a', '#7d8285', '#a35a2a'];
  const c = P.isoContainer(L, { color: f.color || colors[(seed >>> 0) % colors.length], variant: f.variant || null });
  const alongX = R.lx >= R.ly;
  // toilets: doors (local +Z) face west / south toward the site; plain containers: doors (+X) face the site centre
  const rot = alongX ? 0 : (f.variant === 'toilet' ? -Math.PI / 2 : Math.PI / 2);
  const g = new THREE.Group();
  g.add(place(c, 0, 0, rot));
  g.add(boxMesh(R.lx + 0.4, 0.12, R.ly + 0.4, P.materials.concrete(), 0, 0.06 - 0.1, 0));
  c.position.y = 0.02;
  return place(g, R.cx, R.cy);
}

function officeF(f) {
  const R = rectInfo(f.rect);
  const g = P.containerOffice({ units: f.units || 3, stack: f.stack || 2, ac: f.ac_units !== false, stair: f.stair !== false });
  // long axis along sim x when lx > ly / units
  const alongX = R.lx >= R.ly / (f.units || 3);
  return place(g, R.cx, R.cy, alongX ? 0 : Math.PI / 2);
}

function openShed(f, seed) {
  const R = rectInfo(f.rect), g = new THREE.Group();
  const h = f.h || 3.2, steel = P.pm('#5d6266', 0.5, 0.55);
  const lx = R.lx, lz = R.ly;
  const nx = Math.max(2, Math.round(lx / 3.3) + 1), nz = Math.max(2, Math.round(lz / 4) + 1);
  for (let i = 0; i < nx; i++) for (let j = 0; j < nz; j++) {
    if (j > 0 && j < nz - 1) continue;
    g.add(boxMesh(0.12, h, 0.12, steel, -lx / 2 + (lx * i) / (nx - 1), h / 2, -lz / 2 + (lz * j) / (nz - 1)));
  }
  for (const z of [-lz / 2, lz / 2]) g.add(boxMesh(lx, 0.15, 0.1, steel, 0, h - 0.07, z));
  const rng = mulberry32(seed);
  const slope = 0.1;
  const roofGeo = P.corrugated(lx + 0.8, (lz + 0.8) / Math.cos(slope), { rng, amp: 0.02, rustiness: 0.2 });
  const roof = new THREE.Mesh(roofGeo, P.siteRoof());
  roof.position.set(0, h + 0.15, 0); roof.rotation.x = slope;
  roof.castShadow = true; roof.receiveShadow = true;
  g.add(roof);
  g.add(boxMesh(lx + 0.3, 0.1, lz + 0.3, P.materials.concrete(), 0, 0.05, 0));
  if (f.use === 'canteen') {
    for (let i = 0; i < 4; i++) {
      const t = P.benchTable(2.0);
      t.position.set(-lx / 2 + 1.8 + (i % 2) * (lx - 3.6), 0.1, (i < 2 ? -1 : 1) * lz * 0.2);
      g.add(t);
    }
    g.add(boxMesh(2.4, 0.9, 0.7, P.pm('#a9b0b4', 0.6, 0.4), lx / 2 - 1.5, 0.55, -lz / 2 + 0.6));
  } else if (f.use === 'rebar_bending') {
    const steelT = P.pm('#3f4448', 0.5, 0.6);
    for (let i = 0; i < 3; i++) {
      const x = -lx / 2 + 2 + i * 3;
      g.add(boxMesh(2.4, 0.08, 0.9, steelT, x, 0.85, -lz / 4));
      for (const s of [-1, 1]) g.add(boxMesh(0.08, 0.85, 0.8, steelT, x + s * 1.1, 0.42, -lz / 4));
      g.add(boxMesh(0.5, 0.3, 0.5, P.pm('#e0a51c', 0.3, 0.5), x + 0.6, 1.05, -lz / 4));
    }
    const rb = P.rebarBundle(lx - 1.5, 2, seed + 1);
    rb.position.set(0, 0.1, lz / 4);
    g.add(rb);
  }
  return place(g, R.cx, R.cy);
}

function pileF(f, kind, seed, M = null) {
  const R = rectInfo(f.rect);
  const m = P.pile(kind, R.lx, R.ly, Math.abs(f.h || 1.8), seed);
  // spoil heap: the pit's excavated-soil texture (same batch as the pit, no extra draw call); the
  // smooth vertex colours alone read as a blur from the orbit and top views
  if (M && kind === 'spoil') m.material = M.soil;
  return place(m, R.cx, R.cy, 0, -0.02);
}

function rebarF(f, seed) {
  const R = rectInfo(f.rect);
  const alongX = R.lx >= R.ly;
  const len = Math.min(f.bar_length || 12, Math.max(R.lx, R.ly) - 0.2);
  const g = P.rebarBundle(len, Math.max(1, Math.min(4, Math.floor(Math.min(R.lx, R.ly) / 0.6))), seed);
  return place(g, R.cx, R.cy, alongX ? 0 : Math.PI / 2);
}

function pipesF(f) {
  const R = rectInfo(f.rect);
  const alongX = R.lx >= R.ly;
  const rows = 3, h = Math.abs(f.h || 1.2);
  const r = Math.max(0.08, (h - 0.1) / (2 + (rows - 1) * 1.73));
  const g = P.pipeStack(Math.max(R.lx, R.ly) - 0.2, rows, r);
  return place(g, R.cx, R.cy, alongX ? 0 : Math.PI / 2);
}

function pitF(f, M, site) {
  const R = rectInfo(f.rect), g = new THREE.Group();
  const D = f.depth || Math.abs(f.h || 2.5), inset = Math.min(0.9, D * 0.32);
  // floor + 4 battered walls (sim space), excavated soil
  const fx0 = R.x0 + inset, fx1 = R.x1 - inset, fy0 = R.y0 + inset, fy1 = R.y1 - inset;
  const pos = [];
  const quad = (a, b, c, d) => pos.push(...a, ...b, ...c, ...a, ...c, ...d);
  const V3 = (x, y, h) => [x, h, -y];
  quad(V3(fx0, fy0, -D), V3(fx1, fy0, -D), V3(fx1, fy1, -D), V3(fx0, fy1, -D));               // floor (normal +y)
  quad(V3(R.x0, R.y0, 0), V3(R.x1, R.y0, 0), V3(fx1, fy0, -D), V3(fx0, fy0, -D));              // south wall
  quad(V3(R.x1, R.y1, 0), V3(R.x0, R.y1, 0), V3(fx0, fy1, -D), V3(fx1, fy1, -D));              // north wall
  quad(V3(R.x0, R.y1, 0), V3(R.x0, R.y0, 0), V3(fx0, fy0, -D), V3(fx0, fy1, -D));              // west wall
  quad(V3(R.x1, R.y0, 0), V3(R.x1, R.y1, 0), V3(fx1, fy1, -D), V3(fx1, fy0, -D));              // east wall
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  geo.computeVertexNormals();
  // orient faces upward / inward (fix winding by normal test)
  const p = geo.attributes.position;
  const fix = [];
  for (let i = 0; i < p.count; i += 3) {
    const a = new THREE.Vector3().fromBufferAttribute(p, i), b = new THREE.Vector3().fromBufferAttribute(p, i + 1), c = new THREE.Vector3().fromBufferAttribute(p, i + 2);
    const n = b.clone().sub(a).cross(c.clone().sub(a));
    if (n.y < 0) fix.push(i);
  }
  for (const i of fix) {
    const t = [p.getX(i + 1), p.getY(i + 1), p.getZ(i + 1)];
    p.setXYZ(i + 1, p.getX(i + 2), p.getY(i + 2), p.getZ(i + 2));
    p.setXYZ(i + 2, ...t);
  }
  geo.computeVertexNormals();
  const soil = new THREE.Mesh(geo, M.soil);
  soil.receiveShadow = true;
  g.add(soil);
  // water-filled barriers on the listed edges, tape on the others
  const edgeAt = (e, d) => ({ N: [[R.x0, R.y1 + d], [R.x1, R.y1 + d]], S: [[R.x0, R.y0 - d], [R.x1, R.y0 - d]], W: [[R.x0 - d, R.y0], [R.x0 - d, R.y1]], E: [[R.x1 + d, R.y0], [R.x1 + d, R.y1]] }[e]);
  const signs = (site.signs || []).map((s) => s.at);
  for (const e of f.barriers || []) {
    if (!edgeAt(e, 0)) continue;
    const [[ax, ay], [bx, by]] = edgeAt(e, 0.45);
    const L = Math.hypot(bx - ax, by - ay), n = Math.floor(L / 1.5);
    const ang = Math.atan2(by - ay, bx - ax);
    for (let i = 0; i < n; i++) {
      const t = (i + 0.5) / n, x = ax + (bx - ax) * t, y = ay + (by - ay) * t;
      if (signs.some(([sx, sy]) => Math.hypot(sx - x, sy - y) < 1.4)) continue;
      const b = P.waterBarrier(i % 2 ? '#f2f1ec' : '#e8501e');
      g.add(place(b, x, y, faceX(ang)));
    }
  }
  for (const e of f.tape || []) {
    if (!edgeAt(e, 0)) continue;
    const [[ax, ay], [bx, by]] = edgeAt(e, 0.3);
    const L = Math.hypot(bx - ax, by - ay), n = Math.max(2, Math.ceil(L / 3));
    for (let i = 0; i <= n; i++) {
      const t = i / n;
      g.add(simBox(ax + (bx - ax) * t - 0.03, ay + (by - ay) * t - 0.03, ax + (bx - ax) * t + 0.03, ay + (by - ay) * t + 0.03, 0, 1.1, P.pm('#d8d2c2', 0, 0.8)));
    }
    const ang = Math.atan2(by - ay, bx - ax);
    for (let k = 0; k < Math.ceil(L / 0.6); k++) {           // red / white tape segments
      const t0 = (k * 0.6) / L, t1 = Math.min(1, ((k + 1) * 0.6) / L);
      const m = boxMesh((t1 - t0) * L, 0.07, 0.006, P.pm(k % 2 ? '#f4f4f0' : '#d02a22', 0, 0.6), 0, 0, 0);
      m.position.copy(S2T(ax + (bx - ax) * (t0 + t1) / 2, ay + (by - ay) * (t0 + t1) / 2, 0.95));
      m.rotation.y = faceX(ang);
      m.castShadow = false;
      g.add(m);
    }
  }
  return g;
}

function rcFrame(f, M, seed) {
  const R = rectInfo(f.rect), g = new THREE.Group();
  const cs = f.col_size || 0.6, sh = f.storey_h || 3.6, lv = f.levels || 2, H = sh * lv;
  const xs = f.cols_x || [R.x0, R.x1], ys = f.cols_y || [R.y0, R.y1];
  for (const x of xs) for (const y of ys) g.add(simBox(x - cs / 2, y - cs / 2, x + cs / 2, y + cs / 2, 0, H, M.concrete));
  // beams under each level above ground (all bays at L2 when beams_l2)
  const bw = 0.3, bd = 0.5;
  for (let k = 1; k < lv; k++) {
    if (k === 1 && f.beams_l2 === false) continue;
    const top = k * sh;
    for (const y of ys) for (let i = 0; i < xs.length - 1; i++) g.add(simBox(xs[i] + cs / 2, y - bw / 2, xs[i + 1] - cs / 2, y + bw / 2, top - bd, top, M.concrete));
    for (const x of xs) for (let j = 0; j < ys.length - 1; j++) g.add(simBox(x - bw / 2, ys[j] + cs / 2, x + bw / 2, ys[j + 1] - cs / 2, top - bd, top, M.concrete));
  }
  // L2 slab strip on shoring props (eucalyptus poles) + plywood soffit
  const m4 = new THREE.Matrix4();
  if (f.slab_l2) {
    const [sx0, sy0, sx1, sy1] = f.slab_l2;
    g.add(simBox(sx0 - 0.15, sy0 - 0.15, sx1 + 0.15, sy1 + 0.15, sh - 0.02, sh + 0.14, M.concrete));
    g.add(simBox(sx0 - 0.1, sy0 - 0.1, sx1 + 0.1, sy1 + 0.1, sh - 0.06, sh - 0.02, P.pm('#a0724a', 0, 0.85)));
    if (f.shoring !== false) {
      const props = [];
      for (let x = sx0 + 0.6; x < sx1 - 0.3; x += 1.0) for (let y = sy0 + 0.6; y < sy1 - 0.3; y += 1.0) {
        if (xs.some((c) => Math.abs(c - x) < 0.5) && ys.some((c) => Math.abs(c - y) < 0.5)) continue;
        props.push([x, y]);
      }
      const geo = new THREE.CylinderGeometry(0.04, 0.05, sh - 0.06, 6);
      geo.translate(0, (sh - 0.06) / 2, 0);
      const im = new THREE.InstancedMesh(geo, P.pm('#b9a27a', 0, 0.85), props.length);
      const rng = mulberry32(seed + 77);
      const q = new THREE.Quaternion(), e = new THREE.Euler();
      props.forEach(([x, y], i) => { e.set((rng() - 0.5) * 0.03, 0, (rng() - 0.5) * 0.03); q.setFromEuler(e); m4.compose(S2T(x, y, 0), q, new THREE.Vector3(1, 1, 1)); im.setMatrixAt(i, m4); });
      im.castShadow = true; im.receiveShadow = true; im.computeBoundingSphere(); im.name = 'shoring';
      g.add(im);
    }
  }
  // rebar starters on the top of every column
  if (f.starters !== false) {
    const bars = [];
    for (const x of xs) for (const y of ys) for (const dx of [-1, 0, 1]) for (const dy of [-1, 0, 1]) if (dx || dy) bars.push([x + dx * (cs / 2 - 0.07), y + dy * (cs / 2 - 0.07)]);
    const geo = new THREE.CylinderGeometry(0.012, 0.012, 1.1, 5);
    geo.translate(0, 0.55, 0);
    const im = new THREE.InstancedMesh(geo, P.pm('#6e3f27', 0.45, 0.75), bars.length);
    bars.forEach(([x, y], i) => { m4.makeTranslation(x, H, -y); im.setMatrixAt(i, m4); });
    im.castShadow = false; im.receiveShadow = false; im.computeBoundingSphere(); im.name = 'starters';
    g.add(im);
  }
  // red-brick infill on the west face bays (with a window opening)
  for (const [y0, y1] of f.infill_west_bays || []) {
    const x = R.x0, a = y0 + cs / 2, b = y1 - cs / 2, top = sh - bd;
    if (f.infill_openings !== false) {
      const w0 = (a + b) / 2 - 0.7, w1 = (a + b) / 2 + 0.7;
      g.add(simBox(x - 0.06, a, x + 0.06, b, 0, 0.9, M.brick));
      g.add(simBox(x - 0.06, a, x + 0.06, b, 2.0, top, M.brick));
      g.add(simBox(x - 0.06, a, x + 0.06, w0, 0.9, 2.0, M.brick));
      g.add(simBox(x - 0.06, w1, x + 0.06, b, 0.9, 2.0, M.brick));
      g.add(simBox(x - 0.07, w0 - 0.05, x + 0.07, w1 + 0.05, 2.0, 2.12, M.concrete));          // lintel
    } else g.add(simBox(x - 0.06, a, x + 0.06, b, 0, top, M.brick));
  }
  // ground slab of the building (decal) + formwork stacks
  g.add(simBox(R.x0 - 0.4, R.y0 - 0.4, R.x1 + 0.4, R.y1 + 0.4, -0.05, 0.02, M.decal));
  return g;
}

function stairCore(f, M) {
  const R = rectInfo(f.rect), g = new THREE.Group();
  const H = f.h || 7.2, t = 0.2;
  const door = [R.cx - 0.6, R.cx + 0.6];                     // opening on the south wall
  g.add(simBox(R.x0, R.y1 - t, R.x1, R.y1, 0, H, M.concrete));
  g.add(simBox(R.x0, R.y0, R.x0 + t, R.y1, 0, H, M.concrete));
  g.add(simBox(R.x1 - t, R.y0, R.x1, R.y1, 0, H, M.concrete));
  g.add(simBox(R.x0, R.y0, door[0], R.y0 + t, 0, H, M.concrete));
  g.add(simBox(door[1], R.y0, R.x1, R.y0 + t, 0, H, M.concrete));
  g.add(simBox(door[0], R.y0, door[1], R.y0 + t, 2.2, H, M.concrete));
  g.add(simBox(R.x0, R.y0, R.x1, R.y1, H / 2 - 0.15, H / 2, M.concrete));                   // landing
  return g;
}

function scaffoldF(f) {
  const R = rectInfo(f.rect);
  const alongX = R.lx >= R.ly;
  const g = P.scaffoldBay(Math.max(R.lx, R.ly), Math.min(R.lx, R.ly), f.h || 7.2, f.lifts || 3, { net: !!f.net });
  // net on the local -Z face; put it on the face away from the building (sim south when along x)
  return place(g, R.cx, R.cy, alongX ? Math.PI : -Math.PI / 2);
}

function unknownF(f) {
  console.warn('[site] unknown feature kind', f.kind, f.id);
  const R = rectInfo(f.rect);
  return simBox(R.x0, R.y0, R.x1, R.y1, 0, Math.max(0.3, Math.abs(f.h || 1)), P.pm('#8d8f8f', 0.1, 0.8));
}

// ------------------------------------------------------------------ hoarding (instanced panels)

function hoarding(site) {
  const hd = site.hoarding;
  if (!hd) return null;
  const R = rectInfo(hd.rect), h = hd.h || 2.4, PW = 2.4;
  const gaps = (hd.gaps || []).map(rectInfo);
  const inGap = (x, y) => gaps.some((q) => x > q.x0 - 0.05 && x < q.x1 + 0.05 && y > q.y0 - 0.05 && y < q.y1 + 0.05);
  // green corrugated sheet with a white band near the top (Thai hoarding): stacked strips, vertex colours
  const green = lin('#2a8443'), white = lin('#eceee9');
  const bands = [[0.1, h * 0.76, green], [h * 0.76, h * 0.88, white], [h * 0.88, h - 0.05, green]];
  const geo = mergeGeometries(bands.map(([y0, y1, c]) => {
    const g = P.ribPanel(PW, y1 - y0, 0.018, 16);
    g.translate(0, (y0 + y1) / 2, 0);
    const p = g.attributes.position, col = new Float32Array(p.count * 3);
    for (let i = 0; i < p.count; i++) {
      const k = 0.93 + 0.07 * Math.sin(p.getX(i) * 9.1);
      col[i * 3] = c[0] * k; col[i * 3 + 1] = c[1] * k; col[i * 3 + 2] = c[2] * k;
    }
    g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    g.deleteAttribute('uv');
    return g;
  }));
  const sides = [[[R.x0, R.y0], [R.x1, R.y0]], [[R.x1, R.y0], [R.x1, R.y1]], [[R.x1, R.y1], [R.x0, R.y1]], [[R.x0, R.y1], [R.x0, R.y0]]];
  const panels = [], posts = [];
  for (const [[ax, ay], [bx, by]] of sides) {
    const L = Math.hypot(bx - ax, by - ay), n = Math.ceil(L / PW), ang = Math.atan2(by - ay, bx - ax);
    for (let i = 0; i < n; i++) {
      const t = (i + 0.5) / n, x = ax + (bx - ax) * t, y = ay + (by - ay) * t;
      if (inGap(x, y)) continue;
      panels.push([x, y, ang, L / n / PW]);
      const t0 = i / n;
      if (!inGap(ax + (bx - ax) * t0, ay + (by - ay) * t0)) posts.push([ax + (bx - ax) * t0, ay + (by - ay) * t0]);
    }
  }
  const g = new THREE.Group(); g.name = 'hoarding';
  const im = new THREE.InstancedMesh(geo, new THREE.MeshStandardMaterial({ vertexColors: true, metalness: 0.3, roughness: 0.5, side: THREE.DoubleSide }), panels.length);
  const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0);
  panels.forEach(([x, y, ang, sx], i) => { q.setFromAxisAngle(up, faceX(ang)); m4.compose(S2T(x, y, 0), q, new THREE.Vector3(sx, 1, 1)); im.setMatrixAt(i, m4); });
  im.castShadow = true; im.receiveShadow = true; im.computeBoundingSphere();
  g.add(im);
  const pg = new THREE.BoxGeometry(0.08, h + 0.1, 0.08);
  pg.translate(0, (h + 0.1) / 2, 0);
  const pim = new THREE.InstancedMesh(pg, P.pm('#3c4246', 0.5, 0.5), posts.length);
  posts.forEach(([x, y], i) => { m4.makeTranslation(x, 0, -y); pim.setMatrixAt(i, m4); });
  pim.castShadow = true; pim.computeBoundingSphere();
  g.add(pim);
  return g;
}

// ------------------------------------------------------------------ signs (one atlas texture)

function signs(site, tf) {
  const list = site.signs || [];
  if (!list.length) return null;
  const atlas = tf && tf.signAtlas ? tf.signAtlas(list.map((s) => s.text)) : null;
  const g = new THREE.Group(); g.name = 'signs';
  const board = new THREE.MeshStandardMaterial({ color: atlas ? '#ffffff' : '#f2d23a', map: atlas ? atlas.texture : null, roughness: 0.6, metalness: 0 });
  board.userData.atlas = !!atlas;
  const posts = P.pm('#6b7175', 0.5, 0.5);
  const pos = [], uv = [], nor = [], idx = [];
  const W = 1.8, Hh = 0.9, top = 2.0;
  list.forEach((s, k) => {
    const yaw = THREE.MathUtils.degToRad(s.yaw_deg || 0);
    const o = new THREE.Object3D();
    o.position.copy(S2T(s.at[0], s.at[1], 0));
    o.rotation.y = faceZ(yaw);
    o.updateMatrix();
    const r = atlas ? atlas.rects[k] : [0, 0, 1, 1];
    const corners = [[-W / 2, top - Hh, 0.03, r[0], r[1]], [W / 2, top - Hh, 0.03, r[2], r[1]], [W / 2, top, 0.03, r[2], r[3]], [-W / 2, top, 0.03, r[0], r[3]]];
    const base = pos.length / 3;
    const nrm = new THREE.Vector3(0, 0, 1).applyQuaternion(o.quaternion);
    for (const [x, y, z, u, v] of corners) {
      const p = new THREE.Vector3(x, y, z).applyMatrix4(o.matrix);
      pos.push(p.x, p.y, p.z); uv.push(u, v); nor.push(nrm.x, nrm.y, nrm.z);
    }
    idx.push(base, base + 1, base + 2, base, base + 2, base + 3);
    // back panel + 2 posts (baked with the rest)
    const back = boxMesh(W + 0.06, Hh + 0.06, 0.04, P.pm('#d7d9d8', 0.4, 0.5), 0, top - Hh / 2, 0);
    const p1 = boxMesh(0.06, top, 0.06, posts, -W / 2 + 0.15, top / 2, -0.04), p2 = boxMesh(0.06, top, 0.06, posts, W / 2 - 0.15, top / 2, -0.04);
    const holder = new THREE.Group(); holder.add(back, p1, p2);
    holder.position.copy(o.position); holder.rotation.y = o.rotation.y;
    g.add(holder);
  });
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  geo.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  geo.setIndex(idx);
  const faces = new THREE.Mesh(geo, board);
  faces.userData.keep = true;
  faces.name = 'sign-faces';
  faces.castShadow = false; faces.receiveShadow = true;
  g.add(faces);
  return g;
}

// ------------------------------------------------------------------ decals (concrete, paint)

function decals(site, M) {
  const g = new THREE.Group(); g.name = 'decals';
  const paint = M.paint, yellow = new THREE.MeshStandardMaterial({ color: '#e8c21c', roughness: 0.6, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
  yellow.userData.decal = true;
  for (const p of site.paths || []) {
    const R = rectInfo(p.rect);
    if (p.kind === 'footpath') {
      g.add(simBox(R.x0, R.y0, R.x1, R.y1, -0.05, 0.02, M.decal));
      const along = R.lx >= R.ly;
      for (const s of [0, 1]) {
        if (along) { const y = s ? R.y1 - 0.12 : R.y0 + 0.02; g.add(simBox(R.x0, y, R.x1, y + 0.1, 0.0, 0.024, yellow)); }
        else { const x = s ? R.x1 - 0.12 : R.x0 + 0.02; g.add(simBox(x, R.y0, x + 0.1, R.y1, 0.0, 0.024, yellow)); }
      }
    } else if (p.kind === 'zebra') {
      // bars parallel to the traffic (the road's long axis), repeated across the road
      const road = (site.roads || []).find((r) => { const q = rectInfo(r.rect); return R.cx > q.x0 && R.cx < q.x1 && R.cy > q.y0 && R.cy < q.y1; });
      const trafficX = road ? rectInfo(road.rect).lx >= rectInfo(road.rect).ly : R.lx < R.ly;
      if (trafficX) for (let y = R.y0 + 0.25; y + 0.5 <= R.y1 - 0.2; y += 1.0) g.add(simBox(R.x0 + 0.3, y, R.x1 - 0.3, y + 0.5, 0, 0.012, paint));
      else for (let x = R.x0 + 0.25; x + 0.5 <= R.x1 - 0.2; x += 1.0) g.add(simBox(x, R.y0 + 0.3, x + 0.5, R.y1 - 0.3, 0, 0.012, paint));
    }
  }
  return g;
}

// ------------------------------------------------------------------ public

/**
 * Build the whole site. site = meta.scenario_meta.site; seed: int; texFactory: siteTextures(seed)
 * in the browser or null (Node). Returns a THREE.Group (userData: drawCalls, kinds, bounds).
 */
export function buildSite(site, seed = 7, texFactory = null) {
  const root = new THREE.Group(); root.name = 'site';
  const M = texMaterials(texFactory);
  const baker = new Baker();
  const kinds = new Set();
  const feats = site.features || [];
  feats.forEach((f, i) => {
    const s = seed * 31 + i * 7;
    let obj;
    switch (f.kind) {
      case 'guard_booth': obj = guardBooth(f); break;
      case 'gate': obj = gate(f); break;
      case 'barracks': obj = barracksF(f, site, s); break;
      case 'container20': obj = containerF(f, 6.058, s); break;
      case 'container40': obj = containerF(f, 12.192, s); break;
      case 'container_office': obj = officeF(f); break;
      case 'open_shed': obj = openShed(f, s); break;
      case 'sand_pile': obj = pileF(f, 'sand', s); break;
      case 'spoil_heap': obj = pileF(f, 'spoil', s, M); break;
      case 'rebar_bundles': obj = rebarF(f, s); break;
      case 'pipe_stack': obj = pipesF(f); break;
      case 'pit': obj = pitF(f, M, site); break;
      case 'rc_frame': obj = rcFrame(f, M, s); break;
      case 'stair_core': obj = stairCore(f, M); break;
      case 'scaffold': obj = scaffoldF(f); break;
      default: obj = unknownF(f);
    }
    if (!obj) return;
    obj.name = 'feature:' + (f.id || f.kind);
    kinds.add(KNOWN_KINDS.includes(f.kind) ? f.kind : 'unknown');
    baker.add(obj);
  });
  const hd = hoarding(site);
  if (hd) { baker.add(hd); kinds.add('hoarding'); }
  const sg = signs(site, texFactory);
  if (sg) baker.add(sg);
  baker.add(decals(site, M));
  baker.build(root);
  let calls = 0;
  root.traverse((o) => { if (o.isMesh) calls += Array.isArray(o.material) ? o.material.length : 1; });
  root.userData.drawCalls = calls;
  root.userData.kinds = [...kinds];
  root.userData.bounds = site.bounds;
  return root;
}

/** pit rects (sim [x0,y0,x1,y1]) for the ground hole */
export function sitePits(site) {
  return (site.features || []).filter((f) => f.kind === 'pit').map((f) => rectInfo(f.rect)).map((r) => [r.x0, r.y0, r.x1, r.y1]);
}

/** footprint rects of every feature (sim), for occupancy / mask */
export function siteRects(site) {
  return (site.features || []).filter((f) => f.rect && f.kind !== 'gate').map((f) => ({ kind: f.kind, id: f.id, ...rectInfo(f.rect) }));
}

// ------------------------------------------------------------------ textures (browser only)

function makeCanvas(w, h) {
  return typeof OffscreenCanvas !== 'undefined' ? new OffscreenCanvas(w, h) : Object.assign(document.createElement('canvas'), { width: w, height: h });
}

function brickTexture(seed = 3) {
  const S = 256, cv = makeCanvas(S, S), ctx = cv.getContext('2d');
  const rng = mulberry32(seed);
  ctx.fillStyle = '#b9ab95'; ctx.fillRect(0, 0, S, S);            // mortar
  const rows = 8, bw = S / 4, bh = S / rows;
  for (let r = 0; r < rows; r++) for (let c = -1; c < 5; c++) {
    const x = c * bw + (r % 2 ? bw / 2 : 0), y = r * bh;
    const k = 0.82 + rng() * 0.3;
    ctx.fillStyle = `rgb(${(168 * k) | 0},${(78 * k) | 0},${(52 * k) | 0})`;
    ctx.fillRect(x + 2, y + 2, bw - 4, bh - 4);
  }
  const t = new THREE.CanvasTexture(cv);
  t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 4;
  return t;
}

/** sign atlas: one canvas, up to 8 boards (1024 x 512 each); Thai line first (Tahoma, then Leelawadee UI) */
function signAtlas(texts) {
  const cols = 2, rows = Math.ceil(texts.length / cols), cw = 1024, ch = 512;
  const cv = makeCanvas(cw * cols, ch * rows), ctx = cv.getContext('2d');
  const rects = [];
  texts.forEach((t, k) => {
    const cx = (k % cols) * cw, cy = Math.floor(k / cols) * ch;
    ctx.fillStyle = '#f6d21f'; ctx.fillRect(cx, cy, cw, ch);
    ctx.lineWidth = 26; ctx.strokeStyle = '#c4161c'; ctx.strokeRect(cx + 22, cy + 22, cw - 44, ch - 44);
    const [th, en] = String(t).split('/').map((s) => s.trim());
    ctx.fillStyle = '#111'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    const fit = (txt, px, weight) => { let s = px; do { ctx.font = `${weight} ${s}px Tahoma, "Leelawadee UI", sans-serif`; s -= 4; } while (ctx.measureText(txt).width > cw - 120 && s > 30); };
    fit(th || '', 120, 'bold'); ctx.fillText(th || '', cx + cw / 2, cy + ch * 0.4);
    if (en) { fit(en, 74, 'bold'); ctx.fillText(en, cx + cw / 2, cy + ch * 0.72); }
    // uv rect: canvas y grows down, texture v grows up (flipY)
    const H = ch * rows, W = cw * cols;
    rects.push([cx / W, 1 - (cy + ch) / H, (cx + cw) / W, 1 - cy / H]);
  });
  const tex = new THREE.CanvasTexture(cv);
  tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 8;
  return { texture: tex, rects };
}

/** texture factory for buildSite in the browser (each texture made once) */
export function siteTextures(seed = 7) {
  const cache = {};
  const once = (k, fn) => () => (cache[k] || (cache[k] = fn()));
  return {
    concrete: once('concrete', () => concreteTexture(512, seed + 61)),
    excavated: once('excavated', () => excavatedSoilTexture(512, seed + 62)),
    laterite: once('laterite', () => lateriteTexture(512, seed + 63)),
    brick: once('brick', () => brickTexture(seed + 64)),
    signAtlas: (texts) => signAtlas(texts),
  };
}
