// props.js - procedural fallback scene props built from three.js primitives (used until / unless
// Blender PXM models with the same names exist in assets/models). Real scale, metres, front +X,
// origin on the ground. Every builder is seeded (deterministic).
//
//   shedForRect(lenX, widZ, {openSide})  open farm shed with corrugated roof + 3 corrugated walls
//   anchorPole()                         UWB anchor: pole, solar panel, module, LED (userData.led)
//   pickup(color)                        parked farm pickup
//   waterTank()  strawStack(n)  drum()  farmHouse(seed)  powerPole()  fencePost geometry
//   construction site: isoContainer / container20 / container40, containerOffice, barracks,
//   scaffoldBay, rcColumn, floodMast, uwbPuck, cone, waterBarrier, pile / pileGeometry,
//   rebarBundle, pipeStack, generator, motorbike, laundryLine, cementPallet, benchTable,
//   hardHatGeometry, ribPanel, pm (cached plain material)

import * as THREE from '../vendor/three.module.min.js';
import { mulberry32, lin, panelTexture, colorize, mergeGeometries } from './proc.js';

const M = {};
function mat(name, params) {
  if (!M[name]) M[name] = params.physical ? new THREE.MeshPhysicalMaterial(params.p) : new THREE.MeshStandardMaterial(params.p || params);
  return M[name];
}
export const materials = {
  galv: () => mat('galv', { color: '#b3babf', metalness: 0.65, roughness: 0.42, vertexColors: true }),
  galvDark: () => mat('galvDark', { color: '#8d959b', metalness: 0.6, roughness: 0.5, vertexColors: true }),
  steel: () => mat('steel', { color: '#5d6266', metalness: 0.5, roughness: 0.55 }),
  rust: () => mat('rust', { color: '#7a4a2c', metalness: 0.3, roughness: 0.8 }),
  concrete: () => mat('concrete', { color: '#a7a49d', metalness: 0, roughness: 0.92 }),
  wood: () => mat('wood', { color: '#6e5238', metalness: 0, roughness: 0.85 }),
  woodLight: () => mat('woodLight', { color: '#8f6d4a', metalness: 0, roughness: 0.85 }),
  white: () => mat('white', { color: '#eef0ef', metalness: 0.05, roughness: 0.5 }),
  dark: () => mat('dark', { color: '#1c1f22', metalness: 0.2, roughness: 0.6 }),
  rubber: () => mat('rubber', { color: '#1d1d1d', metalness: 0, roughness: 0.9 }),
  tankBlue: () => mat('tankBlue', { color: '#2f63b0', metalness: 0.05, roughness: 0.45 }),
  straw: () => mat('straw', { color: '#c8a85e', metalness: 0, roughness: 0.95, vertexColors: true }),
  sack: () => mat('sack', { color: '#e3dccb', metalness: 0, roughness: 0.95 }),
  drumBlue: () => mat('drumBlue', { color: '#2559a6', metalness: 0.35, roughness: 0.45 }),
  drumRed: () => mat('drumRed', { color: '#a5322b', metalness: 0.35, roughness: 0.45 }),
  houseWall: () => mat('houseWall', { color: '#8a6a4c', metalness: 0, roughness: 0.85 }),
  houseRoof: () => mat('houseRoof', { color: '#7a5a46', metalness: 0.4, roughness: 0.55, vertexColors: true }),
  paintWhite: () => mat('paintWhite', { physical: true, p: { color: '#e8ebec', metalness: 0.3, roughness: 0.35, clearcoat: 0.8, clearcoatRoughness: 0.12 } }),
  glass: () => mat('glass', { physical: true, p: { color: '#1b2229', metalness: 0.1, roughness: 0.08, clearcoat: 1, clearcoatRoughness: 0.05 } }),
  chrome: () => mat('chrome', { color: '#c9ced2', metalness: 0.95, roughness: 0.22 }),
  lamp: () => mat('lamp', { color: '#fff7e0', emissive: '#fff2cc', emissiveIntensity: 0.6, roughness: 0.3 }),
  tail: () => mat('tail', { color: '#8c1010', emissive: '#a01010', emissiveIntensity: 0.4, roughness: 0.35 }),
};

function box(w, h, d, material, x = 0, y = 0, z = 0) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), material);
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  return m;
}
function cyl(rt, rb, h, seg, material, x = 0, y = 0, z = 0) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(rt, rb, h, seg), material);
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  return m;
}

/** Corrugated sheet: width along X (corrugations run along Z = length), length along Z, waves across X. */
function corrugated(width, length, { waves = 0, amp = 0.018, rng, rustiness = 0.35, ribs } = {}) {
  const n = ribs || Math.max(8, Math.round(width / 0.076) * 2);
  const g = new THREE.PlaneGeometry(width, length, n, 2);
  g.rotateX(-Math.PI / 2); // lie flat (XZ), normal +Y
  const p = g.attributes.position;
  const col = new Float32Array(p.count * 3);
  const r = rng || mulberry32(5);
  const streaks = [];
  for (let i = 0; i < 6; i++) streaks.push([r() * width - width / 2, 0.25 + r() * 0.6, r() * 0.9]);
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), z = p.getZ(i);
    p.setY(i, Math.sin((x / width) * n * Math.PI) * amp);
    let rust = 0;
    for (const [sx, sw, si] of streaks) rust = Math.max(rust, Math.max(0, 1 - Math.abs(x - sx) / sw) * si * (0.5 + 0.5 * Math.sin(z * 1.7 + sx)));
    rust = Math.min(1, rust * rustiness * 2);
    const base = 0.92 + 0.08 * Math.sin(x * 3.1 + z * 0.7);
    col[i * 3] = base * (1 - rust) + 0.55 * rust;
    col[i * 3 + 1] = base * (1 - rust) + 0.33 * rust;
    col[i * 3 + 2] = base * (1 - rust) + 0.2 * rust;
  }
  g.setAttribute('color', new THREE.BufferAttribute(col, 3));
  g.computeVertexNormals();
  return g;
}

/**
 * Open farm shed fitting a footprint lenX x widZ (centred at the origin). Gable roof along X.
 * openSide: '+x' | '-x' | '+z' | '-z' = the side left open (no wall).
 */
export function shedForRect(lenX, widZ, { openSide = '+x', seed = 3, eave = 3.3 } = {}) {
  const rng = mulberry32(seed);
  const g = new THREE.Group();
  g.name = 'shed_procedural';
  const ridge = eave + Math.min(1.4, widZ * 0.12);
  const slab = box(lenX + 0.6, 0.14, widZ + 0.6, materials.concrete(), 0, 0.07, 0);
  slab.castShadow = false;
  g.add(slab);
  // posts
  const nx = Math.max(2, Math.round(lenX / 3) + 1);
  for (let i = 0; i < nx; i++) {
    const x = -lenX / 2 + (lenX * i) / (nx - 1);
    for (const z of [-widZ / 2, widZ / 2]) g.add(box(0.16, eave, 0.16, materials.steel(), x, eave / 2, z));
    g.add(box(0.12, 0.12, widZ, materials.steel(), x, eave - 0.06, 0)); // tie beam
    // rafters to ridge
    const r1 = box(0.1, 0.1, Math.hypot(widZ / 2, ridge - eave), materials.steel(), x, (eave + ridge) / 2, -widZ / 4);
    r1.rotation.x = -Math.atan2(ridge - eave, widZ / 2);
    const r2 = r1.clone(); r2.position.z = widZ / 4; r2.rotation.x = -r1.rotation.x;
    g.add(r1, r2);
  }
  for (const z of [-widZ / 2, widZ / 2]) g.add(box(lenX, 0.14, 0.14, materials.steel(), 0, eave - 0.07, z));
  // roof: two corrugated planes, overhang 0.45 m
  const slopeLen = Math.hypot(widZ / 2, ridge - eave) + 0.5;
  const ang = Math.atan2(ridge - eave, widZ / 2);
  for (const side of [-1, 1]) {
    const geo = corrugated(lenX + 0.9, slopeLen, { rng, amp: 0.022, rustiness: 0.5 });
    // corrugation ridges already run along Z = down the slope
    const m = new THREE.Mesh(geo, materials.galv());
    m.material.side = THREE.DoubleSide;
    m.castShadow = true; m.receiveShadow = true;
    m.position.set(0, (eave + ridge) / 2 + 0.05, side * (widZ / 4 + 0.12));
    m.rotation.x = side * ang;
    g.add(m);
  }
  g.add(box(lenX + 0.9, 0.08, 0.3, materials.galvDark(), 0, ridge + 0.08, 0)); // ridge cap
  // walls: corrugated sheets, 3 sides, with a gap at the bottom
  const wallH = eave - 0.25;
  const addWall = (len, x, z, rotY) => {
    const geo = corrugated(len, wallH, { rng, amp: 0.02, rustiness: 0.65 });
    geo.rotateX(Math.PI / 2); // stand up: plane in XY
    const m = new THREE.Mesh(geo, materials.galvDark());
    m.material.side = THREE.DoubleSide;
    m.castShadow = true; m.receiveShadow = true;
    m.position.set(x, 0.2 + wallH / 2, z);
    m.rotation.y = rotY;
    g.add(m);
  };
  if (openSide !== '-z') addWall(lenX, 0, -widZ / 2, 0);
  if (openSide !== '+z') addWall(lenX, 0, widZ / 2, 0);
  if (openSide !== '-x') addWall(widZ, -lenX / 2, 0, Math.PI / 2);
  if (openSide !== '+x') addWall(widZ, lenX / 2, 0, Math.PI / 2);
  // contents: sacks, drums, bales near the back wall
  for (let i = 0; i < 9; i++) {
    const s = box(0.75, 0.32, 0.5, materials.sack(), -lenX / 2 + 1.0 + (i % 3) * 0.8, 0.3 + Math.floor(i / 3) * 0.33, -widZ / 2 + 0.9);
    s.rotation.y = (rng() - 0.5) * 0.2;
    g.add(s);
  }
  for (let i = 0; i < 3; i++) g.add(cyl(0.29, 0.29, 0.88, 16, i === 1 ? materials.drumRed() : materials.drumBlue(), lenX / 2 - 1.2 - i * 0.65, 0.58, widZ / 2 - 0.9));
  g.add(strawStack(6, seed + 1).translateX(-lenX / 2 + 1.4).translateZ(widZ / 2 - 1.2).translateY(0.14));
  return g;
}

/** Fixed UWB anchor pole (3 m) with solar panel, module and LED. userData.led = LED mesh. */
export function anchorPole() {
  const g = new THREE.Group();
  g.name = 'anchor_pole_procedural';
  g.add(cyl(0.22, 0.26, 0.3, 14, materials.concrete(), 0, 0.15, 0));
  g.add(cyl(0.045, 0.05, 3.0, 12, materials.galv(), 0, 1.5, 0));
  const panel = new THREE.Group();
  const frame = box(0.72, 0.035, 0.52, materials.steel(), 0, 0, 0);
  const cells = new THREE.Mesh(new THREE.PlaneGeometry(0.68, 0.48), new THREE.MeshStandardMaterial({ map: panelTexture(), metalness: 0.3, roughness: 0.25 }));
  cells.rotation.x = -Math.PI / 2; cells.position.y = 0.02;
  panel.add(frame, cells);
  panel.position.set(0, 2.78, 0); panel.rotation.z = 0.5; // tilted toward +X (sun south in Thailand)
  g.add(panel);
  const module = box(0.16, 0.24, 0.1, materials.white(), 0.08, 2.25, 0);
  g.add(module);
  g.add(cyl(0.008, 0.008, 0.22, 6, materials.dark(), 0.08, 2.48, 0.03));
  const led = new THREE.Mesh(new THREE.SphereGeometry(0.022, 10, 8), new THREE.MeshStandardMaterial({ color: '#2bff7a', emissive: '#2bff7a', emissiveIntensity: 3 }));
  led.position.set(0.165, 2.3, 0);
  g.add(led);
  g.userData.led = led;
  g.userData.uwbHeight = 2.25;
  return g;
}

/** Farm pickup ~5.2 x 1.85 x 1.8 m, front +X. */
export function pickup(color = '#e8ebec') {
  const g = new THREE.Group();
  g.name = 'pickup_procedural';
  const paint = color === '#e8ebec' ? materials.paintWhite() : new THREE.MeshPhysicalMaterial({ color, metalness: 0.3, roughness: 0.35, clearcoat: 0.8 });
  const W = 1.82;
  // side profile (x forward, y up) extruded across Z
  const prof = new THREE.Shape();
  const P = [[-2.6, 0.5], [2.6, 0.5], [2.62, 0.95], [2.35, 1.08], [0.85, 1.12], [0.3, 1.75], [-0.85, 1.78], [-1.0, 1.15], [-2.6, 1.12]];
  prof.moveTo(P[0][0], P[0][1]);
  for (const p of P.slice(1)) prof.lineTo(p[0], p[1]);
  prof.closePath();
  const body = new THREE.Mesh(new THREE.ExtrudeGeometry(prof, { depth: W, bevelEnabled: true, bevelThickness: 0.05, bevelSize: 0.05, bevelSegments: 3 }), paint);
  body.geometry.translate(0, 0, -W / 2);
  body.castShadow = true; body.receiveShadow = true;
  g.add(body);
  // bed hollow (dark inside), tailgate line
  g.add(box(1.5, 0.05, W - 0.16, materials.dark(), -1.8, 1.13, 0));
  // windows
  const glass = materials.glass();
  const ws = box(0.05, 0.6, W - 0.2, glass, 0.58, 1.45, 0); ws.rotation.z = -0.86; g.add(ws);
  const rw = box(0.04, 0.5, W - 0.25, glass, -0.92, 1.47, 0); rw.rotation.z = 0.12; g.add(rw);
  for (const z of [-W / 2 - 0.03, W / 2 + 0.03]) {
    const sw = box(1.0, 0.48, 0.02, glass, -0.28, 1.45, z);
    g.add(sw);
  }
  // wheels
  for (const [x, z] of [[1.6, -0.82], [1.6, 0.82], [-1.65, -0.82], [-1.65, 0.82]]) {
    const t = cyl(0.39, 0.39, 0.27, 22, materials.rubber(), x, 0.39, z); t.rotation.x = Math.PI / 2; g.add(t);
    const r = cyl(0.22, 0.22, 0.28, 14, materials.chrome(), x, 0.39, z); r.rotation.x = Math.PI / 2; g.add(r);
  }
  g.add(box(0.1, 0.18, 0.4, materials.lamp(), 2.6, 0.88, -0.62), box(0.1, 0.18, 0.4, materials.lamp(), 2.6, 0.88, 0.62));
  g.add(box(0.06, 0.3, 0.16, materials.tail(), -2.62, 0.95, -0.8), box(0.06, 0.3, 0.16, materials.tail(), -2.62, 0.95, 0.8));
  g.add(box(0.12, 0.22, W - 0.1, materials.dark(), 2.62, 0.62, 0)); // bumper
  g.add(box(0.12, 0.16, W - 0.1, materials.chrome(), -2.64, 0.6, 0));
  return g;
}

/** Blue plastic water tank on a concrete stand. */
export function waterTank() {
  const g = new THREE.Group();
  g.name = 'water_tank_procedural';
  g.add(box(1.5, 0.6, 1.5, materials.concrete(), 0, 0.3, 0));
  const t = cyl(0.62, 0.62, 1.45, 28, materials.tankBlue(), 0, 0.6 + 0.73, 0);
  g.add(t);
  for (let i = 0; i < 4; i++) g.add(cyl(0.635, 0.635, 0.05, 28, materials.tankBlue(), 0, 0.75 + i * 0.33, 0));
  g.add(cyl(0.3, 0.62, 0.25, 28, materials.tankBlue(), 0, 2.18, 0));
  g.add(cyl(0.16, 0.16, 0.08, 16, materials.tankBlue(), 0, 2.33, 0));
  return g;
}

/** Stack of rectangular rice-straw bales. */
export function strawStack(n = 8, seed = 9) {
  const rng = mulberry32(seed);
  const g = new THREE.Group();
  const geo = colorize(new THREE.BoxGeometry(0.9, 0.38, 0.46, 2, 1, 1), [1, 1, 1]);
  const c = geo.attributes.color;
  for (let i = 0; i < c.count; i++) { const v = 0.85 + 0.25 * Math.sin(i * 12.9898); c.setXYZ(i, v, v * 0.97, v * 0.9); }
  let k = 0;
  for (let layer = 0; layer < 3 && k < n; layer++) {
    for (let i = 0; i < 3 - layer && k < n; i++, k++) {
      const m = new THREE.Mesh(geo, materials.straw());
      m.position.set(i * 0.95 - (2 - layer) * 0.47 + (rng() - 0.5) * 0.08, 0.19 + layer * 0.38, (rng() - 0.5) * 0.08);
      m.rotation.y = (rng() - 0.5) * 0.12;
      m.castShadow = true; m.receiveShadow = true;
      g.add(m);
    }
  }
  return g;
}

/** Thai farmhouse on stilts with a corrugated gable roof (distant dressing). */
export function farmHouse(seed = 1) {
  const rng = mulberry32(seed);
  const g = new THREE.Group();
  const L = 7 + rng() * 3, W = 5 + rng() * 1.5, stilt = 1.8, H = 2.6;
  for (let i = 0; i < 4; i++) for (let j = 0; j < 3; j++) g.add(box(0.2, stilt, 0.2, materials.concrete(), -L / 2 + 0.3 + (i * (L - 0.6)) / 3, stilt / 2, -W / 2 + 0.3 + (j * (W - 0.6)) / 2));
  g.add(box(L, 0.2, W, materials.wood(), 0, stilt + 0.1, 0));
  const walls = box(L - 0.3, H, W - 0.3, materials.houseWall(), 0, stilt + 0.2 + H / 2, 0);
  g.add(walls);
  for (let i = 0; i < 3; i++) g.add(box(0.06, 0.9, 1.0, materials.dark(), L / 2 - 0.13, stilt + 1.4, -W / 2 + 1 + i * (W - 2) / 2));
  const ridge = 1.8;
  const slope = Math.hypot(W / 2 + 0.6, ridge);
  const ang = Math.atan2(ridge, W / 2 + 0.6);
  for (const s of [-1, 1]) {
    const geo = corrugated(L + 1.2, slope, { rng, rustiness: 0.8, amp: 0.025 });
    // ridges along Z = down the slope
    const m = new THREE.Mesh(geo, materials.houseRoof());
    m.material.side = THREE.DoubleSide;
    m.position.set(0, stilt + 0.2 + H + ridge / 2, s * (W / 4 + 0.15));
    m.rotation.x = s * ang;
    m.castShadow = true; m.receiveShadow = true;
    g.add(m);
  }
  // stairs
  for (let i = 0; i < 6; i++) g.add(box(0.9, 0.06, 0.28, materials.woodLight(), L / 2 + 0.5, 0.3 * i + 0.15, -W / 2 + 0.6 + i * 0.25));
  return g;
}

/** Concrete power pole (9 m) with a cross arm. userData.wireTops = local wire attachment points. */
export function powerPole() {
  const g = new THREE.Group();
  g.add(box(0.22, 9, 0.22, materials.concrete(), 0, 4.5, 0));
  g.add(box(0.12, 0.12, 1.8, materials.concrete(), 0, 8.5, 0));
  for (const z of [-0.8, 0, 0.8]) g.add(cyl(0.04, 0.05, 0.14, 8, materials.white(), 0, 8.63, z));
  g.userData.wireTops = [[0, 8.7, -0.8], [0, 8.7, 0], [0, 8.7, 0.8]];
  return g;
}

/** Fence post geometry (for InstancedMesh). */
export function fencePostGeometry() {
  const g = new THREE.CylinderGeometry(0.055, 0.065, 1.4, 7);
  g.translate(0, 0.7, 0);
  return g;
}

/** Small blue/red oil drum. */
export function drum(red = false) {
  const g = new THREE.Group();
  g.add(cyl(0.29, 0.29, 0.88, 18, red ? materials.drumRed() : materials.drumBlue(), 0, 0.44, 0));
  return g;
}

// =================================================================== construction site props
// Thai building site (theme 'construction'): real sizes (ISO 668 containers, frame scaffold,
// traffic cones), front +X, origin on the ground. Colours are material colours (site.js bakes
// them into vertex colours when it merges a feature, so the variety costs no draw calls).

/** matte galvanised roofing for the site (the farm galv is shinier and glares from above) */
export const siteRoof = () => mat('siteRoof', { color: '#aab1b5', metalness: 0.4, roughness: 0.62, vertexColors: true, side: THREE.DoubleSide });

/** cached plain material by colour (+ metalness / roughness) */
export function pm(hex, metalness = 0.1, roughness = 0.7, extra = null) {
  const key = `pm_${hex}_${metalness}_${roughness}${extra ? JSON.stringify(extra) : ''}`;
  return mat(key, { color: hex, metalness, roughness, ...(extra || {}) });
}
const shadeHex = (hex, k) => '#' + new THREE.Color(hex).multiplyScalar(k).getHexString();

/** vertical trapezoid-ribbed sheet in the XY plane (normal +Z), ribs every width/n (container walls, hoarding) */
export function ribPanel(width, height, amp = 0.03, n = 20) {
  const g = new THREE.PlaneGeometry(width, height, n * 4, 1);
  const p = g.attributes.position;
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i);
    const s = Math.sin(((x + width / 2) / width) * n * Math.PI * 2);
    p.setZ(i, amp * Math.max(-1, Math.min(1, s * 1.8)));
  }
  g.computeVertexNormals();
  return g;
}

function mesh(geo, material, x = 0, y = 0, z = 0) {
  const m = new THREE.Mesh(geo, material);
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  return m;
}

/**
 * ISO 668 container, long axis X: 20 ft = 6.058 m, 40 ft = 12.192 m; 2.438 wide, 2.591 high.
 * doors on the +X end. variant 'toilet': white sanitary unit with 4 doors on the +Z side.
 */
export function isoContainer(L = 6.058, { color = '#8b3a2b', variant = null } = {}) {
  const g = new THREE.Group();
  g.name = 'iso_container';
  const W = 2.438, H = 2.591;
  const toilet = variant === 'toilet';
  const paint = pm(toilet ? '#e9ecea' : color, 0.3, 0.55);
  const frame = pm(toilet ? '#2f5f9e' : shadeHex(color, 0.7), 0.35, 0.6);
  const n = Math.max(6, Math.round(L / 0.28));
  for (const s of [-1, 1]) {
    const m = mesh(ribPanel(L - 0.32, H - 0.3, 0.03, n), paint, 0, H / 2, s * (W / 2 - 0.04));
    if (s < 0) m.rotation.y = Math.PI;
    g.add(m);
  }
  const back = mesh(ribPanel(W - 0.32, H - 0.3, 0.025, 8), paint, -L / 2 + 0.04, H / 2, 0);
  back.rotation.y = -Math.PI / 2;
  g.add(back);
  g.add(mesh(new THREE.BoxGeometry(L - 0.1, 0.06, W - 0.1), paint, 0, H - 0.04, 0));          // roof
  g.add(mesh(new THREE.BoxGeometry(L, 0.14, W), pm('#2a2724', 0.3, 0.8), 0, 0.07, 0));       // floor + bottom rails
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
    g.add(mesh(new THREE.BoxGeometry(0.17, H, 0.17), frame, sx * (L / 2 - 0.085), H / 2, sz * (W / 2 - 0.085)));
  }
  for (const sz of [-1, 1]) g.add(mesh(new THREE.BoxGeometry(L, 0.14, 0.12), frame, 0, H - 0.08, sz * (W / 2 - 0.06)));
  for (const sx of [-1, 1]) g.add(mesh(new THREE.BoxGeometry(0.12, 0.16, W), frame, sx * (L / 2 - 0.06), H - 0.08, 0));
  // doors (+X end): two leaves, 4 locking bars
  g.add(mesh(new THREE.BoxGeometry(0.05, H - 0.3, W - 0.3), paint, L / 2 - 0.05, H / 2, 0));
  g.add(mesh(new THREE.BoxGeometry(0.06, H - 0.3, 0.02), pm('#1d1d1d', 0.2, 0.7), L / 2 - 0.03, H / 2, 0));
  for (const z of [-0.85, -0.35, 0.35, 0.85]) {
    const bar = mesh(new THREE.CylinderGeometry(0.018, 0.018, H - 0.25, 6), pm('#9aa0a4', 0.8, 0.4), L / 2 + 0.0, H / 2, z);
    g.add(bar);
  }
  if (toilet) {
    const nd = 4;
    for (let i = 0; i < nd; i++) {
      const x = -L / 2 + (L * (i + 0.5)) / nd;
      g.add(mesh(new THREE.BoxGeometry(0.85, 2.0, 0.05), frame, x, 1.1, W / 2 + 0.01));
      g.add(mesh(new THREE.BoxGeometry(0.5, 0.18, 0.04), pm('#cfd8dc', 0.1, 0.4), x, 2.32, W / 2 + 0.01));
      g.add(mesh(new THREE.BoxGeometry(0.08, 0.12, 0.08), pm('#1d1d1d', 0.2, 0.7), x + 0.3, 1.05, W / 2 + 0.04));
    }
    for (let i = 0; i < 3; i++) g.add(mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.3, 10), pm('#cfd3d4', 0.2, 0.5), -L / 3 + i * L / 3, H + 0.14, -0.6));
  }
  return g;
}
export const container20 = (opts) => isoContainer(6.058, opts);
export const container40 = (opts) => isoContainer(12.192, opts);

/** office cabin made of 20 ft containers (long axis X), `units` side by side along Z, `stack` high;
 *  windows + door on the +X ends, AC condensers, an outside stair on the +Z side to an upper balcony on +X. */
export function containerOffice({ units = 3, stack = 2, ac = true, stair = true } = {}) {
  const g = new THREE.Group();
  g.name = 'container_office';
  const L = 6.058, W = 2.438, H = 2.591;
  const wall = pm('#e7e3d6', 0.15, 0.55), trim = pm('#3d6fa8', 0.3, 0.5);
  const glass = pm('#22303a', 0.3, 0.15), dark = pm('#2a2c2e', 0.2, 0.7), acc = pm('#d9dcdb', 0.2, 0.5);
  const Z0 = -(units * W) / 2;
  for (let k = 0; k < stack; k++) {
    for (let u = 0; u < units; u++) {
      const z = Z0 + W * (u + 0.5), y0 = k * H;
      g.add(mesh(new THREE.BoxGeometry(L, H - 0.02, W - 0.02), wall, 0, y0 + H / 2, z));
      g.add(mesh(new THREE.BoxGeometry(L + 0.02, 0.12, W), trim, 0, y0 + H - 0.06, z));
      g.add(mesh(new THREE.BoxGeometry(L + 0.02, 0.1, W), trim, 0, y0 + 0.05, z));
      // +X end: door + window
      g.add(mesh(new THREE.BoxGeometry(0.04, 2.0, 0.85), trim, L / 2 + 0.01, y0 + 1.1, z - 0.6));
      g.add(mesh(new THREE.BoxGeometry(0.04, 0.95, 1.0), glass, L / 2 + 0.01, y0 + 1.45, z + 0.55));
      g.add(mesh(new THREE.BoxGeometry(0.06, 1.05, 1.1), trim, L / 2 + 0.0, y0 + 1.45, z + 0.55).translateX(-0.01));
      // side windows on the outer units
      if (u === 0 || u === units - 1) {
        const sz = u === 0 ? -1 : 1;
        for (const x of [-1.6, 1.0]) g.add(mesh(new THREE.BoxGeometry(1.2, 0.9, 0.04), glass, x, y0 + 1.5, z + sz * (W / 2 + 0.005)));
        if (ac) {
          const unit = new THREE.Group();
          unit.add(mesh(new THREE.BoxGeometry(0.8, 0.55, 0.3), acc, 0, 0, 0));
          unit.add(mesh(new THREE.CylinderGeometry(0.2, 0.2, 0.02, 18), dark, 0.1, 0, 0.16).rotateX(Math.PI / 2));
          unit.position.set(-0.3, y0 + 0.6, z + sz * (W / 2 + 0.17));
          g.add(unit);
        }
      }
    }
  }
  if (stair && stack > 1) {
    const zS = -Z0 + 0.5;                             // outside the +Z side
    const steel = pm('#5d6266', 0.5, 0.55), tread = pm('#7b7f82', 0.5, 0.6);
    const run = 4.2, rise = H, n = 14;
    for (let i = 0; i < n; i++) {
      const x = -L / 2 + 0.6 + (run * (i + 0.5)) / n, y = (rise * (i + 1)) / (n + 1);
      g.add(mesh(new THREE.BoxGeometry(run / n + 0.02, 0.04, 0.9), tread, x, y, zS));
    }
    for (const dz of [-0.47, 0.47]) {
      const s = mesh(new THREE.BoxGeometry(Math.hypot(run, rise) + 0.2, 0.18, 0.05), steel, -L / 2 + 0.6 + run / 2, rise / 2, zS + dz);
      s.rotation.z = Math.atan2(rise, run);
      g.add(s);
      const r = mesh(new THREE.CylinderGeometry(0.025, 0.025, Math.hypot(run, rise), 6), steel, -L / 2 + 0.6 + run / 2, rise / 2 + 0.95, zS + 0.47);
      r.rotation.z = Math.atan2(rise, run) - Math.PI / 2;
      if (dz > 0) g.add(r);
    }
    // landing + balcony along +X at the upper floor
    g.add(mesh(new THREE.BoxGeometry(1.4, 0.08, 1.0), tread, L / 2 - 0.2, H, zS));
    g.add(mesh(new THREE.BoxGeometry(1.0, 0.08, units * W + 1.0), tread, L / 2 + 0.5, H, 0.5));
    for (const z of [Z0 + 0.05, -Z0 + 0.95]) g.add(mesh(new THREE.BoxGeometry(0.08, H, 0.08), steel, L / 2 + 0.95, H / 2, z));
    g.add(mesh(new THREE.BoxGeometry(0.04, 0.04, units * W + 1.0), steel, L / 2 + 0.98, H + 1.0, 0.5));
    g.add(mesh(new THREE.BoxGeometry(0.03, 0.03, units * W + 1.0), steel, L / 2 + 0.98, H + 0.5, 0.5));
    for (let i = 0; i <= units * 2; i++) g.add(mesh(new THREE.BoxGeometry(0.04, 1.0, 0.04), steel, L / 2 + 0.98, H + 0.5, Z0 + (i * (units * W + 1.0)) / (units * 2)));
  }
  return g;
}

/**
 * Two-storey worker barracks (แคมป์คนงาน): blue corrugated walls on a steel frame, rooms 3 m wide
 * with a door + window each, an upper walkway with railing on the +Z side, a stair at the -X end,
 * low-pitch corrugated roof. lenX x widZ = full footprint (walkway inside it).
 */
export function barracks(lenX = 24, widZ = 6, { storeys = 2, wallHex = '#2f6db3', seed = 5, h = 5.6 } = {}) {
  const rng = mulberry32(seed);
  const g = new THREE.Group();
  g.name = 'barracks';
  const walkD = 1.2, bodyZ0 = -widZ / 2, bodyZ1 = widZ / 2 - walkD, bodyD = bodyZ1 - bodyZ0;
  const zc = (bodyZ0 + bodyZ1) / 2;
  const st = (h - 0.5) / storeys;
  const wallM = mat('barracksWall' + wallHex, { color: wallHex, metalness: 0.35, roughness: 0.5, vertexColors: true, side: THREE.DoubleSide });
  const steel = pm('#4e5458', 0.5, 0.55), door = pm('#7a5a3c', 0.05, 0.75), glass = pm('#1d2328', 0.2, 0.2);
  const conc = materials.concrete(), roofM = siteRoof();
  g.add(mesh(new THREE.BoxGeometry(lenX + 0.4, 0.2, widZ + 0.3), conc, 0, 0.1, 0));                 // slab
  for (let k = 0; k < storeys; k++) {
    const y0 = 0.2 + k * st, wh = st - 0.15;
    for (const [len, x, z, ry] of [[lenX, 0, bodyZ0, Math.PI], [lenX, 0, bodyZ1, 0], [bodyD, -lenX / 2, zc, -Math.PI / 2], [bodyD, lenX / 2, zc, Math.PI / 2]]) {
      const geo = corrugated(len, wh, { rng, amp: 0.016, rustiness: 0.25 });
      geo.rotateX(Math.PI / 2);
      const m = mesh(geo, wallM, x, y0 + wh / 2, z);
      m.rotation.y = ry;
      g.add(m);
    }
    g.add(mesh(new THREE.BoxGeometry(lenX + 0.1, 0.15, bodyD + 0.1), steel, 0, y0 + st - 0.075, zc));   // floor beam band
    const rooms = Math.max(1, Math.round(lenX / 3));
    for (let r = 0; r < rooms; r++) {
      const x = -lenX / 2 + (lenX * (r + 0.5)) / rooms;
      g.add(mesh(new THREE.BoxGeometry(0.8, 1.95, 0.05), door, x - 0.55, y0 + 1.0, bodyZ1 + 0.03));
      g.add(mesh(new THREE.BoxGeometry(0.7, 0.6, 0.04), glass, x + 0.6, y0 + 1.4, bodyZ1 + 0.03));
      g.add(mesh(new THREE.BoxGeometry(0.7, 0.5, 0.04), glass, x, y0 + 1.5, bodyZ0 - 0.03));
    }
  }
  // upper walkway (+Z) on posts, railing
  const yW = 0.2 + st;
  g.add(mesh(new THREE.BoxGeometry(lenX, 0.1, walkD), pm('#8a8f92', 0.4, 0.6), 0, yW, bodyZ1 + walkD / 2));
  const np = Math.round(lenX / 3) + 1;
  for (let i = 0; i < np; i++) {
    const x = -lenX / 2 + (lenX * i) / (np - 1);
    g.add(mesh(new THREE.BoxGeometry(0.1, h - 0.4, 0.1), steel, x, (h - 0.4) / 2, widZ / 2 - 0.08));
    g.add(mesh(new THREE.BoxGeometry(0.04, 1.0, 0.04), steel, x, yW + 0.5, widZ / 2 - 0.05));
  }
  for (const y of [yW + 0.5, yW + 1.0]) g.add(mesh(new THREE.BoxGeometry(lenX, 0.04, 0.04), steel, 0, y, widZ / 2 - 0.05));
  // stair at -X along the walkway side
  const run = 3.6, n = 12;
  for (let i = 0; i < n; i++) g.add(mesh(new THREE.BoxGeometry(run / n + 0.02, 0.04, walkD - 0.1), pm('#8a8f92', 0.4, 0.6), -lenX / 2 - run + (run * (i + 0.5)) / n + 0.0, (yW * (i + 1)) / n, bodyZ1 + walkD / 2));
  const strg = mesh(new THREE.BoxGeometry(Math.hypot(run, yW), 0.16, 0.05), steel, -lenX / 2 - run / 2, yW / 2, widZ / 2 - 0.05);
  strg.rotation.z = Math.atan2(yW, run);
  g.add(strg);
  // roof: one low slope toward -Z, overhang
  const roofW = widZ + 0.8, slope = 0.12;
  const rg = corrugated(lenX + 0.8, roofW / Math.cos(slope), { rng, amp: 0.02, rustiness: 0.2 });
  const roof = mesh(rg, roofM, 0, h - 0.25, 0);
  roof.rotation.x = -slope;
  g.add(roof);
  return g;
}

/** Floodlight mast (galvanised pole on a concrete base, 2 lamp heads). userData.mountH = UWB mount height. */
export function floodMast(height = 6.5, mountH = 4.0) {
  const g = new THREE.Group();
  g.name = 'flood_mast';
  g.add(mesh(new THREE.BoxGeometry(0.6, 0.5, 0.6), materials.concrete(), 0, 0.25, 0));
  g.add(mesh(new THREE.CylinderGeometry(0.06, 0.09, height, 10), pm('#a9b0b4', 0.7, 0.4), 0, 0.5 + height / 2 - 0.25, 0));
  g.add(mesh(new THREE.BoxGeometry(0.22, 0.3, 0.14), pm('#c8cbcc', 0.2, 0.5), 0.1, 1.3, 0));
  g.add(mesh(new THREE.BoxGeometry(0.9, 0.06, 0.06), pm('#a9b0b4', 0.7, 0.4), 0, height + 0.1, 0));
  for (const z of [-0.35, 0.35]) {
    const head = new THREE.Group();
    head.add(mesh(new THREE.BoxGeometry(0.34, 0.26, 0.1), pm('#2b2e30', 0.3, 0.5), 0, 0, 0));
    head.add(mesh(new THREE.BoxGeometry(0.3, 0.22, 0.02), pm('#eef2f2', 0.1, 0.2), 0, 0, 0.055));
    head.position.set(z, height + 0.05, 0.1);
    head.rotation.x = 0.45;
    g.add(head);
  }
  g.userData.mountH = mountH;
  return g;
}

/** UWB anchor module on a small bracket (mount face toward +X). userData.led = blinking LED mesh. */
export function uwbPuck() {
  const g = new THREE.Group();
  g.name = 'uwb_puck';
  g.add(mesh(new THREE.BoxGeometry(0.12, 0.04, 0.06), pm('#5d6266', 0.5, 0.5), 0.06, 0, 0));
  g.add(mesh(new THREE.BoxGeometry(0.1, 0.24, 0.16), materials.white(), 0.16, 0, 0));
  g.add(mesh(new THREE.BoxGeometry(0.102, 0.03, 0.162), pm('#0f9ea3', 0.1, 0.4), 0.16, 0.05, 0));
  g.add(mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.18, 6), materials.dark(), 0.16, 0.2, 0.04));
  const led = new THREE.Mesh(new THREE.SphereGeometry(0.02, 10, 8), new THREE.MeshStandardMaterial({ color: '#2bff7a', emissive: '#2bff7a', emissiveIntensity: 3 }));
  led.position.set(0.215, 0.07, 0.04);
  g.add(led);
  g.userData.led = led;
  return g;
}

/** Traffic cone 0.7 m (orange, 2 reflective bands, black base). */
export function cone() {
  const g = new THREE.Group();
  g.name = 'cone';
  g.add(mesh(new THREE.BoxGeometry(0.38, 0.04, 0.38), pm('#1c1c1c', 0, 0.9), 0, 0.02, 0));
  g.add(mesh(new THREE.CylinderGeometry(0.025, 0.16, 0.66, 16), pm('#f26a1b', 0.05, 0.55), 0, 0.37, 0));
  for (const [y, r0, r1] of [[0.5, 0.075, 0.093], [0.33, 0.112, 0.128]]) g.add(mesh(new THREE.CylinderGeometry(r0 + 0.003, r1 + 0.003, 0.07, 16), pm('#f1f3f2', 0.1, 0.35), 0, y, 0));
  return g;
}

/** Water-filled plastic road barrier (1.5 m long along X), colour alternates per unit. */
export function waterBarrier(hex = '#e8501e') {
  const shape = new THREE.Shape();
  const P = [[-0.25, 0], [0.25, 0], [0.22, 0.12], [0.12, 0.22], [0.1, 0.78], [-0.1, 0.78], [-0.12, 0.22], [-0.22, 0.12]];
  shape.moveTo(P[0][0], P[0][1]);
  for (const p of P.slice(1)) shape.lineTo(p[0], p[1]);
  shape.closePath();
  const geo = new THREE.ExtrudeGeometry(shape, { depth: 1.46, bevelEnabled: true, bevelThickness: 0.02, bevelSize: 0.02, bevelSegments: 1 });
  geo.translate(0, 0, -0.73);
  geo.rotateY(Math.PI / 2);                          // length along X
  const g = new THREE.Group();
  g.name = 'water_barrier';
  g.add(mesh(geo, pm(hex, 0.0, 0.5)));
  g.add(mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.05, 12), pm('#f0f0f0', 0, 0.5), 0.3, 0.8, 0));
  return g;
}

/** Mound for sand / spoil / gravel: lenX x widZ footprint, peak height h, noisy flanks; vertex colours. */
export function pileGeometry(kind = 'sand', lenX = 5, widZ = 5, h = 1.8, seed = 3) {
  const nx = 28, nz = 28;
  const geo = new THREE.PlaneGeometry(lenX * 1.08, widZ * 1.08, nx, nz);
  geo.rotateX(-Math.PI / 2);
  const p = geo.attributes.position;
  const pal = { sand: ['#b39a6c', '#d2bd8d'], spoil: ['#4f3d2e', '#7a6249'], gravel: ['#6d6b66', '#9c9990'] }[kind] || ['#7a6a55', '#a08a6a'];
  const ca = lin(pal[0]), cb = lin(pal[1]);
  const col = new Float32Array(p.count * 3);
  const rng = mulberry32(seed);
  const ph = [rng() * 10, rng() * 10, rng() * 10];
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), z = p.getZ(i);
    const u = (2 * x) / lenX, v = (2 * z) / widZ;
    const r = Math.sqrt(u * u + v * v);
    let y = kind === 'spoil' ? Math.max(0, 1 - Math.max(Math.abs(u), Math.abs(v)) ** 2.2 * 0.6 - r * 0.45) : Math.max(0, 1 - r) ** 1.15;
    const n = 0.12 * Math.sin(x * 2.1 + ph[0]) * Math.sin(z * 1.7 + ph[1]) + 0.06 * Math.sin(x * 5.3 + z * 4.1 + ph[2]);
    y = y > 0 ? Math.max(0, y * (1 + n)) : 0;
    p.setY(i, y * h);
    const t = Math.min(1, Math.max(0, 0.5 + n * 3 + (y - 0.5) * 0.4));
    col[i * 3] = ca[0] + (cb[0] - ca[0]) * t; col[i * 3 + 1] = ca[1] + (cb[1] - ca[1]) * t; col[i * 3 + 2] = ca[2] + (cb[2] - ca[2]) * t;
  }
  geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
  geo.computeVertexNormals();
  return geo;
}
/** pile(kind, lenX, widZ, h, seed) -> Mesh (vertex-coloured) */
export function pile(kind = 'sand', lenX = 5, widZ = 5, h = 1.8, seed = 3) {
  const m = mesh(pileGeometry(kind, lenX, widZ, h, seed), mat('pile', { color: '#ffffff', metalness: 0, roughness: 0.97, vertexColors: true }));
  m.name = 'pile_' + kind;
  return m;
}

/** Bundles of 12 m deformed bars (rusty) on timber sleepers, along X. */
export function rebarBundle(len = 12, bundles = 3, seed = 7) {
  const rng = mulberry32(seed);
  const g = new THREE.Group();
  g.name = 'rebar_bundles';
  const rust = pm('#6e3f27', 0.45, 0.75), wood = materials.wood();
  for (const x of [-len * 0.4, 0, len * 0.4]) g.add(mesh(new THREE.BoxGeometry(0.12, 0.1, bundles * 0.55 + 0.3), wood, x, 0.05, 0));
  const bar = new THREE.CylinderGeometry(0.012, 0.012, len, 5);
  bar.rotateZ(Math.PI / 2);
  for (let b = 0; b < bundles; b++) {
    const zc = -((bundles - 1) * 0.55) / 2 + b * 0.55;
    for (let i = 0; i < 26; i++) {
      const a = rng() * Math.PI * 2, r = Math.sqrt(rng()) * 0.13;
      const m = mesh(bar, rust, (rng() - 0.5) * 0.3, 0.24 + Math.sin(a) * r * 0.7, zc + Math.cos(a) * r);
      m.castShadow = i % 3 === 0;
      g.add(m);
    }
    for (const x of [-len * 0.3, len * 0.3]) g.add(mesh(new THREE.TorusGeometry(0.15, 0.008, 4, 12), pm('#2a2a2a', 0.5, 0.6), x, 0.24, zc).rotateY(Math.PI / 2));
  }
  return g;
}

/** Pyramid stack of blue PVC pipes, along X. */
export function pipeStack(len = 4, rows = 3, r = 0.16) {
  const g = new THREE.Group();
  g.name = 'pipe_stack';
  const blue = pm('#2f78c4', 0.05, 0.45), inner = pm('#1b2a3a', 0, 0.8), wood = materials.wood();
  for (const x of [-len * 0.35, len * 0.35]) g.add(mesh(new THREE.BoxGeometry(0.1, 0.1, (rows + 1) * 2 * r + 0.2), wood, x, 0.05, 0));
  for (let k = 0; k < rows; k++) {
    const n = rows + 1 - k;
    for (let i = 0; i < n; i++) {
      const z = (i - (n - 1) / 2) * 2 * r, y = 0.1 + r + k * r * 1.73;
      g.add(mesh(new THREE.CylinderGeometry(r, r, len, 16).rotateZ(Math.PI / 2), blue, 0, y, z));
      for (const s of [-1, 1]) g.add(mesh(new THREE.CircleGeometry(r * 0.86, 14).rotateY(s * Math.PI / 2), inner, s * (len / 2 + 0.002), y, z));
    }
  }
  return g;
}

/** Diesel generator set on a skid (soundproof canopy). */
export function generator() {
  const g = new THREE.Group();
  g.name = 'generator';
  const body = pm('#e0a51c', 0.25, 0.5), dark = pm('#25282a', 0.3, 0.7);
  g.add(mesh(new THREE.BoxGeometry(2.5, 0.16, 1.05), dark, 0, 0.08, 0));
  g.add(mesh(new THREE.BoxGeometry(2.3, 1.25, 0.98), body, 0, 0.16 + 0.625, 0));
  for (let i = 0; i < 6; i++) g.add(mesh(new THREE.BoxGeometry(0.06, 0.6, 1.0), dark, -0.9 + i * 0.12, 0.85, 0));
  g.add(mesh(new THREE.BoxGeometry(0.4, 0.35, 0.02), pm('#cfd3d4', 0.2, 0.4), 0.7, 0.95, 0.5));
  g.add(mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.35, 10), dark, 0.8, 1.58, -0.2));
  return g;
}

/** Thai step-through motorbike (generic, no brand), ~1.9 m along X, on its side stand. */
export function motorbike(hex = '#b8202a', seed = 1) {
  const g = new THREE.Group();
  g.name = 'motorbike';
  const paint = pm(hex, 0.3, 0.35), black = pm('#1b1c1e', 0.2, 0.6), tyre = materials.rubber(), chrome = materials.chrome();
  for (const x of [-0.66, 0.66]) {
    g.add(mesh(new THREE.TorusGeometry(0.25, 0.055, 8, 20), tyre, x, 0.3, 0));
    g.add(mesh(new THREE.CylinderGeometry(0.13, 0.13, 0.06, 12).rotateX(Math.PI / 2), chrome, x, 0.3, 0));
  }
  g.add(mesh(new THREE.BoxGeometry(0.9, 0.26, 0.3), paint, -0.3, 0.62, 0));                                // rear body
  g.add(mesh(new THREE.BoxGeometry(0.7, 0.1, 0.27), black, -0.3, 0.8, 0));                                 // seat
  g.add(mesh(new THREE.BoxGeometry(0.42, 0.08, 0.22), black, 0.15, 0.34, 0));                              // floor
  const shield = mesh(new THREE.BoxGeometry(0.12, 0.55, 0.34), paint, 0.38, 0.62, 0); shield.rotation.z = -0.35; g.add(shield);
  const fork = mesh(new THREE.CylinderGeometry(0.025, 0.025, 0.62, 6), chrome, 0.56, 0.6, 0); fork.rotation.z = 0.35; g.add(fork);
  g.add(mesh(new THREE.BoxGeometry(0.16, 0.16, 0.24), paint, 0.48, 0.98, 0));                              // headlight cowl
  g.add(mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.66, 6).rotateX(Math.PI / 2), black, 0.44, 1.05, 0)); // handlebar
  g.add(mesh(new THREE.BoxGeometry(0.03, 0.08, 0.12), materials.lamp(), 0.57, 0.98, 0));
  g.rotation.x = 0.1;                                                                                       // lean on the stand
  return g;
}

/** Laundry line between two bamboo poles, along X, with seeded clothes. */
export function laundryLine(len = 6, seed = 3) {
  const rng = mulberry32(seed);
  const g = new THREE.Group();
  g.name = 'laundry';
  const pole = pm('#b49a63', 0, 0.8);
  for (const x of [-len / 2, len / 2]) g.add(mesh(new THREE.CylinderGeometry(0.035, 0.04, 2.1, 7), pole, x, 1.05, 0));
  g.add(mesh(new THREE.CylinderGeometry(0.004, 0.004, len, 4).rotateZ(Math.PI / 2), materials.dark(), 0, 1.95, 0));
  const cols = ['#d33f49', '#2e6fbd', '#f2c14e', '#ffffff', '#3a8f5c', '#e57b2a', '#7d4fa0', '#1f2a44'];
  let x = -len / 2 + 0.3;
  while (x < len / 2 - 0.4) {
    const w = 0.35 + rng() * 0.45, h = 0.45 + rng() * 0.5;
    const c = mesh(new THREE.PlaneGeometry(w, h), pm(cols[(rng() * cols.length) | 0], 0, 0.9, { side: THREE.DoubleSide }), x + w / 2, 1.93 - h / 2, (rng() - 0.5) * 0.04);
    c.rotation.y = (rng() - 0.5) * 0.3;
    g.add(c);
    x += w + 0.08 + rng() * 0.25;
  }
  return g;
}

/** Wooden pallet stacked with cement bags (ปูนถุง). */
export function cementPallet(seed = 2) {
  const rng = mulberry32(seed);
  const g = new THREE.Group();
  g.name = 'cement_pallet';
  g.add(mesh(new THREE.BoxGeometry(1.2, 0.14, 1.0), materials.woodLight(), 0, 0.07, 0));
  const bag = new THREE.BoxGeometry(0.58, 0.13, 0.42);
  const layers = 3 + ((rng() * 4) | 0);
  for (let k = 0; k < layers; k++) for (let i = 0; i < 4; i++) {
    const m = mesh(bag, pm(k % 2 ? '#d9d5cc' : '#cfc9bd', 0, 0.95), (i % 2 - 0.5) * 0.6, 0.2 + k * 0.13, (Math.floor(i / 2) - 0.5) * 0.46);
    m.rotation.y = (rng() - 0.5) * 0.08;
    g.add(m);
  }
  return g;
}

/** Bench / table set (canteen, rest area), along X. */
export function benchTable(len = 2.0) {
  const g = new THREE.Group();
  g.name = 'bench_table';
  const top = materials.woodLight(), leg = pm('#5d6266', 0.5, 0.55);
  g.add(mesh(new THREE.BoxGeometry(len, 0.05, 0.75), top, 0, 0.76, 0));
  for (const z of [-0.65, 0.65]) g.add(mesh(new THREE.BoxGeometry(len, 0.05, 0.28), top, 0, 0.45, z));
  for (const x of [-len / 2 + 0.15, len / 2 - 0.15]) {
    g.add(mesh(new THREE.BoxGeometry(0.05, 0.76, 0.05), leg, x, 0.38, 0));
    for (const z of [-0.65, 0.65]) g.add(mesh(new THREE.BoxGeometry(0.05, 0.45, 0.05), leg, x, 0.22, z));
  }
  return g;
}

/**
 * Hard hat as ONE geometry (shell + brim with a front peak + ridge), origin at the inner rim centre,
 * front +X. ~0.30 long, 0.25 wide, 0.14 high (fits the worker head).
 */
export function hardHatGeometry() {
  const shell = new THREE.SphereGeometry(0.125, 22, 10, 0, Math.PI * 2, 0, Math.PI / 2);
  shell.scale(1.12, 1.04, 0.98);
  shell.translate(0, 0.008, 0);
  const brim = new THREE.CylinderGeometry(0.15, 0.152, 0.012, 26);
  brim.scale(1.08, 1, 0.92);
  brim.translate(0.028, 0.012, 0);
  const ridge = new THREE.BoxGeometry(0.22, 0.03, 0.032);
  ridge.translate(-0.005, 0.124, 0);
  const geos = [shell, brim, ridge].map((g) => (g.index ? g.toNonIndexed() : g));
  for (const g of geos) { if (g.attributes.uv) g.deleteAttribute('uv'); }
  const out = mergeGeometries(geos);
  out.computeVertexNormals();
  out.computeBoundingBox();
  return out;
}

/** Frame scaffold run along X (len x depth), `lifts` working lifts up to height h; green debris net on -Z. */
export function scaffoldBay(len = 40, depth = 2, h = 7.2, lifts = 3, { net = true, bay = 1.83 } = {}) {
  const g = new THREE.Group();
  g.name = 'scaffold';
  const nb = Math.max(1, Math.round(len / bay)), bx = len / nb, lh = h / lifts;
  const tube = new THREE.CylinderGeometry(0.024, 0.024, 1, 6);
  const tubes = [];
  const T = (a, b) => tubes.push([a, b]);
  const zs = [-depth / 2 + 0.4, depth / 2 - 0.4];          // 1.2 m walk between the frames
  for (let i = 0; i <= nb; i++) {
    const x = -len / 2 + i * bx;
    for (const z of zs) T([x, 0, z], [x, h + 1.0, z]);                      // standards (+1 m guard)
    for (let k = 1; k <= lifts; k++) T([x, k * lh, zs[0]], [x, k * lh, zs[1]]);   // transoms
  }
  for (const z of zs) for (let k = 0; k <= lifts; k++) {
    const y = k === 0 ? 0.15 : k * lh;
    T([-len / 2, y, z], [len / 2, y, z]);                                    // ledgers
    if (k > 0) T([-len / 2, y + 1.0, z], [len / 2, y + 1.0, z]);              // guard rails
  }
  for (let i = 0; i < nb; i += 2) for (let k = 0; k < lifts; k++) {            // face braces
    const x0 = -len / 2 + i * bx;
    T([x0, k * lh, zs[0]], [x0 + bx, (k + 1) * lh, zs[0]]);
  }
  const steel = pm('#b9c0c4', 0.65, 0.4);
  const im = new THREE.InstancedMesh(tube, steel, tubes.length);
  const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0);
  tubes.forEach(([a, b], i) => {
    const A = new THREE.Vector3(...a), B = new THREE.Vector3(...b), d = B.clone().sub(A);
    q.setFromUnitVectors(up, d.clone().normalize());
    m4.compose(A.clone().add(B).multiplyScalar(0.5), q, new THREE.Vector3(1, d.length(), 1));
    im.setMatrixAt(i, m4);
  });
  im.castShadow = true; im.receiveShadow = true;
  im.computeBoundingSphere();
  g.add(im);
  // walk boards at every lift and at ground level
  const boards = [];
  for (let k = 0; k <= lifts; k++) for (let i = 0; i < nb; i++) boards.push([-len / 2 + (i + 0.5) * bx, k === 0 ? 0.04 : k * lh + 0.05]);
  const bim = new THREE.InstancedMesh(new THREE.BoxGeometry(bx - 0.04, 0.05, depth - 0.6), materials.woodLight(), boards.length);
  boards.forEach(([x, y], i) => { m4.makeTranslation(x, y, 0); bim.setMatrixAt(i, m4); });
  bim.castShadow = true; bim.receiveShadow = true;
  bim.computeBoundingSphere();
  g.add(bim);
  if (net) {
    // from the first lift up (the ground-level walk stays visible), 1 m above the top lift
    const nh = h + 1.0 - lh;
    const ng = new THREE.PlaneGeometry(len, nh, 1, 1);
    const nm = new THREE.Mesh(ng, mat('debrisNet', { color: '#1f6a31', metalness: 0, roughness: 0.95, transparent: true, opacity: 0.42, side: THREE.DoubleSide, depthWrite: false }));
    nm.position.set(0, lh + nh / 2, -depth / 2 + 0.1);
    nm.receiveShadow = true;
    g.add(nm);
  }
  return g;
}

/** RC column (square, cast concrete) with rebar starters on top (optional). */
export function rcColumn(size = 0.6, h = 3.6, starters = true) {
  const g = new THREE.Group();
  g.name = 'rc_column';
  g.add(mesh(new THREE.BoxGeometry(size, h, size), materials.concrete(), 0, h / 2, 0));
  if (starters) {
    const bar = new THREE.CylinderGeometry(0.012, 0.012, 1.0, 5);
    for (const sx of [-1, 0, 1]) for (const sz of [-1, 0, 1]) {
      if (!sx && !sz) continue;
      g.add(mesh(bar, pm('#6e3f27', 0.45, 0.75), sx * (size / 2 - 0.06), h + 0.5, sz * (size / 2 - 0.06)));
    }
  }
  return g;
}

export { box, cyl, corrugated };
