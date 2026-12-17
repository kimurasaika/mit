// test_site_models.mjs - wf-construction MODELS acceptance 2-4 (Node, no browser, no server).
//
//   node tools/test_site_models.mjs [--site <data js>]
//
// 2. backhoe_loader + wrecking_crane PXM: load, tris / draw-call / file-size budgets (SPEC 6.4),
//    markers rx_0..2 within 2 cm of SPEC 3.2 (sim (x, y) -> model (x, h, -y)), every role and extra,
//    crane pendulum px_L = 4.0 and pivot x = 6.5 within 2 cm, body length / width within 5 cm of SPEC 3.1
//    (backhoe: full bounding box; crane: without the boom and the pendulum subtree).
// 3. site.js buildSite(site) from the site fixture (data/construction_site.js when it exists, else the
//    copy of proxsim site_construction.SITE below): no NaN, every feature kind present, every mesh inside
//    bounds +-3 m, <= 110 draw calls; an unknown kind warns and becomes a grey box.
// 4. site_workers.js makeSiteWorkerGroup for every look: hat node with a bounding box, buttons hidden,
//    <= 16 draw calls, geometry clones cached (the same objects for the same look).
// Exit 0 = all pass.

import { readFileSync, existsSync, statSync } from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { fileURLToPath, pathToFileURL } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const argv = process.argv.slice(2);
const siteArg = argv.includes('--site') ? argv[argv.indexOf('--site') + 1] : null;
globalThis.window = globalThis;
const MODELS = ['backhoe_loader', 'wrecking_crane', 'worker_a', 'worker_b'];
for (const n of MODELS) vm.runInThisContext(readFileSync(path.join(ROOT, 'assets/models', n + '.js'), 'utf8'), { filename: n + '.js' });
const imp = (p) => import(pathToFileURL(path.join(ROOT, p)).href);
const THREE = await imp('vendor/three.module.min.js');
const { clonePXM, pxmData } = await imp('src/loader.js');
const { buildSite, KNOWN_KINDS } = await imp('src/site.js');
const { makeSiteWorkerGroup, countDrawCalls, HAT_COLORS, VEST_COLORS } = await imp('src/actors/site_workers.js');

// copy of proxsim/site_construction.py SITE (contract SPEC 6.2), used when no data file exists
const SITE_FIXTURE = {"v":1,"bounds":[0,0,120,72],"hoarding":{"rect":[0,0,120,72],"gaps":[[24,0,32,0]],"h":2.4,"style":"green_white"},"roads":[{"id":"south_road","rect":[20,18,118,24],"surface":"laterite"},{"id":"east_road","rect":[114,18,120,69],"surface":"laterite"},{"id":"north_road","rect":[40,63,120,69],"surface":"laterite"}],"paths":[{"id":"zebra","kind":"zebra","rect":[40,18,46,24]},{"id":"footpath","kind":"footpath","rect":[36,57,112,59]},{"id":"scaffold_walk","kind":"scaffold_walk","rect":[72,26,112,28]}],"zones":[{"id":"camp","rect":[2,50,34,70],"label":"Workers' camp","label_th":"แคมป์คนงาน"},{"id":"office","rect":[4,18,40,50],"label":"Site office","label_th":"สำนักงานสนาม"},{"id":"laydown","rect":[30,2,47,16],"label":"Laydown","label_th":"ลานกองวัสดุ"},{"id":"earthworks","rect":[47,2,86,16],"label":"Excavation","label_th":"บ่อขุด"},{"id":"rebar_yard","rect":[34,30,44,38],"label":"Rebar yard","label_th":"ลานดัดเหล็ก"},{"id":"building","rect":[72,26,112,56],"label":"Building (RC frame)","label_th":"อาคารกำลังก่อสร้าง"}],"features":[{"id":"gate","kind":"gate","rect":[24,0,32,0],"h":2.2,"block":false,"style":"sliding_mesh","open":true},{"id":"booth","kind":"guard_booth","rect":[20,1,22,3],"h":2.6,"block":true},{"id":"barracks_1","kind":"barracks","rect":[4,62,28,68],"h":5.6,"block":true,"storeys":2,"walls":"blue_corrugated","walkway":true,"laundry":true},{"id":"barracks_2","kind":"barracks","rect":[4,52,28,58],"h":5.6,"block":true,"storeys":2,"walls":"blue_corrugated","walkway":true,"laundry":true},{"id":"toilets","kind":"container20","variant":"toilet","rect":[30,62,32.44,68.06],"h":2.59,"block":true},{"id":"canteen","kind":"open_shed","rect":[16,42,26,48],"h":3.2,"block":false,"use":"canteen"},{"id":"office","kind":"container_office","rect":[6,30,12.06,37.32],"h":5.2,"block":true,"units":3,"stack":2,"ac_units":true,"stair":true},{"id":"store","kind":"container40","rect":[6,20,18.19,22.44],"h":2.59,"block":true},{"id":"rebar_yard","kind":"open_shed","rect":[34,30,44,38],"h":4.0,"block":false,"use":"rebar_bending"},{"id":"sand","kind":"sand_pile","rect":[35.5,6.5,40.5,11.5],"h":1.8,"block":true},{"id":"rebar_bundles","kind":"rebar_bundles","rect":[40.5,11,46,14],"h":0.8,"block":true,"bar_length":12.0},{"id":"pipes","kind":"pipe_stack","rect":[34,12,38,14.5],"h":1.2,"block":true},{"id":"pit","kind":"pit","rect":[48,4,62,14],"h":-2.5,"depth":2.5,"block":true,"barriers":["N"],"tape":["W","S"],"dig_edge":"E"},{"id":"spoil","kind":"spoil_heap","rect":[74,4,84,12],"h":3.0,"block":true},{"id":"building","kind":"rc_frame","rect":[72,28,112,56],"h":7.2,"block":"columns","cols_x":[72.0,80.0,88.0,96.0,104.0,112.0],"cols_y":[28.0,35.0,42.0,49.0,56.0],"col_size":0.6,"storey_h":3.6,"levels":2,"beams_l2":true,"slab_l2":[104,28,112,56],"shoring":true,"starters":true,"infill_west_bays":[[28,35],[35,42]],"infill_openings":true},{"id":"core","kind":"stair_core","rect":[104,48,110,54],"h":7.2,"block":true},{"id":"scaffold","kind":"scaffold","rect":[72,26,112,28],"h":7.2,"block":false,"lifts":3,"net":"green","walk_boards":true}],"signs":[{"at":[33.5,1.0],"yaw_deg":90,"text":"ระวังรถเข้า-ออก / VEHICLES CROSSING"},{"at":[13.0,38.5],"yaw_deg":0,"text":"สำนักงานสนาม / SITE OFFICE"},{"at":[74.0,59.8],"yaw_deg":270,"text":"โปรดสวมหมวกนิรภัย / HARD HAT AREA"},{"at":[36.5,56.0],"yaw_deg":135,"text":"ทางเดินเท้า / WALKWAY"},{"at":[55.0,14.6],"yaw_deg":90,"text":"เขตขุดดิน ห้ามเข้า / EXCAVATION KEEP OUT"},{"at":[50.0,30.0],"yaw_deg":270,"text":"ระวังเครนทำงาน / CRANE WORKING"}],"anchor_hosts":{"D1":{"host":"mast","h":4.0},"D2":{"host":"mast","h":4.0},"D3":{"host":"mast","h":4.0},"D4":{"host":"mast","h":4.0},"D5":{"host":"hoarding","h":3.0},"D6":{"host":"hoarding","h":3.0},"D7":{"host":"hoarding","h":3.0},"D8":{"host":"hoarding","h":3.0},"D9":{"host":"hoarding","h":3.0},"D10":{"host":"hoarding","h":3.0},"D11":{"host":"hoarding","h":3.0},"D12":{"host":"hoarding","h":3.0},"D13":{"host":"hoarding","h":3.0},"D14":{"host":"hoarding","h":3.0},"U1":{"host":"column","h":3.0},"U2":{"host":"post","h":2.5},"U3":{"host":"pole","h":3.0},"U4":{"host":"shed","h":3.7},"U5":{"host":"mast","h":4.0}},"border_anchors":["D1","D2","D3","D4"],"privacy":[[2,50,34,70]],"notes":"yaw_deg = direction the sign face points, degrees CCW from +x (east); infill_west_bays = [y0, y1] bay spans on the west face (x = rect x0)"};

let fails = 0, passes = 0;
const check = (ok, name, info = '') => { if (ok) passes++; else fails++; console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${info !== '' ? '  (' + info + ')' : ''}`); };
const f2 = (v) => (Array.isArray(v) ? v.map((x) => +x.toFixed(3)) : +v.toFixed(3));

// ------------------------------------------------------------------ 2. machine models
const SPEC = {
  backhoe_loader: {
    tris: 45000, calls: 30, L: 5.62, W: 2.35,
    rx: [[2.71, 1.075], [2.71, -1.075], [-2.71, 0]],
    roles: ['wheel', 'wheel_front_left', 'wheel_front_right', 'wheel_rear_left', 'wheel_rear_right', 'steer_front_l', 'steer_front_r', 'steering_wheel', 'beacon', 'exhaust', 'tool'],
    markers: ['rx_0', 'rx_1', 'rx_2', 'cam_seat', 'seat_hip', 'seat_foot'],
    tools: { hoe_boom: 'a', hoe_dipper: 'b', hoe_bucket: 'b', stabiliser_l: 'c', stabiliser_r: 'c' },
  },
  wrecking_crane: {
    tris: 55000, calls: 32, L: 11.5, W: 2.6,
    rx: [[5.65, 1.2], [5.65, -1.2], [-5.65, 0]],
    roles: ['wheel', 'wheel_front_left', 'wheel_front_right', 'wheel_rear_left', 'wheel_rear_right', 'steer_front_l', 'steer_front_r', 'steering_wheel', 'beacon', 'exhaust', 'pendulum_pivot', 'cable', 'load'],
    markers: ['rx_0', 'rx_1', 'rx_2', 'hook', 'cam_seat', 'seat_hip', 'seat_foot'],
    tools: {},
  },
};
for (const [name, S] of Object.entries(SPEC)) {
  let g = null;
  try { g = clonePXM(name); } catch (err) { check(false, `${name} loads`, err.message); continue; }
  check(!!g, `${name} loads`);
  const d = pxmData(name);
  const bytes = statSync(path.join(ROOT, 'assets/models', name + '.js')).size;
  check(d.stats.triangles <= S.tris, `${name} tris <= ${S.tris}`, d.stats.triangles);
  check(bytes <= 2.0 * 1024 * 1024, `${name} file <= 2.0 MB`, (bytes / 1048576).toFixed(2) + ' MB');
  const calls = countDrawCalls(g);
  check(calls <= S.calls, `${name} draw calls <= ${S.calls}`, calls);
  g.updateMatrixWorld(true);
  const mk = g.userData.markers || {};
  const roles = new Set(); for (const n of d.nodes) for (const r of (n.role || '').split(/\s+/)) if (r) roles.add(r);
  for (const r of S.roles) check(roles.has(r), `${name} role ${r}`);
  for (const m of S.markers) check(!!mk[m], `${name} marker ${m}`);
  S.rx.forEach(([x, y], i) => {
    const m = mk['rx_' + i];
    if (!m) return;
    const p = m.getWorldPosition(new THREE.Vector3());
    check(Math.abs(p.x - x) <= 0.02 && Math.abs(p.z - -y) <= 0.02, `${name} rx_${i} at (${x}, ${y}) +-2 cm`, f2(p.toArray()));
  });
  for (const [node, tool] of Object.entries(S.tools)) {
    const n = d.nodes.find((q) => q.name === node);
    const ex = (n && n.extra) || {};
    check(!!n && (n.role || '').split(/\s+/).includes('tool') && ex.tool === tool && ['x', 'y', 'z'].includes(ex.axis) && Number.isFinite(ex.min) && Number.isFinite(ex.max),
      `${name} tool ${node} (px_tool ${tool}, px_axis, px_min, px_max)`, JSON.stringify(ex));
  }
  for (const w of d.nodes.filter((n) => (n.role || '').split(/\s+/).includes('wheel'))) check(Number.isFinite((w.extra || {}).radius), `${name} ${w.name} px_radius`);
  // body length / width (crane: without the boom and the pendulum subtree)
  const skip = new Set();
  if (name === 'wrecking_crane') for (const n of ['boom', 'pendulum_pivot']) { const o = g.userData.nodes[n]; if (o) o.traverse((c) => skip.add(c)); }
  const bb = new THREE.Box3();
  g.traverse((o) => { if (o.isMesh && !skip.has(o)) { o.geometry.computeBoundingBox(); bb.union(o.geometry.boundingBox.clone().applyMatrix4(o.matrixWorld)); } });
  const L = bb.max.x - bb.min.x, W = bb.max.z - bb.min.z;
  check(Math.abs(L - S.L) <= 0.05, `${name} body length ${S.L} +-5 cm`, f2(L));
  check(Math.abs(W - S.W) <= 0.05, `${name} body width ${S.W} +-5 cm`, f2(W));
  if (name === 'wrecking_crane') {
    const pv = g.userData.nodes.pendulum_pivot;
    const ex = (pv && pv.userData.extra) || {};
    check(Math.abs((ex.L ?? 0) - 4.0) <= 0.02, 'crane px_L = 4.0', ex.L);
    check((ex.swing_min ?? 0) <= -3.0, 'crane px_swing_min <= -3.0 (no backward clamp)', ex.swing_min);
    const p = pv.getWorldPosition(new THREE.Vector3());
    check(Math.abs(p.x - 6.5) <= 0.02, 'crane pivot x = 6.5 +-2 cm', f2(p.toArray()));
    const cab = g.userData.nodes.cable, load = g.userData.nodes.load;
    check(!!cab && !!load && cab.parent === pv && load.parent === pv, 'crane cable + load are pivot children');
  }
}

// ------------------------------------------------------------------ 3. buildSite
let site = SITE_FIXTURE, siteFrom = 'embedded SITE copy';
const dataFile = siteArg || path.join(ROOT, 'data/construction_site.js');
if (existsSync(dataFile)) {
  vm.runInThisContext(readFileSync(dataFile, 'utf8'), { filename: path.basename(dataFile) });
  const key = Object.keys(window.PX_DATA || {}).find((k) => window.PX_DATA[k].meta?.scenario_meta?.site);
  if (key) { site = window.PX_DATA[key].meta.scenario_meta.site; siteFrom = path.basename(dataFile); }
}
const t0 = performance.now();
const root = buildSite(site, 7, null);
const ms = performance.now() - t0;
root.updateMatrixWorld(true);
let nan = 0, calls = 0, outside = [];
const B = site.bounds, PAD = 3;
root.traverse((o) => {
  if (!o.isMesh) return;
  calls += Array.isArray(o.material) ? o.material.length : 1;
  const pos = o.geometry.attributes.position;
  for (let i = 0; i < pos.array.length; i++) if (!Number.isFinite(pos.array[i])) { nan++; break; }
  let bb;
  if (o.isInstancedMesh) { o.computeBoundingBox(); bb = o.boundingBox.clone().applyMatrix4(o.matrixWorld); }
  else { o.geometry.computeBoundingBox(); bb = o.geometry.boundingBox.clone().applyMatrix4(o.matrixWorld); }
  if (o.isInstancedMesh) for (let i = 0; i < o.instanceMatrix.array.length; i++) if (!Number.isFinite(o.instanceMatrix.array[i])) { nan++; break; }
  // sim x = three x, sim y = -three z
  if (bb.min.x < B[0] - PAD || bb.max.x > B[2] + PAD || -bb.max.z < B[1] - PAD || -bb.min.z > B[3] + PAD) outside.push(o.name + ' ' + JSON.stringify(f2([bb.min.x, -bb.max.z, bb.max.x, -bb.min.z])));
});
console.log(`--- site from ${siteFrom}: ${(site.features || []).length} features, built in ${ms.toFixed(0)} ms`);
check(nan === 0, 'site: no NaN in positions / instance matrices', nan);
const kindsIn = new Set((site.features || []).map((f) => f.kind));
const kinds = new Set(root.userData.kinds);
check(KNOWN_KINDS.every((k) => kindsIn.has(k)), 'site fixture has every feature kind of SPEC 6.2', KNOWN_KINDS.filter((k) => !kindsIn.has(k)).join(','));
for (const k of KNOWN_KINDS) check(kinds.has(k), `site: kind ${k} built`);
check(outside.length === 0, 'site: every mesh inside bounds +-3 m', outside.slice(0, 4).join('; '));
check(calls <= 110, 'site: draw calls <= 110', calls);
check(calls === root.userData.drawCalls, 'site: userData.drawCalls matches', root.userData.drawCalls);
// unknown kind: console.warn + grey box
{
  const warned = [];
  const w0 = console.warn; console.warn = (...a) => warned.push(a.join(' '));
  const s2 = { ...site, features: [...site.features, { id: 'mystery', kind: 'not_a_kind', rect: [60, 30, 62, 32], h: 1.5 }] };
  const r2 = buildSite(s2, 7, null);
  console.warn = w0;
  check(warned.some((m) => m.includes('not_a_kind')) && r2.userData.kinds.includes('unknown'), 'site: unknown kind warns and builds a grey box', warned[0] || 'no warning');
}
// determinism: same seed -> same vertex count
{
  const vc = (r) => { let n = 0; r.traverse((o) => { if (o.isMesh) n += o.geometry.attributes.position.count; }); return n; };
  check(vc(root) === vc(buildSite(site, 7, null)), 'site: deterministic for a seed');
}

// ------------------------------------------------------------------ 4. worker looks
const looks = [];
for (const h of Object.keys(HAT_COLORS)) for (const v of Object.keys(VEST_COLORS)) looks.push(`${h}/${v}`);
for (const variant of ['worker_a', 'worker_b']) {
  for (const look of looks) {
    const g = makeSiteWorkerGroup(variant, look);
    const ud = g.userData;
    const hat = ud.roles.hat && ud.roles.hat[0];
    const bb = hat && hat.geometry.boundingBox;
    const okHat = !!hat && !!bb && Number.isFinite(bb.min.y) && bb.max.y > bb.min.y && !Array.isArray(hat.material);
    const buttons = ud.roles.button || [];
    const calls = countDrawCalls(g);
    const g2 = makeSiteWorkerGroup(variant, look);
    const same = g2.userData.roles.hat[0].geometry === hat.geometry && g2.userData.nodes.body.geometry === ud.nodes.body.geometry && g2.userData.roles.hat[0].material === hat.material;
    const ok = okHat && buttons.length === 6 && buttons.every((b) => b.visible === false) && calls <= 16 && same && g2 !== g;
    check(ok, `worker ${variant} ${look}: hat bbox, 6 buttons hidden, calls ${calls} <= 16, cached geometry`, okHat ? '' : 'hat');
  }
  // hat sits on the head: bottom of the hard hat inside the head sphere's upper half, top above the head top marker
  const g = makeSiteWorkerGroup(variant, 'yellow/orange');
  g.updateMatrixWorld(true);
  const hat = g.userData.roles.hat[0];
  const hb = new THREE.Box3().setFromObject(hat, true);          // exact (vertex) box in the world
  const top = g.userData.markers.head_top.getWorldPosition(new THREE.Vector3());
  check(hb.max.y > top.y - 0.02 && hb.max.y < top.y + 0.08 && hb.min.y < top.y - 0.06, `worker ${variant}: hard hat on the head (top near the head-top marker)`, f2([hb.min.y, hb.max.y, top.y]));
  // vest colours: the same variant and vest share one body geometry; none keeps the original
  const a = makeSiteWorkerGroup(variant, 'white/orange'), b = makeSiteWorkerGroup(variant, 'blue/orange'), c = makeSiteWorkerGroup(variant, 'blue/none'), plain = clonePXM(variant);
  check(a.userData.nodes.body.geometry === b.userData.nodes.body.geometry, `worker ${variant}: one body clone per vest`);
  check(c.userData.nodes.body.geometry === plain.userData.nodes.body.geometry, `worker ${variant}: vest none keeps the shared body`);
  const col = a.userData.nodes.body.geometry.attributes.color, col0 = plain.userData.nodes.body.geometry.attributes.color;
  let changed = 0; for (let i = 0; i < col.count; i++) if (Math.abs(col.getX(i) - col0.getX(i)) > 1e-4) changed++;
  check(changed > 500, `worker ${variant}: vest recolours the torso`, changed + ' vertices');
}

console.log(`--- ${passes} pass, ${fails} fail`);
console.log(fails ? 'TEST_SITE_MODELS FAIL' : 'TEST_SITE_MODELS PASS');
process.exit(fails ? 1 : 0);
