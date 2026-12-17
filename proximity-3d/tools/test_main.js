// test_main.js - self-test page for the PXM pipeline (NOT the app; the app is src/main.js).
// Loads the two self-test models (blender/selftest_scene.py), poses them, lights them, and checks
// numbers: marker positions, axes (front +X, left -Z), skinning, rigid bone children, clones.
// window.__px = { ready, setTime(t), setCam(name), results } for tools/selftest.mjs and snap.mjs.

import * as THREE from '../vendor/three.module.min.js';
import { loadPXM, clonePXM, listPXM, resetPose, rotateFromRest, pxmMeshParts } from '../src/loader.js';

const W = window.innerWidth;
const H = window.innerHeight;
const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(1);
renderer.setSize(W, H);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.0;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFShadowMap; // r184: PCFSoftShadowMap is deprecated
document.body.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color('#9fb8cf');

// --- procedural environment (no RoomEnvironment addon): gradient dome + bright panels -> PMREM
function makeEnv() {
  const env = new THREE.Scene();
  const geo = new THREE.SphereGeometry(50, 32, 16);
  const col = [];
  const p = geo.attributes.position;
  const top = new THREE.Color('#6f9fd8'), hor = new THREE.Color('#dfe8ef'), gnd = new THREE.Color('#5d5444');
  for (let i = 0; i < p.count; i++) {
    const y = p.getY(i) / 50;
    const c = y > 0 ? hor.clone().lerp(top, Math.pow(y, 0.6)) : hor.clone().lerp(gnd, Math.min(1, -y * 4));
    col.push(c.r, c.g, c.b);
  }
  geo.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  env.add(new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.BackSide })));
  const sun = new THREE.Mesh(new THREE.SphereGeometry(4, 16, 8), new THREE.MeshBasicMaterial({ color: new THREE.Color(1, 0.95, 0.85).multiplyScalar(30) }));
  sun.position.set(25, 35, -15);
  env.add(sun);
  const pm = new THREE.PMREMGenerator(renderer);
  const rt = pm.fromScene(env, 0.02);
  pm.dispose();
  return rt.texture;
}
scene.environment = makeEnv();
scene.environmentIntensity = 0.8;

scene.add(new THREE.HemisphereLight('#cfe3ff', '#6b5a3a', 0.5));
const sunLight = new THREE.DirectionalLight('#fff3e0', 2.6);
sunLight.position.set(5, 9, -4);
sunLight.castShadow = true;
sunLight.shadow.mapSize.set(2048, 2048);
Object.assign(sunLight.shadow.camera, { left: -6, right: 6, top: 6, bottom: -6, near: 0.5, far: 30 });
sunLight.shadow.bias = -0.0004;
sunLight.shadow.normalBias = 0.02;
scene.add(sunLight);

const ground = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.MeshStandardMaterial({ color: '#8d9a78', roughness: 1 }));
ground.rotation.x = -Math.PI / 2;
ground.receiveShadow = true;
scene.add(ground);
const grid = new THREE.GridHelper(12, 12, '#3b4a33', '#5f6d55');
grid.position.y = 0.002;
scene.add(grid);

function label(text, color, pos, size = 0.35) {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 128;
  const g = c.getContext('2d');
  g.font = 'bold 64px Arial';
  g.fillStyle = color;
  g.strokeStyle = '#000'; g.lineWidth = 8;
  g.textAlign = 'center'; g.textBaseline = 'middle';
  g.strokeText(text, 256, 64); g.fillText(text, 256, 64);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, toneMapped: false }));
  s.scale.set(size * 4, size, 1);
  s.position.copy(pos);
  s.renderOrder = 10;
  scene.add(s);
  return s;
}
const axes = new THREE.AxesHelper(1.2);
axes.position.set(2.2, 0.01, 0);
axes.material.depthTest = false;
axes.renderOrder = 9;
scene.add(axes);
label('+X front', '#ff5040', new THREE.Vector3(3.6, 0.15, 0));
label('+Y', '#50ff60', new THREE.Vector3(2.2, 1.4, 0));
label('+Z right', '#5090ff', new THREE.Vector3(2.2, 0.15, 1.45));

// --- models
const OFF = {
  box: new THREE.Vector3(0, 0, 1.5), box2: new THREE.Vector3(-2.6, 0, 1.5),
  arm: new THREE.Vector3(0, 0, -1.3), arm2: new THREE.Vector3(-2.6, 0, -1.3),
};
const box = loadPXM('pxtest_box');
box.position.copy(OFF.box);
const box2 = clonePXM(box, { materials: { paint_yellow: { color: '#2e7d32' } } });
box2.position.copy(OFF.box2);
const arm = loadPXM('pxtest_arm');
arm.position.copy(OFF.arm);
const arm2 = clonePXM('pxtest_arm');
arm2.position.copy(OFF.arm2);
scene.add(box, box2, arm, arm2);
label('box', '#fff', OFF.box.clone().add(new THREE.Vector3(0, 1.6, 0)), 0.3);
label('clone (green)', '#fff', OFF.box2.clone().add(new THREE.Vector3(0, 1.6, 0)), 0.3);
label('arm', '#fff', OFF.arm.clone().add(new THREE.Vector3(0, 2.5, 0)), 0.3);
label('arm clone', '#fff', OFF.arm2.clone().add(new THREE.Vector3(0, 2.5, 0)), 0.3);

// marker probes: yellow ball + red arrow along the marker's local +X
for (const g of [box, arm, box2, arm2]) {
  for (const m of Object.values(g.userData.markers)) {
    const ball = new THREE.Mesh(new THREE.SphereGeometry(0.045, 16, 8), new THREE.MeshBasicMaterial({ color: '#ffe600', depthTest: false }));
    ball.renderOrder = 8;
    m.add(ball);
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.35, 0xff2020, 0.1, 0.06);
    m.add(arrow);
  }
}

// --- camera
const camera = new THREE.PerspectiveCamera(35, W / H, 0.05, 200);
const CAMS = {
  persp: { pos: [5.2, 3.4, -5.0], at: [-0.6, 0.8, 0.0] },
  persp2: { pos: [5.0, 2.6, 5.4], at: [-0.6, 0.7, 0.0] },
  front: { pos: [8.0, 1.0, 0.0], at: [0, 0.8, 0] },          // looking at the models' fronts (+X faces)
  left: { pos: [-0.4, 1.2, -8.5], at: [-0.4, 0.9, 0] },       // looking at the left sides (-Z faces)
  top: { pos: [-0.5, 10.5, 0.0], at: [-0.5, 0, 0], up: [1, 0, 0] }, // +X up on screen, +Z right
  closeArm: { pos: [1.6, 1.6, -4.4], at: [0.3, 1.2, -1.3] },
};
function setCam(name) {
  const c = CAMS[name] || CAMS.persp;
  camera.up.set(...(c.up || [0, 1, 0]));
  camera.position.set(...c.pos);
  camera.lookAt(new THREE.Vector3(...c.at));
  camera.updateMatrixWorld();
  render();
}

// --- pose
let bend = 0;
const AXIS_Z = new THREE.Vector3(0, 0, 1);
function setTime(t) {
  bend = Math.max(0, Math.min(1, t));
  resetPose(arm);
  resetPose(arm2);
  arm.userData.bones.upper.rotation.z = THREE.MathUtils.degToRad(-60) * bend;   // tip -> +X (forward)
  arm2.userData.bones.upper.rotation.x = THREE.MathUtils.degToRad(45) * bend;   // tip -> -Z (left)
  arm2.userData.bones.lower.rotation.y = THREE.MathUtils.degToRad(30) * bend;
  box.userData.roles.wheel_front_right?.forEach((w) => rotateFromRest(w, AXIS_Z, -bend * 2)); // roll forward
  render();
}

function render() {
  scene.updateMatrixWorld(true);
  renderer.render(scene, camera);
}

// --- numeric checks
function checks() {
  const out = [];
  const v = (x, y, z) => new THREE.Vector3(x, y, z);
  const near = (name, got, want, tol = 1e-3) => {
    const ok = got.distanceTo(want) <= tol;
    out.push({ name, ok, got: got.toArray().map((x) => +x.toFixed(4)), want: want.toArray().map((x) => +x.toFixed(4)) });
  };
  const truth = (name, ok, info = '') => out.push({ name, ok: !!ok, info });
  setTime(1);
  scene.updateMatrixWorld(true);
  const wp = (o) => o.getWorldPosition(new THREE.Vector3());

  // box: markers + axes
  near('box marker "nose" (root marker, Blender (0.75,0,0.45))', wp(box.userData.markers.nose), OFF.box.clone().add(v(0.75, 0.45, 0)));
  near('box marker "top" (child of Body, Blender (0.3,-0.2,1.0))', wp(box.userData.markers.top), OFF.box.clone().add(v(0.3, 1.0, 0.2)));
  const noseX = v(1, 0, 0).applyQuaternion(box.userData.markers.nose.getWorldQuaternion(new THREE.Quaternion()));
  near('marker local +X (Blender +Y = left) -> three -Z', noseX, v(0, 0, -1));
  truth('LeftTag (Blender +Y) is on three -Z (left)', wp(box.userData.nodes.LeftTag).z - OFF.box.z < -0.4, wp(box.userData.nodes.LeftTag).z - OFF.box.z);
  truth('role wheel_front_right present, on +Z (right)', box.userData.roles.wheel_front_right?.length === 1 && wp(box.userData.roles.wheel_front_right[0]).z - OFF.box.z > 0.4);
  truth('role "wheel" tag split from "wheel wheel_front_right"', box.userData.roles.wheel?.length === 1);
  truth('hidden boolean cutter not exported', !box.userData.nodes.Cutter);
  truth('linked duplicates share one geometry', box.userData.nodes.Bolt_0.geometry === box.userData.nodes.Bolt_3.geometry);
  truth('clone shares geometry with original', box2.userData.nodes.Body.geometry === box.userData.nodes.Body.geometry);
  truth('material override only on the clone', box.userData.materials.paint_yellow.color.getHexString() !== box2.userData.materials.paint_yellow.color.getHexString()
    && box2.userData.materials.paint_yellow.color.getHexString() === new THREE.Color('#2e7d32').getHexString(), `${box.userData.materials.paint_yellow.color.getHexString()} vs ${box2.userData.materials.paint_yellow.color.getHexString()}`);
  truth('glass uses MeshPhysicalMaterial with transmission', box.userData.materials.glass.isMeshPhysicalMaterial && box.userData.materials.glass.transmission === 1);
  truth('paint clearcoat -> physical', box.userData.materials.paint_yellow.isMeshPhysicalMaterial && box.userData.materials.paint_yellow.clearcoat > 0.5);
  truth('LED emissive', box.userData.materials.led_green.emissiveIntensity === 6);
  truth('px_side double + extra', box.userData.materials.steel.side === THREE.DoubleSide && box.userData.materials.steel.userData.extra.note === 'custom prop test');
  truth('node extra px_radius', box.userData.nodes.Wheel_FR.userData.extra.radius === 0.2);

  // front face (red material, group 1) normals all +X
  {
    const g = box.userData.nodes.Body.geometry;
    const grp = g.groups.find((x) => x.materialIndex === 1);
    const idx = g.index.array, n = g.attributes.normal;
    // the red group = the flat front face + the bevel strips next to it (Bevel copies the material)
    let minX = 1, flat = 0;
    for (let i = grp.start; i < grp.start + grp.count; i++) {
      minX = Math.min(minX, n.getX(idx[i]));
      if (n.getX(idx[i]) > 0.99999) flat++;
    }
    truth('red front group faces +X: flat face normals exactly +X, bevel strips lean +X', minX > 0.3 && flat >= 6, `min normal.x ${minX.toFixed(3)}, ${flat} corners exactly +X`);
    let maxLenErr = 0;
    for (let i = 0; i < n.count; i++) maxLenErr = Math.max(maxLenErr, Math.abs(Math.hypot(n.getX(i), n.getY(i), n.getZ(i)) - 1));
    truth('normals are unit length', maxLenErr < 1e-4, maxLenErr);
  }

  // arm: bone markers, rigid child, skinning
  const s60 = Math.sin(Math.PI / 3), c60 = Math.cos(Math.PI / 3);
  near('arm tip marker after -60 deg Z bend -> forward (+X)', wp(arm.userData.markers.tip), OFF.arm.clone().add(v(s60, 1 + c60, 0)));
  near('rigid band (parented to bone) follows the bone', wp(arm.userData.nodes.Band), OFF.arm.clone().add(v(0.5 * s60, 1 + 0.5 * c60, 0)));
  {
    const sm = arm.userData.skinned[0];
    const pos = sm.geometry.attributes.position;
    let top = -1, bot = -1, mid = -1;
    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i), y = pos.getY(i), z = pos.getZ(i);
      if (Math.abs(y - 2) < 1e-4 && Math.abs(x - 0.15) < 1e-4 && Math.abs(z) < 1e-4) top = i;
      if (Math.abs(y) < 1e-4 && Math.abs(x - 0.15) < 1e-4 && Math.abs(z) < 1e-4) bot = i;
      if (Math.abs(y - 1) < 1e-4 && Math.abs(x - 0.15) < 1e-4 && Math.abs(z) < 1e-4) mid = i;
    }
    const skinned = (i) => sm.localToWorld(sm.applyBoneTransform(i, new THREE.Vector3().fromBufferAttribute(pos, i)));
    const rot = new THREE.Matrix4().makeRotationZ(-Math.PI / 3);
    near('skinned top vertex (weight 1 upper) rotates with bone', skinned(top), OFF.arm.clone().add(v(0, 1, 0).add(v(0.15, 1, 0).applyMatrix4(rot))));
    near('skinned bottom vertex (weight 1 lower) stays', skinned(bot), OFF.arm.clone().add(v(0.15, 0, 0)));
    const half = v(0.15, 0, 0).add(v(0.15, 0, 0).applyMatrix4(rot)).multiplyScalar(0.5).add(v(0, 1, 0));
    near('skinned joint vertex (50/50 blend) = average of both bones', skinned(mid), OFF.arm.clone().add(half), 2e-3);
    const sw = sm.geometry.attributes.skinWeight;
    let maxErr = 0;
    for (let i = 0; i < sw.count; i++) maxErr = Math.max(maxErr, Math.abs(sw.getX(i) + sw.getY(i) + sw.getZ(i) + sw.getW(i) - 1));
    truth('skin weights sum to 1', maxErr < 1e-5, maxErr);
    truth('bone rest frames are model axes (roll ignored)', arm.userData.restPose.upper.quat.equals(new THREE.Quaternion()));
  }
  // clone skeleton independence
  truth('clone has its own skeleton + bones', arm2.userData.skeleton !== arm.userData.skeleton && arm2.userData.bones.upper !== arm.userData.bones.upper);
  // clone: upper +45 deg about X tilts an UPWARD bone toward +Z, then lower +30 deg yaw turns +X toward -Z
  {
    const s45 = Math.SQRT1_2;
    near('clone pose independent (tip = yaw30 * (0, 1 + .707, .707))', wp(arm2.userData.markers.tip),
      OFF.arm2.clone().add(v(s45 * 0.5, 1 + s45, s45 * Math.cos(Math.PI / 6))));
    near('original tip unaffected by the clone pose', wp(arm.userData.markers.tip), OFF.arm.clone().add(v(s60, 1 + c60, 0)));
  }
  // wheel spun with rotateFromRest about model Z: its axle (a body-fixed vector) must stay on Z
  {
    const w = box.userData.roles.wheel_front_right[0];
    const restWorld = w.parent.getWorldQuaternion(new THREE.Quaternion()).multiply(w.userData.restQuat);
    const axleBody = v(0, 0, 1).applyQuaternion(restWorld.clone().invert());
    const axleNow = axleBody.clone().applyQuaternion(w.getWorldQuaternion(new THREE.Quaternion()));
    near('rotateFromRest: wheel (Blender-rotated object) spins about model Z, axle stays on Z', axleNow, v(0, 0, 1), 1e-5);
    const spun = v(1, 0, 0).applyQuaternion(restWorld.clone().invert()).applyQuaternion(w.getWorldQuaternion(new THREE.Quaternion()));
    near('rotateFromRest: -2 rad (rolling forward) turns the wheel front point down and back', spun, v(Math.cos(-2), Math.sin(-2), 0), 1e-5);
    const parts = pxmMeshParts('pxtest_box', 'Bolt_2');
    const pm = new THREE.Vector3().setFromMatrixPosition(parts.matrix);
    resetPose(box);
    scene.updateMatrixWorld(true);
    near('pxmMeshParts matrix = node rest model-space position', pm, wp(box.userData.nodes.Bolt_2).sub(OFF.box), 1e-5);
    setTime(1);
    scene.updateMatrixWorld(true);
  }
  truth('loaded models', listPXM().join(',') === 'pxtest_box,pxtest_arm' || listPXM().length === 2, listPXM().join(','));
  return { pass: out.every((c) => c.ok), checks: out };
}

setCam('persp');
const results = checks();
setTime(1);
window.__px = { ready: false, setTime, setCam, results, cams: Object.keys(CAMS) };
console.log(`[selftest] ${results.checks.filter((c) => c.ok).length}/${results.checks.length} checks pass`);
for (const c of results.checks) if (!c.ok) console.error('[selftest] FAIL ' + JSON.stringify(c));
requestAnimationFrame(() => { render(); window.__px.ready = true; });
