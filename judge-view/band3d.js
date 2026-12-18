// band3d.js - the real band's wearer as the animated 3D site worker of proximity-3d (HumanActor:
// procedural walk, armband alert, fall with the hard hat coming off), for views/live-band.html.
//
//   const v = await (await import('../band3d.js')).mount(containerEl);
//   v.set(worker, { buzz: true });   // worker = a safeflow-live.js worker (status, task, act_lvl, risk, fall_st ...)
//   v.set(worker, { tint: 'off' });  // no live data (band offline, scripted preview) or band off the arm: grey ring, the pose still plays
//   v.set(worker, { sos: 'button' }); // help raised by the band button (2 clicks), not by a fall: no fall pose, SOS ripple
//                                     // (also before the telemetry says fall_st help: the help event comes first)
//   v.dispose();
//
// Posture: worker.pose (the band's telemetry, when the firmware sends it) 'sit' = sits on a crate, 'lie' = lies on
// the back; 'stand' / 'unknown' / null = stands or walks by resolved task. A fall flow (fall_st check / countdown /
// help, status fell) always plays the fall instead (prone, the hard hat comes off).
//
// Needs the proximity-3d files at ../p3d/ (hub.py serves them at /p3d/). Drag to turn the camera.

import * as THREE from '../p3d/vendor/three.module.min.js';
import { HumanActor } from '../p3d/src/actors/human.js';
import { makeSiteWorkerGroup } from '../p3d/src/actors/site_workers.js';

const COL = { ok: '#2FE0B5', break: '#FF8A1F', fell: '#FF3B4E', close_call: '#E8EAEE' };
const OFF = '#6C7079';   // theme --off: the ring when there is no live status
const RISK = { ok: 0, caution: 1, warning: 2, danger: 3 };
const SPEED = { still: 0, walking: 1.25, fast: 2.3, bending: 0 };

const DEG = Math.PI / 180;
const mix = (a, b, f) => a + (b - a) * f;

// HumanActor with a sitting pose blended into its idle pose (sitW 0..1): pelvis down on a crate, feet forward
// (the leg IK bends the knees), hands on the thighs. Walking stops while sitting (speed 0).
class BandActor extends HumanActor {
  _idleParams(o, t) {
    super._idleParams(o, t);
    const w = this.sitW || 0;
    if (w <= 0.001) return;
    const h = this.H / 1.7, fwd = 0.42 * h;
    o.py = mix(o.py, this.hipsY * 0.53, w);
    o.px = mix(o.px, -0.02 * h, w);
    o.ptilt = mix(o.ptilt, 6 * DEG, w);
    o.spitch = mix(o.spitch, -4 * DEG, w); o.cpitch = mix(o.cpitch, -3 * DEG, w);
    o.Lx = mix(o.Lx, this.restPos['foot.L'].x + fwd, w); o.Rx = mix(o.Rx, this.restPos['foot.R'].x + fwd, w);
    o.Lz *= 1 + 0.6 * w; o.Rz *= 1 + 0.6 * w;
    for (const s of ['L', 'R']) {
      o[`a${s}flex`] = mix(o[`a${s}flex`], 30 * DEG, w);
      o[`a${s}el`] = mix(o[`a${s}el`], 52 * DEG, w);
      o[`a${s}abd`] = mix(o[`a${s}abd`], 12 * DEG, w);
    }
  }
}

function loadScript(url) {
  return new Promise((ok, bad) => {
    if (window.PX_MODELS && window.PX_MODELS.worker_a) return ok();
    const s = document.createElement('script');
    s.src = url; s.onload = () => ok(); s.onerror = () => bad(new Error('cannot load ' + url));
    document.head.appendChild(s);
  });
}

function gridTexture() {
  const c = document.createElement('canvas'); c.width = c.height = 256;
  const g = c.getContext('2d');
  g.fillStyle = '#101216'; g.fillRect(0, 0, 256, 256);
  g.strokeStyle = 'rgba(255,255,255,.06)'; g.lineWidth = 2;
  for (let i = 0; i <= 256; i += 64) { g.beginPath(); g.moveTo(i, 0); g.lineTo(i, 256); g.stroke(); g.beginPath(); g.moveTo(0, i); g.lineTo(256, i); g.stroke(); }
  g.strokeStyle = 'rgba(255,255,255,.13)'; g.lineWidth = 3; g.strokeRect(0, 0, 256, 256);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(7, 7); t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}
function glowTexture() {
  const c = document.createElement('canvas'); c.width = c.height = 128;
  const g = c.getContext('2d'), r = g.createRadialGradient(64, 64, 0, 64, 64, 64);
  r.addColorStop(0, 'rgba(255,255,255,.9)'); r.addColorStop(0.35, 'rgba(255,255,255,.35)'); r.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = r; g.fillRect(0, 0, 128, 128);
  return new THREE.CanvasTexture(c);
}

export async function mount(el) {
  await loadScript(new URL('../p3d/assets/models/worker_a.js', import.meta.url).href);
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
  const maxRatio = Math.min(2, devicePixelRatio || 1);
  let ratio = maxRatio, visible = false, samples = 0, frameTime = 0, goodWindows = 0;
  renderer.setPixelRatio(ratio);
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;   // PCFSoft is deprecated (same result)
  renderer.setClearColor('#050506');
  el.appendChild(renderer.domElement);
  renderer.domElement.style.cssText = 'width:100%;height:100%;display:block;touch-action:none;cursor:grab';

  const scene = new THREE.Scene();
  scene.fog = new THREE.Fog('#050506', 5.5, 11);
  const camera = new THREE.PerspectiveCamera(30, 1, 0.05, 60);

  scene.add(new THREE.HemisphereLight('#cfe3ff', '#1a1410', 1.0));
  const sun = new THREE.DirectionalLight('#fff1dc', 2.6);
  sun.position.set(3, 6, -2.5); sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, { left: -3, right: 3, top: 3, bottom: -3, near: 0.5, far: 20 });
  sun.shadow.bias = -0.0004;
  scene.add(sun);
  const rim = new THREE.DirectionalLight('#7fe9d0', 0.9); rim.position.set(-4, 3, 3); scene.add(rim);
  const heatLight = new THREE.PointLight('#FF8A1F', 0, 2.6, 2); heatLight.position.set(-0.5, 0.3, 0.6); scene.add(heatLight);

  const grid = gridTexture();
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(14, 14), new THREE.MeshStandardMaterial({ map: grid, roughness: 0.95, metalness: 0 }));
  ground.rotation.x = -Math.PI / 2; ground.receiveShadow = true; scene.add(ground);

  // status ring + soft glow under the worker (colour = OK / needs a break / fell)
  const ringMat = new THREE.MeshBasicMaterial({ color: COL.ok, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false });
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.62, 0.68, 64), ringMat);
  ring.rotation.x = -Math.PI / 2; ring.position.y = 0.004; scene.add(ring);
  const glowMat = new THREE.MeshBasicMaterial({ map: glowTexture(), color: COL.ok, transparent: true, opacity: 0.35, depthWrite: false, blending: THREE.AdditiveBlending });
  const glow = new THREE.Mesh(new THREE.PlaneGeometry(2.6, 2.6), glowMat);
  glow.rotation.x = -Math.PI / 2; glow.position.y = 0.003; scene.add(glow);
  // SOS ripple (help)
  const sosMat = new THREE.MeshBasicMaterial({ color: COL.fell, transparent: true, opacity: 0, side: THREE.DoubleSide, depthWrite: false });
  const sos = new THREE.Mesh(new THREE.RingGeometry(0.9, 1.0, 64), sosMat);
  sos.rotation.x = -Math.PI / 2; sos.position.set(0.7, 0.006, 0); scene.add(sos);

  // heat haze: warm particles rising around the worker when the band reports heat strain
  const N = 60, hazePos = new Float32Array(N * 3), seeds = [];
  for (let i = 0; i < N; i++) { seeds.push([Math.random() * Math.PI * 2, 0.25 + Math.random() * 0.45, Math.random() * 2.2, 0.25 + Math.random() * 0.4]); }
  const hazeGeo = new THREE.BufferGeometry(); hazeGeo.setAttribute('position', new THREE.BufferAttribute(hazePos, 3));
  const hazeMat = new THREE.PointsMaterial({ map: glowTexture(), color: '#FF8A1F', size: 0.09, transparent: true, opacity: 0, depthWrite: false, blending: THREE.AdditiveBlending });
  const haze = new THREE.Points(hazeGeo, hazeMat); scene.add(haze);

  const root = new THREE.Group(); scene.add(root);
  const g = makeSiteWorkerGroup('worker_a', 'yellow/orange');
  g.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  root.add(g);
  const actor = new BandActor(g, { model: 'worker_a', height: 1.74, tag_side: 'left', id: 'arm-fab0', index: 0 });
  actor.sitW = 0;
  // the crate the worker sits on (pose 'sit'); grows out of the ground with the sitting blend
  const SEAT = 0.45;
  const crate = new THREE.Mesh(new THREE.BoxGeometry(0.46, SEAT, 0.5), new THREE.MeshStandardMaterial({ color: '#3a2f24', roughness: 0.9 }));
  crate.castShadow = true; crate.receiveShadow = true; crate.position.set(-0.1, SEAT / 2, 0); crate.visible = false;
  scene.add(crate);

  // camera: orbit around the worker; drag to turn
  let yaw = -0.62, pitch = 0.2, dragging = false, lastX = 0, lastY = 0, idle = 0;
  const target = new THREE.Vector3(0, 0.92, 0), tgtWant = new THREE.Vector3(0, 0.92, 0);
  let dist = 5.9;
  const cv = renderer.domElement;
  cv.addEventListener('pointerdown', (e) => { dragging = true; lastX = e.clientX; lastY = e.clientY; cv.setPointerCapture(e.pointerId); cv.style.cursor = 'grabbing'; });
  cv.addEventListener('pointermove', (e) => {
    if (!dragging) return;
    yaw -= (e.clientX - lastX) * 0.008; pitch = Math.max(0.02, Math.min(0.9, pitch + (e.clientY - lastY) * 0.005));
    lastX = e.clientX; lastY = e.clientY; idle = 0;
  });
  const up = () => { dragging = false; cv.style.cursor = 'grab'; };
  cv.addEventListener('pointerup', up); cv.addEventListener('pointercancel', up);
  cv.addEventListener('wheel', (e) => { e.preventDefault(); dist = Math.max(2.4, Math.min(8, dist * (1 + Math.sign(e.deltaY) * 0.08))); }, { passive: false });

  function resize() {
    const r = el.getBoundingClientRect();
    visible = r.width > 0 && r.height > 0;
    if (!visible) return;
    renderer.setSize(r.width, r.height, false);
    camera.aspect = r.width / r.height; camera.updateProjectionMatrix();
  }
  const ro = new ResizeObserver(resize); ro.observe(el); resize();

  // ---- state
  let w = null, buzz = false, tint = null, sosBy = null, fallT0 = null, walked = 0, stopped = false, lieW = 0;
  const timer = new THREE.Timer();   // THREE.Clock is deprecated
  const col = new THREE.Color(), colT = new THREE.Color();

  function frame() {
    if (stopped) return;
    requestAnimationFrame(frame);
    timer.update();
    if (document.hidden || !visible) return;
    const elapsed = timer.getDelta(), dt = Math.min(0.05, elapsed), t = timer.getElapsed();
    // Cut pixel cost only under sustained load. Recover slowly so rendering
    // quality does not oscillate. Never throttle the sensor or gait clocks.
    if (elapsed > 0 && elapsed < 0.4) {
      frameTime += elapsed;
      samples++;
      if (frameTime >= 1.5) {
        const fps = samples / frameTime;
        goodWindows = fps > 52 ? goodWindows + 1 : 0;
        const next = fps < 30 ? Math.max(Math.min(maxRatio, 0.75), ratio * 0.8)
          : goodWindows >= 4 ? Math.min(maxRatio, ratio * 1.15) : ratio;
        if (Math.abs(next - ratio) > 0.01) {
          ratio = next;
          renderer.setPixelRatio(ratio);
          goodWindows = 0;
        }
        samples = frameTime = 0;
      }
    }
    const st = w ? w.status : 'ok';
    const down = !!w && (st === 'fell' || w.fall_st === 'check' || w.fall_st === 'countdown' || w.fall_st === 'help') && sosBy !== 'button';
    if (down && fallT0 == null) fallT0 = t;
    if (!down) fallT0 = null;
    // posture from the band (pose), never during a fall flow
    const pose = w && !down ? w.pose : null;
    // Reach 90% of the confirmed posture in ~250 ms even on a slower GPU.
    const kp = 1 - Math.exp(-Math.min(0.25, elapsed) * 9.2);
    actor.sitW += ((pose === 'sit' ? 1 : 0) - actor.sitW) * kp;
    lieW += ((pose === 'lie' ? 1 : 0) - lieW) * kp;
    if (actor.sitW < 0.002) actor.sitW = 0;
    if (lieW < 0.002) lieW = 0;
    let speed = 0;
    if (w && !down && pose !== 'sit' && pose !== 'lie') {
      speed = w.task && w.task in SPEED ? SPEED[w.task] : 0;
      if (st === 'break') speed = Math.min(speed, 0.9);   // heat strain: slower
    }
    walked += speed * dt;
    const s = { x: 0, y: 0, facing: 0, speed, dist: walked, risk: RISK[(w && w.risk) || 'ok'] ?? 0,
      alert: (buzz || (w && (w.fall_st === 'countdown' || ((w.fall_st === 'help' || sosBy === 'button') && !down)))) ? 1 : 0, fallen: down,
      fall: down ? { t: fallT0, duration: 0.9, dir: 0, dist: 0 } : null };
    actor.update(s, dt, t);
    grid.offset.x += speed * dt / 2;                      // the ground slides back: walking on the spot
    // lying (pose 'lie'): the whole worker turns onto the back about the feet, centred on the ring
    const lw = lieW * lieW * (3 - 2 * lieW);
    root.rotation.z = lw * Math.PI / 2; root.position.set(0.87 * lw, 0.13 * lw, 0);
    crate.visible = actor.sitW > 0.01; crate.scale.set(1, Math.max(0.01, actor.sitW), 1); crate.position.y = SEAT * actor.sitW / 2;

    // colours and effects
    const off = tint === 'off';
    colT.set(off ? OFF : COL[st] || COL.ok); col.copy(ringMat.color).lerp(colT, 1 - Math.exp(-dt * 6));
    ringMat.color.copy(col); glowMat.color.copy(col);
    const pulse = st === 'ok' || off ? 0 : 0.5 + 0.5 * Math.sin(t * (st === 'fell' ? 7 : 4));
    glowMat.opacity = (off ? 0.12 : 0.28) + pulse * 0.35; ringMat.opacity = (off ? 0.55 : 0.75) + pulse * 0.25;
    const ringX = down ? 0.75 : 0; ring.position.x += (ringX - ring.position.x) * (1 - Math.exp(-dt * 4)); glow.position.x = ring.position.x;
    const help = !!w && (w.fall_st === 'help' || sosBy === 'button');
    const ph = (t * 0.8) % 1; sos.scale.setScalar(0.6 + ph * 1.6); sosMat.opacity = help ? (1 - ph) * 0.9 : 0;
    sos.position.x = down ? 0.7 : ring.position.x;
    const hot = st === 'break' ? (w.urgent ? 1 : 0.75) : w && w.risk === 'caution' ? 0.35 : 0;
    heatLight.intensity += (hot * 1.6 - heatLight.intensity) * (1 - Math.exp(-dt * 3));
    hazeMat.opacity += (hot * 0.85 - hazeMat.opacity) * (1 - Math.exp(-dt * 3));
    if (hazeMat.opacity > 0.01) {
      for (let i = 0; i < N; i++) {
        const [a, r, ph0, v] = seeds[i], h = (ph0 + t * v) % 2.2;
        hazePos[i * 3] = Math.cos(a + t * 0.3) * r + (down ? 0.75 : 0); hazePos[i * 3 + 1] = (down ? 0.1 : 0.2) + h; hazePos[i * 3 + 2] = Math.sin(a + t * 0.3) * r;
      }
      hazeGeo.attributes.position.needsUpdate = true;
    }

    // camera follows: lower and forward when the worker is down (body centred on the ring; no zoom-in, so the
    // head and the hard hat stay in the frame whatever the yaw)
    tgtWant.set(down ? 0.75 : 0, down ? 0.3 : 0.92 - 0.25 * actor.sitW - 0.6 * lieW, 0);
    target.lerp(tgtWant, 1 - Math.exp(-dt * 2.5));
    if (!dragging) { idle += dt; if (idle > 6) yaw += dt * 0.05; }
    const d = dist;
    camera.position.set(target.x + Math.cos(yaw) * Math.cos(pitch) * d, target.y + Math.sin(pitch) * d, target.z + Math.sin(yaw) * Math.cos(pitch) * d);
    camera.lookAt(target);
    renderer.render(scene, camera);
  }
  frame();

  return {
    set(worker, opt) { w = worker; buzz = !!(opt && opt.buzz); tint = (opt && opt.tint) || null; sosBy = (opt && opt.sos) || null; },
    dispose() { stopped = true; ro.disconnect(); renderer.dispose(); cv.remove(); },
  };
}
