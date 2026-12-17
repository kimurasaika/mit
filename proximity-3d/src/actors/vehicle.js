// actors/vehicle.js - runtime animation of the PXM vehicle models (tractor, tractor_orange,
// tractor_loader, robot; also works on pickup for wheel spin / steering).
//
//   import { VehicleActor } from './vehicle.js';
//   const a = new VehicleActor(root, spec, opts);   // spec = DATA-SCHEMA meta.vehicles[i] (+ model, paint)
//   a.update({ v, heading, headingRate, cmd, failsafe, swing, cooling, dist }, dt, t);
//
// The registry (actors/registry.js) places `root` at (x, 0, -y), rotation.y = heading, before update().
// Everything here is a pure function of the state and t (no hidden integrators), so scrubbing /
// seeking the timeline gives the same picture. The one exception: when state.dist is missing the
// odometer integrates v * dt.
//
// What it drives (by node role, see blender/build_vehicles.py and MODEL-FORMAT.md):
//   wheel_*            spin = -distance / radius (radius measured from the wheel geometry)
//   steer_front_*      (steer_front_left/right or _l/_r) Ackermann angles from a bicycle model: delta = atan(L * headingRate / v), clamp 35 deg
//   steering_wheel     delta * extra.ratio about extra.axis (the column axis)
//   beacon             colour + emission by command: GO green steady, SLOW amber pulse, STOP red fast
//                      pulse, fail-safe (failsafe != 0) hard red flash. Robot status light likewise.
//   rx_led             UWB module LED heartbeat (2 Hz); dim when range data is stale (failsafe & 1)
//   pendulum_pivot     rotation about Z = swing (+ = load toward +X / forward). The backward swing is
//                      soft-clamped for the picture only (the bale would pass through the hood); the
//                      HUD shows the real number. See swingVisual(). The clamp comes from the pivot's
//                      extra.swing_min (px_swing_min, rad; default -0.17 = tractor_loader); a model
//                      with swing_min <= -1.5 (wrecking_crane: -3.14) shows the data swing unclamped.
//                      The cable length follows the data (spec.pendulum.L, setPendulumLength).
//   tool               construction tools (backhoe hoe boom / dipper / bucket, stabilisers): each node
//                      has extra.tool 'a'|'b'|'c', extra.axis 'x'|'y'|'z' (model space), extra.min /
//                      extra.max (rad); angle = lerp(min, max, tool_<tool>) from the frame (SPEC 6.4)
//   load               slow yaw twist on the cable (cosmetic)
//   fan_rotor          robot fan spin about X while cooling; fan_led ring glows cyan
// Hooks for the fx layer: exhaustLocal / fanLocal (model space: x forward, y up, z right),
// exhaust(out) / mist(out) world emitters, getReceiverWorld(i, out), seatWorld(out).

import * as THREE from '../../vendor/three.module.min.js';
import { clonePXM, rotateFromRest, hasPXM, pxmData } from '../loader.js';
import { MODEL_FOR_KIND } from './registry.js';

export const CMD_COLORS = ['#2bd64b', '#ffb020', '#ff2a1f'];   // GO, SLOW, STOP
const FAIL_RED = '#ff1a10';
const MAX_STEER = THREE.MathUtils.degToRad(35);
const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);
const TAU = Math.PI * 2;
// peak emission per colour: kept low enough that ACES tone mapping does not shift red / amber
// toward orange / white (the hue is the message); the halo sprite carries the glow
const BEACON_PEAK = { [CMD_COLORS[0]]: 1.7, [CMD_COLORS[1]]: 1.9, [CMD_COLORS[2]]: 1.8, [FAIL_RED]: 1.9 };

let haloTex = null;
function haloTexture() {
  if (haloTex) return haloTex;
  const n = 64, d = new Uint8Array(n * n * 4);
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
    const r = Math.hypot((x + 0.5) / n - 0.5, (y + 0.5) / n - 0.5) * 2;
    const a = Math.max(0, 1 - r);
    const i = (y * n + x) * 4;
    d[i] = d[i + 1] = d[i + 2] = 255;
    d[i + 3] = 255 * Math.min(1, a * a * 0.9 + Math.max(0, 1 - r * 4) * 0.6);
  }
  haloTex = new THREE.DataTexture(d, n, n, THREE.RGBAFormat);
  haloTex.magFilter = THREE.LinearFilter; haloTex.minFilter = THREE.LinearFilter;
  haloTex.needsUpdate = true;
  return haloTex;
}

// visual-only soft clamp of the backward pendulum swing (radians): below -knee the swing is
// compressed smoothly toward -limit so the slung load never enters the tractor nose.
export const SWING_KNEE = 0.08;
export const SWING_LIMIT = 0.17;

/** swing angle used for the picture (forward swing unchanged, backward swing soft-clamped) */
export function swingVisual(s, knee = SWING_KNEE, limit = SWING_LIMIT) {
  if (!(s < -knee)) return s || 0;
  const span = limit - knee;
  return -knee - span * Math.tanh((-s - knee) / span);
}

/**
 * Beacon look for (cmd, failsafe, t): { color: hex, on: 0..1 } - deterministic from t.
 * GO steady, SLOW 1 Hz soft pulse, STOP 2.5 Hz pulse, fail-safe 3 Hz hard on/off red flash.
 */
export function beaconLook(cmd, failsafe, t) {
  if (failsafe) return { color: FAIL_RED, on: ((t * 3) % 1) < 0.5 ? 1 : 0.04 };
  const c = cmd | 0;
  if (c >= 2) { const p = 0.5 + 0.5 * Math.cos(TAU * 2.5 * t); return { color: CMD_COLORS[2], on: 0.45 + 0.55 * p * p }; }
  if (c === 1) { const p = 0.5 + 0.5 * Math.cos(TAU * 1.0 * t); return { color: CMD_COLORS[1], on: 0.5 + 0.5 * p * p * p }; }
  return { color: CMD_COLORS[0], on: 0.85 };
}

const NO_SHIELD_LOOK = { color: '#5b6470', on: 0.03 };

/** PXM model name for a vehicle spec (same rule as registry.vehicleModelName: MODEL_FOR_KIND) */
export function vehicleModelFor(spec) {
  if (spec.model && hasPXM(spec.model)) return spec.model;
  const kind = spec.kind || 'tractor';
  if (kind === 'tractor') return spec.paint === 'orange' && hasPXM('tractor_orange') ? 'tractor_orange' : 'tractor';
  return MODEL_FOR_KIND[kind] || 'tractor';
}

const AXES = { x: X, y: Y, z: Z };
/** tool angle (rad) for a tool node and its frame value 0..1 */
export function toolAngle(extra, value) {
  const lo = +extra.min || 0, hi = extra.max != null ? +extra.max : lo;
  const f = Number.isFinite(value) ? Math.min(1, Math.max(0, value)) : 0;
  return lo + (hi - lo) * f;
}

// materials that are animated per instance (cloned so vehicles do not share their state)
const ANIMATED_MATS = ['beacon_lens', 'uwb_led', 'fan_led', 'led_green'];

function geomRadius(mesh) {
  if (!mesh || !mesh.geometry) return 0;
  const g = mesh.geometry;
  if (!g.boundingBox) g.computeBoundingBox();
  const b = g.boundingBox;
  // wheel axle = model Z, so the X / Y extents are the tyre diameter
  return Math.max(b.max.x - b.min.x, b.max.y - b.min.y) / 2;
}

function firstMesh(obj) {
  if (!obj) return null;
  if (obj.isMesh) return obj;
  let m = null;
  obj.traverse((o) => { if (!m && o.isMesh) m = o; });
  return m;
}

function mats(obj) {
  const out = [];
  if (!obj) return out;
  obj.traverse((o) => {
    if (!o.isMesh) return;
    for (const m of Array.isArray(o.material) ? o.material : [o.material]) if (m && !out.includes(m)) out.push(m);
  });
  return out;
}

export class VehicleActor {
  /**
   * @param {THREE.Object3D} group  actor root (placed by the registry)
   * @param {object} spec  meta.vehicles[i] (+ model, paint: 'green'|'orange'|'#rrggbb', index)
   * @param {object} [opts]  { light: true -> small PointLight at the beacon, halo: false -> no glow
   *                          sprite (default on), shadows: bool }
   */
  constructor(group, spec = {}, opts = {}) {
    this.group = group;
    this.spec = spec;
    this.opts = opts;
    this.kind = spec.kind || 'tractor';
    const name = vehicleModelFor(spec);
    const data = pxmData(name);
    const loadOpts = { uniqueMaterials: ANIMATED_MATS, shadows: opts.shadows !== false };
    if (typeof spec.paint === 'string' && spec.paint.startsWith('#') && data) {
      const pm = data.materials.find((m) => m.name === 'paint');
      if (pm) loadOpts.materials = { paint: { color: spec.paint } };
    }
    this.model = clonePXM(name, loadOpts);
    this.model.name = `${name}-${spec.id ?? spec.index ?? ''}`;
    group.add(this.model);
    const ud = this.model.userData;
    const roles = ud.roles || {};
    this.roles = roles;
    this.markers = ud.markers || {};
    this.isRobot = name === 'robot' || this.kind === 'robot';

    // ---- wheels: radius from the geometry (extra.radius as fallback)
    this.wheels = (roles.wheel || []).map((w) => {
      const gr = geomRadius(firstMesh(w));
      const r = gr > 0.02 ? gr : (w.userData.extra.radius || 0.5);
      const tags = w.userData.role || '';
      const left = /_left\b/.test(tags), front = /front/.test(tags);
      return { obj: w, r, left, front };
    });
    this.steerL = [...(roles.steer_front_left || []), ...(roles.steer_front_l || [])];
    this.steerR = [...(roles.steer_front_right || []), ...(roles.steer_front_r || [])];
    this.steeringWheel = (roles.steering_wheel || [])[0] || null;

    // geometry for the bicycle model, measured from the wheel / steer nodes (model space)
    this.model.updateMatrixWorld(true);
    const p = new THREE.Vector3();
    const wx = (list) => list.map((o) => { o.getWorldPosition(p); return this.model.worldToLocal(p.clone()); });
    const front = wx([...this.steerL, ...this.steerR]);
    const rear = wx(this.wheels.filter((w) => !w.front).map((w) => w.obj));
    const avg = (a, k) => a.reduce((s, v) => s + v[k], 0) / Math.max(1, a.length);
    this.wheelbase = front.length && rear.length ? Math.max(0.3, avg(front, 'x') - avg(rear, 'x')) : (spec.length || 3.5) * 0.53;
    this.frontTrack = front.length >= 2 ? Math.abs(front[0].z - front[front.length - 1].z) : 1.2;
    const rz = rear.map((v) => v.z);
    this.rearTrack = rz.length >= 2 ? Math.max(...rz) - Math.min(...rz) : 1.4;
    this.steer = 0;   // last centre steer angle (rad, + = left)

    // ---- beacon / status light, UWB LEDs, robot fan LED
    this.beacons = (roles.beacon || []).map((b) => ({ obj: b, mats: mats(b).filter((m) => m.emissive) }));
    this.beaconLight = null;
    const bl = (roles.beacon_light || [])[0];
    if (opts.light && bl) {
      this.beaconLight = new THREE.PointLight(0xffaa33, 0, 9, 2);
      this.beaconLight.castShadow = false;
      bl.add(this.beaconLight);
    }
    this.halos = [];
    if (opts.halo !== false) {
      const anchors = this.markers.beacon ? [this.markers.beacon] : (roles.beacon_light || []);
      for (const a of anchors) {
        const sm = new THREE.SpriteMaterial({ map: haloTexture(), color: 0xffffff, transparent: true, depthWrite: false,
          blending: THREE.AdditiveBlending, toneMapped: false, fog: true });
        const sp = new THREE.Sprite(sm);
        sp.name = 'beacon-halo';
        const k = this.isRobot ? 0.35 : 0.75;
        sp.scale.set(k, k, k);
        sp.renderOrder = 5;
        a.add(sp);
        this.halos.push(sp);
      }
    }
    this.rxLedMats = [];
    for (const o of roles.rx_led || []) for (const m of mats(o)) if (m.emissive && !this.rxLedMats.includes(m)) this.rxLedMats.push(m);
    this.fanLedMats = [];
    for (const o of roles.fan_led || []) for (const m of mats(o)) if (m.emissive && !this.fanLedMats.includes(m)) this.fanLedMats.push(m);
    this._ledBase = new THREE.Color('#29e6ff');

    // ---- pendulum (tractor_loader)
    this.pivot = (roles.pendulum_pivot || [])[0] || null;
    this.load = (roles.load || [])[0] || null;
    this.cable = (roles.cable || [])[0] || null;
    this.L0 = this.pivot ? (this.pivot.userData.extra.L || 2.5) : 0;
    this.L = this.L0;
    if (this.load) this.loadAttach = this.load.userData.extra.attach || 0.6;
    // visual clamp of the backward swing (model extra.swing_min, rad); none past -1.5 rad
    const smin = this.pivot && this.pivot.userData.extra.swing_min != null ? +this.pivot.userData.extra.swing_min : -SWING_LIMIT;
    this.swingClamp = smin > -1.5 ? { knee: Math.min(SWING_KNEE, -smin * 0.5), limit: -smin } : null;

    // ---- construction tools (role 'tool'), driven by tool_a / tool_b / tool_c of the frame
    this.tools = (roles.tool || []).map((o) => {
      const ex = o.userData.extra || {};
      return { obj: o, key: String(ex.tool || 'a').toLowerCase(), axis: AXES[String(ex.axis || 'z').toLowerCase()] || Z, extra: ex };
    });

    // ---- robot fan
    this.fan = (roles.fan_rotor || [])[0] || null;

    // ---- fx hooks (model space; x forward, y up, z right)
    const local = (o) => { o.getWorldPosition(p); return this.model.worldToLocal(p.clone()); };
    const ex = this.markers.exhaust || (roles.exhaust || [])[0];
    this.exhaustLocal = ex ? local(ex) : null;
    this.fanLocal = this.markers.mist ? local(this.markers.mist) : null;
    this.rxMarkers = (spec.receivers || [{ x: 0, y: 0 }]).map((r, i) => {
      const names = [`rx_${i}`];
      if (r && r.x !== undefined) names.push(r.x > 0 ? (r.y > 0 ? 'rx_fl' : 'rx_fr') : 'rx_rc');
      names.push('rx');
      for (const n of names) if (this.markers[n]) return this.markers[n];
      return null;
    });
    this.vmax = spec.v_cruise || spec.v_max || (this.isRobot ? 0.6 : 2.5);

    this._odo = 0;
    this._c = new THREE.Color();
    this._c2 = new THREE.Color();
    this._v = new THREE.Vector3();
    this._q = new THREE.Quaternion();
    this.state = { v: 0, cmd: 0, failsafe: 0, cooling: 0, t: 0 };
    // the data's cable length (the crane's 4 m; the loader's 2.5 m = its model, no change)
    if (this.pivot && spec.pendulum && spec.pendulum.L > 0) this.setPendulumLength(spec.pendulum.L);
  }

  update(s, dt = 0, t = 0) {
    const v = s.v || 0;
    if (s.dist !== undefined && s.dist !== null) this._odo = s.dist;
    else if (dt > 0 && dt < 0.5) this._odo += v * dt;
    const dist = this._odo;
    const st = this.state;
    st.v = v; st.cmd = s.cmd | 0; st.failsafe = s.failsafe | 0; st.cooling = s.cooling ? 1 : 0; st.t = t; st.noShield = !!s.noShield;

    // ---- steering (bicycle model + Ackermann); robot = skid steer (no steer nodes)
    let delta = 0;
    if (this.steerL.length || this.steerR.length) {
      const w = s.headingRate || 0;
      const vEff = (v < 0 ? -1 : 1) * Math.max(Math.abs(v), 0.6);
      delta = THREE.MathUtils.clamp(Math.atan((this.wheelbase * w) / vEff), -MAX_STEER, MAX_STEER);
      const tn = Math.tan(delta), L = this.wheelbase, h = this.frontTrack / 2;
      const dl = Math.abs(tn) < 1e-6 ? 0 : Math.atan((L * tn) / (L - h * tn));
      const dr = Math.abs(tn) < 1e-6 ? 0 : Math.atan((L * tn) / (L + h * tn));
      for (const o of this.steerL) rotateFromRest(o, Y, THREE.MathUtils.clamp(dl, -MAX_STEER, MAX_STEER));
      for (const o of this.steerR) rotateFromRest(o, Y, THREE.MathUtils.clamp(dr, -MAX_STEER, MAX_STEER));
    }
    this.steer = delta;
    if (this.steeringWheel) {
      const ex = this.steeringWheel.userData.extra;
      const ax = this._v.fromArray(ex.axis || [0, 1, 0]).normalize();
      const turns = THREE.MathUtils.clamp(delta * (ex.ratio || 12), -2.4 * Math.PI, 2.4 * Math.PI);
      rotateFromRest(this.steeringWheel, ax, turns);
    }

    // ---- wheels: rolling (robot adds skid-steer differential from the heading)
    for (const w of this.wheels) {
      let d = dist;
      if (this.isRobot) d += (w.left ? -1 : 1) * (this.rearTrack / 2) * (s.heading || 0);
      rotateFromRest(w.obj, Z, -d / w.r);
    }

    // ---- beacon / status light
    // no proximity shield (baseline run): the beacon is dark, a green light would read as "safe" (m15)
    const b = st.noShield ? NO_SHIELD_LOOK : beaconLook(st.cmd, st.failsafe, t);
    this._c.set(b.color);
    const peak = BEACON_PEAK[b.color] || 1.8;
    for (const bc of this.beacons) {
      for (const m of bc.mats) {
        m.emissive.copy(this._c);
        m.emissiveIntensity = 0.12 + peak * b.on;
        this._c2.copy(this._c).multiplyScalar(0.3 + 0.35 * b.on);
        m.color.copy(this._c2);
      }
    }
    for (const h of this.halos) { h.material.color.copy(this._c); h.material.opacity = 0.75 * b.on; h.visible = b.on > 0.06; }
    if (this.beaconLight) { this.beaconLight.color.copy(this._c); this.beaconLight.intensity = 2.2 * b.on; }

    // ---- UWB module LEDs: 2 Hz ranging heartbeat; dim when range data is stale
    if (this.rxLedMats.length) {
      const stale = st.failsafe & 1;
      const ph = (t * 2 + (this.spec.index || 0) * 0.17) % 1;
      const on = stale ? 0.15 : (ph < 0.12 ? 1 : 0.28);
      for (const m of this.rxLedMats) { m.emissive.copy(this._ledBase); m.emissiveIntensity = 3.0 * on; }
    }

    // ---- pendulum + load
    if (this.pivot) {
      const sc = this.swingClamp;
      rotateFromRest(this.pivot, Z, sc ? swingVisual(s.swing || 0, sc.knee, sc.limit) : (s.swing || 0));
      if (this.load) rotateFromRest(this.load, Y, 0.06 * Math.sin(0.7 * t) + 0.03 * Math.sin(1.9 * t + 1.0));
    }

    // ---- construction tools: angle = lerp(min, max, tool value) about the node's model axis
    for (const tl of this.tools) {
      const val = tl.key === 'a' ? s.toolA : tl.key === 'b' ? s.toolB : s.toolC;
      rotateFromRest(tl.obj, tl.axis, toolAngle(tl.extra, val));
    }

    // ---- robot fan + LED ring
    if (this.fan) rotateFromRest(this.fan, X, st.cooling ? -TAU * 2.2 * t : 0);
    if (this.fanLedMats.length) {
      const k = st.cooling ? 2.2 + 0.5 * Math.sin(TAU * 0.8 * t) : 0;
      for (const m of this.fanLedMats) { m.emissive.copy(this._ledBase); m.emissiveIntensity = k; }
    }
  }

  /** change the cable length (m): moves the load and stretches the cable mesh */
  setPendulumLength(L) {
    if (!this.pivot || !this.load || !(L > 0.5)) return;
    this.L = L;
    const ud = this.load.userData;
    this.load.position.copy(ud.restPos).add(this._v.set(0, -(L - this.L0), 0));
    if (this.cable) {
      const c = this.cable, cu = c.userData;
      const k = Math.max(0.05, (L - this.loadAttach) / Math.max(0.05, this.L0 - this.loadAttach));
      // the cable mesh hangs from the pivot: scale about the pivot (cable origin = model origin)
      c.scale.set(cu.restScale.x, cu.restScale.y * k, cu.restScale.z);
      c.position.set(cu.restPos.x, cu.restPos.y * k, cu.restPos.z);
    }
  }

  /**
   * Exhaust emitters for the fx layer (world space). Pushes { pos, dir, rate, strength } into out.
   * rate = puffs per second, strength 0..1 (idle 0.25, more with speed, a burst when pulling away).
   */
  exhaust(out = []) {
    if (!this.exhaustLocal) return out;
    const pos = this.model.localToWorld(this.exhaustLocal.clone());
    const dir = new THREE.Vector3(0, 1, 0);
    const sp = Math.min(1, Math.abs(this.state.v) / this.vmax);
    const strength = this.state.cmd >= 2 && sp < 0.05 ? 0.2 : 0.25 + 0.75 * sp;
    out.push({ pos, dir, rate: 6 + 10 * sp, strength });
    return out;
  }

  /** cooling mist emitter (robot): { pos, dir, on } in world space, or null */
  mist(out = {}) {
    if (!this.markers.mist) return null;
    out.pos = this.markers.mist.getWorldPosition(out.pos || new THREE.Vector3());
    out.dir = (out.dir || new THREE.Vector3()).set(1, 0, 0).applyQuaternion(this.model.getWorldQuaternion(this._q));
    out.on = !!this.state.cooling;
    return out;
  }

  /** world position of the receiver with local index i (spec.receivers order) */
  getReceiverWorld(i, out) {
    const m = this.rxMarkers[i];
    if (!m) return false;
    m.getWorldPosition(out);
    return true;
  }

  /** operator eye point (tractors) */
  seatWorld(out) {
    const m = this.markers.cam_seat;
    if (!m) return false;
    m.getWorldPosition(out);
    return true;
  }

  dispose() {
    if (this.beaconLight) this.beaconLight.removeFromParent();
    for (const h of this.halos) { h.material.dispose(); h.removeFromParent(); }
    const seen = new Set();
    this.model.traverse((o) => {
      if (!o.isMesh) return;
      for (const m of Array.isArray(o.material) ? o.material : [o.material]) {
        if (m && ANIMATED_MATS.includes(m.name) && !seen.has(m)) { seen.add(m); m.dispose(); }
      }
    });
    this.model.removeFromParent();
  }
}

/**
 * Anchor pole helper (assets/models/anchor_pole): status LED slow green blink, UWB LED heartbeat.
 * Call every frame with the PXM group; materials are shared by all poles (same phase), which is
 * fine for fixed infrastructure. Pass { ok: false } to show a fault (red status LED).
 */
export function updateAnchorPole(group, t, { ok = true, phase = 0 } = {}) {
  const ud = group.userData || {};
  const roles = ud.roles || {};
  const c = updateAnchorPole._c || (updateAnchorPole._c = new THREE.Color());
  for (const o of roles.led || []) for (const m of mats(o)) {
    if (!m.emissive) continue;
    const on = ((t + phase) % 2) < 0.15 ? 1 : 0.25;
    m.emissive.copy(c.set(ok ? '#20ff6a' : '#ff2a1f'));
    m.emissiveIntensity = 3 * on;
  }
  for (const o of roles.rx_led || []) for (const m of mats(o)) {
    if (!m.emissive) continue;
    m.emissiveIntensity = (((t + phase) * 2) % 1) < 0.12 ? 3 : 0.8;
  }
}
