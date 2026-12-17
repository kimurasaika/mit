// actors/human.js - procedural animation of the skinned field workers (PXM worker_a / worker_b,
// built by blender/build_human.py).
//
//   import { HumanActor } from './actors/human.js';
//   const a = new HumanActor(root, spec);  // root: the empty Group the registry places every frame
//                                          // (or a PXM worker group from loadPXM/clonePXM)
//   a.update(state, dt, t);                // every frame, after the registry placed root
//
// spec  = meta.workers[j] + { model ('worker_a' | 'worker_b'), height (m), tag_side ('left' | 'right') }
// state = { x, y, facing, speed (m/s), fallen, falling, sprinting, alert (armband vibrating, 0..1),
//           alertCmd, lookAt (THREE.Vector3 world point or null), dist (m travelled, from the data),
//           fallT, fall ({t, duration, dir, dist, tag_down} or null), risk (0..4) }
//   all optional except speed; missing dist is integrated from speed.
//
// Everything is procedural and deterministic from the state history:
//   - gait phase advances by distance travelled / stride (walk ~0.77 m steps at 1.3 m/s, run ~1.4 m at
//     3.5 m/s); stance feet follow a heel -> flat -> ball rocker that moves backwards in the body frame at
//     exactly the travel speed, so planted feet do not slide when walking straight; swing feet follow a
//     Hermite path with toe clearance; legs by two-bone IK (knee pole forward), pelvis height clamped by
//     the stance legs' reach (no hyper-extension, no floating);
//   - pelvis yaw / list / bob / sway, thorax counter-rotation, forward lean (more when running), arm
//     swing opposite the legs with elbow flexion, stabilised head, lean into turns (atan(v w / g));
//   - smooth idle / walk / run blend by speed (idle: breathing + slow weight shift);
//   - armband alert: startle, look at the tagged arm (arm raised), then toward lookAt;
//   - fall (state.fall): knees buckle, hips drop, torso pitches forward (or backward) about the toes,
//     lands prone rolled with the tag up (or down when fall.tag_down), arms break the fall; ground
//     contact from the collision spheres in the rig data; the hat comes off and lands beside the head.
// A seek (dt <= 0 or dt > 0.25 s) re-seeds the history from the current state.

import * as THREE from '../../vendor/three.module.min.js';
import { clonePXM } from '../loader.js';

const DEG = Math.PI / 180;
const TAU = Math.PI * 2;
const RISK_LED = ['#22e06a', '#e8e020', '#ff9a1f', '#ff3030', '#9aa4ad'];

const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const lerp = (a, b, f) => a + (b - a) * f;
const S01 = (t) => { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); };
const sstep = (a, b, x) => S01((x - a) / (b - a));
const frac = (x) => x - Math.floor(x);
const wrapPi = (a) => a - TAU * Math.floor((a + Math.PI) / TAU);
function smin(a, b, k) { const h = Math.max(k - Math.abs(a - b), 0) / k; return Math.min(a, b) - h * h * k * 0.25; }
/** smooth curve through keys (cubic Hermite, finite-difference tangents, flat ends) */
function curve(e, ks, vs) {
  const n = ks.length;
  if (e <= ks[0]) return vs[0];
  if (e >= ks[n - 1]) return vs[n - 1];
  let i = 1;
  while (e > ks[i]) i++;
  const k0 = ks[i - 1], k1 = ks[i], h = k1 - k0, u = (e - k0) / h;
  const m = (j) => (j <= 0 || j >= n - 1 ? 0 : ((vs[j + 1] - vs[j - 1]) / (ks[j + 1] - ks[j - 1])) * 0.85);
  const u2 = u * u, u3 = u2 * u;
  return (2 * u3 - 3 * u2 + 1) * vs[i - 1] + (u3 - 2 * u2 + u) * h * m(i - 1) + (-2 * u3 + 3 * u2) * vs[i] + (u3 - u2) * h * m(i);
}
/** deterministic smooth noise in [-1, 1] */
function noise1(x, seed) {
  return 0.6 * Math.sin(x * 1.0 + seed) * Math.sin(x * 0.37 + seed * 2.1) + 0.4 * Math.sin(x * 2.3 + seed * 0.7);
}

const BONES = ['hips', 'spine', 'chest', 'neck', 'head',
  'shoulder.L', 'upperarm.L', 'forearm.L', 'hand.L', 'shoulder.R', 'upperarm.R', 'forearm.R', 'hand.R',
  'thigh.L', 'shin.L', 'foot.L', 'toe.L', 'thigh.R', 'shin.R', 'foot.R', 'toe.R'];
const SIDES = [['L', -1], ['R', 1]]; // model space: +X front, +Y up, +Z = the person's right

// gait shapes (angles in rad, lengths in model metres for a 1.70 m body)
const WALK = { beta: 0.615, c: 0.11, thHS: 16 * DEG, thTO: -48 * DEG, thMid: -6 * DEG, uFF: 0.17, uHO: 0.5,
  lift: 0.075, pw: 0.62, k0: 1.25, k1: 0.25, width: 0.068, toeOut: 6 * DEG };
const RUN = { beta: 0.33, c: 0.15, thHS: 9 * DEG, thTO: -50 * DEG, thMid: -28 * DEG, uFF: 0.25, uHO: 0.32,
  lift: 0.30, pw: 0.45, k0: 0.55, k1: 0.35, width: 0.035, toeOut: 3 * DEG };
const GAIT_KEYS = Object.keys(WALK);

// pose parameters (one flat record, blended between idle / walk / run, then turned into bone rotations)
const PKEYS = ['px', 'py', 'pz', 'pyaw', 'ptilt', 'plist', 'syaw', 'spitch', 'sroll', 'cyaw', 'cpitch', 'croll',
  'hyaw', 'hpitch', 'hroll',
  'Lx', 'Ly', 'Lz', 'Lyaw', 'Lpitch', 'Ltoe', 'Lw', 'Rx', 'Ry', 'Rz', 'Ryaw', 'Rpitch', 'Rtoe', 'Rw',
  'Lhf', 'Lha', 'Lk', 'La', 'Rhf', 'Rha', 'Rk', 'Ra',
  'aLflex', 'aLabd', 'aLyaw', 'aLel', 'aLwr', 'aLpro', 'aLclav', 'aLprot',
  'aRflex', 'aRabd', 'aRyaw', 'aRel', 'aRwr', 'aRpro', 'aRclav', 'aRprot'];
const newParams = () => { const o = {}; for (const k of PKEYS) o[k] = 0; return o; };
function lerpParams(out, a, b, f) { for (const k of PKEYS) out[k] = a[k] + (b[k] - a[k]) * f; return out; }

const _v1 = new THREE.Vector3(), _v2 = new THREE.Vector3(), _v3 = new THREE.Vector3(), _v4 = new THREE.Vector3();
const _q1 = new THREE.Quaternion(), _q2 = new THREE.Quaternion(), _q3 = new THREE.Quaternion();
const _e = new THREE.Euler();
const _m1 = new THREE.Matrix4(), _m2 = new THREE.Matrix4();
const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);
const ONE = new THREE.Vector3(1, 1, 1);

/** out = Ry(yaw) * Rz(pitch) * Rx(roll) */
function qYZX(out, yaw, pitch, roll) { _e.set(roll, yaw, pitch, 'YZX'); return out.setFromEuler(_e); }
function qAxis(out, axis, ang) { return out.setFromAxisAngle(axis, ang); }
/** rotation whose columns are (d x l, d, l) with l = the lateral (hinge) axis orthogonalised against d */
function basisQuat(out, d, lat) {
  _v3.copy(lat).addScaledVector(d, -lat.dot(d));
  if (_v3.lengthSq() < 1e-10) _v3.set(0, 0, 1).addScaledVector(d, -d.z);
  _v3.normalize();
  _v4.crossVectors(d, _v3);
  _m1.makeBasis(_v4, d, _v3);
  return out.setFromRotationMatrix(_m1);
}

class Pose {
  constructor() {
    this.p = new THREE.Vector3();
    this.q = {};
    for (const b of BONES) this.q[b] = new THREE.Quaternion();
    this.pos = {}; // FK head positions (filled by fk())
    for (const b of BONES) this.pos[b] = new THREE.Vector3();
  }
  copy(o) { this.p.copy(o.p); for (const b of BONES) this.q[b].copy(o.q[b]); return this; }
  blend(a, b, f) { this.p.lerpVectors(a.p, b.p, f); for (const n of BONES) this.q[n].slerpQuaternions(a.q[n], b.q[n], f); return this; }
}

export class HumanActor {
  constructor(group, spec = {}) {
    this.group = group;
    this.spec = spec;
    const isPxm = !!(group && group.userData && group.userData.bones && group.userData.pxm);
    this.model = isPxm ? group : clonePXM(spec.model || spec.variant || 'worker_a', { uniqueMaterials: ['armband_led'] });
    if (!isPxm) group.add(this.model);
    const ud = this.model.userData;
    this.b = ud.bones;
    for (const n of BONES) if (!this.b[n]) throw new Error(`HumanActor: model ${ud.pxm && ud.pxm.name} has no bone ${n}`);
    const rigNode = ud.nodes.rig;
    let rig = {};
    try { rig = JSON.parse((rigNode && rigNode.userData.extra && rigNode.userData.extra.rig) || '{}'); } catch (err) { rig = {}; }
    this.rig = rig;
    this.H = rig.height || 1.7; // model body height (model units = metres of the source model)
    this.k = (spec.height || this.H) / this.H; // world scale
    this.model.scale.setScalar(this.k);
    this.seed = ((spec.index || 0) * 1.618 + (spec.id ? String(spec.id).length * 0.37 : 0)) % 6.283;

    // rest skeleton (bone_axes "model": every rest rotation is identity, local axes = model axes)
    this.off = {}; this.parent = {};
    for (const n of BONES) {
      const bone = this.b[n];
      this.off[n] = bone.userData.restPos.clone();
      this.parent[n] = bone.parent && bone.parent.isBone ? bone.parent.name : null;
      bone.quaternion.identity();
    }
    const tail = (n) => new THREE.Vector3().fromArray(this.b[n].userData.tail || [0, -0.1, 0]);
    this.leg = {}; this.arm = {};
    for (const [s] of SIDES) {
      const a0 = tail('thigh.' + s), b0 = tail('shin.' + s);
      const l1 = a0.length(), l2 = b0.length();
      const qa = basisQuat(new THREE.Quaternion(), a0.clone().normalize(), Z).invert();
      const qb = basisQuat(new THREE.Quaternion(), b0.clone().normalize(), Z).invert();
      this.leg[s] = { l1, l2, qa, qb };
      const fd = tail('forearm.' + s).normalize();
      const ud2 = tail('upperarm.' + s).normalize();
      this.arm[s] = { elbowAxis: new THREE.Vector3().crossVectors(fd, X).normalize(), foreDir: fd,
        restAbd: Math.atan2(Math.abs(ud2.z), -ud2.y) };
    }
    // rest joint positions in model space
    const rp = {};
    for (const n of BONES) { const p = this.parent[n]; rp[n] = (p ? rp[p].clone() : new THREE.Vector3()).add(this.off[n]); }
    this.restPos = rp;
    this.hipsY = rp.hips.y;
    const ankL = rp['foot.L'];
    this.ankleY = ankL.y;
    this.hx = ankL.x - (rig.heel_x ?? -0.092);
    this.bx = (rig.ball_x ?? 0.142) - ankL.x;
    this.ankleZ = Math.abs(ankL.z);
    this.proxies = (rig.proxies || []).filter((p) => this.b[p[0]]).map((p) => ({ bone: p[0], off: new THREE.Vector3().fromArray(p[1]), r: p[2] }));

    // armband side: the model carries it on the left upper arm; mirror to the right when asked
    this.tagSide = (spec.tag_side || 'left') === 'right' ? 'R' : 'L';
    this.tagSign = this.tagSide === 'L' ? -1 : 1;
    if (this.tagSide === 'R') this._mirrorArmband();
    this.leds = (ud.roles && ud.roles.armband_led) || [];
    this.tag = ud.markers && ud.markers.tag;
    this.headTop = ud.markers && ud.markers.head_top;
    this.hat = (ud.roles && ud.roles.hat && ud.roles.hat[0]) || null;
    if (this.hat) {
      const g = this.hat.geometry;
      if (g && !g.boundingBox) g.computeBoundingBox();
      this.hatMinY = g && g.boundingBox ? g.boundingBox.min.y : -0.02;
      this.hatRest = new THREE.Matrix4().compose(this.hat.userData.restPos, this.hat.userData.restQuat, this.hat.userData.restScale);
    }
    this._c = new THREE.Color();

    this.poseLoco = new Pose(); this.poseFall = new Pose(); this.pose = new Pose(); this.poseTmp = new Pose();
    this.prmIdle = newParams(); this.prmGait = newParams(); this.prm = newParams(); this.prmFall = newParams();
    this.G = {};
    this._look = new THREE.Vector3();
    this._hatCache = null;
    this.reset();
  }

  /** forget the history (the next update re-seeds from its state) */
  reset() {
    this._init = false;
    this.phase = 0; this.vs = 0; this.acc = 0; this.omega = 0;
    this.lastDist = 0; this.lastFacing = 0; this.lastV = 0;
    this.alertAge = 99; this.alertOffAge = 99; this.alertW = 0; this.lookW = 0;
  }

  /** stride (two steps) in model metres for world speed v (m/s) */
  strideAt(v) {
    const vr = (v / this.k) * (1.7 / this.H);
    const wr = sstep(1.9, 2.6, v);
    const sw = 0.435 * this.H * Math.pow(Math.max(vr, 0.45) / 1.3, 0.42);
    const sr = 0.84 * this.H * Math.pow(Math.max(vr, 1.9) / 3.5, 0.6);
    return 2 * lerp(sw, sr, wr);
  }

  // ------------------------------------------------------------------------------------- update

  update(s, dt, t) {
    this.advance(s, dt);
    const fallActive = this._fallTau(s, t) >= 0;
    const lw = fallActive ? 0 : this.lookW;
    // locomotion parameters
    this._idleParams(this.prmIdle, t);
    const v = this.vs;
    const a = sstep(0.04, 0.45, v);
    if (a > 0) {
      this._gaitParams(this.prmGait, this.phase, Math.max(v, 0.45));
      lerpParams(this.prm, this.prmIdle, this.prmGait, a);
    } else lerpParams(this.prm, this.prmIdle, this.prmIdle, 0);
    this._turnLean(this.prm, v, a);
    this._alertOverlay(this.prm, s, lw);
    this._buildPose(this.prm, false, this.poseLoco);

    let out = this.poseLoco;
    let tau = -1;
    if (fallActive) {
      tau = this._fallTau(s, t);
      this._fallPose(s, tau, this.poseFall);
      out = this.pose.blend(this.poseLoco, this.poseFall, S01(tau / 0.14));
    }
    this._apply(out);
    this._updateHat(s, tau, out);
    this._updateLed(s, t);
  }

  /** advance the history (gait phase, smoothed speed, alert timers) without posing */
  advance(s, dt) {
    const speed = Math.max(0, s.speed || 0);
    const seek = !this._init || !(dt > 0) || dt > 0.25;
    const dist = Number.isFinite(s.dist) ? s.dist : this.lastDist + (seek ? 0 : speed * dt);
    const falling = !!(s.fallen || s.falling);
    const vIn = falling ? 0 : speed;
    if (seek) {
      this.vs = vIn; this.acc = 0; this.omega = 0;
      this.phase = frac((dist / this.k) / this.strideAt(Math.max(vIn, 0.45)));
      const al = s.alert || 0;
      this.alertAge = al > 0 ? 9 : 99; this.alertOffAge = 99; this.alertW = al > 0 ? 1 : 0;
      this.lookW = al > 0 ? 1 : 0;
      this._init = true;
    } else {
      const fv = 1 - Math.exp(-dt / 0.22);
      const v0 = this.vs;
      this.vs += (vIn - this.vs) * fv;
      this.acc += ((this.vs - v0) / dt - this.acc) * (1 - Math.exp(-dt / 0.3));
      const df = wrapPi((s.facing || 0) - this.lastFacing);
      this.omega += (clamp(df / dt, -4, 4) - this.omega) * (1 - Math.exp(-dt / 0.25));
      const dd = dist - this.lastDist;
      if (dd > 0 && dd < 2) this.phase = frac(this.phase + (dd / this.k) / this.strideAt(Math.max(this.vs, 0.45)));
      const al = (s.alert || 0) > 0;
      if (al) { this.alertAge = this.alertAge > 50 ? 0 : this.alertAge + dt; this.alertOffAge = 0; }
      else { if (this.alertAge < 50) this.alertOffAge = 0; this.alertAge = 99; this.alertOffAge += dt; }
      this.alertW += ((al ? 1 : 0) - this.alertW) * (1 - Math.exp(-dt / (al ? 0.06 : 0.45)));
      this.lookW += ((al ? 1 : 0) - this.lookW) * (1 - Math.exp(-dt / (al ? 0.25 : 0.6)));
    }
    this.lastDist = dist; this.lastFacing = s.facing || 0; this.lastV = speed;
  }

  // ------------------------------------------------------------------------------- parameters

  _idleParams(o, t) {
    for (const k of PKEYS) o[k] = 0;
    const sd = this.seed;
    const shift = noise1(t * 0.55, sd);            // slow weight shift
    const br = Math.sin(t * TAU / 4.2 + sd);       // breathing
    o.px = 0.004;
    o.py = this.hipsY - 0.012 + 0.002 * br;
    o.pz = 0.016 * shift;
    o.plist = -1.6 * DEG * shift;
    o.pyaw = 1.5 * DEG * noise1(t * 0.3, sd + 2);
    o.ptilt = -2 * DEG;
    o.sroll = 1.0 * DEG * shift; o.croll = 0.6 * DEG * shift;
    o.spitch = 0.5 * DEG; o.cpitch = 0.9 * DEG * br;
    o.syaw = -0.6 * o.pyaw;
    o.hyaw = 7 * DEG * noise1(t * 0.21, sd + 5); o.hpitch = -4 * DEG + 2 * DEG * noise1(t * 0.17, sd + 1);
    o.hroll = 0.8 * DEG * shift;
    const az = this.ankleZ + 0.012;
    o.Lx = this.restPos['foot.L'].x + 0.035; o.Ly = this.ankleY; o.Lz = -az; o.Lyaw = 7 * DEG; o.Lw = 1;
    o.Rx = this.restPos['foot.R'].x - 0.035; o.Ry = this.ankleY; o.Rz = az; o.Ryaw = -7 * DEG; o.Rw = 1;
    for (const s of ['L', 'R']) {
      o[`a${s}flex`] = 4 * DEG + 1.2 * DEG * br;
      o[`a${s}abd`] = 8 * DEG;
      o[`a${s}el`] = 14 * DEG;
      o[`a${s}wr`] = 8 * DEG;
      o[`a${s}clav`] = 0.9 * DEG * br;
    }
  }

  _gaitParams(o, phase, v) {
    const G = this.G;
    const wr = sstep(1.9, 2.6, v);
    for (const k of GAIT_KEYS) G[k] = lerp(WALK[k], RUN[k], wr);
    const L = this.strideAt(v);
    G.L = L;
    const hs = this.H / 1.7;
    const vw = clamp(v / 1.3, 0.35, 1.4); // walking amplitude by speed
    G.lift *= hs * lerp(Math.pow(vw, 0.5), 1, wr);
    const sprint = this.spec && this.lastV > 3.0 ? 1 : 0;
    for (const k of PKEYS) o[k] = 0;
    // legs
    for (const [s, sz] of SIDES) {
      const psi = frac(phase + (s === 'R' ? 0.5 : 0));
      const f = this._leg(psi, G);
      o[s + 'x'] = f.x; o[s + 'y'] = f.y; o[s + 'pitch'] = f.th; o[s + 'toe'] = f.toe; o[s + 'w'] = f.w;
      o[s + 'z'] = sz * G.width * hs; o[s + 'yaw'] = -sz * G.toeOut;
    }
    const psiL = phase, b2 = G.beta / 2;
    // pelvis
    const bobW = 0.011 * vw * Math.cos(TAU * 2 * (psiL - b2));
    const bobR = -0.028 * Math.cos(TAU * 2 * (psiL - b2 - 0.03));
    o.py = this.hipsY + lerp(-0.010 * vw + bobW, -0.050 + bobR, wr) * hs;
    o.px = lerp(0.0, 0.02, wr) * hs;
    o.pz = -lerp(0.020 * vw, 0.008, wr) * hs * Math.cos(TAU * (psiL - b2));
    o.pyaw = -lerp(4.5 * vw, 7, wr) * DEG * Math.cos(TAU * psiL);
    o.plist = lerp(4.0 * vw, 4.5, wr) * DEG * Math.cos(TAU * (psiL - 0.17));
    const lean = lerp(3.5, 10, wr) * DEG + sprint * 3 * DEG + clamp(this.acc / 9.81, -0.08, 0.25) * 0.7;
    o.ptilt = -lerp(4, 8, wr) * DEG;
    // thorax counter-rotation (world yaw) and lean, list compensated
    const thor = lerp(4.5 * vw, 11, wr) * DEG * Math.cos(TAU * (psiL + 0.02));
    o.syaw = (thor - o.pyaw) * 0.45; o.cyaw = (thor - o.pyaw) * 0.55;
    o.spitch = -lean * 0.45 - o.ptilt * 0.5; o.cpitch = -lean * 0.45 - o.ptilt * 0.5;
    o.sroll = -o.plist * 0.75; o.croll = -o.plist * 0.25;
    o.hyaw = -thor * 0.15; o.hpitch = lerp(-5, 2, wr) * DEG; o.hroll = 0;
    // arms opposite the legs
    const A = lerp(17 * vw, 40, wr) * DEG;
    for (const [s] of SIDES) {
      const psi = frac(phase + (s === 'R' ? 0.5 : 0) - 0.04);
      const c = -Math.cos(TAU * psi); // +1 arm forward
      o[`a${s}flex`] = lerp(3, 6, wr) * DEG + A * c;
      o[`a${s}abd`] = lerp(9, 14, wr) * DEG;
      o[`a${s}yaw`] = lerp(0, 9, wr) * DEG * (0.6 + 0.4 * c);
      o[`a${s}el`] = lerp(13 + 24 * vw * (0.5 + 0.5 * c), 82 + 16 * c, wr) * DEG;
      o[`a${s}wr`] = lerp(6, 12, wr) * DEG;
      o[`a${s}clav`] = lerp(0, 3, wr) * DEG;
      o[`a${s}prot`] = lerp(1, 3, wr) * DEG * c;
    }
  }

  /** one leg at its phase psi (0 = heel strike): ankle target (x, y), foot pitch, toe flex, reach weight */
  _leg(psi, G) {
    const sL = G.beta * G.L;
    const xHS = sL * (0.5 - G.c) + this.restPos['foot.L'].x;
    if (psi < G.beta) {
      const u = psi / G.beta;
      const r = this._stance(u, xHS - psi * G.L, G);
      r.w = 1;
      return r;
    }
    const sw = (psi - G.beta) / (1 - G.beta);
    const A = this._stance(1, xHS - sL, G), ax = A.x, ay = A.y;
    const B = this._stance(0, xHS, G), bxx = B.x, by = B.y;
    const d = bxx - ax;
    const s2 = sw * sw, s3 = s2 * sw;
    const g = (sw - 2 * s2 + s3) * G.k0 + (3 * s2 - 2 * s3) + (s3 - s2) * G.k1;
    const lift = Math.pow(Math.sin(Math.PI * Math.pow(sw, G.pw)), 2) * G.lift;
    const sm = 0.5;
    const th = sw < sm ? lerp(G.thTO, G.thMid, S01(sw / sm)) : lerp(G.thMid, G.thHS, S01((sw - sm) / (1 - sm)));
    return { x: ax + d * g, y: ay + (by - ay) * sw + lift, th, toe: -G.thTO * (1 - S01(sw / 0.3)),
      w: sw < 0.5 ? 1 - S01(sw / 0.3) : S01((sw - 0.6) / 0.3) };
  }

  /** stance foot: flat-foot ankle reference xF, heel rocker -> flat -> ball rocker */
  _stance(u, xF, G) {
    let th;
    if (u < G.uFF) th = G.thHS * (1 - S01(u / G.uFF));
    else if (u < G.uHO) th = 0;
    else th = G.thTO * Math.pow((u - G.uHO) / (1 - G.uHO), 1.6);
    const ay = this.ankleY, c = Math.cos(th), sn = Math.sin(th);
    if (th >= 0) {
      const xh = xF - this.hx;
      return { x: xh + this.hx * c - ay * sn, y: this.hx * sn + ay * c, th, toe: 0 };
    }
    const xb = xF + this.bx;
    return { x: xb - this.bx * c - ay * sn, y: -this.bx * sn + ay * c, th, toe: -th };
  }

  _turnLean(o, v, a) {
    const lean = clamp(Math.atan((v * this.omega) / 9.81), -0.3, 0.3) * a; // + = turning left
    if (Math.abs(lean) < 1e-4) return;
    o.pz += -Math.tan(lean) * 0.55 * (o.py - 0.1);
    o.plist += -lean * 0.6; o.sroll += -lean * 0.2; o.croll += -lean * 0.2;
    o.hroll += lean * 0.6;
    o.pyaw += lean * 0.3; // shoulders lead the turn
  }

  /** armband alert: startle, look at the tagged arm, then toward lookAt */
  _alertOverlay(o, s, lookW) {
    const ta = this.alertAge, w = this.alertW;
    const T = this.tagSide, O = T === 'L' ? 'R' : 'L', tz = this.tagSign;
    const run = sstep(1.9, 2.6, this.vs);
    if (w > 0.001 && ta < 50) {
      // startle (0 .. 0.35 s)
      const st = ta < 0.35 ? Math.sin(Math.PI * clamp(ta / 0.35, 0, 1)) * S01(ta / 0.05) : 0;
      o.aLclav += 7 * DEG * st; o.aRclav += 7 * DEG * st;
      o.aLel += 18 * DEG * st; o.aRel += 18 * DEG * st;
      o.aLabd += 6 * DEG * st; o.aRabd += 6 * DEG * st;
      o.py -= 0.018 * st * (1 - run); o.hpitch += 5 * DEG * st; o.cpitch += 3 * DEG * st;
      // look at the armband (0.12 .. 1.1 s)
      const la = sstep(0.1, 0.32, ta) * (1 - sstep(0.8, 1.15, ta)) * (1 - run) * w;
      if (la > 0) {
        o.hyaw += -tz * 48 * DEG * la; o.hpitch += -34 * DEG * la; o.hroll += -tz * 6 * DEG * la;
        o.cyaw += -tz * 12 * DEG * la; o.syaw += -tz * 5 * DEG * la;
        o[`a${T}flex`] = lerp(o[`a${T}flex`], 38 * DEG, la);
        o[`a${T}abd`] = lerp(o[`a${T}abd`], 26 * DEG, la);
        o[`a${T}el`] = lerp(o[`a${T}el`], 72 * DEG, la);
        o[`a${T}yaw`] = lerp(o[`a${T}yaw`], 8 * DEG, la);
        o[`a${O}flex`] = lerp(o[`a${O}flex`], 52 * DEG, la * 0.9);
        o[`a${O}abd`] = lerp(o[`a${O}abd`], 10 * DEG, la * 0.9);
        o[`a${O}yaw`] = lerp(o[`a${O}yaw`], 42 * DEG, la * 0.9);
        o[`a${O}el`] = lerp(o[`a${O}el`], 98 * DEG, la * 0.9);
      }
    }
    // then toward the machine (lookAt), held while alerted, released slowly
    const lm = lookW * (this.alertAge < 50 ? sstep(0.7, 1.1, this.alertAge) : 1);
    if (lm > 0.001 && s.lookAt) {
      this.model.updateWorldMatrix(true, false);
      const p = this.model.worldToLocal(this._look.copy(s.lookAt));
      const hx = p.x - 0.02, hz = p.z, hy = p.y - this.restPos.head.y;
      let yaw = Math.atan2(-hz, hx);
      const pitch = clamp(Math.atan2(hy, Math.hypot(hx, hz)), -0.5, 0.35);
      const lim = lerp(95, 60, run) * DEG;
      yaw = clamp(yaw, -lim, lim);
      const wy = lm * lerp(1, 0.55, run);
      o.hyaw += yaw * 0.45 * wy; o.cyaw += yaw * 0.22 * wy; o.syaw += yaw * 0.12 * wy; o.pyaw += yaw * 0.06 * wy;
      o.hpitch += pitch * 0.7 * wy;
    }
  }

  // --------------------------------------------------------------------------------- pose build

  /** params -> world (model-space) bone rotations. fk: legs by joint angles (falls) instead of IK */
  _buildPose(o, fk, P) {
    const q = P.q;
    qYZX(q.hips, o.pyaw, o.ptilt, o.plist);
    P.p.set(o.px, o.py, o.pz);
    qYZX(_q1, o.syaw, o.spitch, o.sroll); q.spine.multiplyQuaternions(q.hips, _q1);
    qYZX(_q1, o.cyaw, o.cpitch, o.croll); q.chest.multiplyQuaternions(q.spine, _q1);
    qYZX(q.head, o.hyaw, o.hpitch, o.hroll);
    if (fk) q.head.premultiply(q.chest); // falls: head relative to the chest
    q.neck.slerpQuaternions(q.chest, q.head, 0.5);
    // arms
    for (const [s, sz] of SIDES) {
      const A = this.arm[s];
      qYZX(_q1, sz * o[`a${s}prot`], 0, -sz * o[`a${s}clav`]);
      q['shoulder.' + s].multiplyQuaternions(q.chest, _q1);
      const qu = q['upperarm.' + s];
      qAxis(_q1, X, -sz * (o[`a${s}abd`] - A.restAbd));
      qAxis(_q2, Z, o[`a${s}flex`]);
      qAxis(_q3, Y, sz * o[`a${s}yaw`]);
      qu.copy(q.chest).multiply(_q3).multiply(_q2).multiply(_q1);
      const qf = q['forearm.' + s];
      qAxis(_q1, A.elbowAxis, o[`a${s}el`]);
      qAxis(_q2, A.foreDir, -sz * (o[`a${s}pro`] || 0));
      qf.copy(qu).multiply(_q1).multiply(_q2);
      qAxis(_q1, A.elbowAxis, o[`a${s}wr`]);
      q['hand.' + s].copy(qf).multiply(_q1);
    }
    // legs
    if (fk) {
      for (const [s, sz] of SIDES) {
        qYZX(_q1, 0, o[s + 'hf'], -sz * o[s + 'ha']);
        q['thigh.' + s].multiplyQuaternions(q.hips, _q1);
        qAxis(_q1, Z, -o[s + 'k']); q['shin.' + s].multiplyQuaternions(q['thigh.' + s], _q1);
        qAxis(_q1, Z, o[s + 'a']); q['foot.' + s].multiplyQuaternions(q['shin.' + s], _q1);
        qAxis(_q1, Z, o[s + 'toe']); q['toe.' + s].multiplyQuaternions(q['foot.' + s], _q1);
      }
      return P;
    }
    // IK: pelvis height limited by the stance legs' reach
    let py = P.p.y;
    for (const [s] of SIDES) {
      const w = o[s + 'w'];
      if (w <= 0.001) continue;
      const L = this.leg[s];
      _v1.copy(this.off['thigh.' + s]).applyQuaternion(q.hips).add(P.p); // hip joint
      const dx = o[s + 'x'] - _v1.x, dz = o[s + 'z'] - _v1.z;
      const R = (L.l1 + L.l2) * 0.9975;
      const h2 = R * R - dx * dx - dz * dz;
      const lim = (h2 > 0 ? o[s + 'y'] + Math.sqrt(h2) : o[s + 'y']) - (_v1.y - P.p.y) + (1 - w) * 0.25;
      py = smin(py, lim, 0.03);
    }
    P.p.y = py;
    for (const [s] of SIDES) {
      const L = this.leg[s];
      const hip = _v1.copy(this.off['thigh.' + s]).applyQuaternion(q.hips).add(P.p);
      const ank = _v2.set(o[s + 'x'], o[s + 'y'], o[s + 'z']);
      const yaw = o[s + 'yaw'];
      const pole = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw));
      this._ik(hip, ank, pole, q['thigh.' + s], q['shin.' + s], L);
      qYZX(q['foot.' + s], yaw, o[s + 'pitch'], 0);
      qAxis(_q1, Z, o[s + 'toe']); q['toe.' + s].multiplyQuaternions(q['foot.' + s], _q1);
    }
    return P;
  }

  _ik(hip, ank, pole, qThigh, qShin, L) {
    const u = new THREE.Vector3().subVectors(ank, hip);
    let D = u.length();
    if (D < 1e-6) { u.set(0, -1, 0); D = 1e-6; } else u.divideScalar(D);
    D = clamp(D, Math.abs(L.l1 - L.l2) + 1e-4, (L.l1 + L.l2) * 0.9995);
    const x = (L.l1 * L.l1 - L.l2 * L.l2 + D * D) / (2 * D);
    const h = Math.sqrt(Math.max(0, L.l1 * L.l1 - x * x));
    const w = pole.clone().addScaledVector(u, -pole.dot(u));
    if (w.lengthSq() < 1e-10) w.set(1, 0, 0).addScaledVector(u, -u.x);
    w.normalize();
    const knee = hip.clone().addScaledVector(u, x).addScaledVector(w, h);
    const dT = knee.clone().sub(hip).normalize();
    const dS = hip.clone().addScaledVector(u, D).sub(knee).normalize();
    const lat = new THREE.Vector3().crossVectors(u, w).normalize(); // knee hinge axis (~ +Z)
    basisQuat(qThigh, dT, lat).multiply(L.qa);
    basisQuat(qShin, dS, lat).multiply(L.qb);
  }

  /** FK head positions of a pose (model space) */
  _fk(P) {
    for (const n of BONES) {
      const p = this.parent[n];
      if (!p) P.pos[n].copy(P.p);
      else P.pos[n].copy(this.off[n]).applyQuaternion(P.q[p]).add(P.pos[p]);
    }
  }

  // -------------------------------------------------------------------------------------- fall

  _fallTau(s, t) {
    const f = s.fall;
    if (f && Number.isFinite(f.t) && Number.isFinite(t)) {
      if (t >= f.t) return t - f.t;
      if (!s.fallen && !s.falling) return -1;
    }
    if (s.fallen || s.falling) return clamp(s.fallT ?? 1, 0, 1) * ((f && f.duration) || 0.8) + (s.fallen && !s.falling ? 1 : 0);
    return -1;
  }

  /** body-frame joint angles of the crumple at progress e (0..1+) */
  _fallParams(o, e, back, rollUpSign) {
    for (const k of PKEYS) o[k] = 0;
    const K = [0, 0.18, 0.4, 0.62, 0.8, 1.0];
    o.py = this.hipsY;
    if (!back) {
      // 3-phase collapse (M8): knees buckle first (0-0.35), the trunk tips forward and to the side
      // (0.35-0.65), then it settles into a recovery-like pose: lower leg long, upper leg bent
      const knee = curve(e, K, [0, 58, 88, 80, 55, 40]) * DEG;
      const hipF = curve(e, K, [0, 32, 58, 60, 44, 30]) * DEG;
      o.Lk = knee; o.Rk = knee; o.Lhf = hipF; o.Rhf = hipF;
      const ank = curve(e, K, [0, 14, 22, 10, 0, -8]) * DEG;
      o.La = ank; o.Ra = ank;
      // the trunk stays curled when it lands (no plank, m2)
      o.spitch = -curve(e, K, [0, 10, 22, 20, 16, 15]) * DEG; o.cpitch = -curve(e, K, [0, 6, 14, 12, 10, 10]) * DEG;
      o.hpitch = curve(e, K, [0, -4, 0, 6, 10, 12]) * DEG;
    } else {
      const knee = curve(e, K, [0, 60, 88, 60, 30, 24]) * DEG;
      const hipF = curve(e, K, [0, 40, 70, 55, 22, 18]) * DEG;
      o.Lk = knee; o.Rk = knee * 0.8; o.Lhf = hipF; o.Rhf = hipF * 0.8;
      const ank = curve(e, K, [0, 15, 18, 5, -10, -20]) * DEG;
      o.La = ank; o.Ra = ank;
      o.spitch = -curve(e, K, [0, 10, 18, 8, 0, 0]) * DEG; o.cpitch = -curve(e, K, [0, 8, 14, 4, 0, 0]) * DEG;
      o.hpitch = -curve(e, K, [0, 15, 25, 30, 10, 0]) * DEG;
    }
    // the side that ends up (u) / down (d)
    const U = rollUpSign < 0 ? 'L' : 'R', Dn = U === 'L' ? 'R' : 'L';
    if (!back) {
      // arms: hands go forward and down to brace, then rest low: no arm above the head
      // the body ends on its side (rigid roll below), so flexion moves the limbs along the ground:
      // lower arm forward on the ground, upper arm bent with the hand in front of the chest
      o[`a${Dn}flex`] = curve(e, K, [4, 25, 50, 75, 88, 90]) * DEG;
      o[`a${Dn}abd`] = curve(e, K, [8, 12, 16, 14, 10, 8]) * DEG;
      o[`a${Dn}el`] = curve(e, K, [14, 30, 40, 35, 30, 28]) * DEG;
      o[`a${U}flex`] = curve(e, K, [4, 20, 40, 55, 62, 64]) * DEG;
      o[`a${U}abd`] = curve(e, K, [8, 10, 8, 0, -8, -12]) * DEG;
      o[`a${U}el`] = curve(e, K, [14, 30, 50, 70, 85, 90]) * DEG;
      o.hyaw = 0;
      // the upper leg stays bent and forward (recovery-like), the lower one straightens
      // (both stay a little bent: a limp body, not a plank, m2)
      o[U + 'k'] = curve(e, K, [0, 58, 88, 90, 94, 96]) * DEG;
      o[U + 'hf'] = curve(e, K, [0, 32, 58, 66, 76, 82]) * DEG;
      o[U + 'ha'] = curve(e, K, [0, 0, 0, -4, -10, -14]) * DEG;
      o[Dn + 'k'] = curve(e, K, [0, 58, 88, 64, 38, 30]) * DEG;
      o[Dn + 'hf'] = curve(e, K, [0, 32, 58, 44, 26, 20]) * DEG;
    } else {
      for (const s of ['L', 'R']) {
        o[`a${s}flex`] = curve(e, K, [4, -20, 20, 60, 70, 74]) * DEG;
        o[`a${s}abd`] = curve(e, K, [8, 30, 45, 50, 55, 58]) * DEG;
        o[`a${s}el`] = curve(e, K, [14, 20, 30, 40, 50, 55]) * DEG;
      }
      o.hyaw = rollUpSign * curve(e, K, [0, 0, 0, 10, 25, 30]) * DEG;
    }
    for (const s of ['L', 'R']) { o[`a${s}wr`] = 10 * DEG; o[s + 'toe'] = 0; }
  }

  _fallPose(s, tau, P) {
    const f = s.fall || {};
    const dur = f.duration || 0.8;
    const e = clamp(tau / dur, 0, 1);
    const facing = s.facing || 0;
    const rel = wrapPi((Number.isFinite(f.dir) ? f.dir : facing) - facing);
    const back = Math.abs(rel) > 115 * DEG;
    const tagUp = !f.tag_down;
    // roll so that the tag arm ends up (or down): left arm up = positive roll when prone
    const rollUpSign = (this.tagSign < 0) === tagUp ? -1 : 1; // -1: left side up
    this._fallParams(this.prmFall, e, back, rollUpSign);
    this._buildPose(this.prmFall, true, P);
    this._fk(P);
    // feet on the ground, ankles at the anchor
    let minY = Infinity;
    for (const pr of this.proxies) {
      if (!/^(foot|toe)/.test(pr.bone)) continue;
      _v1.copy(pr.off).applyQuaternion(P.q[pr.bone]).add(P.pos[pr.bone]);
      minY = Math.min(minY, _v1.y - pr.r);
    }
    if (Number.isFinite(minY)) P.p.y -= minY;
    P.p.x -= (P.pos['foot.L'].x + P.pos['foot.R'].x) * 0.5 - this.restPos['foot.L'].x;
    // rigid part: turn into the fall, pitch about the toes (or heels), roll onto the side
    const K = [0, 0.18, 0.4, 0.62, 0.8, 1.0];
    // forward: almost no tip while the knees buckle, then tip and roll onto the side
    const theta = curve(e, K, back ? [0, 5, 26, 62, 88, 90] : [0, 3, 12, 52, 84, 90]) * DEG;
    // the roll leads the tip, so bent knees swing sideways along the ground and never kick up
    const roll = back ? curve(e, K, [0, 0, 4, 12, 22, 26]) * DEG * 0.8 : curve(e, K, [0, 0, 20, 60, 85, 90]) * DEG;
    const yawB = (back ? wrapPi(rel - Math.PI) : rel) * S01(e / 0.55);
    const pivot = new THREE.Vector3(back ? -0.1 : 0.2, 0, 0);
    // rotation R = Ry(yawB) * Rz(-/+theta) * Ry(roll * side)
    qAxis(_q1, Y, yawB);
    qAxis(_q2, Z, back ? theta : -theta);
    qAxis(_q3, Y, back ? rollUpSign * roll : -rollUpSign * roll);
    const qPitch = _q2.clone(), qYaw = _q1.clone(), qRoll = _q3.clone();
    const qR = qYaw.clone().multiply(qPitch).multiply(qRoll);
    const tf = (p) => p.applyQuaternion(qRoll).sub(pivot).applyQuaternion(qPitch).add(pivot).applyQuaternion(qYaw);
    tf(P.p);
    for (const n of BONES) P.q[n].premultiply(qR);
    // anchor: the sim moves the worker point along the fall direction; keep the feet where they stood
    const D = (f.dist || 0) / this.k * S01(e * 1.1);
    P.p.x -= Math.cos(rel) * D; P.p.z += Math.sin(rel) * D;
    // ground contact from the collision spheres: no penetration, and settle onto the ground at the end
    this._fk(P);
    let m = Infinity;
    const armsToo = e > 0.68;
    for (const pr of this.proxies) {
      if (!armsToo && /^(hand|forearm)/.test(pr.bone)) continue; // bracing hands may touch first
      _v1.copy(pr.off).applyQuaternion(P.q[pr.bone]).add(P.pos[pr.bone]);
      m = Math.min(m, _v1.y - pr.r);
    }
    if (Number.isFinite(m)) {
      const settle = sstep(0.7, 0.92, e);
      const lift = m < 0 ? -m : -m * settle;
      P.p.y += lift;
    }
    return P;
  }

  // ------------------------------------------------------------------------------------- apply

  _apply(P) {
    const b = this.b;
    b.hips.position.copy(P.p);
    for (const n of BONES) {
      const p = this.parent[n];
      if (!p) b[n].quaternion.copy(P.q[n]);
      else b[n].quaternion.copy(_q1.copy(P.q[p]).invert().multiply(P.q[n]));
    }
  }

  _updateHat(s, tau, P) {
    const hat = this.hat;
    if (!hat) return;
    const f = s.fall || {};
    const dur = f.duration || 0.8;
    const tOff = 0.5 * dur;
    if (!(tau >= tOff)) {
      if (this._hatOff) { hat.position.copy(hat.userData.restPos); hat.quaternion.copy(hat.userData.restQuat); hat.scale.copy(hat.userData.restScale); this._hatOff = false; }
      return;
    }
    const key = `${f.t}|${f.dir}|${s.facing}|${f.tag_down}`;
    let c = this._hatCache;
    if (!c || c.key !== key) {
      // detach transform (attached to the head at tOff) and landing transform (on the ground)
      const Pt = this._fallPose(s, tOff, this.poseTmp); this._fk(Pt);
      const M0 = new THREE.Matrix4().compose(Pt.pos.head, Pt.q.head, ONE).multiply(this.hatRest);
      const Pe = this._fallPose(s, dur * 1.2, this.poseTmp); this._fk(Pe);
      const facing = s.facing || 0;
      const rel = wrapPi((Number.isFinite(f.dir) ? f.dir : facing) - facing);
      const hp = Pe.pos.head.clone().add(new THREE.Vector3(Math.cos(rel), 0, -Math.sin(rel)).multiplyScalar(0.34));
      hp.add(new THREE.Vector3(-Math.sin(rel), 0, -Math.cos(rel)).multiplyScalar(0.16 * this.tagSign));
      const qL = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.22, rel + 1.1, -0.12, 'YXZ'));
      hp.y = -this.hatMinY * 0.97;
      const p0 = new THREE.Vector3(), q0 = new THREE.Quaternion(), s0 = new THREE.Vector3();
      M0.decompose(p0, q0, s0);
      c = this._hatCache = { key, p0, q0, p1: hp, q1: qL };
    }
    const u = clamp((tau - tOff) / 0.55, 0, 1);
    const ue = 1 - (1 - u) * (1 - u);
    _v1.lerpVectors(c.p0, c.p1, ue);
    _v1.y = lerp(c.p0.y, c.p1.y, u * u) + 0.12 * Math.sin(Math.PI * u) * (1 - u);
    _q1.slerpQuaternions(c.q0, c.q1, S01(u));
    // to the head's local frame
    this._fk(P);
    _m1.compose(P.pos.head, P.q.head, ONE).invert();
    _m2.compose(_v1, _q1, ONE).premultiply(_m1);
    _m2.decompose(hat.position, hat.quaternion, _v2);
    hat.scale.copy(hat.userData.restScale);
    this._hatOff = true;
  }

  _updateLed(s, t) {
    if (!this.leds.length) return;
    this._c.set(RISK_LED[s.risk ?? 0] || RISK_LED[0]);
    const al = (s.alert || 0) > 0;
    const blink = al ? (frac(t * 6) < 0.5 ? 1 : 0.25) : 1;
    for (const l of this.leds) {
      const m = l.material;
      if (!m || !m.emissive) continue;
      m.color.copy(this._c).multiplyScalar(0.2);
      m.emissive.copy(this._c);
      m.emissiveIntensity = (al ? 2.2 : 1.6) * blink;
    }
  }

  _mirrorArmband() {
    const ud = this.model.userData;
    const bR = this.b['upperarm.R'];
    const objs = [...((ud.roles && ud.roles.armband) || []), ...((ud.roles && ud.roles.armband_led) || [])];
    if (ud.markers && ud.markers.tag) objs.push(ud.markers.tag);
    for (const o of new Set(objs)) {
      if (!o.parent || o.parent.name !== 'upperarm.L') continue;
      const p = o.position, q = o.quaternion;
      bR.add(o);
      p.z = -p.z;
      q.set(-q.x, -q.y, q.z, q.w);
      if (o.isMesh) o.scale.z = -o.scale.z;
      o.userData.restPos = p.clone(); o.userData.restQuat = q.clone(); o.userData.restScale = o.scale.clone();
    }
  }

  // ------------------------------------------------------------------------------------ queries

  /**
   * shadow-focus flag (registry, construction site): far from the camera focus the worker casts no
   * shadow. Only the meshes that cast one at build time are switched.
   */
  setShadowFocus(on) {
    on = !!on;
    if (this._shadowFocus === on) return;
    this._shadowFocus = on;
    if (!this._shadowMeshes) { this._shadowMeshes = []; this.model.traverse((o) => { if (o.isMesh && o.castShadow) this._shadowMeshes.push(o); }); }
    for (const m of this._shadowMeshes) m.castShadow = on;
  }

  getTagWorld(out) { if (!this.tag) return false; this.tag.getWorldPosition(out); return true; }
  getHeadWorld(out) { if (!this.headTop) return false; this.headTop.getWorldPosition(out); return true; }

  dispose() {
    if (this.model !== this.group && this.model.parent) this.model.parent.remove(this.model);
    for (const l of this.leds) if (l.material && l.material.dispose) l.material.dispose();
    // the bone texture of each skinned mesh (one 12 x 12 GPU texture per worker otherwise stays)
    this.model.traverse((o) => { if (o.isSkinnedMesh && o.skeleton) o.skeleton.dispose(); });
  }
}
