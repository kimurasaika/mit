// actors/driver.js - a seated operator in a tractor (scene realism; proxsim does not model the
// driver). Uses the skinned worker model (worker_a / worker_b), posed once by two-bone IK:
// pelvis on the seat cushion, feet on the floor mat, hands on the steering-wheel rim. The hands
// follow the steering wheel (IK every frame), the head turns a little toward the direction of
// travel and toward an alerting worker. The driver's armband is hidden (only the field workers
// wear the tag in the simulation).
//
//   const d = new Driver(vehicleActor, { model: 'worker_a', seed });
//   d.update(state, t)          // after vehicleActor.update(): hands follow the steering wheel
//   d.setVisible(bool)          // hidden in the 'cab' camera (the eye point is inside the head)
//   d.dispose()
//
// Seat geometry comes from the tractor model (built by blender/build_vehicles.py): seat cushion
// x -1.20..-0.66 m, top ~1.08 m; floor mat y 0.772 m; steering wheel node `steering_wheel`
// (rim radius ~0.2 m). The numbers are model-space metres (x forward, y up, z right).

import * as THREE from '../../vendor/three.module.min.js';
import { clonePXM, hasPXM } from '../loader.js';

const SEAT = { hipX: -0.985, hipY: 1.175, footX: -0.43, footY: 0.865, footZ: 0.15, lean: 0.2 };
const GRIP_Z = 0.19;          // hands on the rim at +-z from the wheel centre
const GRIP_BACK = 0.055;      // wrist a little behind the rim (toward the driver)

const _v1 = new THREE.Vector3(), _v2 = new THREE.Vector3(), _v3 = new THREE.Vector3(), _v4 = new THREE.Vector3();
const _q1 = new THREE.Quaternion(), _q2 = new THREE.Quaternion(), _q3 = new THREE.Quaternion();
const _m = new THREE.Matrix4();
const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);

/**
 * Seat of a vehicle actor in its model space: hip joint (hipX, hipY, hipZ) and feet (footX, footY,
 * centre footCZ, half spread footZ). From the markers seat_hip / seat_foot when the model has them,
 * else the tractor seat (SEAT).
 */
export function seatOf(va) {
  const mk = (va && va.markers) || {};
  const out = { hipX: SEAT.hipX, hipY: SEAT.hipY, hipZ: 0, footX: SEAT.footX, footY: SEAT.footY, footCZ: 0, footZ: SEAT.footZ, lean: SEAT.lean };
  if (!mk.seat_hip || !va.model) return out;
  va.model.updateMatrixWorld(true);
  const p = va.model.worldToLocal(mk.seat_hip.getWorldPosition(new THREE.Vector3()));
  out.hipX = p.x; out.hipY = p.y; out.hipZ = p.z;
  if (mk.seat_foot) {
    const f = va.model.worldToLocal(mk.seat_foot.getWorldPosition(new THREE.Vector3()));
    out.footX = f.x; out.footY = f.y; out.footCZ = f.z;
  } else { out.footX = p.x + (SEAT.footX - SEAT.hipX); out.footY = p.y + (SEAT.footY - SEAT.hipY); out.footCZ = p.z; }
  return out;
}

export class Driver {
  /**
   * @param {object} va  VehicleActor (needs .model with the steering_wheel role)
   * @param {object} [o] { model: 'worker_a' | 'worker_b', seed }
   */
  constructor(va, o = {}) {
    this.va = va;
    const name = o.model && hasPXM(o.model) ? o.model : 'worker_a';
    this.ok = hasPXM(name);
    if (!this.ok) return;
    this.seed = o.seed || 0;
    this.model = clonePXM(name, { uniqueMaterials: false });
    this.model.name = 'driver';
    const ud = this.model.userData;
    this.b = ud.bones;
    for (const k of ['hips', 'spine', 'chest', 'neck', 'head', 'upperarm.L', 'forearm.L', 'hand.L', 'upperarm.R', 'forearm.R', 'hand.R',
      'thigh.L', 'shin.L', 'foot.L', 'thigh.R', 'shin.R', 'foot.R']) if (!this.b[k]) { this.ok = false; return; }
    // the driver wears no tag in the simulation: hide the armband parts
    for (const r of ['armband', 'armband_led']) for (const n of (ud.roles && ud.roles[r]) || []) n.visible = false;
    // rest data (bone_axes "model": rest rotations are identity, tails in model axes)
    this.tail = {};
    for (const [n, bone] of Object.entries(this.b)) this.tail[n] = new THREE.Vector3().fromArray(bone.userData.tail || [0, -0.1, 0]);
    const hipsRest = this.b.hips.userData.restPos;
    // the seat: the model's seat_hip / seat_foot markers (construction machines), else the tractor's
    this.seat = seatOf(va);
    // place the model so the hip joint lands on the seat
    this.model.position.set(this.seat.hipX - hipsRest.x, this.seat.hipY - hipsRest.y, this.seat.hipZ);
    this.sw = (va.roles && va.roles.steering_wheel && va.roles.steering_wheel[0]) || null;
    va.model.add(this.model);
    this.grips = [];
    // a steering wheel nested under other nodes (construction cabs): grips through world space
    this.swNested = !!this.sw && this.sw.parent !== va.model;
    if (this.sw && !this.swNested) {
      // grip points in the steering-wheel node's own frame (they turn with the wheel)
      va.model.updateMatrixWorld(true);
      const c = this.sw.userData.restPos.clone();
      for (const s of [-1, 1]) {
        const p = new THREE.Vector3(c.x - GRIP_BACK, c.y, s * GRIP_Z);   // model space
        const inv = new THREE.Matrix4().compose(this.sw.userData.restPos, this.sw.userData.restQuat, this.sw.userData.restScale).invert();
        this.grips.push(p.applyMatrix4(inv));
      }
    } else if (this.sw) {
      va.model.updateMatrixWorld(true);
      const c = va.model.worldToLocal(this.sw.getWorldPosition(new THREE.Vector3()));
      for (const s of [-1, 1]) {
        const p = new THREE.Vector3(c.x - GRIP_BACK, c.y, c.z + s * GRIP_Z);   // model space
        this.grips.push(this.sw.worldToLocal(va.model.localToWorld(p)));
      }
    }
    this._pose(0);
    this._legs();
    this._arms();
  }

  /** torso: lean forward from the hips, chest a little more, head level */
  _pose(headYaw) {
    const b = this.b;
    b.hips.quaternion.setFromAxisAngle(Z, -SEAT.lean * 0.45);
    b.spine.quaternion.setFromAxisAngle(Z, -SEAT.lean * 0.35);
    b.chest.quaternion.setFromAxisAngle(Z, -SEAT.lean * 0.2);
    b.neck.quaternion.setFromAxisAngle(Z, SEAT.lean * 0.45);
    _q1.setFromAxisAngle(Y, headYaw);
    b.head.quaternion.setFromAxisAngle(Z, SEAT.lean * 0.3).premultiply(_q1);
    for (const s of ['L', 'R']) if (b['shoulder.' + s]) b['shoulder.' + s].quaternion.identity();
  }

  /** model-space (driver model) position + world-in-model quaternion of a bone */
  _boneFrame(bone, outP, outQ) {
    // model is a child of the vehicle model; compute relative to this.model
    this.model.updateMatrixWorld(true);
    _m.copy(this.model.matrixWorld).invert().multiply(bone.matrixWorld);
    _m.decompose(outP, outQ, _v4);
  }

  /**
   * two-bone IK: point bone A (tail tA) and bone B (tail tB) so B's tail reaches `target`
   * (driver-model space), bending toward `pole`.
   */
  _ik(nA, nB, target, pole) {
    const bA = this.b[nA], bB = this.b[nB];
    const P = new THREE.Vector3(), Qp = new THREE.Quaternion();
    this._boneFrame(bA.parent, _v1, Qp);
    bA.quaternion.identity();
    this._boneFrame(bA, P, _q3);
    const L1 = this.tail[nA].length(), L2 = this.tail[nB].length();
    const d = _v2.copy(target).sub(P);
    let D = d.length();
    D = THREE.MathUtils.clamp(D, Math.abs(L1 - L2) + 1e-3, L1 + L2 - 1e-3);
    const u = d.normalize();
    const n = _v3.copy(pole).addScaledVector(u, -pole.dot(u));
    if (n.lengthSq() < 1e-8) n.set(0, -1, 0).addScaledVector(u, u.y);
    n.normalize();
    const ca = THREE.MathUtils.clamp((L1 * L1 + D * D - L2 * L2) / (2 * L1 * D), -1, 1);
    const sa = Math.sqrt(1 - ca * ca);
    const E = P.clone().addScaledVector(u, L1 * ca).addScaledVector(n, L1 * sa);
    const T = P.clone().addScaledVector(u, D);
    const du = E.clone().sub(P).normalize();
    const df = T.clone().sub(E).normalize();
    // world (model-space) rotations that carry the rest directions onto du / df
    const Qu = new THREE.Quaternion().setFromUnitVectors(this.tail[nA].clone().normalize(), du);
    const Qf = new THREE.Quaternion().setFromUnitVectors(this.tail[nB].clone().normalize(), df);
    bA.quaternion.copy(Qp).invert().multiply(Qu);
    bB.quaternion.copy(Qu).invert().multiply(Qf);
    return Qf;
  }

  _legs() {
    const off = this.model.position;
    for (const [s, sg] of [['L', -1], ['R', 1]]) {
      const S = this.seat;
      const tgt = new THREE.Vector3(S.footX - off.x, S.footY - off.y, S.footCZ - off.z + sg * S.footZ);
      const Qf = this._ik('thigh.' + s, 'shin.' + s, tgt, new THREE.Vector3(1, 0.6, sg * 0.15));
      // foot flat on the mat, toes a little out
      const Qp = Qf;
      const want = new THREE.Quaternion().setFromAxisAngle(Y, -sg * 0.12);
      this.b['foot.' + s].quaternion.copy(Qp).invert().multiply(want);
    }
  }

  _arms() {
    if (!this.grips.length) return;
    const off = this.model.position;
    // grip points: steering wheel local -> vehicle model -> driver model space
    for (const [i, s, sg] of [[0, 'L', -1], [1, 'R', 1]]) {
      let g;
      if (this.swNested) { this.va.model.updateMatrixWorld(true); g = this.va.model.worldToLocal(this.sw.localToWorld(_v1.copy(this.grips[i]))); }
      else g = _v1.copy(this.grips[i]).applyMatrix4(_m.compose(this.sw.position, this.sw.quaternion, this.sw.scale));
      const tgt = new THREE.Vector3(g.x - off.x, g.y - off.y, g.z - off.z);
      const Qf = this._ik('upperarm.' + s, 'forearm.' + s, tgt, new THREE.Vector3(-0.35, -1, sg * 0.9));
      // hand continues the forearm, palm turned inward toward the rim
      const want = new THREE.Quaternion().setFromAxisAngle(X, sg * 0.5).premultiply(Qf);
      this.b['hand.' + s].quaternion.copy(Qf).invert().multiply(want);
    }
  }

  update(s, t) {
    if (!this.ok || !this.model.visible) return;
    // head: look a little into the turn, glance toward an alert (SLOW / STOP for a worker)
    const steer = this.va.steer || 0;
    const glance = (s && s.cmd >= 1 ? 0.35 : 0) * Math.sin(Math.min(1, ((t || 0) % 6) / 1.2) * Math.PI);
    const yaw = THREE.MathUtils.clamp(steer * 1.2, -0.5, 0.5) + 0.06 * Math.sin((t || 0) * 0.31 + this.seed) + glance;
    this._pose(yaw);
    this._arms();
  }

  setVisible(on) { if (this.ok) this.model.visible = !!on; }

  dispose() {
    if (this.ok && this.model.parent) this.model.parent.remove(this.model);
    if (this.ok) this.model.traverse((o) => { if (o.isSkinnedMesh && o.skeleton) o.skeleton.dispose(); });   // bone textures
  }
}
