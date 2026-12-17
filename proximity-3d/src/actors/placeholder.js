// actors/placeholder.js - stand-in actors with the same API as the real ones
// (src/actors/vehicle.js VehicleActor, src/actors/human.js HumanActor):
//
//   const a = new XxxActor(group, spec);     // builds its meshes into `group` (the actor root)
//   a.update(state, dt, t);                  // state: see registry.js
//   optional: a.getTagWorld(outVec3) / a.getReceiverWorld(localIdx, outVec3) -> bool,
//             a.exhaustLocal / a.fanLocal (Vector3, model space), a.dispose()
//
// BoxVehicleActor / BoxHumanActor: primitives only (no model files needed). Construction kinds
// (backhoe_loader, wrecking_crane) get their own boxes: yellow body + cab + hoe stub / white carrier
// + boom stub + hanging ball (pendulum from spec.pendulum).
// PxmVehicleActor / PxmHumanActor: generic drivers for PXM models (assets/models) if they exist
// but the real actor classes are not registered yet: wheel spin, steering, beacon colour,
// pendulum swing, fan spin, LEDs, a simple speed-matched walk / fall on the skeleton.
// The registry root group is already placed at (x, 0, -y) with rotation.y = heading / facing.

import * as THREE from '../../vendor/three.module.min.js';
import { clonePXM, rotateFromRest, hasPXM, pxmData } from '../loader.js';

export const CMD_LED = ['#22e06a', '#ffb020', '#ff3030'];
export const RISK_LED = ['#22e06a', '#e8e020', '#ff9a1f', '#ff3030', '#9aa4ad'];
const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);

function stdMat(color, extra = {}) { return new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.1, ...extra }); }
function mesh(geo, mat, x = 0, y = 0, z = 0) { const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = true; m.receiveShadow = true; return m; }

/** beacon colour by command; fail-safe flashes red (deterministic by t) */
export function beaconColor(cmd, failsafe, t, out) {
  if (failsafe) { const on = (t * 3) % 1 < 0.55; return out.set(on ? CMD_LED[2] : '#300000'); }
  return out.set(CMD_LED[cmd] || CMD_LED[0]);
}

// ------------------------------------------------------------------ box vehicle

export class BoxVehicleActor {
  constructor(group, spec) {
    this.group = group; this.spec = spec;
    const kind = spec.kind;
    const paint = stdMat(spec.paint === 'orange' ? '#d9731c' : spec.paint === 'white' ? '#e9ecee' : '#2f7a34', { roughness: 0.4, metalness: 0.25 });
    const dark = stdMat('#22262a', { roughness: 0.7 });
    const tyre = stdMat('#1a1a1a', { roughness: 0.9 });
    const rim = stdMat('#d8c24a', { roughness: 0.45, metalness: 0.4 });
    this.wheels = [];
    this.steers = [];
    const body = new THREE.Group();
    group.add(body);
    if (kind === 'robot') {
      const L = spec.length || 0.6, W = spec.width || 0.5;
      body.add(mesh(new THREE.BoxGeometry(L, 0.22, W), paint, 0, 0.24, 0));
      body.add(mesh(new THREE.BoxGeometry(L * 0.6, 0.18, W * 0.7), dark, -0.05, 0.44, 0));
      body.add(mesh(new THREE.CylinderGeometry(0.025, 0.025, 0.5, 8), dark, 0, 0.78, 0));
      const fan = new THREE.Group(); fan.position.set(0.05, 0.98, 0);
      fan.add(mesh(new THREE.TorusGeometry(0.17, 0.025, 8, 24).rotateY(Math.PI / 2), paint));
      const rotor = new THREE.Group();
      for (let i = 0; i < 4; i++) { const b = mesh(new THREE.BoxGeometry(0.01, 0.15, 0.05), dark, 0, 0.07, 0); b.geometry.translate(0, 0.0, 0); const p = new THREE.Group(); p.add(b); p.rotation.x = (i * Math.PI) / 2; rotor.add(p); }
      fan.add(rotor);
      body.add(fan);
      this.rotor = rotor;
      for (const [x, z] of [[0.2, 0.25], [0.2, -0.25], [-0.2, 0.25], [-0.2, -0.25]]) {
        const w = mesh(new THREE.CylinderGeometry(0.1, 0.1, 0.06, 14).rotateX(Math.PI / 2), tyre, x, 0.1, z);
        body.add(w); this.wheels.push({ obj: w, r: 0.1 });
      }
      this.beaconY = 1.25;
      this.rxLocal = (spec.receivers || []).map((r) => new THREE.Vector3(r.x, 0.95, -r.y));
      this.fanLocal = new THREE.Vector3(0.22, 0.98, 0);
    } else if (kind === 'backhoe_loader' || kind === 'wrecking_crane') {
      this._siteMachine(body, spec, kind, dark, tyre, rim);
    } else {
      const L = spec.length || 3.5;
      body.add(mesh(new THREE.BoxGeometry(1.7, 0.85, 0.8), paint, 0.75, 1.25, 0)); // hood
      body.add(mesh(new THREE.BoxGeometry(0.06, 0.6, 0.7), dark, 1.62, 1.2, 0)); // grille
      body.add(mesh(new THREE.BoxGeometry(1.4, 0.5, 1.0), paint, -0.55, 1.05, 0)); // body
      body.add(mesh(new THREE.BoxGeometry(0.5, 0.12, 0.5), dark, -0.65, 1.42, 0)); // seat
      for (const [x, z] of [[-0.2, 0.75], [-0.2, -0.75], [-1.2, 0.75], [-1.2, -0.75]]) body.add(mesh(new THREE.BoxGeometry(0.07, 1.35, 0.07), dark, x, 2.0, z));
      body.add(mesh(new THREE.BoxGeometry(1.15, 0.08, 1.6), dark, -0.7, 2.7, 0)); // ROPS roof
      body.add(mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.9, 8), dark, 0.95, 2.05, 0.32)); // exhaust
      for (const z of [0.78, -0.78]) body.add(mesh(new THREE.BoxGeometry(1.25, 0.08, 0.5), paint, -1.1, 1.62, z)); // fenders
      const mk = (x, z, r, w, front) => {
        const pivot = new THREE.Group(); pivot.position.set(x, r, z); body.add(pivot);
        const wg = new THREE.Group(); pivot.add(wg);
        wg.add(mesh(new THREE.CylinderGeometry(r, r, w, 24).rotateX(Math.PI / 2), tyre));
        wg.add(mesh(new THREE.CylinderGeometry(r * 0.55, r * 0.55, w + 0.02, 12).rotateX(Math.PI / 2), rim));
        this.wheels.push({ obj: wg, r });
        if (front) this.steers.push(pivot);
      };
      mk(1.05, 0.72, 0.42, 0.3, true); mk(1.05, -0.72, 0.42, 0.3, true);
      mk(-1.1, 0.8, 0.7, 0.42, false); mk(-1.1, -0.8, 0.7, 0.42, false);
      this.beaconY = 2.85;
      this.rxLocal = (spec.receivers || []).map((r) => new THREE.Vector3(r.x, 2.05, -r.y));
      for (const p of this.rxLocal) {
        body.add(mesh(new THREE.BoxGeometry(0.14, 0.1, 0.14), stdMat('#f2f4f5'), p.x, p.y, p.z));
        const led = mesh(new THREE.SphereGeometry(0.025, 8, 6), stdMat('#22d3ee', { emissive: '#22d3ee', emissiveIntensity: 2.5 }), p.x, p.y + 0.07, p.z);
        body.add(led);
      }
      this.exhaustLocal = new THREE.Vector3(0.95, 2.5, 0.32);
      if (spec.pendulum) {
        const pv = spec.pendulum;
        const boomMat = stdMat('#c9c9c9', { metalness: 0.5 });
        for (const z of [0.55, -0.55]) {
          const boom = mesh(new THREE.BoxGeometry(2.2, 0.12, 0.12), boomMat, 1.2, 2.2, z); boom.rotation.z = 0.2; body.add(boom);
        }
        const pivot = new THREE.Group(); pivot.position.set(pv.pivot_x || 2.5, 2.4, 0); body.add(pivot);
        const cable = mesh(new THREE.CylinderGeometry(0.015, 0.015, pv.L - 0.3, 6), dark, 0, -(pv.L - 0.3) / 2, 0);
        pivot.add(cable);
        pivot.add(mesh(new THREE.CylinderGeometry(0.3, 0.3, 0.6, 18).rotateX(Math.PI / 2), stdMat('#c8a85e', { roughness: 0.95 }), 0, -pv.L, 0));
        this.pendulum = pivot;
      }
    }
    const bmat = stdMat('#ffb020', { emissive: '#ffb020', emissiveIntensity: 3, roughness: 0.3 });
    const beaconX = kind === 'robot' ? -0.1 : kind === 'backhoe_loader' ? -0.75 : kind === 'wrecking_crane' ? 4.0 : -0.7;
    this.beacon = mesh(new THREE.SphereGeometry(kind === 'robot' ? 0.05 : 0.09, 14, 10), bmat, beaconX, this.beaconY, 0);
    this.beacon.castShadow = false;
    group.add(this.beacon);
    this._c = new THREE.Color();
  }

  /** construction placeholders: yellow backhoe (body + cab + arm stub), white crane carrier + boom stub + ball */
  _siteMachine(body, spec, kind, dark, tyre, rim) {
    const crane = kind === 'wrecking_crane';
    const paint = stdMat(crane ? '#e4e2da' : '#f2b705', { roughness: 0.4, metalness: 0.25 });
    const stripe = stdMat('#ec6a1c', { roughness: 0.45 });
    const glass = stdMat('#22303a', { roughness: 0.15, metalness: 0.3 });
    const mkWheel = (x, z, r, w, front) => {
      const pivot = new THREE.Group(); pivot.position.set(x, r, z); body.add(pivot);
      const wg = new THREE.Group(); pivot.add(wg);
      wg.add(mesh(new THREE.CylinderGeometry(r, r, w, 24).rotateX(Math.PI / 2), tyre));
      wg.add(mesh(new THREE.CylinderGeometry(r * 0.55, r * 0.55, w + 0.02, 12).rotateX(Math.PI / 2), rim));
      this.wheels.push({ obj: wg, r });
      if (front) this.steers.push(pivot);
    };
    let rxH;
    if (!crane) {
      body.add(mesh(new THREE.BoxGeometry(4.2, 0.6, 1.3), dark, 0, 0.95, 0));                 // frame
      body.add(mesh(new THREE.BoxGeometry(1.7, 0.85, 1.05), paint, 1.15, 1.55, 0));           // hood
      body.add(mesh(new THREE.BoxGeometry(1.45, 1.55, 1.38), glass, -0.75, 2.05, 0));         // cab
      body.add(mesh(new THREE.BoxGeometry(1.6, 0.1, 1.5), paint, -0.75, 2.85, 0));            // cab roof
      body.add(mesh(new THREE.BoxGeometry(0.8, 0.75, 2.35), paint, 2.42, 0.75, 0));           // loader bucket
      for (const z of [0.85, -0.85]) { const arm = mesh(new THREE.BoxGeometry(2.0, 0.18, 0.16), paint, 1.5, 1.35, z); arm.rotation.z = -0.35; body.add(arm); }
      const boom = mesh(new THREE.BoxGeometry(2.2, 0.28, 0.3), paint, -2.2, 2.1, -0.6); boom.rotation.z = -1.0; body.add(boom); // hoe arm stub
      for (const z of [1.02, -1.02]) body.add(mesh(new THREE.BoxGeometry(0.25, 1.0, 0.25), dark, -1.75, 0.9, z));          // stabilisers
      mkWheel(1.45, 0.93, 0.54, 0.4, true); mkWheel(1.45, -0.93, 0.54, 0.4, true);
      mkWheel(-0.75, 0.94, 0.72, 0.5, false); mkWheel(-0.75, -0.94, 0.72, 0.5, false);
      this.beaconY = 3.0;
      this.exhaustLocal = new THREE.Vector3(1.6, 2.6, 0.35);
      rxH = (r) => (r.x > 0 ? 1.1 : 2.95);
    } else {
      body.add(mesh(new THREE.BoxGeometry(9.6, 0.9, 2.4), paint, 0, 1.35, 0));                // carrier
      body.add(mesh(new THREE.BoxGeometry(9.6, 0.12, 2.42), stripe, 0, 1.05, 0));
      body.add(mesh(new THREE.BoxGeometry(1.6, 1.45, 1.0), glass, 4.0, 2.5, -0.7));           // carrier cab
      body.add(mesh(new THREE.BoxGeometry(3.4, 1.2, 2.3), paint, -2.2, 2.4, 0));              // superstructure
      body.add(mesh(new THREE.BoxGeometry(1.0, 1.1, 2.2), dark, -4.9, 2.4, 0));               // counterweight
      const bx0 = -1.9, by0 = 3.0, bx1 = 6.5, by1 = 7.0, bl = Math.hypot(bx1 - bx0, by1 - by0);
      const boom = mesh(new THREE.BoxGeometry(bl, 0.45, 0.5), paint, (bx0 + bx1) / 2, (by0 + by1) / 2, 0);
      boom.rotation.z = Math.atan2(by1 - by0, bx1 - bx0); body.add(boom);
      for (const x of [-2.45, -1.2]) { mkWheel(x, 0.995, 0.78, 0.5, false); mkWheel(x, -0.995, 0.78, 0.5, false); }
      for (const x of [2.55]) { mkWheel(x, 0.995, 0.78, 0.5, true); mkWheel(x, -0.995, 0.78, 0.5, true); }
      this.beaconY = 3.3;
      this.exhaustLocal = new THREE.Vector3(3.0, 3.0, 1.0);
      rxH = () => 3.5;
      const pv = spec.pendulum || { L: 4.0, pivot_x: 6.5 };
      const pivot = new THREE.Group(); pivot.position.set(pv.pivot_x || 6.5, 7.0, 0); body.add(pivot);
      pivot.add(mesh(new THREE.CylinderGeometry(0.015, 0.015, pv.L - 0.3, 6), dark, 0, -(pv.L - 0.3) / 2, 0));
      pivot.add(mesh(new THREE.SphereGeometry(0.3, 20, 14), stdMat('#3a3d40', { metalness: 0.6, roughness: 0.45 }), 0, -pv.L, 0));
      this.pendulum = pivot;
    }
    this.rxLocal = (spec.receivers || []).map((r) => new THREE.Vector3(r.x, rxH(r), -r.y));
    for (const p of this.rxLocal) {
      body.add(mesh(new THREE.CylinderGeometry(0.03, 0.03, Math.max(0.1, p.y - 0.8), 8), dark, p.x, (p.y + 0.8) / 2, p.z));
      body.add(mesh(new THREE.BoxGeometry(0.14, 0.1, 0.14), stdMat('#f2f4f5'), p.x, p.y, p.z));
      body.add(mesh(new THREE.SphereGeometry(0.025, 8, 6), stdMat('#22d3ee', { emissive: '#22d3ee', emissiveIntensity: 2.5 }), p.x, p.y + 0.07, p.z));
    }
  }

  update(s, dt, t) {
    for (const w of this.wheels) w.obj.rotation.z = -(s.dist || 0) / w.r;
    const steer = THREE.MathUtils.clamp((s.headingRate || 0) * 2.2 / Math.max(0.3, Math.abs(s.v || 0)), -0.6, 0.6);
    for (const p of this.steers) p.rotation.y = steer;
    beaconColor(s.cmd, s.failsafe, t, this._c);
    this.beacon.material.color.copy(this._c);
    this.beacon.material.emissive.copy(this._c);
    if (this.pendulum) this.pendulum.rotation.z = s.swing || 0;
    if (this.rotor) this.rotor.rotation.x = s.cooling ? t * 25 : 0;
  }

  getReceiverWorld(i, out) {
    const p = this.rxLocal && this.rxLocal[i];
    if (!p) return false;
    out.copy(p);
    this.group.localToWorld(out);
    return true;
  }
}

// ------------------------------------------------------------------ box human

export class BoxHumanActor {
  constructor(group, spec) {
    this.group = group; this.spec = spec;
    const H = spec.height || 1.7;
    const k = H / 1.7;
    this.k = k;
    const shirt = stdMat(spec.variant === 'worker_b' ? '#3d6aa8' : '#c25b3a', { roughness: 0.85 });
    const pants = stdMat('#3b3f46', { roughness: 0.9 });
    const skin = stdMat('#b07a55', { roughness: 0.7 });
    const boots = stdMat('#1c1d1f', { roughness: 0.6 });
    const hat = stdMat('#d9c48a', { roughness: 0.85 });
    this.body = new THREE.Group();
    group.add(this.body);
    const hip = new THREE.Group(); hip.position.y = 0.92 * k; this.body.add(hip); this.hip = hip;
    this.legs = [];
    for (const side of [-1, 1]) { // -1 = left (three -Z)
      const thigh = new THREE.Group(); thigh.position.set(0, 0, side * 0.1 * k); hip.add(thigh);
      thigh.add(mesh(new THREE.CapsuleGeometry(0.07 * k, 0.36 * k, 4, 8), pants, 0, -0.22 * k, 0));
      const shin = new THREE.Group(); shin.position.y = -0.45 * k; thigh.add(shin);
      shin.add(mesh(new THREE.CapsuleGeometry(0.06 * k, 0.34 * k, 4, 8), pants, 0, -0.2 * k, 0));
      shin.add(mesh(new THREE.BoxGeometry(0.26 * k, 0.1 * k, 0.11 * k), boots, 0.05 * k, -0.43 * k, 0));
      this.legs.push({ thigh, shin, side });
    }
    const torso = new THREE.Group(); hip.add(torso); this.torso = torso;
    torso.add(mesh(new THREE.CapsuleGeometry(0.15 * k, 0.38 * k, 4, 10), shirt, 0, 0.3 * k, 0));
    const head = mesh(new THREE.SphereGeometry(0.1 * k, 16, 12), skin, 0.01, 0.72 * k, 0); torso.add(head);
    const brim = mesh(new THREE.CylinderGeometry(0.22 * k, 0.22 * k, 0.015, 20), hat, 0.01, 0.8 * k, 0); torso.add(brim);
    torso.add(mesh(new THREE.CylinderGeometry(0.07 * k, 0.1 * k, 0.09 * k, 16), hat, 0.01, 0.85 * k, 0));
    this.arms = [];
    for (const side of [-1, 1]) {
      const sh = new THREE.Group(); sh.position.set(0, 0.52 * k, side * 0.2 * k); torso.add(sh);
      sh.add(mesh(new THREE.CapsuleGeometry(0.05 * k, 0.24 * k, 4, 8), shirt, 0, -0.16 * k, 0));
      const fore = new THREE.Group(); fore.position.y = -0.32 * k; sh.add(fore);
      fore.add(mesh(new THREE.CapsuleGeometry(0.045 * k, 0.22 * k, 4, 8), shirt, 0, -0.14 * k, 0));
      fore.add(mesh(new THREE.SphereGeometry(0.045 * k, 8, 6), skin, 0, -0.3 * k, 0));
      this.arms.push({ sh, fore, side });
    }
    // armband on the upper arm of tag_side
    const armSide = spec.tag_side === 'right' ? 1 : -1;
    const arm = this.arms.find((a) => a.side === armSide);
    this.band = new THREE.Group(); this.band.position.y = -0.12 * k; arm.sh.add(this.band);
    this.band.add(mesh(new THREE.CylinderGeometry(0.062 * k, 0.062 * k, 0.06 * k, 16), stdMat('#15171a', { roughness: 0.5 })));
    const mod = mesh(new THREE.BoxGeometry(0.05 * k, 0.05 * k, 0.025), stdMat('#25292e', { roughness: 0.4 }), 0, 0, armSide * 0.065 * k);
    this.band.add(mod);
    this.led = mesh(new THREE.SphereGeometry(0.012, 8, 6), stdMat('#22e06a', { emissive: '#22e06a', emissiveIntensity: 3 }), 0.012, 0.012, armSide * 0.08 * k);
    this.led.castShadow = false;
    this.band.add(this.led);
    this.tagMarker = new THREE.Object3D(); this.tagMarker.position.set(0, 0, armSide * 0.07 * k); this.band.add(this.tagMarker);
    this._c = new THREE.Color();
  }

  update(s, dt, t) {
    const k = this.k;
    const speed = s.speed || 0;
    const run = Math.min(1, Math.max(0, (speed - 1.8) / 1.6));
    const stride = (1.35 + 0.9 * run) * k;
    const ph = ((s.dist || 0) / stride) * Math.PI * 2;
    const amp = Math.min(1, speed / 1.2);
    const fallT = s.fallen ? Math.min(1, s.fallT ?? 1) : 0;
    for (const L of this.legs) {
      const p = ph + (L.side < 0 ? 0 : Math.PI);
      L.thigh.rotation.z = Math.sin(p) * (0.45 + 0.35 * run) * amp + fallT * 0.2;
      L.shin.rotation.z = -Math.max(0, -Math.cos(p)) * (0.7 + 0.5 * run) * amp - fallT * 0.4;
    }
    for (const A of this.arms) {
      const p = ph + (A.side < 0 ? Math.PI : 0);
      A.sh.rotation.z = Math.sin(p) * (0.35 + 0.4 * run) * amp;
      A.fore.rotation.z = 0.25 + 0.6 * run;
      A.sh.rotation.x = A.side * -0.08;
    }
    // breathing / bob
    this.hip.position.y = 0.92 * k + Math.abs(Math.cos(ph)) * 0.03 * amp + Math.sin(t * 1.8) * 0.004;
    this.torso.rotation.z = -0.06 * amp - 0.18 * run;
    // alert: glance + shake the armband
    if (s.alert) {
      this.band.rotation.x = Math.sin(t * 90) * 0.05;
      this.torso.rotation.y = 0.25 * Math.sin(Math.min(1, ((t * 0.7) % 1) * 3) * Math.PI);
    } else { this.band.rotation.x = 0; this.torso.rotation.y = 0; }
    // fall: tip over toward the fall direction (world) around the feet
    if (fallT > 0) {
      const dir = s.fall ? s.fall.dir : s.facing;
      const rel = dir - (this.group.rotation.y || 0);
      const e = fallT * fallT * (3 - 2 * fallT);
      this.body.rotation.set(0, 0, 0);
      const axis = new THREE.Vector3(-Math.sin(rel), 0, -Math.cos(rel)); // horizontal axis perpendicular to the fall dir
      this.body.quaternion.setFromAxisAngle(axis, e * Math.PI / 2 * 0.98);
      this.body.position.y = e * 0.12;
    } else { this.body.quaternion.identity(); this.body.position.y = 0; }
    this._c.set(RISK_LED[s.risk ?? 0] || RISK_LED[0]);
    const blink = s.alert ? ((t * 8) % 1 < 0.5 ? 1 : 0.2) : 1;
    this.led.material.color.copy(this._c);
    this.led.material.emissive.copy(this._c);
    this.led.material.emissiveIntensity = 3 * blink;
  }

  getTagWorld(out) { this.tagMarker.getWorldPosition(out); return true; }
}

// ------------------------------------------------------------------ generic PXM drivers

export class PxmVehicleActor {
  constructor(group, spec) {
    this.group = group; this.spec = spec;
    const opts = { uniqueMaterials: true };
    const data = pxmData(spec.model);
    if (spec.paint === 'orange' && data) {
      const pm = data.materials.find((m) => /paint/i.test(m.name));
      if (pm) opts.materials = { [pm.name]: { color: '#d9731c' } };
    }
    this.model = clonePXM(spec.model, opts);
    group.add(this.model);
    const ud = this.model.userData;
    this.roles = ud.roles || {};
    this.wheels = (this.roles.wheel || []).map((w) => ({ obj: w, r: (w.userData.extra && w.userData.extra.radius) || 0.5 }));
    this.steerL = (this.roles.steer_front_left || []);
    this.steerR = (this.roles.steer_front_right || []);
    this.beacons = (this.roles.beacon || []);
    this.pend = (this.roles.pendulum_pivot || [])[0];
    this.fan = (this.roles.fan_rotor || [])[0];
    const mk = ud.markers || {};
    this.rxMarkers = (spec.receivers || []).map((r, i) => {
      const names = [`rx_${i}`, r.x > 0 ? (r.y > 0 ? 'rx_fl' : 'rx_fr') : 'rx_rc', 'rx'];
      for (const n of names) if (mk[n]) return mk[n];
      return null;
    });
    this.model.updateMatrixWorld(true);
    const rel = (m) => this.model.worldToLocal(m.getWorldPosition(new THREE.Vector3()));
    if (mk.exhaust) this.exhaustLocal = rel(mk.exhaust);
    if (mk.mist) this.fanLocal = rel(mk.mist);
    this._c = new THREE.Color();
  }
  update(s, dt, t) {
    for (const w of this.wheels) rotateFromRest(w.obj, Z, -(s.dist || 0) / w.r);
    const steer = THREE.MathUtils.clamp((s.headingRate || 0) * 2.2 / Math.max(0.3, Math.abs(s.v || 0)), -0.6, 0.6);
    for (const p of this.steerL) rotateFromRest(p, Y, steer);
    for (const p of this.steerR) rotateFromRest(p, Y, steer);
    beaconColor(s.cmd, s.failsafe, t, this._c);
    for (const b of this.beacons) {
      const m = b.material;
      if (m && m.emissive) { m.color.copy(this._c); m.emissive.copy(this._c); m.emissiveIntensity = 3; }
    }
    if (this.pend) rotateFromRest(this.pend, Z, s.swing || 0);
    if (this.fan) rotateFromRest(this.fan, X, s.cooling ? t * 25 : 0);
  }
  getReceiverWorld(i, out) { const m = this.rxMarkers[i]; if (!m) return false; m.getWorldPosition(out); return true; }
}

export class PxmHumanActor {
  constructor(group, spec) {
    this.group = group; this.spec = spec;
    this.model = clonePXM(spec.model, { uniqueMaterials: true });
    group.add(this.model);
    const ud = this.model.userData;
    this.b = ud.bones || {};
    this.leds = (ud.roles && ud.roles.armband_led) || [];
    this.tag = ud.markers && ud.markers.tag;
    const bb = ud.pxm && ud.pxm.bbox;
    const mh = bb ? bb.max.y - bb.min.y : 1.7;
    const k = (spec.height || 1.7) / (mh || 1.7);
    this.model.scale.setScalar(Math.abs(k - 1) < 0.15 ? k : 1);
    this._c = new THREE.Color();
  }
  update(s, dt, t) {
    const b = this.b;
    const speed = s.speed || 0;
    const run = Math.min(1, Math.max(0, (speed - 1.8) / 1.6));
    const ph = ((s.dist || 0) / (1.35 + 0.9 * run)) * Math.PI * 2;
    const amp = Math.min(1, speed / 1.2);
    const set = (n, ax, a) => { if (b[n]) rotateFromRest(b[n], ax, a); };
    set('thigh.L', Z, Math.sin(ph) * (0.45 + 0.35 * run) * amp);
    set('thigh.R', Z, Math.sin(ph + Math.PI) * (0.45 + 0.35 * run) * amp);
    set('shin.L', Z, -Math.max(0, -Math.cos(ph)) * (0.7 + 0.5 * run) * amp);
    set('shin.R', Z, -Math.max(0, -Math.cos(ph + Math.PI)) * (0.7 + 0.5 * run) * amp);
    set('upperarm.L', Z, Math.sin(ph + Math.PI) * 0.35 * amp);
    set('upperarm.R', Z, Math.sin(ph) * 0.35 * amp);
    set('forearm.L', Z, 0.3 + 0.6 * run);
    set('forearm.R', Z, 0.3 + 0.6 * run);
    set('spine', Z, -0.05 * amp - 0.2 * run);
    const fallT = s.fallen ? Math.min(1, s.fallT ?? 1) : 0;
    if (fallT > 0) {
      const dir = s.fall ? s.fall.dir : s.facing;
      const rel = dir - (this.group.rotation.y || 0);
      const e = fallT * fallT * (3 - 2 * fallT);
      const axis = new THREE.Vector3(-Math.sin(rel), 0, -Math.cos(rel));
      this.model.quaternion.setFromAxisAngle(axis, e * Math.PI / 2 * 0.98);
    } else this.model.quaternion.identity();
    this._c.set(RISK_LED[s.risk ?? 0] || RISK_LED[0]);
    const blink = s.alert ? ((t * 8) % 1 < 0.5 ? 1 : 0.2) : 1;
    for (const l of this.leds) { const m = l.material; if (m && m.emissive) { m.color.copy(this._c); m.emissive.copy(this._c); m.emissiveIntensity = 3 * blink; } }
  }
  getTagWorld(out) { if (!this.tag) return false; this.tag.getWorldPosition(out); return true; }
}

export { hasPXM };
