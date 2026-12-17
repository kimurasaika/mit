// actors/registry.js - creates the actors of one scenario through a switchable factory and drives
// them from the sampled proxsim state.
//
// The integrator switches to the real classes with ONE call (before the first setScenario):
//   import { VehicleActor } from './vehicle.js'; import { HumanActor } from './human.js';
//   setActorClasses({ VehicleActor, HumanActor });
// or with full control:  setActorFactory({ vehicle: (root, spec) => actor, human: (root, spec) => actor })
// Without that, the registry uses PxmVehicleActor / PxmHumanActor when the model exists in
// window.PX_MODELS, else BoxVehicleActor / BoxHumanActor (placeholder.js).
//
// Actor contract (same for all):
//   new Actor(root: THREE.Group, spec)       builds into root; root is placed by the registry every
//                                            frame BEFORE update(): position (x, 0, -y), rotation.y =
//                                            heading (vehicles) / facing (people). An actor may
//                                            override root.position / rotation inside update().
//   vehicle.update({ v, heading, headingRate, cmd, failsafe, swing, cooling,
//                    x, y, cmdActive, dist, Sp, worst, task, taskIdx, toolA, toolB, toolC }, dt, t)
//   human.update({ x, y, facing, speed, fallen, falling, sprinting, alert, lookAt,
//                  dist, fallT, fall, risk, alertCmd, tagSide, health }, dt, t)
//   optional: getTagWorld(out) / getReceiverWorld(localIdx, out) -> bool, exhaustLocal, fanLocal,
//             seatWorld(out) -> bool, dispose()
//   `dist` = distance travelled (m) at t from the data (wheel spin / gait phase stay deterministic
//   under scrubbing); `dt` is the wall/sim step and may be 0 or negative after a seek.
// spec = the meta.vehicles[i] / meta.workers[j] object from the data plus
//   { index, model: PXM name to use, paint / variant, height }.
//
// Construction site (meta.scenario_meta.theme === 'construction', SPEC 6.1): vehicle kinds map to
// their PXM through MODEL_FOR_KIND (shared with vehicle.js); a kind without a model is an error on
// the console and a placeholder box, never a silent tractor. Workers get the site look (hard hat,
// vest) from site_workers.makeSiteWorkerGroup(variant, look). Worker shadows are cast only within
// 45 m of the camera focus (off with quality=low): 16 skinned people x shadow pass was the budget.

import * as THREE from '../../vendor/three.module.min.js';
import { hasPXM } from '../loader.js';
import { BoxVehicleActor, BoxHumanActor, PxmVehicleActor, PxmHumanActor } from './placeholder.js';
import { Driver } from './driver.js';
import { makeSiteWorkerGroup } from './site_workers.js';

let factory = null;

/** vehicle kind -> PXM model name (the one rule for registry.js and vehicle.js) */
export const MODEL_FOR_KIND = {
  tractor: 'tractor', tractor_loader: 'tractor_loader', robot: 'robot',
  backhoe_loader: 'backhoe_loader', wrecking_crane: 'wrecking_crane',
};
const SITE_KINDS = new Set(['backhoe_loader', 'wrecking_crane']);
const SHADOW_FOCUS_M = 45;
const themeOf = (meta) => ((meta && meta.scenario_meta) || {}).theme || 'farm';

/** construction worker: the site look (hard hat + vest) on the base PXM, driven by HumanActor */
function siteHumanFactory(HumanActor) {
  return (root, spec) => {
    const g = makeSiteWorkerGroup(spec.model === 'worker_b' ? 'worker_b' : 'worker_a', spec.look || 'yellow/orange');
    const a = new HumanActor(g, spec);       // a prebuilt PXM group: HumanActor drives it in place
    root.add(g);
    return a;
  };
}

/** switch to the real actor classes */
export function setActorClasses({ VehicleActor, HumanActor }) {
  factory = {
    vehicle: VehicleActor ? (root, spec) => new VehicleActor(root, spec) : null,
    human: HumanActor ? (root, spec) => new HumanActor(root, spec) : null,
    siteHuman: HumanActor ? siteHumanFactory(HumanActor) : null,
  };
}

/** full control: functions (root, spec) -> actor; null entries fall back to the defaults */
export function setActorFactory(f) { factory = f; }

/**
 * PXM model for a vehicle spec: the data's model hint when that model is loaded, else the kind's
 * model (MODEL_FOR_KIND; an orange tractor uses tractor_orange). null for an unknown kind.
 */
export function vehicleModelName(spec) {
  if (spec.model && hasPXM(spec.model)) return spec.model;
  const kind = spec.kind || 'tractor';
  if (kind === 'tractor') return spec.paint === 'orange' && hasPXM('tractor_orange') ? 'tractor_orange' : 'tractor';
  return MODEL_FOR_KIND[kind] || null;
}

function defaultVehicle(root, spec) {
  return hasPXM(spec.model) ? new PxmVehicleActor(root, spec) : new BoxVehicleActor(root, spec);
}
function defaultHuman(root, spec) {
  return hasPXM(spec.model) ? new PxmHumanActor(root, spec) : new BoxHumanActor(root, spec);
}

// soft contact shadow under every actor (ambient occlusion feel, also outside the sun shadow)
let blobTex = null;
function blobTexture() {
  if (blobTex) return blobTex;
  const n = 64, d = new Uint8Array(n * n * 4);
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
    const r = Math.hypot((x + 0.5) / n - 0.5, (y + 0.5) / n - 0.5) * 2;
    const a = Math.max(0, 1 - r) ** 1.8;
    const i = (y * n + x) * 4; d[i] = d[i + 1] = d[i + 2] = 0; d[i + 3] = 255 * a;
  }
  blobTex = new THREE.DataTexture(d, n, n, THREE.RGBAFormat);
  blobTex.needsUpdate = true; blobTex.magFilter = THREE.LinearFilter; blobTex.minFilter = THREE.LinearFilter;
  return blobTex;
}
function blob(w, l, opacity) {
  const m = new THREE.Mesh(new THREE.PlaneGeometry(l, w), new THREE.MeshBasicMaterial({ map: blobTexture(), transparent: true, depthWrite: false, opacity, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }));
  m.rotation.x = -Math.PI / 2;
  m.position.y = 0.025;
  m.renderOrder = 2;
  m.name = 'contact-shadow';
  return m;
}

export class ActorSet {
  /** @param {THREE.Object3D} parent  @param {object} meta  data.meta of the scenario */
  constructor(parent, meta) {
    this.parent = parent;
    this.root = new THREE.Group();
    this.root.name = 'actors';
    parent.add(this.root);
    this.meta = meta;
    this.anchorHeight = 2.25;
    this.vehicles = []; this.humans = [];
    this.vRoots = []; this.hRoots = [];
    this.drivers = [];
    const f = factory || {};
    this.site = themeOf(meta) === 'construction';
    this.placeholders = [];          // ids of vehicles shown as placeholder boxes (tests)
    meta.vehicles.forEach((v, i) => {
      const model = vehicleModelName(v);
      const spec = { ...v, index: i, model: model || 'placeholder' };
      const root = new THREE.Group(); root.name = `vehicle-${v.id}`;
      let a = null;
      // a machine without its model is shown as a placeholder box and said so, never a silent tractor
      if (!model || (SITE_KINDS.has(v.kind) && !hasPXM(model))) {
        console.error(`[actors] vehicle ${v.id}: no 3D model for kind "${v.kind}"${model ? ` (${model} not loaded)` : ' (unknown kind)'}: placeholder shown`);
        a = new BoxVehicleActor(root, { ...spec, paint: v.paint === 'white_orange' ? 'white' : 'orange' });
        this.placeholders.push(v.id);
      } else a = (f.vehicle || defaultVehicle)(root, spec) || defaultVehicle(root, spec);
      root.add(blob((v.width || 2) * 1.25, (v.length || 3.5) * 1.15, v.kind === 'robot' ? 0.45 : 0.55));
      // a seated operator in every tractor (scene realism only; proxsim does not model the driver)
      if (v.kind !== 'robot' && a && a.model && a.roles && a.roles.steering_wheel) {
        const d = new Driver(a, { model: i % 3 === 1 ? 'worker_b' : 'worker_a', seed: i * 2.3 + 0.7 });
        if (d.ok) this.drivers[i] = d;
      }
      this.root.add(root);
      this.vRoots.push(root); this.vehicles.push(a);
    });
    meta.workers.forEach((w, j) => {
      const spec = { ...w, index: j, model: w.variant || (j % 2 ? 'worker_b' : 'worker_a') };
      const root = new THREE.Group(); root.name = `worker-${w.id}`;
      let a = null;
      if (this.site && f.siteHuman && hasPXM(spec.model)) {
        try { a = f.siteHuman(root, spec); } catch (e) { console.error(`[actors] worker ${w.id}: site look failed (${e && e.message}): plain worker shown`); a = null; }
      }
      if (!a) a = (f.human || defaultHuman)(root, spec) || defaultHuman(root, spec);
      const b = blob(0.75, 0.75, 0.5); root.add(b); a.__blob = b;
      this.root.add(root);
      this.hRoots.push(root); this.humans.push(a);
    });
    this._vs = {}; this._hs = {}; this._look = new THREE.Vector3();
    this._shadowOn = this.hRoots.map(() => true);
    this._hMeshes = null;
  }

  /**
   * Construction site: worker shadows only within 45 m of the camera focus, none with quality=low
   * (farm scenes are unchanged). Call after update() with the rig's focus (world Vector3).
   */
  setShadowFocus(focus, quality) {
    if (!this.site || !focus) return;
    this.hRoots.forEach((r, j) => {
      const dx = r.position.x - focus.x, dz = r.position.z - focus.z;
      const on = quality !== 'low' && dx * dx + dz * dz < SHADOW_FOCUS_M * SHADOW_FOCUS_M;
      if (on === this._shadowOn[j]) return;
      this._shadowOn[j] = on;
      const a = this.humans[j];
      if (a && a.setShadowFocus) { a.setShadowFocus(on); return; }
      // placeholder people: switch their meshes directly
      if (!this._hMeshes) this._hMeshes = [];
      if (!this._hMeshes[j]) { const l = []; r.traverse((o) => { if (o.isMesh && o.castShadow) l.push(o); }); this._hMeshes[j] = l; }
      for (const m of this._hMeshes[j]) m.castShadow = on;
    });
  }

  update(s, dt, t) {
    s.vehicles.forEach((v, i) => {
      const r = this.vRoots[i];
      r.position.set(v.x, 0, -v.y);
      r.rotation.set(0, v.heading, 0);
      const st = this._vs;
      st.v = v.v; st.heading = v.heading; st.headingRate = v.headingRate; st.cmd = v.cmd; st.failsafe = v.failsafe;
      st.swing = v.swing; st.cooling = v.cooling; st.x = v.x; st.y = v.y; st.cmdActive = v.cmdActive; st.dist = v.dist;
      st.Sp = v.Sp; st.worst = v.worst; st.kind = v.kind; st.noShield = this.meta.safety === false;
      st.task = v.task; st.taskIdx = v.taskIdx; st.toolA = v.toolA; st.toolB = v.toolB; st.toolC = v.toolC;
      this.vehicles[i].update(st, dt, t);
      if (this.drivers[i]) this.drivers[i].update(st, t);
    });
    s.workers.forEach((w, j) => {
      const r = this.hRoots[j];
      r.position.set(w.x, 0, -w.y);
      r.rotation.set(0, w.facing, 0);
      const st = this._hs;
      st.x = w.x; st.y = w.y; st.facing = w.facing; st.speed = w.speed; st.fallen = w.fallen; st.falling = w.falling;
      st.sprinting = w.sprinting; st.alert = w.alert; st.alertCmd = w.alertCmd; st.dist = w.dist; st.fallT = w.fallT;
      st.fall = w.spec.fall; st.risk = w.risk; st.tagSide = w.spec.tag_side; st.health = w.health; st.kTotal = w.kTotal;
      // glance target: the machine that alerts this worker (else the nearest machine within 30 m)
      let best = null, bd = 30;
      for (const v of s.vehicles) {
        const d = Math.hypot(v.x - w.x, v.y - w.y);
        if ((v.worst === j && v.cmd >= 1) || d < bd) { best = v; bd = v.worst === j && v.cmd >= 1 ? -1 : d; if (bd < 0) break; }
      }
      st.lookAt = best ? this._look.set(best.x, 1.5, -best.y) : null;
      this.humans[j].update(st, dt, t);
      // contact shadow: stretch along the body when fallen
      const b = this.humans[j].__blob;
      if (b) {
        if (w.fallen && w.spec.fall) {
          const e = Math.min(1, w.fallT);
          const rel = w.spec.fall.dir - w.facing;
          b.rotation.z = rel;
          b.scale.set(1 + e * 1.6, 1, 1);
          b.position.set(Math.cos(rel) * e * 0.8, 0.025, -Math.sin(rel) * e * 0.8);
        } else { b.rotation.z = 0; b.scale.set(1, 1, 1); b.position.set(0, 0.025, 0); }
      }
    });
  }

  /** worker j tag world position (actor marker if available) */
  tagWorld(j, s, out) {
    const a = this.humans[j];
    if (a && a.getTagWorld && a.getTagWorld(out)) return out;
    const w = s.workers[j];
    return out.set(w.tagX, w.fallen ? 0.25 : 1.32, -w.tagY);
  }

  headWorld(j, out) {
    const r = this.hRoots[j];
    const a = this.humans[j];
    if (a && a.getHeadWorld && a.getHeadWorld(out)) return out;
    return r.getWorldPosition(out).add(new THREE.Vector3(0, (this.meta.workers[j].height || 1.7) + 0.15, 0));
  }

  /**
   * height (m) above the ground for the 3D tag of vehicle i: top of its model's rest bounding box
   * + 0.5 m (the crane's boom is ~8 m high, a tractor ~3 m); cached per actor
   */
  tagHeight(i) {
    const a = this.vehicles[i];
    if (!a) return 3.6;
    if (a._tagH == null) {
      const obj = a.model || a.root || this.vRoots[i];
      let h = 0;
      if (obj) {
        const b = new THREE.Box3().setFromObject(obj, true);
        const r = this.vRoots[i];
        const y0 = r ? r.getWorldPosition(new THREE.Vector3()).y : 0;
        if (Number.isFinite(b.max.y)) h = b.max.y - y0;
      }
      a._tagH = h > 0.5 ? h + 0.5 : 3.6;
    }
    return a._tagH;
  }

  setVisible(on) { this.root.visible = !!on; }

  /** hide the tractor operators (the 'cab' camera sits at their eye point) */
  setDriversVisible(on) { for (const d of this.drivers) if (d) d.setVisible(on); }

  dispose() {
    for (const d of this.drivers) if (d) d.dispose();
    for (const a of [...this.vehicles, ...this.humans]) if (a && a.dispose) a.dispose();
    // per-actor contact shadows (own plane + material; the blob texture is shared and kept)
    this.root.traverse((o) => { if (o.name === 'contact-shadow' && o.isMesh) { o.geometry.dispose(); o.material.dispose(); } });
    this.parent.remove(this.root);
  }
}
