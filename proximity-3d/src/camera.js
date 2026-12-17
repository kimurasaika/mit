// camera.js - own camera rig (no three.js addons): orbit controls (drag rotate, wheel / pinch zoom,
// right-drag / two-finger / shift-drag pan, damping) and scenario camera modes with smooth
// transitions.
//
//   const rig = new CameraRig(camera, canvas);
//   rig.setMode('orbit' | 'follow' | 'chase' | 'closeup' | 'top' | 'cinematic' | 'cab', { cut, duration });
//   rig.setContext(ctx)   // ctx(): { center, bbox:[x0,y0,x1,y1] (sim), worker:{pos, facing, tag, fallen},
//                         //         vehicle:{pos, heading, v}, threat:Vector3|null, t }
//   rig.update(dtWall, deterministic)   // deterministic = no damping: pose is a pure function of ctx
//   rig.setShot({ pos, target, fov }, { cut, duration })   // director: absolute shot (mode 'shot')
//   rig.focus (Vector3: shadow centre), rig.viewDist (m)
//
// Modes compute a base pose from the scene state; user drags add an orbit offset on top (azimuth,
// elevation, zoom) so every mode stays interactive. Pan detaches to 'orbit'.

import * as THREE from '../vendor/three.module.min.js';

export const CAM_MODES = ['orbit', 'follow', 'chase', 'closeup', 'top', 'cinematic', 'cab'];
export const CAM_LABELS = { orbit: 'Orbit', follow: 'Follow worker', chase: 'Chase tractor', closeup: 'Armband close-up', top: 'Top-down', cinematic: 'Cinematic', cab: 'Driver seat' };
/** labels on the construction site (theme 'construction'): the chase camera follows a machine */
export const CAM_LABELS_SITE = { ...CAM_LABELS, chase: 'Chase machine' };
/** chase camera [distance behind, height] (m) per vehicle kind; tractors keep 11.5 / 5.2 */
const CHASE = { backhoe_loader: [13, 6.5], wrecking_crane: [18, 8] };

const V = () => new THREE.Vector3();
const UP = new THREE.Vector3(0, 1, 0);
const ease = (x) => (x <= 0 ? 0 : x >= 1 ? 1 : x * x * (3 - 2 * x));
const S2T = (x, y, h = 0) => new THREE.Vector3(x, h, -y);

export class CameraRig {
  constructor(camera, dom) {
    this.camera = camera;
    this.dom = dom;
    this.mode = 'orbit';
    this.ctxFn = () => ({ center: V(), bbox: [0, 0, 100, 60] });
    // orbit state (spherical around target)
    this.target = new THREE.Vector3(50, 0, -30);
    this.az = 2.2; this.el = 0.42; this.dist = 55;
    this.goal = { target: this.target.clone(), az: this.az, el: this.el, dist: this.dist };
    // orbit follow (m14): after frame() the orbit centre tracks the worker / machine pair the camera
    // context gives (ctx.follow), so the end of a run keeps both in the picture; a pan by the
    // user stops it, a zoom keeps following but at the user's distance
    this.follow = false; this.baseDist = this.dist; this.userZoom = false;
    // user offsets for non-orbit modes
    this.off = { az: 0, el: 0, zoom: 1 };
    this.offGoal = { az: 0, el: 0, zoom: 1 };
    this.fov = 40;
    this.trans = null; // {from:{pos,target,fov}, t:0, dur}
    this.shot = null;
    this.focus = new THREE.Vector3();
    this.viewDist = 50;
    this.enabled = true;
    this.onUserInput = null;
    this._pos = V(); this._tgt = V();
    this._bind();
  }

  setContext(fn) { this.ctxFn = fn; }

  /** current camera pose (for transitions) */
  pose() { return { pos: this.camera.position.clone(), target: this._tgt.clone(), fov: this.camera.fov }; }

  setMode(mode, { cut = false, duration = 1.4 } = {}) {
    if (!CAM_MODES.includes(mode) && mode !== 'shot') mode = 'orbit';
    const from = this.pose();
    if (mode === 'orbit' && this.mode !== 'orbit') {
      // start orbiting from where the camera is now
      const d = from.pos.clone().sub(from.target);
      this.target.copy(from.target); this.dist = d.length();
      this.az = Math.atan2(d.x, d.z); this.el = Math.asin(THREE.MathUtils.clamp(d.y / this.dist, -1, 1));
      this.goal = { target: this.target.clone(), az: this.az, el: this.el, dist: this.dist };
      this.follow = false;
    }
    this.mode = mode;
    this.off = { az: 0, el: 0, zoom: 1 }; this.offGoal = { az: 0, el: 0, zoom: 1 };
    this.trans = cut ? null : { from, t: 0, dur: duration };
    if (mode !== 'shot') this.shot = null;
  }

  /** absolute shot for the director */
  setShot(shot, { cut = false, duration = 1.6 } = {}) {
    const from = this.pose();
    this.shot = { pos: shot.pos.clone(), target: shot.target.clone(), fov: shot.fov || 40 };
    this.mode = 'shot';
    this.trans = cut ? null : { from, t: 0, dur: duration };
  }

  /** reset orbit to frame the scenario's action */
  frame(center, dist = 55, az = 2.2, el = 0.42) {
    this.target.copy(center); this.az = az; this.el = el; this.dist = dist;
    this.goal = { target: center.clone(), az, el, dist };
    this.follow = true; this.baseDist = dist; this.userZoom = false;
  }

  _modePose(ctx, out) {
    const pos = out.pos, tgt = out.target;
    let fov = 40;
    const w = ctx.worker, v = ctx.vehicle;
    switch (this.mode) {
      case 'shot': {
        pos.copy(this.shot.pos); tgt.copy(this.shot.target); fov = this.shot.fov;
        break;
      }
      case 'follow': {
        if (!w) return this._orbitPose(out);
        // camera behind the worker, opposite the machine, so worker and machine are both in view
        const wp = w.pos;
        let dir;
        if (v) { dir = wp.clone().sub(v.pos); dir.y = 0; }
        if (!dir || dir.lengthSq() < 1) dir = new THREE.Vector3(-Math.cos(w.facing), 0, Math.sin(w.facing));
        dir.normalize();
        const side = new THREE.Vector3(-dir.z, 0, dir.x);
        tgt.copy(wp).setY(1.05);
        if (v) tgt.lerp(v.pos.clone().setY(1.2), 0.28);
        pos.copy(wp).addScaledVector(dir, 9.5).addScaledVector(side, 3.2).setY(3.4);
        fov = 42;
        break;
      }
      case 'chase': {
        if (!v) return this._orbitPose(out);
        const fwd = new THREE.Vector3(Math.cos(v.heading), 0, -Math.sin(v.heading));
        const side = new THREE.Vector3(-fwd.z, 0, fwd.x);
        const ch = CHASE[v.kind];
        pos.copy(v.pos).addScaledVector(fwd, ch ? -ch[0] : -11.5).addScaledVector(side, -2.8).setY(ch ? ch[1] : 5.2);
        tgt.copy(v.pos).addScaledVector(fwd, 9).setY(1.0);
        fov = 46;
        if (v.kind === 'wrecking_crane') {
          // 3/4 view from the right side: the ball swings along the machine's axis, so it is seen
          // side on, with the road ahead (the crossing) in the picture
          pos.copy(v.pos).addScaledVector(fwd, -6).addScaledVector(side, 21).setY(8.5);
          tgt.copy(v.pos).addScaledVector(fwd, 5).setY(2.5);
        } else if (v.kind === 'backhoe_loader' && v.toolC > 0) {
          // digging (tool_c = stabilisers down, hoe open): side view of the hoe at the back of the
          // machine, blended with the drive chase by tool_c (proxsim data, so it moves smoothly)
          const k = ease(Math.min(1, v.toolC));
          pos.lerp(V().copy(v.pos).addScaledVector(fwd, -0.5).addScaledVector(side, -18).setY(8), k);
          tgt.lerp(V().copy(v.pos).addScaledVector(fwd, -0.5).setY(0.4), k);
        }
        break;
      }
      case 'closeup': {
        if (!w) return this._orbitPose(out);
        const f = new THREE.Vector3(Math.cos(w.facing), 0, -Math.sin(w.facing));
        // the armband side of the body (sim left = facing + 90 deg CCW)
        const sideSign = w.tagSide === 'right' ? -1 : 1;
        const left = new THREE.Vector3(Math.cos(w.facing + Math.PI / 2 * sideSign), 0, -Math.sin(w.facing + Math.PI / 2 * sideSign));
        const tag = w.tag.clone();
        fov = 54;
        if (w.fallen) { pos.copy(tag).addScaledVector(left, 2.2).addScaledVector(f, -1.2).setY(1.6); tgt.copy(tag).setY(0.3); break; }
        // over the shoulder from behind, armband side: the armband in the near corner, the worker's
        // view (and the machine it ranges to) ahead. Look toward the machine only when the tag can
        // see it (not while the shed is in between) and it is not behind the worker
        const base = f.clone();
        if (v) {
          const d = new THREE.Vector3(v.pos.x - tag.x, 0, v.pos.z - tag.z);
          if (d.length() < 45 && d.clone().normalize().dot(f) > -0.15 && !blocked(ctx.obstacles, tag, v.pos)) base.addScaledVector(d.normalize(), 1.3).normalize();
        }
        // candidates: both sides of the body, a few heights, the look direction turned up to 32 deg;
        // the best one keeps the camera out of the shed, sees the armband and has the least shed in
        // the picture (M4). Pure function of the state (deterministic).
        const asp = this.camera.aspect || 1.78;
        const hfov = 2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(fov / 2)) * asp);
        const P = new THREE.Vector3(), A = new THREE.Vector3(), R = new THREE.Vector3();
        let best = null;
        for (const yaw of [0, 0.3, -0.3, 0.56, -0.56]) {
          const ahead = base.clone().applyAxisAngle(UP, yaw);
          const side = new THREE.Vector3(-ahead.z, 0, ahead.x);       // left of the look direction
          const sgn = side.dot(left) >= 0 ? 1 : -1;                  // toward the armband arm
          for (const [sl, back, up] of [[1.05, 1.95, 0.48], [1.6, 1.25, 0.9], [0.25, 2.4, 0.75], [-1.05, 1.95, 0.55], [-0.6, 2.5, 0.9]]) {
            P.copy(tag).addScaledVector(side, sl * sgn).addScaledVector(ahead, -back);
            P.y = tag.y + up;
            if (inside(ctx.obstacles, P, 0.3)) continue;
            let score = Math.abs(yaw) * 1.2 + (sl < 0 ? 0.7 : 0);
            if (blocked(ctx.obstacles, P, tag, 0.15)) score += 100;
            // shed in the picture: a fan of ground rays across the horizontal field of view
            let cover = 0;
            for (let k = -4; k <= 4; k++) {
              R.copy(ahead).applyAxisAngle(UP, (k / 4) * hfov * 0.5);
              const dHit = rayHit(ctx.obstacles, P, R, 14);
              if (dHit < 14) cover += 1 - dHit / 14;
            }
            score += (cover / 9) * 6;
            if (!best || score < best.score) best = { score, pos: P.clone(), ahead: ahead.clone() };
          }
        }
        if (!best) best = { pos: tag.clone().addScaledVector(left, 1.05).addScaledVector(base, -1.95).setY(tag.y + 0.48), ahead: base };
        pos.copy(best.pos);
        tgt.copy(tag).addScaledVector(best.ahead, 4.0).add(new THREE.Vector3(0, -0.2, 0));
        // keep the armband in the picture and clear of the toolbar: turn the view so the tag sits
        // between ndc y -0.25 and 0.15 and |x| <= 0.5
        A.copy(tgt).sub(pos);
        const dist = A.length();
        const fw = A.normalize().clone();
        const rt = new THREE.Vector3().crossVectors(fw, UP).normalize();
        const uv = new THREE.Vector3().crossVectors(rt, fw);
        const rel = tag.clone().sub(pos);
        const z = rel.dot(fw);
        if (z > 0.2) {
          const tv = Math.tan(THREE.MathUtils.degToRad(fov / 2)), th = tv * asp;
          const ay = Math.atan2(rel.dot(uv), z), ax = Math.atan2(rel.dot(rt), z);
          const wantY = THREE.MathUtils.clamp(Math.tan(ay) / tv, -0.25, 0.15), wantX = THREE.MathUtils.clamp(Math.tan(ax) / th, -0.5, 0.5);
          const dPitch = ay - Math.atan(wantY * tv), dYaw = ax - Math.atan(wantX * th);
          if (Math.abs(dPitch) > 1e-4) fw.applyAxisAngle(rt, dPitch);
          if (Math.abs(dYaw) > 1e-4) fw.applyAxisAngle(UP, -dYaw);
          tgt.copy(pos).addScaledVector(fw.normalize(), dist);
        }
        break;
      }
      case 'top': {
        // near-orthographic map view: narrow lens from high up. One machine: a 64 m window around
        // the action; several machines: the whole run bbox.
        const b = ctx.bbox || [0, 0, 100, 60];
        const asp = this.camera.aspect || 1.78;
        fov = 30;
        let cx = (b[0] + b[2]) / 2, cy = (b[1] + b[3]) / 2 - (b[3] - b[1]) * 0.08, wx = (b[2] - b[0]) * 1.25 + 20, wy = (b[3] - b[1]) * 1.25 + 26;
        if (ctx.single && ctx.center) { cx = ctx.center.x; cy = -ctx.center.z; wx = 64; wy = 30; }
        // the big site map covers the right half: the site must fit the left half (view offset W/4)
        const spanX = Math.max(ctx.mapBig ? 2.4 * (b[2] - b[0]) : wx, wy * asp);
        const h = spanX / 2 / (Math.tan(THREE.MathUtils.degToRad(fov / 2)) * asp);
        tgt.copy(S2T(cx, cy, 0));
        pos.copy(S2T(cx, cy - h * 0.03, Math.max(30, h)));
        break;
      }
      case 'cinematic': {
        const c = ctx.center;
        const a = 1.75 + (ctx.t || 0) * 0.045;
        const d = 42;
        tgt.copy(c).setY(1.2);
        pos.set(c.x + Math.sin(a) * d * Math.cos(0.36), 1.2 + d * Math.sin(0.36), c.z + Math.cos(a) * d * Math.cos(0.36));
        fov = 38;
        break;
      }
      case 'cab': {
        if (!v) return this._orbitPose(out);
        const fwd = new THREE.Vector3(Math.cos(v.heading), 0, -Math.sin(v.heading));
        const seat = v.seat ? v.seat.clone() : v.pos.clone().addScaledVector(fwd, -0.45).setY(2.05);
        // the driver leans a little left and up: the exhaust stack and the air intake sit on the
        // centre line of the hood and would block the middle of the view (m9)
        const left = new THREE.Vector3(-Math.sin(v.heading), 0, -Math.cos(v.heading));
        seat.addScaledVector(left, 0.4); seat.y += 0.4;
        pos.copy(seat);
        tgt.copy(seat).addScaledVector(fwd, 12).setY(0.9);
        fov = 62;
        break;
      }
      default:
        return this._orbitPose(out);
    }
    out.fov = fov;
    // user orbit offset on top of the mode pose
    if (this.mode !== 'shot' && (this.off.az || this.off.el || this.off.zoom !== 1)) {
      const d = pos.clone().sub(tgt);
      const r = d.length() * this.off.zoom;
      let az = Math.atan2(d.x, d.z) + this.off.az;
      let el = Math.asin(THREE.MathUtils.clamp(d.y / (d.length() || 1), -1, 1)) + this.off.el;
      el = THREE.MathUtils.clamp(el, -0.05, 1.53);
      pos.set(tgt.x + r * Math.cos(el) * Math.sin(az), tgt.y + r * Math.sin(el), tgt.z + r * Math.cos(el) * Math.cos(az));
    }
    return out;
  }

  _orbitPose(out) {
    const c = Math.cos(this.el);
    out.target.copy(this.target);
    out.pos.set(this.target.x + this.dist * c * Math.sin(this.az), this.target.y + this.dist * Math.sin(this.el), this.target.z + this.dist * c * Math.cos(this.az));
    out.fov = 40;
    return out;
  }

  update(dtWall, deterministic = false) {
    const ctx = this.ctxFn();
    if (this.mode === 'orbit' && this.follow && ctx.follow) {
      this.goal.target.copy(ctx.follow.target);
      if (!this.userZoom) this.goal.dist = Math.max(this.baseDist, ctx.follow.dist || 0);
    }
    // damping toward the goals (or snap when deterministic)
    const k = deterministic ? 1 : 1 - Math.exp(-dtWall * 9);
    this.target.lerp(this.goal.target, k);
    this.az += (this.goal.az - this.az) * k;
    this.el += (this.goal.el - this.el) * k;
    this.dist += (this.goal.dist - this.dist) * k;
    for (const key of ['az', 'el', 'zoom']) this.off[key] += (this.offGoal[key] - this.off[key]) * k;

    const out = { pos: this._pos, target: this._tgt, fov: 40 };
    this._modePose(ctx, out);
    let pos = out.pos, tgt = out.target, fov = out.fov;
    if (this.trans) {
      this.trans.t += deterministic ? this.trans.dur : dtWall;
      const e = ease(this.trans.t / this.trans.dur);
      if (e >= 1) this.trans = null;
      else {
        pos = this.trans.from.pos.clone().lerp(pos, e);
        // keep the arc high: lift mid-transition a little when moving far
        const lift = Math.sin(e * Math.PI) * Math.min(8, this.trans.from.pos.distanceTo(out.pos) * 0.08);
        pos.y += lift;
        tgt = this.trans.from.target.clone().lerp(tgt, e);
        fov = this.trans.from.fov + (fov - this.trans.from.fov) * e;
      }
    }
    if (pos.y < 0.35) pos.y = 0.35;
    this.camera.position.copy(pos);
    this.camera.lookAt(tgt);
    this._tgt.copy(tgt);
    if (Math.abs(this.camera.fov - fov) > 1e-3) { this.camera.fov = fov; this.camera.updateProjectionMatrix(); }
    this.viewDist = pos.distanceTo(tgt);
    // shadow focus: a bit in front of the target toward the camera so foreground shadows exist
    this.focus.copy(tgt).lerp(pos, Math.min(0.35, 12 / Math.max(this.viewDist, 1))).setY(0);
  }

  // ---------------------------------------------------------------- input

  _userChanged() { if (this.onUserInput) this.onUserInput(); }

  _rotate(dx, dy) {
    const s = 0.0055;
    if (this.mode === 'orbit') {
      this.goal.az -= dx * s;
      this.goal.el = THREE.MathUtils.clamp(this.goal.el + dy * s, 0.03, 1.53);
    } else if (this.mode !== 'shot') {
      this.offGoal.az -= dx * s;
      this.offGoal.el = THREE.MathUtils.clamp(this.offGoal.el + dy * s, -0.6, 1.2);
    } else {
      this.setMode('orbit', { cut: true });
      this._rotate(dx, dy);
    }
    this._userChanged();
  }

  _zoom(f) {
    if (this.mode === 'orbit') { this.goal.dist = THREE.MathUtils.clamp(this.goal.dist * f, 2, 400); this.userZoom = true; }
    else if (this.mode !== 'shot') this.offGoal.zoom = THREE.MathUtils.clamp(this.offGoal.zoom * f, 0.2, 6);
    else { this.setMode('orbit', { cut: true }); this._zoom(f); }
    this._userChanged();
  }

  _pan(dx, dy) {
    if (this.mode !== 'orbit') this.setMode('orbit', { cut: true });
    const s = this.goal.dist * 0.0016;
    const right = new THREE.Vector3(Math.cos(this.az), 0, -Math.sin(this.az));
    const fwd = new THREE.Vector3(-Math.sin(this.az), 0, -Math.cos(this.az));
    this.goal.target.addScaledVector(right, -dx * s).addScaledVector(fwd, dy * s);
    this.follow = false;
    this._userChanged();
  }

  _bind() {
    const el = this.dom;
    const pointers = new Map();
    let mode = null, last = null, pinch = null;
    el.addEventListener('contextmenu', (e) => e.preventDefault());
    el.addEventListener('pointerdown', (e) => {
      if (!this.enabled) return;
      el.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (pointers.size === 1) {
        mode = e.button === 2 || e.button === 1 || e.shiftKey ? 'pan' : 'rotate';
        last = { x: e.clientX, y: e.clientY };
      } else if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        pinch = { d: Math.hypot(a.x - b.x, a.y - b.y), cx: (a.x + b.x) / 2, cy: (a.y + b.y) / 2 };
        mode = 'pinch';
      }
    });
    el.addEventListener('pointermove', (e) => {
      if (!pointers.has(e.pointerId)) return;
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (mode === 'pinch' && pointers.size >= 2) {
        const [a, b] = [...pointers.values()];
        const d = Math.hypot(a.x - b.x, a.y - b.y), cx = (a.x + b.x) / 2, cy = (a.y + b.y) / 2;
        if (pinch.d > 0) this._zoom(pinch.d / Math.max(d, 1));
        this._pan(cx - pinch.cx, cy - pinch.cy);
        pinch = { d, cx, cy };
      } else if (last) {
        const dx = e.clientX - last.x, dy = e.clientY - last.y;
        last = { x: e.clientX, y: e.clientY };
        if (mode === 'pan') this._pan(dx, dy); else this._rotate(dx, dy);
      }
    });
    const up = (e) => {
      pointers.delete(e.pointerId);
      if (pointers.size === 0) { mode = null; last = null; pinch = null; }
      else if (pointers.size === 1) { const p = [...pointers.values()][0]; last = { x: p.x, y: p.y }; mode = 'rotate'; }
    };
    el.addEventListener('pointerup', up);
    el.addEventListener('pointercancel', up);
    el.addEventListener('wheel', (e) => {
      if (!this.enabled) return;
      e.preventDefault();
      const dy = e.deltaMode === 1 ? e.deltaY * 16 : e.deltaY;
      this._zoom(Math.exp(dy * 0.0012));
    }, { passive: false });
    el.style.touchAction = 'none';
  }
}

/** does the ground segment a -> b (three.js coords) pass through a radio obstacle rectangle (sim coords)? */
function blocked(obstacles, a, b, pad = 0.5) {
  if (!obstacles || !obstacles.length) return false;
  const ax = a.x, ay = -a.z, bx = b.x, by = -b.z;
  for (const o of obstacles) {
    const x0 = o[0] - pad, y0 = o[1] - pad, x1 = o[2] + pad, y1 = o[3] + pad;
    let t0 = 0, t1 = 1;
    const dx = bx - ax, dy = by - ay;
    let hit = true;
    for (const [p, q] of [[-dx, ax - x0], [dx, x1 - ax], [-dy, ay - y0], [dy, y1 - ay]]) {
      if (Math.abs(p) < 1e-9) { if (q < 0) { hit = false; break; } continue; }
      const r = q / p;
      if (p < 0) { if (r > t1) { hit = false; break; } if (r > t0) t0 = r; } else { if (r < t0) { hit = false; break; } if (r < t1) t1 = r; }
    }
    if (hit && t0 <= t1) return true;
  }
  return false;
}

/** is the point p (three.js coords) inside a radio obstacle rectangle grown by pad (sim coords)? */
function inside(obstacles, p, pad = 0.3) {
  if (!obstacles) return false;
  const x = p.x, y = -p.z;
  return obstacles.some((o) => x > o[0] - pad && x < o[2] + pad && y > o[1] - pad && y < o[3] + pad);
}

/** distance along the ground ray p + t dir (three.js coords, dir unit) to the first obstacle, or maxD */
function rayHit(obstacles, p, dir, maxD) {
  let best = maxD;
  if (!obstacles) return best;
  const ox = p.x, oy = -p.z, dx = dir.x, dy = -dir.z;
  for (const o of obstacles) {
    let t0 = 0, t1 = maxD, ok = true;
    for (const [d, lo, hi, q] of [[dx, o[0], o[2], ox], [dy, o[1], o[3], oy]]) {
      if (Math.abs(d) < 1e-9) { if (q < lo || q > hi) { ok = false; break; } continue; }
      let a = (lo - q) / d, b = (hi - q) / d;
      if (a > b) [a, b] = [b, a];
      t0 = Math.max(t0, a); t1 = Math.min(t1, b);
      if (t0 > t1) { ok = false; break; }
    }
    if (ok && t0 < best) best = t0;
  }
  return best;
}
