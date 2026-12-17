// drag.js - edit the sandbox in 3D: drag handles on the ground plane (worker start / crossing point,
// tractor lane start / end) and scene props (move; Shift + drag rotates), with snapping and
// bounds, emitting change events.
//
// Pure functions first (no DOM, no three.js; unit tested in node: tools/test_sandbox.mjs), then
// DragController, which needs the browser and gets three.js injected (no import here, so the
// module loads in node).
//
// Coordinates: sim (x east, y north) <-> three (X = x, Z = -y, Y up). Headings in sim radians
// (CCW from +x), object.rotation.y = heading.
//
//   const dc = new DragController({ THREE, camera, dom: renderer.domElement, bounds, snap: 0.5,
//                                   getHandles: () => [...], onChange: (ev) => {...} });
//   dc.setEnabled(true);   // while enabled, a press on a handle drags it instead of orbiting
//
// A handle: { id, kind: 'point' | 'prop', x, y, heading?, rotatable?, radiusPx? }.
// onChange({ id, kind, x, y, heading, phase: 'start' | 'move' | 'end' }).

export const DEFAULT_BOUNDS = [-50, -50, 150, 110];
export const DEFAULT_SNAP = 0.5;                     // m
export const DEFAULT_ANGLE_SNAP = Math.PI / 12;      // 15 deg
const TAU = Math.PI * 2;

export const simToThree = (x, y, h = 0) => ({ x, y: h, z: -y });
export const threeToSim = (p) => ({ x: p.x, y: -p.z });
/** wrap an angle to [-pi, pi) (pi itself maps to -pi, the same heading) */
export function wrapAngle(a) { return ((((a + Math.PI) % TAU) + TAU) % TAU) - Math.PI; }

/** snap a value to a step (step <= 0: unchanged) */
export function snap(v, step = DEFAULT_SNAP) { return step > 0 ? Math.round(v / step) * step : v; }

/** snap an angle to a step and wrap it to [-pi, pi) */
export function snapAngle(a, step = DEFAULT_ANGLE_SNAP) { return wrapAngle(step > 0 ? Math.round(a / step) * step : a); }

/** clamp a sim point into [xmin, ymin, xmax, ymax] */
export function clampPoint(x, y, bounds = DEFAULT_BOUNDS) {
  return { x: Math.min(Math.max(x, bounds[0]), bounds[2]), y: Math.min(Math.max(y, bounds[1]), bounds[3]) };
}

/**
 * Intersect a ray (three coords, origin o, direction d) with the horizontal plane Y = h.
 * Returns the sim point {x, y} or null when the ray is parallel / points away from the plane.
 */
export function rayGround(o, d, h = 0) {
  if (Math.abs(d.y) < 1e-9) return null;
  const t = (h - o.y) / d.y;
  if (!(t > 0)) return null;
  return threeToSim({ x: o.x + d.x * t, z: o.z + d.z * t });
}

/** pointer (client px) -> normalised device coords for a DOM rect */
export function toNdc(clientX, clientY, rect) {
  return { x: ((clientX - rect.left) / rect.width) * 2 - 1, y: -(((clientY - rect.top) / rect.height) * 2 - 1) };
}

/**
 * Pick the handle nearest to the pointer in screen space. projected[i] = {x, y, visible} in
 * client px for handles[i]. Returns the index or -1 (nothing within its radiusPx / maxPx).
 */
export function pickHandle(handles, projected, px, py, maxPx = 22) {
  let best = -1, bestD = Infinity;
  for (let i = 0; i < handles.length; i++) {
    const p = projected[i];
    if (!p || p.visible === false) continue;
    const d = Math.hypot(p.x - px, p.y - py);
    const lim = handles[i].radiusPx || maxPx;
    if (d <= lim && d < bestD) { best = i; bestD = d; }
  }
  return best;
}

/**
 * New handle value for a drag. start = handle value at press {x, y, heading}, grab = ground point
 * at press, cur = ground point now (sim). mode 'move' keeps the grab offset; 'rotate' turns the
 * heading by the angle swept around the handle centre. Snapping + bounds applied.
 */
export function dragValue(start, grab, cur, { mode = 'move', step = DEFAULT_SNAP, angleStep = DEFAULT_ANGLE_SNAP, bounds = DEFAULT_BOUNDS } = {}) {
  if (mode === 'rotate') {
    const a0 = Math.atan2(grab.y - start.y, grab.x - start.x);
    const a1 = Math.atan2(cur.y - start.y, cur.x - start.x);
    return { x: start.x, y: start.y, heading: snapAngle((start.heading || 0) + wrapAngle(a1 - a0), angleStep) };
  }
  const c = clampPoint(snap(start.x + (cur.x - grab.x), step), snap(start.y + (cur.y - grab.y), step), bounds);
  return { x: c.x, y: c.y, heading: start.heading || 0 };
}

/** minimum separation rule (e.g. lane start / end >= 5 m apart): push b away from a along a->b */
export function keepApart(a, b, minDist) {
  const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy);
  if (d >= minDist) return { x: b.x, y: b.y };
  if (d < 1e-9) return { x: a.x + minDist, y: a.y };
  return { x: a.x + (dx / d) * minDist, y: a.y + (dy / d) * minDist };
}

/**
 * A dragged lane end p kept at least minDist from the other end AND inside the bounds:
 * keepApart, then clamp; if the clamp made the lane short again (p pushed against a border),
 * try the opposite side of the other end, then the four axis directions. Returns the first
 * candidate that satisfies both, else the clamped point (the server then answers 400).
 */
export function laneEnd(other, p, minDist, bounds = DEFAULT_BOUNDS) {
  const ok = (q) => Math.hypot(q.x - other.x, q.y - other.y) >= minDist - 1e-9;
  const c0 = clampPoint(p.x, p.y, bounds);
  if (ok(c0)) return c0;
  const a = keepApart(other, c0, minDist);
  const c1 = clampPoint(a.x, a.y, bounds);
  if (ok(c1)) return c1;
  const dx = a.x - other.x, dy = a.y - other.y, d = Math.hypot(dx, dy) || 1;
  const dirs = [[-dx / d, -dy / d], [1, 0], [-1, 0], [0, 1], [0, -1]];
  for (const [ux, uy] of dirs) {
    const q = clampPoint(other.x + ux * minDist, other.y + uy * minDist, bounds);
    if (ok(q)) return q;
  }
  return c1;
}

// ------------------------------------------------------------------ browser controller

export class DragController {
  /**
   * @param {object} o {THREE, camera, dom (canvas), getHandles: () => handle[], onChange,
   *   bounds, snap (m), angleSnap (rad), rotateKey: 'shift'|'alt'}
   */
  constructor(o) {
    this.o = { bounds: DEFAULT_BOUNDS, snap: DEFAULT_SNAP, angleSnap: DEFAULT_ANGLE_SNAP, rotateKey: 'shift', ...o };
    this.THREE = o.THREE;
    this.enabled = false;
    this.active = null;
    this.hover = -1;
    this._ray = new this.THREE.Raycaster();
    this._v = new this.THREE.Vector3();
    this._down = (e) => this._onDown(e);
    this._move = (e) => this._onMove(e);
    this._up = (e) => this._onUp(e);
    // capture phase on window: runs before the camera rig's canvas listener, so a press on a
    // handle never starts an orbit (camera.js is left unchanged)
    window.addEventListener('pointerdown', this._down, true);
    window.addEventListener('pointermove', this._move, true);
    window.addEventListener('pointerup', this._up, true);
    window.addEventListener('pointercancel', this._up, true);
  }

  setEnabled(on) { this.enabled = !!on; if (!on) this.active = null; this._cursor(''); }

  dispose() {
    window.removeEventListener('pointerdown', this._down, true);
    window.removeEventListener('pointermove', this._move, true);
    window.removeEventListener('pointerup', this._up, true);
    window.removeEventListener('pointercancel', this._up, true);
  }

  _cursor(c) { if (this.o.dom) this.o.dom.style.cursor = c; }

  /** client px -> sim ground point (or null) */
  groundAt(clientX, clientY) {
    const rect = this.o.dom.getBoundingClientRect();
    const ndc = toNdc(clientX, clientY, rect);
    this._ray.setFromCamera(new this.THREE.Vector2(ndc.x, ndc.y), this.o.camera);
    return rayGround(this._ray.ray.origin, this._ray.ray.direction, 0);
  }

  _project(handles) {
    const rect = this.o.dom.getBoundingClientRect();
    const cam = this.o.camera;
    return handles.map((h) => {
      const p = this._v.set(h.x, h.h || 0, -h.y).project(cam);
      return { x: rect.left + ((p.x + 1) / 2) * rect.width, y: rect.top + ((1 - p.y) / 2) * rect.height, visible: p.z > -1 && p.z < 1 };
    });
  }

  _onDown(e) {
    if (!this.enabled || e.button !== 0 || e.target !== this.o.dom) return;
    const handles = this.o.getHandles() || [];
    const i = pickHandle(handles, this._project(handles), e.clientX, e.clientY);
    if (i < 0) return;
    const h = handles[i];
    const grab = this.groundAt(e.clientX, e.clientY);
    if (!grab) return;
    const rot = h.rotatable && (this.o.rotateKey === 'alt' ? e.altKey : e.shiftKey);
    this.active = { h, grab, start: { x: h.x, y: h.y, heading: h.heading || 0 }, mode: rot ? 'rotate' : 'move', pointerId: e.pointerId };
    e.stopPropagation();
    e.preventDefault();
    this._emit('start', this.active.start);
  }

  _onMove(e) {
    if (!this.enabled) return;
    if (!this.active) {                              // hover feedback
      if (e.target !== this.o.dom || e.buttons) return;
      const handles = this.o.getHandles() || [];
      const i = pickHandle(handles, this._project(handles), e.clientX, e.clientY);
      if (i !== this.hover) { this.hover = i; this._cursor(i >= 0 ? (handles[i].rotatable ? 'move' : 'grab') : ''); }
      return;
    }
    if (e.pointerId !== this.active.pointerId) return;
    const cur = this.groundAt(e.clientX, e.clientY);
    if (!cur) return;
    e.stopPropagation();
    this._cursor('grabbing');
    const val = dragValue(this.active.start, this.active.grab, cur, { mode: this.active.mode, step: e.ctrlKey ? 0 : this.o.snap, angleStep: e.ctrlKey ? 0 : this.o.angleSnap, bounds: this.o.bounds });
    this._emit('move', val);
  }

  _onUp(e) {
    if (!this.active || e.pointerId !== this.active.pointerId) return;
    e.stopPropagation();
    const cur = this.groundAt(e.clientX, e.clientY);
    const val = cur ? dragValue(this.active.start, this.active.grab, cur, { mode: this.active.mode, step: e.ctrlKey ? 0 : this.o.snap, angleStep: e.ctrlKey ? 0 : this.o.angleSnap, bounds: this.o.bounds }) : this.active.start;
    this._emit('end', val);
    this.active = null;
    this._cursor('');
  }

  _emit(phase, val) {
    const h = this.active.h;
    if (this.o.onChange) this.o.onChange({ id: h.id, kind: h.kind, x: val.x, y: val.y, heading: val.heading, phase });
  }
}
