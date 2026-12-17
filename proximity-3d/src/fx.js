// fx.js - the visual explanation layer, all driven by the sampled proxsim state at time t
// (deterministic: same t -> same picture).
//
//   const fx = new Fx(scene, { smoke });             // one per SimView (compare mode has two)
//   fx.attach(timeline, actorSet);                   // per scenario
//   fx.update(state, t, camera, viewportPx);         // per frame
//   fx.setEnabled('pulses' | 'rings' | 'paths' | 'estimates' | 'ripples' | 'particles' | 'sitemap', on)
//   fx.setVisible(on); fx.dispose()
//   fx.rangeLabels -> [{key, pos: Vector3 (world), text}] for the HUD label layer
//
// Layers:
//   pulses     ranging packets armband -> receiver (UWB cyan; NLOS dashed orange; lost = none),
//              arrival sparks, receiver-to-receiver ranges between machines/anchors (map runs)
//   rings      protective distance S_p on the ground around the receivers (anti-aliased SDF decal,
//              pulsing edge, scanning wave), SLOW ring 1.5 S_p dashed, low glowing curtain at the
//              S_p edge; colour by command; fail-safe flashes red. Drawn as the receiver hull grown
//              by S_p (Minkowski sum: one smooth curve), not the union of 3 discs whose crossings
//              read as kinks on a big screen (m12); it is at most ~0.2 m wider than the union.
//              Decision ring (M5): when the command came from a check at another speed or with a
//              wider limit (SLOW checked at cruise, fallen worker 1.5 x S_p, hold), that limit is
//              drawn as a thin white-dashed ring with a label (rangeLabels kind 'ghost')
//   paths      swept footprint until a STOP issued now would complete (ground ribbon, chevrons),
//              predicted reachable disc of the worker
//   estimates  2-sigma ellipses of the estimated worker position, range-only rings, map nodes
//   ripples    alert ripple at the worker while a machine issues SLOW / STOP for them, fail-safe ripple
//   particles  exhaust puffs (tractors) and cooling mist (robot fan)
//   sitemap    construction site only (meta.sitemap): the UWB map on the ground (sitemap.js
//              SiteMapLayer) plus the anchors: surveyed = purple puck, crowd anchor = puck at the true
//              mount and its estimate ellipse (2 sigma) from frames[k].map, magenta while searching,
//              green once located. Pulses there: armband -> machine links as for any fleet, armband
//              -> anchor links only for the focus worker and workers within 1.5 x S_p of a machine.
//   help       construction drive only (frames[k].assist, sandbox/assist.js): a dashed line from
//              each helper to the fallen worker (amber on the way, green once with the worker) and
//              the dashed stop ring (1.2 m) around the fallen worker while down. Not a layer: it is
//              the story of the drive (hidden with the rest by setVisible(false)).

import * as THREE from '../vendor/three.module.min.js';
import { smokeTexture } from './proc.js';
import { SiteMapLayer, SM } from './sitemap.js';
import { assistOf, ASSIST_STOP_M } from './sandbox/assist.js';

export const FX_LAYERS = ['pulses', 'rings', 'paths', 'estimates', 'ripples', 'particles', 'sitemap'];
const WARNED = { beams: false, shapes: false };
export const CMD_HEX = ['#22c55e', '#f59e0b', '#ef4444'];
const col = (hex) => new THREE.Color(hex);
const CMD_COL = CMD_HEX.map(col);
const C = {
  uwb: col('#22d3ee'), nlos: col('#fb923c'), est: col('#67e8f9'), reach: col('#fbbf24'), map: col('#c084fc'),
  rr: col('#c4b5fd'), fail: col('#ff2d2d'), white: col('#ffffff'),
  help: col('#fbbf24'), helpOk: col('#22c55e'),
};
const TRAVEL = 0.2;   // s, packet flight (visual)
const LINGER = 0.22;  // s, beam fades after arrival
const LIFE = TRAVEL + LINGER;

// ------------------------------------------------------------------ beams (screen-space width)

const BEAM_VERT = /* glsl */`
attribute vec2 aCorner;
attribute vec3 iA; attribute vec3 iB; attribute vec4 iP; attribute vec3 iC;
uniform vec2 uRes;
varying float vS; varying float vSide; varying vec4 vP; varying float vLen; varying vec3 vC;
void main() {
  vec4 ca = projectionMatrix * viewMatrix * vec4(iA, 1.0);
  vec4 cb = projectionMatrix * viewMatrix * vec4(iB, 1.0);
  vS = aCorner.x; vSide = aCorner.y; vP = iP; vC = iC;
  if (ca.w <= 0.05 || cb.w <= 0.05 || iP.y <= 0.0) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); vLen = 0.0; return; }
  vec2 sa = ca.xy / ca.w, sb = cb.xy / cb.w;
  vec2 d = (sb - sa) * uRes * 0.5;
  float L = length(d);
  vec2 dir = L > 1e-3 ? d / L : vec2(1.0, 0.0);
  vec2 n = vec2(-dir.y, dir.x);
  vec4 c = mix(ca, cb, aCorner.x);
  c.xy += n * aCorner.y * iP.w * 2.0 / uRes * c.w;
  vLen = L;
  gl_Position = c;
}`;
const BEAM_FRAG = /* glsl */`
varying float vS; varying float vSide; varying vec4 vP; varying float vLen; varying vec3 vC;
void main() {
  float head = vP.x;          // packet position 0..1 (>1 after arrival)
  float alpha = vP.y;
  float dashed = vP.z;
  float edge = 1.0 - smoothstep(0.35, 1.0, abs(vSide));
  float behind = step(vS, min(head, 1.0));
  float px = (head - vS) * vLen;                  // pixels behind the head
  float trail = behind * exp(-max(px, 0.0) / 70.0);
  float gq = (vS - min(head, 1.0)) * vLen / 7.0;
  float glow = exp(-gq * gq) * step(head, 1.05);
  float dash = dashed > 0.5 ? step(0.45, fract(vS * vLen / 16.0)) : 1.0;
  float a = (0.34 * behind * dash + 0.75 * trail * dash + 1.0 * glow) * edge * alpha;
  if (a < 0.004) discard;
  gl_FragColor = vec4(vC * (1.0 + 1.6 * glow + 0.5 * trail), clamp(a, 0.0, 1.0));
}`;

class Beams {
  constructor(max = 640) {
    this.max = max;
    const g = new THREE.InstancedBufferGeometry();
    g.setAttribute('aCorner', new THREE.Float32BufferAttribute([0, -1, 1, -1, 1, 1, 0, 1], 2));
    g.setIndex([0, 1, 2, 0, 2, 3]);
    this.a = new THREE.InstancedBufferAttribute(new Float32Array(max * 3), 3);
    this.b = new THREE.InstancedBufferAttribute(new Float32Array(max * 3), 3);
    this.p = new THREE.InstancedBufferAttribute(new Float32Array(max * 4), 4);
    this.c = new THREE.InstancedBufferAttribute(new Float32Array(max * 3), 3);
    for (const at of [this.a, this.b, this.p, this.c]) at.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('iA', this.a); g.setAttribute('iB', this.b); g.setAttribute('iP', this.p); g.setAttribute('iC', this.c);
    g.instanceCount = 0;
    this.uniforms = { uRes: { value: new THREE.Vector2(1920, 1080) } };
    this.mesh = new THREE.Mesh(g, new THREE.ShaderMaterial({
      vertexShader: BEAM_VERT, fragmentShader: BEAM_FRAG, uniforms: this.uniforms,
      transparent: true, depthWrite: false, depthTest: true, blending: THREE.NormalBlending,
    }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 20;
    this.n = 0;
  }
  begin() { this.n = 0; }
  push(A, B, head, alpha, dashed, widthPx, color) {
    if (this.n >= this.max) {
      if (!WARNED.beams) { WARNED.beams = true; console.warn(`Beams cap: ${this.max} ranging beams in one frame, the rest are not drawn`); }
      return;
    }
    const i = this.n++;
    this.a.setXYZ(i, A.x, A.y, A.z); this.b.setXYZ(i, B.x, B.y, B.z);
    this.p.setXYZW(i, head, alpha, dashed, widthPx);
    this.c.setXYZ(i, color.r, color.g, color.b);
  }
  end() {
    this.mesh.geometry.instanceCount = this.n;
    for (const at of [this.a, this.b, this.p, this.c]) { at.clearUpdateRanges(); at.addUpdateRange(0, this.n * at.itemSize); at.needsUpdate = true; }
  }
}

// ------------------------------------------------------------------ billboards (sparks, particles)

const BB_VERT = /* glsl */`
attribute vec2 aCorner;
attribute vec4 iPos;   // xyz, size (world m)
attribute vec4 iCol;   // rgb, alpha
attribute vec2 iRot;   // rotation, kind (0 = texture puff, 1 = ring spark, 2 = soft dot)
varying vec2 vUv; varying vec4 vCol; varying float vKind;
void main() {
  vec4 mv = viewMatrix * vec4(iPos.xyz, 1.0);
  float c = cos(iRot.x), s = sin(iRot.x);
  vec2 q = vec2(c * aCorner.x - s * aCorner.y, s * aCorner.x + c * aCorner.y);
  mv.xy += q * iPos.w;
  vUv = aCorner * 0.5 + 0.5; vCol = iCol; vKind = iRot.y;
  gl_Position = projectionMatrix * mv;
}`;
const BB_FRAG = /* glsl */`
uniform sampler2D uTex;
varying vec2 vUv; varying vec4 vCol; varying float vKind;
void main() {
  float a;
  vec3 c = vCol.rgb;
  if (vKind < 0.5) { a = texture2D(uTex, vUv).a; }
  else if (vKind < 1.5) {
    float r = length(vUv - 0.5) * 2.0;
    a = smoothstep(0.62, 0.8, r) * (1.0 - smoothstep(0.86, 1.0, r)) + 0.5 * exp(-r * r * 9.0);
    c *= 1.6;
  } else { float r = length(vUv - 0.5) * 2.0; a = exp(-r * r * 4.0) * step(r, 1.0); }
  a *= vCol.a;
  if (a < 0.003) discard;
  gl_FragColor = vec4(c, a);
}`;

class Billboards {
  constructor(max, tex, blending = THREE.NormalBlending) {
    this.max = max;
    const g = new THREE.InstancedBufferGeometry();
    g.setAttribute('aCorner', new THREE.Float32BufferAttribute([-1, -1, 1, -1, 1, 1, -1, 1], 2));
    g.setIndex([0, 1, 2, 0, 2, 3]);
    this.pos = new THREE.InstancedBufferAttribute(new Float32Array(max * 4), 4);
    this.col = new THREE.InstancedBufferAttribute(new Float32Array(max * 4), 4);
    this.rot = new THREE.InstancedBufferAttribute(new Float32Array(max * 2), 2);
    for (const at of [this.pos, this.col, this.rot]) at.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('iPos', this.pos); g.setAttribute('iCol', this.col); g.setAttribute('iRot', this.rot);
    g.instanceCount = 0;
    this.mesh = new THREE.Mesh(g, new THREE.ShaderMaterial({
      vertexShader: BB_VERT, fragmentShader: BB_FRAG, uniforms: { uTex: { value: tex } },
      transparent: true, depthWrite: false, blending,
    }));
    this.mesh.frustumCulled = false;
    this.n = 0;
  }
  begin() { this.n = 0; }
  push(x, y, z, size, color, alpha, rot = 0, kind = 0) {
    if (this.n >= this.max) return;
    const i = this.n++;
    this.pos.setXYZW(i, x, y, z, size);
    this.col.setXYZW(i, color.r, color.g, color.b, alpha);
    this.rot.setXY(i, rot, kind);
  }
  end() {
    this.mesh.geometry.instanceCount = this.n;
    for (const at of [this.pos, this.col, this.rot]) { at.clearUpdateRanges(); at.addUpdateRange(0, this.n * at.itemSize); at.needsUpdate = true; }
  }
}

// ------------------------------------------------------------------ ground shapes (instanced quads)

const GS_VERT = /* glsl */`
attribute vec2 aCorner;
attribute vec4 iGeo;   // centre x, centre z (three), semi-axis a, semi-axis b
attribute vec4 iCol;   // rgb, alpha
attribute vec4 iPar;   // angle, type, edge width (m), height
varying vec2 vL; varying vec4 vCol; varying vec4 vPar; varying vec2 vAx; varying float vPad;
void main() {
  float edge = iPar.z;
  float pad = 1.0 + (edge + 0.35) / max(min(iGeo.z, iGeo.w), 0.05);
  vec2 l = aCorner * pad;
  float c = cos(iPar.x), s = sin(iPar.x);
  vec2 o = vec2(l.x * iGeo.z, l.y * iGeo.w);
  // sim angle (CCW from +x) -> three: z = -y
  vec2 w = vec2(c * o.x - s * o.y, -(s * o.x + c * o.y));
  vec3 p = vec3(iGeo.x + w.x, iPar.w, iGeo.y + w.y);
  vL = l; vCol = iCol; vPar = iPar; vAx = iGeo.zw; vPad = pad;
  gl_Position = projectionMatrix * viewMatrix * vec4(p, 1.0);
}`;
const GS_FRAG = /* glsl */`
uniform float uTime;
varying vec2 vL; varying vec4 vCol; varying vec4 vPar; varying vec2 vAx; varying float vPad;
void main() {
  float type = vPar.y;
  float r = length(vL);
  float reff = length(vL * vAx) / max(r, 1e-4);      // metres per unit radius in this direction
  float d = (r - 1.0) * reff;                          // signed metres to the boundary
  float aa = fwidth(d) * 1.1 + 1e-4;
  float ew = vPar.z;
  float a = 0.0;
  vec3 c = vCol.rgb;
  if (type < 0.5) {                     // disc: fill + edge
    float inside = 1.0 - smoothstep(-aa, aa, d);
    float edge = (1.0 - smoothstep(ew * 0.5, ew * 0.5 + aa, abs(d + ew * 0.5)));
    a = inside * 0.22 + edge * 0.85;
  } else if (type < 1.5) {              // ellipse outline + centre dot
    float edge = 1.0 - smoothstep(ew * 0.5, ew * 0.5 + aa, abs(d));
    float inside = 1.0 - smoothstep(-aa, aa, d);
    float dot = 1.0 - smoothstep(0.16, 0.16 + fwidth(r * reff) + 1e-4, r * reff);
    a = edge * 0.95 + inside * 0.10 + dot;
  } else if (type < 2.5) {              // dashed ring
    float edge = 1.0 - smoothstep(ew * 0.5, ew * 0.5 + aa, abs(d));
    float ang = atan(vL.y, vL.x);
    float dash = step(0.5, fract(ang * vAx.x / 1.1));
    a = edge * dash * 0.9;
  } else {                              // ripple: soft ring
    float eq = d / max(ew, 0.02);
    float edge = exp(-eq * eq);
    a = edge;
  }
  a *= vCol.a;
  if (a < 0.004) discard;
  gl_FragColor = vec4(c * 1.15, clamp(a, 0.0, 1.0));
}`;

class GroundShapes {
  constructor(max = 256) {
    this.max = max;
    const g = new THREE.InstancedBufferGeometry();
    g.setAttribute('aCorner', new THREE.Float32BufferAttribute([-1, -1, 1, -1, 1, 1, -1, 1], 2));
    g.setIndex([0, 2, 1, 0, 3, 2]);
    this.geo = new THREE.InstancedBufferAttribute(new Float32Array(max * 4), 4);
    this.col = new THREE.InstancedBufferAttribute(new Float32Array(max * 4), 4);
    this.par = new THREE.InstancedBufferAttribute(new Float32Array(max * 4), 4);
    for (const at of [this.geo, this.col, this.par]) at.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('iGeo', this.geo); g.setAttribute('iCol', this.col); g.setAttribute('iPar', this.par);
    g.instanceCount = 0;
    this.uniforms = { uTime: { value: 0 } };
    this.mesh = new THREE.Mesh(g, new THREE.ShaderMaterial({
      vertexShader: GS_VERT, fragmentShader: GS_FRAG, uniforms: this.uniforms, transparent: true, depthWrite: false,
      side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4,
    }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 6;
    this.n = 0;
  }
  begin() { this.n = 0; }
  /** sim centre (x, y), semi-axes a, b (m), sim angle, type 0 disc / 1 ellipse / 2 dashed ring / 3 ripple */
  push(x, y, a, b, angle, type, color, alpha, edge = 0.12, h = 0.06) {
    if (this.n >= this.max) {
      if (!WARNED.shapes) { WARNED.shapes = true; console.warn(`Ground shapes cap: ${this.max} shapes in one frame, the rest are not drawn`); }
      return;
    }
    const i = this.n++;
    this.geo.setXYZW(i, x, -y, a, b);
    this.col.setXYZW(i, color.r, color.g, color.b, alpha);
    this.par.setXYZW(i, angle, type, edge, h);
  }
  end() {
    this.mesh.geometry.instanceCount = this.n;
    for (const at of [this.geo, this.col, this.par]) { at.clearUpdateRanges(); at.addUpdateRange(0, this.n * at.itemSize); at.needsUpdate = true; }
  }
}

// ------------------------------------------------------------------ protective ring decal (per vehicle)

const RING_VERT = /* glsl */`
varying vec2 vW;
void main() {
  vec4 w = modelMatrix * vec4(position, 1.0);
  vW = vec2(w.x, -w.z);
  gl_Position = projectionMatrix * viewMatrix * w;
}`;
const RING_FRAG = /* glsl */`
uniform vec2 uRx[3]; uniform int uN; uniform float uR; uniform float uSlow; uniform vec3 uColor;
uniform float uTime; uniform float uFail; uniform float uAlpha; uniform vec2 uC; uniform float uPreview;
uniform float uGhost;
varying vec2 vW;
float segD(vec2 p, vec2 a, vec2 b) { vec2 ab = b - a; float h = clamp(dot(p - a, ab) / max(dot(ab, ab), 1e-6), 0.0, 1.0); return length(p - a - ab * h); }
float crs(vec2 a, vec2 b) { return a.x * b.y - a.y * b.x; }
// distance to the convex hull of the receivers (0 inside)
float hullD(vec2 p) {
  if (uN <= 1) return length(p - uRx[0]);
  if (uN == 2) return segD(p, uRx[0], uRx[1]);
  vec2 a = uRx[0], b = uRx[1], c = uRx[2];
  float s1 = crs(b - a, p - a), s2 = crs(c - b, p - b), s3 = crs(a - c, p - c);
  if ((s1 >= 0.0 && s2 >= 0.0 && s3 >= 0.0) || (s1 <= 0.0 && s2 <= 0.0 && s3 <= 0.0)) return 0.0;
  return min(segD(p, a, b), min(segD(p, b, c), segD(p, c, a)));
}
void main() {
  float dm = hullD(vW);
  float d = dm - uR;
  float aa = fwidth(d) * 1.2 + 1e-4;
  float bw = 0.42;
  float band = smoothstep(-bw - aa, -bw, d) * (1.0 - smoothstep(-aa * 0.5, aa * 0.5, d));
  float inside = 1.0 - smoothstep(-aa, aa, d);
  float fill = inside * (0.05 + 0.13 * exp(d * 0.45));
  float wave = fract(uTime / 1.8);
  float wd = abs(dm - wave * uR);
  float waveA = inside * (1.0 - smoothstep(0.0, 0.55 + aa, wd)) * 0.28 * (1.0 - wave);
  float ds = dm - uR * uSlow;
  float aas = fwidth(ds) * 1.2 + 1e-4;
  float slowLine = 1.0 - smoothstep(0.07, 0.07 + aas, abs(ds));
  float ang = atan(vW.y - uC.y, vW.x - uC.x);
  float dashN = floor(uR * uSlow * 6.2832 / 1.6);
  float dash = step(0.42, fract(ang / 6.2832 * dashN));
  float slowFill = (1.0 - smoothstep(-aas, aas, ds)) * (1.0 - inside) * 0.035;
  float pulse = 0.85 + 0.15 * sin(uTime * 5.0);
  vec3 c = uColor;
  float flash = uFail * step(0.5, fract(uTime * 2.5));
  c = mix(c, vec3(1.0, 0.08, 0.06), uFail * (0.6 + 0.4 * flash));
  float prevDash = uPreview > 0.5 ? step(0.5, fract(ang / 6.2832 * floor(uR * 6.2832 / 0.9))) : 1.0;
  // decision ring: thin, short white dashes over a faint colour line
  float ghostA = 0.0;
  if (uGhost > 0.0) {
    float dg = dm - uGhost;
    float aag = fwidth(dg) * 1.2 + 1e-4;
    float gl = 1.0 - smoothstep(0.09, 0.09 + aag, abs(dg));
    float gdash = step(0.45, fract(ang / 6.2832 * floor(uGhost * 6.2832 / 0.8)));
    ghostA = gl * (0.35 + 0.6 * gdash);
  }
  float a = band * (0.95 * pulse) * prevDash + fill + waveA + slowLine * 0.6 * dash + slowFill;
  a *= uAlpha * (1.0 + 0.35 * flash);
  vec3 col = c * (1.0 + 0.35 * band);
  if (ghostA > 0.0) { col = mix(col, vec3(1.0), ghostA / max(a + ghostA, 1e-3) * 0.85); a = max(a, ghostA * uAlpha); }
  if (a < 0.003) discard;
  gl_FragColor = vec4(col, clamp(a, 0.0, 1.0));
}`;

const CURTAIN_VERT = /* glsl */`
attribute float aV;
varying float vV;
void main() { vV = aV; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`;
const CURTAIN_FRAG = /* glsl */`
uniform vec3 uColor; uniform float uAlpha; uniform float uTime; uniform float uFail;
varying float vV;
void main() {
  float a = pow(clamp(1.0 - vV, 0.0, 1.0), 1.8) * 0.34;
  float scan = 0.5 + 0.5 * sin(vV * 18.0 - uTime * 6.0);
  a *= 0.8 + 0.2 * scan;
  vec3 c = mix(uColor, vec3(1.0, 0.08, 0.06), uFail);
  gl_FragColor = vec4(c * 1.05, a * uAlpha);
}`;

const CURTAIN_SEG = 160;

class VehicleRing {
  constructor() {
    this.uniforms = {
      uRx: { value: [new THREE.Vector2(), new THREE.Vector2(), new THREE.Vector2()] }, uN: { value: 1 },
      uR: { value: 10 }, uSlow: { value: 1.5 }, uColor: { value: CMD_COL[0].clone() }, uTime: { value: 0 },
      uFail: { value: 0 }, uAlpha: { value: 1 }, uC: { value: new THREE.Vector2() }, uPreview: { value: 0 },
      uGhost: { value: 0 },
    };
    const g = new THREE.PlaneGeometry(1, 1);
    g.rotateX(-Math.PI / 2);
    this.decal = new THREE.Mesh(g, new THREE.ShaderMaterial({
      vertexShader: RING_VERT, fragmentShader: RING_FRAG, uniforms: this.uniforms, transparent: true, depthWrite: false,
      polygonOffset: true, polygonOffsetFactor: -6, polygonOffsetUnits: -6,
    }));
    this.decal.renderOrder = 5;
    this.decal.frustumCulled = false;
    // curtain
    const n = CURTAIN_SEG;
    const pos = new Float32Array((n + 1) * 2 * 3), v = new Float32Array((n + 1) * 2), idx = [];
    for (let i = 0; i <= n; i++) { v[i * 2] = 0; v[i * 2 + 1] = 1; if (i < n) { const k = i * 2; idx.push(k, k + 1, k + 2, k + 1, k + 3, k + 2); } }
    const cg = new THREE.BufferGeometry();
    cg.setAttribute('position', new THREE.BufferAttribute(pos, 3).setUsage(THREE.DynamicDrawUsage));
    cg.setAttribute('aV', new THREE.BufferAttribute(v, 1));
    cg.setIndex(idx);
    this.cu = { uColor: { value: CMD_COL[0].clone() }, uAlpha: { value: 1 }, uTime: this.uniforms.uTime, uFail: this.uniforms.uFail };
    this.curtain = new THREE.Mesh(cg, new THREE.ShaderMaterial({
      vertexShader: CURTAIN_VERT, fragmentShader: CURTAIN_FRAG, uniforms: this.cu, transparent: true, depthWrite: false,
      side: THREE.DoubleSide,
    }));
    this.curtain.frustumCulled = false;
    this.curtain.renderOrder = 7;
    this.group = new THREE.Group();
    this.group.add(this.decal, this.curtain);
  }

  /** rx: [[x, y] sim], R: S_p, slow factor, colour, t, fail 0/1, curtainHeight, ghost radius (0 = none) */
  set(rx, R, slow, color, t, fail, curtainH = 0.6, ghost = 0) {
    const u = this.uniforms;
    let cx = 0, cy = 0;
    const n = Math.min(3, rx.length);
    for (let i = 0; i < n; i++) { u.uRx.value[i].set(rx[i][0], rx[i][1]); cx += rx[i][0]; cy += rx[i][1]; }
    cx /= n; cy /= n;
    u.uN.value = n; u.uR.value = R; u.uSlow.value = slow; u.uTime.value = t; u.uFail.value = fail; u.uGhost.value = ghost || 0;
    u.uC.value.set(cx, cy);
    u.uColor.value.copy(color);
    let spread = 0;
    for (let i = 0; i < n; i++) spread = Math.max(spread, Math.hypot(rx[i][0] - cx, rx[i][1] - cy));
    const half = Math.max(R * slow, ghost || 0) + spread + 1.2;
    this.decal.position.set(cx, 0.045, -cy);
    this.decal.scale.set(half * 2, 1, half * 2);
    // curtain along the hull + S_p boundary (convex, star-shaped around the centroid)
    this.cu.uColor.value.copy(color);
    const pos = this.curtain.geometry.attributes.position;
    for (let i = 0; i <= CURTAIN_SEG; i++) {
      const a = (i / CURTAIN_SEG) * Math.PI * 2;
      const ux = Math.cos(a), uy = Math.sin(a);
      const rr = hullRay(rx, n, cx, cy, ux, uy, R, R + spread + 1);
      const x = cx + ux * rr, z = -(cy + uy * rr);
      pos.setXYZ(i * 2, x, 0.04, z);
      pos.setXYZ(i * 2 + 1, x, curtainH, z);
    }
    pos.needsUpdate = true;
  }
}

/** distance from (px, py) to the convex hull of the first n points of rx (0 inside); same as the shader */
export function hullDist(rx, n, px, py) {
  const seg = (ax, ay, bx, by) => { const abx = bx - ax, aby = by - ay; const h = Math.min(1, Math.max(0, ((px - ax) * abx + (py - ay) * aby) / Math.max(abx * abx + aby * aby, 1e-9))); return Math.hypot(px - ax - abx * h, py - ay - aby * h); };
  if (n <= 1) return Math.hypot(px - rx[0][0], py - rx[0][1]);
  if (n === 2) return seg(rx[0][0], rx[0][1], rx[1][0], rx[1][1]);
  const [a, b, c] = rx;
  const cr = (ox, oy, ux, uy, vx, vy) => (ux - ox) * (vy - oy) - (uy - oy) * (vx - ox);
  const s1 = cr(a[0], a[1], b[0], b[1], px, py), s2 = cr(b[0], b[1], c[0], c[1], px, py), s3 = cr(c[0], c[1], a[0], a[1], px, py);
  if ((s1 >= 0 && s2 >= 0 && s3 >= 0) || (s1 <= 0 && s2 <= 0 && s3 <= 0)) return 0;
  return Math.min(seg(a[0], a[1], b[0], b[1]), seg(b[0], b[1], c[0], c[1]), seg(c[0], c[1], a[0], a[1]));
}
/** distance along the ray (cx, cy) + t (ux, uy) to the hull-offset boundary at radius R (bisection) */
export function hullRay(rx, n, cx, cy, ux, uy, R, tMax) {
  let lo = 0, hi = Math.max(tMax, R + 1);
  for (let it = 0; it < 22; it++) { const m = (lo + hi) / 2; if (hullDist(rx, n, cx + ux * m, cy + uy * m) < R) lo = m; else hi = m; }
  return (lo + hi) / 2;
}

// ------------------------------------------------------------------ swept path ribbon (per vehicle)

const SWEEP_VERT = /* glsl */`
attribute float aEdge;
varying float vE; varying vec2 vW;
void main() { vE = aEdge; vec4 w = modelMatrix * vec4(position, 1.0); vW = vec2(w.x, -w.z); gl_Position = projectionMatrix * viewMatrix * w; }`;
const SWEEP_FRAG = /* glsl */`
uniform vec3 uColor; uniform float uTime; uniform vec2 uFwd; uniform float uAlpha;
varying float vE; varying vec2 vW;
void main() {
  float aa = fwidth(vE) * 1.5 + 1e-4;
  float line = 1.0 - smoothstep(0.0, aa * 1.6, 1.0 - vE);
  float s = dot(vW, uFwd) * 0.9 - uTime * 2.2;
  float chev = step(0.62, fract(s));
  float a = 0.10 + 0.14 * chev + line * 0.85;
  gl_FragColor = vec4(uColor * (1.0 + line * 0.6), a * uAlpha);
}`;

class SweepRibbon {
  constructor(maxPts = 48) {
    this.max = maxPts;
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array((maxPts + 1) * 3), 3).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('aEdge', new THREE.BufferAttribute(new Float32Array(maxPts + 1), 1));
    const idx = new Uint16Array(maxPts * 3);
    g.setIndex(new THREE.BufferAttribute(idx, 1).setUsage(THREE.DynamicDrawUsage));
    this.u = { uColor: { value: new THREE.Color('#fde68a') }, uTime: { value: 0 }, uFwd: { value: new THREE.Vector2(1, 0) }, uAlpha: { value: 1 } };
    this.mesh = new THREE.Mesh(g, new THREE.ShaderMaterial({
      vertexShader: SWEEP_VERT, fragmentShader: SWEEP_FRAG, uniforms: this.u, transparent: true, depthWrite: false,
      side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -5, polygonOffsetUnits: -5,
    }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 4;
  }
  set(flat, heading, color, t) {
    const n = Math.min(this.max, flat.length / 2);
    const g = this.mesh.geometry;
    const pos = g.attributes.position, e = g.attributes.aEdge, idx = g.index;
    let cx = 0, cy = 0;
    for (let i = 0; i < n; i++) { cx += flat[i * 2]; cy += flat[i * 2 + 1]; }
    cx /= n; cy /= n;
    pos.setXYZ(0, cx, 0.05, -cy); e.setX(0, 0);
    for (let i = 0; i < n; i++) { pos.setXYZ(i + 1, flat[i * 2], 0.05, -flat[i * 2 + 1]); e.setX(i + 1, 1); }
    for (let i = 0; i < n; i++) { idx.setXYZ(i * 3, 0, i + 1, ((i + 1) % n) + 1); }
    g.setDrawRange(0, n * 3);
    pos.needsUpdate = true; e.needsUpdate = true; idx.needsUpdate = true;
    this.u.uColor.value.copy(color); this.u.uTime.value = t;
    this.u.uFwd.value.set(Math.cos(heading), Math.sin(heading));
    this.mesh.visible = n >= 3;
  }
}

// ------------------------------------------------------------------ Fx

let SMOKE = null;

/**
 * Drawn 2-sigma semi-axes of an estimate: a range-only fix is a long thin sliver (one direction is
 * barely observed). Drawn as is it reads as a rendering glitch, so the major axis is capped at 3 m
 * and the minor axis kept >= max(0.3 m, major / 4). The exported numbers are unchanged.
 */
export function estAxes(a, b) {
  const A = Math.min(Math.max(a, 0.3), 3);
  const B = Math.min(A, Math.max(b, 0.3, A / 4));
  return [A, B];
}

/**
 * Drawn centre of a worker's reach disc. The exported centre is the machine's raw position estimate,
 * which hops 1-6 m between 10 Hz fixes (a range-only fix barely observes one direction; single
 * frames even land off the field). Drawn as is, the big disc jumps around a worker who lies still
 * and reads as a rendering glitch. Display only: a recency-weighted mean over the last REACH_WIN
 * frames (fixes with an unobservable direction, a >= 20 m, and points > 3 m from the window median
 * dropped), blended between frame k and k+1 so it moves continuously. Pure function of the data and
 * t. The exported numbers and the decision are unchanged.
 */
const REACH_WIN = 20;   // frames (1 s at 20 Hz)
function reachMean(frames, k, wj) {
  const xs = [], ys = [], ws = [];
  for (let q = Math.max(0, k - REACH_WIN + 1), i = 1; q <= k; q++, i++) {
    const fr = frames[q];
    const r = fr.reach && fr.reach.find((e) => e[0] === wj);
    if (!r || !Number.isFinite(r[1]) || !Number.isFinite(r[2])) continue;
    const e = fr.est && fr.est.find((z) => z[0] === wj);
    if (e && e[4] >= 20) continue;
    xs.push(r[1]); ys.push(r[2]); ws.push(i);
  }
  if (!xs.length) return null;
  const med = (a) => { const b = [...a].sort((p, q) => p - q); const m = b.length >> 1; return b.length % 2 ? b[m] : (b[m - 1] + b[m]) / 2; };
  const mx = med(xs), my = med(ys);
  let sx = 0, sy = 0, sw = 0;
  for (let i = 0; i < xs.length; i++) {
    if (Math.hypot(xs[i] - mx, ys[i] - my) > 3) continue;
    sx += xs[i] * ws[i]; sy += ys[i] * ws[i]; sw += ws[i];
  }
  return sw > 0 ? [sx / sw, sy / sw] : [mx, my];
}
const REACH_BOX = 4;    // frames (0.2 s): second stage, spreads an inlier-set change over ~6 video frames
export function reachCentre(tl, k, f, wj) {
  if (!reachMean(tl.frames, k, wj)) return null;          // no disc in this frame: none drawn
  const M = new Map();
  const m = (q) => { if (q < 0 || q >= tl.n) return null; if (!M.has(q)) M.set(q, reachMean(tl.frames, q, wj)); return M.get(q); };
  let sx = 0, sy = 0, sw = 0;
  for (let j = 0; j < REACH_BOX; j++) {
    const a = m(k - j), b = m(k - j + 1) || a;
    if (!a) continue;
    sx += a[0] + (b[0] - a[0]) * f; sy += a[1] + (b[1] - a[1]) * f; sw++;
  }
  return [sx / sw, sy / sw];
}

export class Fx {
  constructor(scene) {
    this.scene = scene;
    this.root = new THREE.Group();
    this.root.name = 'fx';
    scene.add(this.root);
    if (!SMOKE) SMOKE = smokeTexture(128, 81);
    this.beams = new Beams(720);
    this.sparks = new Billboards(320, SMOKE, THREE.AdditiveBlending);
    this.particles = new Billboards(900, SMOKE, THREE.NormalBlending);
    this.particles.mesh.renderOrder = 15;
    this.sparks.mesh.renderOrder = 21;
    this.shapes = new GroundShapes(400);
    this.root.add(this.beams.mesh, this.sparks.mesh, this.particles.mesh, this.shapes.mesh);
    this.rings = [];
    this.sweeps = [];
    this.enabled = Object.fromEntries(FX_LAYERS.map((k) => [k, true]));
    this.rangeLabels = [];
    this.tl = null;
    this._v = [new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3()];
    this._pose = {};
    // presentation focus (director.js): { anchors: [id..], border: bool } -> ripples under those
    // anchors, a brighter border line; null = none
    this.focus = null;
  }

  /** site: the SiteMapData of a construction run (sitemap.js), else null */
  attach(timeline, actorSet, site = null) {
    this.tl = timeline;
    this.actors = actorSet;
    for (const r of this.rings) this.root.remove(r.group);
    for (const s of this.sweeps) this.root.remove(s.mesh);
    if (this.siteLayer) { this.root.remove(this.siteLayer.mesh); this.siteLayer.dispose(); this.siteLayer = null; }
    this.site = site && site.ok ? site : null;
    this.isSite = (((timeline.meta.scenario_meta || {}).theme) || 'farm') === 'construction';
    if (this.site) { this.siteLayer = new SiteMapLayer(this.site); this.root.add(this.siteLayer.mesh); }
    this.siteCol = { surveyed: col(SM.surveyed), searching: col(SM.searching), located: col(SM.located) };
    // site border in 3D: a dashed purple line between the surveyed corner anchors, at the height of
    // their modules on the floodlight masts (the big map draws the same outline)
    this.border3d = null;
    if (this.site && this.site.border) {
      const st = (timeline.meta.scenario_meta || {}).site || {}, hosts = st.anchor_hosts || {};
      const am = new Map((timeline.meta.anchors || []).map((a) => [a[0], a]));
      const pts = (st.border_anchors || []).map((id) => { const a = am.get(id); return a ? new THREE.Vector3(a[1], (hosts[id] && hosts[id].h) || 4, -a[2]) : null; });
      if (pts.length >= 3 && pts.every(Boolean)) this.border3d = pts;
    }
    this.rings = timeline.meta.vehicles.map(() => { const r = new VehicleRing(); this.root.add(r.group); return r; });
    this.sweeps = timeline.meta.vehicles.map(() => { const s = new SweepRibbon(); this.root.add(s.mesh); return s; });
    this.slowFactor = timeline.meta.params?.SLOW_FACTOR ?? 1.5;
    this.safety = timeline.meta.safety !== false;
  }

  setEnabled(name, on) { if (name in this.enabled) this.enabled[name] = !!on; }
  setVisible(on) { this.root.visible = !!on; }

  dispose() {
    this.scene.remove(this.root);
    this.root.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material && o.material.dispose) o.material.dispose(); });
  }

  /** tag world position of worker j */
  tagWorld(s, j, out) {
    const a = this.actors && this.actors.humans[j];
    if (a && a.getTagWorld && a.getTagWorld(out)) return out;
    const w = s.workers[j];
    const h = w.fallen ? 0.22 + (1 - w.fallT) * 1.1 : 1.32 * ((w.spec.height || 1.7) / 1.7);
    return out.set(w.tagX, h, -w.tagY);
  }

  /** world position of receiver rxIdx (vehicle mount via the actor's markers, or anchor) */
  rxWorld(s, rxIdx, out) {
    const r = this.tl.receivers[rxIdx];
    if (!r) return null;
    if (r.vehicle < 0) return out.set(r.x, this.actors?.anchorHeight ?? 2.25, -r.y);
    const v = s.vehicles[r.vehicle];
    const local = v.spec.receivers.findIndex((q) => q.idx === rxIdx);
    const a = this.actors && this.actors.vehicles[r.vehicle];
    if (a && a.getReceiverWorld && a.getReceiverWorld(local, out)) return out;
    const p = local >= 0 ? v.rx[local] : [v.x, v.y];
    const h = v.kind === 'robot' ? 0.95 : 2.05;
    return out.set(p[0], h, -p[1]);
  }

  update(s, t, camera, viewportPx) {
    if (!this.tl) return;
    const tl = this.tl;
    // the no-safety baseline has no armband system: no ranging, no rings, no estimates
    const E = this.safety ? this.enabled : { ...this.enabled, pulses: false, rings: false, estimates: false };
    this.beams.uniforms.uRes.value.set(viewportPx.x, viewportPx.y);
    this.shapes.uniforms.uTime.value = t;
    const [A, B, T] = this._v;
    const res = viewportPx.y / 1080;

    // ---- pulses
    this.beams.begin(); this.sparks.begin();
    this.rangeLabels.length = 0;
    if (E.pulses) {
      const latest = new Map(), tagFlash = new Set();
      // several machines: draw each armband's links to its nearest machine only (or to the machine
      // that reports it), at lower opacity, so the field does not turn into a web of lines
      const multi = s.vehicles.length > 1;
      const near = multi ? s.workers.map((w, j) => {
        let best = -1, bd = Infinity;
        s.vehicles.forEach((v, i) => { const d = Math.hypot(v.x - w.x, v.y - w.y); if (d < bd) { bd = d; best = i; } });
        return { vi: best, d: bd };
      }) : null;
      const linkAlpha = multi ? 0.45 : 0.95;
      // construction site: armband -> anchor links only for the focus worker and the workers within
      // 1.5 x S_p of a machine (16 armbands x 19 anchors would turn the site into a web)
      let anchorOk = null;
      if (this.isSite) {
        anchorOk = new Set();
        let fw = -1;
        for (const v of s.vehicles) if (v.worst >= 0 && v.cmd >= 1) { fw = v.worst; break; }
        if (fw < 0) for (const v of s.vehicles) if (v.worst >= 0) { fw = v.worst; break; }
        anchorOk.add(fw < 0 ? 0 : fw);
        s.workers.forEach((w, j) => {
          for (const v of s.vehicles) {
            const lim = this.slowFactor * (v.Sp || 0);
            for (const q of v.rx.length ? v.rx : [[v.x, v.y]]) if (Math.hypot(q[0] - w.x, q[1] - w.y) < lim) { anchorOk.add(j); return; }
          }
        });
      }
      tl.pulses(t, LIFE, (tk, l) => {
        const [wj, rx, r, nlos, ok] = l;
        if (!ok || r == null) return;
        const rec0 = tl.receivers[rx];
        if (anchorOk && rec0 && rec0.vehicle < 0 && !anchorOk.has(wj)) return;
        if (multi && rec0 && rec0.vehicle >= 0) {
          const nv = near[wj];
          const reported = s.vehicles[rec0.vehicle] && s.vehicles[rec0.vehicle].worst === wj;
          if (rec0.vehicle !== nv.vi && !reported) return;
          if (!reported && nv.d > 32) return;
        }
        const age = t - tk;
        if (!this.tagWorld(s, wj, A) || !this.rxWorld(s, rx, B)) return;
        const head = age / TRAVEL;
        const fade = head <= 1 ? 1 : Math.max(0, 1 - (age - TRAVEL) / LINGER);
        const isN = (nlos & 3) !== 0;
        const c = isN ? C.nlos : C.uwb;
        this.beams.push(A, B, head, fade * linkAlpha, isN ? 1 : 0, 2.3 * Math.max(0.8, res), c);
        if (head >= 1 && head < 1 + LINGER / TRAVEL) {
          const k = (age - TRAVEL) / LINGER;
          this.sparks.push(B.x, B.y, B.z, 0.12 + 0.24 * k, c, (1 - k) * 0.9, 0, 1);
        }
        // one emission flash per armband and tick (many receivers in range would stack to white)
        if (age < 0.12 && !tagFlash.has(wj + ':' + tk)) { tagFlash.add(wj + ':' + tk); this.sparks.push(A.x, A.y, A.z, 0.1 + age * 2.2, c, (1 - age / 0.12) * 0.8, 0, 1); }
        const rec = tl.receivers[rx];
        if (rec && rec.vehicle >= 0) {
          const key = wj + ':' + rec.vehicle;
          const prev = latest.get(key);
          if (!prev || tk > prev.tk || (tk === prev.tk && r < prev.r)) latest.set(key, { tk, r, a: A.clone(), b: B.clone(), nlos: isN });
        }
      });
      for (const [key, L] of latest) {
        // the machine's own decision range (r_used) for the worker it reports, so the label and the
        // machine panel quote the same number; other pairs show the last measured link range
        const [wj, vi] = key.split(':').map(Number);
        const v = s.vehicles[vi];
        const r = v && v.worst === wj && v.rUsed != null ? v.rUsed : L.r;
        this.rangeLabels.push({ key, pos: L.a.clone().lerp(L.b, 0.5).add(new THREE.Vector3(0, 0.25, 0)), text: `${r.toFixed(1)} m`, nlos: L.nlos });
      }
      if (tl.meta.map_mode) {
        tl.rrPulses(t, 0.5, (tk, l) => {
          const [ra, rb, r, ok] = l;
          if (!ok || r == null) return;
          if (!this.rxWorld(s, ra, A) || !this.rxWorld(s, rb, B)) return;
          const age = t - tk;
          const head = age / 0.32;
          this.beams.push(A, B, head, Math.max(0, 1 - Math.max(0, age - 0.32) / 0.18) * 0.3, 0, 1.4 * Math.max(0.8, res), C.rr);
        });
      }
    }
    if (this.border3d && E.sitemap) {
      const P = this.border3d, f = !!(this.focus && this.focus.border);
      for (let k = 0; k < P.length; k++) this.beams.push(P[k], P[(k + 1) % P.length], 2, f ? 2.6 : 1.2, 1, (f ? 3.4 : 2) * Math.max(0.8, res), this.siteCol.surveyed);
    }
    // ---- help walk (construction drive): helper -> fallen worker, on the ground
    const as = this.isSite ? assistOf(s.frame, tl.meta) : null;
    if (as && as.x != null && as.y != null) {
      for (const h of as.helpers) {
        const w = s.workers[h.j];
        if (!w || h.state === 'returning') continue;
        const going = h.state === 'going';
        A.set(w.x, 0.15, -w.y); B.set(as.x, 0.15, -as.y);
        this.beams.push(A, B, 1, going ? 0.9 : 0.6, 1, 3 * Math.max(0.8, res), going ? C.help : C.helpOk);
      }
    }
    this.beams.end();

    // ---- rings / sweeps per vehicle
    s.vehicles.forEach((v, i) => {
      const ring = this.rings[i];
      const show = E.rings && v.Sp > 0;
      ring.group.visible = show;
      const color = v.failsafe ? C.fail : CMD_COL[v.cmd] || CMD_COL[0];
      // the limit the decision used when it differs from the drawn rings (decision.js ghost, M5);
      // single-machine runs only (it explains the machine panel; a fleet map would be cluttered)
      const gh = show && this.safety && s.vehicles.length === 1 && v.dec && v.dec.ghost && v.dec.ghost.r > 0 ? v.dec.ghost : null;
      const rxs = v.rx.length ? v.rx : [[v.x, v.y]];
      if (show) ring.set(rxs, v.Sp, this.slowFactor, color, t, v.failsafe ? 1 : 0, v.kind === 'robot' ? 0.35 : 0.6, gh ? gh.r : 0);
      if (gh && E.labels !== false && v.worst >= 0 && s.workers[v.worst]) {
        // label on the decision ring, near where the line machine -> worker crosses it
        const n = Math.min(3, rxs.length);
        let cx = 0, cy = 0;
        for (let k = 0; k < n; k++) { cx += rxs[k][0]; cy += rxs[k][1]; }
        cx /= n; cy /= n;
        const w = s.workers[v.worst];
        let ux = w.x - cx, uy = w.y - cy;
        const L = Math.hypot(ux, uy) || 1; ux /= L; uy /= L;
        // candidate spots on the ring, starting 35 deg off the line to the worker (the label must not
        // sit on the worker's badge); the HUD shows the label at the first one that is on screen
        const alts = [];
        for (const a of [0.6, -0.6, 1.2, -1.2, 1.9, -1.9, Math.PI]) {
          const c = Math.cos(a), sn = Math.sin(a), dx = ux * c - uy * sn, dy = ux * sn + uy * c;
          const rr = hullRay(rxs, n, cx, cy, dx, dy, gh.r, gh.r + 6);
          alts.push(new THREE.Vector3(cx + dx * rr, 0.35, -(cy + dy * rr)));
        }
        this.rangeLabels.push({ key: 'g' + i, kind: 'ghost', pos: alts[0], alts, text: gh.label, cmd: v.cmd, worker: new THREE.Vector3(w.x, 1.0, -w.y) });
      }
      ring.uniforms.uAlpha.value = this.safety ? 1 : 0.45;
      ring.cu.uAlpha.value = this.safety ? 1 : 0.35;
      const sw = this.sweeps[i];
      const fr = s.frame.sweep && s.frame.sweep.find((q) => q[0] === i);
      if (E.paths && fr && v.v > 0.05) { sw.set(fr[1], v.heading, v.cmd === 2 ? CMD_COL[2] : col('#fde68a'), t); }
      else sw.mesh.visible = false;
    });

    // ---- ground shapes: reach discs, estimates, range rings, map nodes, ripples
    const G = this.shapes;
    G.begin();
    const fr = s.frame;
    if (E.paths && this.safety && fr.reach) for (const [wj, , , r] of fr.reach) {
      const c = reachCentre(tl, s.k, s.f, wj);   // smoothed centre for display (see reachCentre)
      if (c) G.push(c[0], c[1], r, r, 0, 0, C.reach, 0.55, 0.14, 0.055);
    }
    if (E.estimates) {
      const hasEst = new Set();
      // map runs (meta.map_nodes): a worker on the live map is drawn from the map (fr.map), the
      // estimate the caption's RMSE describes. One machine's own tracker (fr.est) can sit 10-17 m
      // off there and would contradict it (M1).
      const onMap = new Set();
      if (fr.map && tl.meta.map_nodes) for (const e of fr.map) {
        const wj = tl.meta.workers.findIndex((w) => w.id === tl.meta.map_nodes[e[0]]);
        if (wj >= 0) onMap.add(wj);
      }
      if (fr.est) for (const [wj, vi, x, y, a, b, ang] of fr.est) {
        // a >= 20 m: the solver's cap for a direction it cannot observe (one machine, range only).
        // A 50 m sliver across the field explains nothing; the range ring / map node shows it.
        if (a >= 20 || onMap.has(wj)) continue;
        hasEst.add(wj);
        const [ea, eb] = estAxes(a, b);
        G.push(x, y, ea, eb, ang, 1, C.est, 0.95, 0.09, 0.07);
      }
      // range-only rings; skipped where one would lie on the machine's own S_p / slow ring (m7)
      if (fr.rings) for (const [wj, vi, rx, ry, r] of fr.rings) {
        const v = s.vehicles[vi];
        if (v && this.safety && E.rings && (Math.abs(r - v.Sp) < 0.4 || Math.abs(r - v.Sp * this.slowFactor) < 0.4)) continue;
        G.push(rx, ry, r, r, 0, 2, C.est, 0.7, 0.08, 0.065);
      }
      if (fr.map && tl.meta.map_nodes) {
        for (const [ni, x, y, a, b, ang] of fr.map) {
          const id = tl.meta.map_nodes[ni];
          // construction anchors are drawn by the sitemap layer (state colours), not here
          if (this.site && this.site.node[ni] && this.site.node[ni].kind === 'l') continue;
          const isWorker = tl.meta.workers.some((w) => w.id === id);
          if (isWorker) { const wj = tl.meta.workers.findIndex((w) => w.id === id); if (hasEst.has(wj)) continue; }
          const [ea, eb] = estAxes(a, b);
          G.push(x, y, ea, eb, ang, 1, isWorker ? C.est : C.map, 0.85, 0.08, 0.075);
        }
      }
    }
    // construction anchors: puck at the true mount, estimate ellipse of a crowd anchor once seen
    if (this.siteLayer) {
      this.siteLayer.mesh.visible = !!E.sitemap;
      this.siteLayer.setTime(t);
    }
    if (this.site && E.sitemap) {
      const sd = this.site, rows = sd.rowsOf(fr);
      sd.landmarks.forEach((l, i) => {
        if (l.x == null) return;
        const st = sd.landmarkState(i, t);
        const c = st === 'surveyed' ? this.siteCol.surveyed : st === 'located' ? this.siteCol.located : this.siteCol.searching;
        G.push(l.x, l.y, 0.55, 0.55, 0, 0, c, st === 'unseen' ? 0.45 : 0.95, 0.12, 0.07);
        if (st === 'searching' || st === 'located') {
          const r = rows.l.get(i);
          // the anchor's own 2 sigma (up to 12 m while searching), not the 3 m cap of worker slivers
          if (r) { const ea = Math.min(Math.max(r[3], 0.3), 12), eb = Math.min(ea, Math.max(r[4], 0.3)); G.push(r[1], r[2], ea, eb, r[5], 1, c, 0.9, 0.1, 0.075); }
        }
        // presentation focus: two rings spread from the anchor's mount (deterministic in t)
        if (this.focus && this.focus.anchors && this.focus.anchors.includes(l.id)) {
          for (let k = 0; k < 2; k++) {
            const ph = (t * 0.9 + k * 0.5) % 1, rr = 0.7 + ph * 3.2;
            G.push(l.x, l.y, rr, rr, 0, 3, c, (1 - ph) * 0.95, 0.16, 0.085);
          }
        }
      });
    }
    if (E.ripples) {
      for (const w of s.workers) {
        if (!w.alert) continue;
        const c = CMD_COL[w.alertCmd] || CMD_COL[1];
        for (let k = 0; k < 2; k++) {
          const ph = (t * 1.15 + k * 0.5) % 1;
          G.push(w.x, w.y, 0.45 + ph * 2.4, 0.45 + ph * 2.4, 0, 3, c, (1 - ph) * 0.95, 0.12, 0.08);
        }
      }
      for (const v of s.vehicles) {
        if (!v.failsafe) continue;
        const ph = (t * 1.6) % 1;
        const r0 = (v.spec.length || 3.5) * 0.6;
        G.push(v.x, v.y, r0 + ph * 5, r0 + ph * 5, 0, 3, C.fail, (1 - ph) * 0.9, 0.3, 0.09);
      }
    }
    // the help walk's stop ring around the fallen worker while down (helpers stop on it)
    if (as && as.down && as.x != null && as.y != null) {
      const r = (tl.meta.assist && +tl.meta.assist.stop_m > 0) ? +tl.meta.assist.stop_m : ASSIST_STOP_M;
      G.push(as.x, as.y, r, r, 0, 2, C.help, 0.8);
    }
    G.end();

    // ---- particles: exhaust puffs + cooling mist (deterministic slots)
    this.particles.begin();
    if (E.particles) {
      s.vehicles.forEach((v, i) => {
        if (v.kind === 'robot') { if (v.cooling) this._mist(s, i, t); return; }
        this._exhaust(s, i, t);
      });
    }
    this.particles.end();
    this.sparks.end();
  }

  _exhaust(s, i, t) {
    const tl = this.tl;
    const a = this.actors && this.actors.vehicles[i];
    const off = (a && a.exhaustLocal) || new THREE.Vector3(0.95, 2.45, 0.34);
    const N = 26, P = 0.11, LIFE_P = N * P;
    const pose = this._pose;
    const smokeDark = new THREE.Color(0.2, 0.2, 0.21), smokeLight = new THREE.Color(0.55, 0.55, 0.56);
    const c = new THREE.Color();
    for (let k = 0; k < N; k++) {
      const cyc = Math.floor((t - k * P) / LIFE_P);
      const ts = cyc * LIFE_P + k * P;
      const age = t - ts;
      if (ts < 0 || age < 0 || age > LIFE_P) continue;
      tl.vehiclePose(i, ts, pose);
      const ch = Math.cos(pose.heading), sh = Math.sin(pose.heading);
      // local (x forward, y up, z right) -> sim: right = -left
      const x = pose.x + ch * off.x + sh * off.z;
      const y = pose.y + sh * off.x - ch * off.z;
      const thr = tl.throttle(i, ts);
      const h = off.y + 0.55 * age + 0.12 * age * age;
      const drift = age * 0.7;
      const fx = x + drift * 0.8 + Math.sin(k * 1.7 + age * 2) * 0.08 * age;
      const fy = y + drift * 0.45;
      const size = 0.12 + 0.42 * age * (0.6 + 0.4 * thr);
      const alpha = (1 - age / LIFE_P) ** 1.5 * (0.22 + 0.35 * thr) * Math.min(1, age * 8);
      c.copy(smokeDark).lerp(smokeLight, Math.min(1, age / 1.2));
      this.particles.push(fx, h, -fy, size, c, alpha, k * 2.4 + age * 0.6, 0);
    }
  }

  _mist(s, i, t) {
    const v = s.vehicles[i];
    const a = this.actors && this.actors.vehicles[i];
    const off = (a && a.fanLocal) || new THREE.Vector3(0.22, 0.98, 0);
    // spray toward the nearest worker
    let tx = Math.cos(v.heading), ty = Math.sin(v.heading), best = Infinity;
    for (const w of s.workers) { const d = Math.hypot(w.x - v.x, w.y - v.y); if (d < best) { best = d; tx = (w.x - v.x) / d; ty = (w.y - v.y) / d; } }
    const ch = Math.cos(v.heading), sh = Math.sin(v.heading);
    const ox = v.x + ch * off.x + sh * off.z, oy = v.y + sh * off.x - ch * off.z;
    const N = 90, LIFE_M = 1.5, P = LIFE_M / N;
    const c = new THREE.Color(0.85, 0.93, 1.0);
    for (let k = 0; k < N; k++) {
      const cyc = Math.floor((t - k * P) / LIFE_M);
      const age = t - (cyc * LIFE_M + k * P);
      if (age < 0 || age > LIFE_M) continue;
      const seed = Math.sin(k * 12.9898 + cyc * 78.233) * 43758.5453;
      const r1 = seed - Math.floor(seed), r2 = (seed * 7.13) % 1, r3 = (seed * 3.71) % 1;
      const spread = (r1 - 0.5) * 0.7;
      const dx = tx * Math.cos(spread) - ty * Math.sin(spread), dy = tx * Math.sin(spread) + ty * Math.cos(spread);
      const dist = age * (1.9 + r2 * 0.8);
      const x = ox + dx * dist, y = oy + dy * dist;
      const h = off.y + (r3 - 0.4) * 0.3 * age + 0.1 * age - 0.18 * age * age;
      const alpha = (1 - age / LIFE_M) * 0.28 * Math.min(1, age * 6);
      this.particles.push(x, h, -y, 0.06 + age * 0.38, c, alpha, k, 0);
    }
  }
}
