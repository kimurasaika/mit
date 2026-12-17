// env.js - the daylight farm: sky dome, sun with follow shadows, hemisphere + PMREM environment,
// fog, textured ground (soil / grass / dirt tracks / laterite road blended by a layout mask), crop
// rows (instanced, wind sway), tree lines + palms (instanced, alpha cards), distant hills, farm
// houses, power line, fences, and the per-scenario layout (dirt track along every vehicle path,
// footpaths, sheds at the radio obstacles, UWB anchor poles, parked pickup, water tank, straw).
//
//   const env = new Environment(renderer, scene, { quality: 'high' });
//   env.setLayout(layoutFromData(data, timeline));   // rebuilds only what changed
//   env.update({ t, camera, focus: THREE.Vector3, viewDist });
//   env.setModel('shed' | 'anchor' | 'pickup' | 'water_tank' | 'straw' | 'trees', group | [groups] | null)
//   env.useAvailableModels()   // picks up PXM models named shed / anchor_pole / pickup / water_tank / hay_bale
//   env.sunDir (THREE.Vector3, world, toward the sun), env.uniforms.uTime (shared wind clock)
//
// Sandbox hooks (src/sandbox; none of them runs unless the sandbox calls it):
//   env.onLayout = (layout, rebuilt) => {...}   called at the end of every setLayout (rebuilt:
//                                               false when the signature was unchanged)
//   dressing objects carry userData.kind ('pickup' | 'water_tank' | 'straw' | 'drums') and
//   userData.rectHalf; sheds userData.shedRect; anchor poles userData.anchorId
//   env.treeList[k] + env.setTreePose(k, x, y, rot) / env.resetTrees(): move one instanced tree
//   env.rebuildGround(key)   re-plan crops + ground mask from the CURRENT object positions
//                            (key '' = the layout's own plan and cached mask)
//
// Construction theme (meta.scenario_meta.theme === 'construction', wf-construction SPEC 6.1, 7.2):
//   the farm statics are kept and toggled (this.farmStatic): houses, fence posts + wires and the trees
//   inside [-4,-4,124,76] are hidden, crops and soil plots are skipped; hills, outside trees, the public
//   road (sim y = -16) and the power line stay. The site itself (site.js buildSite: hoarding, camp,
//   containers, pit, RC frame, scaffold, signs, decals) is built once per site signature, cached in
//   this.siteCache (Map) and parented to this.siteStatic (a Group, visible only under construction;
//   this.site = the current site group). The ground keeps its shader (cache key pxground2): the sampler uniforms are created
//   up front and swapped by theme (R = laterite, G = excavated soil, B = darkening); the ground plane gets
//   a hole over the pit. UWB anchors are drawn on their hosts (site.anchor_hosts[id] = {host, h}):
//   mast (floodlight mast, lamps toward the site centre: the 4 border corners and the office yard),
//   hoarding (extended hoarding post just inside the panels, tied back to them), column (RC column
//   face), post, pole, shed (under an open shed's eave), container / booth / scaffold / core.
//
// Coordinates: sim (x east, y north) -> three (x, h, -y). Deterministic: everything seeded; the wind
// clock is set from the caller's t.

import * as THREE from '../vendor/three.module.min.js';
import { hasPXM, clonePXM } from './loader.js';
import {
  mulberry32, grassTexture, soilTexture, dirtTexture, macroTexture, leafTexture, frondTexture,
  tuftGeometry, broadleafTree, palmTree, bushGeometry, lin, mergeGeometries,
} from './proc.js';
import * as P from './props.js';
import { buildSite, siteTextures, siteRects } from './site.js';

export const S2T = (x, y, h = 0, out = new THREE.Vector3()) => out.set(x, h, -y);

// mask region in sim coordinates (x0, y0, x1, y1) and resolution
const MASK = { x0: -60, y0: -70, x1: 160, y1: 150, size: 2048 };
const FIELD_CENTER = [50, 30];

// ------------------------------------------------------------------ layout from data

/** Scene layout facts the environment needs from one scenario export. */
export function layoutFromData(data, timeline) {
  const m = data.meta;
  const vehiclePaths = m.vehicles.map((v) => ({ id: v.id, kind: v.kind, width: v.width, path: v.path }));
  const workerTracks = m.workers.map((w, j) => (timeline ? timeline.workerTrack(j, 6) : w.path.map((p) => [p[1], p[2]])));
  const anchors = (m.anchors || []).map((a) => ({ id: a[0], x: a[1], y: a[2] }));
  const obstacles = (m.obstacles || []).map((o) => ({ x0: o[0], y0: o[1], x1: o[2], y1: o[3] }));
  const workerStarts = m.workers.map((w) => (w.path && w.path[0] ? [w.path[0][1], w.path[0][2]] : [0, 0]));
  const theme = (m.scenario_meta || {}).theme || 'farm';
  const site = theme === 'construction' ? (m.scenario_meta.site || null) : null;
  let sig = JSON.stringify([vehiclePaths.map((v) => v.path), workerTracks.map((t) => t.filter((_, i) => i % 4 === 0).map((p) => [Math.round(p[0]), Math.round(p[1])])), anchors, obstacles]);
  if (theme !== 'farm') sig = JSON.stringify([theme, siteSig(site), sig]);   // farm signatures stay as they were
  return { key: m.key, vehiclePaths, workerTracks, anchors, obstacles, workerStarts, bbox: m.bbox, field: m.field_size || [100, 60], sig, theme, site };
}

/** stable signature of a site dict (siteCache key) */
export function siteSig(site) {
  if (!site) return '';
  if (!site.__sig) Object.defineProperty(site, '__sig', { value: JSON.stringify(site), enumerable: false });
  return site.__sig;
}

// ------------------------------------------------------------------ occupancy grid (crop / prop clearing)

/** ground footprint (m) a moved tree clears in the crop field (sandbox edits only) */
const treeFoot = (it) => (it.sp === 'bush' ? 1.6 : it.sp.startsWith('palm') ? 1.0 : 1.8) * (it.s || 1);

class Occupancy {
  constructor(x0, y0, x1, y1, cell = 0.5) {
    this.x0 = x0; this.y0 = y0; this.cell = cell;
    this.nx = Math.ceil((x1 - x0) / cell); this.ny = Math.ceil((y1 - y0) / cell);
    this.g = new Uint8Array(this.nx * this.ny);
  }
  markSegment(ax, ay, bx, by, r) {
    const c = this.cell;
    const i0 = Math.max(0, Math.floor((Math.min(ax, bx) - r - this.x0) / c)), i1 = Math.min(this.nx - 1, Math.ceil((Math.max(ax, bx) + r - this.x0) / c));
    const j0 = Math.max(0, Math.floor((Math.min(ay, by) - r - this.y0) / c)), j1 = Math.min(this.ny - 1, Math.ceil((Math.max(ay, by) + r - this.y0) / c));
    const dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy || 1e-9;
    for (let j = j0; j <= j1; j++) {
      const py = this.y0 + (j + 0.5) * c;
      for (let i = i0; i <= i1; i++) {
        const px = this.x0 + (i + 0.5) * c;
        const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / L2));
        const ex = ax + dx * t - px, ey = ay + dy * t - py;
        if (ex * ex + ey * ey <= r * r) this.g[j * this.nx + i] = 1;
      }
    }
  }
  markRect(x0, y0, x1, y1) {
    const c = this.cell;
    const i0 = Math.max(0, Math.floor((x0 - this.x0) / c)), i1 = Math.min(this.nx - 1, Math.floor((x1 - this.x0) / c));
    const j0 = Math.max(0, Math.floor((y0 - this.y0) / c)), j1 = Math.min(this.ny - 1, Math.floor((y1 - this.y0) / c));
    for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) this.g[j * this.nx + i] = 1;
  }
  blocked(x, y, r = 0) {
    const c = this.cell;
    if (r <= 0) {
      const i = Math.floor((x - this.x0) / c), j = Math.floor((y - this.y0) / c);
      if (i < 0 || j < 0 || i >= this.nx || j >= this.ny) return false;
      return this.g[j * this.nx + i] === 1;
    }
    for (let dy = -r; dy <= r; dy += c) for (let dx = -r; dx <= r; dx += c) if (dx * dx + dy * dy <= r * r && this.blocked(x + dx, y + dy)) return true;
    return false;
  }
}

// ------------------------------------------------------------------ shader patches

/** Patch a material (and give a matching depth material) with a wind sway in object space. */
function windify(material, uniforms, { amp = 0.05, freq = 1.6, minY = 0.0, power = 2.0, scaleY = 1.0 } = {}) {
  const code = `
    {
      float pxH = max(position.y - ${minY.toFixed(3)}, 0.0) * ${scaleY.toFixed(4)};
      vec2 pxIp = vec2(0.0);
      #ifdef USE_INSTANCING
        pxIp = vec2(instanceMatrix[3][0], instanceMatrix[3][2]);
      #endif
      float pxPh = uTime * ${freq.toFixed(3)} + pxIp.x * 0.31 + pxIp.y * 0.17;
      float pxGust = 0.6 + 0.4 * sin(uTime * 0.37 + pxIp.x * 0.05);
      float pxS = (sin(pxPh) + 0.45 * sin(pxPh * 2.31 + 1.7)) * ${amp.toFixed(4)} * pow(max(pxH, 0.0), ${power.toFixed(2)}) * pxGust;
      transformed.x += pxS;
      transformed.z += pxS * 0.55;
    }`;
  const patch = (shader) => {
    shader.uniforms.uTime = uniforms.uTime;
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nuniform float uTime;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\n' + code);
  };
  material.onBeforeCompile = patch;
  material.customProgramCacheKey = () => 'wind' + amp + freq + minY + power + scaleY;
  const depth = new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking, map: material.map || null, alphaTest: material.alphaTest || 0 });
  depth.onBeforeCompile = patch;
  depth.customProgramCacheKey = material.customProgramCacheKey;
  return depth;
}

// ------------------------------------------------------------------ sky

const SKY_VERT = /* glsl */`
varying vec3 vDir;
void main() {
  vDir = normalize(position);
  vec4 p = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  gl_Position = p.xyww;
}`;
const SKY_FRAG = /* glsl */`
uniform vec3 uSun; uniform vec3 uZenith; uniform vec3 uHorizon; uniform vec3 uHaze; uniform vec3 uGround;
uniform vec3 uSunCol; uniform float uTime; uniform float uCloud; uniform float uSunScale;
varying vec3 vDir;
float hsh(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
float vno(vec2 p) { vec2 i = floor(p), f = fract(p); vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(hsh(i), hsh(i + vec2(1.0, 0.0)), u.x), mix(hsh(i + vec2(0.0, 1.0)), hsh(i + vec2(1.0, 1.0)), u.x), u.y); }
float fbm(vec2 p) { float s = 0.0, a = 0.5; for (int i = 0; i < 6; i++) { s += a * vno(p); p = p * 2.03 + 17.1; a *= 0.5; } return s; }
void main() {
  vec3 d = normalize(vDir);
  float h = d.y;
  vec3 col;
  if (h > 0.0) {
    col = mix(uHorizon, uZenith, smoothstep(0.0, 1.0, pow(h, 0.55)));
    col = mix(col, uHaze, exp(-h * 10.0) * 0.9);
  } else {
    col = mix(uHaze, uGround, smoothstep(0.0, 0.2, -h));
  }
  float cs = max(dot(d, uSun), 0.0);
  if (h > 0.0 && uCloud > 0.0) {
    vec2 cp = d.xz / (h + 0.1) * 1.25 + vec2(uTime * 0.006, uTime * 0.002);
    float n = fbm(cp);
    float n2 = fbm(cp * 2.7 + 3.3);
    float cov = smoothstep(0.50, 0.74, n * 0.8 + n2 * 0.25) * uCloud * smoothstep(0.0, 0.18, h);
    float lit = 0.9 + 0.5 * pow(cs, 6.0);
    vec3 ccol = mix(uHaze * 0.95, vec3(1.55, 1.52, 1.48) * lit, smoothstep(0.45, 0.85, n2));
    col = mix(col, ccol, cov * 0.85);
  }
  col += uSunCol * uSunScale * (pow(cs, 1800.0) * 80.0 + pow(cs, 90.0) * 0.8 + pow(cs, 8.0) * 0.12);
  gl_FragColor = vec4(col, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

function skyMaterial(params) {
  return new THREE.ShaderMaterial({
    vertexShader: SKY_VERT, fragmentShader: SKY_FRAG, side: THREE.BackSide, depthWrite: false, fog: false,
    uniforms: params,
  });
}

// ------------------------------------------------------------------ ground shader

function groundMaterial(tex, uniforms) {
  const mat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.96, metalness: 0 });
  // sampler uniforms exist before the first compile, so a theme swap only changes .value
  const gu = {
    tGrass: { value: tex.grass }, tSoil: { value: tex.soil }, tDirt: { value: tex.dirt }, tMacro: { value: tex.macro },
    tMask: uniforms.tMask, uMaskRect: { value: new THREE.Vector4(MASK.x0, MASK.y0, MASK.x1, MASK.y1) },
  };
  mat.userData.groundUniforms = gu;
  mat.onBeforeCompile = (sh) => {
    Object.assign(sh.uniforms, gu);
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vPxW;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvPxW = (modelMatrix * vec4(transformed, 1.0)).xyz;');
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', `#include <common>
varying vec3 vPxW;
uniform sampler2D tGrass; uniform sampler2D tSoil; uniform sampler2D tDirt; uniform sampler2D tMacro; uniform sampler2D tMask;
uniform vec4 uMaskRect;`)
      .replace('#include <map_fragment>', `
  vec2 wp = vec2(vPxW.x, -vPxW.z);
  vec2 muv = (wp - uMaskRect.xy) / (uMaskRect.zw - uMaskRect.xy);
  vec4 mk = vec4(0.0);
  if (muv.x > 0.0 && muv.y > 0.0 && muv.x < 1.0 && muv.y < 1.0) mk = vec4(texture2D(tMask, muv).rgb, 0.0); // alpha: no road channel
  float edgeFade = smoothstep(0.0, 0.03, min(min(muv.x, muv.y), min(1.0 - muv.x, 1.0 - muv.y)));
  mk *= edgeFade;
  vec3 mac = texture2D(tMacro, wp / 310.0).rgb;
  vec3 mac2 = texture2D(tMacro, wp / 47.0 + 0.37).rgb;
  vec3 gA = texture2D(tGrass, wp / 3.3).rgb;
  vec3 gB = texture2D(tGrass, wp.yx / 8.9 + 0.5).rgb;
  vec3 grass = mix(gA, gB, 0.3 + 0.35 * mac2.g);
  grass *= mix(vec3(0.80, 0.82, 0.66), vec3(1.10, 1.10, 1.00), smoothstep(0.25, 0.75, mac.r));
  grass *= 0.9 + 0.2 * mac2.b;
  vec3 soil = texture2D(tSoil, wp / 2.4).rgb;
  // close-up detail: the same soil at 3x the frequency, as a brightness ratio (keeps the mean)
  const vec3 LUM = vec3(0.299, 0.587, 0.114);
  float sdA = dot(texture2D(tSoil, wp / 0.8 + 0.37).rgb, LUM), sdB = dot(texture2D(tSoil, wp / 2.4 + 0.37).rgb, LUM);
  soil *= clamp(0.72 + 0.28 * sdA / max(sdB, 0.04), 0.7, 1.35);
  soil *= mix(0.82, 1.08, mac2.r) * mix(0.9, 1.06, mac.g);
  vec3 dirt = texture2D(tDirt, wp / 3.7).rgb * mix(0.88, 1.08, mac.b);
  float ddA = dot(texture2D(tDirt, wp / 1.1 + 0.61).rgb, LUM), ddB = dot(texture2D(tDirt, wp / 3.7 + 0.61).rgb, LUM);
  dirt *= clamp(0.75 + 0.25 * ddA / max(ddB, 0.04), 0.7, 1.3);
  vec3 dirt2 = texture2D(tDirt, wp.yx / 11.0).rgb;
  dirt = mix(dirt, dirt2, 0.3);
  vec3 road = dirt * vec3(1.16, 0.74, 0.56);
  vec3 col = grass;
  col = mix(col, soil, clamp(mk.g, 0.0, 1.0));
  col = mix(col, dirt, clamp(mk.r, 0.0, 1.0));
  col = mix(col, road, clamp(mk.a, 0.0, 1.0));
  col *= 1.0 - 0.5 * clamp(mk.b, 0.0, 1.0);
  diffuseColor.rgb *= col;
`)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
  roughnessFactor = clamp(roughnessFactor - 0.12 * mk.r, 0.6, 1.0);`);
  };
  mat.customProgramCacheKey = () => 'pxground2';
  return mat;
}

// ------------------------------------------------------------------ static plots (fields around)

function makePlots(seed) {
  const rng = mulberry32(seed);
  const xs = [-58, -30, -2, 30, 62, 96, 126, 158];
  const ys = [-6, 14, 38, 60, 84, 108, 148];
  const plots = [];
  for (let i = 0; i < xs.length - 1; i++) {
    for (let j = 0; j < ys.length - 1; j++) {
      const x0 = xs[i] + 1.3 + (rng() - 0.5) * 1.2, x1 = xs[i + 1] - 1.3 + (rng() - 0.5) * 1.2;
      const y0 = ys[j] + 1.3 + (rng() - 0.5) * 1.2, y1 = ys[j + 1] - 1.3 + (rng() - 0.5) * 1.2;
      const core = x1 > 0 && x0 < 100 && y1 > 0 && y0 < 62;
      const r = rng();
      let type = r < 0.72 ? 'crop' : r < 0.86 ? 'bare' : 'grass';
      if (core && type === 'grass') type = 'crop';
      const stage = core ? 0.5 + rng() * 0.35 : 0.7 + rng() * 0.6;
      plots.push({ x0, y0, x1, y1, type, stage, core, variant: (rng() * 4) | 0 });
    }
  }
  return plots;
}

// ------------------------------------------------------------------ Environment

export class Environment {
  constructor(renderer, scene, { quality = 'high', seed = 7 } = {}) {
    this.renderer = renderer;
    this.scene = scene;
    this.quality = quality;
    this.seed = seed;
    this.uniforms = { uTime: { value: 0 }, tMask: { value: null } };
    this.root = new THREE.Group(); this.root.name = 'env';
    scene.add(this.root);
    this.dyn = new THREE.Group(); this.dyn.name = 'env-layout';
    this.root.add(this.dyn);
    this.models = {};
    this.layout = null;
    this.anchorLeds = [];
    this.aniso = renderer.capabilities.getMaxAnisotropy();

    // sun: elevation ~44 deg from the east-south-east (sim). The default views look from the
    // east-north-east, so the sun lights the faces we see from the side (form, not flat) and the
    // shadows fall away to the west-north-west.
    const az = Math.atan2(-0.30, 0.88); // sim direction toward the sun (x, y)
    const el = THREE.MathUtils.degToRad(44);
    this.sunDir = new THREE.Vector3(Math.cos(el) * Math.cos(az), Math.sin(el), -Math.cos(el) * Math.sin(az)).normalize();

    this._colors();
    this._sky();
    this._lights();
    this._envMap();
    this._ground();
    this.plots = makePlots(seed + 100);
    this._hills();
    this._trees();
    this._road();
    this._houses();
    this._fences();
    // farm statics, kept and toggled by theme (construction hides some of them)
    this.farmStatic = {
      hills: this.root.getObjectByName('hills'), trees: this.trees, road: this.roadMesh, powerLine: this.powerLine,
      houses: this.houses, fence: this.fence, fenceWires: this.fenceWires,
    };
    this.theme = 'farm';
    this.siteStatic = new THREE.Group();       // holder of the site groups; visible only under construction
    this.siteStatic.name = 'site-static';
    this.siteStatic.visible = false;
    this.root.add(this.siteStatic);
    this.siteCache = new Map();                // site signature -> THREE.Group (built lazily)
  }

  _colors() {
    const L = (hex, k = 1) => new THREE.Color().setRGB(...lin(hex).map((v) => v * k));
    this.col = {
      zenith: L('#3f76c4', 1.25),
      horizon: L('#a9c6e4', 1.3),
      haze: L('#c9d6e0', 1.22),
      ground: L('#55604a', 0.9),
      sun: new THREE.Color(1.0, 0.93, 0.82),
    };
  }

  _sky() {
    const c = this.col;
    this.skyUniforms = {
      uSun: { value: this.sunDir.clone() }, uZenith: { value: c.zenith }, uHorizon: { value: c.horizon },
      uHaze: { value: c.haze }, uGround: { value: c.ground }, uSunCol: { value: c.sun }, uTime: this.uniforms.uTime,
      uCloud: { value: 1.0 }, uSunScale: { value: 1.0 },
    };
    this.sky = new THREE.Mesh(new THREE.SphereGeometry(4000, 48, 24), skyMaterial(this.skyUniforms));
    this.sky.frustumCulled = false;
    this.sky.renderOrder = -10;
    this.sky.name = 'sky';
    this.root.add(this.sky);
    this.scene.fog = new THREE.FogExp2(c.haze.clone(), 0.0024);
    this.scene.background = null;
  }

  _lights() {
    const hemi = new THREE.HemisphereLight(0xcfe2ff, 0x5b5340, 0.75);
    hemi.name = 'hemi';
    this.root.add(hemi);
    const sun = new THREE.DirectionalLight(0xfff0dc, 3.1);
    sun.name = 'sun';
    sun.castShadow = true;
    const ms = this.quality === 'low' ? 2048 : 4096;
    sun.shadow.mapSize.set(ms, ms);
    sun.shadow.bias = -0.00025;
    sun.shadow.normalBias = 0.035;
    sun.shadow.camera.near = 1;
    sun.shadow.camera.far = 500;
    this.root.add(sun);
    this.root.add(sun.target);
    this.sun = sun;
    this.hemi = hemi;
    this._shadowHalf = 0;
    this._lightBasis();
  }

  _lightBasis() {
    const f = this.sunDir.clone().negate();
    const up = Math.abs(f.y) > 0.99 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
    this._lr = new THREE.Vector3().crossVectors(f, up).normalize();
    this._lu = new THREE.Vector3().crossVectors(this._lr, f).normalize();
  }

  _envMap() {
    const envScene = new THREE.Scene();
    const u = { ...this.skyUniforms, uSunScale: { value: 0.25 }, uCloud: { value: 0.6 } };
    const s = new THREE.Mesh(new THREE.SphereGeometry(100, 48, 24), skyMaterial(u));
    envScene.add(s);
    const g = new THREE.Mesh(new THREE.CircleGeometry(95, 48), new THREE.MeshBasicMaterial({ color: new THREE.Color().setRGB(...lin('#5e5a43').map((v) => v * 0.9)) }));
    g.rotation.x = -Math.PI / 2; g.position.y = -2;
    envScene.add(g);
    const pm = new THREE.PMREMGenerator(this.renderer);
    const rt = pm.fromScene(envScene, 0.02, 0.1, 400);
    pm.dispose();
    this.scene.environment = rt.texture;
    this.scene.environmentIntensity = 0.55;
    s.geometry.dispose(); g.geometry.dispose();
  }

  _ground() {
    const an = Math.min(16, this.aniso);
    const fix = (t) => { t.anisotropy = an; return t; };
    this.tex = {
      grass: fix(grassTexture(512, this.seed + 1)), soil: fix(soilTexture(512, this.seed + 2)),
      dirt: fix(dirtTexture(512, this.seed + 3)), macro: macroTexture(256, this.seed + 4),
    };
    this.groundMat = groundMaterial(this.tex, this.uniforms);
    const geo = new THREE.PlaneGeometry(9000, 9000, 1, 1);
    geo.rotateX(-Math.PI / 2);
    this.ground = new THREE.Mesh(geo, this.groundMat);
    this.ground.receiveShadow = true;
    this.ground.name = 'ground';
    this.root.add(this.ground);
  }

  _hills() {
    const rng = mulberry32(this.seed + 300);
    const group = new THREE.Group(); group.name = 'hills';
    const layers = [
      { R: 1500, jitter: 250, hmin: 20, hmax: 120, col: '#6d8a72', haze: 0.55 },
      { R: 2700, jitter: 300, hmin: 90, hmax: 420, col: '#7f97a8', haze: 0.7 },
    ];
    for (const L of layers) {
      const N = 220;
      const pos = [], col = [], idx = [];
      const base = new THREE.Color().setRGB(...lin(L.col));
      const haze = this.col.haze;
      const ph = rng() * 100;
      for (let i = 0; i <= N; i++) {
        const a = (i / N) * Math.PI * 2;
        const n = 0.5 + 0.5 * Math.sin(a * 3 + ph) * 0.5 + 0.25 * Math.sin(a * 7.3 + ph * 2) + 0.15 * Math.sin(a * 17 + ph * 3) + 0.1 * Math.sin(a * 31 + ph);
        const north = Math.max(0, Math.sin(a + 0.6)); // higher ridges to the north (three -Z)
        const h = L.hmin + (L.hmax - L.hmin) * Math.max(0, Math.min(1, n * 0.8 + north * 0.35));
        const r = L.R + (rng() - 0.5) * L.jitter;
        const x = FIELD_CENTER[0] + Math.cos(a) * r, z = -FIELD_CENTER[1] + Math.sin(a) * r;
        pos.push(x, -10, z, x, h, z);
        const top = base.clone().lerp(haze, L.haze);
        const bot = haze.clone();
        col.push(bot.r, bot.g, bot.b, top.r, top.g, top.b);
        if (i < N) { const k = i * 2; idx.push(k, k + 2, k + 1, k + 1, k + 2, k + 3); }
      }
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
      g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
      g.setIndex(idx);
      const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, fog: false, side: THREE.DoubleSide }));
      m.frustumCulled = false;
      m.renderOrder = -5;
      group.add(m);
    }
    this.root.add(group);
  }

  // ---------------------------------------------------------------- trees (static)

  _treeSpecies() {
    const an = Math.min(8, this.aniso);
    const leafA = leafTexture(256, this.seed + 61, ['#2f4a1d', '#3c5e22', '#4f7428', '#5f8530']);
    const leafB = leafTexture(256, this.seed + 62, ['#22391a', '#2d4a1f', '#3a5b25', '#4a6a2a']);
    const leafC = leafTexture(256, this.seed + 63, ['#41592a', '#55712f', '#6a8a38', '#7f9c45']);
    const frond = frondTexture(128, 512, this.seed + 64);
    for (const t of [leafA, leafB, leafC, frond]) t.anisotropy = an;
    const bark = new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, roughness: 0.92 });
    const leafMat = (map, amp) => {
      const m = new THREE.MeshStandardMaterial({ map, alphaTest: 0.42, side: THREE.DoubleSide, vertexColors: true, roughness: 0.82, metalness: 0 });
      m.alphaToCoverage = true;
      const depth = windify(m, this.uniforms, { amp, freq: 1.1, minY: 2.0, power: 1.0, scaleY: 0.12 });
      return { m, depth };
    };
    const sp = [];
    const mk = (name, geo, leaf, amp, weight) => sp.push({ name, geo, leaf: leafMat(leaf, amp), bark, weight });
    mk('rain', broadleafTree(this.seed + 1, { height: 10, crown: 5.2, cards: 95, cardSize: 2.6 }), leafA, 0.05, 3);
    mk('mango', broadleafTree(this.seed + 2, { height: 7.5, crown: 3.6, cards: 80, cardSize: 2.2 }), leafB, 0.04, 3);
    mk('tall', broadleafTree(this.seed + 3, { height: 15, crown: 3.4, cards: 85, cardSize: 2.4 }), leafC, 0.05, 2);
    const palm = palmTree(this.seed + 4, { height: 11 });
    const palm2 = palmTree(this.seed + 5, { height: 14 });
    const frondMat = leafMat(frond, 0.08);
    sp.push({ name: 'palm', geo: { trunk: palm.trunk, canopy: palm.fronds }, leaf: frondMat, bark, weight: 0 });
    sp.push({ name: 'palm2', geo: { trunk: palm2.trunk, canopy: palm2.fronds }, leaf: frondMat, bark, weight: 0 });
    const bush = bushGeometry(this.seed + 6, { radius: 1.6, height: 1.9, cards: 30, cardSize: 1.4 });
    sp.push({ name: 'bush', geo: { trunk: null, canopy: bush.canopy }, leaf: leafMat(leafB, 0.03), bark, weight: 0 });
    return sp;
  }

  _trees() {
    const rng = mulberry32(this.seed + 500);
    const species = this._treeSpecies();
    const byName = Object.fromEntries(species.map((s) => [s.name, s]));
    const list = []; // {sp, x, y, s, rot, tint, near}
    const pickBroad = () => { const r = rng() * 8; return r < 3 ? 'rain' : r < 6 ? 'mango' : 'tall'; };
    const add = (name, x, y, s = 1, near = true) => list.push({ sp: name, x, y, s: s * (0.8 + rng() * 0.4), rot: rng() * Math.PI * 2, tint: 0.82 + rng() * 0.3, near });
    // hedgerows on the field boundaries (sim coords)
    for (let x = -64; x < 166; x += 5 + rng() * 9) { // south, between field and road
      const r = rng();
      if (r < 0.55) add(pickBroad(), x, -9 + (rng() - 0.5) * 2.5);
      else if (r < 0.8) add('bush', x, -8.5 + (rng() - 0.5) * 2, 1);
      else add(rng() < 0.5 ? 'palm' : 'palm2', x, -10 + (rng() - 0.5) * 2);
    }
    for (let x = -64; x < 166; x += 6 + rng() * 10) { // north edge of the core field
      const r = rng();
      if (r < 0.6) add(pickBroad(), x, 72 + (rng() - 0.5) * 3);
      else if (r < 0.85) add('bush', x, 71 + (rng() - 0.5) * 2);
      else add('palm', x, 73 + (rng() - 0.5) * 2);
    }
    for (let y = -6; y < 150; y += 6 + rng() * 9) { // west and east lines
      if (rng() < 0.7) add(pickBroad(), -60 + (rng() - 0.5) * 3, y);
      if (rng() < 0.7) add(pickBroad(), 160 + (rng() - 0.5) * 3, y);
    }
    for (let x = -64; x < 166; x += 7 + rng() * 10) if (rng() < 0.75) add(pickBroad(), x, 148 + (rng() - 0.5) * 3, 1, false);
    // lone trees on the bunds (away from every scenario's action area)
    for (const [x, y, n] of [[-28, 46, 'rain'], [124, 10, 'rain'], [128, 52, 'mango'], [14, 98, 'tall'], [80, 104, 'rain'], [-30, 100, 'mango'], [112, 96, 'palm2'], [-12, 64, 'palm']]) add(n, x, y);
    // palms along the road and near the houses
    for (let x = -120; x < 220; x += 9 + rng() * 14) if (rng() < 0.5) add(rng() < 0.5 ? 'palm' : 'palm2', x, -21 - rng() * 3, 1, Math.abs(x - 50) < 120);
    // distant groves and tree lines (rings 200..800 m)
    const cx = FIELD_CENTER[0], cy = FIELD_CENTER[1];
    for (let c = 0; c < 90; c++) {
      const a = rng() * Math.PI * 2, r = 210 + rng() * 650;
      const gx = cx + Math.cos(a) * r, gy = cy + Math.sin(a) * r;
      const n = 4 + ((rng() * 12) | 0);
      for (let i = 0; i < n; i++) add(rng() < 0.2 ? 'palm' : pickBroad(), gx + (rng() - 0.5) * 30, gy + (rng() - 0.5) * 30, 1.1, false);
    }
    for (let k = 0; k < 10; k++) { // long tree lines (field boundaries far away)
      const a = rng() * Math.PI * 2, r = 230 + rng() * 400;
      const x0 = cx + Math.cos(a) * r, y0 = cy + Math.sin(a) * r;
      const dir = a + Math.PI / 2 + (rng() - 0.5) * 0.6;
      const len = 120 + rng() * 200;
      for (let s = 0; s < len; s += 6 + rng() * 8) add(rng() < 0.15 ? 'palm' : pickBroad(), x0 + Math.cos(dir) * s, y0 + Math.sin(dir) * s, 1, false);
    }
    for (const it of list) { it.hx = it.x; it.hy = it.y; it.hrot = it.rot; it.inst = []; }
    this.treeList = list;
    // build instanced meshes per species x near/far
    const group = new THREE.Group(); group.name = 'trees';
    const mtx = new THREE.Matrix4(), q = new THREE.Quaternion(), sc = new THREE.Vector3(), p = new THREE.Vector3(), col = new THREE.Color();
    for (const sp of species) {
      for (const near of [true, false]) {
        const items = list.filter((it) => it.sp === sp.name && it.near === near);
        if (!items.length) continue;
        const parts = [];
        if (sp.geo.trunk) parts.push([sp.geo.trunk, sp.bark, null]);
        parts.push([sp.geo.canopy, sp.leaf.m, sp.leaf.depth]);
        for (const [geo, mat, depth] of parts) {
          const im = new THREE.InstancedMesh(geo, mat, items.length);
          items.forEach((it, i) => {
            q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), it.rot);
            sc.setScalar(it.s);
            mtx.compose(S2T(it.x, it.y, 0, p), q, sc);
            im.setMatrixAt(i, mtx);
            it.inst.push([im, i]);
            col.setRGB(it.tint, it.tint * (0.97 + 0.06 * Math.sin(i)), it.tint * 0.95);
            im.setColorAt(i, col);
          });
          im.castShadow = near; im.receiveShadow = true;
          if (depth) im.customDepthMaterial = depth;
          im.computeBoundingSphere();
          im.name = `tree-${sp.name}-${near ? 'near' : 'far'}`;
          group.add(im);
        }
      }
    }
    this.trees = group;
    this.treeSpecies = byName;
    this.root.add(group);
  }

  /** sandbox: move / turn tree k of treeList (only its instance matrices change) */
  setTreePose(k, x, y, rot) {
    const it = this.treeList && this.treeList[k];
    if (!it || (it.x === x && it.y === y && it.rot === rot)) return false;
    it.x = x; it.y = y; it.rot = rot;
    it.moved = x !== it.hx || y !== it.hy || rot !== it.hrot;
    const mtx = new THREE.Matrix4(), q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), rot);
    mtx.compose(S2T(x, y, 0), q, new THREE.Vector3().setScalar(it.themeHidden ? 0 : it.s));
    for (const [im, i] of it.inst) { im.setMatrixAt(i, mtx); im.instanceMatrix.needsUpdate = true; im.computeBoundingSphere(); }
    return true;
  }

  /** sandbox: every tree back to its seeded place; returns the number moved back */
  resetTrees() {
    let n = 0;
    (this.treeList || []).forEach((it, k) => { if (it.moved && this.setTreePose(k, it.hx, it.hy, it.hrot)) n++; });
    return n;
  }

  _road() {
    // laterite road along the south (sim y = -16), its own strip so it continues beyond the mask
    const len = 3000, w = 7;
    const geo = new THREE.PlaneGeometry(len, w, 1, 1);
    geo.rotateX(-Math.PI / 2);
    const uv = geo.attributes.uv;
    for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * len / 3.7, uv.getY(i) * w / 3.7);
    const map = this.tex.dirt.clone(); map.needsUpdate = true;
    map.repeat.set(1, 1);
    const mat = new THREE.MeshStandardMaterial({ map, color: new THREE.Color('#d88a62'), roughness: 0.9, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
    // soft edges across the road width: alpha by v (uv.y spans 0..w/3.7)
    mat.onBeforeCompile = (sh) => {
      sh.fragmentShader = sh.fragmentShader.replace('#include <alphamap_fragment>', `
        float pxV = vMapUv.y / ${(w / 3.7).toFixed(4)};
        diffuseColor.a *= smoothstep(0.0, 0.18, pxV) * smoothstep(1.0, 0.82, pxV);`);
    };
    const road = new THREE.Mesh(geo, mat);
    road.position.copy(S2T(50, -16, 0.01));
    road.receiveShadow = true;
    road.renderOrder = 1;
    road.name = 'road';
    this.root.add(road);
    this.roadMesh = road;
    // power line on concrete poles, north side of the road
    const pole = P.powerPole();
    const poles = new THREE.Group(); poles.name = 'power-line';
    const wire = [];
    const span = 42;
    let prev = null;
    for (let x = -460; x <= 560; x += span) {
      const pp = pole.clone();
      pp.position.copy(S2T(x, -12, 0));
      pp.rotation.y = 0;
      poles.add(pp);
      if (prev !== null) {
        for (const [, hy, dz] of pole.userData.wireTops) {
          const n = 10;
          for (let i = 0; i < n; i++) {
            const f0 = i / n, f1 = (i + 1) / n;
            const sag = (f) => -1.1 * 4 * f * (1 - f);
            wire.push(prev + span * f0, hy + sag(f0), -(-12) + dz, prev + span * f1, hy + sag(f1), -(-12) + dz);
          }
        }
      }
      prev = x;
    }
    const wg = new THREE.BufferGeometry();
    wg.setAttribute('position', new THREE.Float32BufferAttribute(wire, 3));
    poles.add(new THREE.LineSegments(wg, new THREE.LineBasicMaterial({ color: 0x2a2d30 })));
    poles.traverse((o) => { if (o.isMesh) { o.castShadow = Math.abs(o.parent?.position.x - 50) < 140; } });
    this.root.add(poles);
    this.powerLine = poles;
  }

  _houses() {
    const g = new THREE.Group(); g.name = 'houses';
    const spots = [[-48, -34, 0.2], [-14, -38, -0.1], [118, -36, 0.05], [152, -31, 0.3], [206, -40, -0.2], [-96, -33, 0.1]];
    spots.forEach(([x, y, r], i) => {
      const h = P.farmHouse(this.seed + i * 13);
      h.position.copy(S2T(x, y, 0));
      h.rotation.y = r + Math.PI / 2;
      g.add(h);
      const tank = P.waterTank();
      tank.position.copy(S2T(x + 6, y + 2, 0));
      g.add(tank);
    });
    this.root.add(g);
    this.houses = g;
  }

  _fences() {
    // wooden posts + 3 wires along the south field edge (sim y = -4)
    const posts = [];
    for (let x = -56; x <= 156; x += 3) posts.push([x, -4.2]);
    const geo = P.fencePostGeometry();
    const im = new THREE.InstancedMesh(geo, new THREE.MeshStandardMaterial({ color: '#6b5a45', roughness: 0.9 }), posts.length);
    const m = new THREE.Matrix4();
    const rng = mulberry32(this.seed + 700);
    posts.forEach(([x, y], i) => {
      m.makeRotationZ((rng() - 0.5) * 0.06);
      m.setPosition(S2T(x, y, 0));
      im.setMatrixAt(i, m);
    });
    im.castShadow = true; im.receiveShadow = true;
    im.name = 'fence';
    this.root.add(im);
    this.fence = im;
    const w = [];
    for (const h of [0.45, 0.85, 1.25]) for (let i = 0; i < posts.length - 1; i++) {
      w.push(posts[i][0], h, -posts[i][1], posts[i + 1][0], h - 0.04, -posts[i + 1][1]);
    }
    const wg = new THREE.BufferGeometry();
    wg.setAttribute('position', new THREE.Float32BufferAttribute(w, 3));
    this.fenceWires = new THREE.LineSegments(wg, new THREE.LineBasicMaterial({ color: 0x4a4744 }));
    this.fenceWires.name = 'fence-wires';
    this.root.add(this.fenceWires);
  }

  // ---------------------------------------------------------------- per-scenario layout

  setLayout(layout) {
    if (this.layout && this.layout.sig === layout.sig) {
      if (this.onLayout) this.onLayout(layout, false);
      return false;
    }
    this.layout = layout;
    this._clearDyn();
    this._applyTheme(layout);
    const { occ, sheds, dress } = this._plan(layout);
    this.occ = occ;
    this.groundKey = '';
    this._useMask(layout, sheds, dress);
    this._buildCrops(occ);
    this._buildSheds(layout, sheds);
    this._buildAnchors(layout);
    this._buildDressing(dress);
    if (this.onLayout) this.onLayout(layout, true);
    return true;
  }

  /**
   * Sandbox: re-plan the crop field and the ground mask from the CURRENT positions of the scene
   * objects (dressing, decorative shed, anchor poles, moved trees) after a drag. `key` names the
   * edit state: '' = no edits (the layout's own plan; its mask comes from the cache); any other
   * key caches its mask under the layout signature + key. Returns the time taken (ms).
   */
  rebuildGround(key = '') {
    if (!this.layout || (this.groundKey || '') === key) return 0;
    const t0 = performance.now();
    const layout = this.layout;
    const cur = key ? this._currentObjects(layout) : null;
    const { occ, sheds, dress } = this._plan(layout, cur);
    this.occ = occ;
    this._useMask(layout, sheds, dress, cur, key);
    const old = this.dyn.getObjectByName('crops');
    const at = old ? this.dyn.children.indexOf(old) : -1;
    if (old) { this.dyn.remove(old); old.traverse((o) => { if (o.isInstancedMesh) o.dispose(); }); }
    this._buildCrops(occ);
    if (at >= 0) {                                   // keep the scene graph order (draw order) as built
      const fresh = this.dyn.children.pop();
      this.dyn.children.splice(at, 0, fresh);
    }
    this.groundKey = key;
    this.groundMs = performance.now() - t0;
    return this.groundMs;
  }

  /** current positions of the movable layout objects (sim coordinates) */
  _currentObjects(layout) {
    const pos = (o) => ({ x: o.position.x, y: -o.position.z, heading: o.rotation.y });
    const aabb = (x, y, hx, hy, h) => { const c = Math.abs(Math.cos(h)), s = Math.abs(Math.sin(h)); const ex = c * hx + s * hy, ey = s * hx + c * hy; return [x - ex, y - ey, x + ex, y + ey]; };
    const anchors = this.anchorGroup ? this.anchorGroup.children.map((o) => ({ id: o.userData.anchorId, ...pos(o) })) : layout.anchors;
    const dressing = this.dyn.getObjectByName('dressing');
    const dress = dressing ? dressing.children.map((o) => { const p = pos(o), r = o.userData.rectHalf || [1, 1]; return { kind: o.userData.kind, ...p, rect: aabb(p.x, p.y, r[0], r[1], p.heading - (o.userData.rectHeading || 0)) }; }) : [];
    const shedG = this.dyn.getObjectByName('sheds');
    const sheds = shedG ? shedG.children.map((o) => { const p = pos(o), r = o.userData.shedRect || { lenX: 8, lenY: 8, radio: false }; const b = aabb(p.x, p.y, r.lenX / 2, r.lenY / 2, p.heading); return { x0: b[0], y0: b[1], x1: b[2], y1: b[3], radio: r.radio }; }) : null;
    const trees = (this.treeList || []).filter((it) => it.moved);
    return { anchors, dress, sheds, trees };
  }

  /**
   * occupancy (crop / prop clearing), shed rects and dressing positions for one layout (pure, cheap).
   * cur (sandbox, from _currentObjects): use the objects where they are now instead of placing them.
   */
  _plan(layout, cur = null) {
    if (layout.theme === 'construction') return this._planSite(layout, cur);
    const occ = new Occupancy(MASK.x0, MASK.y0, MASK.x1, MASK.y1, 0.5);
    for (const v of layout.vehiclePaths) {
      const r = v.kind === 'robot' ? 1.6 : 3.1 + (v.width || 2) * 0.25;
      for (let i = 0; i < v.path.length - 1; i++) occ.markSegment(v.path[i][0], v.path[i][1], v.path[i + 1][0], v.path[i + 1][1], r);
    }
    for (const tr of layout.workerTracks) for (let i = 0; i < tr.length - 1; i++) occ.markSegment(tr[i][0], tr[i][1], tr[i + 1][0], tr[i + 1][1], 1.5);
    for (const o of layout.obstacles) occ.markRect(o.x0 - 2.5, o.y0 - 2.5, o.x1 + 2.5, o.y1 + 2.5);
    for (const a of cur ? cur.anchors : layout.anchors) occ.markSegment(a.x, a.y, a.x, a.y, 2.2);
    // scene dressing positions (must be free of the action)
    const sheds = (cur && cur.sheds) || (layout.obstacles.length ? layout.obstacles.map((o) => ({ ...o, radio: true }))
      : [{ x0: -32, y0: 42, x1: -23.6, y1: 53, radio: false }]);
    const dress = cur ? cur.dress : this._placeDressing(layout, sheds, occ);
    for (const d of dress) if (d.rect) occ.markRect(d.rect[0], d.rect[1], d.rect[2], d.rect[3]);
    for (const s of sheds) if (!s.radio) occ.markRect(s.x0 - 2, s.y0 - 2, s.x1 + 2, s.y1 + 2);
    if (cur) for (const it of cur.trees) occ.markSegment(it.x, it.y, it.x, it.y, treeFoot(it));
    return { occ, sheds, dress };
  }

  // ---------------------------------------------------------------- ground mask cache (C1)
  // The mask depends only on the layout signature (plots and trees are seeded), so each layout is
  // drawn once and kept as a GPU texture (LRU). Scenario switches then cost no mask work at all;
  // main.js warmup() visits every scenario at load, so all masks exist before the first frame.

  /** set the ground mask for a layout: from the cache, else draw it now (cur / key: sandbox edits) */
  _useMask(layout, sheds, dress, cur = null, key = '') {
    const cache = this._maskCache || (this._maskCache = new Map());
    const ck = key ? layout.sig + '#' + key : layout.sig;
    let tex = cache.get(ck);
    if (tex) { cache.delete(ck); cache.set(ck, tex); } // LRU: most recent last
    else {
      const t0 = performance.now();
      tex = this._buildMask(layout, sheds, dress, cur);
      this.maskMs = performance.now() - t0;
      cache.set(ck, tex);
      // two budgets: plain masks (one per layout, warmed at load) and sandbox edit masks (one per
      // drop). Edit masks never push a plain mask out, so a scene switch after an edit stays cheap.
      const cap = this.quality === 'low' ? 4 : 12, editCap = this.quality === 'low' ? 1 : 3;
      for (const edits of [true, false]) {
        const keys = [...cache.keys()].filter((k) => k.includes('#') === edits);
        let n = keys.length;
        for (const k of keys) {                        // oldest first
          if (n <= (edits ? editCap : cap)) break;
          const old = cache.get(k);
          if (old === tex || old === this.uniforms.tMask.value) continue; // never the one on screen
          old.dispose(); cache.delete(k); n--;
        }
      }
    }
    this.uniforms.tMask.value = tex;
  }

  _clearDyn() {
    const removed = [...this.dyn.children];
    for (const c of removed) {
      this.dyn.remove(c);
      c.traverse((o) => { if (o.isInstancedMesh && o.userData.ownGeo) o.geometry.dispose(); });
    }
    this._disposeUnused(removed);
    this.anchorLeds = [];
  }

  /**
   * free the GPU copies of what a layout built and nothing else in the scene still uses: the
   * baked anchors, their cloned LED materials, site dressing (new geometries and canvas textures
   * on every build). Shared caches (prop materials, PXM model geometry) stay alive while another
   * object uses them; one that is unused now is only re-uploaded if a later layout uses it again.
   */
  _disposeUnused(removed) {
    const texOf = (m, out) => {
      for (const k of Object.keys(m)) { const v = m[k]; if (v && v.isTexture) out.add(v); }
      if (m.uniforms) for (const k of Object.keys(m.uniforms)) { const v = m.uniforms[k] && m.uniforms[k].value; if (v && v.isTexture) out.add(v); }
    };
    const collect = (root, G, M, T) => root.traverse((o) => {
      if (o.geometry && !o.isInstancedMesh) G.add(o.geometry);
      const ms = o.material ? (Array.isArray(o.material) ? o.material : [o.material]) : [];
      for (const m of ms) { M.add(m); texOf(m, T); }
    });
    const G = new Set(), M = new Set(), T = new Set();
    for (const c of removed) collect(c, G, M, T);
    if (!G.size && !M.size) return;
    let top = this.root;
    while (top.parent) top = top.parent;
    const g2 = new Set(), m2 = new Set(), t2 = new Set();
    collect(top, g2, m2, t2);
    for (const g of G) if (!g2.has(g)) g.dispose();
    for (const t of T) if (!t2.has(t) && t !== this.uniforms.tMask.value) t.dispose();
    for (const m of M) if (!m2.has(m)) m.dispose();
  }

  _placeDressing(layout, sheds, occ) {
    const out = [];
    const s0 = sheds[0];
    const free = (x, y, r) => !occ.blocked(x, y, r);
    const tryPlace = (cands, r, make) => { for (const c of cands) if (free(c[0], c[1], r)) { out.push(make(c)); return true; } return false; };
    // pickup parked beside the first shed (west side first)
    tryPlace([[s0.x0 - 4.5, s0.y0 + 3], [s0.x0 - 4.5, s0.y1 - 3], [s0.x1 + 4.5, s0.y0 + 3], [(s0.x0 + s0.x1) / 2, s0.y0 - 5], [-20, 8]], 3.2,
      (c) => ({ kind: 'pickup', x: c[0], y: c[1], heading: Math.PI / 2 + 0.12, rect: [c[0] - 3, c[1] - 3, c[0] + 3, c[1] + 3] }));
    tryPlace([[(s0.x0 + s0.x1) / 2 + 1, s0.y0 - 3.2], [s0.x0 - 3, s0.y1 + 2.5], [s0.x1 + 3, s0.y0 - 2.5]], 1.4,
      (c) => ({ kind: 'water_tank', x: c[0], y: c[1], heading: 0, rect: [c[0] - 1.2, c[1] - 1.2, c[0] + 1.2, c[1] + 1.2] }));
    tryPlace([[s0.x0 - 2.5, s0.y1 - 1.5], [s0.x0 - 3, s0.y0 - 2], [s0.x1 + 2.5, s0.y0 - 2]], 1.6,
      (c) => ({ kind: 'straw', x: c[0], y: c[1], heading: 0.3, rect: [c[0] - 1.6, c[1] - 1, c[0] + 1.6, c[1] + 1] }));
    tryPlace([[s0.x0 - 1.2, s0.y0 - 1.6], [s0.x1 + 1.4, s0.y1 + 1.4]], 0.9,
      (c) => ({ kind: 'drums', x: c[0], y: c[1], heading: 0, rect: [c[0] - 1, c[1] - 1, c[0] + 1, c[1] + 1] }));
    // a straw stack and a second pickup at the far field corner (only when free)
    tryPlace([[2, 64], [96, 64], [-4, 4]], 2.2, (c) => ({ kind: 'straw', x: c[0], y: c[1], heading: -0.4, rect: [c[0] - 2, c[1] - 1.5, c[0] + 2, c[1] + 1.5] }));
    return out;
  }

  /**
   * Draw the layout mask (R dirt, G soil, B darkening) and upload it. The three layers are drawn
   * on GPU-backed 2D canvases (no willReadFrequently, no getImageData: a CPU canvas with per-shape
   * blur filters took 6-7 s), packed into one canvas with multiply / lighter compositing and
   * uploaded straight from that canvas. The canvases are shared between builds: the texture is
   * uploaded at once (renderer.initTexture), so redrawing them later cannot change it.
   */
  _buildMask(layout, sheds, dress, cur = null) {
    if (layout.theme === 'construction') return this._buildSiteMask(layout, dress, cur);
    const N = MASK.size;
    const sx = N / (MASK.x1 - MASK.x0), sy = N / (MASK.y1 - MASK.y0);
    const X = (x) => (x - MASK.x0) * sx, Y = (y) => (y - MASK.y0) * sy;
    const cv = this._maskCanvases || (this._maskCanvases = [0, 1, 2].map(() => {
      const c = typeof OffscreenCanvas !== 'undefined' ? new OffscreenCanvas(N, N) : Object.assign(document.createElement('canvas'), { width: N, height: N });
      return { c, ctx: c.getContext('2d') };
    }));
    for (const { ctx } of cv) {
      ctx.globalCompositeOperation = 'source-over'; ctx.filter = 'none'; ctx.globalAlpha = 1;
      ctx.fillStyle = '#000'; ctx.fillRect(0, 0, N, N);
      ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    }
    const [dirt, soil, dark] = cv;
    const rng = mulberry32(this.seed + 900);
    // soil plots with ragged edges
    for (const p of this.plots) {
      if (p.type === 'grass') continue;
      const ctx = soil.ctx;
      ctx.filter = 'blur(2px)';
      ctx.fillStyle = p.type === 'bare' ? '#fff' : p.core ? '#fff' : '#d0d0d0';
      ctx.beginPath();
      const pts = [];
      const steps = 14;
      for (let i = 0; i < steps; i++) pts.push([p.x0 + ((p.x1 - p.x0) * i) / steps, p.y0 + (rng() - 0.5) * 0.8]);
      for (let i = 0; i < steps; i++) pts.push([p.x1 + (rng() - 0.5) * 0.8, p.y0 + ((p.y1 - p.y0) * i) / steps]);
      for (let i = 0; i < steps; i++) pts.push([p.x1 - ((p.x1 - p.x0) * i) / steps, p.y1 + (rng() - 0.5) * 0.8]);
      for (let i = 0; i < steps; i++) pts.push([p.x0 + (rng() - 0.5) * 0.8, p.y1 - ((p.y1 - p.y0) * i) / steps]);
      pts.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
      ctx.closePath(); ctx.fill();
      // darker damp furrow edge along the plot border
      dark.ctx.filter = 'blur(3px)';
      dark.ctx.strokeStyle = 'rgba(255,255,255,0.18)';
      dark.ctx.lineWidth = 0.8 * sx;
      dark.ctx.strokeRect(X(p.x0), Y(p.y0), (p.x1 - p.x0) * sx, (p.y1 - p.y0) * sy);
    }
    const poly = (ctx, path) => { ctx.beginPath(); path.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.stroke(); };
    const offsetPath = (path, d) => {
      // polyline offset to the left by d (sim units), mitred at joints
      const out = [];
      for (let i = 0; i < path.length; i++) {
        const a = path[Math.max(0, i - 1)], b = path[Math.min(path.length - 1, i + 1)];
        let dx = b[0] - a[0], dy = b[1] - a[1];
        const L = Math.hypot(dx, dy) || 1; dx /= L; dy /= L;
        out.push([path[i][0] - dy * d, path[i][1] + dx * d]);
      }
      return out;
    };
    // tracks along each vehicle path (+ run-off beyond the ends), ruts, a grassy centre strip
    for (const v of layout.vehiclePaths) {
      const path = v.path.slice();
      if (path.length >= 2) { // extend 15 m at both ends so tracks leave the frame naturally
        const ext = (p0, p1, L) => { const dx = p1[0] - p0[0], dy = p1[1] - p0[1], n = Math.hypot(dx, dy) || 1; return [p1[0] + (dx / n) * L, p1[1] + (dy / n) * L]; };
        path.unshift(ext(path[1], path[0], v.kind === 'robot' ? 3 : 18));
        path.push(ext(path[path.length - 2], path[path.length - 1], v.kind === 'robot' ? 3 : 18));
      }
      const robot = v.kind === 'robot';
      const W = robot ? 1.4 : 4.4;
      dirt.ctx.filter = 'blur(3px)';
      dirt.ctx.strokeStyle = 'rgba(255,255,255,0.95)'; dirt.ctx.lineWidth = W * sx;
      poly(dirt.ctx, path);
      if (!robot) {
        dirt.ctx.filter = 'blur(2px)';
        dirt.ctx.strokeStyle = 'rgba(0,0,0,0.55)'; dirt.ctx.lineWidth = 0.55 * sx;
        poly(dirt.ctx, path);
        dark.ctx.filter = 'blur(1.5px)';
        dark.ctx.strokeStyle = 'rgba(255,255,255,0.42)'; dark.ctx.lineWidth = 0.42 * sx;
        poly(dark.ctx, offsetPath(path, 0.78)); poly(dark.ctx, offsetPath(path, -0.78));
        dark.ctx.strokeStyle = 'rgba(255,255,255,0.12)'; dark.ctx.lineWidth = 2.6 * sx;
        poly(dark.ctx, offsetPath(path, 2.35)); poly(dark.ctx, offsetPath(path, -2.35));
      }
    }
    // footpaths along the worker tracks
    for (const tr of layout.workerTracks) {
      dirt.ctx.filter = 'blur(3px)';
      dirt.ctx.strokeStyle = 'rgba(255,255,255,0.5)'; dirt.ctx.lineWidth = 1.1 * sx;
      poly(dirt.ctx, tr);
    }
    // shed yards + contact darkening
    for (const s of sheds) {
      dirt.ctx.filter = 'blur(6px)';
      dirt.ctx.fillStyle = 'rgba(255,255,255,0.75)';
      dirt.ctx.fillRect(X(s.x0 - 3), Y(s.y0 - 3), (s.x1 - s.x0 + 6) * sx, (s.y1 - s.y0 + 6) * sy);
      soil.ctx.filter = 'blur(4px)';
      soil.ctx.fillStyle = '#000';
      soil.ctx.fillRect(X(s.x0 - 3.5), Y(s.y0 - 3.5), (s.x1 - s.x0 + 7) * sx, (s.y1 - s.y0 + 7) * sy);
      dark.ctx.filter = 'blur(5px)';
      dark.ctx.fillStyle = 'rgba(255,255,255,0.35)';
      dark.ctx.fillRect(X(s.x0 - 0.5), Y(s.y0 - 0.5), (s.x1 - s.x0 + 1) * sx, (s.y1 - s.y0 + 1) * sy);
    }
    for (const d of dress) {
      dirt.ctx.filter = 'blur(5px)';
      dirt.ctx.fillStyle = 'rgba(255,255,255,0.55)';
      dirt.ctx.beginPath(); dirt.ctx.arc(X(d.x), Y(d.y), (d.kind === 'pickup' ? 3.6 : 1.8) * sx, 0, Math.PI * 2); dirt.ctx.fill();
    }
    for (const a of cur ? cur.anchors : layout.anchors) {
      dirt.ctx.filter = 'blur(3px)';
      dirt.ctx.fillStyle = 'rgba(255,255,255,0.7)';
      dirt.ctx.beginPath(); dirt.ctx.arc(X(a.x), Y(a.y), 1.3 * sx, 0, Math.PI * 2); dirt.ctx.fill();
    }
    // contact shadows of near trees (seeded places; a sandbox edit mask uses where they are now)
    for (const it of this.treeList) {
      const tx = cur ? it.x : it.hx, ty = cur ? it.y : it.hy;
      if (!it.near || tx < MASK.x0 || tx > MASK.x1 || ty < MASK.y0 || ty > MASK.y1) continue;
      const r = it.sp === 'bush' ? 1.6 : it.sp.startsWith('palm') ? 1.2 : 3.2;
      dark.ctx.filter = 'blur(8px)';
      dark.ctx.fillStyle = 'rgba(255,255,255,0.32)';
      dark.ctx.beginPath(); dark.ctx.arc(X(tx), Y(ty), r * it.s * sx, 0, Math.PI * 2); dark.ctx.fill();
    }
    // pack the three grey layers into one RGB canvas: grey x pure primary, then add
    const tint = (L, color) => {
      L.ctx.filter = 'none';
      L.ctx.globalCompositeOperation = 'multiply'; L.ctx.fillStyle = color; L.ctx.fillRect(0, 0, N, N);
      L.ctx.globalCompositeOperation = 'source-over';
    };
    tint(dirt, '#ff0000'); tint(soil, '#00ff00'); tint(dark, '#0000ff');
    dirt.ctx.globalCompositeOperation = 'lighter';
    dirt.ctx.drawImage(soil.c, 0, 0); dirt.ctx.drawImage(dark.c, 0, 0);
    dirt.ctx.globalCompositeOperation = 'source-over';
    const tex = new THREE.Texture(dirt.c);
    tex.flipY = false;              // row 0 = MASK.y0, like the shader's muv
    tex.premultiplyAlpha = false;
    tex.generateMipmaps = true;
    tex.minFilter = THREE.LinearMipmapLinearFilter;
    tex.magFilter = THREE.LinearFilter;
    tex.anisotropy = Math.min(8, this.aniso);
    tex.needsUpdate = true;
    this.renderer.initTexture(tex);  // upload now: the shared canvases are redrawn by the next build
    return tex;
  }

  _buildCrops(occ) {
    if (this.layout && this.layout.theme === 'construction') { this.cropCount = 0; return; }
    if (!this._tufts) {
      this._tufts = [0, 1, 2, 3].map((i) => tuftGeometry(this.seed * 31 + i * 7, { blades: 7, height: 1.0, spread: 0.6, width: 0.05, segs: 3 }));
      this._cropMat = new THREE.MeshStandardMaterial({ vertexColors: true, side: THREE.DoubleSide, roughness: 0.78, metalness: 0 });
      this._cropDepth = windify(this._cropMat, this.uniforms, { amp: 0.07, freq: 1.9, power: 2.0 });
    }
    const R = { x0: -34, y0: -3, x1: 134, y1: 70 }; // instanced crops only around the action
    const TILE = 24;
    const rng = mulberry32(this.seed + 1200);
    const tiles = new Map();
    const rowSp = 1.2, plantSp = 0.46;
    for (const p of this.plots) {
      if (p.type !== 'crop') continue;
      const x0 = Math.max(p.x0 + 0.7, R.x0), x1 = Math.min(p.x1 - 0.7, R.x1);
      const y0 = Math.max(p.y0 + 0.7, R.y0), y1 = Math.min(p.y1 - 0.7, R.y1);
      if (x1 <= x0 || y1 <= y0) continue;
      for (let y = Math.ceil(y0 / rowSp) * rowSp; y < y1; y += rowSp) {
        for (let x = x0 + rng() * plantSp; x < x1; x += plantSp * (0.85 + rng() * 0.3)) {
          if (rng() < 0.035) continue;
          const px = x + (rng() - 0.5) * 0.12, py = y + (rng() - 0.5) * 0.1;
          if (occ.blocked(px, py)) continue;
          const key = `${Math.floor(px / TILE)},${Math.floor(py / TILE)},${p.variant}`;
          if (!tiles.has(key)) tiles.set(key, []);
          tiles.get(key).push([px, py, p.stage * (0.78 + rng() * 0.44), rng() * Math.PI * 2, 0.86 + rng() * 0.28, rng()]);
        }
      }
    }
    const group = new THREE.Group(); group.name = 'crops';
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), p = new THREE.Vector3(), c = new THREE.Color();
    const up = new THREE.Vector3(0, 1, 0);
    let count = 0;
    for (const [key, items] of tiles) {
      const variant = +key.split(',')[2];
      const im = new THREE.InstancedMesh(this._tufts[variant], this._cropMat, items.length);
      items.forEach(([x, y, h, rot, tint, hue], i) => {
        q.setFromAxisAngle(up, rot);
        s.set(0.9 + 0.2 * hue, h, 0.9 + 0.2 * hue);
        m.compose(S2T(x, y, 0, p), q, s);
        im.setMatrixAt(i, m);
        c.setRGB(tint * (0.95 + 0.1 * hue), tint, tint * (0.85 + 0.15 * (1 - hue)));
        im.setColorAt(i, c);
      });
      im.castShadow = true; im.receiveShadow = true;
      im.customDepthMaterial = this._cropDepth;
      im.computeBoundingSphere();
      group.add(im);
      count += items.length;
    }
    this.cropCount = count;
    this.dyn.add(group);
  }

  _buildSheds(layout, sheds) {
    if (layout.theme === 'construction') return;           // the site has its own buildings
    const g = new THREE.Group(); g.name = 'sheds';
    sheds.forEach((s, i) => {
      const lenX = s.x1 - s.x0, lenY = s.y1 - s.y0;
      const cx = (s.x0 + s.x1) / 2, cy = (s.y0 + s.y1) / 2;
      // the solid back wall faces the nearest worker start: the worker walks along it and steps
      // out from behind the shed, which blocks the radio (m11); the open side faces away
      // (sim -> three: +y sim = -z three)
      let openSide = '+x';
      const ws = layout.workerStarts[0];
      if (ws && s.radio) {
        const dx = ws[0] - cx, dy = ws[1] - cy;
        if (Math.abs(dx) / lenX >= Math.abs(dy) / lenY) openSide = dx >= 0 ? '-x' : '+x';
        else openSide = dy >= 0 ? '+z' : '-z';
      }
      let obj;
      if (this.models.shed) {
        obj = fitModel(this.models.shed, lenX, lenY, openSide);
      } else {
        obj = P.shedForRect(lenX, lenY, { openSide, seed: this.seed + i });
      }
      obj.position.copy(S2T(cx, cy, 0));
      obj.userData.shedRect = { lenX, lenY, radio: !!s.radio };
      g.add(obj);
    });
    this.dyn.add(g);
  }

  _buildAnchors(layout) {
    if (layout.theme === 'construction' && layout.site) return this._buildSiteAnchors(layout);
    const g = new THREE.Group(); g.name = 'anchors';
    for (const a of layout.anchors) {
      let obj;
      if (this.models.anchor) {
        obj = clonePXM(this.models.anchor, { uniqueMaterials: true });
        const leds = obj.userData.roles?.led || [];
        for (const l of leds) if (l.material) this.anchorLeds.push(l);
      } else {
        obj = P.anchorPole();
        obj.userData.led.material = obj.userData.led.material.clone();
        this.anchorLeds.push(obj.userData.led);
      }
      obj.position.copy(S2T(a.x, a.y, 0));
      obj.userData.anchorId = a.id;
      g.add(obj);
    }
    this.anchorGroup = g;
    this.dyn.add(g);
  }

  _buildDressing(dress) {
    const g = new THREE.Group(); g.name = 'dressing';
    for (const d of dress) {
      let obj;
      if (d.kind === 'pickup') obj = this.models.pickup ? clonePXM(this.models.pickup) : P.pickup();
      else if (d.kind === 'water_tank') obj = this.models.water_tank ? clonePXM(this.models.water_tank) : P.waterTank();
      else if (d.kind === 'straw') obj = this.models.straw ? clonePXM(this.models.straw) : P.strawStack(8, Math.round(d.x * 7 + d.y));
      else if (d.kind === 'drums') { obj = new THREE.Group(); obj.add(P.drum(false), P.drum(true).translateX(0.65), P.drum(false).translateZ(0.62)); }
      else obj = siteDressing(d);
      if (!obj) continue;
      obj.position.copy(S2T(d.x, d.y, 0));
      obj.rotation.y = d.heading;
      obj.userData.kind = d.kind;
      obj.userData.rectHalf = d.rect ? [(d.rect[2] - d.rect[0]) / 2, (d.rect[3] - d.rect[1]) / 2] : [1, 1];
      obj.userData.rectHeading = d.heading;
      obj.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
      g.add(obj);
    }
    this.dyn.add(g);
  }

  // ---------------------------------------------------------------- construction theme

  /** farm statics / site visibility, ground textures and ground hole for layout.theme */
  _applyTheme(layout) {
    const con = layout.theme === 'construction';
    const site = con ? layout.site : null;
    const fs = this.farmStatic;
    for (const o of [fs.houses, fs.fence, fs.fenceWires]) if (o) o.visible = !con;
    // power poles within 6 m of the gate driveway (none with today's 42 m span; kept generic)
    const gate = site ? (site.features || []).find((f) => f.kind === 'gate') : null;
    const gx0 = gate ? Math.min(gate.rect[0], gate.rect[2]) : 0, gx1 = gate ? Math.max(gate.rect[0], gate.rect[2]) : 0;
    if (fs.powerLine) {
      for (const c of fs.powerLine.children) {
        if (c.isLineSegments) continue;
        const x = c.position.x;
        c.visible = !(gate && x > gx0 - 6 && x < gx1 + 6);
      }
    }
    // trees inside the site area: zero-scale instances (restored for the farm)
    const R = [-4, -4, 124, 76];
    const mtx = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), sc = new THREE.Vector3();
    const touched = new Set();
    for (const it of this.treeList || []) {
      const hide = con && it.x >= R[0] && it.x <= R[2] && it.y >= R[1] && it.y <= R[3];
      if (!!it.themeHidden === hide) continue;
      it.themeHidden = hide;
      q.setFromAxisAngle(up, it.rot);
      mtx.compose(S2T(it.x, it.y, 0), q, sc.setScalar(hide ? 0 : it.s));
      for (const [im, i] of it.inst) { im.setMatrixAt(i, mtx); im.instanceMatrix.needsUpdate = true; touched.add(im); }
    }
    for (const im of touched) im.computeBoundingSphere();
    // ground: laterite / excavated soil samplers under construction (same program, pxground2)
    const gu = this.groundMat.userData.groundUniforms;
    if (con && !this._siteTexF) this._siteTexF = siteTextures(this.seed);
    if (con) {
      const an = Math.min(16, this.aniso);
      const lat = this._siteTexF.laterite(), exc = this._siteTexF.excavated();
      lat.anisotropy = an; exc.anisotropy = an;
      gu.tDirt.value = lat; gu.tSoil.value = exc;
    } else { gu.tDirt.value = this.tex.dirt; gu.tSoil.value = this.tex.soil; }
    // ground plane with a hole over each pit (the pit walls and floor come from site.js)
    const pits = site ? sitePitRects(site) : [];
    const gk = JSON.stringify(pits);
    if ((this._groundGeoKey || '[]') !== gk) {
      if (!this._groundPlane) this._groundPlane = this.ground.geometry;
      if (this.ground.geometry !== this._groundPlane) this.ground.geometry.dispose();
      this.ground.geometry = pits.length ? groundWithHoles(pits) : this._groundPlane;
      this._groundGeoKey = gk;
    }
    // the site itself: built once per site signature, then only shown / hidden
    for (const g of this.siteCache.values()) g.visible = false;
    this.site = null;
    this.siteStatic.visible = !!site;
    if (site) {
      const k = siteSig(site);
      let g = this.siteCache.get(k);
      if (!g) {
        const t0 = performance.now();
        g = buildSite(site, this.seed, this._siteTexF);
        this.siteMs = performance.now() - t0;
        this.siteCache.set(k, g);
        this.siteStatic.add(g);
      }
      g.visible = true;
      this.site = g;
    }
    this.theme = con ? 'construction' : 'farm';
  }

  /** construction occupancy: action (paths, tracks), every feature, road, path; site dressing */
  _planSite(layout, cur = null) {
    const occ = new Occupancy(MASK.x0, MASK.y0, MASK.x1, MASK.y1, 0.5);
    const site = layout.site || {};
    for (const v of layout.vehiclePaths) {
      const r = 3.1 + (v.width || 2) * 0.25 + (v.kind === 'wrecking_crane' ? 1.0 : 0);
      for (let i = 0; i < v.path.length - 1; i++) occ.markSegment(v.path[i][0], v.path[i][1], v.path[i + 1][0], v.path[i + 1][1], r);
    }
    for (const tr of layout.workerTracks) for (let i = 0; i < tr.length - 1; i++) occ.markSegment(tr[i][0], tr[i][1], tr[i + 1][0], tr[i + 1][1], 1.5);
    for (const a of cur ? cur.anchors : layout.anchors) occ.markSegment(a.x, a.y, a.x, a.y, 1.2);
    for (const f of siteRects(site)) occ.markRect(f.x0 - 0.8, f.y0 - 0.8, f.x1 + 0.8, f.y1 + 0.8);
    for (const r of [...(site.roads || []), ...(site.paths || [])]) occ.markRect(r.rect[0], r.rect[1], r.rect[2], r.rect[3]);
    for (const s of site.signs || []) occ.markSegment(s.at[0], s.at[1], s.at[0], s.at[1], 1.4);
    const dress = cur ? cur.dress : this._placeSiteDressing(layout, occ);
    for (const d of dress) if (d.rect) occ.markRect(d.rect[0], d.rect[1], d.rect[2], d.rect[3]);
    if (cur) for (const it of cur.trees) occ.markSegment(it.x, it.y, it.x, it.y, treeFoot(it));
    return { occ, sheds: [], dress };
  }

  /** seeded site dressing on free ground (not in SIM data; never on a track, path or feature) */
  _placeSiteDressing(layout, occ) {
    const out = [];
    const site = layout.site || {};
    const hd = (site.hoarding && site.hoarding.rect) || site.bounds || [0, 0, 120, 72];
    const inside = (x, y, hx, hy) => x - hx > hd[0] + 0.4 && x + hx < hd[2] - 0.4 && y - hy > hd[1] + 0.4 && y + hy < hd[3] - 0.4;
    const free = (x, y, hx, hy, h) => {
      if (!inside(x, y, hx, hy)) return false;
      const c = Math.abs(Math.cos(h)), s = Math.abs(Math.sin(h)), ex = c * hx + s * hy, ey = s * hx + c * hy;
      for (let u = -ex; u <= ex + 1e-6; u += Math.max(0.5, ex)) for (let v = -ey; v <= ey + 1e-6; v += Math.max(0.5, ey)) if (occ.blocked(x + u, y + v)) return false;
      return true;
    };
    const tryPlace = (kind, cands, hx, hy, heading = 0, extra = {}) => {
      for (const [x, y] of cands) {
        if (!free(x, y, hx, hy, heading)) continue;
        const c = Math.abs(Math.cos(heading)), s = Math.abs(Math.sin(heading)), ex = c * hx + s * hy, ey = s * hx + c * hy;
        const d = { kind, x, y, heading, rect: [x - ex, y - ey, x + ex, y + ey], ...extra };
        out.push(d);
        occ.markRect(d.rect[0] - 0.3, d.rect[1] - 0.3, d.rect[2] + 0.3, d.rect[3] + 0.3);
        return true;
      }
      return false;
    };
    tryPlace('pickup', [[16, 27], [24, 28.5], [14, 40], [3.5, 40]], 2.7, 1.0, 0);
    tryPlace('generator', [[15.5, 31], [3, 27], [14.5, 36], [2.5, 44]], 1.3, 0.6, Math.PI / 2);
    tryPlace('water_tank', [[30.8, 70.3], [2, 70.3], [33, 51]], 0.8, 0.8, 0);
    tryPlace('water_tank', [[2, 70.3], [2, 60], [33, 51]], 0.8, 0.8, 0);
    tryPlace('motorbikes', [[12, 50.6], [20, 50.6], [3, 46]], 2.4, 0.9, 0);
    tryPlace('drums', [[4.5, 18.8], [8, 18.8], [19.5, 26]], 0.7, 0.7, 0);
    tryPlace('cement', [[43.5, 8.2], [42.5, 6.8], [45.5, 9.6], [32, 9.5]], 1.4, 0.6, 0);
    tryPlace('cones', [[38.6, 16.6], [47.6, 16.6], [66, 16.8]], 1.9, 0.3, 0, { n: 4 });
    tryPlace('cones', [[86.5, 8], [88, 12], [72, 2.5]], 1.9, 0.3, Math.PI / 2, { n: 4 });
    tryPlace('plywood', [[66.5, 34], [66.5, 44], [68, 52.5]], 1.3, 0.7, Math.PI / 2);
    tryPlace('plywood', [[66.5, 44], [66.5, 38], [68, 30]], 1.3, 0.7, Math.PI / 2);
    tryPlace('drums', [[116.5, 13], [100, 14], [92, 6]], 0.7, 0.7, 0);
    return out;
  }

  /** construction mask: R laterite (site base, roads, driveway), G excavated soil (pit rim, spoil), B ruts / contact */
  _buildSiteMask(layout, dress, cur = null) {
    const N = MASK.size;
    const sx = N / (MASK.x1 - MASK.x0), sy = N / (MASK.y1 - MASK.y0);
    const X = (x) => (x - MASK.x0) * sx, Y = (y) => (y - MASK.y0) * sy;
    const cv = this._maskCanvases || (this._maskCanvases = [0, 1, 2].map(() => {
      const c = typeof OffscreenCanvas !== 'undefined' ? new OffscreenCanvas(N, N) : Object.assign(document.createElement('canvas'), { width: N, height: N });
      return { c, ctx: c.getContext('2d') };
    }));
    for (const { ctx } of cv) {
      ctx.globalCompositeOperation = 'source-over'; ctx.filter = 'none'; ctx.globalAlpha = 1;
      ctx.fillStyle = '#000'; ctx.fillRect(0, 0, N, N);
      ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    }
    const [dirt, soil, dark] = cv;
    const site = layout.site || {};
    const rng = mulberry32(this.seed + 950);
    const rect = (ctx, r, pad = 0) => ctx.fillRect(X(Math.min(r[0], r[2]) - pad), Y(Math.min(r[1], r[3]) - pad), (Math.abs(r[2] - r[0]) + 2 * pad) * sx, (Math.abs(r[3] - r[1]) + 2 * pad) * sy);
    const disc = (ctx, x, y, r) => { ctx.beginPath(); ctx.arc(X(x), Y(y), r * sx, 0, Math.PI * 2); ctx.fill(); };
    const poly = (ctx, path) => { ctx.beginPath(); path.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.stroke(); };
    const hd = (site.hoarding && site.hoarding.rect) || site.bounds || [0, 0, 120, 72];
    // site base = compacted earth: excavated soil (G) half covered by laterite (R), mottled; the
    // haul roads and the driveway are full laterite; a little grass is left along the hoarding
    soil.ctx.filter = 'blur(3px)'; soil.ctx.fillStyle = 'rgba(255,255,255,0.92)';
    rect(soil.ctx, hd, -0.1);
    dirt.ctx.filter = 'blur(3px)'; dirt.ctx.fillStyle = 'rgba(255,255,255,0.58)';
    rect(dirt.ctx, hd, -0.1);
    dirt.ctx.filter = 'blur(18px)';
    for (let i = 0; i < 70; i++) {                       // large mottling: redder / browner patches
      const x = hd[0] + rng() * (hd[2] - hd[0]), y = hd[1] + rng() * (hd[3] - hd[1]);
      dirt.ctx.fillStyle = rng() < 0.5 ? `rgba(255,255,255,${0.12 + rng() * 0.2})` : `rgba(0,0,0,${0.12 + rng() * 0.2})`;
      disc(dirt.ctx, x, y, 3 + rng() * 7);
    }
    for (let i = 0; i < 46; i++) {                       // weedy patches along the hoarding
      const side = (rng() * 4) | 0, t = rng();
      const x = side < 2 ? hd[0] + t * (hd[2] - hd[0]) : side === 2 ? hd[0] + 0.8 + rng() * 3 : hd[2] - 0.8 - rng() * 3;
      const y = side >= 2 ? hd[1] + t * (hd[3] - hd[1]) : side === 0 ? hd[1] + 0.8 + rng() * 3 : hd[3] - 0.8 - rng() * 3;
      const r = 1.2 + rng() * 2.8, a = 0.25 + rng() * 0.35;
      dirt.ctx.filter = 'blur(12px)'; dirt.ctx.fillStyle = `rgba(0,0,0,${a})`; disc(dirt.ctx, x, y, r);
      soil.ctx.filter = 'blur(12px)'; soil.ctx.fillStyle = `rgba(0,0,0,${a})`; disc(soil.ctx, x, y, r);
    }
    dirt.ctx.filter = 'blur(2px)';
    dirt.ctx.fillStyle = '#fff';
    for (const r of site.roads || []) rect(dirt.ctx, r.rect);
    const gate = (site.features || []).find((f) => f.kind === 'gate');
    if (gate) rect(dirt.ctx, [Math.min(gate.rect[0], gate.rect[2]), -13.2, Math.max(gate.rect[0], gate.rect[2]), hd[1] + 1.5]);
    // vehicle paths: compacted track (R) + two ruts and soft shoulders (B)
    for (const v of layout.vehiclePaths) {
      if (v.path.length < 2) continue;
      const W = 2.2 + (v.width || 2) * 0.55;
      dirt.ctx.filter = 'blur(3px)'; dirt.ctx.strokeStyle = '#fff'; dirt.ctx.lineWidth = W * sx;
      poly(dirt.ctx, v.path);
      const half = (v.width || 2) * 0.38;
      dark.ctx.filter = 'blur(1.5px)'; dark.ctx.strokeStyle = 'rgba(255,255,255,0.40)'; dark.ctx.lineWidth = 0.45 * sx;
      poly(dark.ctx, offsetPolyline(v.path, half)); poly(dark.ctx, offsetPolyline(v.path, -half));
    }
    // G: excavated soil around the pit (rim) and under / around the spoil heap; laterite knocked out there
    const ellipse = (ctx, r, pad) => {
      const cx = (r[0] + r[2]) / 2, cy = (r[1] + r[3]) / 2, rx = Math.abs(r[2] - r[0]) / 2 + pad, ry = Math.abs(r[3] - r[1]) / 2 + pad;
      ctx.beginPath(); ctx.ellipse(X(cx), Y(cy), rx * sx, ry * sy, 0, 0, Math.PI * 2); ctx.fill();
    };
    for (const f of site.features || []) {
      if (f.kind !== 'pit' && f.kind !== 'spoil_heap') continue;
      const pit = f.kind === 'pit';
      const shape = pit ? (ctx, pad) => rect(ctx, f.rect, pad) : (ctx, pad) => ellipse(ctx, f.rect, pad);
      soil.ctx.filter = 'blur(8px)'; soil.ctx.fillStyle = '#fff'; shape(soil.ctx, pit ? 1.6 : 2.2);
      dirt.ctx.filter = 'blur(8px)'; dirt.ctx.fillStyle = 'rgba(0,0,0,0.9)'; shape(dirt.ctx, pit ? 1.1 : 1.6);
      dark.ctx.filter = 'blur(10px)'; dark.ctx.fillStyle = 'rgba(255,255,255,0.10)'; shape(dark.ctx, pit ? 0.8 : 0.6);
      if (pit) {                                         // spill from the dig edge (same discs in R and G)
        for (let i = 0; i < 8; i++) {
          const x = f.rect[2] + 1 + rng() * 4, y = f.rect[1] + rng() * (f.rect[3] - f.rect[1]), r = 0.6 + rng() * 1.2;
          dirt.ctx.filter = 'blur(5px)'; dirt.ctx.fillStyle = 'rgba(0,0,0,0.6)'; disc(dirt.ctx, x, y, r);
          soil.ctx.filter = 'blur(5px)'; soil.ctx.fillStyle = '#fff'; disc(soil.ctx, x, y, r + 0.3);
        }
      }
    }
    // B: contact darkening under buildings, wet patches by the toilets and the canteen
    dark.ctx.filter = 'blur(5px)'; dark.ctx.fillStyle = 'rgba(255,255,255,0.30)';
    for (const r of siteRects(site)) if (!['pit', 'spoil_heap', 'scaffold', 'rc_frame'].includes(r.kind)) rect(dark.ctx, [r.x0, r.y0, r.x1, r.y1], 0.5);
    dark.ctx.filter = 'blur(10px)';
    for (const r of siteRects(site)) {
      if (r.kind !== 'container20' && !(r.kind === 'open_shed' && r.id === 'canteen')) continue;
      dark.ctx.fillStyle = 'rgba(255,255,255,0.35)';
      disc(dark.ctx, r.x0 - 1.2, (r.y0 + r.y1) / 2, 1.8);
    }
    for (const d of dress) { dark.ctx.filter = 'blur(4px)'; dark.ctx.fillStyle = 'rgba(255,255,255,0.22)'; disc(dark.ctx, d.x, d.y, 1.2); }
    // tree contact shadows (only the trees still shown, outside the site)
    for (const it of this.treeList) {
      if (it.themeHidden) continue;
      const tx = cur ? it.x : it.hx, ty = cur ? it.y : it.hy;
      if (!it.near || tx < MASK.x0 || tx > MASK.x1 || ty < MASK.y0 || ty > MASK.y1) continue;
      const r = it.sp === 'bush' ? 1.6 : it.sp.startsWith('palm') ? 1.2 : 3.2;
      dark.ctx.filter = 'blur(8px)'; dark.ctx.fillStyle = 'rgba(255,255,255,0.32)';
      disc(dark.ctx, tx, ty, r * it.s);
    }
    // pack the three grey layers into one RGB canvas (as the farm mask)
    const tint = (L, color) => {
      L.ctx.filter = 'none';
      L.ctx.globalCompositeOperation = 'multiply'; L.ctx.fillStyle = color; L.ctx.fillRect(0, 0, N, N);
      L.ctx.globalCompositeOperation = 'source-over';
    };
    tint(dirt, '#ff0000'); tint(soil, '#00ff00'); tint(dark, '#0000ff');
    dirt.ctx.globalCompositeOperation = 'lighter';
    dirt.ctx.drawImage(soil.c, 0, 0); dirt.ctx.drawImage(dark.c, 0, 0);
    dirt.ctx.globalCompositeOperation = 'source-over';
    const tex = new THREE.Texture(dirt.c);
    tex.flipY = false;
    tex.premultiplyAlpha = false;
    tex.generateMipmaps = true;
    tex.minFilter = THREE.LinearMipmapLinearFilter;
    tex.magFilter = THREE.LinearFilter;
    tex.anisotropy = Math.min(8, this.aniso);
    tex.needsUpdate = true;
    this.renderer.initTexture(tex);
    return tex;
  }

  /** UWB anchors on their hosts (site.anchor_hosts[id] = {host, h}); the group origin = the true mount (x, y) */
  _buildSiteAnchors(layout) {
    const site = layout.site;
    const hosts = site.anchor_hosts || {};
    const rects = siteRects(site);
    const g = new THREE.Group(); g.name = 'anchors';
    const cx = (site.bounds ? (site.bounds[0] + site.bounds[2]) / 2 : 60), cy = (site.bounds ? (site.bounds[1] + site.bounds[3]) / 2 : 36);
    const galv = P.pm('#a9b0b4', 0.7, 0.4), timber = P.pm('#8a6a48', 0, 0.85);
    const tube = (x0, y0, z0, x1, y1, z1, r, m) => {        // three-space tube from a to b
      const a = new THREE.Vector3(x0, y0, z0), b = new THREE.Vector3(x1, y1, z1), d = b.clone().sub(a);
      const t = new THREE.Mesh(new THREE.CylinderGeometry(r, r, d.length(), 8), m);
      t.position.copy(a).add(b).multiplyScalar(0.5);
      t.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize());
      t.castShadow = true;
      return t;
    };
    for (const a of layout.anchors) {
      const hs = hosts[a.id] || { host: 'pole', h: 3.0 };
      const h = hs.h || 3.0;
      const obj = new THREE.Group();
      obj.position.copy(S2T(a.x, a.y, 0));
      obj.userData.anchorId = a.id;
      obj.userData.host = hs.host;
      // nearest feature footprint (the host) and the outward direction for the module
      let near = null, nd = Infinity;
      for (const r of rects) {
        const dx = Math.max(r.x0 - a.x, 0, a.x - r.x1), dy = Math.max(r.y0 - a.y, 0, a.y - r.y1), d = Math.hypot(dx, dy);
        if (d < nd) { nd = d; near = r; }
      }
      const structural = ['container', 'booth', 'scaffold', 'core', 'shed'].includes(hs.host);
      let ox = cx - a.x, oy = cy - a.y;
      if (structural && near && nd < 2) { ox = a.x - (near.x0 + near.x1) / 2; oy = a.y - (near.y0 + near.y1) / 2; }
      const L = Math.hypot(ox, oy) || 1; ox /= L; oy /= L;
      let mx = 0, my = 0;                                   // module mount offset (sim, from the anchor point)
      if (hs.host === 'mast') {
        const mast = P.floodMast(Math.max(6.5, h + 2.5), h);
        mast.rotation.y = Math.atan2(ox, -oy);               // lamp heads (+Z) toward the site centre
        obj.add(mast);
      } else if (hs.host === 'hoarding') {
        // extended hoarding post just inside the panels, tied back to the nearest hoarding line
        const hd = (site.hoarding && site.hoarding.rect) || site.bounds || [0, 0, 120, 72];
        const gaps = [[a.x - hd[0], -1, 0], [hd[2] - a.x, 1, 0], [a.y - hd[1], 0, -1], [hd[3] - a.y, 0, 1]];
        const [gap, ex, ey] = gaps.sort((p, q) => p[0] - q[0])[0];
        obj.add(new THREE.Mesh(new THREE.BoxGeometry(0.09, h + 0.35, 0.09), galv).translateY((h + 0.35) / 2));
        for (const zt of [1.0, Math.min(2.2, h - 0.4)]) obj.add(tube(0, zt, 0, ex * gap, zt, -ey * gap, 0.018, galv));
        ox = -ex; oy = -ey;                                   // module faces into the site
      } else if (hs.host === 'pole') {
        obj.add(new THREE.Mesh(new THREE.CylinderGeometry(0.2, 0.24, 0.3, 12), P.materials.concrete()).translateY(0.15));
        obj.add(tube(0, 0, 0, 0, h + 0.4, 0, 0.045, galv));
      } else if (hs.host === 'post') {
        const post = new THREE.Mesh(new THREE.BoxGeometry(0.1, h + 0.2, 0.1), timber);
        post.position.y = (h + 0.2) / 2; post.castShadow = true;
        obj.add(post);
      } else if (hs.host === 'column') {
        const rc = (site.features || []).find((f) => f.kind === 'rc_frame') || {};
        const cs = rc.col_size || 0.6;
        let cc = null, cd = Infinity;                       // nearest column centre
        for (const x of rc.cols_x || []) for (const y of rc.cols_y || []) { const d = Math.hypot(x - a.x, y - a.y); if (d < cd) { cd = d; cc = [x, y]; } }
        if (cc && cd > 0.05 && cd < cs) { ox = (a.x - cc[0]) / cd; oy = (a.y - cc[1]) / cd; }   // mount point given on the face
        else { mx = ox * cs / 2; my = oy * cs / 2; }        // column centre given: move to the face
      } else if (structural && near) {
        const roof = Math.abs((site.features || []).find((f) => f.id === near.id)?.h || 0);
        const inside = a.x >= near.x0 && a.x <= near.x1 && a.y >= near.y0 && a.y <= near.y1;
        if ((hs.host === 'container' || hs.host === 'booth') && roof > 0 && roof < h) {
          obj.add(tube(0, roof - 0.05, 0, 0, h + 0.15, 0, 0.03, galv));     // stub mast on the roof corner
        } else if (!inside && nd > 0.05) {                  // bracket to the nearest point of the host
          const px = Math.min(Math.max(a.x, near.x0), near.x1), py = Math.min(Math.max(a.y, near.y0), near.y1);
          obj.add(tube(0, h, 0, px - a.x, h, -(py - a.y), 0.022, galv));
        }
      }
      const puck = P.uwbPuck();
      puck.position.set(mx, h, -my);
      puck.rotation.y = Math.atan2(oy, ox);                 // module (+X) points outward (after the host set it)
      puck.userData.led.material = puck.userData.led.material.clone();
      this.anchorLeds.push(puck.userData.led);
      obj.add(puck);
      obj.traverse((o) => { if (o.isMesh) { o.castShadow = o.castShadow || false; o.receiveShadow = true; } });
      this._bakeAnchor(obj, puck.userData.led);
      g.add(obj);
    }
    this.anchorGroup = g;
    this.dyn.add(g);
  }

  /**
   * merge an anchor's host + module meshes into one vertex-coloured mesh (19 anchors x ~12 parts
   * would add ~200 draw calls); the blinking LED stays its own mesh. The anchor group keeps its
   * origin, ids and host (drag / labels / tests); userData.parts = the part group names.
   */
  _bakeAnchor(obj, led) {
    obj.updateMatrixWorld(true);
    const inv = obj.matrixWorld.clone().invert(), m4 = new THREE.Matrix4();
    const geos = [], meshes = [], parts = [];
    let cast = false;
    obj.traverse((o) => {
      if (o !== obj && o.isGroup && o.name) parts.push(o.name);
      if (!o.isMesh || o === led) return;
      meshes.push(o);
      let geo = o.geometry.clone();
      geo.applyMatrix4(m4.multiplyMatrices(inv, o.matrixWorld));
      if (!geo.attributes.normal) geo.computeVertexNormals();
      for (const a of Object.keys(geo.attributes)) if (a !== 'position' && a !== 'normal') geo.deleteAttribute(a);
      const c = o.material && o.material.color ? o.material.color : new THREE.Color(0.6, 0.6, 0.6);
      const n = geo.attributes.position.count, col = new Float32Array(n * 3);
      for (let i = 0; i < n; i++) { col[i * 3] = c.r; col[i * 3 + 1] = c.g; col[i * 3 + 2] = c.b; }
      geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
      geos.push(geo);
      cast = cast || o.castShadow;
    });
    if (!geos.length) return;
    if (led) obj.attach(led);
    for (const o of meshes) o.removeFromParent();
    for (const c of [...obj.children]) if (c !== led) obj.remove(c);
    if (!this._anchorBakeMat) this._anchorBakeMat = new THREE.MeshStandardMaterial({ vertexColors: true, metalness: 0.35, roughness: 0.6 });
    const baked = new THREE.Mesh(mergeGeometries(geos), this._anchorBakeMat);
    baked.name = 'anchor_baked';
    baked.castShadow = cast; baked.receiveShadow = true;
    obj.add(baked);
    obj.userData.parts = parts;
  }

  // ---------------------------------------------------------------- models from the integrator

  /** Replace a procedural prop with a loaded PXM group (or null = back to procedural). Rebuilds the layout. */
  setModel(kind, group) {
    this.models[kind] = group || null;
    if (this.layout) { const l = this.layout; this.layout = null; this.setLayout(l); }
  }

  /** Use every prop model that exists in window.PX_MODELS (call after the model scripts loaded). */
  useAvailableModels() {
    let changed = false;
    const pairs = [['shed', 'shed'], ['anchor', 'anchor_pole'], ['pickup', 'pickup'], ['water_tank', 'water_tank'], ['straw', 'hay_bale']];
    for (const [kind, name] of pairs) {
      if (hasPXM(name) && !this.models[kind]) { this.models[kind] = name; changed = true; }
    }
    if (changed && this.layout) { const l = this.layout; this.layout = null; this.setLayout(l); }
    return changed;
  }

  // ---------------------------------------------------------------- per frame

  /**
   * @param {object} o  {t: wind/ambient clock s, camera, focus: Vector3 (shadow centre), viewDist: m}
   */
  update({ t, camera, focus, viewDist = 40 }) {
    this.uniforms.uTime.value = t;
    if (camera) this.sky.position.copy(camera.position);
    // haze is for the horizon: a high (map / top-down) camera looks down through thin air
    if (camera && this.scene.fog) this.scene.fog.density = 0.0024 * Math.min(1, 45 / Math.max(45, camera.position.y));
    // shadow frustum follows the focus point, sized by the view distance, snapped to texels
    const half = THREE.MathUtils.clamp(viewDist * 0.85, 18, 85);
    const sh = this.sun.shadow;
    if (Math.abs(half - this._shadowHalf) > 0.5) {
      this._shadowHalf = half;
      Object.assign(sh.camera, { left: -half, right: half, top: half, bottom: -half });
      sh.camera.updateProjectionMatrix();
      sh.normalBias = 0.02 + half * 0.0009;
    }
    const f = focus || new THREE.Vector3(FIELD_CENTER[0], 0, -FIELD_CENTER[1]);
    const texel = (2 * half) / sh.mapSize.x;
    const r = f.dot(this._lr), u = f.dot(this._lu), d = f.dot(this.sunDir);
    const rs = Math.round(r / texel) * texel, us = Math.round(u / texel) * texel;
    const c = new THREE.Vector3().addScaledVector(this._lr, rs).addScaledVector(this._lu, us).addScaledVector(this.sunDir, d);
    this.sun.target.position.copy(c);
    this.sun.position.copy(c).addScaledVector(this.sunDir, 200);
    this.sun.target.updateMatrixWorld();
    // anchor LEDs blink (deterministic)
    const on = (t % 1) < 0.12;
    for (const l of this.anchorLeds) l.material.emissiveIntensity = on ? 3.5 : 0.25;
  }

  setQuality(q) {
    this.quality = q;
    const ms = q === 'low' ? 2048 : 4096;
    if (this.sun.shadow.mapSize.x !== ms) {
      this.sun.shadow.mapSize.set(ms, ms);
      if (this.sun.shadow.map) { this.sun.shadow.map.dispose(); this.sun.shadow.map = null; }
    }
  }
}

/** Clone a PXM model (name or group) and scale it to a sim footprint lenX x lenY, long side matched. */
function fitModel(nameOrGroup, lenX, lenY, front = null) {
  const obj = clonePXM(nameOrGroup);
  const bb = obj.userData.pxm ? obj.userData.pxm.bbox : new THREE.Box3().setFromObject(obj);
  const sx = bb.max.x - bb.min.x, sz = bb.max.z - bb.min.z;
  const wrap = new THREE.Group();
  const rot = (sx >= sz) !== (lenX >= lenY);
  // the model's front (open side) is its +z: of the two turns that fit the footprint, take the one
  // that puts the front toward `front` ('+x' | '-x' | '+z' | '-z', three.js axes)
  const want = { '+x': [1, 0], '-x': [-1, 0], '+z': [0, 1], '-z': [0, -1] }[front];
  let th = rot ? Math.PI / 2 : 0;
  if (want) {
    const cands = rot ? [Math.PI / 2, -Math.PI / 2] : [0, Math.PI];
    th = cands.reduce((b, a) => (Math.sin(a) * want[0] + Math.cos(a) * want[1] > Math.sin(b) * want[0] + Math.cos(b) * want[1] ? a : b));
    // keep the footprint centred whichever way it turns
    const cx = (bb.min.x + bb.max.x) / 2, cz = (bb.min.z + bb.max.z) / 2;
    obj.position.set(-(Math.cos(th) * cx + Math.sin(th) * cz), 0, -(-Math.sin(th) * cx + Math.cos(th) * cz));
  }
  if (th) obj.rotation.y = th;
  const mx = rot ? sz : sx, mz = rot ? sx : sz;
  const kx = lenX / (mx || 1), kz = lenY / (mz || 1);
  wrap.scale.set(kx, Math.min(1.15, kx, kz), kz);   // footprint from the data; height stays near real size
  wrap.add(obj);
  return wrap;
}

// ------------------------------------------------------------------ construction helpers

/** pit rects [x0, y0, x1, y1] (sim) of a site */
function sitePitRects(site) {
  return (site.features || []).filter((f) => f.kind === 'pit' && f.rect)
    .map((f) => [Math.min(f.rect[0], f.rect[2]), Math.min(f.rect[1], f.rect[3]), Math.max(f.rect[0], f.rect[2]), Math.max(f.rect[1], f.rect[3])]);
}

/** the 9 km ground plane with rectangular holes (sim rects); shape (x, y) = sim (x, y) -> three (x, 0, -y) */
function groundWithHoles(rects) {
  const H = 4500;
  const shape = new THREE.Shape([new THREE.Vector2(-H, -H), new THREE.Vector2(H, -H), new THREE.Vector2(H, H), new THREE.Vector2(-H, H)]);
  for (const [x0, y0, x1, y1] of rects) {
    shape.holes.push(new THREE.Path([new THREE.Vector2(x0, y0), new THREE.Vector2(x0, y1), new THREE.Vector2(x1, y1), new THREE.Vector2(x1, y0)]));
  }
  const geo = new THREE.ShapeGeometry(shape);
  geo.rotateX(-Math.PI / 2);
  return geo;
}

/** polyline offset to the left by d (sim units), mitred at joints */
function offsetPolyline(path, d) {
  const out = [];
  for (let i = 0; i < path.length; i++) {
    const a = path[Math.max(0, i - 1)], b = path[Math.min(path.length - 1, i + 1)];
    let dx = b[0] - a[0], dy = b[1] - a[1];
    const L = Math.hypot(dx, dy) || 1; dx /= L; dy /= L;
    out.push([path[i][0] - dy * d, path[i][1] + dx * d]);
  }
  return out;
}

/** construction dressing objects (generator, cones, motorbikes, cement, plywood); null for other kinds */
function siteDressing(d) {
  const g = new THREE.Group();
  if (d.kind === 'generator') g.add(P.generator());
  else if (d.kind === 'cones') {
    const n = d.n || 4;
    for (let i = 0; i < n; i++) { const c = P.cone(); c.position.x = (i - (n - 1) / 2) * 1.2; g.add(c); }
  } else if (d.kind === 'motorbikes') {
    const cols = ['#b8202a', '#1f4fa3', '#222428', '#c9c9c9', '#d4a017'];
    for (let i = 0; i < 5; i++) {
      const w = new THREE.Group();
      w.add(P.motorbike(cols[i], i));
      w.rotation.y = Math.PI / 2 + (i % 2 ? 0.08 : -0.06);   // parked side by side, nose to the north
      w.position.x = (i - 2) * 0.95;
      g.add(w);
    }
  } else if (d.kind === 'cement') {
    g.add(P.cementPallet(Math.round(d.x * 3 + d.y)));
    const b = P.cementPallet(Math.round(d.x + d.y * 5)); b.position.x = 1.35; b.rotation.y = 0.06; g.add(b);
  } else if (d.kind === 'plywood') {
    const wood = P.materials.woodLight(), batten = P.materials.wood();
    for (const x of [-0.9, 0, 0.9]) { const s = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 1.22), batten); s.position.set(x, 0.05, 0); g.add(s); }
    const stack = new THREE.Mesh(new THREE.BoxGeometry(2.44, 0.55, 1.22), wood); stack.position.y = 0.1 + 0.275; g.add(stack);
    const top = new THREE.Mesh(new THREE.BoxGeometry(2.44, 0.02, 1.22), P.pm('#c49a5a', 0, 0.8)); top.position.y = 0.66; top.rotation.y = 0.05; g.add(top);
  } else return null;
  return g;
}
