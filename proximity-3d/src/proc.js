// proc.js - seeded procedural helpers for the environment (no Math.random anywhere: same seed ->
// same scene, so screenshots are deterministic).
//   PRNG / noise:  mulberry32, hash2, valueNoise2 (tileable), fbm2
//   textures:      grassTexture, soilTexture, dirtTexture, macroTexture, leafTexture, frondTexture,
//                  smokeTexture, panelTexture (canvas / DataTexture, sRGB where it is colour);
//                  construction theme: lateriteTexture, gravelTexture, excavatedSoilTexture,
//                  concreteTexture
//   geometry:      tuftGeometry (crop tuft), broadleafTree, palmTree, bushGeometry, mergeGeometries
// Coordinates: three.js (Y up), metres.

import * as THREE from '../vendor/three.module.min.js';

// ------------------------------------------------------------------ PRNG + noise

export function mulberry32(seed) {
  let a = seed >>> 0;
  return function rng() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function hash2(ix, iy, seed = 0) {
  let h = (Math.imul(ix | 0, 374761393) + Math.imul(iy | 0, 668265263) + Math.imul(seed | 0, 2147483647)) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h ^= h >>> 16;
  return (h >>> 0) / 4294967296;
}

const fade = (t) => t * t * t * (t * (t * 6 - 15) + 10);

/** Value noise in [0,1). With `period` > 0 it tiles every `period` units. */
export function valueNoise2(x, y, period = 0, seed = 0) {
  const x0 = Math.floor(x), y0 = Math.floor(y);
  const fx = fade(x - x0), fy = fade(y - y0);
  let ax = x0, ay = y0, bx = x0 + 1, by = y0 + 1;
  if (period > 0) {
    ax = ((ax % period) + period) % period; bx = ((bx % period) + period) % period;
    ay = ((ay % period) + period) % period; by = ((by % period) + period) % period;
  }
  const v00 = hash2(ax, ay, seed), v10 = hash2(bx, ay, seed);
  const v01 = hash2(ax, by, seed), v11 = hash2(bx, by, seed);
  return (v00 + (v10 - v00) * fx) + ((v01 + (v11 - v01) * fx) - (v00 + (v10 - v00) * fx)) * fy;
}

/** Fractal value noise in ~[0,1). Tileable when `period` > 0 (base lattice period, doubles per octave). */
export function fbm2(x, y, octaves = 4, period = 0, seed = 0) {
  let s = 0, a = 0.5, f = 1, n = 0;
  for (let o = 0; o < octaves; o++) {
    s += a * valueNoise2(x * f, y * f, period ? period * f : 0, seed + o * 17);
    n += a; a *= 0.5; f *= 2;
  }
  return s / n;
}

const clamp01 = (v) => (v < 0 ? 0 : v > 1 ? 1 : v);
const lerp = (a, b, t) => a + (b - a) * t;

function hexRgb(hex) {
  const n = parseInt(hex.slice(1), 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}
function mixRgb(a, b, t) { return [lerp(a[0], b[0], t), lerp(a[1], b[1], t), lerp(a[2], b[2], t)]; }

function makeCanvas(w, h) {
  const c = typeof OffscreenCanvas !== 'undefined' ? new OffscreenCanvas(w, h) : Object.assign(document.createElement('canvas'), { width: w, height: h });
  return c;
}

function finishTexture(tex, { srgb = true, repeat = true, anisotropy = 8 } = {}) {
  tex.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace;
  if (repeat) tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.anisotropy = anisotropy;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  tex.needsUpdate = true;
  return tex;
}

// draw a short stroke on a tileable canvas (wraps across edges)
function wrapStroke(ctx, size, x0, y0, x1, y1, width, style) {
  ctx.strokeStyle = style;
  ctx.lineWidth = width;
  for (const ox of [-size, 0, size]) {
    for (const oy of [-size, 0, size]) {
      const minx = Math.min(x0, x1) + ox, maxx = Math.max(x0, x1) + ox;
      const miny = Math.min(y0, y1) + oy, maxy = Math.max(y0, y1) + oy;
      if (maxx < -4 || minx > size + 4 || maxy < -4 || miny > size + 4) continue;
      ctx.beginPath(); ctx.moveTo(x0 + ox, y0 + oy); ctx.lineTo(x1 + ox, y1 + oy); ctx.stroke();
    }
  }
}
function wrapDot(ctx, size, x, y, r, style) {
  ctx.fillStyle = style;
  for (const ox of [-size, 0, size]) {
    for (const oy of [-size, 0, size]) {
      const cx = x + ox, cy = y + oy;
      if (cx < -r || cx > size + r || cy < -r || cy > size + r) continue;
      ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.fill();
    }
  }
}

function fillNoise(ctx, size, fn) {
  const img = ctx.createImageData(size, size);
  const d = img.data;
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const c = fn(x, y);
      const i = (y * size + x) * 4;
      d[i] = c[0]; d[i + 1] = c[1]; d[i + 2] = c[2]; d[i + 3] = c.length > 3 ? c[3] : 255;
    }
  }
  ctx.putImageData(img, 0, 0);
}

const rgbStr = (c, a = 1) => `rgba(${c[0] | 0},${c[1] | 0},${c[2] | 0},${a})`;

// ------------------------------------------------------------------ textures

/** Field grass / verge: mixed greens with dry patches and blade strokes. Tile ~3 m. */
export function grassTexture(size = 512, seed = 11) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  const dark = hexRgb('#3f5a22'), mid = hexRgb('#5f7f2f'), light = hexRgb('#86a043'), dry = hexRgb('#9c9558');
  const P = 8;
  fillNoise(ctx, size, (x, y) => {
    const u = (x / size) * P, v = (y / size) * P;
    const n = fbm2(u, v, 5, P, seed);
    const d = fbm2(u * 0.5 + 3.1, v * 0.5 + 7.7, 3, P / 2, seed + 5);
    let c = mixRgb(dark, mid, clamp01(n * 1.6 - 0.25));
    c = mixRgb(c, light, clamp01((n - 0.55) * 3));
    c = mixRgb(c, dry, clamp01((d - 0.58) * 2.6) * 0.65);
    const g = 0.9 + 0.2 * hash2(x, y, seed + 9);
    return [c[0] * g, c[1] * g, c[2] * g];
  });
  const rng = mulberry32(seed * 7 + 1);
  for (let i = 0; i < size * 7; i++) {
    const x = rng() * size, y = rng() * size;
    const ang = -Math.PI / 2 + (rng() - 0.5) * 1.4;
    const len = 3 + rng() * 9;
    const t = rng();
    const col = t < 0.45 ? mixRgb(dark, mid, rng()) : t < 0.85 ? mixRgb(mid, light, rng()) : mixRgb(light, dry, rng());
    wrapStroke(ctx, size, x, y, x + Math.cos(ang) * len, y + Math.sin(ang) * len, 1 + rng() * 1.2, rgbStr(col, 0.55 + rng() * 0.4));
  }
  return finishTexture(new THREE.CanvasTexture(cv));
}

/** Ploughed soil with furrow ridges along the texture U axis (world X): 2 ridges per tile. */
export function soilTexture(size = 512, seed = 23) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  const deep = hexRgb('#4a3524'), base = hexRgb('#6e5139'), top = hexRgb('#8f6f4f'), dust = hexRgb('#a88b68');
  const P = 8;
  fillNoise(ctx, size, (x, y) => {
    const u = (x / size) * P, v = (y / size) * P;
    const n = fbm2(u, v, 5, P, seed);
    const ridge = 0.5 + 0.5 * Math.cos(((y / size) * 2) * Math.PI * 2 + (fbm2(u, v, 2, P, seed + 3) - 0.5) * 1.2);
    let c = mixRgb(deep, base, clamp01(ridge * 0.9 + (n - 0.5) * 0.8));
    c = mixRgb(c, top, clamp01((ridge - 0.55) * 1.8 + (n - 0.5) * 0.6));
    c = mixRgb(c, dust, clamp01((n - 0.62) * 2.2) * 0.6);
    const g = 0.88 + 0.24 * hash2(x, y, seed + 9);
    return [c[0] * g, c[1] * g, c[2] * g];
  });
  const rng = mulberry32(seed * 7 + 3);
  for (let i = 0; i < size * 3; i++) {
    const x = rng() * size, y = rng() * size, r = 0.6 + rng() * 2.2;
    const t = rng();
    wrapDot(ctx, size, x, y, r, t < 0.5 ? rgbStr(deep, 0.55) : rgbStr(dust, 0.5));
  }
  for (let i = 0; i < size * 0.6; i++) { // straw bits
    const x = rng() * size, y = rng() * size, a = rng() * Math.PI, l = 3 + rng() * 6;
    wrapStroke(ctx, size, x, y, x + Math.cos(a) * l, y + Math.sin(a) * l, 1, rgbStr(hexRgb('#c9b27a'), 0.45));
  }
  return finishTexture(new THREE.CanvasTexture(cv));
}

/** Compacted dirt track / yard with pebbles. */
export function dirtTexture(size = 512, seed = 37) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  const a = hexRgb('#7c6247'), b = hexRgb('#a48a68'), c2 = hexRgb('#bba27f');
  const P = 8;
  fillNoise(ctx, size, (x, y) => {
    const u = (x / size) * P, v = (y / size) * P;
    const n = fbm2(u, v, 5, P, seed);
    let c = mixRgb(a, b, clamp01(n * 1.5 - 0.2));
    c = mixRgb(c, c2, clamp01((n - 0.6) * 2.5));
    const g = 0.9 + 0.2 * hash2(x, y, seed + 9);
    return [c[0] * g, c[1] * g, c[2] * g];
  });
  const rng = mulberry32(seed * 7 + 5);
  for (let i = 0; i < size * 4; i++) {
    const x = rng() * size, y = rng() * size, r = 0.5 + rng() * 1.8;
    const t = rng();
    wrapDot(ctx, size, x, y, r, t < 0.4 ? 'rgba(70,55,40,0.55)' : t < 0.8 ? 'rgba(205,190,165,0.55)' : 'rgba(140,130,120,0.6)');
  }
  return finishTexture(new THREE.CanvasTexture(cv));
}

// ---- construction site surfaces (theme 'construction'; same 8-lattice tileable pattern)

/** Laterite (ดินลูกรัง): compacted red-orange gravel road / site base with ironstone pebbles. Tile ~3.7 m. */
export function lateriteTexture(size = 512, seed = 41) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  const a = hexRgb('#83503a'), b = hexRgb('#a5694a'), c2 = hexRgb('#b88a6a'), dust = hexRgb('#bba48c');
  const P = 8;
  fillNoise(ctx, size, (x, y) => {
    const u = (x / size) * P, v = (y / size) * P;
    const n = fbm2(u, v, 5, P, seed);
    const d = fbm2(u * 0.5 + 2.3, v * 0.5 + 5.1, 3, P / 2, seed + 7);
    let c = mixRgb(a, b, clamp01(n * 1.5 - 0.15));
    c = mixRgb(c, c2, clamp01((n - 0.58) * 2.6));
    c = mixRgb(c, dust, clamp01((d - 0.55) * 2.2) * 0.45);
    const g = 0.88 + 0.24 * hash2(x, y, seed + 9);
    return [c[0] * g, c[1] * g, c[2] * g];
  });
  const rng = mulberry32(seed * 7 + 5);
  for (let i = 0; i < size * 5; i++) {
    const x = rng() * size, y = rng() * size, r = 0.6 + rng() * 2.0;
    const t = rng();
    wrapDot(ctx, size, x, y, r, t < 0.45 ? 'rgba(92,40,22,0.7)' : t < 0.8 ? 'rgba(214,150,105,0.6)' : 'rgba(60,45,38,0.55)');
  }
  return finishTexture(new THREE.CanvasTexture(cv));
}

/** Crushed-stone gravel (grey, angular chips). Tile ~1.5 m. */
export function gravelTexture(size = 512, seed = 43) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  const a = hexRgb('#5f5d58'), b = hexRgb('#8c8a83'), c2 = hexRgb('#b3b0a6');
  const P = 8;
  fillNoise(ctx, size, (x, y) => {
    const n = fbm2((x / size) * P, (y / size) * P, 4, P, seed);
    const c = mixRgb(a, b, clamp01(n * 1.4 - 0.1));
    const g = 0.85 + 0.3 * hash2(x, y, seed + 3);
    return [c[0] * g, c[1] * g, c[2] * g];
  });
  const rng = mulberry32(seed * 11 + 1);
  for (let i = 0; i < size * 9; i++) {
    const x = rng() * size, y = rng() * size, r = 1 + rng() * 3.2;
    const c = mixRgb(a, c2, rng());
    ctx.fillStyle = rgbStr(c, 0.85);
    const n = 4 + ((rng() * 3) | 0), a0 = rng() * Math.PI;
    ctx.beginPath();
    for (let k = 0; k < n; k++) {
      const ang = a0 + (k / n) * Math.PI * 2, rr = r * (0.6 + rng() * 0.5);
      const px = x + Math.cos(ang) * rr, py = y + Math.sin(ang) * rr;
      if (k) ctx.lineTo(px, py); else ctx.moveTo(px, py);
    }
    ctx.closePath(); ctx.fill();
  }
  return finishTexture(new THREE.CanvasTexture(cv));
}

/** Freshly excavated soil: darker brown-grey clay with clods and bucket-tooth scrapes. Tile ~2.4 m. */
export function excavatedSoilTexture(size = 512, seed = 47) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  const deep = hexRgb('#3f3128'), base = hexRgb('#5e4836'), top = hexRgb('#7d6247'), clay = hexRgb('#8f7a62');
  const P = 8;
  fillNoise(ctx, size, (x, y) => {
    const u = (x / size) * P, v = (y / size) * P;
    const n = fbm2(u, v, 5, P, seed);
    const m = fbm2(u * 0.5 + 9.1, v * 0.5 + 1.7, 3, P / 2, seed + 11);
    let c = mixRgb(deep, base, clamp01(n * 1.5 - 0.2));
    c = mixRgb(c, top, clamp01((n - 0.6) * 2.4));
    c = mixRgb(c, clay, clamp01((m - 0.6) * 2.5) * 0.5);
    const g = 0.86 + 0.28 * hash2(x, y, seed + 9);
    return [c[0] * g, c[1] * g, c[2] * g];
  });
  const rng = mulberry32(seed * 7 + 9);
  for (let i = 0; i < 40; i++) {                       // tooth scrapes (parallel short strokes)
    const x = rng() * size, y = rng() * size, a = rng() * Math.PI, l = 18 + rng() * 40;
    for (let k = 0; k < 4; k++) {
      const ox = Math.cos(a + Math.PI / 2) * k * 5, oy = Math.sin(a + Math.PI / 2) * k * 5;
      wrapStroke(ctx, size, x + ox, y + oy, x + ox + Math.cos(a) * l, y + oy + Math.sin(a) * l, 1.6, rgbStr(deep, 0.45));
    }
  }
  for (let i = 0; i < size * 3; i++) {                 // clods
    const x = rng() * size, y = rng() * size, r = 0.8 + rng() * 3;
    wrapDot(ctx, size, x, y, r, rng() < 0.5 ? rgbStr(deep, 0.6) : rgbStr(clay, 0.55));
  }
  return finishTexture(new THREE.CanvasTexture(cv));
}

/** Cast concrete (slabs, columns, walls, footpaths): light grey with formwork tone, pores and stains. Tile ~2 m. */
export function concreteTexture(size = 512, seed = 53) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  const a = hexRgb('#8f8d87'), b = hexRgb('#b2afa7'), c2 = hexRgb('#c6c3ba'), stain = hexRgb('#7d7466');
  const P = 8;
  fillNoise(ctx, size, (x, y) => {
    const u = (x / size) * P, v = (y / size) * P;
    const n = fbm2(u, v, 5, P, seed);
    const s = fbm2(u * 0.5 + 4.4, v * 0.5 + 8.8, 3, P / 2, seed + 13);
    let c = mixRgb(a, b, clamp01(n * 1.3 - 0.05));
    c = mixRgb(c, c2, clamp01((n - 0.62) * 2.5));
    c = mixRgb(c, stain, clamp01((s - 0.62) * 2.4) * 0.4);
    const g = 0.94 + 0.12 * hash2(x, y, seed + 9);
    return [c[0] * g, c[1] * g, c[2] * g];
  });
  const rng = mulberry32(seed * 5 + 3);
  for (let i = 0; i < size * 2; i++) {                 // pores
    wrapDot(ctx, size, rng() * size, rng() * size, 0.5 + rng() * 1.0, 'rgba(70,68,64,0.5)');
  }
  for (let i = 0; i < 3; i++) {                        // formwork board joints
    const y = ((i + 0.3 + rng() * 0.2) / 3) * size;
    wrapStroke(ctx, size, 0, y, size, y + (rng() - 0.5) * 3, 1.2, 'rgba(90,88,82,0.35)');
  }
  return finishTexture(new THREE.CanvasTexture(cv));
}

/** Low-frequency grayscale noise (linear data, not colour). RGB = three different octaves sets. */
export function macroTexture(size = 256, seed = 51) {
  const data = new Uint8Array(size * size * 4);
  const P = 4;
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const u = (x / size) * P, v = (y / size) * P;
      const i = (y * size + x) * 4;
      data[i] = 255 * fbm2(u, v, 4, P, seed);
      data[i + 1] = 255 * fbm2(u * 2, v * 2, 4, P * 2, seed + 40);
      data[i + 2] = 255 * fbm2(u * 4, v * 4, 3, P * 4, seed + 80);
      data[i + 3] = 255;
    }
  }
  const tex = new THREE.DataTexture(data, size, size, THREE.RGBAFormat);
  return finishTexture(tex, { srgb: false, anisotropy: 4 });
}

/** Leaf cluster card (alpha): many small leaves, for broadleaf tree canopies. */
export function leafTexture(size = 256, seed = 61, palette = ['#2f4d1c', '#3f6324', '#557a2c', '#6d8f34']) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  ctx.clearRect(0, 0, size, size);
  const rng = mulberry32(seed);
  const cols = palette.map(hexRgb);
  for (let i = 0; i < 170; i++) {
    // leaves concentrated in a rough disc
    const r = Math.sqrt(rng()) * size * 0.46, a = rng() * Math.PI * 2;
    const x = size / 2 + Math.cos(a) * r, y = size / 2 + Math.sin(a) * r;
    const len = size * (0.05 + rng() * 0.05), wid = len * (0.38 + rng() * 0.2);
    const c = cols[(rng() * cols.length) | 0];
    const shade = 0.8 + rng() * 0.4;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(rng() * Math.PI * 2);
    ctx.fillStyle = rgbStr([c[0] * shade, c[1] * shade, c[2] * shade], 1);
    ctx.beginPath();
    ctx.ellipse(0, 0, len, wid, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = rgbStr([c[0] * 0.7, c[1] * 0.7, c[2] * 0.7], 0.6);
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(-len, 0); ctx.lineTo(len, 0); ctx.stroke();
    ctx.restore();
  }
  // a few twigs
  ctx.strokeStyle = 'rgba(70,55,35,0.8)';
  for (let i = 0; i < 6; i++) {
    const a = rng() * Math.PI * 2;
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(size / 2, size / 2); ctx.lineTo(size / 2 + Math.cos(a) * size * 0.35, size / 2 + Math.sin(a) * size * 0.35); ctx.stroke();
  }
  return finishTexture(new THREE.CanvasTexture(cv), { repeat: false, anisotropy: 4 });
}

/** Coconut frond (alpha): central rib along V, leaflets angled out. u across, v along (v=0 base). */
export function frondTexture(w = 128, h = 512, seed = 71) {
  const cv = makeCanvas(w, h);
  const ctx = cv.getContext('2d');
  ctx.clearRect(0, 0, w, h);
  const rng = mulberry32(seed);
  const greens = ['#3d5c22', '#4e7029', '#5f8232', '#6f8f3a'].map(hexRgb);
  const cx = w / 2;
  for (let i = 0; i < 64; i++) {
    const v = 0.06 + (i / 64) * 0.92;
    const y = h * (1 - v);
    const widthAt = Math.sin(Math.PI * Math.min(1, v * 1.15)) * w * 0.48;
    for (const side of [-1, 1]) {
      const c = greens[(rng() * greens.length) | 0];
      const len = widthAt * (0.85 + rng() * 0.2);
      ctx.strokeStyle = rgbStr(c, 1);
      ctx.lineWidth = 2.6 + rng() * 1.4;
      ctx.beginPath();
      ctx.moveTo(cx, y);
      ctx.quadraticCurveTo(cx + side * len * 0.5, y - len * 0.15, cx + side * len, y - len * 0.42);
      ctx.stroke();
    }
  }
  ctx.strokeStyle = 'rgba(150,140,80,1)';
  ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(cx, h); ctx.lineTo(cx, h * 0.02); ctx.stroke();
  return finishTexture(new THREE.CanvasTexture(cv), { repeat: false, anisotropy: 4 });
}

/** Soft smoke / mist puff (white with alpha). */
export function smokeTexture(size = 128, seed = 81) {
  const data = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const dx = (x + 0.5) / size - 0.5, dy = (y + 0.5) / size - 0.5;
      const r = Math.sqrt(dx * dx + dy * dy) * 2;
      const n = fbm2(x / size * 6, y / size * 6, 4, 6, seed);
      const a = clamp01(1 - r) ** 1.6 * clamp01(0.45 + n * 0.9);
      const i = (y * size + x) * 4;
      const g = 225 + 30 * n;
      data[i] = g; data[i + 1] = g; data[i + 2] = g; data[i + 3] = 255 * a;
    }
  }
  const tex = new THREE.DataTexture(data, size, size, THREE.RGBAFormat);
  return finishTexture(tex, { repeat: false, anisotropy: 1 });
}

/** Solar panel cells (blue grid) for the anchor poles. */
export function panelTexture(size = 128) {
  const cv = makeCanvas(size, size);
  const ctx = cv.getContext('2d');
  ctx.fillStyle = '#c9ced4'; ctx.fillRect(0, 0, size, size);
  const n = 6, m = 4, pad = 4;
  const cw = (size - pad * 2) / m, ch = (size - pad * 2) / n;
  for (let i = 0; i < m; i++) {
    for (let j = 0; j < n; j++) {
      const g = ctx.createLinearGradient(0, pad + j * ch, 0, pad + (j + 1) * ch);
      g.addColorStop(0, '#1d3a6b'); g.addColorStop(1, '#10233f');
      ctx.fillStyle = g;
      ctx.fillRect(pad + i * cw + 1, pad + j * ch + 1, cw - 2, ch - 2);
    }
  }
  return finishTexture(new THREE.CanvasTexture(cv), { repeat: false, anisotropy: 4 });
}

// ------------------------------------------------------------------ geometry helpers

/** Merge non-indexed or indexed BufferGeometries with the same attribute set (position, normal, uv?, color?). */
export function mergeGeometries(list) {
  const geos = list.filter(Boolean).map((g) => (g.index ? g : g));
  const names = ['position', 'normal', 'uv', 'color'].filter((n) => geos.every((g) => g.attributes[n]));
  let vCount = 0, iCount = 0;
  for (const g of geos) { vCount += g.attributes.position.count; iCount += g.index ? g.index.count : g.attributes.position.count; }
  const out = new THREE.BufferGeometry();
  const arrays = {};
  for (const n of names) arrays[n] = new Float32Array(vCount * geos[0].attributes[n].itemSize);
  const index = new Uint32Array(iCount);
  let vo = 0, io = 0;
  for (const g of geos) {
    for (const n of names) {
      const a = g.attributes[n];
      const it = a.itemSize;
      for (let i = 0; i < a.count; i++) for (let k = 0; k < it; k++) arrays[n][(vo + i) * it + k] = a.getComponent(i, k);
    }
    if (g.index) { for (let i = 0; i < g.index.count; i++) index[io + i] = g.index.getX(i) + vo; io += g.index.count; }
    else { for (let i = 0; i < g.attributes.position.count; i++) index[io + i] = vo + i; io += g.attributes.position.count; }
    vo += g.attributes.position.count;
  }
  for (const n of names) out.setAttribute(n, new THREE.BufferAttribute(arrays[n], geos[0].attributes[n].itemSize));
  out.setIndex(new THREE.BufferAttribute(index, 1));
  out.computeBoundingSphere();
  out.computeBoundingBox();
  return out;
}

function colorize(geo, rgb) {
  const n = geo.attributes.position.count;
  const c = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) { c[i * 3] = rgb[0]; c[i * 3 + 1] = rgb[1]; c[i * 3 + 2] = rgb[2]; }
  geo.setAttribute('color', new THREE.BufferAttribute(c, 3));
  return geo;
}

const srgbToLin = (v) => (v <= 0.04045 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4);
/** '#rrggbb' -> linear [r,g,b] (vertex colours are linear in three.js). */
export function lin(hex) { const c = hexRgb(hex); return [srgbToLin(c[0] / 255), srgbToLin(c[1] / 255), srgbToLin(c[2] / 255)]; }

/**
 * Crop tuft (young sugarcane / maize-like): `blades` arching ribbons from a common base.
 * Vertex colours: dark base -> light tip. Normals lean up for soft foliage lighting.
 */
export function tuftGeometry(seed, { blades = 8, height = 1.0, spread = 0.55, width = 0.045, segs = 4 } = {}) {
  const rng = mulberry32(seed);
  const pos = [], nor = [], col = [], idx = [];
  const base = lin('#2c4a14'), mid = lin('#4f7a22'), tip = lin('#9cab4a');
  for (let b = 0; b < blades; b++) {
    const az = (b / blades) * Math.PI * 2 + rng() * 0.8;
    const L = height * (0.6 + rng() * 0.55);
    const lean = spread * (0.35 + rng() * 0.75);
    const w = width * (0.8 + rng() * 0.5);
    const ox = (rng() - 0.5) * 0.06, oz = (rng() - 0.5) * 0.06;
    const dx = Math.cos(az), dz = Math.sin(az);
    const px = -dz, pz = dx; // blade width direction
    const v0 = pos.length / 3;
    for (let s = 0; s <= segs; s++) {
      const f = s / segs;
      // arching: rises then droops outward
      const out = lean * L * (f * f * 0.9 + f * 0.15);
      const up = L * (f * 1.05 - f * f * (0.35 + lean * 0.5));
      const ww = w * (1 - f * 0.85) * (s === 0 ? 0.6 : 1);
      const cx = ox + dx * out, cy = up, cz = oz + dz * out;
      for (const side of [-1, 1]) {
        pos.push(cx + px * ww * side, cy, cz + pz * ww * side);
        // normal: blend of outward and up (soft look)
        const nx = dx * 0.45, ny = 0.85, nz = dz * 0.45;
        const nl = Math.hypot(nx, ny, nz);
        nor.push(nx / nl, ny / nl, nz / nl);
        const c = f < 0.5 ? base.map((v, i) => v + (mid[i] - v) * f * 2) : mid.map((v, i) => v + (tip[i] - v) * (f - 0.5) * 2);
        const g = 0.85 + rng() * 0.3;
        col.push(c[0] * g, c[1] * g, c[2] * g);
      }
    }
    for (let s = 0; s < segs; s++) {
      const a = v0 + s * 2;
      idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  g.setIndex(idx);
  g.computeBoundingSphere();
  return g;
}

/** Tapered cylinder segment between two points (for trunks and branches). */
function limb(p0, p1, r0, r1, radial, rgb, uvScale = 1) {
  const g = new THREE.CylinderGeometry(r1, r0, p0.distanceTo(p1), radial, 1, true);
  const dir = new THREE.Vector3().subVectors(p1, p0).normalize();
  const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
  g.applyQuaternion(q);
  const mid = new THREE.Vector3().addVectors(p0, p1).multiplyScalar(0.5);
  g.translate(mid.x, mid.y, mid.z);
  const uv = g.attributes.uv;
  for (let i = 0; i < uv.count; i++) uv.setY(i, uv.getY(i) * uvScale);
  return colorize(g, rgb);
}

/**
 * Card canopy: `cards` alpha-tested quads scattered in an ellipsoid, normals pointing out from the
 * canopy centre (soft, volumetric lighting), vertex colour darker inside/below (fake AO).
 */
function cardCanopy(rng, center, radii, cards, cardSize, tint = [1, 1, 1]) {
  const pos = [], nor = [], uv = [], col = [], idx = [];
  for (let i = 0; i < cards; i++) {
    // point inside the ellipsoid, biased to the shell
    let x, y, z, d;
    do { x = rng() * 2 - 1; y = rng() * 2 - 1; z = rng() * 2 - 1; d = x * x + y * y + z * z; } while (d > 1);
    const sh = 0.55 + 0.45 * Math.sqrt(d);
    const cx = center.x + x * radii.x * sh, cy = center.y + y * radii.y * sh, cz = center.z + z * radii.z * sh;
    const s = cardSize * (0.75 + rng() * 0.5);
    // random orientation
    const a = rng() * Math.PI * 2, b = (rng() - 0.5) * 1.4;
    const u = new THREE.Vector3(Math.cos(a), 0, Math.sin(a));
    const v = new THREE.Vector3(-Math.sin(a) * Math.sin(b), Math.cos(b), Math.cos(a) * Math.sin(b));
    const n = new THREE.Vector3(x, y * 0.8 + 0.25, z).normalize();
    const ao = 0.55 + 0.45 * clamp01(0.5 + y * 0.6) * (0.6 + 0.4 * Math.sqrt(d));
    const v0 = pos.length / 3;
    const corners = [[-1, -1, 0, 0], [1, -1, 1, 0], [1, 1, 1, 1], [-1, 1, 0, 1]];
    for (const [cu, cv, tu, tv] of corners) {
      pos.push(cx + (u.x * cu + v.x * cv) * s * 0.5, cy + (u.y * cu + v.y * cv) * s * 0.5, cz + (u.z * cu + v.z * cv) * s * 0.5);
      nor.push(n.x, n.y, n.z);
      uv.push(tu, tv);
      col.push(ao * tint[0], ao * tint[1], ao * tint[2]);
    }
    idx.push(v0, v0 + 1, v0 + 2, v0, v0 + 2, v0 + 3);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  g.setIndex(idx);
  return g;
}

/**
 * Broadleaf tree (rain tree / mango-like). Returns {trunk, canopy} geometries (origin at the base),
 * trunk with colour + uv, canopy cards for an alpha-tested leaf material.
 */
export function broadleafTree(seed, { height = 9, crown = 4.2, cards = 70, cardSize = 2.4, tint } = {}) {
  const rng = mulberry32(seed);
  const bark = lin('#5a4634');
  const parts = [];
  const h1 = height * (0.42 + rng() * 0.12);
  const lean = new THREE.Vector3((rng() - 0.5) * 0.6, 0, (rng() - 0.5) * 0.6);
  const top = new THREE.Vector3(lean.x, h1, lean.z);
  parts.push(limb(new THREE.Vector3(0, -0.2, 0), top, 0.22 + height * 0.012, 0.16, 7, bark, 3));
  const blobs = [];
  const nb = 3 + ((rng() * 3) | 0);
  for (let i = 0; i < nb; i++) {
    const a = (i / nb) * Math.PI * 2 + rng();
    const r = crown * (0.35 + rng() * 0.35);
    const end = new THREE.Vector3(top.x + Math.cos(a) * r, h1 + (height - h1) * (0.45 + rng() * 0.35), top.z + Math.sin(a) * r);
    parts.push(limb(top, end, 0.13, 0.05, 5, bark, 2));
    blobs.push(end);
  }
  blobs.push(new THREE.Vector3(top.x, height * 0.82, top.z));
  const canopies = blobs.map((c, i) => cardCanopy(rng, c, new THREE.Vector3(crown * 0.62, (height - h1) * 0.42, crown * 0.62),
    Math.round(cards / blobs.length) + (i === blobs.length - 1 ? 6 : 0), cardSize, tint));
  return { trunk: mergeGeometries(parts), canopy: mergeGeometries(canopies) };
}

/** Low bush (hedgerow). Returns {canopy}. */
export function bushGeometry(seed, { radius = 1.4, height = 1.6, cards = 26, cardSize = 1.3 } = {}) {
  const rng = mulberry32(seed);
  const canopy = cardCanopy(rng, new THREE.Vector3(0, height * 0.5, 0), new THREE.Vector3(radius, height * 0.5, radius), cards, cardSize);
  return { canopy };
}

/**
 * Coconut palm: curved trunk with rings + crown of arching fronds. Returns {trunk, fronds}; fronds
 * are double-sided strips for the alpha-tested frondTexture.
 */
export function palmTree(seed, { height = 11, fronds = 14 } = {}) {
  const rng = mulberry32(seed);
  const bark = lin('#7d6b55'), barkDark = lin('#5e5040');
  const parts = [];
  const bendA = rng() * Math.PI * 2, bend = 0.6 + rng() * 1.2;
  const segs = 9;
  const pts = [];
  for (let i = 0; i <= segs; i++) {
    const f = i / segs;
    const off = bend * f * f;
    pts.push(new THREE.Vector3(Math.cos(bendA) * off, f * height, Math.sin(bendA) * off));
  }
  for (let i = 0; i < segs; i++) {
    const r0 = 0.2 - 0.07 * (i / segs), r1 = 0.2 - 0.07 * ((i + 1) / segs);
    parts.push(limb(pts[i], pts[i + 1], r0 * 1.04, r1, 8, i % 2 ? bark : barkDark, 1));
  }
  const crown = pts[segs];
  // coconuts
  for (let i = 0; i < 5; i++) {
    const g = new THREE.SphereGeometry(0.13, 7, 5);
    const a = rng() * Math.PI * 2;
    g.translate(crown.x + Math.cos(a) * 0.22, crown.y - 0.25, crown.z + Math.sin(a) * 0.22);
    parts.push(colorize(g, lin('#5b6b25')));
  }
  const fpos = [], fnor = [], fuv = [], fcol = [], fidx = [];
  for (let k = 0; k < fronds; k++) {
    const az = (k / fronds) * Math.PI * 2 + rng() * 0.4;
    const L = 3.6 + rng() * 1.4;
    const rise = 0.5 + rng() * 0.55; // initial upward angle
    const W = 0.9 + rng() * 0.3;
    const dx = Math.cos(az), dz = Math.sin(az);
    const v0 = fpos.length / 3;
    const n = 8;
    for (let s = 0; s <= n; s++) {
      const f = s / n;
      const horiz = L * f;
      const y = Math.sin(rise) * L * f - L * 0.75 * f * f;
      const cx = crown.x + dx * horiz * Math.cos(rise * 0.5), cz = crown.z + dz * horiz * Math.cos(rise * 0.5);
      // frond plane tilted: leaflets droop -> V shape via slight rotation
      const px = -dz, pz = dx;
      const ww = W * (s === 0 ? 0.2 : 1);
      const droop = 0.25 * ww;
      for (const side of [-1, 1]) {
        fpos.push(cx + px * ww * side * 0.5, crown.y + y - droop * Math.abs(side) * 0.5, cz + pz * ww * side * 0.5);
        const nl = new THREE.Vector3(dx * 0.3, 1, dz * 0.3).normalize();
        fnor.push(nl.x, nl.y, nl.z);
        fuv.push(side < 0 ? 0 : 1, f);
        const g = 0.8 + 0.25 * f;
        fcol.push(g, g, g);
      }
    }
    for (let s = 0; s < n; s++) { const a = v0 + s * 2; fidx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2); }
  }
  const fg = new THREE.BufferGeometry();
  fg.setAttribute('position', new THREE.Float32BufferAttribute(fpos, 3));
  fg.setAttribute('normal', new THREE.Float32BufferAttribute(fnor, 3));
  fg.setAttribute('uv', new THREE.Float32BufferAttribute(fuv, 2));
  fg.setAttribute('color', new THREE.Float32BufferAttribute(fcol, 3));
  fg.setIndex(fidx);
  fg.computeBoundingSphere();
  return { trunk: mergeGeometries(parts), fronds: fg };
}

export { clamp01, lerp, hexRgb, colorize };
