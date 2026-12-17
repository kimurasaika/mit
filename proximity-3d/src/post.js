// post.js - small own post-processing chain (no three.js addons): the scene renders into an MSAA
// half-float target (linear HDR); a bloom pyramid picks up only HDR highlights (LEDs, beacons, the
// ranging pulses, the sun); the final pass adds bloom, a gentle vignette and grade, then the
// renderer's ACES filmic tone mapping + sRGB output.
//
//   const post = new Post(renderer, { samples: 4 });
//   post.setSize(drawingBufferWidth, drawingBufferHeight);
//   post.render(scene, [{ camera, x, y, w, h }])   // viewports in drawing-buffer pixels
//   post.enabled = false  -> plain renderer.render per viewport (fallback, ?post=0)

import * as THREE from '../vendor/three.module.min.js';

const FS_VERT = /* glsl */`
varying vec2 vUv;
void main() { vUv = position.xy * 0.5 + 0.5; gl_Position = vec4(position.xy, 0.0, 1.0); }`;

const BRIGHT_FRAG = /* glsl */`
uniform sampler2D tSrc; uniform vec2 uTexel; uniform float uThreshold;
varying vec2 vUv;
void main() {
  vec3 c = vec3(0.0);
  c += texture2D(tSrc, vUv + uTexel * vec2(-1.0, -1.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2( 1.0, -1.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2(-1.0,  1.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2( 1.0,  1.0)).rgb;
  c *= 0.25;
  if (any(isnan(c)) || any(isinf(c))) c = vec3(0.0);   // one bad pixel must not bloom over the frame
  c = clamp(c, vec3(0.0), vec3(60.0));
  float l = max(max(c.r, c.g), c.b);
  float k = smoothstep(uThreshold, uThreshold * 1.8, l);
  gl_FragColor = vec4(c * k, 1.0);
}`;

const DOWN_FRAG = /* glsl */`
uniform sampler2D tSrc; uniform vec2 uTexel;
varying vec2 vUv;
void main() {
  vec3 c = texture2D(tSrc, vUv).rgb * 4.0;
  c += texture2D(tSrc, vUv + uTexel * vec2(-1.0, -1.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2( 1.0, -1.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2(-1.0,  1.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2( 1.0,  1.0)).rgb;
  gl_FragColor = vec4(c / 8.0, 1.0);
}`;

const UP_FRAG = /* glsl */`
uniform sampler2D tSrc; uniform sampler2D tPrev; uniform vec2 uTexel;
varying vec2 vUv;
void main() {
  vec3 c = vec3(0.0);
  c += texture2D(tSrc, vUv + uTexel * vec2(-2.0, 0.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2( 2.0, 0.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2(0.0, -2.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2(0.0,  2.0)).rgb;
  c += texture2D(tSrc, vUv + uTexel * vec2(-1.0, -1.0)).rgb * 2.0;
  c += texture2D(tSrc, vUv + uTexel * vec2( 1.0, -1.0)).rgb * 2.0;
  c += texture2D(tSrc, vUv + uTexel * vec2(-1.0,  1.0)).rgb * 2.0;
  c += texture2D(tSrc, vUv + uTexel * vec2( 1.0,  1.0)).rgb * 2.0;
  gl_FragColor = vec4(c / 12.0 + texture2D(tPrev, vUv).rgb, 1.0);
}`;

const FINAL_FRAG = /* glsl */`
uniform sampler2D tScene; uniform sampler2D tBloom; uniform float uBloom; uniform float uVignette;
uniform float uSat; uniform float uContrast;
uniform float uGradeSat; uniform float uSplitX; uniform float uSatL;
varying vec2 vUv;
void main() {
  vec3 c = texture2D(tScene, vUv).rgb;
  if (any(isnan(c))) c = vec3(0.0);
  c += texture2D(tBloom, vUv).rgb * uBloom;
  // gentle grade in linear light: saturation + contrast around mid grey; the story grade multiplies
  // the saturation (uGradeSat) and greys the left half of a split (uSatL left of uSplitX). The
  // defaults (1, -1, 1) leave the factor exactly uSat.
  float l = dot(c, vec3(0.2126, 0.7152, 0.0722));
  c = mix(vec3(l), c, uSat * uGradeSat * (vUv.x < uSplitX ? uSatL : 1.0));
  c = max(vec3(0.0), (c - 0.18) * uContrast + 0.18) + min(c, 0.0);
  vec2 d = vUv - 0.5;
  c *= 1.0 - uVignette * smoothstep(0.35, 0.95, length(d * vec2(1.0, 0.85)) * 1.25);
  gl_FragColor = vec4(c, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

export class Post {
  constructor(renderer, { samples = 4, levels = 5 } = {}) {
    this.renderer = renderer;
    this.enabled = true;
    this.samples = samples;
    this.levels = levels;
    this.bloomStrength = 0.55;
    this.cam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute([-1, -1, 0, 3, -1, 0, -1, 3, 0], 3));
    this.quad = new THREE.Mesh(g);
    this.quad.frustumCulled = false;
    this.fsScene = new THREE.Scene();
    this.fsScene.add(this.quad);
    const mk = (frag, uniforms, toneMapped = false) => new THREE.ShaderMaterial({ vertexShader: FS_VERT, fragmentShader: frag, uniforms, depthTest: false, depthWrite: false, toneMapped });
    this.mBright = mk(BRIGHT_FRAG, { tSrc: { value: null }, uTexel: { value: new THREE.Vector2() }, uThreshold: { value: 1.35 } });
    this.mDown = mk(DOWN_FRAG, { tSrc: { value: null }, uTexel: { value: new THREE.Vector2() } });
    this.mUp = mk(UP_FRAG, { tSrc: { value: null }, tPrev: { value: null }, uTexel: { value: new THREE.Vector2() } });
    this.mFinal = mk(FINAL_FRAG, {
      tScene: { value: null }, tBloom: { value: null }, uBloom: { value: this.bloomStrength },
      uVignette: { value: 0.22 }, uSat: { value: 1.06 }, uContrast: { value: 1.04 },
      uGradeSat: { value: 1 }, uSplitX: { value: -1 }, uSatL: { value: 1 },
    }, true);
    // story grade (director-story.js sets it every frame, Director.stop resets it): saturation
    // factor, split x in 0..1 of the drawing buffer (-1 = none), saturation left of the split
    this.grade = { sat: 1, splitX: -1, satL: 1 };
    this.w = 0; this.h = 0;
    this.black = new THREE.DataTexture(new Uint8Array([0, 0, 0, 255]), 1, 1); this.black.needsUpdate = true;
  }

  setSize(w, h) {
    if (w === this.w && h === this.h) return;
    this.w = w; this.h = h;
    this._dispose();
    const opt = { type: THREE.HalfFloatType, format: THREE.RGBAFormat, depthBuffer: false, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter };
    this.rtScene = new THREE.WebGLRenderTarget(w, h, { ...opt, depthBuffer: true, samples: this.samples });
    this.rtScene.texture.colorSpace = THREE.LinearSRGBColorSpace;
    this.down = []; this.up = [];
    let lw = Math.max(1, w >> 1), lh = Math.max(1, h >> 1);
    for (let i = 0; i < this.levels; i++) {
      this.down.push(new THREE.WebGLRenderTarget(lw, lh, opt));
      this.up.push(new THREE.WebGLRenderTarget(lw, lh, opt));
      lw = Math.max(1, lw >> 1); lh = Math.max(1, lh >> 1);
    }
  }

  _dispose() {
    if (this.rtScene) this.rtScene.dispose();
    for (const r of [...(this.down || []), ...(this.up || [])]) r.dispose();
  }

  _pass(mat, target) {
    this.quad.material = mat;
    this.renderer.setRenderTarget(target);
    this.renderer.render(this.fsScene, this.cam);
  }

  /** viewports: [{ camera, x, y, w, h, before?(), after?() }] in drawing-buffer pixels (y from the bottom) */
  render(scene, viewports) {
    const r = this.renderer;
    if (!this.enabled) {
      r.setRenderTarget(null);
      r.setScissorTest(true);
      for (const v of viewports) {
        if (v.before) v.before();
        r.setViewport(v.x / r.getPixelRatio(), v.y / r.getPixelRatio(), v.w / r.getPixelRatio(), v.h / r.getPixelRatio());
        r.setScissor(v.x / r.getPixelRatio(), v.y / r.getPixelRatio(), v.w / r.getPixelRatio(), v.h / r.getPixelRatio());
        r.clear();
        r.render(scene, v.camera);
        if (v.after) v.after();
      }
      r.setScissorTest(false);
      return;
    }
    const rt = this.rtScene;
    r.setRenderTarget(rt);
    r.setScissorTest(true);
    for (const v of viewports) {
      if (v.before) v.before();
      rt.viewport.set(v.x, v.y, v.w, v.h);
      rt.scissor.set(v.x, v.y, v.w, v.h);
      rt.scissorTest = true;
      r.setRenderTarget(rt);
      r.clear();
      r.render(scene, v.camera);
      if (v.after) v.after();
    }
    rt.viewport.set(0, 0, this.w, this.h); rt.scissor.set(0, 0, this.w, this.h); rt.scissorTest = false;
    r.setScissorTest(false);
    // bloom pyramid
    let src = rt.texture, sw = this.w, sh = this.h;
    this.mBright.uniforms.tSrc.value = src;
    this.mBright.uniforms.uTexel.value.set(1 / sw, 1 / sh);
    this._pass(this.mBright, this.down[0]);
    for (let i = 1; i < this.levels; i++) {
      const s = this.down[i - 1];
      this.mDown.uniforms.tSrc.value = s.texture;
      this.mDown.uniforms.uTexel.value.set(1 / s.width, 1 / s.height);
      this._pass(this.mDown, this.down[i]);
    }
    let prev = this.black;
    for (let i = this.levels - 1; i >= 0; i--) {
      const s = i === this.levels - 1 ? this.down[i] : this.up[i + 1];
      this.mUp.uniforms.tSrc.value = s.texture;
      this.mUp.uniforms.tPrev.value = i === this.levels - 1 ? this.black : this.down[i].texture;
      this.mUp.uniforms.uTexel.value.set(1 / s.width, 1 / s.height);
      this._pass(this.mUp, this.up[i]);
      prev = this.up[i];
    }
    this.mFinal.uniforms.tScene.value = rt.texture;
    this.mFinal.uniforms.tBloom.value = prev.texture;
    this.mFinal.uniforms.uBloom.value = this.bloomStrength / this.levels;
    const g = this.grade, fu = this.mFinal.uniforms;
    fu.uGradeSat.value = g.sat; fu.uSplitX.value = g.splitX; fu.uSatL.value = g.satL;
    r.setRenderTarget(null);
    r.setViewport(0, 0, this.w / r.getPixelRatio(), this.h / r.getPixelRatio());
    this._pass(this.mFinal, null);
  }
}
