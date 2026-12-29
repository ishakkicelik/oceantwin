// Lights at night: those of the vehicles, buoys and structures, see lights.py. Their strength is in candela, and one unit of light in the
// pictures is uLux lux (see sky.js), so they stand in the right proportion to the moon and the stars.
'use strict';
const MOST = 24; // lights that shine on the sea at the same time, the first ones also on everything solid
const LAMPS = `
uniform vec4 uLight[${MOST}], uGlow[${MOST}], uBeam[${MOST}]; // place; light in 1 m and radius^2 of the lamp; direction and shape of the beam
uniform int uLights, uGlints; uniform float uNight, uLux, uShow; uniform sampler2D uLevel, uFlood; uniform vec4 uFloodAt;
float gainNow() { return .20 * exp2(uShow - texelFetch(uLevel, ivec2(0), 0).r); } // from light to the brightness on the screen
float ink(float day) { return uNight > .5 ? 1.7 / gainNow() : day; } // brightness of the lines and points that explain the picture
// Light of the lamp i at p on an area that faces it. q: the way to the lamp. uBeam.w: exponent of the cosine, or -2 - cos of half the arc
vec3 lampAt(int i, vec3 p, out vec3 q) {
  q = uLight[i].xyz - p; float s2 = dot(q, q), s = sqrt(s2), k, a = uLight[i].y; q /= max(s, 1e-3); vec4 b = uBeam[i];
  if (b.w >= 0.) k = pow(max(-dot(q, b.xyz), 0.), b.w); else k = smoothstep(-.03, .03, dot(-q.xz / max(length(q.xz), 1e-4), b.xz) + b.w + 2.) * (.10 + .90 * exp(-12. * q.y * q.y));
  float wet = p.y < 0. ? (a < 0. ? 1. : p.y / (p.y - a)) : a < 0. ? a / (a - p.y) : 0.; return uGlow[i].rgb * k / (s2 + uGlow[i].w) * exp(-(uAbsorb + .4 * uScatter) * s * wet); }
// Light of all the lamps that hang above the ground of ports and bridges: a map for the ground and one for what lies high, each with its height
vec3 flooded(vec3 p) {
  if (uFloodAt.w < .5) return vec3(0.); vec2 u = (p.xz - uFloodAt.xy) / uFloodAt.z; if (any(lessThan(u, vec2(0.))) || any(greaterThan(u, vec2(1.)))) return vec3(0.); vec4 m = textureLod(uFlood, u, 0.); float a = p.y - m.g / max(m.r, 1e-4), b = p.y - m.a / max(m.b, 1e-4);
  return vec3(1.20, .98, .66) / uLux * (m.r * (1. - smoothstep(14., 30., a)) + m.b * smoothstep(-3., -.5, b) * (1. - smoothstep(5., 11., b))); }
`;

// The lamps themselves, as an eye or a camera sees them: a small bright spot and around it a glare that falls with the square of the angle
const FLARE_VS = HEAD + `layout(location = 0) in vec2 a; layout(location = 1) in vec4 i0; layout(location = 2) in vec4 i1; // place, bias of the depth; light at the eye
uniform mat4 uVP, uInv; uniform vec2 uView; uniform sampler2D uDepth; uniform vec3 uEye; uniform float uPixel, uShow; uniform sampler2D uLevel; out vec2 q; flat out vec3 light; flat out float reach;
void main() {
  vec4 c = uVP * vec4(i0.xyz, 1.); gl_Position = vec4(2., 2., 2., 1.); if (c.w < .02) return; vec2 at = c.xy / c.w; float d = distance(i0.xyz, uEye), seen = 0.;
  for (int k = 0; k < 9; k++) { float r = k == 0 ? 0. : 2.2, t = float(k) * .7854; vec2 u = (at + 2. * r * vec2(cos(t), sin(t)) / uView) * .5 + .5; float z = textureLod(uDepth, clamp(u, .0005, .9995), 0.).r; vec4 p = uInv * vec4(vec3(u, z) * 2. - 1., 1.); seen += step(d - i0.w, distance(p.xyz / p.w, uEye)) / 9.; }
  light = i1.rgb * seen; float most = max(light.r, max(light.g, light.b)); if (most <= 0.) return;
  float gain = .20 * exp2(uShow - texelFetch(uLevel, ivec2(0), 0).r); reach = clamp(sqrt(GLARE * most * gain / .004) / uPixel, 7., .30 * uView.y); q = a * reach; gl_Position = vec4(at + 2. * q / uView, 0., 1.); }`.replace('GLARE', '2.2e-4');
const FLARE_FS = HEAD + `in vec2 q; flat in vec3 light; flat in float reach; uniform float uPixel; out vec4 o;
void main() { float r2 = dot(q, q), e = 1. - smoothstep(.25, 1., sqrt(r2) / reach); vec3 core = light * .8 * exp(-r2 / 1.7) * e / (5.3 * uPixel * uPixel), glare = light * 2.2e-4 / ((r2 + 2.) * uPixel * uPixel) * e * e;
  o = vec4(min(core + glare, vec3(3e4)), 0.); }`;
// Stars: a random field with the right number for every brightness, not the real sky
const STAR_VS = HEAD + `layout(location = 0) in vec4 a; uniform mat4 uVP; uniform vec3 uEye; uniform float uPixel, uLux, uTime; uniform sampler2D uSkyMap; out vec3 c;
void main() { vec4 q = uVP * vec4(uEye + a.xyz * 1000., 1.); gl_Position = vec4(q.xy, q.w * .9999, q.w); float open = textureLod(uSkyMap, vec2(atan(a.x, -a.z) / 6.2831853 + .5, sqrt(asin(a.y) / 1.5707963)), 0.).a, m = floor(a.w), tone = fract(a.w) * 2. - 1.;
  float E = 2.54e-6 * exp2(-1.3288 * (m * .01 - 2.)) / uLux, z = 1. / max(a.y, .05); E *= open * (1. + .10 * min(z, 6.) * sin(uTime * 9. + a.x * 900.) * sin(uTime * 5.3 + a.z * 700.)); c = E / (4.4 * uPixel * uPixel) * mix(vec3(1.), tone > 0. ? vec3(1.25, .96, .70) : vec3(.80, .97, 1.30), abs(tone)); gl_PointSize = 5.; }`;
const STAR_FS = HEAD + `in vec3 c; out vec4 o; void main() { vec2 q = (gl_PointCoord - .5) * 5.; o = vec4(min(c * exp(-dot(q, q) / 1.4), vec3(3e4)), 0.); }`;

const COLORS = Object.fromEntries(Object.entries({white: [1, .93, .80], warm: [1, .80, .52], red: [1, .035, .02], green: [.03, 1, .28], yellow: [1, .60, .02]}).map(([k, c]) => [k, mulS(c, 1 / (.2126 * c[0] + .7152 * c[1] + .0722 * c[2]))])); // of 1 cd
const lights = {
  P: {flare: program(FLARE_VS, FLARE_FS), star: program(STAR_VS, STAR_FS)}, fixed: [], list: [], map: null, on: true,
  quad: () => geometry([-1, -1, 1, -1, 1, 1, -1, 1], [0, 1, 2, 0, 2, 3], [2]),
  stars: (() => { // the number of the stars that are brighter than the magnitude m grows with 10^(0.51 m), 4600 on half of the sky are brighter than 6.5
    let seed = 99; const random = () => { seed = Math.imul(seed ^ seed >>> 15, 2246822519) + 1 | 0; let t = Math.imul(seed ^ seed >>> 7, 3266489917); t ^= t >>> 16; return (t >>> 0) / 4294967296; }, v = [];
    for (let i = 1; i <= 4600; i++) { const y = random(), t = 2 * Math.PI * random(), r = Math.sqrt(1 - y * y), m = 6.5 + Math.log10(i / 4600) / .51; v.push(r * Math.cos(t), y, r * Math.sin(t), Math.round((Math.max(m, -1.4) + 2) * 100) + .05 + .9 * random()); } return geometry(v, null, [4], gl.POINTS); })(),

  load(scene) { // the lights of the structures, and the map of what the lamps above the ground light
    this.fixed = []; (scene.structures || []).forEach((s, i) => (s.lights || []).forEach(q => this.fixed.push({...q, group: i, p: inWorld(q.at)}))); if (this.map) gl.deleteTexture(this.map); this.map = null;
    const down = this.fixed.filter(q => q.over); shared.uFlood = shared.uCalm; shared.uFloodAt = [0, 0, 1, 0]; if (!down.length) return;
    const lo = [0, 2].map(k => Math.min(...down.map(q => q.p[k])) - 130), size = Math.max(...[0, 2].map((k, i) => Math.max(...down.map(q => q.p[k])) + 130 - lo[i])), N = 512, d = size / N, m = new Float32Array(4 * N * N);
    for (const q of down) { const h = q.over, high = q.p[1] - h > 14 ? 2 : 0, x = (q.p[0] - lo[0]) / d, z = (q.p[2] - lo[1]) / d, R = Math.min(125, 9 * h) / d, base = q.p[1] - h;
      for (let j = Math.max(0, Math.floor(z - R)); j <= Math.min(N - 1, z + R); j++) for (let i = Math.max(0, Math.floor(x - R)); i <= Math.min(N - 1, x + R); i++) { const r = Math.hypot(i + .5 - x, j + .5 - z); if (r > R) continue; const s2 = (r * d) ** 2 + h * h, E = q.candela * h * h / (s2 * s2) * (1 - r / R), k = 4 * (j * N + i) + high; m[k] += E; m[k + 1] += E * base; } }
    this.map = texture(N, N, 'rgba16f', {data: null}); gl.bindTexture(gl.TEXTURE_2D, this.map); gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA16F, N, N, 0, gl.RGBA, gl.FLOAT, m); Object.assign(shared, {uFlood: this.map, uFloodAt: [...lo, size, 1]});
  },

  shines(q) { if (!q.flash) return 1; const t = now % q.flash[0]; return q.flash.slice(1).some(([a, b]) => t >= a && t < b) ? 1 : 0; },
  // Strength in candela towards a direction (from the lamp, viewer axes)
  toward(q, d) { if (q.m !== undefined) return q.I * Math.max(dot(d, q.dir), 0) ** q.m; const l = Math.hypot(d[0], d[2]) || 1e-6; return q.half >= Math.PI ? q.I : (d[0] * q.dir[0] + d[2] * q.dir[2]) / l > Math.cos(q.half) ? q.I : 0; },

  // All lights that shine now, in viewer axes
  gather(elevation) {
    const out = this.list = []; if (!sky.night || !this.on) return; const put = (q, p, turn) => { const on = this.shines(q); if (!on) return; const color = COLORS[q.color] || COLORS.white;
      if (q.beams) for (let k = 0; k < q.beams; k++) { const a = 2 * Math.PI * (now / q.turn + k / q.beams); out.push({p, color, I: q.candela, dir: [Math.sin(a), 0, -Math.cos(a)], m: 1 / (q.width * Math.PI / 180) ** 2, big: .3}); }
      else if (q.dir) out.push({p, color, I: q.candela, dir: turn(q.dir), m: q.width, big: .02}); else if (q.over) out.push({p, color, I: q.candela, dir: [0, -1, 0], m: 1, over: q.over, big: .2}); else { const a = q.toward * Math.PI / 180; out.push({p, color, I: q.candela, half: q.arc * Math.PI / 360, dir: turn([Math.cos(a), Math.sin(a), 0]), big: .05}); } };
    for (const v of V) { const m = v.pose, turn = d => unit([0, 1, 2].map(k => m[k] * d[0] + m[4 + k] * d[1] + m[8 + k] * d[2])), at = p => M4.apply(m, p).slice(0, 3);
      for (const q of v.lights || []) if (!q.afloat || v.state.position[2] < .6) { const n = out.length; put(q, at(q.at), turn); if (out.length > n) out[n].own = v.i; } }
    for (const q of this.fixed) { const g = land.groups[q.group]; let p = q.p; if (g && g.floating && g.type !== 'net_pen') p = M4.apply(land.pose(g, elevation), p).slice(0, 3); put(q, p, inWorld); }
  },
  // The strongest ones around the camera go to the shaders. Lamps above the ground are in the map, only the sea mirrors them, and far away several count as one
  choose(eye, look) {
    const place = new Float32Array(4 * MOST), glow = new Float32Array(4 * MOST), beam = new Float32Array(4 * MOST), near = [], far = new Map(), lux = sky.lux;
    for (const q of this.list) { const d = Math.min(Math.hypot(...sub(q.p, eye)), Math.hypot(...sub(q.p, look))), w = {...q, score: q.I * (q.over ? .5 : 1) / (d * d + 60)};
      if (!q.over) { near.push(w); continue; } const cell = Math.max(9, .16 * d), key = [q.p[0] / cell, q.p[2] / cell, q.p[1] / 20].map(Math.round).join(), o = far.get(key); if (!o) far.set(key, w); else { const s = o.I + q.I; o.p = add(mulS(o.p, o.I / s), mulS(q.p, q.I / s)); o.I = s; o.score += w.score; } }
    const order = (a, b) => b.score - a.score, solid = near.sort(order).slice(0, 10), rest = [...near.slice(10), ...far.values()].sort(order).slice(0, MOST - solid.length), all = [...solid, ...rest];
    all.forEach((q, i) => { place.set(q.p, 4 * i); glow.set([...mulS(q.color, q.I / lux), q.big ** 2], 4 * i); beam.set([...q.dir, q.m !== undefined ? q.m : q.half >= Math.PI ? -.5 : -2 - Math.cos(q.half)], 4 * i); });
    Object.assign(shared, {uLight: place, uGlow: glow, uBeam: beam, uLights: solid.length, uGlints: all.length});
  },

  drawStars(VP, pixel) { if (!sky.night || shared.uUnder) return; gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE); use(this.P.star, {uVP: VP, uPixel: pixel}); draw(this.stars); gl.disable(gl.BLEND); },
  drawFlares(VP, Inv, eye, pixel, depth, hide) {
    const under = shared.uUnder > .5, c = shared.uAbsorb.map((a, i) => a + shared.uScatter[i]), rows = [], lux = sky.lux;
    for (const q of this.list) { if (q.p[1] < 0 !== under) continue; const e = sub(eye, q.p), d = Math.hypot(...e); if (q.own === hide && d < .6) continue; const I = this.toward(q, mulS(e, 1 / d)); if (I <= 0) continue; const s = I / (d * d + .02) / lux;
      rows.push(...q.p, .25 + .006 * d + (q.over ? .5 : 0), ...q.color.map((x, i) => x * s * Math.exp(under ? -c[i] * d : -d / 21000)), 0); }
    if (!rows.length) return; const g = instanced(this.quad(), new Float32Array(rows), 8, 1); gl.disable(gl.DEPTH_TEST); gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE); use(this.P.flare, {uVP: VP, uInv: Inv, uPixel: pixel, uDepth: depth}); draw(g); discard(g);
  }
};
