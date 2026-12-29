// The program of the page: reads the scene, moves the camera and draws every picture.
'use strict';
const $ = id => document.getElementById(id);
const TRACKS = [[.95, .30, .04], [.05, .55, .85], [.10, .62, .30], [.85, .62, .05], [.55, .25, .75], [.80, .12, .30]];
const css = c => `rgb(${c.map(x => Math.round(255 * Math.pow(x, 1 / 2.2))).join()})`;

// ---------------------------------------------------------------- shaders of this file
const BACK_FS = HEAD + OPTICS + `in vec2 uv; out vec4 o; uniform mat4 uInv;
// The moon: 0.52 degrees wide, with its dark plains. It is so much brighter than all the rest that its brightness follows the exposure
vec3 moon(vec3 d) { vec3 x = normalize(cross(vec3(0., 1., 0.), uSun)), y = cross(uSun, x); vec2 q = vec2(dot(d, x), dot(d, y)) / .00454; float r = dot(q, q), dark = smoothstep(.42, .66, fbm(q * 1.25 + 4.2)), fine = fbm(q * 5. + 1.); return (1. - smoothstep(.93, 1.05, sqrt(r))) * vec3(1., .965, .90) * (1. - .42 * dark) * (.86 + .28 * fine) * 5. / gainNow(); }
void main() { vec4 a = uInv * vec4(uv * 2. - 1., 1., 1.); vec3 d = normalize(a.xyz / a.w - uEye), c; if (uUnder > .5) c = waterGlow(d, -uEye.y);
  else { c = skyAt(d); float s = dot(d, uSun); if (uNight < .5) c += uSunLight * smoothstep(.99998, .999991, s) * 900. * step(0., d.y);
    else if (s > .9999 && d.y > 0. && uSunLight.r > 0.) c += moon(d) * uSunLight / uSunLight.r * textureLod(uSkyMap, vec2(atan(d.x, -d.z) / (2. * PI) + .5, sqrt(asin(d.y) / (.5 * PI))), 0.).a; } o = vec4(c, 1.); }`;
const LINE_VS = HEAD + `layout(location = 0) in vec4 a; layout(location = 1) in vec4 b; uniform mat4 uVP; uniform vec2 uView; uniform float uWidth, uNow; out float side, age, along; out vec3 p;
void main() { vec4 A = uVP * vec4(a.xyz, 1.), B = uVP * vec4(b.xyz, 1.); vec2 d = (B.xy / max(B.w, .01) - A.xy / max(A.w, .01)) * uView; d = length(d) > 1e-4 ? normalize(d) : vec2(1., 0.);
  side = b.w; age = uNow - a.w; along = a.w; p = a.xyz; A.xy += vec2(-d.y, d.x) * b.w * uWidth / uView * A.w; gl_Position = A; }`;
const LINE_FS = HEAD + OPTICS + `in float side, age, along; in vec3 p; out vec4 o; uniform vec3 uColor; uniform float uSpan, uPlan, uStrength;
void main() { if (uPlan < .5 && (age < 0. || age > uSpan)) discard; if (uPlan > .5 && fract(along) > .55) discard;
  float a = smoothstep(1., .45, abs(side)) * uStrength * (uPlan > .5 ? .8 : mix(.95, .15, clamp(age / uSpan, 0., 1.))); if (uUnder > .5) a *= exp(-(uAbsorb.g + .75 * uScatter.g) * distance(p, uEye));
  o = vec4(uColor * a * .30 * (uNight > .5 ? ink(0.) : daylight().g * exp(-attenuation().g * max(-p.y, 0.) * .7)), a); }`;
const DOTS_VS = HEAD + `layout(location = 0) in vec4 a; uniform mat4 uVP; uniform vec2 uView; uniform float uNow, uSpan, uSmall; uniform vec2 uRange; uniform mat4 uModel; out float f, high; void main() { vec3 p = (uModel * vec4(a.xyz, 1.)).xyz; high = clamp((p.y - uRange.x) / (uRange.y - uRange.x), 0., 1.); float age = uNow - a.w; f = age < 0. || age > uSpan ? 0. : 1. - age / uSpan; gl_Position = uVP * vec4(p, 1.); gl_PointSize = f > 0. ? clamp(uView.y * .05 / gl_Position.w, uSmall, 7.) : 0.; if (f <= 0.) gl_Position = vec4(2., 2., 2., 1.); }`;
const DOTS_FS = HEAD + OPTICS + `in float f, high; out vec4 o; uniform vec3 uColor; uniform float uRamp; void main() { float r = length(gl_PointCoord - .5) * 2.; float a = smoothstep(1., .6, r) * (uRamp > .5 ? smoothstep(0., .15, f) : f) * .9; vec3 c = uRamp < .5 ? uColor * .35 : .8 * (high < .5 ? mix(vec3(.02, .25, .9), vec3(.05, .85, .45), high * 2.) : mix(vec3(.05, .85, .45), vec3(1., .30, .02), high * 2. - 1.)); // from blue at the bottom to orange at the top
  o = vec4(c * a * (uNight > .5 ? ink(0.) : daylight().g * exp(-attenuation().g * max(-uEye.y, 0.))), a); }`;
const SNOW_VS = HEAD + OPTICS + `layout(location = 0) in vec3 a; uniform mat4 uVP; uniform vec2 uView; uniform vec3 uDrift; out float f; out vec3 light;
void main() { vec3 box = vec3(14., 9., 14.), p = mod(a * box + uDrift + vec3(sin(uTime * .3 + a.y * 40.), uTime * -.03, cos(uTime * .23 + a.x * 50.)) * .18 - uEye, box) - box * .5; float s = length(p); f = smoothstep(7., 2., s) * smoothstep(.25, .9, s) * step(p.y + uEye.y, -.1);
  light = lightAt(-p.y - uEye.y); if (uNight > .5) for (int i = 0; i < min(uLights, 6); i++) { vec3 q; light += lampAt(i, p + uEye, q); } light *= exp(-(uAbsorb + .75 * uScatter) * s) * .10; gl_Position = uVP * vec4(p + uEye, 1.); gl_PointSize = clamp(uView.y * (.0014 + .0034 * a.x * a.x) / s, 1., 7.); }`;
const SNOW_FS = HEAD + `in float f; in vec3 light; out vec4 o; void main() { float r = length(gl_PointCoord - .5) * 2., a = f * smoothstep(1., .1, r); o = vec4(light * a, a * .1); }`;
// Light that the water scatters towards the eye: rays of the sun behind the waves and the beams of the lamps.
const VOLUME_FS = HEAD + LIGHT + `in vec2 uv; out vec4 o; uniform sampler2D uDepth; uniform mat4 uInv; float phase(float c) { return .02 + .30 * pow(max(c, 0.), 5.) + .05 * pow(max(c, 0.), 1.5); }
void main() { float z = texture(uDepth, uv).r; vec4 a = uInv * vec4(vec3(uv, z) * 2. - 1., 1.); vec3 e = a.xyz / a.w - uEye, d = normalize(e), K = attenuation(), l = -refract(-uSun, vec3(0., 1., 0.), .75), sum = vec3(0.); float far = min(length(e), 26.); ivec2 g = ivec2(gl_FragCoord.xy) & 3; int m = g.x ^ g.y; float j = (float(((m & 1) << 3) | ((g.y & 1) << 2) | (m & 2) | (g.y >> 1)) + .5) / 16.; // every group of 4 x 4 pixels has all 16 offsets
  if (d.y > .01) far = min(far, max(-uEye.y, 0.) / d.y); const float N = 22.; float ps = phase(dot(d, l));
  for (float i = 0.; i < N; i++) { float x = (i + j) / N, t = far * x * x, dt = far * 2. * x / N; vec3 p = uEye + d * t, T = exp(-(uAbsorb + .75 * uScatter) * t) * uScatter * dt; if (p.y > -.05) continue;
    sum += T * uVeil * uSunLight * exp(K * p.y) * (caustic(p) - 1.) * ps * .8;
    for (int k = 0; k < uLamps; k++) { vec3 q = uLamp[k] - p; float s = length(q); q /= s; sum += T * vec3(1., .95, .84) * uLampPower * smoothstep(.70, .94, dot(-q, uLampDir)) / (.12 + s * s) * exp(-(uAbsorb + .4 * uScatter) * s) * phase(dot(d, q)) * .45; }
    if (uNight > .5) for (int k = 0; k < min(uLights, 6); k++) { vec3 q, e = lampAt(k, p, q); sum += T * e * phase(dot(d, q)) * .45; } }
  o = vec4(sum, 0.); }`;
const SHRINK_FS = HEAD + `in vec2 uv; out vec4 o; uniform sampler2D uScene; uniform vec2 uStep; void main() { vec3 s = vec3(0.); for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) s += min(texture(uScene, uv + (vec2(i, j) - 1.5) * uStep).rgb, vec3(60.)); o = vec4(s / 16., 1.); }`;
const BLUR_FS = HEAD + `in vec2 uv; out vec4 o; uniform sampler2D uScene; uniform vec2 uStep; void main() { vec3 s = vec3(0.); float w = 0.; for (int i = -8; i <= 8; i++) { float g = exp(-float(i * i) / 22.); s += g * texture(uScene, uv + uStep * float(i)).rgb; w += g; } o = vec4(s / w, 1.); }`;
const METER_FS = HEAD + `in vec2 uv; out vec4 o; uniform sampler2D uScene; uniform vec2 uRange; uniform float uNight, uLux; void main() { vec3 c = texture(uScene, uv).rgb; float w = exp(-4. * dot(uv - .5, uv - .5)), y = dot(c, vec3(.27, .67, .06)); if (uNight > .5) w *= 1. + 5. * smoothstep(-1., 3., log2(max(y * uLux, 1e-6))); // what lamps light counts more at night
  o = vec4(log2(clamp(y, uRange.x, uRange.y)) * w, w, 0., 1.); }`;
const ADAPT_FS = HEAD + `out vec4 o; uniform sampler2D uMeter, uOld; uniform float uMix; void main() { vec2 m = textureLod(uMeter, vec2(.5), 9.).rg; o = vec4(mix(texelFetch(uOld, ivec2(0), 0).r, m.r / m.g, uMix), 0., 0., 1.); }`;
const POST_FS = HEAD + `in vec2 uv; out vec4 o; uniform sampler2D uScene, uBloom, uWide, uLevel; uniform vec2 uView, uOverlap; uniform vec3 uLens; uniform float uShow, uContrast, uNight, uLux; float gain;
// In the dark the eye sees with its rods: no color, and blue looks brighter than red. Between 0.01 and 10 cd/m2 the colors come
vec3 dark(vec3 c) { float y = dot(c, vec3(.2126, .7152, .0722)), k = .72 * (1. - smoothstep(-2., 1., log(max(y * uLux, 1e-7)) * .4343)); return mix(c, dot(c, vec3(.06, .60, .34)) * vec3(.80, .97, 1.28), k); }
// AgX display transform (T. Sobotka), polynomial fit by B. Wrensch
vec3 agx(vec3 c) { const mat3 A = mat3(.842479062253094, .0423282422610123, .0423756549057051, .0784335999999992, .878468636469772, .0784336, .0792237451477643, .0791661274605434, .879142973793104), B = mat3(1.19687900512017, -.0528968517574562, -.0529716355144438, -.0980208811401368, 1.15190312990417, -.0980434501171241, -.0990297440797205, -.0989611768448433, 1.15107367264116);
  c = clamp((log2(max(A * c, 1e-10)) + 12.47393) / 16.5, 0., 1.); vec3 d = c * c, e = d * d; c = 15.5 * e * d - 40.14 * e * c + 31.96 * e - 6.868 * d * c + .4298 * d + .1191 * c - .00232; float l = dot(c, vec3(.2126, .7152, .0722)); c = pow(max(c, 0.), vec3(1.22)); l = pow(l, 1.22); c = l + 1.28 * (c - l); return clamp(B * c, 0., 1.); }
vec3 at(vec2 q) { vec3 c = max(texture(uScene, q).rgb * .955 + texture(uBloom, q).rgb * .03 + texture(uWide, q).rgb * .015, 0.); c = vec3(c.r, mix(c.gb, c.bg, uOverlap)) * uLens; if (uNight > .5) c = dark(c); c *= gain; return agx(c * pow(clamp(dot(c, vec3(.21, .72, .07)) / .18, 1e-4, 1.6), uContrast)); } float luma(vec3 c) { return dot(c, vec3(.299, .587, .114)); }
void main() { gain = .20 * exp2(uShow - texelFetch(uLevel, ivec2(0), 0).r); vec2 e = 1. / uView; vec3 c = at(uv), nw = at(uv - e), ne = at(uv + vec2(e.x, -e.y)), sw = at(uv + vec2(-e.x, e.y)), se = at(uv + e); // FXAA
  float a = luma(nw), b = luma(ne), d = luma(sw), f = luma(se), m = luma(c), lo = min(m, min(min(a, b), min(d, f))), hi = max(m, max(max(a, b), max(d, f)));
  if (uNight > .5 && hi > .85 && hi - lo > .3) c = .4 * c + .15 * (at(uv + vec2(e.x, 0.)) + at(uv - vec2(e.x, 0.)) + at(uv + vec2(0., e.y)) + at(uv - vec2(0., e.y))); // around a bright lamp FXAA would draw a cross
  else if (hi - lo > max(.04, .12 * hi)) { vec2 dir = vec2(-((a + b) - (d + f)), (a + d) - (b + f)); float r = max((a + b + d + f) * .03, .0078); dir = clamp(dir / (min(abs(dir.x), abs(dir.y)) + r), -8., 8.) * e;
    vec3 A = .5 * (at(uv + dir * (1. / 3. - .5)) + at(uv + dir * (2. / 3. - .5))), B = A * .5 + .25 * (at(uv - .5 * dir) + at(uv + .5 * dir)); float l = luma(B); A = l < lo || l > hi ? A : B; c = A; }
  c += (fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(.06711056, .00583715)))) - .5) / 255.; o = vec4(c, 1.); }`;

const P = {back: program(QUAD_VS, BACK_FS), line: program(LINE_VS, LINE_FS), dots: program(DOTS_VS, DOTS_FS), snow: program(SNOW_VS, SNOW_FS), volume: program(QUAD_VS, VOLUME_FS), shrink: program(QUAD_VS, SHRINK_FS), blur: program(QUAD_VS, BLUR_FS), meter: program(QUAD_VS, METER_FS), adapt: program(QUAD_VS, ADAPT_FS), post: program(QUAD_VS, POST_FS)};
const half = (w, h, o) => texture(w, h, 'rgba16f', o), flecks = geometry(Array.from({length: 7200}, Math.random), null, [3], gl.POINTS);
const meter = target(128, 64, [half(128, 64, {filter: 'mipmap'})]), levels = [0, 1].map(() => target(1, 1, [texture(1, 1, 'r32f', {filter: 'nearest'})]));

// ---------------------------------------------------------------- state
let D, V = [], now = 0, playing = true, rate = 1, selected = 0, view = 'follow', quality = 1, marks = true, live = false, jumped = true, bias = 0, area;
const sunlight = {height: 34, from: 130, cover: .45, haze: 1.2, seed: 1, moon: 1}, camera = {az: 2.35, el: .3, dist: 2, at: [0, 0, 0]}, pointers = new Map();
let drawn = 0, visibility = 22, T = null, slow = 0, last = 0, shown = 0;

const rotation = ([r, p, y]) => { const [cr, sr, cp, sp, cy, sy] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(y), Math.sin(y)]; return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]; };
const column = (R, k) => inWorld([R[0][k], R[1][k], R[2][k]]);
const poseOf = (p, R) => new Float32Array([...column(R, 0), 0, ...column(R, 1), 0, ...column(R, 2), 0, ...inWorld(p), 1]);
// Turn about the axis a through the point o, in body axes
const turned = (o, a, t) => { const [x, y, z] = unit(a), c = Math.cos(t), s = Math.sin(t), q = 1 - c, R = [c + x * x * q, y * x * q + z * s, z * x * q - y * s, 0, x * y * q - z * s, c + y * y * q, z * y * q + x * s, 0, x * z * q + y * s, y * z * q - x * s, c + z * z * q, 0], r = [0, 1, 2].map(k => o[k] - R[k] * o[0] - R[4 + k] * o[1] - R[8 + k] * o[2]); return new Float32Array([...R, ...r, 1]); };
const unpack = (p, Kind = Float32Array) => { const b = Uint8Array.from(atob(p.data), c => c.charCodeAt(0)), a = new Kind(b.buffer), n = p.shape[1], out = []; for (let i = 0; i < p.shape[0]; i++) out.push(Array.from(a.subarray(i * n, i * n + n))); return out; };

function opticsOf(V) { // water from the visibility in m: c = 4.8 / V (Zaneveld and Pegau 2003), absorption of pure water and of yellow substance
  const c = 4.8 / V, ag = .21 * Math.pow(c, 1.5), a = [.27, .048, .010].map((w, i) => w + ag * [.093, .247, .756][i] * 4.2 * .24), b0 = Math.max(c - a[1], .02), b = [.93, 1, 1.13].map(x => x * b0);
  Object.assign(shared, {uAbsorb: a, uScatter: b, uBack: b.map((x, i) => .015 * x + .5 * [.0008, .0019, .0036][i])});
}
const makeSky = () => { sky.start(sunlight.height * Math.PI / 180, sunlight.from * Math.PI / 180, sunlight.cover, sunlight.haze, sunlight.seed, sunlight.moon); jumped = true; };
let noon = 34; // height of the sun to which the button for the day comes back
function setNight(on) { if (sunlight.height >= 0) noon = sunlight.height; sunlight.height = on ? -30 : noon; makeSky(); }

// ---------------------------------------------------------------- vehicles and lines
function trail(q) { const v = [], i = []; for (let k = 0; k + 1 < q.length; k++) { const a = q[k], b = q[k + 1], e = [2 * b[0] - a[0], 2 * b[1] - a[1], 2 * b[2] - a[2]], n = v.length / 8; for (const s of [-1, 1]) v.push(...a, b[0], b[1], b[2], s); for (const s of [-1, 1]) v.push(...b, ...e, s); i.push(n, n + 1, n + 2, n + 1, n + 3, n + 2); } return i.length ? geometry(v, i, [4, 4]) : null; }
function washOf(v) { // the water that the propellers leave behind, along the way of the stern
  const [L, B, , off] = v.hull, d = [], i = [], M = 8, every = Math.max(1, Math.round(.3 / v.step)); let n = 0, last_ = null; const rows = v.position.length;
  for (const lane of off ? [-off, off] : [0]) { let first = true;
    for (let k = 0; k < rows; k += every) { const R = rotation(v.euler[k]), at = r => v.position[k][r] - R[r][0] * L * .5 + R[r][1] * lane, s = inWorld([at(0), at(1), 0]), side = inWorld([R[0][1], R[1][1], 0]), U = Math.hypot(v.nu[k][0], v.nu[k][1]);
      for (let j = 0; j <= M; j++) d.push(s[0], side[0], s[2], k * v.step, j / M * 2 - 1, side[2], off ? 2.2 * B : .9 * B, U * Math.min(1, 1.6 / Math.sqrt(L) + .55)); if (!first) for (let j = 0; j < M; j++) { const a = (n - 1) * (M + 1) + j, b = a + M + 1; i.push(a, a + 1, b, a + 1, b + 1, b); } first = false; n++; } }
  return i.length ? geometry(d, i, [4, 4]) : null;
}
const between = q => q[0] + (q[1] - q[0]) * clamp(now / (D.duration || 1), 0, 1); // values at the start and at the end of a run
function stateOf(v, t) {
  if (live || !v.position) return v.now || {position: v.start, euler: [0, 0, 0], command: [], nu: [0, 0, 0]};
  const x = clamp(t / v.step, 0, v.position.length - 1.0001), k = Math.floor(x), f = x - k, m = (a, b) => a.map((q, j) => q + (b[j] - q) * f), e = v.euler[k].map((q, j) => { let d = v.euler[k + 1][j] - q; d -= 2 * Math.PI * Math.round(d / (2 * Math.PI)); return q + d * f; });
  return {position: m(v.position[k], v.position[k + 1]), euler: e, command: m(v.command[k], v.command[k + 1]), nu: m(v.nu[k], v.nu[k + 1]), joints: v.joints && m(v.joints[k], v.joints[k + 1]), loss: v.loss && v.loss[k], current: v.twin_current && v.twin_current[k], error: v.error && v.error[k][0], ice: v.ice && v.ice[k][0]};
}
function elevation(x, z) { const w = D.waves, b = w && sea.turned(x, z); let h = 0; if (w) for (let i = 0; i < w.a.length; i++) h += w.a[i] * (b ? b[i][1] : 1) * Math.cos(w.k[i] * (w.cn[i] * -z + w.ce[i] * x) - w.omega[i] * now + w.phase[i] + (b ? b[i][0] : 0)); return h * sea.sheltered(x, z); }
const shapes = new Map(); // vehicles of the same model share one shape
function prepare(v, i) {
  const cable = (D.tethers || []).some(t => t.vehicle === v.name), shape = v.model + (cable ? ' with cable' : ''); if (!shapes.has(shape)) shapes.set(shape, modelOf(v, D.models && D.models[v.model], cable));
  const b = shapes.get(shape), o = {...v, i, color: TRACKS[i % TRACKS.length], ...b, moving: b.moving.map(m => ({...m})), spin: 0}; o.hex = css(o.color);
  if (o.gripper) o.gripper = {...o.gripper, ...buildGripper(o.gripper.at, o.gripper.opening), width: o.gripper.width && unpack(o.gripper.width)};
  if (o.pad) o.deck = buildPad(o.pad);
  offshore.prepare(o);
  for (const k of ['position', 'euler', 'command', 'nu', 'error', 'loss', 'twin_current', 'joints', 'ice']) if (o[k]) o[k] = unpack(o[k]);
  if (o.position) { const every = Math.max(1, Math.round(.3 / o.step)); o.track = trail(o.position.filter((_, k) => k % every === 0).map((p, k) => [...inWorld(p), k * every * o.step])); if (o.hull) o.wash = washOf(o); }
  if (o.path) { const dash = Math.max(.5, 1.2 * o.size[0]), q = []; let s = 0; o.path.forEach((p, k) => { if (!k) return q.push([...inWorld(p), 0]); const a = o.path[k - 1], L = Math.hypot(...sub(p, a)), m = clamp(Math.round(L / dash), 1, 400); for (let j = 1; j <= m; j++) q.push([...inWorld(a.map((x, d) => x + (p[d] - x) * j / m)), (s + L * j / m) / dash]); s += L; }); o.plan = trail(q); }
  return o;
}
function load(data, again = false) { // again: a new state of the same scene, the camera stays
  D = data; live = !!D.live; visibility = D.visibility || 22; opticsOf(visibility); sea.load(D); ice.load(D); land.load(D); lights.load(D); V.forEach(v => offshore.release(v)); V = D.vehicles.map(prepare); D.duration = D.duration || 0;
  const w = D.view || {}; Object.assign(sunlight, Number.isFinite(w.sun) ? {height: w.sun} : {}, Number.isFinite(w.moon) ? {moon: w.moon} : {}, w.sun_from !== undefined ? {from: w.sun_from} : {}, w.clouds !== undefined ? {cover: w.clouds} : {});
  D.scans = (D.scans || []).map(s => { const p = unpack(s.points), v = V.find(q => q.name === s.vehicle), d = []; let k = 0; const on = s.on && V.find(q => q.name === s.on); s.count.forEach((n, i) => { const o = on && stateOf(on, s.time[i]), back = o && M4.inverse(poseOf(o.position, rotation(o.euler))); for (let j = 0; j < n; j++) { const q = inWorld(p[k++]); d.push(...(back ? M4.apply(back, q).slice(0, 3) : q), s.time[i]); } }); const h = p.map(q => -q[2]).sort((a, b) => a - b); return {...s, v, on, points: p, range: h.length ? [h[0] - .5, h[h.length - 1] + .5] : [0, 1], g: geometry(d, null, [4], gl.POINTS), span: s.keep || (s.sensor === 'multibeam' ? 1e9 : 1.6)}; });
  D.objects = (D.objects || []).map(o => ({...o, g: buildObject(o), way: o.way && unpack(o.way)}));
  D.tethers = (D.tethers || []).map(s => { const p = unpack(s.points), sets = []; for (let k = 0; k < p.length; k += s.parts) sets.push(p.slice(k, k + s.parts)); return {v: V.find(q => q.name === s.vehicle), sets}; });
  D.plans = (D.plans || []).map(s => { const p = unpack(s.points); let k = 0; return {v: V.find(q => q.name === s.vehicle), time: s.time, sets: s.shape.map(([n, m]) => Array.from({length: n}, () => p.slice(k, k += m)))}; });
  measureArea(); instruments.load(); if (again) return; choose(Math.max(0, V.findIndex(v => v.name === (w.focus || D.focus)))); makeSky(); requestAnimationFrame(tick);
}
function measureArea() {
  const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9], grow = q => { for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], q[k]); hi[k] = Math.max(hi[k], q[k]); } };
  for (const v of V) for (const p of [...(v.path || []), ...(v.position || [v.start])]) grow(inWorld(p)); if (!V.length) for (const g of land.groups) grow(g.at); if (hi[0] < lo[0]) grow([0, 0, 0]);
  area = {at: mulS(add(lo, hi), .5), r: Math.max(6, .5 * Math.hypot(hi[0] - lo[0], hi[2] - lo[2])), low: lo[1]};
}

// ---------------------------------------------------------------- one picture
function resize() {
  const scale = Math.min(window.devicePixelRatio || 1, 1.5) * quality, w = Math.max(2, Math.round(canvas.clientWidth * scale)), h = Math.max(2, Math.round(canvas.clientHeight * scale)); if (T && canvas.width === w && canvas.height === h) return; canvas.width = w; canvas.height = h;
  if (T) { for (const k of ['solid', 'final', 'mirror', 'volume', 'b1', 'b2', 'c1', 'c2']) release(T[k]); for (const r of T.r) gl.deleteRenderbuffer(r); gl.deleteFramebuffer(T.ms.f); }
  const depth = (a, b) => texture(a, b, 'depth', {filter: 'nearest'}), f = gl.createFramebuffer(), r = [gl.createRenderbuffer(), gl.createRenderbuffer()], samples = Math.min(4, gl.getParameter(gl.MAX_SAMPLES)), size = (k, o) => [Math.max(1, w >> k), Math.max(1, h >> k), o];
  gl.bindFramebuffer(gl.FRAMEBUFFER, f); [[gl.RGBA16F, gl.COLOR_ATTACHMENT0], [gl.DEPTH_COMPONENT24, gl.DEPTH_ATTACHMENT]].forEach(([format, at], i) => { gl.bindRenderbuffer(gl.RENDERBUFFER, r[i]); gl.renderbufferStorageMultisample(gl.RENDERBUFFER, samples, format, w, h); gl.framebufferRenderbuffer(gl.FRAMEBUFFER, at, gl.RENDERBUFFER, r[i]); });
  const plain = k => { const [a, b] = size(k); return target(a, b, [half(a, b)]); }, deep = k => { const [a, b] = size(k); return target(a, b, [half(a, b)], depth(a, b)); };
  T = {ms: {f, w, h}, r, solid: deep(0), final: deep(0), mirror: deep(1), volume: plain(1), b1: plain(2), b2: plain(2), c1: plain(4), c2: plain(4)}; jumped = true;
}
function copy(a, b, bits) { gl.bindFramebuffer(gl.READ_FRAMEBUFFER, a.f); gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, b.f); gl.blitFramebuffer(0, 0, a.w, a.h, 0, 0, b.w, b.h, bits, gl.NEAREST); }
function objectAt(o, t) { if (!o.way) return [...o.position, ...o.euler]; const x = clamp(t / o.step, 0, o.way.length - 1.0001), k = Math.max(0, Math.floor(x)), a = o.way[k], b = o.way[Math.min(k + 1, o.way.length - 1)]; return a.map((q, j) => { let d = b[j] - q; if (j > 2) d -= 2 * Math.PI * Math.round(d / (2 * Math.PI)); return q + d * (x - k); }); }
// The links of a robot with joints: every joint turns all links beyond it, seen from the middle link. The shape file has the straight robot.
function posesOf(v) {
  const {length: a, base, axis} = v.links, n = a.length, t = v.state.joints || [], x = [0], T = Array(n); for (let i = 1; i <= n; i++) x.push(x[i - 1] + a[i - 1]); const mid = x[base] + a[base] / 2;
  T[base] = v.pose; for (let i = base + 1; i < n; i++) T[i] = M4.mul(T[i - 1], turned([x[i] - mid, 0, 0], axis[i - 1], t[i - 1] || 0)); for (let i = base - 1; i >= 0; i--) T[i] = M4.mul(T[i + 1], turned([x[i + 1] - mid, 0, 0], axis[i], -t[i] || 0)); return T;
}
function jaws(v, set) { const g = v.gripper, k = g.width ? clamp(now / v.step, 0, g.width.length - 1.0001) : 0, i = Math.floor(k), w = g.width ? g.width[i][0] + ((g.width[i + 1] || g.width[i])[0] - g.width[i][0]) * (k - i) : g.opening;
  set('uModel', v.pose); draw(g.arm); for (const j of g.jaws) { set('uModel', M4.mul(v.pose, turned(j.o, [0, 0, 1], j.side * Math.asin(Math.min(.9, .5 * w / g.reach))))); draw(j.g); } }
function bodies(prog, VP, {clip = false, glass = false, hide = -1} = {}) {
  if (!glass) offshore.frames(prog === land.P.body ? land.P.solid : prog, VP, clip);
  use(prog, {uVP: VP, uClip: clip ? 1 : 0, uGlass: glass ? 1 : 0});
  const lit = v => { set('uOn', v && (v.lights || []).length ? 1 : 0); set('uBridge', v && v.surface && v.eye ? [...v.eye, 1] : [0, 0, 0, 0]); };
  const iced = v => set('uIcing', v && v.icing ? [between(v.icing.cm), v.icing.top] : [0, 0]); if (prog === land.P.body) iced();
  if (!glass) for (const o of D.objects) if (!clip || o.pose && o.pose[13] > -1) { set('uModel', o.pose); draw(o.g); }
  if (!glass && !clip) for (const v of V) if (v.gripper) jaws(v, set);
  if (!glass) for (const v of V) if (v.deck) { set('uModel', v.pose); draw(v.deck); }
  for (const v of V) { if (v.i === hide || clip && v.state.position[2] > 1.5 * v.size[2] + 1) continue; if (prog === land.P.body) { iced(v); lit(v); } const g = glass ? v.glass : v.solid; if (g) { set('uModel', v.pose); draw(g); } if (!glass) for (const m of v.moving) { const at = m.link === undefined || !v.links ? v.pose : v.linked[m.link], c = v.state.command[m.command] || 0; const own = turned(m.o, m.axis, m.turn ? m.turn * c : m.angle); set('uModel', M4.mul(at, m.yaw === undefined ? own : M4.mul(turned(m.pivot, [0, 0, 1], v.state.command[m.yaw] || 0), own))); draw(m.g); } }
}
function lines(VP, strength) {
  if (!marks) return; use(P.line, {uVP: VP, uNow: now, uStrength: strength});
  for (const v of V) { if (v.plan) { set('uColor', [.62, .05, .30]); set('uPlan', 1); set('uWidth', 1.5); draw(v.plan); } if (v.track && (!v.surface || view === 'area')) { set('uColor', v.color); set('uPlan', 0); set('uSpan', Math.max(60, D.duration)); set('uWidth', view === 'area' ? 2.6 : 1.8); draw(v.track); } }
}
// What a planner thinks about at this moment: thin white lines, and a thick one for the plan that it takes
function plansNow(s) { let k = -1; while (k + 1 < s.time.length && s.time[k + 1] <= now) k++; return k < 0 || now - s.time[k] > 2.5 * ((s.time[1] || 1) - s.time[0]) ? [] : s.sets[k]; }
function fan(sets, height) { // many lines in one shape, they become weaker towards their end
  const v = [], i = []; for (const q of sets) { const p = q.map(([n, e], k) => [e, height(e, -n), -n, -k / q.length]); for (let k = 0; k + 1 < p.length; k++) { const a = p[k], b = p[k + 1], n = v.length / 8; for (const s of [-1, 1]) v.push(...a, b[0], b[1], b[2], s); for (const s of [-1, 1]) v.push(...b, 2 * b[0] - a[0], 2 * b[1] - a[1], 2 * b[2] - a[2], s); i.push(n, n + 1, n + 2, n + 1, n + 3, n + 2); } }
  return geometry(v, i, [4, 4]);
}
function tethers(VP) { // the cable of an ROV, with a smooth curve through its points
  for (const s of D.tethers) { const q = Math.min(now / s.v.step, s.sets.length - 1), i = Math.floor(q), f = q - i, a = s.sets[i], b = s.sets[Math.min(i + 1, s.sets.length - 1)];
    if (!isFinite(b[0][0])) continue; const p = a.map((r, k) => r.map((x, c) => x + f * (b[k][c] - x))), at = k => p[Math.max(0, Math.min(p.length - 1, k))], line = [];
    for (let k = 0; k + 1 < p.length; k++) for (let j = 0; j < 4; j++) { const t = j / 4, [u, v, w, z] = [at(k - 1), at(k), at(k + 1), at(k + 2)]; line.push(v.map((x, c) => .5 * (2 * x + (w[c] - u[c]) * t + (2 * u[c] - 5 * x + 4 * w[c] - z[c]) * t * t + (3 * x - u[c] - 3 * w[c] + z[c]) * t * t * t))); } line.push(p[p.length - 1]);
    const v = [], n = []; for (let k = 0; k + 1 < line.length; k++) { const [a, b] = [inWorld(line[k]), inWorld(line[k + 1])], m = v.length / 8; for (const e of [-1, 1]) v.push(...a, 0, ...b, e); for (const e of [-1, 1]) v.push(...b, 0, 2 * b[0] - a[0], 2 * b[1] - a[1], 2 * b[2] - a[2], e); n.push(m, m + 1, m + 2, m + 1, m + 3, m + 2); }
    use(P.line, {uVP: VP, uNow: 0, uPlan: 0, uSpan: 1, uColor: [1, .72, .02], uWidth: 1.5, uStrength: 1}); const g = geometry(v, n, [4, 4]); draw(g); discard(g); }
}
function plans(VP, surface) {
  if (marks) for (const s of D.plans) { const sets = plansNow(s); if (!sets.length || !!s.v.surface !== surface) continue; const deep = -s.v.state.position[2], h = surface ? (x, z) => elevation(x, z) + .06 * s.v.size[0] : () => deep;
    use(P.line, {uVP: VP, uNow: 0, uPlan: 0, uSpan: 1.15}); for (const [q, color, width, strength] of [[sets.slice(1), [.95, .97, 1], 1.1, .5], [sets.slice(0, 1), [1, .42, .04], 2.6, 1]]) if (q.length) { const g = fan(q, h); set('uColor', color); set('uWidth', width); set('uStrength', strength); draw(g); discard(g); } }
}
function lampsOf() { // by day the lights of the ROV that is nearest to the camera. At night lights.js has all lamps
  let best = null; if (sky.night) { Object.assign(shared, {uLamps: 0, uLampPower: 0, uLamp: new Float32Array(12), uLampDir: [1, 0, 0]}); return; } for (const v of V) if (v.lamps.length && v.state.position[2] > 1) { const d = Math.hypot(...sub(inWorld(v.state.position), shared.uEye)); if (!best || d < best.d) best = {d, v}; }
  if (!best) { shared.uLamps = 0; shared.uLampPower = 0; shared.uLamp = new Float32Array(12); shared.uLampDir = [1, 0, 0]; return; }
  const m = best.v.pose, at = new Float32Array(12); best.v.lamps.slice(0, 4).forEach((o, i) => at.set(M4.apply(m, add(o, [.03, 0, 0])).slice(0, 3), 3 * i)); const depth = best.v.state.position[2], day = shared.uSunLight[1] * shared.uSun[1] * Math.exp(-(shared.uAbsorb[1] + shared.uBack[1]) * 1.2 * depth);
  Object.assign(shared, {uLamp: at, uLamps: Math.min(4, best.v.lamps.length), uLampDir: unit([m[0] - .16 * m[8] * -1, m[1] - .16, m[2]]), uLampPower: .55 * clamp((.55 - day) / .45, .05, 1)});
}
// White balance of the camera below the surface, the same as in Gazebo (see under.glsl): 0 leaves the colors, 1 makes a white plate at 2 m grey.
// The green and the blue of a camera overlap, light of 480 nm is not pure blue. This and a little more contrast grow from 5 to 30 m, where only this
// light is left. The brightness of the plate stays, the exposure has its own meter.
function lens(depth) {
  if (depth <= 0) return {uOverlap: [0, 0], uLens: [1, 1, 1], uContrast: 0};
  const q = clamp((depth - 5) / 25, 0, 1), deep = q * q * (3 - 2 * q), OVERLAP = [.33 * deep, .05 * deep];
  const {uAbsorb: a, uScatter: b, uSun, uSunLight, uVeil} = shared, W = clamp((D.view || {}).white_balance ?? .2, 0, 1), mu = .4 * .856 + .6 * Math.sqrt(1 - (1 - uSun[1] ** 2) / 1.796), luma = c => .21 * c[0] + .72 * c[1] + .07 * c[2];
  const mixed = c => [c[0], c[1] + OVERLAP[0] * (c[2] - c[1]), c[2] + OVERLAP[1] * (c[1] - c[2])], day = uSunLight.map((x, i) => x * Math.max(uSun[1], .1) * uVeil[i] * Math.exp(-Math.sqrt(a[i] * a[i] + (.425 * mu - .190) * a[i] * b[i]) / mu * depth));
  const path = a.map((x, i) => Math.exp(-2 * (x + .75 * b[i]))), lamps = sky.night ? +V.some(v => v.state.position[2] > .5 && (v.lights || []).some(q => q.dir)) : shared.uLamps * shared.uLampPower / 4.1, C = mixed(day.map((x, i) => (x + lamps * [1, .95, .84][i]) * path[i])), most = Math.max(...C), g = C.map(x => Math.min(most / x, 6) ** W);
  return {uOverlap: OVERLAP, uLens: g.map(x => x * luma(C) / luma(C.map((c, i) => c * g[i]))), uContrast: .28 * deep};
}
const FLIP = new Float32Array([1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
function eyeOf(dt) {
  const v = V[selected];
  if (view === 'free' || !v) { const e = camera.el; return {eye: add(camera.at, mulS([Math.cos(e) * Math.sin(camera.az), Math.sin(e), -Math.cos(e) * Math.cos(camera.az)], camera.dist)), look: camera.at, up: [0, 1, 0], fov: camera.fov || 46}; }
  const p = inWorld(v.state.position), yaw = v.state.euler[2]; let m = v.pose;
  if (view === 'follow' && camera.yaw !== undefined && !pointers.size) { let d = yaw - camera.yaw; d -= 2 * Math.PI * Math.round(d / (2 * Math.PI)); const q = jumped || Math.abs(d) > 1 ? d : d * (1 - Math.exp(-dt * .9)); camera.az += q; camera.yaw += q; } else camera.yaw = yaw;
  if (view === 'onboard') { if (v.linked && v.eyeLink !== undefined) m = v.linked[v.eyeLink]; let f = [m[0], m[1], m[2]], u = [-m[8], -m[9], -m[10]]; if (v.kind === 'drone') [f, u] = [add(mulS(f, .5), mulS(u, -.866)), add(mulS(f, .866), mulS(u, .5))]; const s = v.eye || [.52 * v.size[0], 0, 0], eye = M4.apply(m, s).slice(0, 3); return {eye, look: add(eye, f), up: u, fov: 74}; }
  const e = camera.el, goal = view === 'area' ? [area.at[0], area.at[1] * .5, area.at[2]] : add(p, [0, v.high ? .42 * v.high : v.surface ? .12 * v.size[0] : 0, 0]); camera.at = goal;
  return {eye: add(goal, mulS([Math.cos(e) * Math.sin(camera.az), Math.sin(e), -Math.cos(e) * Math.cos(camera.az)], camera.dist)), look: goal, up: [0, 1, 0], fov: camera.fov || 42};
}
function render(dt) {
  resize(); sky.work(sky.ready ? +(slow < .05) : 6); if (!sky.ready && !shared.uEnv) return false;
  for (const v of V) { v.state = stateOf(v, now); v.pose = poseOf(v.state.position, rotation(v.state.euler)); if (v.links) v.linked = posesOf(v); }
  for (const o of D.objects) { const p = objectAt(o, now); o.pose = poseOf(p.slice(0, 3), rotation(p.slice(3))); }
  let {eye, look, up, fov} = eyeOf(dt); eye = [...eye]; const floor = land.heightAt(eye[0], eye[2]) + (view === 'onboard' ? .1 : .7); if (eye[1] < floor) eye[1] = floor;
  const surface = elevation(eye[0], eye[2]), gap = .10; if (Math.abs(eye[1] - surface) < gap) eye[1] = surface + (eye[1] >= surface ? gap : -gap); const under = eye[1] < surface, dist = Math.hypot(...sub(look, eye)), near = view === 'onboard' ? .04 : clamp(.02 * dist, .03, 2);
  const VP = M4.mul(M4.perspective(fov * Math.PI / 180, canvas.width / canvas.height, near, 30000), M4.lookAt(eye, look, up)), Inv = M4.inverse(VP), hide = view === 'onboard' ? selected : -1, sel = V[selected];
  const pixel = 2 * Math.tan(fov * Math.PI / 360) / canvas.height; // angle of one pixel in rad
  Object.assign(shared, {uEye: eye, uTime: now, uUnder: under ? 1 : 0, uWind: D.wind.speed, uView: [canvas.width, canvas.height]});
  if (view === 'area') opticsOf(Math.max(visibility, -3 * area.low)); else opticsOf(visibility);
  ice.light(eye, look, under);
  const show = bias + (under ? -.35 - 1.2 * Math.min(1, sky.night ? 0 : -Math.log10(shared.uVeil[1]) / 2) : sea.ice ? 1.25 * ice.white : 0) - (sky.night ? under ? view === 'onboard' ? .5 : 1.3 : 2 : 0); // brightness of the picture in steps of 2
  Object.assign(shared, {uShow: show, uLevel: levels[0].colors[0]});
  // The sea around the camera
  const afloat = V.filter(v => v.hull), forward = unit([look[0] - eye[0], 0, look[2] - eye[2]]);
  sea.update(now, eye, forward, afloat.map(v => { const p = inWorld(v.state.position); return [p[0], p[2], .6 * v.size[0], 0]; }), afloat.map(v => { const p = inWorld(v.state.position); return [p[0], p[2], v.state.euler[2], Math.max(0, v.state.nu[0]), ...v.hull]; }), V.map(v => v.wash).filter(Boolean));
  // Shadows
  const at = sel ? inWorld(sel.state.position) : look, reach = sel ? .75 * Math.max(...sel.size) + .4 : 10; land.sunlight(at, reach, Math.min(area.r + 10, 400), shared.uSun, (prog, M) => bodies(prog, M), now, elevation); lampsOf(); lights.gather(elevation); lights.choose(eye, look);
  // Mirror image for the water
  gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL); gl.depthMask(true); into(T.mirror); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  if (!under) { const M = M4.mul(VP, FLIP); bodies(land.P.body, M, {clip: true, hide}); if (land.groups.length) land.structures(land.P.solid, M, now, elevation, true); if (land.grid) { land.ground(M, eye, true, .3); land.trees(land.P.tree, M, true); } }
  // Everything solid
  into(T.ms); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT); gl.depthMask(false); use(P.back, {uInv: Inv}); fullscreen(); lights.drawStars(VP, pixel); gl.depthMask(true);
  land.ground(VP, eye, false, .35 + .5 * shared.uHs); if (land.groups.length) land.structures(land.P.solid, VP, now, elevation, false); land.trees(land.P.tree, VP, false); bodies(land.P.body, VP, {hide}); offshore.moorings(land.P.solid, VP, eye);
  if (sea.ice) ice.draw(VP, eye);
  gl.enable(gl.BLEND); gl.depthMask(false); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); lines(VP, 1); tethers(VP); plans(VP, false); if (marks) for (const s of D.scans) if (!(s.sensor === 'radar' || s.sensor === 'lidar') || view !== 'onboard') { use(P.dots, {uVP: VP, uModel: s.on ? s.on.pose : M4.identity, uNow: now, uSpan: s.span, uColor: s.v.color, uRamp: s.keep ? 1 : 0, uRange: s.range, uSmall: s.keep ? 3 * canvas.width / canvas.clientWidth : 2}); draw(s.g); }
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); bodies(land.P.body, VP, {glass: true, hide}); gl.disable(gl.BLEND); gl.depthMask(true);
  copy(T.ms, T.solid, gl.COLOR_BUFFER_BIT); copy(T.ms, T.solid, gl.DEPTH_BUFFER_BIT); copy(T.solid, T.final, gl.COLOR_BUFFER_BIT); copy(T.solid, T.final, gl.DEPTH_BUFFER_BIT);
  // The water
  into(T.final); use(sea.P.water, {uVP: VP, uInv: Inv, uGridCenter: [eye[0], eye[2]], uScene: T.solid.colors[0], uDepth: T.solid.depth, uMirror: T.mirror.colors[0]}); draw(sea.grid);
  if (sea.ice) { use(sea.P.ice, {uVP: VP, uGridCenter: [eye[0], eye[2]], uIce: sea.ice.map, uIceAt: sea.ice.at, uIceTop: under ? -.9 * D.ice.thickness : sea.ice.top, uSnow: sea.ice.snow, uIceThick: D.ice.thickness, uPieces: ice.shapes ? ice.reach : 0}); gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(-3, -40); draw(sea.grid); gl.disable(gl.POLYGON_OFFSET_FILL); }
  gl.enable(gl.BLEND); gl.depthMask(false);
  if (!under) { gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); plans(VP, true); }
  if (view === 'area' && !under) { gl.disable(gl.DEPTH_TEST); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); lines(VP, .8); gl.enable(gl.DEPTH_TEST); } // over the water, so that they stay visible
  if (under) {
    const c = D.current || [0, 0]; gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); use(P.snow, {uVP: VP, uDrift: [c[1] * now, 0, -c[0] * now]}); draw(flecks);
    gl.disable(gl.DEPTH_TEST); gl.disable(gl.BLEND); into(T.volume); use(P.volume, {uDepth: T.solid.depth, uInv: Inv}); fullscreen(); gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE); into(T.final); use(copyProgram, {uScene: T.volume.colors[0]}); fullscreen();
  }
  if (sky.night) lights.drawFlares(VP, Inv, eye, pixel, T.solid.depth, hide);
  gl.disable(gl.BLEND); gl.depthMask(true); gl.disable(gl.DEPTH_TEST);
  // Glare, exposure and display
  into(T.b1); use(P.shrink, {uScene: T.final.colors[0], uStep: [1 / T.final.w, 1 / T.final.h]}); fullscreen(); into(T.c1); use(P.shrink, {uScene: T.b1.colors[0], uStep: [1 / T.b1.w, 1 / T.b1.h]}); fullscreen();
  for (const [a, b] of [[T.b1, T.b2], [T.c1, T.c2]]) { into(b); use(P.blur, {uScene: a.colors[0], uStep: [1 / a.w, 0]}); fullscreen(); into(a); use(P.blur, {uScene: b.colors[0], uStep: [0, 1 / a.h]}); fullscreen(); }
  into(meter); use(P.meter, {uScene: T.b1.colors[0], uRange: sky.night ? [1.5e-3 / sky.lux, 40 / sky.lux] : [1e-5, 4]}); fullscreen(); mipmap(meter.colors[0]); levels.reverse(); into(levels[0]); use(P.adapt, {uMeter: meter.colors[0], uOld: levels[1].colors[0], uMix: jumped ? 1 : 1 - Math.exp(-dt * 1.6)}); fullscreen();
  into(null); use(P.post, {uScene: T.final.colors[0], uBloom: T.b1.colors[0], uWide: T.c1.colors[0], uLevel: levels[0].colors[0], uShow: show, ...lens(under ? -eye[1] : 0)}); fullscreen();
  instruments.labels(VP); jumped = false; if (sky.ready) drawn++; return true;
}
const copyProgram = program(QUAD_VS, HEAD + 'in vec2 uv; out vec4 o; uniform sampler2D uScene; void main() { vec2 e = 1. / vec2(textureSize(uScene, 0)); vec2 q = (floor(uv / e) + .5) * e; o = (texture(uScene, q + e * vec2(1.5, 1.5)) + texture(uScene, q + e * vec2(-.5, 1.5)) + texture(uScene, q + e * vec2(1.5, -.5)) + texture(uScene, q + e * vec2(-.5, -.5))) * .25; }');
function project(VP, p) { const c = M4.apply(VP, p); return c[3] > .05 ? [.5 + .5 * c[0] / c[3], .5 - .5 * c[1] / c[3], c[3]] : null; }

function tick(ms) {
  const dt = Math.min(.1, (ms - last) / 1000 || .016); last = ms; if (playing && !live && sky.ready) now += dt * rate; if (live) now = D.t !== undefined ? D.t + (performance.now() - D.at) / 1000 : now; if (!live && now > D.duration) { now = D.duration ? 0 : now; jumped = jumped || !!D.duration; }
  for (const v of V) if (v.state && playing) for (const m of v.moving) if (!m.turn) m.angle += clamp((v.state.command[m.command] || 0) * m.rate * dt, -1.1, 1.1);
  render(dt); if (ms - shown > 100) { shown = ms; instruments.update(); }
  slow = slow * .96 + dt * .04; if (slow > .05 && quality > .5 && ms > 9000 && sky.ready && document.visibilityState === 'visible' && !tick.fixed) { quality *= .82; slow = .02; } requestAnimationFrame(tick);
}

// ---------------------------------------------------------------- control
function choose(i) {
  selected = i; const v = V[i]; if (!v) return; const L = v.size[0]; camera.dist = v.kind === 'rov' ? Math.max(1.7, 2.8 * L) : v.kind === 'auv' ? 2.1 * L + .3 : v.kind === 'plane' ? 6 : v.kind === 'drone' ? 2.6 : v.kind === 'snake' ? 1.7 * L : v.high ? 1.5 * Math.max(L, v.high) : L < 10 ? 3.0 * L : 2.1 * L; camera.el = v.high ? .10 : v.surface ? .20 : .18; const yaw = stateOf(v, now).euler[2]; camera.yaw = yaw; camera.az = yaw + (v.surface ? .72 : .62); jumped = true; const w = D.view || {}, c = (w.focus ? v.name === w.focus : !i) && w.camera; camera.fov = c ? c.fov : undefined; if (c) { const far = c.distance ?? camera.dist * Math.cos(camera.el), high = c.height ?? camera.dist * Math.sin(camera.el); camera.dist = Math.hypot(far, high); camera.el = Math.atan2(high, far); if (c.angle !== undefined) camera.az = yaw + Math.PI + c.angle * Math.PI / 180; } if (view === 'area' || view === 'free') setView('follow'); instruments.select();
}
function setView(name) { const before = view; view = name; if (name === 'area') { camera.dist = area.r * 2.6; camera.el = .5; } else if (name === 'follow' && before !== 'follow') choose(selected); jumped = true; instruments.select(); }
const zoom = f => { camera.dist = clamp(camera.dist * f, .5, 4000); };
canvas.onpointerdown = e => { canvas.setPointerCapture(e.pointerId); pointers.set(e.pointerId, [e.clientX, e.clientY]); if (view === 'onboard') setView('follow'); };
canvas.onpointermove = e => { const a = pointers.get(e.pointerId); if (!a) return; const dx = e.clientX - a[0], dy = e.clientY - a[1]; if (pointers.size === 2) { const o = [...pointers.entries()].find(q => q[0] !== e.pointerId)[1]; zoom(Math.hypot(a[0] - o[0], a[1] - o[1]) / Math.max(Math.hypot(e.clientX - o[0], e.clientY - o[1]), 1)); } else { camera.az -= dx * .006; camera.el = clamp(camera.el + dy * .006, -1.45, 1.5); } pointers.set(e.pointerId, [e.clientX, e.clientY]); };
canvas.onpointerup = canvas.onpointercancel = e => pointers.delete(e.pointerId);
canvas.addEventListener('wheel', e => { e.preventDefault(); zoom(Math.exp(e.deltaY * .0011)); }, {passive: false});
const play = () => { playing = !playing; instruments.select(); };
addEventListener('keydown', e => { if (/INPUT|SELECT|TEXTAREA/.test(e.target.tagName)) return; if (e.code === 'Space') { e.preventDefault(); play(); } if (e.key === 'h') document.body.classList.toggle('bare'); if ('123'.includes(e.key)) setView(['follow', 'onboard', 'area'][+e.key - 1]); if (e.key === 'n' && V.length) choose((selected + 1) % V.length); });
window.oceantwin = {
  get ready() { return sky.ready && drawn > 2; }, camera, sunlight,
  async finish() { while (!sky.fine) { sky.work(8); await new Promise(requestAnimationFrame); } jumped = true; }, // for pictures: the sky without grain
  set(o) {
    if ('time' in o) { jumped = jumped || Math.abs(o.time - now) > .6; now = o.time; } if ('vehicle' in o) choose(V.findIndex(v => v.name === o.vehicle)); if ('view' in o) setView(o.view); if ('playing' in o) playing = o.playing; if ('marks' in o) marks = o.marks; if ('bias' in o) bias = o.bias; if ('visibility' in o) visibility = o.visibility;
    if ('quality' in o) { quality = o.quality; tick.fixed = true; } if (['sun', 'from', 'clouds', 'haze', 'seed', 'moon'].some(k => k in o)) { Object.assign(sunlight, {height: o.sun ?? sunlight.height, from: o.from ?? sunlight.from, cover: o.clouds ?? sunlight.cover, haze: o.haze ?? sunlight.haze, seed: o.seed ?? sunlight.seed, moon: o.moon ?? sunlight.moon}); makeSky(); }
    Object.assign(camera, o.camera || {}); instruments.select();
  },
  stats: () => ({now: D && now, view, quality: +quality.toFixed(2), ms: Math.round(slow * 1000), under: shared.uUnder, foam: D && sea.squares && sea.squares[0].center ? sea.measure() : null, size: [canvas.width, canvas.height], error: gl.getError(), gpu: (e => e && gl.getParameter(e.UNMASKED_RENDERER_WEBGL))(gl.getExtension('WEBGL_debug_renderer_info'))})
};
