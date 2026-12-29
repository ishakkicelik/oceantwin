// Sky: scattering in the atmosphere (Rayleigh, Mie, ozone) and volumetric clouds. Drawn once for every
// position of the sun. World axes: x east, y up, z south.
// With the sun below the horizon the full moon stands opposite to it and gives the light: the same air, but 14 magnitudes weaker.
// The twilight of the sun, the light of the stars and that of the air itself come on top.
'use strict';
// The first picture of the sky is ready soon. The next rounds move the points of the clouds and take the mean, which removes the grain.
const SKY = (gl.getParameter(gl.MAX_TEXTURE_SIZE) < 8192 || navigator.maxTouchPoints > 1 && Math.min(screen.width, screen.height) < 800) ? {W: 4096, H: 1024, tiles: [16, 4], rounds: 4} : {W: 6144, H: 1536, tiles: [24, 6], rounds: 8};
const NOISE_FS = HEAD + `in vec2 uv; out vec4 o; uniform float uSlice; uniform float uSize;
uvec3 mix3(uvec3 v) { v = v * 1664525u + 1013904223u; v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y; v ^= v >> 16u; v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y; return v; }
vec3 rnd(ivec3 c, int period, uint seed) { c = ((c % period) + period) % period; return vec3(mix3(uvec3(c) + seed * 977u) & 0xffffffu) / 16777215.; }
float worley(vec3 p, int n, uint seed) { p *= float(n); ivec3 i = ivec3(floor(p)); vec3 f = fract(p); float d = 1e9;
  for (int x = -1; x < 2; x++) for (int y = -1; y < 2; y++) for (int z = -1; z < 2; z++) { ivec3 c = ivec3(x, y, z); vec3 r = vec3(c) + rnd(i + c, n, seed) - f; d = min(d, dot(r, r)); }
  return 1. - clamp(sqrt(d), 0., 1.); }
float perlin(vec3 p, int n, uint seed) { p *= float(n); ivec3 i = ivec3(floor(p)); vec3 f = fract(p), w = f * f * f * (f * (f * 6. - 15.) + 10.); float s = 0.;
  for (int k = 0; k < 8; k++) { ivec3 c = ivec3(k & 1, k >> 1 & 1, k >> 2 & 1); vec3 g = normalize(rnd(i + c, n, seed) * 2. - 1.), v = mix(1. - w, w, vec3(c)); s += v.x * v.y * v.z * dot(g, f - vec3(c)); }
  return s; }
void main() { vec3 p = vec3(uv, (uSlice + .5) / uSize); float s = 0., a = 1.; int n = 4;
  for (int i = 0; i < 5; i++) { s += a * perlin(p, n, uint(i)); n *= 2; a *= .5; }
  vec3 w = vec3(worley(p, 4, 9u), worley(p, 8, 10u), worley(p, 16, 11u)); float f = dot(w, vec3(.625, .25, .125));
  float pw = clamp(.5 + .62 * s, 0., 1.); pw = clamp(f + (pw - 0.) * (1. - f) - .12, 0., 1.);
  o = vec4(pw, dot(vec3(w.yz, worley(p, 24, 12u)), vec3(.625, .25, .125)), clamp(.5 + .7 * s, 0., 1.), 1.); }`;
const ATMOSPHERE = `
const float PI = 3.14159265, RE = 6360e3, RT = 6460e3;
const vec3 RAY = vec3(5.802, 13.558, 33.1) * 1e-6, OZONE = vec3(.65, 1.881, .085) * 1e-6;
uniform vec3 uSun, uLow; uniform float uHaze, uPower, uLowPower; // uHaze: aerosol relative to very clear air. At night uSun is the moon and uLow the sun below the horizon
vec2 densities(float h) { return exp(-max(h, 0.) / vec2(8000., 1200.)); }
vec3 extinction(float h) { vec2 d = densities(h); return RAY * d.x + 4.44e-6 * uHaze * d.y + OZONE * max(0., 1. - abs(h - 25e3) / 15e3); }
float leave(vec3 p, vec3 d, float R) { float b = dot(p, d), c = dot(p, p) - R * R, q = b * b - c; return q < 0. ? -1. : -b + sqrt(q); }
vec3 toLight(vec3 p, vec3 uSun) { // transmission of the direct light
  float b = dot(p, uSun), c = dot(p, p) - RE * RE, q = b * b - c; if (b < 0. && q > 0. && c > 0. && -b - sqrt(q) > 0.) return vec3(0.);
  float s = leave(p, uSun, RT), a = 0.; vec3 T = vec3(0.); for (int i = 0; i < 10; i++) { float x = (float(i) + .5) / 10.; float t = s * x * x, dt = s * 2. * x / 10.; T += extinction(length(p + uSun * t) - RE) * dt; } return exp(-T); }
vec3 toSun(vec3 p) { return uPower * toLight(p, uSun); }
// The sun below the horizon: its light has a long way through the ozone, which takes the red. The red of a screen is near 610 nm, where ozone is
// four times as strong as at 680 nm. With these numbers the sky after sunset becomes blue and not purple
const vec3 RAY_LOW = vec3(8.96, 13.558, 27.) * 1e-6, OZONE_LOW = vec3(2.6, 1.881, .2) * 1e-6;
vec3 toLow(vec3 p) { float b = dot(p, uLow), c = dot(p, p) - RE * RE, q = b * b - c; if (b < 0. && q > 0. && c > 0. && -b - sqrt(q) > 0.) return vec3(0.); float s = leave(p, uLow, RT); vec3 T = vec3(0.);
  for (int i = 0; i < 32; i++) { float h = length(p + uLow * s * (float(i) + .5) / 32.) - RE; vec2 d = densities(h); T += (RAY_LOW * d.x + 4.44e-6 * uHaze * d.y + OZONE_LOW * max(0., 1. - abs(h - 25e3) / 15e3)) * s / 32.; } return uLowPower * exp(-T); }
float mie(float c, float g) { return 3. / (8. * PI) * (1. - g * g) * (1. + c * c) / ((2. + g * g) * pow(1. + g * g - 2. * g * c, 1.5)); }
vec3 air(vec3 d, float far, vec3 around, out vec3 T) { // light scattered into the ray. around: mean radiance of the sky, for the later scatterings
  vec3 p = vec3(0., RE + 10., 0.), L = vec3(0.); T = vec3(1.); float s = min(far, leave(p, d, RT)), c = dot(d, uSun), c2 = dot(d, uLow);
  float ground = d.y < 0. ? -1. : 0.; const int N = 40;
  for (int i = 0; i < N; i++) { float x0 = float(i) / float(N), x1 = float(i + 1) / float(N), t0 = s * x0 * x0, t1 = s * x1 * x1, dt = t1 - t0; vec3 q = p + d * .5 * (t0 + t1); float h = length(q) - RE; vec2 n = densities(h); vec3 e = extinction(h), S = toSun(q);
    vec3 ray = RAY * n.x; float m = 3.996e-6 * uHaze * n.y; vec3 in_ = S * (ray * .75 / (4. * PI) * (1. + c * c) + m * mie(c, .78)) + (ray + m) * around; if (uLowPower > 0.) in_ += toLow(q) * (RAY_LOW * n.x * .75 / (4. * PI) * (1. + c2 * c2) + m * mie(c2, .78)); vec3 step_ = exp(-e * dt); L += T * in_ * (1. - step_) / e; T *= step_; }
  return L; }`;
// First pass: mean radiance of the sky from single scattering. It feeds the later scatterings.
const MEAN_FS = HEAD + `in vec2 uv; out vec4 o;` + ATMOSPHERE + `
void main() { float a = uv.x * 2. * PI, y = uv.y; vec3 T, d = vec3(sqrt(1. - y * y) * cos(a), y, sqrt(1. - y * y) * sin(a)); o = vec4(air(d, 1e9, vec3(0.), T), 1.); }`;
const SKY_FS = HEAD + `in vec2 uv; out vec4 o; uniform sampler3D uNoise; uniform vec3 uAround; uniform float uCover, uSeed, uRound, uDim; uniform vec2 uShift;` + ATMOSPHERE + `
const float LOW = 700., HIGH = 2300.;
float cloud(vec3 p, bool fine) { float h = (length(p + vec3(0., RE, 0.)) - RE - LOW) / (HIGH - LOW); if (h < 0. || h > 1.) return 0.;
  vec3 q = p + vec3(uSeed * 5311., 0., uSeed * 3917.); float big = textureLod(uNoise, q / vec3(26000., 60000., 26000.) + .3, 0.).b, kind = textureLod(uNoise, q / 61000. + .7, 0.).b;
  float shape = textureLod(uNoise, q / vec3(5600., 4200., 5600.), 0.).r, cover = clamp(uCover + 1.5 * (big - .5) + .7 * (kind - .5), 0., 1.);
  float top = mix(.35, 1., clamp(cover * 1.3 - .1 + .3 * (kind - .5), 0., 1.)); float profile = smoothstep(0., .09, h) * (1. - smoothstep(.45 * top, top, h));
  float n = clamp((shape - (1. - cover * .78)) / (.78 * cover + .001), 0., 1.) * profile; if (n <= 0.) return 0.;
  if (fine) { float e = textureLod(uNoise, q / 900. + .2 * shape, 0.).g; e = mix(e, 1. - e, clamp(h * 4., 0., 1.)); n = clamp((n - .34 * e * (1. - .5 * n)) / (1. - .34 * e), 0., 1.); }
  return n * .055; }
vec3 clouds(vec3 d, vec3 back, inout float open) { if (d.y < .004) return back; vec3 o0 = vec3(0., RE, 0.); float a = leave(o0, d, RE + LOW), b = min(leave(o0, d, RE + HIGH), a + 9000.); if (a > 75e3) return back;
  float n = mix(90., 60., d.y), dt = (b - a) / n, j = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(.06711056, .00583715))) + uRound * .61803399), T = 1., c = dot(d, uSun), where = 0., wsum = 0.; vec3 L = vec3(0.), S = toSun(vec3(0., RE + 1500., 0.));
  float phase = mix(mie(c, .8), mie(c, -.25), .35) * 1.1 + .35 / (4. * PI), soft = 1. / (4. * PI);
  for (float i = 0.; i < n; i++) { float t = a + (i + j) * dt; vec3 p = d * t; float r = cloud(p, true); if (r <= 0.) continue; float s = 0., l = 60.; vec3 q = p; for (int k = 0; k < 6; k++) { q += uSun * l; s += cloud(q, k < 3) * l; l *= 1.55; }
    float h = clamp((length(p + o0) - RE - LOW) / (HIGH - LOW), 0., 1.); vec3 E = S * (phase * exp(-s) + soft * 1.25 * exp(-.22 * s) + soft * .7 * exp(-.05 * s)) * (1. - .55 * exp(-r * 260. * (1. - .4 * c))) * 1.35 + uAround * (.42 + .75 * h);
    float e = exp(-r * dt); L += T * (1. - e) * E; where += t * T * (1. - e); wsum += T * (1. - e); T *= e; if (T < .01) break; }
  if (wsum < 1e-4) return back; vec3 Ta; vec3 near = air(d, where / wsum, uAround, Ta); vec3 col = L * Ta + near * (1. - T); open *= T; return back * T + col; }
void main() { vec2 at = uv + uShift; at.y = clamp(at.y, 0., 1.); float a = (at.x - .5) * 2. * PI, e = at.y * at.y * .5 * PI; vec3 d = vec3(cos(e) * sin(a), sin(e), -cos(e) * cos(a)), T; vec3 c = air(d, 1e9, uAround, T); float open = dot(T, vec3(.333));
  // Stars that are too weak to be seen alone, the light of the air and a band like the Milky Way. uDim: brightness in the zenith, 0 by day
  if (uDim > 0.) { float b = dot(d, normalize(vec3(.62, .35, -.70))), w = textureLod(uNoise, d * .9, 0.).b, v = textureLod(uNoise, d * 2.7 + .4, 0.).g; c += uDim * T * vec3(.92, 1., 1.02) * (1. + 1.2 * exp(-8. * d.y) + 2.6 * exp(-b * b / .035) * smoothstep(.25, .85, w) * (.35 + v)); }
  // Thin high clouds of ice
  if (d.y > .02) { vec2 q = d.xz / (d.y + .06) * .42 + uSeed; float w = textureLod(uNoise, vec3(q * .21, .4), 0.).b, s = textureLod(uNoise, vec3(q.x * .5 + w * .9, q.y * 1.7 + w * .5, .7), 0.).b, k = smoothstep(.42, .95, w * .75 + s * .5) * .32 * smoothstep(.02, .25, d.y); c = mix(c, toSun(vec3(0., RE + 9000., 0.)) * (.10 + .5 * mie(dot(d, uSun), .7)) + uAround * .5, k); open *= 1. - .6 * k; }
  c = max(clouds(d, c, open), 0.); o = vec4(c, open); }`;
// Cube with mip maps for reflections and for the ambient light. Below the horizon: the sea from far.
const ENV_FS = HEAD + `in vec2 uv; out vec4 o; uniform sampler2D uSkyMap; uniform vec3 uGround; uniform int uFace;
void main() { vec2 q = uv * 2. - 1.; vec3 d = normalize(uFace == 0 ? vec3(1., -q.y, -q.x) : uFace == 1 ? vec3(-1., -q.y, q.x) : uFace == 2 ? vec3(q.x, 1., q.y) : uFace == 3 ? vec3(q.x, -1., -q.y) : uFace == 4 ? vec3(q.x, -q.y, 1.) : vec3(-q.x, -q.y, -1.)); float e = asin(d.y); vec3 c = textureLod(uSkyMap, vec2(atan(d.x, -d.z) / 6.2831853 + .5, sqrt(max(abs(e), .0005) / 1.5707963)), 0.).rgb; o = vec4(e >= 0. ? c : mix(c * .75, uGround, smoothstep(0., .5, -e)), 1.); }`;

const sky = {
  noise: null, around: [0, 0, 0], sunLight: [1, 1, 1], ready: false, fine: false, round: 0, todo: [],
  P: {noise: program(QUAD_VS, NOISE_FS), mean: program(QUAD_VS, MEAN_FS), sky: program(QUAD_VS, SKY_FS), env: program(QUAD_VS, ENV_FS)},
  map: target(SKY.W, SKY.H, [texture(SKY.W, SKY.H, 'rgba16f', {wrapS: 'repeat', wrapT: 'clamp'})]),
  env: (() => { // the sky on a cube, so that no direction has a seam
    const t = gl.createTexture(), n = 256; gl.activeTexture(gl.TEXTURE15); gl.bindTexture(gl.TEXTURE_CUBE_MAP, t); gl.texStorage2D(gl.TEXTURE_CUBE_MAP, 9, gl.RGBA16F, n, n);
    gl.texParameteri(gl.TEXTURE_CUBE_MAP, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR); gl.texParameteri(gl.TEXTURE_CUBE_MAP, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    return {t, faces: [0, 1, 2, 3, 4, 5].map(i => { const f = gl.createFramebuffer(); gl.bindFramebuffer(gl.FRAMEBUFFER, f); gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_CUBE_MAP_POSITIVE_X + i, t, 0); return {f, w: n, h: n}; })};
  })(),
  small: target(16, 16, [texture(16, 16, 'rgba32f', {filter: 'nearest'})]),

  makeNoise() {
    const n = 64, t = gl.createTexture(), f = gl.createFramebuffer();
    gl.activeTexture(gl.TEXTURE15);
    gl.bindTexture(gl.TEXTURE_3D, t);
    gl.texImage3D(gl.TEXTURE_3D, 0, gl.RGBA8, n, n, n, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    for (const p of [gl.TEXTURE_MIN_FILTER, gl.TEXTURE_MAG_FILTER]) gl.texParameteri(gl.TEXTURE_3D, p, gl.LINEAR);
    for (const p of [gl.TEXTURE_WRAP_S, gl.TEXTURE_WRAP_T, gl.TEXTURE_WRAP_R]) gl.texParameteri(gl.TEXTURE_3D, p, gl.REPEAT);
    gl.bindFramebuffer(gl.FRAMEBUFFER, f);
    gl.viewport(0, 0, n, n);
    use(this.P.noise, {uSize: n});
    for (let z = 0; z < n; z++) { gl.framebufferTextureLayer(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, t, 0, z); set('uSlice', z); fullscreen(); }
    gl.deleteFramebuffer(f);
    this.noise = t;
  },

  // Light of the twilight on a level surface in lux for the height of the sun in degrees, from the usual values at sunset and at the
  // ends of the civil, nautical and astronomical twilight. Only the scale of the picture depends on it.
  twilight(h) { const T = [[0, 700], [-.83, 400], [-6, 3.4], [-12, .008], [-18, .0006]]; let i = 0; while (i + 2 < T.length && h < T[i + 1][0]) i++; const f = clamp((h - T[i][0]) / (T[i + 1][0] - T[i][0]), 0, 1); return T[i][1] * Math.pow(T[i + 1][1] / T[i][1], f); },

  // elevation and azimuth of the sun in rad (azimuth clockwise from north), cloud cover 0 to 1, moon: its light, 1 for the full moon
  start(elevation, azimuth, cover, haze, seed, moon = 1) {
    const night = elevation < 0, SUN_LUX = 127500, h = elevation * 180 / Math.PI, low = [Math.cos(elevation) * Math.sin(azimuth), Math.sin(elevation), -Math.cos(elevation) * Math.cos(azimuth)];
    // One unit of light is so many lux. By day it is the sun above the air. At night it is smaller, because the numbers of the pictures have few digits.
    const lux = night ? clamp(50 * (this.twilight(h) + .26 * moon * Math.max(0, -Math.sin(elevation)) + .0008), .5, SUN_LUX) : SUN_LUX;
    if (night) { elevation = -elevation; azimuth += Math.PI; } // the full moon is opposite to the sun
    const power = night ? SUN_LUX / lux * moon * Math.pow(10, -.4 * 14) : 1; // magnitudes -26.74 and -12.74
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
    if (!this.noise) this.makeNoise();
    const sun = [Math.cos(elevation) * Math.sin(azimuth), Math.sin(elevation), -Math.cos(elevation) * Math.cos(azimuth)];
    this.settings = {uSun: sun, uLow: low, uPower: power, uLowPower: night && h > -18.5 ? SUN_LUX / lux : 0, uDim: night ? 2.2e-4 / lux : 0, uHaze: haze, uCover: cover, uSeed: seed, uNoise: this.noise};
    into(this.small);
    use(this.P.mean, this.settings);
    fullscreen();
    const p = new Float32Array(1024), m = [0, 0, 0];
    gl.readPixels(0, 0, 16, 16, gl.RGBA, gl.FLOAT, p);
    for (let i = 0; i < 256; i++) for (let k = 0; k < 3; k++) m[k] += p[4 * i + k] / 256;
    // Half of the sphere is sky, the other half is dark water. The series of further scatterings adds about 60 %.
    this.around = mulS(m, .56 * 1.6);
    this.settings.uAround = this.around;
    // Direct sunlight at the sea, from the same extinction (simple slant path).
    const mu = Math.max(Math.sin(elevation), 0), mass = 1 / (mu + .15 * Math.pow(Math.max(93.885 - Math.acos(mu) * 57.2958, .5), -1.253));
    const tau = [5.802, 13.558, 33.1].map((r, i) => r * 1e-6 * 8000 + 4.44e-6 * haze * 1200 + [.65, 1.881, .085][i] * 1e-6 * 15000);
    this.sunLight = tau.map(x => power * Math.exp(-x * mass));
    Object.assign(shared, {uSun: sun, uSunLight: this.sunLight, uAround: this.around, uNight: night ? 1 : 0, uLux: lux});
    Object.assign(this, {night, lux, moon: night ? moon : 0});
    this.round = 0;
    this.fill();
    this.ready = this.fine = false;
  },
  fill() {
    this.todo = [];
    for (let j = 0; j < SKY.tiles[1]; j++) for (let i = 0; i < SKY.tiles[0]; i++) this.todo.push([i, j]);
  },

  // Draw some tiles. The clouds are heavy, and a browser stops programs that block the graphics card.
  work(count) {
    if (this.fine || !count) return this.ready;
    const [nx, ny] = SKY.tiles, w = SKY.W / nx, h = SKY.H / ny;
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
    into(this.map);
    const k = this.round, part = (i, b) => { let f = 1, r = 0; for (; i; i = Math.floor(i / b)) { f /= b; r += f * (i % b); } return r - .5; };
    use(this.P.sky, {...this.settings, uRound: k, uShift: k ? [part(k, 2) / SKY.W, part(k, 3) / SKY.H] : [0, 0]});
    if (k) { gl.enable(gl.BLEND); gl.blendColor(0, 0, 0, 1 / (k + 1)); gl.blendFunc(gl.CONSTANT_ALPHA, gl.ONE_MINUS_CONSTANT_ALPHA); }
    gl.enable(gl.SCISSOR_TEST);
    for (const [i, j] of this.todo.splice(0, count)) { gl.scissor(i * w, j * h, w, h); fullscreen(); }
    gl.disable(gl.SCISSOR_TEST);
    gl.disable(gl.BLEND);
    if (this.todo.length) return this.ready;
    this.round++;
    this.fine = this.round >= SKY.rounds;
    if (!this.fine) this.fill();
    if (this.ready && !this.fine) return true;
    this.env.faces.forEach((face, i) => { into(face); use(this.P.env, {uSkyMap: this.map.colors[0], uGround: mulS(this.around, .16), uFace: i}); fullscreen(); });
    gl.activeTexture(gl.TEXTURE15);
    gl.bindTexture(gl.TEXTURE_CUBE_MAP, this.env.t);
    gl.generateMipmap(gl.TEXTURE_CUBE_MAP);
    Object.assign(shared, {uSkyMap: this.map.colors[0], uEnv: this.env.t});
    return this.ready = true;
  }
};
