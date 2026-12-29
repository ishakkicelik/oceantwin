// The sea surface. The large waves are the components of the simulation. The waves that are shorter than
// these come from the wind spectrum of Elfouhaily et al. (1997) by a fast Fourier transform. Foam appears
// where the simulated waves break, and its area follows Monahan and O'Muircheartaigh (1980).
'use strict';
const GRAVITY = 9.81, K_M = 370;

// Everything that a shader needs to know about water and light.
const OPTICS = `
uniform vec3 uEye, uSun, uSunLight, uAround; uniform float uTime, uUnder, uWind;
uniform vec3 uVeil; // the part of the daylight that gets through the ice
uniform vec3 uAbsorb, uScatter, uBack; // absorption, scattering and backscattering of the water in 1/m
uniform sampler2D uSkyMap; uniform samplerCube uEnv;
const float PI = 3.14159265;
const vec3 SUN = vec3(1.); // irradiance of the sun above the air
vec3 skyAt(vec3 d) { d = normalize(vec3(d.x, max(d.y, .0005), d.z)); return textureLod(uSkyMap, vec2(atan(d.x, -d.z) / (2. * PI) + .5, sqrt(asin(d.y) / (.5 * PI))), 0.).rgb; }
vec3 env(vec3 d, float lod) { return textureLod(uEnv, d, lod).rgb; }
vec3 daylight() { return uSunLight * max(uSun.y, 0.) + env(vec3(0., 1., 0.), 8.) * PI; } // on a horizontal area
// Loss of the daylight with the depth, Kirk (1984), equations 9 and 11b.
vec3 attenuation() { float mu = mix(.856, sqrt(1. - (1. - uSun.y * uSun.y) / 1.796), .6); return sqrt(uAbsorb * uAbsorb + (.425 * mu - .190) * uAbsorb * uScatter) / mu; }
vec3 reflectance() { return .33 * uBack / (uAbsorb + uBack); }
vec3 lightAt(float depth) { return uVeil * daylight() * .95 * exp(-attenuation() * max(depth, 0.)); }
// Radiance of the water without anything in it, for a view along d at a depth.
vec3 waterGlow(vec3 d, float depth) {
  vec3 w = uScatter / (uAbsorb + uScatter); float up = .5 + .5 * d.y, c = dot(d, normalize(vec3(uSun.x * .75, max(uSun.y, .2), uSun.z * .75)));
  float shape = mix(.045, .55, pow(up, 3.2)) + .30 * pow(max(c, 0.), 12.) + .10 * pow(max(c, 0.), 3.);
  return lightAt(max(depth - 5. * d.y, 0.)) * w * shape / PI * 1.6;
}
vec3 throughWater(vec3 color, vec3 p) {
  vec3 v = p - uEye; float s = length(v); vec3 T = exp(-(uAbsorb + .75 * uScatter) * s);
  return color * T + waterGlow(v / s, -uEye.y) * (1. - T);
}
vec3 throughAir(vec3 color, vec3 p) { // sea haze
  vec3 v = p - uEye; float s = length(v), a = 1. - exp(-s / 21000.); vec3 d = v / s; return mix(color, .5 * (env(vec3(d.x, .10, d.z), 4.6) + env(vec3(d.x, .05, d.z), 5.4)), a);
}
float hash(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
float noise(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3. - 2. * f); return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + 1.), f.x), f.y); }
float fbm(vec2 p) { float s = 0., a = .5; for (int i = 0; i < 5; i++) { s += a * noise(p); p = mat2(1.6, 1.2, -1.2, 1.6) * p + 3.7; a *= .5; } return s; }
${LAMPS}`;

// ---------------------------------------------------------------- waves of the simulation on squares around the camera
// Local wave height near the coast: the map of the simulation, see coastal.py
const CALM = `uniform sampler2D uCalm; uniform vec4 uCalmAt;
float sheltered(vec2 p) { if (uCalmAt.w < .5) return 1.; vec2 n = vec2(textureSize(uCalm, 0)), g = vec2(p.x - uCalmAt.y, -p.y - uCalmAt.x) / uCalmAt.z; return textureLod(uCalm, (clamp(g, vec2(0.), n - 1.) + .5) / n, 0.).r; }
`;
// Waves that turn in shallow water: the maps of the simulation, see refraction.py. uBend: for each wave its parts of the common
// maps, then the maps: phases, slopes to the north and to the east, heights. uBendSize: columns, rows, pixels of phases, of heights
const BEND = `uniform sampler2D uBend; uniform vec4 uBendAt, uBendSize;
vec4 bendMap(int m, vec2 g) { vec2 n = floor(g), f = g - n; ivec2 a = ivec2(n) + ivec2(0, uCount + m * int(uBendSize.y)), b = ivec2(1, 0);
  return mix(mix(texelFetch(uBend, a, 0), texelFetch(uBend, a + b.xy, 0), f.x), mix(texelFetch(uBend, a + b.yx, 0), texelFetch(uBend, a + b.xx, 0), f.x), f.y); }
`;
const CASCADE_FS = HEAD + CALM + `const float PI = 3.14159265; in vec2 uv; layout(location = 0) out vec4 shape; layout(location = 1) out vec4 slope;
uniform sampler2D uWaves; uniform int uCount, uHulls; uniform vec2 uCenter; uniform float uSize, uTexel, uTime; uniform vec4 uHull[24], uShip[8]; uniform vec4 uShipSize[8]; uniform int uShips;
${BEND}// Waves behind a ship after Michell (1898) for a parabolic hull, by the method of stationary phase.
// uShip: position, heading, speed. uShipSize: length, beam, draft, distance of the hulls of a catamaran from the middle.
void kelvin(vec2 p, inout float h, inout vec2 g) {
  for (int i = 0; i < uShips; i++) {
    vec2 f = vec2(sin(uShip[i].z), -cos(uShip[i].z)), r = p - uShip[i].xy; float U = uShip[i].w, L = uShipSize[i].x, B = uShipSize[i].y, Tq = uShipSize[i].z, yp = uShipSize[i].w; if (U < .3) continue;
    float K = 9.81 / (U * U), x = -dot(r, f), y = dot(r, vec2(-f.y, f.x)); if (x < .3 * L) continue; float a = abs(y) / x; if (a > .42) continue;
    float edge = 1. - smoothstep(.335, .39, a), q = sqrt(max(1. - 8. * a * a, .02)), fade = smoothstep(260., 180., x * K) * smoothstep(.3 * L, .6 * L, x);
    for (int s = 0; s < 2; s++) { float t = a < 1e-4 ? (s == 0 ? 0. : -1e3) : (-1. + (s == 0 ? q : -q)) / (4. * a); float c2 = 1. + t * t; if (c2 > 26.) continue; float c = sqrt(c2);
      // phase K (x cos + y sin) / cos^2 with the angle of the wave normal
      vec2 k = K * c2 * vec2(1. / c, t / c); float ph = k.x * x + k.y * abs(y) + (s == 0 ? .785 : -.785), e = .5 * K * c * L, m = K * c2 * Tq;
      float X = 2. * L * (e < .05 ? 1. / 3. : (sin(e) - e * cos(e)) / (e * e * e)), Z = Tq * (m < .05 ? 2. / 3. : 1. / m - (2. - exp(-m) * (m * m + 2. * m + 2.)) / (m * m * m)), A = 2. / PI * K * K * c2 * c2 * .5 * B * X * Z * (yp > 0. ? 2. * cos(k.y * yp) : 1.);
      float w = -A * sqrt(2. * PI / (K * c2 * c * q * x)) * edge * fade * smoothstep(2., 5., 6.2832 / length(k) / uTexel); w /= 1. + abs(w) * length(k) / .16; // steep waves would break
      h += w * sin(ph); vec2 b = w * cos(ph) * k; b.y *= sign(y); g += -f * b.x + vec2(-f.y, f.x) * b.y; }
  } }
void main() {
  vec2 p = uCenter + (uv - .5) * uSize; float north = -p.y, east = p.x; vec3 D = vec3(0.); vec2 g = vec2(0.); float J = 0., B = 0., calm = 1.;
  // Close to a hull the surface is exactly the linear sum that acts on the vehicle.
  for (int i = 0; i < uHulls; i++) calm *= smoothstep(1., 2.6, distance(p, uHull[i].xy) / uHull[i].z);
  vec4 f[6], fn[6], fe[6], fh[3]; int P = int(uBendSize.z), H = int(uBendSize.w); bool bent = uBendAt.w > .5; vec2 here = vec2(1.);
  if (bent) { vec2 q = vec2(east - uBendAt.y, north - uBendAt.x) / uBendAt.z, at = clamp(q, vec2(0.), uBendSize.xy - 1.001); here = step(vec2(0.), q) * step(q, uBendSize.xy - 1.);
    for (int m = 0; m < P; m++) { f[m] = bendMap(m, at); fn[m] = bendMap(P + m, at); fe[m] = bendMap(2 * P + m, at); } for (int m = 0; m < H; m++) fh[m] = bendMap(3 * P + m, at); }
  for (int i = 0; i < uCount; i++) {
    vec4 a = texelFetch(uWaves, ivec2(i, 0), 0), b = texelFetch(uWaves, ivec2(i, 1), 0); // amplitude, k, omega, phase; cos, sin
    float more = 0.; vec2 plane = a.y * b.xy;
    if (bent) { vec2 v = vec2(0.); float l = 0.; for (int m = 0; m < P; m++) { vec4 u = texelFetch(uBend, ivec2(m, i), 0); more += dot(u, f[m]); v += vec2(dot(u, fn[m]), dot(u, fe[m])); }
      for (int m = 0; m < H; m++) l += dot(texelFetch(uBend, ivec2(P + m, i), 0), fh[m]);
      v = plane + v * here.yx; v *= max(1., .2 * a.y / max(length(v), 1e-6)); a.x *= exp(l); a.y = length(v); b.xy = v / a.y; }
    float w = smoothstep(2.2, 5., 6.2831853 / a.y / uTexel) * a.x, q = mod(dot(plane, vec2(north, east)) + a.w, 6.2831853) + more - mod(a.z * uTime, 6.2831853);
    float s = sin(q), c = cos(q); D += vec3(-b.y * s, c, b.x * s) * w; g -= vec2(b.y, -b.x) * (a.y * w * s); J -= a.y * w * c; B += a.y * a.x * c;
  }
  float near = sheltered(p); D *= near; g *= near; J *= near; B *= near; kelvin(p, D.y, g); D.xz *= calm; shape = vec4(D, J); slope = vec4(g, calm, B); // B: steepness of the crest, it breaks above the limit
}`;

// ---------------------------------------------------------------- short waves by FFT
const TIME_FS = HEAD + `layout(location = 0) out vec4 a; layout(location = 1) out vec4 b; uniform sampler2D uH0; uniform float uTime, uTile; const int N = 256;
vec2 cm(vec2 x, vec2 y) { return vec2(x.x * y.x - x.y * y.y, x.x * y.y + x.y * y.x); }
void main() { ivec2 q = ivec2(gl_FragCoord.xy); vec2 n = vec2(q) - vec2(greaterThanEqual(q, ivec2(N / 2))) * float(N), k = 6.2831853 * n / uTile; float K = length(k); vec4 h0 = texelFetch(uH0, q, 0);
  if (K < 1e-6) { a = b = vec4(0.); return; } float w = sqrt(9.81 * K * (1. + K * K / 136900.)), p = mod(w * uTime, 6.2831853); vec2 e = vec2(cos(p), -sin(p)), h = cm(h0.xy, e) + cm(vec2(h0.z, -h0.w), vec2(e.x, -e.y));
  vec2 i = vec2(-h.y, h.x), dx = i * k.x / K, dz = i * k.y / K, sx = i * k.x, sz = i * k.y, J = -K * h, C = -K * K * h; // displacement, slope, compression, curvature
  a = vec4(h + vec2(-dx.y, dx.x), dz + vec2(-sx.y, sx.x)); b = vec4(sz + vec2(-J.y, J.x), C); }`;
const FFT_FS = HEAD + `layout(location = 0) out vec4 a; layout(location = 1) out vec4 b; uniform sampler2D uA, uB; uniform int uSpan, uAlong; const int N = 256;
void main() { ivec2 q = ivec2(gl_FragCoord.xy); int o = uAlong == 0 ? q.x : q.y, k = o % uSpan, i = (o / (2 * uSpan)) * uSpan + k; float s = o % (2 * uSpan) < uSpan ? 1. : -1., t = 3.14159265 * float(k) / float(uSpan); vec2 w = vec2(cos(t), sin(t)) * s;
  ivec2 p = q, r = q; if (uAlong == 0) { p.x = i; r.x = i + N / 2; } else { p.y = i; r.y = i + N / 2; } vec4 x = texelFetch(uA, r, 0), y = texelFetch(uB, r, 0);
  a = texelFetch(uA, p, 0) + vec4(x.x * w.x - x.y * w.y, x.x * w.y + x.y * w.x, x.z * w.x - x.w * w.y, x.z * w.y + x.w * w.x); b = texelFetch(uB, p, 0) + vec4(y.x * w.x - y.y * w.y, y.x * w.y + y.y * w.x, y.z * w.x - y.w * w.y, y.z * w.y + y.w * w.x); }`;
const UNPACK_FS = HEAD + `layout(location = 0) out vec4 shape; layout(location = 1) out vec4 slope; uniform sampler2D uA, uB;
void main() { ivec2 q = ivec2(gl_FragCoord.xy); vec4 a = texelFetch(uA, q, 0), b = texelFetch(uB, q, 0); shape = vec4(a.y, a.x, a.z, b.y); slope = vec4(a.w, b.x, a.w * a.w, b.x * b.x); }`;

// Sunlight below the waves: a grid of rays is refracted at the surface and lands on a plane at the depth
// uDeep. The light per area follows from how much the grid is stretched or folded there.
const RAYS_VS = HEAD + `layout(location = 0) in vec2 a; uniform sampler2D uN1, uN2; uniform float uDeep, uTile; out vec2 from; void main() { vec2 g = textureLod(uN1, a, 0.).xy + textureLod(uN2, a * 4., 1.6).xy; from = a * uTile; gl_Position = vec4((a + .25 * uDeep * g / uTile) * 2. - 1., 0., 1.); }`;
const RAYS_FS = HEAD + `in vec2 from; out vec4 o; uniform float uTexel; void main() { vec2 x = dFdx(from), y = dFdy(from); o = vec4(min(abs(x.x * y.y - x.y * y.x) / (uTexel * uTexel), 40.), 0., 0., 1.); }`;

// ---------------------------------------------------------------- foam
// Foam is born where the simulation lets the crest break, drifts with the water and fades.
const FOAM_FS = HEAD + `in vec2 uv; out vec4 o; uniform sampler2D uSlope, uOld; uniform vec2 uCenter, uOldCenter, uDrift; uniform float uSize, uLimit, uSoft, uStep, uFade;
void main() { vec2 p = uCenter + (uv - .5) * uSize, q = (p - uDrift * uStep - uOldCenter) / uSize + .5; float old = all(lessThan(abs(q - .5), vec2(.5))) ? texture(uOld, q).r : 0.;
  float born = smoothstep(uLimit, uLimit * (1. + uSoft), texture(uSlope, uv).w); o = vec4(max(old * exp(-uStep / uFade), born), 0., 0., 1.); }`;
const WASH_VS = HEAD + `layout(location = 0) in vec4 a; layout(location = 1) in vec4 b; uniform vec2 uCenter; uniform float uSize, uNow; out vec2 q; out float age, across, width, speed;
void main() { age = uNow - a.w; across = b.x; speed = b.w; width = b.z * (.42 + .16 * sqrt(max(age, 0.) * max(speed, .1) / b.z)); vec2 w = a.xz + vec2(a.y, b.y) * across * width; q = w; gl_Position = vec4((w - uCenter) / uSize * 2., 0., 1.); }`;
const WASH_FS = HEAD + `in vec2 q; in float age, across, width, speed; out vec4 o; void main() { if (age < 0. || age > 90.) discard; float e = abs(across), f = exp(-age / (5. * sqrt(width))) * (.30 + .45 * smoothstep(1., 12., width)) * smoothstep(.2, 1.4, speed);
  float core = pow(max(1. - e * e, 0.), 1.4), rim = smoothstep(.45, .85, e) * smoothstep(1., .9, e) * .35; o = vec4(0., clamp((core + rim) * f, 0., 1.), 0., 1.); }`;

const SURFACE = `
uniform sampler2D uS0, uS1, uS2, uG0, uG1, uG2, uF0, uF1, uF2, uT0, uT1, uT2, uN0, uN1, uN2; uniform vec4 uC0, uC1, uC2; // squares: center, size, lost slope variance
uniform vec3 uTiles;
float inside(vec2 p, vec4 c) { vec2 d = abs(p - c.xy) / c.z; return 1. - smoothstep(.40, .485, max(d.x, d.y)); }
vec4 layered(sampler2D a, sampler2D b, sampler2D c, vec2 p, vec4 rest) {
  vec4 v = mix(rest, texture(c, (p - uC2.xy) / uC2.z + .5), inside(p, uC2)); v = mix(v, texture(b, (p - uC1.xy) / uC1.z + .5), inside(p, uC1)); return mix(v, texture(a, (p - uC0.xy) / uC0.z + .5), inside(p, uC0)); }
`;
const WATER_VS = HEAD + OPTICS + SURFACE + CALM + `out float quiet; out vec3 floods; layout(location = 0) in vec2 a; uniform mat4 uVP; uniform vec2 uGridCenter; uniform sampler2D uTerrain; uniform vec4 uTerrainAt; uniform float uBed; out vec2 at; out vec3 world; out float height, bedHeight;
float ground(vec2 q) { if (uTerrainAt.w < .5) return -uBed; vec2 n = vec2(textureSize(uTerrain, 0)), g = vec2(q.x - uTerrainAt.y, -q.y - uTerrainAt.x) / uTerrainAt.z; return texture(uTerrain, (clamp(g, vec2(0.), n - 1.) + .5) / n).r; }
void main() { vec2 p = uGridCenter + a; float s = length(a), spacing = s * .028; vec4 w = layered(uS0, uS1, uS2, p, vec4(0.)); float calm = layered(uG0, uG1, uG2, p, vec4(0., 0., 1., 0.)).z; vec3 D = w.xyz;
  D += (textureLod(uT0, p / uTiles.x, log2(max(spacing * 256. / uTiles.x, 1.))).xyz + textureLod(uT1, p / uTiles.y, log2(max(spacing * 256. / uTiles.y, 1.))).xyz * smoothstep(9., 4., s)) * calm;
  quiet = sheltered(p); at = p; world = vec3(p.x + D.x, D.y, p.y + D.z); height = w.y; bedHeight = ground(world.xz); floods = uNight > .5 ? flooded(world) : vec3(0.); gl_Position = uVP * vec4(world, 1.); }`;

const LIT = `float lit(vec3 p) { vec4 a = uSun0 * vec4(p, 1.), b = uSun1 * vec4(p, 1.); vec3 q = a.xyz * .5 + .5, r = b.xyz * .5 + .5; if (all(lessThan(abs(a.xy), vec2(.97))) && q.z < 1.) return texture(uShadow0, vec3(q.xy, q.z - .0006)); if (all(lessThan(abs(b.xy), vec2(.97))) && r.z < 1.) return texture(uShadow1, vec3(r.xy, r.z - .0008)); return 1.; }`;
const CELLS = `float cells(vec2 p) { vec2 i = floor(p), f = fract(p); float a = 9., b = 9.; for (int x = -1; x < 2; x++) for (int y = -1; y < 2; y++) { vec2 c = vec2(x, y), r = c + vec2(hash(i + c), hash(i + c + 37.7)) - f; float d = dot(r, r); if (d < a) { b = a; a = d; } else b = min(b, d); } return sqrt(b) - sqrt(a); }`;
const WATER_FS = HEAD + OPTICS + SURFACE + `in vec2 at; in vec3 world, floods; in float height, quiet; out vec4 o;
uniform sampler2D uScene, uDepth, uMirror; uniform float uHs; uniform vec2 uView; in float bedHeight; uniform mat4 uInv; uniform float uMss; uniform sampler2DShadow uShadow0, uShadow1; uniform mat4 uSun0, uSun1;
vec3 soft(vec3 d, float lod) { // the small images of the cube have few points, so take the mean of five directions
  float s = exp2(lod) * .0045; vec3 a = normalize(cross(d, vec3(.31, .2, .93))), b = cross(d, a); lod = max(lod - 1.3, 0.); return .28 * env(d, lod) + .18 * (env(d + a * s, lod) + env(d - a * s, lod) + env(d + b * s, lod) + env(d - b * s, lod)); }
vec3 behind(vec2 q) { float z = texture(uDepth, q).r; vec4 p = uInv * vec4(vec3(q, z) * 2. - 1., 1.); return p.xyz / p.w; }
${LIT}
// Bubbles and lace of real foam: cells that open while the foam fades.
${CELLS}
float lace(vec2 p, float px) { vec2 w = p + .45 * vec2(fbm(p * 1.1), fbm(p * 1.1 + 9.)); float s = 1. - smoothstep(0., .42, cells(w * 1.9)), t = 1. - smoothstep(0., .40, cells(w * 5.3 + 5.)), u = 1. - smoothstep(0., .5, cells(w * 17. + 2.)), fine = 1. - smoothstep(.008, .04, px), mid = 1. - smoothstep(.03, .15, px);
  return clamp(.42 * s + .30 * mix(.38, t, mid) + .20 * mix(.38, u, fine) + .55 * (fbm(p * .9 + 3.) - .18), 0., 1.); }
void main() {
  vec3 V = uEye - world; float dist = length(V); V /= dist; vec2 q = gl_FragCoord.xy / uView; float px = max(length(dFdx(at)), length(dFdy(at)));
  vec4 G = layered(uG0, uG1, uG2, at, vec4(0., 0., 1., 0.)), a = texture(uN0, at / uTiles.x), b = texture(uN1, at / uTiles.y), c = texture(uN2, at / uTiles.z); vec2 torn = at + .55 * (vec2(fbm(at * 1.7), fbm(at * 1.7 + 31.)) - .47) + .16 * (vec2(noise(at * 9.), noise(at * 9. + 7.)) - .5); vec4 F4 = layered(uF0, uF1, uF2, torn, vec4(0.));
  vec2 g = G.xy + a.xy + b.xy + c.xy; vec2 foamIn = F4.rg;
  // Slopes that are smaller than a pixel make the water rough. Together the sum is that of Cox and Munk (1954).
  float in0 = inside(at, uC0), in1 = inside(at, uC1), in2 = inside(at, uC2), lost = mix(mix(mix(uMss, uC2.w, in2), uC1.w, in1), uC0.w, in0) * quiet * quiet;
  vec2 v2 = max(vec2(a.z - a.x * a.x + b.z - b.x * b.x + c.z - c.x * c.x, a.w - a.y * a.y + b.w - b.y * b.y + c.w - c.y * c.y), 0.) + .5 * lost; float var = .5 * (v2.x + v2.y) + 2e-5, sigma = sqrt(var);
  vec3 n = normalize(vec3(-g.x, 1., -g.y));
  if (uUnder > .5) { // from below: the sky is squeezed into a bright circle, around it the surface is a mirror
    vec3 m = -n, i = -V; float ci = max(dot(-i, m), 0.); vec3 t = refract(i, m, 1.333), mirror = waterGlow(normalize(vec3(i.x, -abs(i.y), i.z)), max(-uEye.y, 1.) + 2.) * 1.1, col;
    if (dot(t, t) < .01) col = mirror; else { float ct = max(dot(t, n), 0.), rs = (1.333 * ci - ct) / (1.333 * ci + ct), rp = (ci - 1.333 * ct) / (ci + 1.333 * ct), R = clamp(.5 * (rs * rs + rp * rp), 0., 1.); t.y = max(t.y, .01);
      vec3 s = env(t, 1.5) / 1.78 + uSunLight * .9 * pow(max(dot(normalize(t), uSun), 0.), 900.) * 60. + uSunLight * .5 * pow(max(dot(normalize(t), uSun), 0.), 40.); col = mix(s, mirror, R); }
    float f = clamp(foamIn.x + foamIn.y, 0., 1.); col = mix(col, lightAt(0.) / PI * .55, smoothstep(.25, .8, f) * .7); o = vec4(throughWater(col, world), 1.); return;
  }
  float nv = dot(n, V); if (nv < .03) { n = normalize(n + V * (.03 - nv)); nv = max(dot(n, V), .004); }
  // Mean Fresnel reflection of a rough sea, after Bruneton, Neyret and Holzschuch (2010).
  float R = .02 + .98 * pow(1. - nv, 5. * exp(-2.69 * sigma)) / (1. + 22.7 * pow(sigma, 1.5));
  vec3 r = reflect(-V, n); r.y = abs(r.y) + .6 * sigma * (1. - abs(r.y)) + .004; r = normalize(r); float lod = log2(1. + sigma * 330.); vec3 mirrored = lod < 2.2 ? mix(skyAt(r), soft(r, lod), smoothstep(.2, 2.2, lod)) : soft(r, lod);
  vec2 off = vec2(dot(n, normalize(cross(V, vec3(0., 1., 0.)))), n.y - 1.); vec4 mir = vec4(0.); vec2 mq = q + vec2(-off.x * .22, -abs(off.x) * .05) * clamp(60. / dist, .12, 1.); float spread = .004 + .10 * sigma; for (int k = -2; k <= 2; k++) mir += texture(uMirror, clamp(mq + vec2(0., float(k) * spread), .001, .999)) * .2; mir.rgb /= max(mir.a, .01); if (uNight > .5) mir.rgb = min(mir.rgb, vec3(5. / uLux)); mirrored = mix(mirrored, mir.rgb, mir.a); // the lamps themselves come with the glitter
  float shade = lit(world), nl = max(dot(n, uSun), 0.); vec3 h = normalize(V + uSun); // sun glitter
  vec2 z = vec2(h.x, h.z) / max(h.y, .02) + g; float P = exp(-.5 * dot(z * z, 1. / (vec2(var) + 2e-5))) / (2. * PI * (var + 2e-5)), Fh = .02 + .98 * pow(1. - max(dot(V, h), 0.), 5.); float mask = 1. / (1. + .5 * sigma / max(uSun.y, .02) + .5 * sigma / max(V.y, .02));
  vec3 glitter = uSunLight * shade * min(P * Fh * mask / (4. * max(nv, .08) * pow(max(h.y, .05), 4.)), 900.);
  vec3 lamps = floods; if (uNight > .5) for (int i = 0; i < uGlints; i++) { vec3 l, e = lampAt(i, world, l); if (l.y <= 0.) continue; h = normalize(V + l); z = vec2(h.x, h.z) / max(h.y, .02) + g; // the same for every lamp
    P = exp(-.5 * dot(z, z) / (var + 3e-4)) / (2. * PI * (var + 3e-4)); Fh = .02 + .98 * pow(1. - max(dot(V, h), 0.), 5.); mask = 1. / (1. + .5 * sigma / max(l.y, .02) + .5 * sigma / max(V.y, .02)); glitter += e * min(P * Fh * mask / (4. * max(nv, .08) * pow(max(h.y, .05), 4.)), 900.); if (i < uLights) lamps += e * l.y; }
  // Refraction: what lies below, dimmed by the water in between.
  vec2 bend = vec2(off.x, n.y - 1.) * .10 * clamp(9. / dist, .06, 1.), use = clamp(q + bend, .001, .999); vec3 p = behind(use); if (p.y > world.y + .02) { use = q; p = behind(q); }
  float len = p.y > world.y ? 0. : distance(p, world), deep = max(world.y - p.y, 0.); vec3 K = attenuation(), T = exp(-(uAbsorb + .35 * uScatter) * len), day = daylight() + lamps; vec3 Rw = reflectance();
  vec3 body = Rw * day * (.35 + .65 * shade) * .148 * (1. - exp(-2. * K * deep)); // water leaving radiance
  float thin = clamp(.5 + height * .6, 0., 1.6) * pow(max(dot(-V, uSun) * .5 + .5, 0.), 2.) * clamp(length(g) * 2.4, 0., 1.); body += Rw * uSunLight * thin * .55 * shade; // light through the crests
  vec3 water = texture(uScene, use).rgb * T + body;
  // Foam
  float bed = world.y - bedHeight, shore = smoothstep(.6, .0, bed) * (.35 + .65 * smoothstep(-.12, .2, height + .1 * sin(uTime * .8 + fbm(at * .15) * 9.))) * step(.0, bed), touch = smoothstep(.10, .0, deep) * step(.001, deep) * .30 * smoothstep(.02, .5, uHs); shore = max(shore, touch);
  float amount = max(max(foamIn.x, foamIn.y), shore * .8); vec2 drift = at + vec2(sin(uTime * .3 + at.y * .4), cos(uTime * .27 + at.x * .4)) * .05; float pattern = lace(drift, px), level = 1. - .94 * pow(amount, .75), foam = amount < .01 ? 0. : smoothstep(level - .10, level + .20, pattern + .10) * smoothstep(.0, .15, amount);
  foam = mix(foam, amount * .8, smoothstep(.25, 1.2, px)); float bubbles = clamp(max(foamIn.x, foamIn.y) * 1.2, 0., 1.) * (1. - foam) * .5; water += bubbles * day * vec3(.045, .085, .085) * .8; // air below the surface
  vec3 fn = normalize(n + vec3(pattern - .5, 0., .5 - pattern) * .5), white = (uSunLight * shade * (.35 * max(uSun.y, .12) + .65 * max(dot(fn, uSun), 0.)) + env(vec3(0., 1., 0.), 8.) * PI + lamps) / PI * (.45 + .45 * pattern);
  vec3 col = mix(water, mirrored, R) + glitter; col = mix(col, white, foam * .94); o = vec4(throughAir(col, world), 1.);
}`;

// ---------------------------------------------------------------- ice: a white sheet on the water. Each cell knows when a ship broke it, see ice.py
const ICE_VS = HEAD + SURFACE + `layout(location = 0) in vec2 a; uniform mat4 uVP; uniform vec2 uGridCenter; uniform float uIceTop; out vec2 at; out vec3 world;
void main() { vec2 p = uGridCenter + a; at = p; world = vec3(p.x, layered(uS0, uS1, uS2, p, vec4(0.)).y + uIceTop, p.y); gl_Position = uVP * vec4(world, 1.); }`;
const ICE_FS = HEAD + OPTICS + `in vec2 at; in vec3 world; out vec4 o; uniform sampler2D uIce; uniform vec4 uIceAt; uniform float uSnow, uIceThick, uPieces, uFloe; uniform vec4 uShips[4], uHulls[4]; uniform int uShipCount; uniform sampler2DShadow uShadow0, uShadow1; uniform mat4 uSun0, uSun1;
${LIT}
${CELLS}
// 0 water, 1 broken, 2 whole
float state(vec2 p) { vec2 g = vec2(p.x - uIceAt.y, -p.y - uIceAt.x) / uIceAt.z; ivec2 n = textureSize(uIce, 0); if (any(lessThan(g, vec2(0.))) || any(greaterThanEqual(g, vec2(n)))) return 0.; float t = texelFetch(uIce, ivec2(g), 0).r; return t < .5 ? 0. : t < 1.5 ? 1. : (t - 2.) * .1 > uTime ? 2. : 1.; }
// Cracks in the whole ice beside the bow of a ship, just before the pieces break off. Only a picture
float cracked(vec2 p) { float c = 0.; for (int j = 0; j < uShipCount; j++) { vec2 d = vec2(-(p.y - uShips[j].y), p.x - uShips[j].x), f = uShips[j].zw; float x = dot(d, f), y = abs(dot(d, vec2(-f.y, f.x))), L = uHulls[j].x, B = uHulls[j].y;
    float edge = .5 * B * pow(clamp((.5 * L - x) / (.33 * L), 0., 1.), .6), off = y - edge; c = max(c, smoothstep(.10 * L, .22 * L, x) * smoothstep(.5 * L + 1.4 * uFloe, .5 * L + .2 * uFloe, x) * smoothstep(2.6 * uFloe, .9 * uFloe, off)); } return c; }
void main() {
  vec3 V = uEye - world; float dist = length(V), px = max(length(dFdx(at)), length(dFdy(at))); V /= dist;
  vec2 torn = at + (vec2(fbm(at * .33), fbm(at * .33 + 19.)) - .48) * 2.6 + (vec2(noise(at * 2.3), noise(at * 2.3 + 7.)) - .5) * .5; float s = state(torn); if (s < .5) discard;
  float near = 1. - smoothstep(.05, .5, px), grain = fbm(at * .9) * near + .47 * (1. - near), drift = fbm(vec2(at.x * .022 + at.y * .008, at.y * .06 - at.x * .02)), white = .74 + .14 * clamp(uSnow * 8., 0., 1.);
  float dune = fbm(vec2(at.x * .05 + at.y * .03, at.y * .14 - at.x * .06)); vec2 slope = (vec2(noise(at * .8 + vec2(.6, 0.)), noise(at * .8 + vec2(0., .6))) - noise(at * .8)) * .30 * near; vec3 n = normalize(vec3(-slope.x, 1., -slope.y)); vec3 albedo = white * mix(vec3(.90, .96, 1.), vec3(1.), .4 + .6 * drift) * (.86 + .12 * grain + .10 * dune); float wet = 0.;
  if (s < 1.5) { // pieces with water in between. Close to the camera ice.js draws each one, from far away only their mean is seen
    if (dist < uPieces * (.86 + .12 * hash(floor(at * .4)))) discard;
    vec2 q = at + .5 * vec2(fbm(at * .5), fbm(at * .5 + 5.)); float gap = cells(q * .55), small = cells(q * 1.7 + 3.), piece = max(smoothstep(.10, .16, gap), smoothstep(.16, .24, small) * .8), far = smoothstep(.15, .9, px); piece = mix(piece, .72, far); if (piece < .5) discard;
    albedo *= mix(vec3(.62, .74, .80), vec3(.92), .35 + .65 * hash(floor(q * .55)) * (1. - far) + .3 * far); albedo = mix(albedo, vec3(.05, .09, .12) + .30 * albedo * noise(at * .06), .9 * far); wet = 1.; }
  if (s > 1.5) { float c = cracked(at); if (c > .01) { float line = 1. - smoothstep(.012, .05 + .5 * px / uFloe, cells(torn / uFloe * 1.05)); albedo = mix(albedo, vec3(.10, .24, .32), line * c * .85); } }
  if (uUnder > .5) { float through = exp(-1.5 * uIceThick - 10. * uSnow) * (s < 1.5 ? 1.6 : 1.); vec3 below = daylight() * .95 / PI * through * vec3(.72, .92, 1.) * (.7 + .5 * grain) + waterGlow(vec3(0., -1., 0.), 1.) * .5; o = vec4(throughWater(below, world), 1.); return; }
  float shade = lit(world); vec3 light = (uSunLight * shade * max(dot(n, uSun), 0.) + env(vec3(0., 1., 0.), 8.) * PI) / PI; if (uNight > .5) { for (int i = 0; i < uLights; i++) { vec3 q, e = lampAt(i, world, q); light += e * max(dot(n, q), 0.) / PI; } light += flooded(world) / PI; } light = mix(light, vec3(dot(light, vec3(.21, .72, .07))) * vec3(.97, 1., 1.05), .7); vec3 col = albedo * light; // the eye takes the snow as white
  if (wet > .5) { float f = .02 + .98 * pow(1. - max(V.y, 0.), 5.); col = mix(col, env(reflect(-V, n), 3.), .5 * f); }
  o = vec4(throughAir(col, world), 1.);
}`;

const sea = {
  N: 512, sizes: [64, 340, 2200], tiles: [53, 11.3, 2.825], deeps: [1.2, 4, 11], coverage: [0, 0, 0], now: null, count: 0,
  P: {cascade: program(QUAD_VS, CASCADE_FS), time: program(QUAD_VS, TIME_FS), fft: program(QUAD_VS, FFT_FS), unpack: program(QUAD_VS, UNPACK_FS), foam: program(QUAD_VS, FOAM_FS), wash: program(WASH_VS, WASH_FS), rays: program(RAYS_VS, RAYS_FS), water: program(WATER_VS, WATER_FS), ice: program(ICE_VS, ICE_FS)},
  grid: disc(420, 460, .1, 16000),
  bundle: (() => { const n = 340, v = [], i = []; for (let a = 0; a <= n; a++) for (let b = 0; b <= n; b++) v.push(1.16 * b / n - .08, 1.16 * a / n - .08); for (let a = 0; a < n; a++) for (let b = 0; b < n; b++) { const k = a * (n + 1) + b; i.push(k, k + 1, k + n + 1, k + 1, k + n + 2, k + n + 1); } return geometry(v, i, [2]); })(),
  light: [0, 1, 2].map(() => target(512, 512, [texture(512, 512, 'r16f', {filter: 'mipmap', wrapS: 'repeat'})])),

  sheltered(x, z) { // the same value as in the shader
    const c = this.calm; if (!c) return 1; const a = clamp((-z - c.n) / c.d, 0, c.ni - 1.001), b = clamp((x - c.e) / c.d, 0, c.ei - 1.001), i = Math.floor(a), j = Math.floor(b), f = a - i, g = b - j, q = (u, v) => c.f[(i + u) * c.ei + j + v];
    return (q(0, 0) * (1 - f) + q(1, 0) * f) * (1 - g) + (q(0, 1) * (1 - f) + q(1, 1) * f) * g; },
  turned(x, z) { // for every wave the additional phase and the factor of the height, the same as in the shader
    const b = this.bend; if (!b) return null; const [n, ni, nj] = b.shape, a = clamp((-z - b.origin[0]) / b.d, 0, ni - 1.001), c = clamp((x - b.origin[1]) / b.d, 0, nj - 1.001), i = Math.floor(a), j = Math.floor(c), f = a - i, g = c - j;
    const value = m => { const q = (u, v) => b.maps[(m * ni + i + u) * nj + j + v]; return ((q(0, 0) * (1 - f) + q(1, 0) * f) * (1 - g) + (q(0, 1) * (1 - f) + q(1, 1) * f) * g) * b.scale[m]; }, v = Array.from({length: n}, (_, m) => value(m));
    return Array.from({length: this.count}, (_, k) => { let p = 0, l = 0; for (let m = 0; m < n; m++) if (m < b.phases) p += b.parts[k * n + m] * v[m]; else l += b.parts[k * n + m] * v[m]; return [p, Math.exp(l)]; }); },
  bendMaps(b) { // the texture for the shader. The slopes are the differences between the points of the maps.
    const bytes = s => Uint8Array.from(atob(s), x => x.charCodeAt(0)).buffer, maps = new Int16Array(bytes(b.maps.data)), parts = new Float32Array(bytes(b.parts.data)), [n, ni, nj] = b.maps.shape, P = Math.ceil(b.phases / 4), H = Math.ceil((n - b.phases) / 4), W = Math.max(nj, P + H), count = b.parts.shape[0];
    const t = new Float32Array(4 * W * (count + ni * (3 * P + H))), d = b.spacing, put = (tile, m, i, j, v) => { t[4 * (W * (count + (tile + (m >> 2)) * ni + i) + j) + m % 4] = v; };
    for (let k = 0; k < count; k++) for (let m = 0; m < n; m++) { const r = m < b.phases ? m : 4 * P + m - b.phases; t[4 * W * k + r] = parts[k * n + m]; }
    for (let m = 0; m < n; m++) for (let i = 0; i < ni; i++) for (let j = 0; j < nj; j++) { const q = (u, v) => maps[(m * ni + u) * nj + v] * b.scale[m]; if (m >= b.phases) { put(3 * P, m - b.phases, i, j, q(i, j)); continue; }
      const i0 = Math.max(0, i - 1), i1 = Math.min(ni - 1, i + 1), j0 = Math.max(0, j - 1), j1 = Math.min(nj - 1, j + 1); put(0, m, i, j, q(i, j)); put(P, m, i, j, (q(i1, j) - q(i0, j)) / ((i1 - i0) * d)); put(2 * P, m, i, j, (q(i, j1) - q(i, j0)) / ((j1 - j0) * d)); }
    this.bend = {maps, parts, shape: b.maps.shape, scale: b.scale, phases: b.phases, origin: b.origin, d};
    return {uBend: texture(W, t.length / 4 / W, 'rgba32f', {filter: 'nearest', data: t}), uBendAt: [...b.origin, d, 1], uBendSize: [nj, ni, P, H]}; },
  load(scene) {
    const w = scene.waves, n = Math.max(1, w ? w.a.length : 0), t = new Float32Array(n * 8), size = this.N, half = () => texture(size, size, 'rgba16f');
    this.count = w ? w.a.length : 0;
    for (let i = 0; i < this.count; i++) { t.set([w.a[i], w.k[i], w.omega[i], w.phase[i]], 4 * i); t.set([w.cn[i], w.ce[i], 0, 0], 4 * (n + i)); }
    if (shared.uCalm) gl.deleteTexture(shared.uCalm);
    const c = scene.calm; this.calm = null; let map = new Float32Array([1]), size_ = [1, 1];
    if (c) { const bytes = Uint8Array.from(atob(c.data), x => x.charCodeAt(0)); map = Float32Array.from(new Int16Array(bytes.buffer), x => x * c.scale); size_ = c.shape; this.calm = {f: map, ni: size_[0], ei: size_[1], n: c.origin[0], e: c.origin[1], d: c.spacing}; }
    Object.assign(shared, {uCalm: texture(size_[1], size_[0], 'r32f', {data: map}), uCalmAt: c ? [...c.origin, c.spacing, 1] : [0, 0, 1, 0]});
    if (this.ice) gl.deleteTexture(this.ice.map); this.ice = null; const I = scene.ice;
    if (I) { const words = (p, Type) => new Type(Uint8Array.from(atob(p.data), x => x.charCodeAt(0)).buffer), values = words(I.values, Uint16Array), counts = words(I.counts, Uint32Array), cells = new Float32Array(I.shape[0] * I.shape[1]); let at = 0;
      for (let i = 0; i < values.length; i++) { cells.fill(values[i], at, at + counts[i]); at += counts[i]; }
      this.ice = {cells, shape: I.shape, map: texture(I.shape[1], I.shape[0], 'r32f', {filter: 'nearest', data: cells}), at: [...I.origin, I.spacing, 1], top: .1 * I.thickness + I.snow * .7, snow: I.snow}; }
    if (shared.uBend) gl.deleteTexture(shared.uBend); this.bend = null;
    Object.assign(shared, scene.bend ? this.bendMaps(scene.bend) : {uBend: texture(1, 1, 'rgba32f', {filter: 'nearest', data: new Float32Array(4)}), uBendAt: [0, 0, 1, 0], uBendSize: [2, 2, 1, 1]});
    const key = JSON.stringify([w, scene.wind, scene.current]); if (key === this.key) return; this.key = key; // the editor changes the coast more often than the sea
    if (this.waves) { gl.deleteTexture(this.waves); for (const s of this.squares) [s.t, ...s.foam].forEach(release); for (const T of this.tail) { gl.deleteTexture(T.h0); [T.a, T.b, T.out].forEach(release); } }
    this.waves = texture(n, 2, 'rgba32f', {filter: 'nearest', data: t});
    this.squares = this.sizes.map(s => ({size: s, center: null, t: target(size, size, [half(), half()]), foam: [0, 1].map(() => target(size, size, [texture(size, size, 'rg16f', {filter: 'mipmap'})])),
      lost: this.count ? w.a.reduce((sum, a, i) => sum + .5 * (a * w.k[i]) ** 2 * (1 - smooth(2.2, 5, 2 * Math.PI / w.k[i] / (s / size)) ** 2), 0) : 0}));
    this.drift = [scene.current[1] + .03 * scene.wind.speed * Math.sin(scene.wind.to * Math.PI / 180), -scene.current[0] - .03 * scene.wind.speed * Math.cos(scene.wind.to * Math.PI / 180)];
    this.breaking = w && w.limit ? w : null;
    this.spectrum(scene.wind.speed, scene.wind.to * Math.PI / 180, this.count ? Math.max(...w.k) : 2 * Math.PI / 1.5);
    shared.uMss = this.count ? w.a.reduce((s, a, i) => s + .5 * (a * w.k[i]) ** 2, 0) : 0;
    shared.uTiles = this.tiles;
  },

  // Elfouhaily, Chapron, Katsaros and Vandemark (1997): elevation spectrum for all waves longer than the ones above.
  elfouhaily(k, U) {
    const omega = .84, kp = GRAVITY * omega * omega / (U * U), c = q => Math.sqrt(GRAVITY / q * (1 + (q / K_M) ** 2)), cp = c(kp), cm = .23, friction = Math.sqrt((.8 + .065 * U) * 1e-3) * U;
    const pm = Math.exp(-1.25 * (kp / k) ** 2), sigma = .08 * (1 + 4 / omega ** 3), peak = Math.pow(1.7, Math.exp(-((Math.sqrt(k / kp) - 1) ** 2) / (2 * sigma * sigma)));
    const low = .5 * 6e-3 * Math.sqrt(omega) * cp / c(k) * pm * peak * Math.exp(-omega / Math.sqrt(10) * (Math.sqrt(k / kp) - 1));
    const am = .01 * (friction < cm ? 1 + Math.log(friction / cm) : 1 + 3 * Math.log(friction / cm)), high = .5 * Math.max(am, 1e-4) * cm / c(k) * Math.exp(-.25 * (k / K_M - 1) ** 2) * pm * peak;
    const spread = Math.tanh(Math.log(2) / 4 + 4 * (c(k) / cp) ** 2.5 + .13 * friction / cm * (cm / c(k)) ** 2.5);
    return {S: (low + high) / k ** 3, spread};
  },
  spectrum(U, to, cut) {
    const N = 256, bands = [cut, 2.2, 9.4, 1e9], wind = [Math.sin(to), -Math.cos(to)]; let seed = 12345;
    const random = () => { seed = Math.imul(seed ^ seed >>> 15, 2246822519) + 1 | 0; let t = Math.imul(seed ^ seed >>> 7, 3266489917); t ^= t >>> 16; return (t >>> 0) / 4294967296; };
    const gauss = () => Math.sqrt(-2 * Math.log(random() + 1e-12)) * Math.cos(2 * Math.PI * random()); this.tailSlope = 0;
    this.tail = this.tiles.map((L, m) => {
      const lo = Math.max(bands[m], cut), hi = bands[m + 1], h = new Float32Array(N * N * 2), dk = 2 * Math.PI / L, data = new Float32Array(N * N * 4);
      for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
        const kx = dk * (i < N / 2 ? i : i - N), kz = dk * (j < N / 2 ? j : j - N), k = Math.hypot(kx, kz); if (k < lo || k >= hi || k > dk * N / 2 || U < .3) continue;
        const {S, spread} = this.elfouhaily(k, Math.max(U, .6)), c = (kx * wind[0] + kz * wind[1]) / k, D = c > -.2 ? smooth(-.2, .35, c) * (1 + spread * (2 * c * c - 1)) / Math.PI : 0;
        const P = S / k * D * dk * dk * smooth(.3, 2, U); this.tailSlope += P * k * k; const s = Math.sqrt(P / 4); h[2 * (j * N + i)] = s * gauss(); h[2 * (j * N + i) + 1] = s * gauss();
      }
      for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const a = j * N + i, b = (N - j) % N * N + (N - i) % N; data.set([h[2 * a], h[2 * a + 1], h[2 * b], h[2 * b + 1]], 4 * a); }
      const tex = f => texture(N, N, f, {filter: 'nearest'}), out = f => texture(N, N, f, {filter: 'mipmap', wrapS: 'repeat'});
      return {L, h0: texture(N, N, 'rgba32f', {filter: 'nearest', data}), a: target(N, N, [tex('rgba32f'), tex('rgba32f')]), b: target(N, N, [tex('rgba32f'), tex('rgba32f')]), out: target(N, N, [out('rgba16f'), out('rgba16f')])};
    });
  },

  // Bring the surface to the time t. eye and forward place the squares, hulls and ships are lists of vectors.
  update(t, eye, forward, hulls, ships, washes) {
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
    for (const T of this.tail) {
      into(T.a); use(this.P.time, {uH0: T.h0, uTime: t, uTile: T.L}); fullscreen();
      let from = T.a, to = T.b;
      for (const along of [0, 1]) for (let s = 1; s < 256; s *= 2) { into(to); use(this.P.fft, {uA: from.colors[0], uB: from.colors[1], uSpan: s, uAlong: along}); fullscreen(); [from, to] = [to, from]; }
      into(T.out); use(this.P.unpack, {uA: from.colors[0], uB: from.colors[1]}); fullscreen(); T.out.colors.forEach(mipmap);
    }
    this.tail.forEach((T, i) => { shared['uT' + i] = T.out.colors[0]; shared['uN' + i] = T.out.colors[1]; });
    gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE); gl.clearColor(0, 0, 0, 1);
    this.light.forEach((m, i) => { into(m); gl.clear(gl.COLOR_BUFFER_BIT); use(this.P.rays, {uDeep: this.deeps[i], uTile: this.tiles[1], uTexel: this.tiles[1] / 512}); draw(this.bundle); mipmap(m.colors[0]); shared['uL' + i] = m.colors[0]; });
    gl.disable(gl.BLEND); shared.uDeeps = this.deeps;
    const hull = new Float32Array(96), ship = new Float32Array(32), size = new Float32Array(32);
    hulls.slice(0, 24).forEach((h, i) => hull.set(h, 4 * i));
    ships.slice(0, 8).forEach((s, i) => { ship.set(s.slice(0, 4), 4 * i); size.set(s.slice(4), 4 * i); });
    const jump = this.now === null || t < this.now || t - this.now > 1.5, steps = jump ? 14 : 1;
    this.squares.forEach((c, i) => {
      const texel = c.size / this.N, center = [eye[0] + forward[0] * c.size * .28, eye[2] + forward[2] * c.size * .28].map(x => Math.round(x / texel) * texel), old = c.center && !jump ? c.center : center;
      for (let s = steps; s-- > 0;) { // after a jump in time let the foam of the last seconds grow
        const time = t - s * .5, dt = jump ? .5 : t - this.now;
        into(c.t); use(this.P.cascade, {uWaves: this.waves, uCount: this.count, uCenter: center, uSize: c.size, uTexel: texel, uTime: time, uHulls: Math.min(24, hulls.length), uHull: hull, uShips: s ? 0 : Math.min(8, ships.length), uShip: ship, uShipSize: size}); fullscreen();
        if (dt > 0 || jump) { c.foam.reverse(); into(c.foam[0]); if (this.breaking) { use(this.P.foam, {uSlope: c.t.colors[1], uOld: c.foam[1].colors[0], uCenter: center, uOldCenter: s === steps - 1 ? old : center, uDrift: this.drift, uSize: c.size, uLimit: this.breaking.limit, uSoft: this.breaking.softness, uStep: dt, uFade: this.breaking.foam_time}); fullscreen(); } else { gl.clearColor(0, 0, 0, 1); gl.clear(gl.COLOR_BUFFER_BIT); } }
      }
      into(c.foam[0]); gl.colorMask(false, true, false, false); gl.clearColor(0, 0, 0, 1); gl.clear(gl.COLOR_BUFFER_BIT);
      gl.enable(gl.BLEND); gl.blendEquation(gl.MAX); gl.blendFunc(gl.ONE, gl.ONE); use(this.P.wash, {uCenter: center, uSize: c.size, uNow: t}); washes.forEach(draw); gl.disable(gl.BLEND); gl.blendEquation(gl.FUNC_ADD); gl.colorMask(true, true, true, true);
      mipmap(c.foam[0].colors[0]); c.center = center; shared['uS' + i] = c.t.colors[0]; shared['uG' + i] = c.t.colors[1]; shared['uF' + i] = c.foam[0].colors[0]; shared['uC' + i] = [...center, c.size, c.lost];
    });
    this.now = t;
  },

  // Part of the sea that the drawn foam covers in every square, for checks.
  measure() {
    if (!this.reader) { this.reader = target(1, 1, [texture(1, 1, 'rgba32f', {filter: 'nearest'})]); this.P.mean = program(QUAD_VS, HEAD + 'out vec4 o; uniform sampler2D uFoam; void main() { o = textureLod(uFoam, vec2(.5), 9.); }'); }
    const p = new Float32Array(4);
    this.squares.forEach((c, i) => { into(this.reader); gl.disable(gl.DEPTH_TEST); use(this.P.mean, {uFoam: c.foam[0].colors[0]}); fullscreen(); gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.FLOAT, p); this.coverage[i] = p[0]; });
    return this.coverage;
  }
};
