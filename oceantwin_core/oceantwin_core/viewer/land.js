// Everything solid: vehicles, seabed, coast and structures, with the light of sun, sky, water and lamps.
'use strict';
const LIGHT = OPTICS + `
uniform sampler2D uL0, uL1, uL2; uniform vec3 uTiles, uDeeps; uniform sampler2DShadow uShadow0, uShadow1; uniform mat4 uSun0, uSun1;
uniform vec3 uLamp[4], uLampDir; uniform int uLamps; uniform float uLampPower;
float shadowMap(sampler2DShadow m, vec4 a, float bias) { vec3 q = a.xyz * .5 + .5; q.z -= bias; float s = 0., r = 1.4 / float(textureSize(m, 0).x); for (int i = 0; i < 5; i++) for (int j = 0; j < 1; j++) { float t = 2.4 * float(i) + 6.28 * fract(52.98 * fract(dot(gl_FragCoord.xy, vec2(.0671, .00584)))), d = r * sqrt(float(i) + .5); s += texture(m, vec3(q.xy + d * vec2(cos(t), sin(t)), q.z)); } return s * .2; }
float sunVisible(vec3 p, vec3 n) { p += n * .012; vec4 a = uSun0 * vec4(p, 1.), b = uSun1 * vec4(p, 1.); if (all(lessThan(abs(a.xyz), vec3(.98)))) return shadowMap(uShadow0, a, .0005); if (all(lessThan(abs(b.xyz), vec3(.98)))) return shadowMap(uShadow1, uSun1 * vec4(p + n * .25, 1.), .0006); return 1.; }
// Sunlight focused by the waves above, from the three planes that sea.js fills with refracted rays.
float caustic(vec3 p) { float d = max(-p.y, 0.); vec3 s = refract(-uSun, vec3(0., 1., 0.), .75); vec2 q = (p.xz + s.xz / s.y * d * 1.) / uTiles.y;
  float lod = log2(max(.0095 * d * 512. / uTiles.y, 1.)), a = clamp(log(max(d, .05) / uDeeps.x) / log(uDeeps.y / uDeeps.x), 0., 1.), b = clamp(log(max(d, .05) / uDeeps.y) / log(uDeeps.z / uDeeps.y), 0., 1.);
  float c = mix(mix(textureLod(uL0, q, lod).r, textureLod(uL1, q, lod).r, a), textureLod(uL2, q, lod).r, b); return mix(1., min(c, 9.), smoothstep(0., .5, d) * exp(-.30 * (uScatter.g + uAbsorb.g) * d)); }
vec3 shade(vec3 p, vec3 n, vec3 base, float metal, float rough, float glow, float ao) {
  vec3 v = normalize(uEye - p); if (dot(n, v) < 0.) n = normalize(n - v * dot(n, v) * 1.02); float d = max(-p.y, 0.); bool wet = d > .02; vec3 day = daylight(), K = attenuation(), T = wet ? .95 * uVeil * exp(-K * d) : vec3(1.);
  vec3 F0 = mix(vec3(wet ? .008 : .04), base, metal), diffuse = base * (1. - metal), l = wet ? -refract(-uSun, vec3(0., 1., 0.), .75) : uSun; float seen = sunVisible(p, n);
  vec3 E = uSunLight * (wet ? T * caustic(p) * (uSun.y / max(l.y, .3)) : vec3(1.)) * seen, c;
  if (wet) c = diffuse * mix(waterGlow(vec3(0., -1., 0.), d) * 2.2, day * T / PI * .75, pow(n.y * .5 + .5, 1.4)) * ao; else c = diffuse * (env(normalize(n + vec3(0., .25, 0.)), 6.6) * mix(.75, 1., n.y * .5 + .5)) * ao;
  float a = max(rough * rough, .015), a2 = a * a, nv = max(dot(n, v), 1e-3), k = (rough + 1.) * (rough + 1.) / 8.;
  for (int i = -1; i < uLamps; i++) { vec3 e = E, q = l; if (i >= 0) { q = uLamp[i] - p; float s = length(q); q /= s; e = vec3(1., .95, .84) * uLampPower * smoothstep(.70, .94, dot(-q, uLampDir)) / (.12 + s * s) * exp(-(uAbsorb + .4 * uScatter) * s); }
    float nl = max(dot(n, q), 0.); if (nl <= 0.) continue; vec3 h = normalize(v + q); float nh = max(dot(n, h), 0.), D = a2 / (PI * pow(nh * nh * (a2 - 1.) + 1., 2.)), G = 1. / ((nv * (1. - k) + k) * (nl * (1. - k) + k) * 4.); vec3 F = F0 + (1. - F0) * pow(1. - max(dot(v, h), 0.), 5.); c += (diffuse / PI + F * min(D * G, 60.)) * nl * e; }
  vec3 r = reflect(-v, n), F = F0 + (max(vec3(1. - rough), F0) - F0) * pow(1. - nv, 5.); float lod = rough * 7.5; c += (wet ? waterGlow(r, d) : env(r, lod)) * F * ao * mix(1., .45 + .55 * seen, .5); if (uNight < .5) return c + base * glow * .18 * (wet ? 1. : dot(day, vec3(.1)) * 3.);
  for (int i = 0; i < uLights; i++) { vec3 q, e = lampAt(i, p, q); float nl = max(dot(n, q), 0.); if (nl <= 0.) continue; vec3 h = normalize(v + q); float nh = max(dot(n, h), 0.), D = a2 / (PI * pow(nh * nh * (a2 - 1.) + 1., 2.)), G = 1. / ((nv * (1. - k) + k) * (nl * (1. - k) + k) * 4.); F = F0 + (1. - F0) * pow(1. - max(dot(v, h), 0.), 5.); c += (diffuse / PI + F * min(D * G, 60.)) * nl * e; }
  return c + diffuse / PI * flooded(p) * mix(.35, 1., n.y * .5 + .5) * ao * exp(-K * d) + base * glow * 12. / uLux; }
`;
// ---------------------------------------------------------------- vehicles
const BODY_VS = HEAD + `layout(location = 0) in vec3 a; layout(location = 1) in vec3 n; layout(location = 2) in vec3 c; layout(location = 3) in vec3 m; layout(location = 4) in float k; uniform mat4 uVP, uModel; out vec3 p, N, col, mat, body; out float ao;
void main() { vec4 w = uModel * vec4(a, 1.); p = w.xyz; body = a; N = mat3(uModel) * n; col = c; mat = m; ao = k; gl_Position = uVP * w; }`;
const BODY_FS = HEAD + LIGHT + `in vec3 p, N, col, mat; in float ao; out vec4 o; in vec3 body; uniform float uGlass, uClip, uOn; uniform vec4 uBridge; uniform vec2 uIcing; // ice from spray: thickness on the decks in cm, height up to which it lies in m
void main() { if (uClip > .5 && p.y < 0.) discard; vec3 n = normalize(N), base = col, m = mat; float a = 1.;
  if (uIcing.x > 0.) { vec2 wall = vec2(body.x + .7 * body.y, body.z); float far = smoothstep(30., 150., distance(uEye, p)), up = smoothstep(-.1, .6, n.y), spots = fbm(body.xy * .22 + body.z * .4), lumps = fbm(wall * vec2(.55, .4)), runs = noise(vec2(wall.x * 2.6, wall.y * .22)) * .6 + noise(vec2(wall.x * 6.1, wall.y * .5)) * .4;
    float k = uIcing.x / 9. * mix(.7, 1., up) + mix(1.6 * (lumps - .5) + .7 * (runs - .5), 1.6 * (spots - .5), up); k = smoothstep(.0, .62, k) * smoothstep(.1, 1.6, p.y + 1.2 * (lumps - .5)) * (1. - smoothstep(uIcing.y - 2.5, uIcing.y + 1.5, p.y + 3. * (lumps - .5))) * smoothstep(-.9, -.3, n.y);
    base = mix(base, mix(vec3(.42, .63, .78), vec3(.84, .93, 1.), smoothstep(.28, .66, mix(.5 * lumps + .5 * runs, spots, up) + .008 * min(uIcing.x, 20.))), .95 * k); m = mix(m, vec3(0., .3, 0.), k);
    vec2 q = mix(wall, body.xy, step(.5, up)); n = normalize(n + mix(.5, .16, far) * k * (vec3(fbm(q * 1.1), .4 * fbm(q * 1.1 + 17.), fbm(q * 1.1 + 31.)) - vec3(.5, .2, .5))); }
  bool cabin = m.z < 0.; // the lamps of the vehicle itself are drawn by lights.js, here they only glow a little
  if (cabin) { m.z = 0.; if (uNight > .5 && uOn > .5) { // windows: some cabins have light, the bridge stays dark
    vec2 room = floor(vec2((body.x + 1.7 * body.y) / 2.7, body.z / 2.6)); float r = hash(room + 3.1); bool bridge = uBridge.w > .5 && abs(body.x - uBridge.x) < 12. && body.z < uBridge.z + 5.2; if (r > .52 && !bridge) { base = mix(vec3(1., .72, .42), vec3(1., .88, .70), hash(room)); m = vec3(0., .4, .7 + 1.6 * hash(room + 9.)); } } }
  vec3 c = shade(p, n, base, m.x, m.y, m.z * (uNight > .5 ? cabin ? 1. : .12 * uOn : uLampPower > 0. || m.z < 3. ? 1. : .1), ao);
  if (uGlass > .5) { float f = pow(1. - abs(dot(n, normalize(uEye - p))), 3.); a = clamp(.08 + .75 * f + dot(c, vec3(.18)), 0., .95); } c = uUnder > .5 ? throughWater(c, p) : throughAir(c, p); o = vec4(c, a); }`;
const DEPTH_VS = HEAD + 'layout(location = 0) in vec3 a; uniform mat4 uVP, uModel; void main() { gl_Position = uVP * uModel * vec4(a, 1.); }';
const DEPTH_FS = HEAD + 'void main() {}';

// ---------------------------------------------------------------- ground
const GROUND_VS = HEAD + `layout(location = 0) in vec2 a; uniform mat4 uVP; uniform vec2 uGridCenter; uniform sampler2D uTerrain; uniform vec4 uTerrainAt; uniform float uBed; uniform int uFixed; out vec3 p;
float ground(vec2 q) { if (uTerrainAt.w < .5) return -uBed; vec2 n = vec2(textureSize(uTerrain, 0)); vec2 g = vec2(q.x - uTerrainAt.y, -q.y - uTerrainAt.x) / uTerrainAt.z; return texture(uTerrain, (clamp(g, vec2(0.), n - 1.) + .5) / n).r; }
void main() { vec2 q = uFixed == 1 ? a : uGridCenter + a; p = vec3(q.x, ground(q), q.y); gl_Position = uVP * vec4(p, 1.); }`;
const GROUND_FS = HEAD + LIGHT + `in vec3 p; out vec4 o; uniform float uClip, uSwash; uniform sampler2D uTerrain; uniform vec4 uTerrainAt, uStone[32]; uniform float uBed, uStoneWidth[32]; uniform int uStones;
float ripples(vec2 q, float far) { float w = fbm(q * .35) * 5., fade = smoothstep(.25, .7, fbm(q * .12 + 9.)); return (.020 * pow(.5 + .5 * sin(q.x * 9. + q.y * 3.5 + w * 2.6), 1.6) * fade + .008 * noise(q * 22.)) * far + .035 * fbm(q * 2.3); }
float rough(vec2 q) { return 1.6 * fbm(q * .11) + .5 * fbm(q * .7 + 3.) + .16 * fbm(q * 3.1); }
void main() {
  if (uClip > .5 && p.y < 0.) discard; float s = distance(p, uEye), e = .012 + s * .0018; vec2 q = p.xz; vec3 big = normalize(cross(dFdx(p), dFdy(p))); if (big.y < 0.) big = -big;
  if (uTerrainAt.w > .5) { vec2 n = vec2(textureSize(uTerrain, 0)), g = (clamp(vec2(q.x - uTerrainAt.y, -q.y - uTerrainAt.x) / uTerrainAt.z, vec2(0.), n - 1.) + .5) / n, d = 1. / n; float x = texture(uTerrain, g + vec2(d.x, 0.)).r - texture(uTerrain, g - vec2(d.x, 0.)).r, y = texture(uTerrain, g + vec2(0., d.y)).r - texture(uTerrain, g - vec2(0., d.y)).r; big = normalize(vec3(-x, 2. * uTerrainAt.z, y)); }
  float land = smoothstep(.15, .6, p.y), far = 1. - smoothstep(14., 60., s); vec3 n, base; float r = .92, ao = 1.;
  float h = land > 0. ? rough(q) : ripples(q, far), hx = land > 0. ? rough(q + vec2(e, 0.)) : ripples(q + vec2(e, 0.), far), hz = land > 0. ? rough(q + vec2(0., e)) : ripples(q + vec2(0., e), far); n = normalize(big / max(big.y, .15) + vec3(h - hx, 0., h - hz) / e * mix(1., .5, land));
  float shell = smoothstep(.93, .97, noise(q * 13.)) * smoothstep(.5, .7, noise(q * .6)) * far, dark = smoothstep(.45, .75, fbm(q * .16 + 4.)); vec3 sand = mix(vec3(.44, .36, .25), vec3(.24, .21, .15), dark * (1. - land * .8)) * (.8 + .4 * fbm(q * 5.)); sand = mix(sand, vec3(.66, .62, .55), shell);
  // Land: beach, then grass and scrub, and bare rock where it is steep
  float up = p.y + 1.6 * (fbm(q * .09) - .5), green = smoothstep(1.1, 2.4, up), steep = smoothstep(.80, .62, big.y + .16 * (fbm(q * .3) - .5)), bush = smoothstep(.50, .62, fbm(q * .17 + 20.) * .75 + .25 * noise(q * .9));
  vec3 grass = mix(vec3(.17, .16, .07), vec3(.085, .115, .04), fbm(q * .05 + 7.)) * (.7 + .6 * fbm(q * 2.7)), scrub = vec3(.028, .048, .018) * (.6 + .9 * noise(q * 2.2)), rock = mix(vec3(.30, .27, .23), vec3(.17, .155, .14), fbm(vec2(p.y * 1.7, q.x * .3 + q.y * .3))) * (.75 + .5 * fbm(q * 1.9));
  // Breakwaters are heaps of stones
  float stones = 0.; for (int i = 0; i < uStones; i++) { vec2 a = uStone[i].xy, d = uStone[i].zw - a; float away = distance(q, a + d * clamp(dot(q - a, d) / max(dot(d, d), 1e-6), 0., 1.)); stones = max(stones, smoothstep(uStoneWidth[i] + 1.5, uStoneWidth[i], away)); }
  green *= 1. - stones; bush *= 1. - stones; steep = max(steep, stones);
  base = mix(sand, mix(grass, scrub, bush), green); ao = mix(1., .72, green * bush); base = mix(base, rock, steep * smoothstep(-6., 1., p.y)); if (uTerrainAt.w > .5) base = mix(base, rock * .8, smoothstep(.72, .5, big.y) * step(p.y, .5));
  float damp_ = smoothstep(uSwash + .25, uSwash - .15, p.y) * step(0., p.y + .2); base *= mix(1., .5, damp_); r = mix(r, .35, damp_ * (1. - green));
  vec3 c = shade(p, n, base * .86, 0., r, 0., ao); c = uUnder > .5 ? throughWater(c, p) : throughAir(c, p); o = vec4(c, 1.); }`;

// ---------------------------------------------------------------- trees
const TREE = 'layout(location = 0) in vec3 a; layout(location = 1) in vec3 n; layout(location = 2) in vec3 c; layout(location = 3) in vec4 at; layout(location = 4) in vec4 how; uniform mat4 uVP; vec3 put(vec3 q) { float s = sin(how.y), k = cos(how.y); return vec3(k * q.x + s * q.z, q.y, k * q.z - s * q.x); }';
const TREE_VS = HEAD + TREE + `uniform float uTime, uWind; out vec3 p, N, col; out float top; void main() { vec3 q = put(a) * vec3(how.x * at.w, at.w, how.x * at.w); top = a.y; q.xz += a.y * a.y * .010 * uWind * sin(uTime * 1.4 + at.x * .3 + vec2(0., 1.5)) * .4; p = q + at.xyz; N = put(n); col = c * mix(vec3(1.), vec3(1.5, 1.22, .75), how.z); gl_Position = uVP * vec4(p, 1.); }`;
const TREE_FS = HEAD + LIGHT + `in vec3 p, N, col; in float top; out vec4 o; uniform float uClip; void main() { if (uClip > .5 && p.y < 0.) discard; vec3 v = normalize(uEye - p), n = normalize(N); float s = distance(p, uEye), leaf = noise(p.xz * 5. + p.y * 3.7) * .6 + noise(p.zy * 11.) * .4; if (abs(dot(n, v)) < .42 && leaf > .52 && top > .3) discard; float e = 1. - smoothstep(60., 300., s);
  n = normalize(n + e * .9 * (vec3(noise(p.yz * 6.), noise(p.xz * 6. + 9.), noise(p.xy * 6. + 5.)) - .5)); o = vec4(throughAir(shade(p, n, col * (.55 + .9 * leaf), 0., .85, 0., .45 + .55 * smoothstep(.2, 1., top)), p), 1.); }`;
const TREE_DEPTH_VS = HEAD + TREE + 'void main() { gl_Position = uVP * vec4(put(a) * vec3(how.x * at.w, at.w, how.x * at.w) + at.xyz, 1.); }';

// ---------------------------------------------------------------- structures
const KINDS = {plain: 0, concrete: 1, wood: 2, container: 3, house: 4, net: 5, lamp: 6, pipe: 7, asphalt: 8, cladding: 9, office: 10};
const MATERIALS = { // color, metal, roughness, kind
  concrete: [[.42, .41, .38], 0, .86, 'concrete'], steel: [[.30, .32, .34], .75, .45, 'plain'], steel_white: [[.68, .69, .68], 0, .45, 'plain'], steel_dark: [[.07, .075, .08], .5, .5, 'plain'], steel_black: [[.022, .023, .025], 0, .6, 'plain'],
  steel_yellow: [[.70, .42, .02], 0, .5, 'plain'], yellow: [[.72, .42, .015], 0, .45, 'plain'], white: [[.74, .74, .72], 0, .42, 'plain'], red: [[.48, .025, .018], 0, .42, 'plain'], green: [[.02, .22, .08], 0, .42, 'plain'], black: [[.02, .02, .022], 0, .5, 'plain'], blue: [[.03, .11, .27], 0, .42, 'plain'], orange: [[.70, .17, .02], 0, .45, 'plain'],
  rubber: [[.014, .014, .015], 0, .85, 'plain'], cable: [[.5, .5, .5], .6, .4, 'plain'], wood: [[.25, .17, .10], 0, .8, 'wood'], wood_dark: [[.10, .07, .045], 0, .85, 'wood'], pipe: [[.13, .12, .10], 0, .7, 'pipe'], wreck: [[.15, .10, .065], 0, .9, 'pipe'], net: [[.03, .04, .045], 0, .9, 'net'], lamp: [[1, .93, .8], 0, .4, 'lamp'],
  container_0: [[.30, .05, .035], 0, .55, 'container'], container_1: [[.03, .10, .22], 0, .55, 'container'], container_2: [[.05, .17, .11], 0, .55, 'container'], container_3: [[.50, .17, .04], 0, .55, 'container'], container_4: [[.42, .44, .45], 0, .55, 'container'], container_5: [[.10, .22, .33], 0, .55, 'container'],
  asphalt: [[.075, .076, .078], 0, .9, 'asphalt'], marking: [[.62, .62, .60], 0, .7, 'plain'], marking_yellow: [[.62, .40, .03], 0, .7, 'plain'], glass: [[.012, .018, .024], .2, .08, 'plain'], solar: [[.008, .014, .05], .3, .18, 'plain'], steel_blue: [[.04, .10, .19], .2, .5, 'plain'], bridge_grey: [[.34, .37, .39], .1, .5, 'plain'], bridge_red: [[.527, .037, .025], 0, .5, 'plain'],
  crane_blue: [[.025, .13, .36], 0, .42, 'plain'], crane_red: [[.46, .035, .02], 0, .42, 'plain'], crane_yellow: [[.72, .40, .015], 0, .42, 'plain'], crane_white: [[.70, .71, .70], 0, .42, 'plain'], cladding_white: [[.60, .61, .60], .1, .5, 'cladding'], cladding_grey: [[.28, .31, .33], .3, .45, 'cladding'], cladding_blue: [[.05, .13, .24], .1, .5, 'cladding'], office: [[.58, .57, .54], 0, .7, 'office'],
  car_0: [[.62, .63, .63], .3, .3, 'plain'], car_1: [[.03, .032, .036], .3, .25, 'plain'], car_2: [[.30, .31, .33], .6, .3, 'plain'], car_3: [[.36, .02, .015], .2, .25, 'plain'], car_4: [[.02, .07, .22], .3, .25, 'plain'], car_5: [[.70, .71, .70], .1, .3, 'plain'],
  house_0: [[.66, .62, .54], 0, .85, 'house'], house_1: [[.60, .50, .38], 0, .85, 'house'], house_2: [[.70, .69, .66], 0, .85, 'house'], house_3: [[.52, .33, .24], 0, .85, 'house']
};
const SOLID_VS = HEAD + `layout(location = 0) in vec3 a; layout(location = 1) in vec3 n; layout(location = 2) in vec3 c; layout(location = 3) in vec3 m; layout(location = 4) in vec2 t; uniform mat4 uVP, uModel; out vec3 p, N, col; flat out vec3 mat; out vec2 uv;
void main() { vec4 w = uModel * vec4(a, 1.); p = w.xyz; N = mat3(uModel) * n; col = c; mat = m; uv = t; gl_Position = uVP * w; }`;
const SOLID_FS = HEAD + LIGHT + `in vec3 p, N, col; flat in vec3 mat; in vec2 uv; out vec4 o; uniform float uClip;
void main() { if (uClip > .5 && p.y < 0.) discard; vec3 n = normalize(N), base = col; float rough = mat.y, metal = mat.x, glow = 0., ao = 1.; int kind = int(mat.z + .5); vec2 q = uv, px = fwidth(uv); float s = distance(p, uEye), fine = 1. - smoothstep(30., 160., s); vec3 side = normalize(abs(n.y) > .9 ? vec3(1., 0., 0.) : vec3(n.z, 0., -n.x));
  float wall = 1. - abs(n.y), low = smoothstep(.9, -.5, p.y) * smoothstep(-6., -.6, p.y), stain = fbm(vec2(q.x * .9, q.y * .12)) * wall;
  if (kind == 1) { vec2 g = abs(fract(q / vec2(3.6, 1.8)) - .5); float joint = smoothstep(.494, .499, max(g.x * 1., g.y)) * fine, hole = smoothstep(.05, .03, length(fract(q / vec2(1.2, .9)) - .5)) * wall * fine; base *= .72 + .42 * fbm(q * .7) + .10 * noise(q * 23.) * fine; base *= 1. - .22 * joint - .30 * hole - .16 * smoothstep(.45, .8, stain); rough = .9; }
  else if (kind == 2) { float k = floor(q.x / .16), f = fract(q.x / .16); base *= (.65 + .6 * hash(vec2(k, 3.))) * (.8 + .4 * fbm(vec2(q.x * 30., q.y * 1.5))) * mix(1., smoothstep(0., .06, min(f, 1. - f)), fine); }
  else if (kind == 3) { float w = q.x / .28 * 6.2832; fine = 1. - smoothstep(.10, .38, px.x / .28); if (wall > .5) n = normalize(n + side * clamp(cos(w) * 1.6, -.8, .8) * fine); ao = 1. - .25 * smoothstep(0., -1., sin(w)) * fine; base *= .75 + .4 * fbm(q * .8); base = mix(base, vec3(.16, .07, .035), smoothstep(.62, .80, fbm(q * 1.7 + col.xy * 50.)) * .7); }
  else if (kind == 4) { if (wall > .5) { vec2 c = q / vec2(2.6, 3.), f = fract(c) - .5; float win = step(max(abs(f.x) / .20, abs(f.y + .02) / .26), 1.), frame = step(max(abs(f.x) / .235, abs(f.y + .02) / .30), 1.); float near = 1. - smoothstep(90., 420., s); base *= .85 + .3 * fbm(q * .5); base = mix(base, vec3(.70), frame * .5 * near); base = mix(base, vec3(.05, .06, .07), win * mix(.45, 1., near)); if (win > .5) { rough = .12; metal = .15; } if (uNight > .5) { vec2 where = floor((p.xz - side.xz * f.x * 2.6) * .8) + 7. * floor(c.y); float r = hash(where); if (r > .62) { base = mix(base, vec3(1., .66, .34), win); glow = win * (.35 + 1.6 * hash(where + 5.)); metal = 0.; } } } else { base = mix(vec3(.32, .12, .07), vec3(.20, .08, .05), noise(q * vec2(1., 6.))); float w = q.x / .24 * 6.2832; n = normalize(n + vec3(.5 * cos(w), 0., 0.) * fine); } }
  else if (kind == 8) { float worn = fbm(q * .16), patch_ = step(.60, noise(floor(q / vec2(7., 3.6)) * 3.1)); base *= .70 + .55 * worn + .22 * (noise(q * 31.) - .5) * fine - .16 * patch_; base = mix(base, vec3(.02), .5 * smoothstep(.66, .82, fbm(q * .55 + 7.))); rough = .92 - .25 * smoothstep(.60, .75, worn); }
  else if (kind == 9) { float w = q.x / .32 * 6.2832; fine = 1. - smoothstep(.10, .38, px.x / .32); if (wall > .5) n = normalize(n + side * clamp(cos(w) * 1.4, -.7, .7) * fine); else n = normalize(n + side * clamp(cos(q.x / .4 * 6.2832) * 1.2, -.6, .6) * fine); base *= .86 + .22 * fbm(q * vec2(.6, .15)) - .18 * smoothstep(.5, .8, stain); base *= 1. - .25 * smoothstep(.03, .0, abs(fract(q.x / 6.) - .5) * 6. - .03) * fine; }
  else if (kind == 10) { if (wall > .5) { vec2 f = vec2(fract(q.x / 1.6), fract(q.y / 3.2)); float win = step(.06, f.x) * step(.30, f.y) * step(f.y, .86); base = mix(base * (.9 + .15 * fbm(q)), vec3(.02, .035, .045) * (.6 + .8 * hash(floor(q / vec2(1.6, 3.2)))), win); rough = mix(rough, .07, win); metal = .25 * win; if (uNight > .5) { vec2 room = floor(q / vec2(4.8, 3.2)); float r = hash(room + floor(n.xz * 3.)); if (r > .74) { base = mix(base, vec3(1., .90, .74), win); glow = win * (.8 + 1.4 * hash(room)); metal = 0.; } } } }
  else if (kind == 5) { vec2 f = abs(fract(q / .10) - .5); float a = mix(.18, step(.42, max(f.x, f.y)), 1. - smoothstep(3., 14., s)); if (a < fract(52.98 * fract(dot(gl_FragCoord.xy, vec2(.0671, .00584))))) discard; }
  else if (kind == 6) glow = uNight > .5 ? (rough < .405 ? 40. : 0.) : 2.; else if (kind == 7) { base *= .7 + .6 * fbm(q * 3.); base = mix(base, vec3(.07, .09, .05), smoothstep(.4, .7, fbm(q * 1.3))); } else base *= .88 + .2 * fbm(q * .6);
  // Marine growth near and below the water line
  float growth = smoothstep(.5, -.3, p.y + .35 * fbm(vec2(q.x * 1.5, 0.))) * step(-900., p.y); if (kind != 5 && kind != 6) { base = mix(base, mix(vec3(.055, .065, .03), vec3(.12, .115, .085), noise(q * 9.)) * (.6 + .6 * fbm(q * 4.)), growth * .85); rough = mix(rough, .75, growth); metal *= 1. - growth; }
  vec3 c = shade(p, n, base, metal, rough, glow, ao); c = uUnder > .5 ? throughWater(c, p) : throughAir(c, p); o = vec4(c, 1.); }`;

const inWorld = p => [p[1], -p[2], -p[0]]; // NED to the axes of the viewer
const land = {
  P: {body: program(BODY_VS, BODY_FS), depth: program(DEPTH_VS, DEPTH_FS), ground: program(GROUND_VS, GROUND_FS), solid: program(SOLID_VS, SOLID_FS), tree: program(TREE_VS, TREE_FS), treeDepth: program(TREE_DEPTH_VS, DEPTH_FS)},
  shadows: [2048, 2048].map(n => target(n, n, [], texture(n, n, 'depth', {compare: true}))), bed: disc(230, 260, .1, 2500), woods: [], terrain: null, terrainAt: [0, 0, 1, 0], groups: [],

  load(scene) {
    for (const g of this.groups) { discard(g.g); g.rotors.forEach(r => discard(r.g)); } this.woods.forEach(discard); discard(this.grid); if (this.terrain) gl.deleteTexture(this.terrain); // a scene of the editor is loaded many times
    this.depth = scene.seabed; shared.uBed = scene.seabed || 1e4;
    if (scene.terrain) {
      const t = scene.terrain, bytes = Uint8Array.from(atob(t.data), c => c.charCodeAt(0)), q = new Int16Array(bytes.buffer), h = Float32Array.from(q, x => x * t.scale), [ni, ei] = t.shape;
      this.terrain = texture(ei, ni, 'r32f', {data: h});
      this.heights = {h, ni, ei};
      this.terrainAt = [t.origin[0], t.origin[1], t.spacing, 1];
      // A fixed grid over the data, continued outwards with the height at its edge
      const line = (o, n) => { const a = []; for (const d of [9000, 3000, 1000, 300, 90, 25]) a.push(o - d); for (let i = 0; i < n; i++) a.push(o + i * t.spacing); for (const d of [25, 90, 300, 1000, 3000, 9000]) a.push(o + (n - 1) * t.spacing + d); return a; };
      const N = line(t.origin[0], ni), E = line(t.origin[1], ei), v = [], i = [];
      for (const n of N) for (const e of E) v.push(e, -n);
      for (let a = 0; a + 1 < N.length; a++) for (let b = 0; b + 1 < E.length; b++) { const k = a * E.length + b; i.push(k, k + 1, k + E.length, k + 1, k + E.length + 1, k + E.length); }
      this.grid = geometry(v, i, [2]);
    } else { this.grid = null; this.heights = null; this.terrainAt = [0, 0, 1, 0]; } if (!scene.terrain) this.terrain = texture(1, 1, 'r32f', {data: new Float32Array([-(scene.seabed || 0)])});
    this.stones = scene.stones || []; const ends = new Float32Array(128), widths = new Float32Array(32); // breakwaters: from north, east to the axes here
    this.stones.forEach(([n, e, m, f, w], k) => { ends.set([e, -n, f, -m], 4 * k); widths[k] = w; });
    Object.assign(shared, {uTerrain: this.terrain, uTerrainAt: this.terrainAt, uStone: ends, uStoneWidth: widths, uStones: this.stones.length});
    this.groups = (scene.structures || []).map(s => ({...s, g: this.build(s.parts), floating: s.parts.some(p => p.floating), rotors: s.parts.filter(p => p.shape === 'rotor').map(r => ({...r, g: this.rotor(r)})), at: inWorld(s.parts[0].center || s.parts[0].a)}));
    this.plant(scene);
    this.reach = this.groups.length ? clamp(Math.max(...this.groups.map(g => Math.hypot(g.at[0], g.at[2]))) + 60, 60, 420) : 0;
  },
  heightAt(x, z) { // height of the ground, viewer axes
    if (!this.heights) return this.depth ? -this.depth : -1e9; const {h, ni, ei} = this.heights, [n0, e0, d] = this.terrainAt, a = clamp((-z - n0) / d, 0, ni - 1.001), b = clamp((x - e0) / d, 0, ei - 1.001), i = Math.floor(a), j = Math.floor(b), f = a - i, g = b - j, q = (r, c) => h[(i + r) * ei + j + c];
    return (q(0, 0) * (1 - f) + q(1, 0) * f) * (1 - g) + (q(0, 1) * (1 - f) + q(1, 1) * f) * g;
  },
  // Trees on the land, in groups, not on steep ground and not close to houses. They are only for the picture.
  plant(scene) {
    this.woods = []; if (!scene.terrain) return; let seed = 7; const random = () => { seed = Math.imul(seed ^ seed >>> 15, 2246822519) + 1 | 0; let t = Math.imul(seed ^ seed >>> 7, 3266489917); t ^= t >>> 16; return (t >>> 0) / 4294967296; };
    const lattice = (i, j) => { const s = Math.sin(i * 127.1 + j * 311.7) * 43758.5453; return s - Math.floor(s); }, noise = (x, y) => { const i = Math.floor(x), j = Math.floor(y), f = smooth(0, 1, x - i), g = smooth(0, 1, y - j); return (lattice(i, j) * (1 - f) + lattice(i + 1, j) * f) * (1 - g) + (lattice(i, j + 1) * (1 - f) + lattice(i + 1, j + 1) * f) * g; };
    const solid = this.groups.flatMap(g => g.parts.filter(p => p.shape === 'box').map(p => [...inWorld(p.center), .5 * Math.hypot(p.size[0], p.size[1]) + 3])), {ni, ei} = this.heights, [n0, e0, d] = this.terrainAt, lists = [[], []], wanted = clamp(ni * ei * d * d / 170, 0, 9000);
    for (let k = 0; k < 60000 && lists[0].length + lists[1].length < 8 * wanted; k++) {
      const x = e0 + random() * (ei - 1) * d, z = -(n0 + random() * (ni - 1) * d), h = this.heightAt(x, z); if (h < 2.4 || this.stones.some(([n, e, m, f, w]) => { const u = m - n, v = f - e, k = clamp(((-z - n) * u + (x - e) * v) / Math.max(u * u + v * v, 1e-6), 0, 1); return Math.hypot(-z - n - k * u, x - e - k * v) < w + 2; })) continue; const wood = .65 * noise(x / 46, z / 46) + .35 * noise(x / 13 + 9, z / 13); if (random() > smooth(.46, .68, wood) + .03) continue;
      if (Math.hypot(this.heightAt(x + 2, z) - this.heightAt(x - 2, z), this.heightAt(x, z + 2) - this.heightAt(x, z - 2)) > 2.6 || solid.some(s => Math.hypot(s[0] - x, s[2] - z) < s[3])) continue;
      const pine = noise(x / 90 + 40, z / 90) + .25 * random() > .62; lists[pine ? 1 : 0].push(x, h - .15, z, (pine ? 6 : 4.2) * (.65 + .8 * random()), .8 + .45 * random(), 6.283 * random(), random() ** 2, 0);
    }
    this.woods = lists.map((l, i) => instanced(this.tree(i === 1), new Float32Array(l), 8, 3));
  },
  tree(pine) { // height 1
    const v = [], i = [], bark = [.10, .075, .05], add_ = (p, n, c) => { v.push(...p, ...unit(n), ...c); return v.length / 9 - 1; };
    const cone = (y0, y1, r0, r1, c, n, wave) => { const b = v.length / 9; for (let k = 0; k <= n; k++) { const t = 2 * Math.PI * k / n, w = 1 + wave * Math.sin(k * 2.4) , q = [Math.cos(t), Math.sin(t)]; add_([q[0] * r0 * w, y0 - (wave ? .035 * (k % 2) : 0), q[1] * r0 * w], [q[0], .45, q[1]], c); add_([q[0] * r1, y1, q[1] * r1], [q[0], .45, q[1]], c); if (k < n) i.push(b + 2 * k, b + 2 * k + 2, b + 2 * k + 1, b + 2 * k + 1, b + 2 * k + 2, b + 2 * k + 3); } };
    cone(0, pine ? .3 : .45, .035, .022, bark, 5, 0);
    if (pine) { for (let k = 0; k < 5; k++) cone(.14 + .16 * k, .42 + .147 * k, .25 - .045 * k, .012, [.020, .040, .018], 9, .22); return geometry(v, i, [3, 3, 3]); }
    for (const [x, y, z, r] of [[0, .66, 0, .33], [.17, .52, .08, .22], [-.15, .55, -.11, .23]]) { const b = v.length / 9, R = 6, C = 9; for (let a = 0; a <= R; a++) for (let c = 0; c <= C; c++) { const f = Math.PI * a / R, t = 2 * Math.PI * (c % C) / C, q = [Math.sin(f) * Math.cos(t), Math.cos(f), Math.sin(f) * Math.sin(t)], w = 1 + .20 * Math.sin(7 * q[0] + 3 * x * 40) * Math.cos(6 * q[2] + 5 * q[1]); add_([x + r * w * q[0], y + .88 * r * w * q[1], z + r * w * q[2]], q, [.032, .058, .016]); if (a < R && c < C) { const k = b + a * (C + 1) + c; i.push(k, k + 1, k + C + 1, k + 1, k + C + 2, k + C + 1); } } }
    return geometry(v, i, [3, 3, 3]);
  },
  trees(prog, VP, clip) { if (!this.woods.length) return; use(prog, {uVP: VP, uClip: clip ? 1 : 0}); this.woods.forEach(draw); },
  vertex: (m, p, n, c, k, u) => { m.v.push(...p, ...n, ...c[0], c[1], c[2], KINDS[c[3]], u[0], u[1]); return m.v.length / 14 - 1; },
  build(parts) {
    const m = {v: [], i: []};
    for (const p of parts) {
      if (p.shape === 'rotor') continue;
      const c = MATERIALS[p.material] || (p.material.startsWith('lamp') ? [MATERIALS.lamp[0], 0, .41, 'lamp'] : MATERIALS.concrete); // colored lamps shine with lights.js at night
      if (p.shape === 'box') { this.box(m, p, c); if (p.material.startsWith('house')) this.roof(m, p); } else this.tube(m, p, c);
    }
    return m.i.length ? geometry(m.v, m.i, [3, 3, 3, 3, 2]) : null;
  },
  box(m, p, c) { // with chamfered edges
    const [cy, sy, cp, sp] = [Math.cos(p.yaw), Math.sin(p.yaw), Math.cos(p.pitch), Math.sin(p.pitch)], R = p.axes || [[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0, cp]], h = p.size.map(x => x / 2), b = Math.min(.05, .12 * Math.min(...p.size));
    const turn = q => [0, 1, 2].map(r => R[r][0] * q[0] + R[r][1] * q[1] + R[r][2] * q[2]), at = q => inWorld(add(p.center, turn(q))), dir = q => unit(inWorld(turn(q)));
    const face = (pts, n, flat) => { const N = dir(n), k = pts.map(q => this.vertex(m, at(q), N, c, 0, flat(q))); const a = pts.map(at), w = dot(cross(sub(a[1], a[0]), sub(a[2], a[0])), N) > 0; for (let j = 1; j + 1 < k.length; j++) m.i.push(...(w ? [k[0], k[j], k[j + 1]] : [k[0], k[j + 1], k[j]])); };
    for (let a = 0; a < 3; a++) { const u = (a + 1) % 3, v = (a + 2) % 3, flat = a === 2 ? q => [q[0], q[1]] : q => [a === 0 ? q[1] : q[0], -q[2] + h[2]];
      for (const s of [-1, 1]) { const q = (x, y) => { const o = [0, 0, 0]; o[a] = s * h[a]; o[u] = x * (h[u] - b); o[v] = y * (h[v] - b); return o; }, n = [0, 0, 0]; n[a] = s; face([q(-1, -1), q(1, -1), q(1, 1), q(-1, 1)], n, flat);
        for (const t of [-1, 1]) { const e = (k, w) => { const o = [0, 0, 0]; o[a] = s * (k ? h[a] - b : h[a]); o[u] = t * (k ? h[u] : h[u] - b); o[v] = w * (h[v] - b); return o; }, g = [0, 0, 0]; g[a] = s; g[u] = t; face([e(0, -1), e(0, 1), e(1, 1), e(1, -1)], g, flat); } } }
    for (let k = 0; k < 8; k++) { const s = [k & 1 ? 1 : -1, k & 2 ? 1 : -1, k & 4 ? 1 : -1]; face([0, 1, 2].map(a => s.map((x, j) => x * (j === a ? h[j] : h[j] - b))), s, q => [q[0], q[1]]); }
  },
  roof(m, p) { // hipped roof with eaves, only for the picture
    const c = Math.cos(p.yaw), s = Math.sin(p.yaw), long = p.size[0] >= p.size[1], a = Math.max(p.size[0], p.size[1]) / 2 + .5, b = Math.min(p.size[0], p.size[1]) / 2 + .5, h = .55 * b, top = p.center[2] - p.size[2] / 2, tone = [[.27, .095, .055], 0, .8, 'house'];
    const at = (x, y, z) => { const [u, v] = long ? [x, y] : [y, x]; return inWorld([p.center[0] + c * u - s * v, p.center[1] + s * u + c * v, top - z]); }, r = a - .75 * b;
    for (const f of [[[-a, -b, 0], [a, -b, 0], [r, 0, h], [-r, 0, h]], [[a, b, 0], [-a, b, 0], [-r, 0, h], [r, 0, h]], [[a, -b, 0], [a, b, 0], [r, 0, h]], [[-a, b, 0], [-a, -b, 0], [-r, 0, h]]]) { const q = f.map(e => at(...e)); let n = unit(cross(sub(q[1], q[0]), sub(q[2], q[0]))); if (n[1] < 0) n = mulS(n, -1); const k = q.map((e, i) => this.vertex(m, e, n, tone, 0, [f[i][0], f[i][1]])); for (let i = 1; i + 1 < k.length; i++) m.i.push(k[0], k[i], k[i + 1]); }
  },
  tube(m, p, c) {
    const a = inWorld(p.a), b = inWorld(p.b), d = unit(sub(b, a)), L = Math.hypot(...sub(b, a)), x = unit(cross(Math.abs(d[1]) < .9 ? [0, 1, 0] : [1, 0, 0], d)), y = cross(d, x), n = clamp(Math.round(10 + 9 * Math.sqrt(p.radius)), 8, 48), lean = (p.radius - p.top) / L, rows = Math.max(1, Math.min(12, Math.round(L / 8))), base = m.v.length / 14;
    for (let r = 0; r <= rows; r++) for (let k = 0; k <= n; k++) { const t = 2 * Math.PI * k / n, e = add(mulS(x, Math.cos(t)), mulS(y, Math.sin(t))), R = p.radius + (p.top - p.radius) * r / rows; this.vertex(m, add(add(a, mulS(d, L * r / rows)), mulS(e, R)), unit(add(e, mulS(d, lean))), c, 0, [t * p.radius, L * r / rows]); if (r < rows && k < n) { const q = base + r * (n + 1) + k; m.i.push(q, q + 1, q + n + 1, q + 1, q + n + 2, q + n + 1); } }
    if (p.material === 'net') return;
    for (const [o, R, s] of [[a, p.radius, -1], [b, p.top, 1]]) { const k0 = this.vertex(m, o, mulS(d, s), c, 0, [0, 0]); for (let k = 0; k <= n; k++) { const t = 2 * Math.PI * k / n, e = add(mulS(x, Math.cos(t)), mulS(y, Math.sin(t))); this.vertex(m, add(o, mulS(e, R)), mulS(d, s), c, 0, [R * Math.cos(t), R * Math.sin(t)]); if (k < n) m.i.push(...(s > 0 ? [k0, k0 + k + 1, k0 + k + 2] : [k0, k0 + k + 2, k0 + k + 1])); } }
  },
  rotor(r) { // three blades and a nose, turning about the x axis of the turbine
    const m = {v: [], i: []}, R = r.radius, c = MATERIALS.white, S = 14;
    for (let b = 0; b < 3; b++) for (let k = 0; k <= S; k++) { const s = k / S, q = 1.5 + (R - 1.5) * s, chord = s < .2 ? 3.2 + (4.6 - 3.2) * s / .2 : 4.6 * Math.pow(1 - (s - .2) / .8, .75) * .85 + .5, thick = s < .2 ? 3.2 * (1 - s / .2) + .9 * s / .2 : .19 * chord, twist = .23 * (1 - s) ** 2 + .02, t = 2 * Math.PI * b / 3, base = m.v.length / 14;
      for (let j = 0; j <= 16; j++) { const a = 2 * Math.PI * j / 16, w = [Math.sin(a) * thick / 2, Math.cos(a) * chord / 2 + .18 * chord], y = w[1] * Math.cos(twist) - w[0] * Math.sin(twist), x = w[1] * Math.sin(twist) + w[0] * Math.cos(twist), n = [Math.sin(a), Math.cos(a) * thick / chord], spin = (u, z) => [Math.cos(t) * u - Math.sin(t) * z, Math.sin(t) * u + Math.cos(t) * z], P = spin(y, q), N = spin(n[1], 0); this.vertex(m, inWorld([x, P[0], P[1]]), unit(inWorld([n[0], N[0], N[1]])), c, 0, [j, q]); if (k < S && j < 16) { const e = base + j; m.i.push(e, e + 1, e + 17, e + 1, e + 18, e + 17); } } }
    this.tube(m, {a: [-2.2, 0, 0], b: [.8, 0, 0], radius: 1.8, top: 1.7, material: 'white'}, c); this.tube(m, {a: [.8, 0, 0], b: [2.6, 0, 0], radius: 1.7, top: .3, material: 'white'}, c);
    return geometry(m.v, m.i, [3, 3, 3, 3, 2]);
  },
  // Model matrix of a structure. Buoys follow the waves in the picture.
  pose(g, elevation) {
    if (!g.floating || g.type === 'net_pen') return M4.identity;
    const [x, , z] = g.at, h = elevation(x, z), sx = (elevation(x + .8, z) - elevation(x - .8, z)) / 1.6, sz = (elevation(x, z + .8) - elevation(x, z - .8)) / 1.6, up = unit([-sx * .8, 1, -sz * .8]), a = unit(cross(up, [0, 0, 1])), b = cross(a, up);
    const R = [...a, 0, ...up, 0, ...mulS(b, 1), 0], o = [x, h * .9, z], q = sub(o, [a[0] * x + b[0] * z, a[1] * x + b[1] * z, a[2] * x + b[2] * z]);
    return new Float32Array([...R, ...q, 1]);
  },
  structures(prog, VP, now, elevation, clip) {
    use(prog, {uVP: VP, uClip: clip ? 1 : 0});
    for (const g of this.groups) { set('uModel', this.pose(g, elevation)); if (g.g) draw(g.g);
      for (const r of g.rotors) { const t = -now * r.rpm * Math.PI / 30, c = Math.cos(t), s = Math.sin(t), cy = Math.cos(r.yaw), sy = Math.sin(r.yaw), col = q => inWorld([cy * q[0] - sy * q[1], sy * q[0] + cy * q[1], q[2]]); // columns: images of the viewer axes
        const E = col([0, c, s]), U = mulS(col([0, -s, c]), -1), S = mulS(col([1, 0, 0]), -1); set('uModel', new Float32Array([...E, 0, ...U, 0, ...S, 0, ...inWorld(r.center), 1])); draw(r.g); } }
  },
  ground(VP, eye, clip, swash) {
    if (!this.depth && !this.grid) return;
    use(this.P.ground, {uVP: VP, uGridCenter: [eye[0], eye[2]], uTerrain: this.terrain, uTerrainAt: this.terrainAt, uBed: this.depth || 0, uFixed: this.grid ? 1 : 0, uClip: clip ? 1 : 0, uSwash: swash});
    draw(this.grid || this.bed);
  },
  // Shadow maps: one around the selected vehicle and one for the structures.
  sunlight(center, radius, far, sun, drawBodies, now, elevation) {
    const up = Math.abs(sun[1]) > .98 ? [1, 0, 0] : [0, 1, 0]; gl.enable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.colorMask(false, false, false, false);
    [[center, radius], [[0, 0, 0], Math.max(this.reach, far)]].forEach(([at, r], i) => { const M = M4.mul(M4.ortho(r, 1, 4 * r + 260), M4.lookAt(add(at, mulS(sun, 2 * r + 130)), at, up)); shared['uSun' + i] = M; into(this.shadows[i]); gl.clear(gl.DEPTH_BUFFER_BIT); use(this.P.depth, {uVP: M}); drawBodies(this.P.depth, M); if (this.groups.length) this.structures(this.P.depth, M, now, elevation, false); if (i) this.trees(this.P.treeDepth, M, false); shared['uShadow' + i] = this.shadows[i].depth; });
    gl.colorMask(true, true, true, true);
  }
};
