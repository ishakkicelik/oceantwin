// The sea for a camera under water: how deep it is, the light of the sun behind the waves, the lamps of the vehicles, the haze.
// Depth of the camera below the surface above it, negative in air
float depthOf(vec3 eye, float t) { if (eye.z > 20.) return -eye.z; vec3 D; vec2 g; float B; waves(eye.xy, t, .1, D, g, B); float h = D.z * chart(eye.xy).g; returned(eye.xy, t, .1, h, g); kelvin(eye.xy, .1, h, g); return h - eye.z; }
#ifdef FRAGMENT
// Two numbers for each lamp. Place and strength (light on a surface at 1 m on the axis, in the unit of SUN_LIGHT), direction and
// width: the strength at the angle a is cos(a)^width
uniform vec4 uLamp[2 * LAMPS];
const vec3 PATH = ABSORB + .75 * SCATTER;  // loss of a picture on its way to the camera
const vec3 SPREAD = ABSORB + .35 * SCATTER; // loss of the light of a wide lamp, most of what is scattered still goes ahead (assumed)
vec3 sunDown() { return -refract(-SUN, vec3(0., 0., 1.), .7463); } // from a point under water towards the sun
float grain() { return fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(.06711056, .00583715)))); }
// The colors of a camera overlap: light of 480 nm, which goes deepest, is not pure blue but has about a third of its strength in
// green as well (colors of the CIE for 480 to 490 nm). White stays white
vec3 blend(vec3 c) { return vec3(c.r, mix(c.g, c.b, .33), mix(c.b, c.g, .05)); }
float narrow(float c, float width) { return c > 0. ? pow(c, width) : 0.; }
// The camera chooses its exposure and its white balance. In shallow water both follow the daylight, in the dark the lamps, with up
// to 3000 times the exposure in air. A dark scene stays a little darker (chosen). The strongest color of the daylight becomes 1.7
// times as bright as in air, because most of the picture is dark water. A camera next to a lamp sees things that are farther from
// the lamp, and one that looks into a lamp closes its iris (numbers chosen). WHITE: 0: colors as they are, 1: a white plate 2 m from the
// camera becomes grey (up to 6 times more red)
vec3 lens(float depth, vec3 eye) { vec3 L = .95 * blend(exp(-attenuation() * max(depth, 0.))), C = blend(exp(-attenuation() * max(depth, 0.) - 2. * PATH)); float lamps = 0.;
  for (int k = 0; k < LAMPS; k++) { vec3 o = uLamp[2 * k].xyz - eye; float far = length(o), at = uLamp[2 * k].w <= 0. ? 0. : narrow(-dot(o, uLamp[2 * k + 1].xyz) / max(far, 1e-3), uLamp[2 * k + 1].w);
    lamps += uLamp[2 * k].w * (1. + 4. * at * smoothstep(.5, 1.5, far)) / (14. - 10. * smoothstep(.3, 1.5, far) + far * far); } lamps /= dot(daylight(), vec3(.21, .72, .07));
  float most = max(L.r, max(L.g, L.b)); C = C / max(C.r, max(C.g, C.b)) * most + lamps; most += lamps;
  return min(1.7 / pow(most, .92), 3000.) * pow(min(max(C.r, max(C.g, C.b)) / C, vec3(6.)), vec3(WHITE)); }
// Picture of the camera, with a little more contrast than in air (chosen, as most cameras under water do)
vec3 shown(vec3 c, vec3 open) { c = blend(max(c, 0.)) * open; return display(c * pow(clamp(dot(c, vec3(.21, .72, .07)) / .18, 1e-4, 1.6), .28)); }
// Light of the sun that the waves focus, from rays that gazebo.py followed through the waves to eight depths. The first four are in
// the first set of pictures, NET: side of the two sets in m, time in s. p: place, d: depth, px: size of a point of the picture
uniform sampler2D uCaustic;
float moments(vec2 p, float d, float px, float deep, float phase) { float tile = mix(NET.x, NET.y, deep), lod = min(max(log2(px * 256. / tile), 0.), 4.), f = fract(uTime / mix(NET.z, NET.w, deep) + phase) * 32., i = floor(f), k = mod(i + 1., 32.);
  vec4 w = max(1. - abs(clamp(log2(d / mix(.4, 3.2, deep)), 0., 3.) - vec4(0., 1., 2., 3.)), 0.); vec2 u = fract((p - DRIFT * uTime) / tile) * 256. + 8.;
  vec4 a = textureLod(uCaustic, (vec2(mod(i, 8.), floor(i / 8.) + 4. * deep) * 272. + u) / 2176., min(lod, 3.)), b = textureLod(uCaustic, (vec2(mod(k, 8.), floor(k / 8.) + 4. * deep) * 272. + u) / 2176., min(lod, 3.));
  return mix(dot(w * mix(NET_LOW0, NET_LOW1, deep) + w * mix(NET_SPAN0, NET_SPAN1, deep) * mix(a, b, f - i), vec4(1.)), 1., smoothstep(2.5, 4., lod)); }
float fading(float d) { return smoothstep(0., .4, d) * exp(-.15 * max(d - 25.6, 0.)); } // near the surface and far below it the light is even
float caustic(vec2 p, float d, float px) { vec3 l = sunDown(); p += l.xy / l.z * d; float phase = 1.7 * noise(p * .055); return mix(1., mix(moments(p, d, px, 0., phase), moments(p, d, px, 1., phase), smoothstep(2.6, 3.8, d)), fading(d)); }
// Scattering per unit of solid angle, c: cosine of the turn (Henyey and Greenstein, mean cosine .924 as measured by Petzold)
float turned_(float c) { return .1462 / (4. * PI * pow(max(1.8538 - 1.848 * c, 1e-3), 1.5)); }
// Light of the lamps on a surface. shine: exponent of a small highlight, 0 for none
vec3 lampLight(vec3 p, vec3 n, vec3 V, float shine, out vec3 bright) { vec3 E = vec3(0.); bright = vec3(0.);
  for (int k = 0; k < LAMPS; k++) { vec4 a = uLamp[2 * k], b = uLamp[2 * k + 1]; if (a.w <= 0.) continue; vec3 v = a.xyz - p; float r = length(v); v /= r;
    vec3 e = a.w * narrow(dot(-v, b.xyz), b.w) * max(dot(n, v), 0.) / (r * r + .002) * exp(-SPREAD * r); E += e; bright += e * pow(max(dot(n, normalize(v + V)), 0.), shine) * (shine + 8.) / (8. * PI); }
  return E; }
vec3 hash3(vec3 i) { vec2 q = i.xy + i.z * vec2(37., 101.); return vec3(hash(q), hash(q + 517.), hash(q + 1291.)); }
// What the water between the eye and a point adds to the picture, s: distance. T: what it leaves of the light from there
vec3 haze(vec3 eye, vec3 d, float s, float depth, out vec3 T) {
  vec3 K = attenuation(), l = sunDown(); T = exp(-PATH * s); vec3 sum = waterGlow(d, depth) * (1. - exp(-max(PATH - K * d.z, .2 * ABSORB) * s)); float j = grain();
  // Rays of the sun between the waves
  float end = min(s, 26.), c = max(dot(d, l), 0.), ahead = (.02 + .30 * pow(c, 5.) + .05 * pow(c, 1.5)) * .8; if (d.z > .01) end = min(end, depth / d.z);
  vec2 q0 = eye.xy + l.xy / l.z * depth, q1 = d.xy - l.xy / l.z * d.z; float phase = 1.7 * noise((q0 + q1 * .3 * end) * .055);
  if (depth < 40.) for (int i = 0; i < 14; i++) { float x = (float(i) + j) / 14., t = end * x * x, z = max(depth - d.z * t, .05); sum += exp(-PATH * t - K * z) * SCATTER * SUN_LIGHT * (end * x / 7. * ahead * fading(z) * (moments(q0 + q1 * t, z, .03 + .05 * t, step(3.2, z), phase) - 1.)); }
  // Light of the lamps that the water sends back, with samples at equal angles seen from the lamp (Kulla and Fajardo 2012), and
  // more of them where the light has to turn only a little
  for (int k = 0; k < LAMPS; k++) { vec4 a = uLamp[2 * k], b = uLamp[2 * k + 1]; if (a.w <= 0.) continue; vec3 o = a.xyz - eye; float m = dot(o, d), h = sqrt(max(dot(o, o) - m * m, 4e-4)), a0 = asinh((atan(-m / h) + .5 * PI) / .08), a1 = asinh((atan((s - m) / h) + .5 * PI) / .08);
    for (int i = 0; i < 8; i++) { float w = mix(a0, a1, (float(i) + .5) / 8.), turn = .08 * sinh(w), t = m + h * tan(turn - .5 * PI); vec3 q = d * t - o; float r = length(q); q /= r; sum += exp(-SPREAD * r - PATH * t) * SCATTER * (a.w * narrow(dot(q, b.xyz), b.w) * turned_(cos(turn)) * .08 * cosh(w) * (a1 - a0) / (8. * h)); }
    if (m > 0. && s > m - .06) sum += exp(-PATH * m) * a.w * narrow(-dot(d, b.xyz), b.w) * 900. * exp(-h * h / 2e-4); } // the lamp itself
  // Small things that float in the water. Each shell around the eye has its own grid, which moves with the current
  float most = 0., far = 0.;
  for (int i = 0; i < 9; i++) { float r = .30 * pow(1.42, float(i)), g = .30 * r + .03; vec3 q = eye + d * r - vec3(DRIFT * uTime, -.004 * uTime) + float(i) * 7.3, cell = floor(q / g), u = hash3(cell);
    vec3 w = (cell + .5 + .5 * (u - .5)) * g - q; float off = length(w - d * dot(w, d)), px = r * .0011, size = .0003 + .0009 * u.y * u.y * u.y, soft = size + 1.6 * px, f = .4 * exp(-3. * off * off / (soft * soft)) * size * size / (soft * soft) * step(r, s) * step(u.x, SNOW); if (f > most) { most = f; far = r; } }
  if (most > .003) { vec3 none, p = eye + d * far; sum += exp(-PATH * far) * most * .5 / PI * (.35 * lightAt(depth - d.z * far) + lampLight(p, -d, -d, 1., none)); }
  return sum; }
float shade_ = 1.; // sunlight that vehicles leave for the ground, see seabed.frag.glsl
// A solid surface under water. n: normal, V: to the eye, z: depth of the point, px: size of a point of the picture there
vec3 wetSurface(vec3 p, vec3 n, vec3 V, float z, float px, vec3 base, float metal, float rough) {
  if (dot(n, V) < 0.) n = normalize(n - 1.02 * V * dot(n, V)); vec3 l = sunDown(), Kz = .95 * exp(-attenuation() * max(z, 0.)), bright; float shine = clamp(2. / max(rough * rough * rough * rough, 1e-3) - 2., 1., 400.);
  float beam = exp(-.12 * SCATTER.g * max(z, 0.)); // part of the sunlight that still comes from the direction of the sun (assumed)
  vec3 E = SUN_LIGHT * SUN.z * Kz * (beam * max(dot(n, l), 0.) / max(l.z, .3) * caustic(p.xy, z, px) * shade_), lamp = lampLight(p, n, V, shine, bright), F = mix(vec3(.008), base, metal);
  vec3 around = mix(waterGlow(vec3(0., 0., -1.), z) * 2.2, (SKY_LIGHT + SUN_LIGHT * SUN.z * (1.12 - beam)) * Kz / PI, pow(.5 + .5 * n.z, 1.4));
  return base * (1. - metal) * ((E + lamp) / PI + around) + F * (bright + E * pow(max(dot(n, normalize(l + V)), 0.), shine) * (shine + 8.) / (8. * PI) + waterGlow(reflect(-V, n), z) * (1. + 2. * metal)); }
#endif
