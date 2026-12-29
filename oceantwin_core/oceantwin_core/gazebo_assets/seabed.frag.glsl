#define FRAGMENT
vulkan_layout( location = 0 ) in block { vec3 world; float depth; } inPs;
vulkan_layout( location = 0 ) out vec4 fragColour;
uniform vec3 camera_position; uniform float uTime;
//COMMON
//UNDER
// The ground under water, with the height that the sonar and the DVL see too. Sand, stones and colors are made for the picture.
// Stones and shells: y: 0 to 1 inside, z: random number of the stone, w: how much light it takes from the sand around it. One in
// each cell of the size a, many: part of the cells that have one. h: height at q and at the distance e to the east and to the north
vec4 stones(vec2 q, float a, float many, float e, out vec3 h) { q /= a; e /= a; h = vec3(0.); vec2 i = floor(q); vec4 best = vec4(0.);
  for (int n = 0; n < 9; n++) { vec2 c = i + vec2(n % 3 - 1, n / 3 - 1); vec4 u = random4(c + 11.), o = random4(c + 71.); if (u.x > many) continue;
    vec2 w = q - c - .5 - .6 * (o.xy - .5); float b = 6.28 * u.y, r = .07 + .36 * pow(u.z, 2.2); if (length(w) > 3. * r + e) continue; mat2 m = mat2(cos(b), -sin(b), sin(b), cos(b)); float wide = 1.1 + .8 * u.w;
    for (int j = 0; j < 3; j++) { vec2 x = m * (w + e * vec2(j == 1, j == 2)); x.y *= wide; vec2 d = x / max(length(x), 1e-4);
      float s = length(x) / r * (.78 + .30 * noise(d * 1.6 + c * 3.7) + .18 * noise(d * 4.1 + c * 1.3)), top = s < 1. ? sqrt(1. - s * s) * r * (.55 + .7 * noise((x / r + c) * 2.3)) : 0.;
      if (j == 0) { best.w = max(best.w, smoothstep(1.5, .9, s)); if (top > h.x) best.yz = vec2(smoothstep(1., .85, s), o.z); } h[j] = max(h[j], top); } }
  h *= a; return best; }
// Sand with the ripples that waves make: their crests lie across the waves, and they need a speed of the water near the ground of
// about .15 m/s. SWELL: direction of the waves, wave number, speed of the water at the surface. Length and height are chosen
float sand(vec2 q, float far, float rippled) { vec2 w = q + .35 * vec2(fbm(q * .5), fbm(q * .5 + 7.)); float x = dot(w, SWELL.xy) * 18. + 1.2 * fbm(q * 1.3); return (.026 * pow(.5 + .5 * sin(x), 1.5) * rippled + .005 * noise(q * 22.)) * far + .06 * fbm(q * 1.4); }
float rock(vec2 q) { return .42 * fbm(q * .9 + 3.) + .10 * fbm(q * 3.7) + .03 * noise(q * 17.); }
// Heights at q and at the distance e to the east and to the north. a, b: large and small stones
vec3 relief(vec2 q, float e, float far, float stony, float near, float depth, out vec4 a, out vec4 b) {
  float group = smoothstep(.42, .66, fbm(q * .35 + 60.)), rippled = smoothstep(.12, .30, SWELL.w * exp(-SWELL.z * depth)) * smoothstep(.30, .62, fbm(q * .13 + 9.)); vec3 h, small = vec3(0.);
  a = stones(q, 1.3, .55 * group, e, h); b = vec4(0.); if (near > 0.) b = stones(q + 40., .19, .04 + .5 * group, e, small); h = .75 * h + .6 * near * small;
  for (int j = 0; j < 3; j++) { vec2 p = q + e * vec2(j == 1, j == 2); if (stony < 1.) h[j] += (1. - stony) * sand(p, far, rippled); if (stony > 0.) h[j] += stony * rock(p); }
  return h; }
// Shadows of the vehicles near the camera, each one an ellipse of its length and beam. The water scatters the sunlight, so the edge
// is soft and the shadow is weak when the vehicle is far above the ground. A frame lets a part of the light through (chosen)
uniform vec4 uBody[8];
float shade(vec3 p) { vec3 l = sunDown(); float light = 1.; for (int k = 0; k < 4; k++) { vec4 a = uBody[2 * k], b = uBody[2 * k + 1]; if (b.x <= 0.) continue; float t = dot(a.xyz - p, l); if (t < 0.) continue; vec2 w = p.xy + l.xy / l.z * (a.z - p.z) - a.xy; w = vec2(cos(a.w) * w.x + sin(a.w) * w.y, cos(a.w) * w.y - sin(a.w) * w.x);
    vec2 half_ = .5 * b.xy, soft = vec2(.02 + t * (.005 + .10 * (1. - exp(-.3 * SCATTER.g * t)))), wide = sqrt(half_ * half_ + 2. * soft * soft); float cover = half_.x * half_.y / (wide.x * wide.y), edge = clamp(2. * soft.x / min(half_.x, half_.y), .15, 1.); light *= 1. - .85 * cover * smoothstep(1. + edge, 1. - edge, length(w / wide)); }
  return light; }
void main() {
  vec3 p = inPs.world; if (p.z > -.12) discard; vec2 q = p.xy; vec3 V = camera_position - p; float s = length(V), e = .008 + s * .0015, far = 1. - smoothstep(14., 60., s), near = 1. - smoothstep(6., 14., s), z = inPs.depth + camera_position.z - p.z; V /= s;
  vec2 cell = CHART.z > 0. ? 1. / (CHART.zw * (CHART_SIZE - 1.)) : vec2(1.); vec3 big = normalize(vec3((chart(q - vec2(cell.x, 0.)).r - chart(q + vec2(cell.x, 0.)).r) / (2. * cell.x), (chart(q - vec2(0., cell.y)).r - chart(q + vec2(0., cell.y)).r) / (2. * cell.y), 1.));
  float stony = smoothstep(.72, .90, 1. - big.z + .62 * fbm(q * .21 + 40.) + .30 * noise(q * .9)); vec4 a, b;
  vec3 h = relief(q, e, far, stony, near, z, a, b);
  vec3 n = normalize(big / big.z + vec3(h.x - h.yz, 0.) / e); float dark = smoothstep(.45, .75, fbm(q * .16 + 4.));
  vec3 base = mix(vec3(.44, .36, .25), vec3(.24, .21, .15), dark) * (.8 + .4 * fbm(q * 5.)) * (.9 + .2 * noise(q * 90.) * near);
  base = mix(base, mix(vec3(.17, .15, .11), vec3(.085, .10, .06), fbm(q * 2.1)) * (.45 + 1.1 * fbm(q * 6.)), stony);
  // Light growth on the stones: grey rock with brown and pink patches (chosen for the picture)
  vec3 coat = mix(mix(vec3(.16, .14, .11), vec3(.27, .24, .20), a.z), mix(vec3(.12, .13, .06), vec3(.30, .15, .14), step(.6, a.z)), smoothstep(.45, .7, fbm(q * 3.1 + 8.))) * (.5 + fbm(q * 9.));
  base *= (1. - .45 * a.w) * (1. - .35 * b.w * near); base = mix(base, coat, a.y); base = mix(base, b.z > .8 ? vec3(.62, .57, .50) : mix(vec3(.15, .14, .12), vec3(.34, .30, .25), b.z), b.y * near);
  shade_ = shade(p);
  vec3 T, glow = haze(camera_position, -V, s, inPs.depth, T);
  fragColour = vec4(shown(wetSurface(p, n, V, z, s * .0012 / max(V.z, .2), base * .86, 0., .95) * T + glow, lens(inPs.depth, camera_position)), 1.);
}
