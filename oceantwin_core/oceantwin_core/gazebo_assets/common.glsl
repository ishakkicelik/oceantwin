// Light, water and waves for the shaders of the Gazebo world. East, north, up.
// oceantwin_core/gazebo.py puts the constants of the scenario in front of this text.
const float PI = 3.14159265;
#ifdef FRAGMENT
uniform samplerCube uEnv;
vec3 env(vec3 d, float lod) { float a = floor(lod); return mix(textureLod(uEnv, d, a).rgb, textureLod(uEnv, d, a + 1.).rgb, lod - a); }
vec3 daylight() { return SUN_LIGHT * SUN.z + SKY_LIGHT; }
// Loss of the daylight with the depth, mean value down to 1 % of the light, Kirk (1984), equations 9 and 11b. mu: cosine of the light
// under the surface, .856 for an overcast sky, the share of the sun is assumed
vec3 attenuation() { float mu = mix(.856, sqrt(1. - (1. - SUN.z * SUN.z) / 1.796), .6); return sqrt(ABSORB * ABSORB + (.425 * mu - .190) * ABSORB * SCATTER) / mu; }
vec3 lightAt(float depth) { return daylight() * .95 * exp(-attenuation() * max(depth, 0.)); }
vec3 waterGlow(vec3 d, float depth) {
  vec3 w = SCATTER / (ABSORB + SCATTER); float up = .5 + .5 * d.z, c = dot(d, normalize(vec3(SUN.xy * .75, max(SUN.z, .2))));
  float shape = mix(.045, .55, pow(up, 3.2)) + .30 * pow(max(c, 0.), 12.) + .10 * pow(max(c, 0.), 3.);
  return lightAt(max(depth - 5. * d.z, 0.)) * w * shape / PI * 1.6; }
vec3 throughWater(vec3 color, vec3 p, vec3 eye) { vec3 v = p - eye; float s = length(v); vec3 T = exp(-(ABSORB + .75 * SCATTER) * s); return color * T + waterGlow(v / s, -eye.z) * (1. - T); }
vec3 throughAir(vec3 color, vec3 p, vec3 eye) { vec3 v = p - eye; float s = length(v), a = 1. - exp(-s / 21000.); vec3 d = v / s; return mix(color, .5 * (env(vec3(d.xy, .10), 3.6) + env(vec3(d.xy, .05), 4.4)), a); }
// AgX display transform (T. Sobotka), polynomial fit by B. Wrensch, then linear values for the frame buffer of Gazebo
vec3 display(vec3 c) { const mat3 A = mat3(.842479062253094, .0423282422610123, .0423756549057051, .0784335999999992, .878468636469772, .0784336, .0792237451477643, .0791661274605434, .879142973793104), B = mat3(1.19687900512017, -.0528968517574562, -.0529716355144438, -.0980208811401368, 1.15190312990417, -.0980434501171241, -.0990297440797205, -.0989611768448433, 1.15107367264116);
  c = clamp((log2(max(A * (c * GAIN), 1e-10)) + 12.47393) / 16.5, 0., 1.); vec3 d = c * c, e = d * d; c = 15.5 * e * d - 40.14 * e * c + 31.96 * e - 6.868 * d * c + .4298 * d + .1191 * c - .00232; float l = dot(c, vec3(.2126, .7152, .0722)); c = pow(max(c, 0.), vec3(1.22)); l = pow(l, 1.22);
  c = clamp(B * (l + 1.28 * (c - l)), 0., 1.); return mix(c / 12.92, pow((c + .055) / 1.055, vec3(2.4)), step(.04045, c)); }
// Random numbers between 0 and 1 from a picture (_noise in gazebo.py): the point itself, its neighbor to the east, to the north and
// the one between them. The numbers repeat every 512 points
uniform sampler2D uNoise;
vec4 random4(vec2 p) { return texelFetch(uNoise, ivec2(p) & 511, 0); }
float hash(vec2 p) { return random4(p).r; }
float noise(vec2 p) { vec2 i = floor(p), f = p - i; f = f * f * (3. - 2. * f); vec4 h = random4(i); h.xy = mix(h.xz, h.yw, f.x); return mix(h.x, h.y, f.y); }
float fbm(vec2 p) { float s = 0., a = .5; for (int i = 0; i < 5; i++) { s += a * noise(p); p = mat2(1.6, 1.2, -1.2, 1.6) * p + 3.7; a *= .5; } return s; }
#endif

// Height of the ground (r), local wave height (g) and wind near the water as part of the free wind (b) on a map
uniform sampler2D uChart;
vec3 chart(vec2 p) { return textureLod(uChart, (clamp((p - CHART.xy) * CHART.zw, 0., 1.) * (CHART_SIZE - 1.) + .5) / CHART_SIZE, 0.).rgb; }

// Waves that turn in shallow water, the same as in oceantwin_core/refraction.py. BENT: 1 if there are any. uBend: for each wave its
// parts of the common maps, then the maps: phases, slopes to the north and to the east, heights. BP, BH: their pixels (4 maps each)
uniform sampler2D uBend;
vec4 maps[3 * BP + BH]; vec2 inside_;
vec4 bend(int m, vec2 g) { vec2 n = floor(g), f = g - n; ivec2 a = ivec2(n) + ivec2(0, NW + m * int(BEND_SIZE.y)), b = ivec2(1, 0);
  return mix(mix(texelFetch(uBend, a, 0), texelFetch(uBend, a + b.xy, 0), f.x), mix(texelFetch(uBend, a + b.yx, 0), texelFetch(uBend, a + b.xx, 0), f.x), f.y); }
void turn(vec2 p) { vec2 q = (p - BEND.xy) * BEND.z, g = clamp(q, vec2(0.), BEND_SIZE - 1.001); inside_ = step(vec2(0.), q) * step(q, BEND_SIZE - 1.);
  for (int m = 0; m < 3 * BP + BH; m++) maps[m] = bend(m, g); }
#ifdef AGES
// For the foam that the crests have left behind: the steepness B at eight places near p some time ago. Set these before waves()
bool ages = false; vec4 oldX[2], oldY[2], oldT[2], oldB[2];
#endif
// The waves that act on the vehicles. cut: distance of the samples, shorter waves are left out.
// D: displacement, g: slope, B: steepness of the crest
void waves(vec2 p, float t, float cut, out vec3 D, out vec2 g, out float B) {
  D = vec3(0.); g = vec2(0.); B = 0.; if (BENT == 1) turn(p);
  // Everything about a wave stays in this loop. With a list of turned waves the graphics driver needed several times longer to start.
  for (int i = 0; i < NW; i++) {
    vec2 v = vec2(WE[i], WN[i]); float k = WK[i], a = WA[i], q = mod(k * dot(v, p) + WP[i], 6.2831853);
    if (BENT == 1) { float l = 0.; vec2 s = vec2(0.);
      for (int m = 0; m < BP; m++) { vec4 u = texelFetch(uBend, ivec2(m, i), 0); q += dot(u, maps[m]); s += vec2(dot(u, maps[2 * BP + m]), dot(u, maps[BP + m])); }
      for (int m = 0; m < BH; m++) l += dot(texelFetch(uBend, ivec2(BP + m, i), 0), maps[3 * BP + m]);
      v = k * v + s * inside_; float n = max(length(v), 1e-6); v /= n; k = max(n, .2 * k); a *= exp(l); }
    q -= mod(WO[i] * t, 6.2831853); float w = smoothstep(2.2, 5., 6.2831853 / k / cut) * a, s = sin(q), c = cos(q);
    D += vec3(-v * s, c) * w; g -= v * (k * w * s); B += k * a * c;
#ifdef AGES
    if (ages) { vec2 x = k * v; oldB[0] += k * a * cos(q + x.x * oldX[0] + x.y * oldY[0] + WO[i] * oldT[0]); oldB[1] += k * a * cos(q + x.x * oldX[1] + x.y * oldY[1] + WO[i] * oldT[1]); }
#endif
  } }

// uShip: x, y, yaw, speed, length, beam, draft, distance of the hulls of a catamaran from the middle
uniform float uShip[8 * SHIPS];
// Walls, the same as in oceantwin_core/reflection.py. WALL: start, direction along the wall | direction to the water, length, first
// of its waves in uBack | a, b and slope of the coefficient of reflection, number of its waves. JOINED: for both ends the wall
// that touches it (-1: none) and 1 for an inner corner, 2 for a straight joint. opening: height of a wave beside a sharp edge
uniform sampler2D uBack;
float opening(float s) { float x = abs(s), f = (1. + .926 * x) / (2. + 1.792 * x + 3.104 * x * x), g = 1. / (2. + 4.142 * x + 3.492 * x * x + 6.67 * x * x * x); if (s < 0.) return sqrt(.5 * (f * f + g * g));
  float q = .5 * PI * x * x, c = cos(q), n = sin(q); return length(vec2(1. - .5 * ((g + f) * c + (g - f) * n), .5 * ((g - f) * c - (g + f) * n))); }
// Arguments of opening() for the two ends of a wall and the foot of the wave with the direction v (unit vector)
vec3 ends(vec4 w, vec2 n, float len, vec2 p, vec2 v, float k) {
  vec2 r = p - w.xy; float off = dot(r, n), x = dot(r, w.zw), up = dot(v, n), by = dot(v, w.zw), y = x - len;
  float a = atan(x * up - off * by, off * up + x * by), b = atan(off * by - y * up, off * up + y * by);
  return vec3(2. * sqrt(k / PI) * vec2(sqrt(length(vec2(off, x))) * sin(.5 * a), sqrt(length(vec2(off, y))) * sin(.5 * b)), x - off * by / max(up, 1e-6)); }
// Height between the ends of a wall. kind: 0 free end, 1 the wave runs on to the next wall, 2 the two walls share the corner
float light(float s, float kind) { float a = opening(s); return kind < .5 ? a : kind < 1.5 ? 1. : a / (a + opening(-s)); }
float beam(vec3 e, vec2 kind) { return clamp(light(e.x, kind.x) + light(e.y, kind.y) - 1., 0., 1.2); }
float leaving(ivec2 j, vec2 v) { return j.y == 0 ? 0. : j.y == 1 && dot(v, WALL[3 * j.x + 1].xy) < -.02 ? 1. : 2.; }
float around(float s, int j, vec2 v) { return j >= 0 && dot(v, WALL[3 * j + 1].xy) < -1e-6 ? step(s, 0.) : opening(-s); }
// Height that is left behind the wall j of a wave that came from the place "from"
float passed(int j, vec2 from, vec2 p, vec2 v, float k) {
  vec4 q = WALL[3 * j], u = WALL[3 * j + 1]; if (dot(p - q.xy, u.xy) >= 0. || dot(from - q.xy, u.xy) <= 0. || dot(v, u.xy) >= 0.) return 1.;
  vec3 e = ends(q, -u.xy, u.z, p, v, k); return min(length(vec2(around(e.x, JOINED[j].x, v), around(e.y, JOINED[j].z, v))), 1.); }
// The waves of the sea that come back from the walls. Added after the height near the coast
void returned(vec2 p, float t, float cut, inout float h, inout vec2 g) {
  for (int m = 0; m < WALLS; m++) {
    vec4 w = WALL[3 * m], u = WALL[3 * m + 1]; vec2 r = p - w.xy; if (dot(r, u.xy) <= 0.) continue; int first = int(u.w), last = first + int(WALL[3 * m + 2].w);
    for (int i = first; i < last; i++) {
      vec4 q = texelFetch(uBack, ivec2(0, i), 0), s = texelFetch(uBack, ivec2(1, i), 0); float a = smoothstep(2.2, 5., 6.2831853 / q.z / cut); if (a <= 0.) continue;
      vec3 e = ends(w, u.xy, u.z, p, q.xy, q.z); float x = clamp(e.z / u.z, 0., 1.) * 96., j = min(floor(x), 95.); int n = int(j), o = n + 1;
      vec2 z = mix(vec2(texelFetch(uBack, ivec2(2 + n / 4, i), 0)[n % 4], texelFetch(uBack, ivec2(27 + n / 4, i), 0)[n % 4]), vec2(texelFetch(uBack, ivec2(2 + o / 4, i), 0)[o % 4], texelFetch(uBack, ivec2(27 + o / 4, i), 0)[o % 4]), x - j);
      a *= length(z); if (a < 2e-4) continue; float more = atan(z.y, z.x);
      a *= beam(e, s.yz); if (a < 2e-4) continue; int bits = int(s.w); vec2 foot = w.xy + e.z * w.zw;
      if (bits > 0) for (int b = 0; b < WALLS; b++) if (((bits >> b) & 1) == 1) a *= passed(b, foot, p, q.xy, q.z);
      float y = mod(q.z * dot(q.xy, r) + s.x, 6.2831853) + more - mod(q.w * t, 6.2831853); h += a * cos(y); g -= q.xy * (q.z * a * sin(y)); } } }
// Waves behind the ships. The values come from the simulator (oceantwin_core/wake.py), so the picture shows the same waves that
// act on the vehicles. uHull: middle x, y, course x, y | speed, g/speed^2, depth, edge of the wake | reach, bow wave height, its
// distance from the stem, 1 if it breaks | -. uWave: the rows of WaveTable: both angles, S, D, bend, 1 for own waves of bow and stern or
// 2 for shallow water above the critical speed.
uniform vec4 uHull[4 * SHIPS], uWave[130 * SHIPS];
// Height that is left of a wave after a way over walls. WAY: the walls, the one that the point p looks at first. v: direction at the
// ship, and at the end the direction at p. height: at the ship
float returning(ivec4 way, vec2 ship, vec2 p, float k, float omega, float height, inout vec2 v) {
  vec2 dir[4]; int n = 0; for (int i = 3; i >= 0; i--) if (way[i] >= 0) { vec2 u = WALL[3 * way[i] + 1].xy; float into = dot(v, u); if (into > -.02) return 0.; v -= 2. * into * u; dir[i] = v; n++; }
  float a = 1.; vec2 from = p; int after = -1;
  for (int i = 0; i < n; i++) { int m = way[i]; vec4 w = WALL[3 * m], u = WALL[3 * m + 1], s = WALL[3 * m + 2]; ivec4 j = JOINED[m]; if (dot(from - w.xy, u.xy) < 0.) return 0.;
    vec3 e = ends(w, u.xy, u.z, from, dir[i], k); a *= beam(e, vec2(leaving(j.xy, dir[i]), leaving(j.zw, dir[i]))); if (a < .01) return 0.;
    vec2 foot = w.xy + clamp(e.z, 0., u.z) * w.zw; for (int b = 0; b < WALLS; b++) if (b != m && b != after) a *= passed(b, foot, from, dir[i], k);
    float sq = s.z * s.z * 6.2831853 * 9.81 / (omega * omega * max(2. * height, 1e-6)); a *= s.x * sq / (s.y + sq); from = foot; after = m; }
  vec2 d = dir[n - 1], u = WALL[3 * after + 1].xy; d -= 2. * dot(d, u) * u; for (int b = 0; b < WALLS; b++) if (b != after) a *= passed(b, ship, from, d, k);
  return a; }
// Airy functions as in wake.py: size and angle of Ai - i Bi and of Bi' + i Ai' at -z, and Ai and Ai' at z, for z = 0 to 4
const vec4 AIRY[33] = vec4[33](vec4(0.710056, -1.0472, 0.517639, -0.523599), vec4(0.679791, -0.964686, 0.520097, -0.514363), vec4(0.653247, -0.87501, 0.526378, -0.487122), vec4(0.62984, -0.778232, 0.535172, -0.443004), vec4(0.609086, -0.674446, 0.545544, -0.383414), vec4(0.590585, -0.563771, 0.556839, -0.309779), vec4(0.574006, -0.44634, 0.568609, -0.223431), vec4(0.559076, -0.322299, 0.58055, -0.125549), vec4(0.545565, -0.191797, 0.592463, -0.0171506), vec4(0.533281, -0.0549893, 0.604216, 0.100893), vec4(0.522064, 0.0879713, 0.615727, 0.227845), vec4(0.511779, 0.236933, 0.626949, 0.363076), vec4(0.50231, 0.391749, 0.637854, 0.506054), vec4(0.493561, 0.552275, 0.648432, 0.656321), vec4(0.485449, 0.718373, 0.65868, 0.813482), vec4(0.477901, 0.889911, 0.668603, 0.977196), vec4(0.470858, 1.06676, 0.678212, 1.14716), vec4(0.464267, 1.2488, 0.687516, 1.32312), vec4(0.458081, 1.43592, 0.696531, 1.50484), vec4(0.452261, 1.628, 0.705267, 1.69212), vec4(0.446773, 1.82494, 0.713741, 1.88475), vec4(0.441585, 2.02664, 0.721964, 2.08259), vec4(0.436671, 2.233, 0.72995, 2.28547), vec4(0.432008, 2.44394, 0.737712, 2.49325), vec4(0.427573, 2.65936, 0.745261, 2.70582), vec4(0.42335, 2.87919, 0.752608, 2.92304), vec4(0.41932, 3.10335, 0.759763, 3.14482), vec4(0.415469, 3.33175, 0.766738, 3.37105), vec4(0.411784, 3.56434, 0.77354, 3.60164), vec4(0.408253, 3.80103, 0.780178, 3.8365), vec4(0.404865, 4.04177, 0.786661, 4.07554), vec4(0.40161, 4.28649, 0.792996, 4.31869), vec4(0.398479, 4.53513, 0.799191, 4.56588));
const vec2 FADING[33] = vec2[33](vec2(0.355028, -0.258819), vec2(0.322786, -0.256214), vec2(0.291164, -0.249062), vec2(0.26067, -0.238328), vec2(0.231694, -0.224911), vec2(0.20452, -0.209621), vec2(0.179336, -0.193175), vec2(0.156249, -0.176182), vec2(0.135292, -0.159147), vec2(0.116446, -0.142478), vec2(0.0996445, -0.126487), vec2(0.0847869, -0.111403), vec2(0.0717495, -0.097382), vec2(0.0603931, -0.0845184), vec2(0.0505699, -0.0728537), vec2(0.0421296, -0.0623883), vec2(0.0349241, -0.0530904), vec2(0.0288107, -0.0449045), vec2(0.0236547, -0.0377586), vec2(0.0193311, -0.03157), vec2(0.0157259, -0.0262509), vec2(0.0127359, -0.0217116), vec2(0.0102692, -0.0178641), vec2(0.0082446, -0.0146242), vec2(0.00659114, -0.011913), vec2(0.00524736, -0.00965775), vec2(0.00416045, -0.00779269), vec2(0.0032854, -0.00625891), vec2(0.0025841, -0.00500441), vec2(0.00202456, -0.00398373), vec2(0.00158007, -0.00315751), vec2(0.00122849, -0.00249205), vec2(0.000951564, -0.00195864));
vec2 times(vec2 a, vec2 b) { return vec2(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x); }
// number: -1 for the waves themselves, or the number of the way over walls
void wakes(vec2 p, int number, float cut, inout float h, inout vec2 g) {
  vec2 here = p; ivec4 way = ivec4(-1); int first = -1; if (number >= 0) { way = WAY[number]; for (int i = 0; i < 4 && way[i] >= 0; i++) { first = way[i]; vec2 n = WALL[3 * first + 1].xy; float off = dot(p - WALL[3 * first].xy, n); if (i == 0 && off <= 0.) return; p -= 2. * off * n; } }
  for (int m = 0; m < 2 * SHIPS; m++) { int i = m / 2; bool stern = m - 2 * i == 1; // the waves of the bow and of the stern
    vec4 a0 = uHull[4 * i], a1 = uHull[4 * i + 1], b0 = uWave[130 * i + 1]; float U = a1.x, end = uHull[4 * i + 2].x, L = uShip[8 * i + 4]; if (U < .3) continue; bool both = b0.w == 1., fast = b0.w > 1.5; if (stern && !both) continue;
    if (first >= 0 && dot(a0.xy - WALL[3 * first].xy, WALL[3 * first + 1].xy) <= 0.) continue;
    vec2 f = a0.zw, l = vec2(-f.y, f.x), r = p - a0.xy; float x0 = -dot(r, f), y = dot(r, l), x = both ? x0 + (stern ? -.5 : .5) * L : x0; if (x0 > end || x < (both ? .5 / a1.y : .3 * L)) continue;
    float a = abs(y) / (x * a1.w), q2 = 1. - a * a, x3 = pow(x, 1. / 3.), z = b0.z * x3 * x3 * q2; if (fast ? a > 1.103 : z < -4.) continue;
    float q = sqrt(max(q2, 0.)) * 64., shown = (both ? smoothstep(.5 / a1.y, 2. / a1.y, x) : smoothstep(.3 * L, .6 * L, x)) * (1. - smoothstep(.7 * end, end, x0)); int j = int(min(q, 63.));
    vec4 row = mix(uWave[130 * i + 2 * j], uWave[130 * i + 2 * j + 2], q - float(j)); vec2 D = mix(uWave[130 * i + 2 * j + 1].xy, uWave[130 * i + 2 * j + 3].xy, q - float(j)), S = row.zw;
    vec2 c = cos(row.xy), c2 = c * c, k = a1.y / c2; if (a1.y * a1.z < 12.) for (int n = 0; n < 6; n++) { vec2 th = tanh(min(k * a1.z, 40.)); k = max(k - (k * c2 - a1.y * th) / max(c2 - a1.y * a1.z * (1. - th * th), 1e-6), 1e-5 * a1.y); }
    vec2 ph = k * (c * x - sin(row.xy) * abs(y)), one, two; // one, two: complex height of the transverse and of the divergent wave
    if (fast) { one = vec2(0.); two = D.x * (1. - smoothstep(.947, 1.103, a)) / sqrt(x) * vec2(.70711, -.70711); }
    else { float half_ = .5 * max(ph.y - ph.x, 0.); S = .5 * S / x3; D = .5 * D / (x3 * x3); if (stern) { S.y = -S.y; D.y = -D.y; }
      if (q2 > 0.) z = pow(1.5 * half_, 2. / 3.); float g4 = min(abs(z), 4.) * 8.; int e = int(min(g4, 31.)); vec4 A = mix(AIRY[e], AIRY[e + 1], g4 - float(e));
      if (q2 <= 0.) { vec2 F = mix(FADING[e], FADING[e + 1], g4 - float(e)); one = vec2(0.); two = 2. * (S * F.x + vec2(-D.y, D.x) * F.y); }
      else { if (z > 4.) { float xi = z * sqrt(z) / 1.5, z4 = sqrt(sqrt(z)); A = vec4(.5641896 / z4, xi - .7853982 + .0694444 / xi, .5641896 * z4, xi - .7853982 - .0972222 / xi); }
        vec2 u = A.x * vec2(cos(A.y - half_), sin(A.y - half_)), v = A.z * vec2(cos(A.w - half_), sin(A.w - half_)); one = times(S, vec2(u.x, -u.y)) - times(D, vec2(v.x, -v.y)); two = times(S, u) + times(D, v); } }
    for (int s = 0; s < 2; s++) { vec2 height = s == 0 ? one : two; float w = length(height), kk = s == 0 ? k.x : k.y; if (w < 1e-5) continue;
      float st = w * kk / .3; st *= st; w *= shown * smoothstep(2., 5., 6.2832 / kk / cut) / sqrt(sqrt(1. + st * st)); float co = s == 0 ? c.x : c.y; vec2 d = kk * vec2(co, -sin(s == 0 ? row.x : row.y) * sign(y)); float phase = (s == 0 ? ph.x : ph.y) + atan(height.y, height.x);
      vec2 slope = l * d.y - f * d.x, v = -slope / kk;
      if (number >= 0) { w *= returning(way, a0.xy, here, kk, U * kk * co, abs(w), v); slope = -v * kk; } else for (int b = 0; b < WALLS; b++) w *= passed(b, a0.xy, p, v, kk);
      h += w * sin(phase); g += slope * (w * cos(phase)); }
  } }
void kelvin(vec2 p, float cut, inout float h, inout vec2 g) { for (int j = -1; j < WAYS; j++) wakes(p, j, cut, h, g); }
// The water that the bow pushes up, with the height and place of Noblesse et al. (2008) and the profile of Delhommeau et al.: it
// rises along a parabola to the crest and falls like a wave of the length 2 pi U^2/g, the same as Hull.bow_surface. crest: how much of it is a breaking crest
float bowWave(vec2 p, out float crest) {
  float h = 0.; crest = 0.;
  for (int i = 0; i < SHIPS; i++) {
    int n = 8 * i; float z = uHull[4 * i + 2].y, xb = uHull[4 * i + 2].z, L = uShip[n + 4], b = uShip[n + 5]; if (z < .004) continue;
    vec2 f = vec2(cos(uShip[n + 2]), sin(uShip[n + 2])), r = p - vec2(uShip[n], uShip[n + 1]); float X = dot(r, f), Y = abs(abs(dot(r, vec2(-f.y, f.x))) - uShip[n + 7]), wl = 1. / uHull[4 * i + 1].y;
    float wide = max(uShip[n + 6], z), endX = .55 * L + 3. * xb + 2. * wl, endY = .5 * b + 5. * wide; if (abs(X) > endX || Y > endY) continue;
    float s0 = clamp(2. * X / L, 0., 1.), d = max(Y - .5 * b * (1. - s0 * s0), 0.), s = .5 * L - X - 2.1 * d, t = s / max(xb, .001);
    float shape = t < 0. ? .5 * exp(2. * t) : t < 1. ? .5 + .5 * (2. - t) * t : cos(min((s - xb) / wl, 4.71)) * exp(-(s - xb) / (2.5 * wl)), side = exp(-d / wide) * (1. - smoothstep(.75, 1., abs(X) / endX)) * (1. - smoothstep(.4, 1., Y / endY));
    h += z * shape * side; crest = max(crest, smoothstep(-.1, .7, t) * smoothstep(2.6, 1.1, t) * side * smoothstep(.10, .34, z / max(xb, .01)) * smoothstep(.6, 1.6, uHull[4 * i + 1].x) * mix(.8, 1.1, uHull[4 * i + 2].w)); }
  return h; }
// 0 close to a hull, where the surface must be exactly the one that acts on the vehicle
float away(vec2 p) { float s = 1.; for (int i = 0; i < SHIPS; i++) if (uShip[8 * i + 4] > 0.) s *= smoothstep(1., 2.6, distance(p, vec2(uShip[8 * i], uShip[8 * i + 1])) / (.55 * uShip[8 * i + 4] + .3)); return s; }
