#define FRAGMENT
#define AGES
vulkan_layout( location = 0 ) in block { vec3 world; vec2 at; float height; float below; } inPs;
vulkan_layout( location = 0 ) out vec4 fragColour;
uniform vec3 camera_position; uniform float uTime; uniform sampler2D uSlopes0, uSlopes1, uSlopes2, uSlopes3, uFoam;
//COMMON
//UNDER
uniform float uTrack[60 * SHIPS]; uniform vec4 uAxes[3 * SHIPS];
// The sea ends at the edge of a deck. The water on the deck has a surface of its own, see deck.vert.glsl. A boat that lies on its side or upside down has no dry deck.
bool onDeck(vec3 p) { for (int k = 0; k < DECKS; k++) { int i = 3 * int(DECK_OF[k]); vec4 q = vec4(p, 1.); if (uAxes[i + 2].z < .5) continue; float x = (dot(uAxes[i], q) - DECK_X[k]) / DECK_LONG[k] * 8.; if (x <= 0. || x >= 8.) continue;
  int j = 9 * k + int(x); float f = fract(x); if (abs(dot(uAxes[i + 1], q)) < mix(DECK_HALF[j], DECK_HALF[j + 1], f) && dot(uAxes[i + 2], q) > mix(DECK_UP[j], DECK_UP[j + 1], f) - .25) return true; } return false; }
// Slopes of the short waves: two bands in every texture, each one moves with its own phase speed
vec2 ripples(sampler2D s, vec2 p, float tile, vec4 v, float px) {
  float lod = max(log2(px * 256. / tile), 0.), a = floor(lod); vec2 q = (p - v.xy * uTime) / tile, r = (p - v.zw * uTime) / tile;
  return mix(textureLod(s, q, a).rg + textureLod(s, r, a).ba, textureLod(s, q, a + 1.).rg + textureLod(s, r, a + 1.).ba, lod - a); }
//FOAM
// Slope variance of all waves that are shorter than a length
float variance(float l) { float x = clamp(log(l / .02) / log(200. / .02), 0., 1.) * 15.; int i = int(min(x, 14.)); return mix(VAR[i], VAR[i + 1], x - float(i)); }
// What the ships leave behind. x: part of the surface that is covered by foam, y: water that is still turbulent, so it has
// fewer short waves, z: closeness of a hull, w: cloud of small bubbles below the surface. All of it fades with its age. It needs only the size, speed and track of a ship, so it works for every hull.
vec4 wake(vec2 p) {
  vec4 best = vec4(0.);
  for (int i = 0; i < SHIPS; i++) {
    int m = 8 * i, n = 60 * i; float U = uShip[m + 3], L = uShip[m + 4], b = uShip[m + 5], yp = uShip[m + 7]; vec2 at = p - vec2(uShip[m], uShip[m + 1]); if (L <= 0. || length(at) > 20. * max(.35 * L, 1.) + L) continue;
    vec2 f = vec2(cos(uShip[m + 2]), sin(uShip[m + 2])); float X = dot(at, f) / (.5 * L), Y = abs(abs(dot(at, vec2(-f.y, f.x))) - yp), half_ = .5 * b * (X > 0. ? 1. - .95 * pow(min(X, 1.), 2.4) : 1. - .12 * X * X), d = length(vec2(max(abs(X) - 1., 0.) * .5 * L, max(Y - half_, 0.)));
    vec2 ragged = p + .30 * b * (vec2(fbm(p * 1.2 / b), fbm(p * 1.2 / b + 7.)) - .47); float oldest = max(uTrack[n + 59], .1), Fr = U / sqrt(9.81 * L), bow = smoothstep(-.4, .85, X) * smoothstep(1.25, .95, X); best.z = max(best.z, exp(-d / (.25 * b + .05)));
    best.x = max(best.x, exp(-d / (.05 * b + .035 + .10 * b * bow)) * smoothstep(.08, .40, Fr) * (.38 + .55 * bow));
    for (int k = 0; k < 19; k++) {
      vec2 a = vec2(uTrack[n + 3 * k], uTrack[n + 3 * k + 1]), c = vec2(uTrack[n + 3 * k + 3], uTrack[n + 3 * k + 4]), e = c - a; float l = length(e); if (l < .01) continue;
      float s = dot(ragged - a, e) / (l * l), more = .4 * b / l; if (s < -more || s > 1. + more) continue; s = clamp(s, 0., 1.);
      float side = abs((ragged.x - a.x) * e.y - (ragged.y - a.y) * e.x) / l, t0 = uTrack[n + 3 * k + 2], t1 = uTrack[n + 3 * k + 5], age = max(mix(t0, t1, s), 0.), speed = l / max(t1 - t0, .05); if (age > 150.) break;
      float w = .5 * b * (yp > 0. ? 1.1 : .85) + .10 * sqrt(age * speed * b), y = abs(side - yp) / w, both = yp > 0. ? smoothstep(3., 9., age * speed / yp) : 0.; y = mix(y, min(y, side / (yp + w)), both); if (y > 1.35) continue; // the tracks of a catamaran grow together
      float power = smoothstep(.15, 1.2, speed), body = 1. - smoothstep(.55, 1.15, y), life = 2.2 * sqrt(b) + 1.2;
      power *= 1. - smoothstep(.55, 1., age / oldest); // the end of the track
      best.w = max(best.w, power * (1. - smoothstep(.2, 1.35, y)) * (1. - exp(-age * 2.)) * exp(-age / (1.8 * life)));
      best.x = max(best.x, power * body * (.62 * exp(-age / (.6 * life)) + .34 * exp(-age / (3.5 * life)))); best.y = max(best.y, power * (1. - smoothstep(.8, 1.35, y)) * exp(-age / (14. * life))); } }
  return best; }

void main() {
  if (onDeck(inPs.world)) discard;
  vec3 world = inPs.world, V = camera_position - world; vec2 at = inPs.at; float dist = length(V); V /= dist; float px = max(max(length(dFdx(at)), length(dFdy(at))), 1e-4);
  vec3 map = chart(at); float quiet = map.g, bed = world.z - map.r;
  // Where the foam near this place was up to some seconds ago, when the crests broke
  ages = LIMIT > 0. && px < 12.; oldB[0] = oldB[1] = vec4(0.);
  if (ages) { vec2 torn = .55 * (vec2(fbm(at * 1.7), fbm(at * 1.7 + 31.)) - .47); for (int j = 0; j < 2; j++) { vec4 k = vec4(0., 1., 2., 3.) + 4. * float(j); oldT[j] = .5 * k * (1. + .22 * k); oldX[j] = torn.x - DRIFT.x * oldT[j]; oldY[j] = torn.y - DRIFT.y * oldT[j]; } }
  vec3 D; vec2 g; float B; waves(at, uTime, px, D, g, B); g *= quiet; float h = 0.; returned(at, uTime, px, h, g); kelvin(at, px, h, g);
  float crest, e1 = max(.02, px), none, b0 = bowWave(at, crest); g += vec2(bowWave(at + vec2(e1, 0.), none) - b0, bowWave(at + vec2(0., e1), none) - b0) / e1;
  vec4 trail = wake(at + .22 * (vec2(fbm(at * 1.3), fbm(at * 1.3 + 7.)) - .47)); float still = mix(.35, 1., quiet) * (1. - .62 * trail.y) * sqrt(map.b); // the short waves need wind
  g += (ripples(uSlopes0, at, TILES.x, SCROLL0, px) + ripples(uSlopes1, at, TILES.y, SCROLL1, px) + ripples(uSlopes2, at, TILES.z, SCROLL2, px) + ripples(uSlopes3, at, TILES.w, SCROLL3, px)) * still;
  float var = .5 * variance(3.4 * px) * mix(.15, 1., quiet * quiet) * still * still + 2e-5, sigma = sqrt(var); vec3 n = normalize(vec3(-g, 1.));

  // Foam where the crests break, and where they broke up to some seconds ago
  float broken = 0.;
  if (ages) for (int j = 0; j < 2; j++) { vec4 b = smoothstep(vec4(LIMIT), vec4(LIMIT * (1. + SOFT)), oldB[j] * quiet) * exp(-oldT[j] / FOAM_TIME); broken = max(broken, max(max(b.x, b.y), max(b.z, b.w))); }
  float swash = smoothstep(.6, .0, bed) * (.35 + .65 * smoothstep(-.12, .2, inPs.height + .1 * sin(uTime * .8 + fbm(at * .15) * 9.))) * step(0., bed);
  float amount = clamp(max(max(.93 * broken, max(trail.x, crest * .95)), swash * .7) * (.72 + .56 * fbm(at * .35 + 2.)), 0., .97), cloud = clamp(max(.55 * broken, .9 * trail.w) * (.35 + 1.3 * fbm(at * .9 + 5.)), 0., 1.);

  vec3 day = daylight();
  if (inPs.below > .5) { V = normalize(vec3(V.xy, min(V.z, -2e-4))); // from below: the sky is squeezed into a bright circle, around it the surface is a mirror
    vec3 m = -n, i = -V; float ci = max(dot(-i, m), 0.); vec3 t = refract(i, m, 1.333), mirror = waterGlow(normalize(vec3(i.xy, -abs(i.z))), max(-camera_position.z, 1.) + 2.) * 1.1, col;
    if (dot(t, t) < .01) col = mirror; else { float ct = max(dot(t, n), 0.), rs = (1.333 * ci - ct) / (1.333 * ci + ct), rp = (ci - 1.333 * ct) / (ci + 1.333 * ct), R = clamp(.5 * (rs * rs + rp * rp), 0., 1.); t.z = max(t.z, .01);
      vec3 s = env(t, 1.) / 1.78 + SUN_LIGHT * (54. * pow(max(dot(normalize(t), SUN), 0.), 900.) + .5 * pow(max(dot(normalize(t), SUN), 0.), 40.)); col = mix(s, mirror, R); }
    col = mix(col, lightAt(0.) / PI * .55, smoothstep(.25, .8, amount) * .7); float eye = max(-camera_position.z, .05); vec3 T, glow = haze(camera_position, -V, dist, eye, T); fragColour = vec4(shown(col * T + glow, lens(eye, camera_position)), 1.); return; }

  float nv = dot(n, V); if (nv < .03) { n = normalize(n + V * (.03 - nv)); nv = max(dot(n, V), .004); }
  // Mean Fresnel reflection of a rough sea, after Bruneton, Neyret and Holzschuch (2010)
  float R = .02 + .98 * pow(1. - nv, 5. * exp(-2.69 * sigma)) / (1. + 22.7 * pow(sigma, 1.5));
  vec3 r = reflect(-V, n); r.z = abs(r.z) + .6 * sigma * (1. - abs(r.z)) + .004; r = normalize(r); vec3 mirrored = env(r, log2(1. + 330. * (sigma + .6 * length(fwidth(r))))); // one pixel sees a part of the sky
  float nl = max(dot(n, SUN), 0.); vec3 hv = normalize(V + SUN); vec2 z = hv.xy / max(hv.z, .02) + g; // sun glitter
  float P = exp(-.5 * dot(z, z) / (var + 2e-5)) / (2. * PI * (var + 2e-5)), Fh = .02 + .98 * pow(1. - max(dot(V, hv), 0.), 5.), mask = 1. / (1. + .5 * sigma / max(SUN.z, .02) + .5 * sigma / max(V.z, .02));
  vec3 glitter = SUN_LIGHT * min(P * Fh * mask / (4. * max(nv, .08) * pow(max(hv.z, .05), 4.)), 900.);
  // Light that comes back from the water and from the ground below it
  vec3 K = attenuation(), Rw = .33 * BACK / (ABSORB + BACK); float deep = max(bed, 0.), len = deep / sqrt(1. - (1. - nv * nv) / 1.777);
  vec3 body = Rw * day * .148 * (1. - exp(-2. * K * deep)), sand = mix(vec3(.44, .36, .25), vec3(.24, .21, .15), smoothstep(.45, .75, fbm(at * .16 + 4.)));
  float thin = clamp(.5 + inPs.height * .6, 0., 1.6) * pow(max(dot(-V, SUN) * .5 + .5, 0.), 2.) * clamp(length(g) * 2.4, 0., 1.); body += Rw * SUN_LIGHT * thin * .55; // light through the crests
  vec3 water = sand * day * .95 / PI * exp(-K * deep - (ABSORB + .35 * SCATTER) * len) + body;
  water += cloud * day * vec3(.036, .085, .082) * .26; // small bubbles below the surface make the water bright and green
  vec2 net = amount > .004 ? foamNet(at, amount, px) : vec2(0.);
  mirrored *= 1. - .55 * trail.z; // the hull hides a part of the sky
  vec3 fn = normalize(n + vec3(dFdx(net.y), dFdy(net.y), 0.) * .6), white = (SUN_LIGHT * (.4 * max(SUN.z, .12) + .6 * max(dot(fn, SUN), 0.)) + SKY_LIGHT) / PI * (.50 + .34 * net.y);
  vec3 col = mix(mix(water, mirrored, R) + glitter, white, net.x * mix(.80, .96, net.y));
  fragColour = vec4(display(throughAir(col, world, camera_position)), 1.);
}
