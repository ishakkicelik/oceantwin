// Foam that covers a given part of the surface: x white area, y thickness. The net changes slowly: two pictures take turns.
vec2 foamNet(vec2 p, float cover, float px) {
  float t = uTime * .11, lod = max(log2(px * 1024. / 4.), 0.); vec2 sum = vec2(0.), bend = .55 * vec2(fbm(p * .13), fbm(p * .13 + 9.)); cover *= .5 + 1.05 * fbm(p * .21 + 3.); // no repeated pattern
  for (int i = 0; i < 2; i++) { float a = t + .5 * float(i), f = fract(a); vec2 q = p / 4. + bend + vec2(.37, .71) * floor(a) + .012 * (f - .5) * vec2(sin(p.y * 2.1), cos(p.x * 1.9));
    float x = textureLod(uFoam, q, lod).r - 1. + cover, edge = .05 + .16 * cover, w = smoothstep(-.25 * edge, edge, x); sum += (1. - abs(2. * f - 1.)) * vec2(w, w * clamp(x / .45, 0., 1.)); }
  return mix(sum, vec2(cover, .5 * cover), smoothstep(.10, .55, px)); }
