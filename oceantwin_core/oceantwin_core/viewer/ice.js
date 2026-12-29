// Pieces of broken ice around the camera. Their places are those of the simulation, see floes.py. How they tilt and go down at the hull of a
// large ship is only a picture.
'use strict';
const FLOE_VS = HEAD + SURFACE + `layout(location = 0) in vec3 a; layout(location = 1) in vec3 n; layout(location = 2) in vec3 c; layout(location = 3) in vec3 m; layout(location = 4) in float k;
layout(location = 5) in vec4 i0; layout(location = 6) in vec4 i1; // x, z, radius, angle; age in s, a random number, brightness
uniform mat4 uVP; uniform vec3 uHome; uniform float uThick; uniform vec4 uShips[4], uHulls[4]; uniform int uShipCount; out vec3 p, N, col, mat, body; out float ao;
void main() {
  body = a;
  vec3 q = a - uHome; float s = sin(i0.w), t = cos(i0.w), r = i0.z; vec2 o = 2. * r * vec2(q.x * t - q.y * s, q.x * s + q.y * t), at = i0.xy; // north, east from the middle of the piece
  vec3 w = normalize(vec3((n.x * t - n.y * s) / r, (n.x * s + n.y * t) / r, -n.z / uThick * .5)); float up = -q.z * uThick * 4., sink = 0., roll = 0.; vec2 away = vec2(1., 0.);
  float fresh = exp(-i1.x * .45); sink += .10 * uThick * fresh * sin(i1.x * 2.2 + 6. * i1.y); roll += .10 * fresh * sin(i1.x * 1.7 + 9. * i1.y);
  for (int j = 0; j < uShipCount; j++) { // a large ship: x, z, cos and sin of its heading; length, beam, draft
    vec2 d = vec2(-(at.y - uShips[j].y), at.x - uShips[j].x), f = uShips[j].zw, g = vec2(-f.y, f.x); float x = dot(d, f), y = dot(d, g), L = uHulls[j].x, B = uHulls[j].y, side = y < 0. ? -1. : 1.;
    float half_ = .5 * B * pow(clamp((.5 * L - x) / (.33 * L), 0., 1.), .6), in_ = 1. - smoothstep(-.4 * r, .75 * r, abs(y) - half_), along = smoothstep(.5 * L + .5 * r, .5 * L - 2. * r, x) * step(-.5 * L, x);
    float astern = -.5 * L - x, behind = step(0., astern) * exp(-astern / (.16 * L)) * (1. - smoothstep(.42 * B, .56 * B, abs(y))), bob = sin(astern * .16 + 12. * i1.y);
    sink += in_ * along * (.55 + .4 * i1.y) * min(uHulls[j].z, .30 * (.5 * L - x) + .3) + behind * .30 * uHulls[j].z * (.3 + i1.y) * (.6 + .4 * bob); float edge = in_ * (1. - in_) * 4. * along; roll += .55 * edge + .5 * behind * bob; away = g * side; }
  vec2 e = o; up += dot(e, away) * sin(roll) - sink; float turned = sin(roll); w = normalize(w + vec3(-away * turned, 0.)); vec2 place = at + vec2(o.y, -o.x);
  p = vec3(place.x, layered(uS0, uS1, uS2, at, vec4(0.)).y + up, place.y); N = vec3(w.y, w.z, -w.x); col = c * mix(1., i1.z, .8); mat = m; ao = k; gl_Position = uVP * vec4(p, 1.); }`;

// The eye takes the snow as white, also in warm light
const FLOE_FS = BODY_FS.replace('  vec3 c = shade(', '  vec3 c = snowy(').replace('void main()', `vec3 snowy(vec3 p, vec3 n, vec3 b, float x, float y, float z, float o) { vec3 c = shade(p, n, b, x, y, z, o); return mix(c, dot(c, vec3(.21, .72, .07)) * vec3(.97, 1., 1.05) * b / max(dot(b, vec3(.21, .72, .07)), .01), .75); }
void main()`);

const ice = {
  P: program(FLOE_VS, FLOE_FS), near: 70, far: 900, reach: 900, most: 14000, white: 0, shine: 1,
  load(scene) {
    if (this.shapes) for (const s of this.shapes) discard(s); this.shapes = null; Object.assign(shared, {uShips: new Float32Array(16), uHulls: new Float32Array(16), uShipCount: 0, uFloe: 1}); const I = scene.ice, F = I && I.floes; if (!F) return;
    const model = scene.models && scene.models.ice_floes ? readModel(scene.models.ice_floes).moving.slice(0, 6) : [], tile = unpack(F.tile), ways = unpack(F.ways); let k = 0;
    this.shapes = [...model.map(m => m.g), solidOf(this.simple())]; this.home = [...model.map(m => m.o), [0, 0, 0]]; this.tile = tile; this.sides = F.sides; this.thick = I.thickness; this.flat = model.length;
    this.moved = new Map(F.moved.map((key, j) => { const w = ways.slice(k, k + F.count[j]); k += F.count[j]; return [this.key(...key), w]; }));
    this.sets = this.shapes.map(() => ({data: new Float32Array(8 * 256), n: 0}));
  },
  key(i, j, k) { return ((i + 32768) * 65536 + j + 32768) * 4096 + k; },
  simple() { // the shape for a piece far away
    const v = [], f = [], n = 9, snow = [.82, .87, .92, 0, .8, 0], side = [.36, .55, .66, 0, .5, 0], at = (r, z, i) => { const a = 2 * Math.PI * (i + .22 * Math.sin(3.7 * i)) / n, q = r * (1 + .10 * Math.sin(5.1 * i + 1)); return [q * Math.cos(a), q * Math.sin(a), z]; };
    v.push(0, 0, -.052, 0, 0, -1, ...snow); for (let i = 0; i < n; i++) v.push(...at(.48, -.05, i), 0, 0, -1, ...snow); for (let i = 0; i < n; i++) f.push(0, 1 + i, 1 + (i + 1) % n);
    for (let i = 0; i < n; i++) { const a = at(.48, -.05, i), b = at(.5, .2, i), l = Math.hypot(a[0], a[1]); for (const q of [a, b]) v.push(...q, a[0] / l, a[1] / l, 0, ...side); } for (let i = 0; i < n; i++) { const a = n + 1 + 2 * i, b = n + 1 + 2 * ((i + 1) % n); f.push(a, a + 1, b, b, a + 1, b + 1); } return {v, i: f};
  },
  state(north, east) { const g = sea.ice, i = Math.floor((north - g.at[0]) / g.at[2]), j = Math.floor((east - g.at[1]) / g.at[2]); return i < 0 || j < 0 || i >= g.shape[0] || j >= g.shape[1] ? 0 : g.cells[i * g.shape[1] + j]; },
  // How much of the surroundings is white, and the part of the daylight that comes through the ice above: exp(-1.5 h) for the ice and exp(-10 h) for the
  // snow, from the ranges of Grenfell and Maykut (1977). Between broken pieces the light comes in
  light(eye, look, under) {
    if (!sea.ice) { this.white = 0; shared.uVeil = [1, 1, 1]; return; }
    const at = under ? eye : look, step = under ? 12 : 60, through = Math.exp(-1.5 * D.ice.thickness - 10 * D.ice.snow); let n = 0, light = 0;
    for (let k = 0; k < 25; k++) { const c = this.state(-at[2] + step * (k % 5 - 2), at[0] + step * (Math.floor(k / 5) - 2)), whole = c > 65534 || c > 1.5 && (c - 2) * .1 > now; n += c > .5 ? 1 / 25 : 0; light += (c < .5 ? 1 : whole ? through : .4 + .6 * through) / 25; }
    const mix = jumped || !playing ? 1 : .08; this.white += (n - this.white) * mix; this.shine += (light - this.shine) * mix; shared.uVeil = under ? [this.shine, this.shine, this.shine] : [1, 1, 1];
  },
  // Collect the pieces around the camera
  gather(eye) { // in a large field of floes only those that are close
    for (let i = 0; i < 6; i++) { const n = this.collect(eye); if (n > this.most) this.reach *= Math.max(.6, .95 * Math.sqrt(this.most / n)); else { if (n < .4 * this.most) this.reach = Math.min(this.far, 1.1 * this.reach); break; } }
  },
  collect(eye) {
    const [a, b] = this.sides, n0 = -eye[2], e0 = eye[0], R = this.reach + 8, [on, oe] = D.ice.origin; for (const s of this.sets) s.n = 0;
    const put = (s, row) => { if (8 * s.n + 8 > s.data.length) { const more = new Float32Array(2 * s.data.length); more.set(s.data); s.data = more; } s.data.set(row, 8 * s.n++); };
    for (let i = Math.floor((n0 - on - R) / a); i <= Math.floor((n0 - on + R) / a); i++) for (let j = Math.floor((e0 - oe - R) / b); j <= Math.floor((e0 - oe + R) / b); j++) {
      const u = on + a * i, w = oe + b * j; if (this.empty(i, j, u, w)) continue;
      for (let k = 0; k < this.tile.length; k++) { const t = this.tile[k]; let n = u + t[0], e = w + t[1], q = t[3]; const c = this.state(n, e); if (c < .5 || c > 65534) continue; const age = c < 1.5 ? 1e3 : now - (c - 2) * .1; if (age < 0) continue;
        const way = this.moved.get(this.key(i, j, k)); if (way && way[0][0] < now) { let l = 0, h = way.length - 1; while (l < h) { const m = (l + h + 1) >> 1; if (way[m][0] <= now) l = m; else h = m - 1; } const p = way[l], z = way[Math.min(l + 1, way.length - 1)], f = z[0] > p[0] ? Math.min((now - p[0]) / Math.min(z[0] - p[0], 1.2), 1) : 0; n = p[1] + (z[1] - p[1]) * f; e = p[2] + (z[2] - p[2]) * f; q = p[3] + (z[3] - p[3]) * f; }
        const d = Math.hypot(n - n0, e - e0, eye[1]); if (d > R) continue; const y = (t[3] * 7.31) % 1; put(this.sets[d < this.near && this.flat ? t[4] % this.flat : this.flat], [e, -n, t[2], q, Math.min(age, 1e3), y, .86 + .22 * ((t[3] * 3.77) % 1), 0]); } }
    return this.sets.reduce((n, s) => n + s.n, 0);
  },
  empty(i, j, u, w) { // a tile without broken ice at any time
    const name = i + ' ' + j; this.known = this.known && this.known.of === D ? this.known : Object.assign(new Map(), {of: D}); if (!this.known.has(name)) { let some = false; const [a, b] = this.sides, d = Math.max(D.ice.spacing, 1); for (let x = 0; x < a && !some; x += d) for (let y = 0; y < b && !some; y += d) { const c = this.state(u + x, w + y); some = c > .5 && c < 65534.5; } this.known.set(name, !some); } return this.known.get(name);
  },
  draw(VP, eye) {
    if (!this.shapes) return; this.gather(eye); const ships = new Float32Array(16), hulls = new Float32Array(16), big = V.filter(v => v.surface && v.size[1] > 2 * D.ice.floes.size).slice(0, 4);
    big.forEach((v, i) => { const p = inWorld(v.state.position), h = v.state.euler[2]; ships.set([p[0], p[2], Math.cos(h), Math.sin(h)], 4 * i); hulls.set([v.hull[0], v.hull[1], v.hull[2], 0], 4 * i); });
    Object.assign(shared, {uShips: ships, uHulls: hulls, uShipCount: big.length, uFloe: D.ice.floes.size}); use(this.P, {uVP: VP, uThick: this.thick, uGlass: 0, uClip: 0});
    this.sets.forEach((s, i) => { if (!s.n) return; set('uHome', this.home[i]); const g = instanced(this.shapes[i], s.data.subarray(0, 8 * s.n), 8, 5); draw(g); gl.deleteBuffer(g.buffers[g.buffers.length - 1]); });
  }
};
