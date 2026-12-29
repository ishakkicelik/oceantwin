// Offshore platforms: columns, pontoons and deck, the turbine that turns, and the mooring lines with the links of their chains.
'use strict';
const TO_BODY = new Float32Array([0, 1, 0, 0, 0, 0, -1, 0, -1, 0, 0, 0, 0, 0, 0, 1]); // from the axes of the viewer back to forward, starboard, down
const axesAt = (x, y, z, o) => new Float32Array([...x, 0, ...y, 0, ...z, 0, ...o, 1]);
const LINES = {chain: [[.13, .095, .07], .1, .85, 'pipe'], stud_chain: [[.13, .095, .07], .1, .85, 'pipe'], rope: [[.30, .33, .36], 0, .8, 'plain'], pipe: [[.62, .38, .03], 0, .5, 'plain']};
const offshore = {
  links: new Map(), near: 26, // m from the camera in which every link of a chain is drawn

  prepare(v) {
    if (v.frame) {
      v.solidFrame = land.build(v.frame.parts); const t = v.frame.turbine; v.high = Math.max(...v.frame.parts.flatMap(p => p.shape === 'tube' ? [-p.a[2], -p.b[2]] : [-p.center[2]]));
      if (t) { if (t.way) t.way = unpack(t.way); t.house = land.build(this.nacelle(t)); t.wing = this.blade(t); v.high = t.height + t.blade[t.blade.length - 1][0]; }
    }
    const m = v.mooring; if (!m) return; m.looks.forEach(q => q.forEach(([look, , d]) => { if (look.endsWith('chain') && !this.links.has(look + d)) this.links.set(look + d, this.link(d, look === 'stud_chain')); }));
    const cut = (p, n) => Array.from({length: n}, (_, k) => p.slice(k * p.length / n, (k + 1) * p.length / n)), size = m.start.length; m.start = cut(m.start, m.lines);
    if (m.way) { const p = unpack(m.way); m.sets = cut(p, p.length / size).map(q => cut(q, m.lines)); } m.sums = m.lengths.map(q => q.reduce((a, b) => a + b, 0));
  },
  release(v) { discard(v.solidFrame); if (v.frame && v.frame.turbine) { discard(v.frame.turbine.house); discard(v.frame.turbine.wing); } },

  nacelle(t) { // axes: into the wind along the shaft, to the side, up. The origin is the hub
    const [L, W] = t.nacelle, white = 'steel_white', x = -1.5 - .5 * L;
    return [{shape: 'box', center: [x, 0, 0], size: [L, W, W], yaw: 0, pitch: 0, material: white}, {shape: 'box', center: [x - .12 * L, 0, .5 * W + .3], size: [.45 * L, .62 * W, .6], yaw: 0, pitch: 0, material: white},
      {shape: 'tube', a: [x - .42 * L, .25 * W, .5 * W], b: [x - .42 * L, .25 * W, .5 * W + 2.4], radius: .06, top: .05, material: 'steel'}, {shape: 'tube', a: [x - .42 * L, -.25 * W, .5 * W], b: [x - .42 * L, -.25 * W, .5 * W + .9], radius: .16, top: .16, material: 'red'},
      {shape: 'tube', a: [-1.6, 0, 0], b: [1.2, 0, 0], radius: 1.12 * t.hub, top: 1.12 * t.hub, material: white}, {shape: 'tube', a: [1.2, 0, 0], b: [2.2, 0, 0], radius: 1.12 * t.hub, top: .8 * t.hub, material: white}, {shape: 'tube', a: [2.2, 0, 0], b: [2.8, 0, 0], radius: .8 * t.hub, top: .25 * t.hub, material: white}];
  },
  blade(t) { // axes: out along the blade, the way of the front edge, down the wind. Rows of the table: radius, length, chord, twist in degrees. The thickness of the sections is assumed, the forces use the table
    const m = {v: [], i: []}, c = MATERIALS.steel_white, rows = t.blade, R = rows[rows.length - 1][0] + .5 * rows[rows.length - 1][1], N = 22, read = (r, k) => { let i = 0; while (i + 2 < rows.length && rows[i + 1][0] < r) i++; const f = clamp((r - rows[i][0]) / (rows[i + 1][0] - rows[i][0]), 0, 1); return rows[i][k] + f * (rows[i + 1][k] - rows[i][k]); };
    const thick = r => { const s = [[.13, 1], [.19, .42], [.25, .35], [.35, .30], [.44, .25], [.55, .21], [.65, .18], [1, .18]], q = r / R; let i = 0; while (i + 2 < s.length && s[i + 1][0] < q) i++; const f = clamp((q - s[i][0]) / (s[i + 1][0] - s[i][0]), 0, 1); return s[i][1] + f * (s[i + 1][1] - s[i][1]); }, S = 40, points = [];
    for (let k = 0; k <= S; k++) { const r = t.hub + (R - t.hub) * k / S, chord = read(r, 2) * (k === S ? .25 : k === S - 1 ? .8 : 1), a = read(r, 3) * Math.PI / 180, h = thick(r), round = clamp((h - .42) / .58, 0, 1), C = Math.cos(a), Z = Math.sin(a), row = [];
      for (let j = 0; j < N; j++) { const q = 2 * Math.PI * j / N, x = .5 - .5 * Math.cos(q), wing = 5 * h * (.2969 * Math.sqrt(x) - .126 * x - .3516 * x * x + .2843 * x ** 3 - .1015 * x ** 4) * Math.sign(Math.sin(q)), y = round * .5 * Math.sin(q) + (1 - round) * wing, e = (.25 + .25 * round - x) * chord, w = y * chord; row.push([r, C * e + Z * w, -Z * e + C * w]); } points.push(row); }
    for (let k = 0; k <= S; k++) for (let j = 0; j <= N; j++) { const p = points[k][j % N], a = sub(points[Math.min(k + 1, S)][j % N], points[Math.max(k - 1, 0)][j % N]), b = sub(points[k][(j + 1) % N], points[k][(j + N - 1) % N]); land.vertex(m, p, unit(cross(b, a)), c, 0, [j, p[0]]); if (k < S && j < N) { const q = k * (N + 1) + j; m.i.push(q, q + 1, q + N + 1, q + 1, q + N + 2, q + N + 1); } }
    return geometry(m.v, m.i, [3, 3, 3, 3, 2]);
  },
  link(d, stud) { // a link of a chain with the nominal diameter d: 6 d long and 3.6 d wide, the next one follows after 4 d
    const m = {v: [], i: []}, c = LINES.chain, r = 1.3 * d, s = 1.2 * d, way = [], M = 8; for (let k = 0; k < 9; k++) { const a = -Math.PI / 2 + Math.PI * k / 8; way.push([s + r * Math.cos(a), r * Math.sin(a), Math.cos(a), Math.sin(a)]); } for (let k = 0; k < 9; k++) { const a = Math.PI / 2 + Math.PI * k / 8; way.push([-s + r * Math.cos(a), r * Math.sin(a), Math.cos(a), Math.sin(a)]); }
    way.push(way[0]); way.forEach(([x, y, u, w], k) => { for (let j = 0; j <= M; j++) { const a = 2 * Math.PI * j / M, n = [u * Math.cos(a), w * Math.cos(a), Math.sin(a)]; land.vertex(m, add([x, y, 0], mulS(n, .5 * d)), n, c, 0, [k * d, j * d * .4]); if (k + 1 < way.length && j < M) { const q = k * (M + 1) + j; m.i.push(q, q + 1, q + M + 1, q + 1, q + M + 2, q + M + 1); } } });
    if (stud) { const b = m.v.length / 14; for (const y of [-r, r]) for (let j = 0; j <= M; j++) { const a = 2 * Math.PI * j / M, n = [Math.cos(a), 0, Math.sin(a)]; land.vertex(m, [.42 * d * n[0], y, .42 * d * n[2]], n, c, 0, [y, j * d * .3]); } for (let j = 0; j < M; j++) m.i.push(b + j, b + j + 1, b + M + 1 + j, b + j + 1, b + M + 2 + j, b + M + 1 + j); }
    return geometry(m.v, m.i, [3, 3, 3, 3, 2]);
  },

  frames(prog, VP, clip) {
    let used = false; for (const v of V) { if (!v.frame) continue; if (!used) use(prog, {uVP: VP, uClip: clip ? 1 : 0}); used = true; if (v.solidFrame) { set('uModel', M4.mul(v.pose, TO_BODY)); draw(v.solidFrame); }
      const t = v.frame.turbine; if (!t) continue; let [angle, pitch, yaw] = t.start; if (t.way && !live) { const x = clamp(now / v.step, 0, t.way.length - 1.0001), k = Math.floor(x), a = t.way[k], b = t.way[Math.min(k + 1, t.way.length - 1)]; [angle, pitch, yaw] = a.map((q, j) => q + (x - k) * (b[j] - q)); }
      const [cy, sy, ct, st] = [Math.cos(yaw), Math.sin(yaw), Math.cos(t.tilt), Math.sin(t.tilt)], ahead = [ct * cy, ct * sy, -st], side = [-sy, cy, 0]; let up = cross(ahead, side); if (up[2] > 0) up = mulS(up, -1); const hub = add([0, 0, -t.height], mulS([cy, sy, 0], t.overhang * ct)); // height of the hub
      set('uModel', M4.mul(v.pose, M4.mul(axesAt(ahead, side, up, hub), TO_BODY))); draw(t.house);
      for (let k = 0; k < t.blades; k++) { const a = angle + 2 * Math.PI * k / t.blades, out = add(mulS(add(mulS(up, Math.cos(a)), mulS(side, -Math.sin(a))), Math.cos(t.cone)), mulS(ahead, Math.sin(t.cone))), along = unit(cross(out, ahead)), behind = cross(out, along), c = Math.cos(pitch), s = Math.sin(pitch);
        set('uModel', M4.mul(v.pose, axesAt(out, add(mulS(along, c), mulS(behind, -s)), add(mulS(behind, c), mulS(along, s)), hub))); draw(t.wing); } }
  },

  // A smooth curve through the points of a line, and thin tubes along it. Close to the camera the chain has its links
  curve(p) { const at = k => p[clamp(k, 0, p.length - 1)], out = []; for (let k = 0; k + 1 < p.length; k++) for (let j = 0; j < 5; j++) { const t = j / 5, [u, v, w, z] = [at(k - 1), at(k), at(k + 1), at(k + 2)]; out.push(v.map((x, c) => .5 * (2 * x + (w[c] - u[c]) * t + (2 * u[c] - 5 * x + 4 * w[c] - z[c]) * t * t + (3 * x - u[c] - 3 * w[c] + z[c]) * t * t * t))); } out.push(p[p.length - 1]); return out.map(inWorld); },
  moorings(prog, VP, eye, clip = false) {
    for (const v of V) { const m = v.mooring; if (!m) continue; const x = m.sets && !live ? clamp(now / m.step, 0, m.sets.length - 1) : 0, i = Math.floor(x), f = x - i, mesh = {v: [], i: []}, close = [];
      for (let n = 0; n < m.lines; n++) { if (m.broken && m.broken[n] !== null && m.broken[n] !== undefined && now >= m.broken[n]) continue; const a = m.sets ? m.sets[i][n] : m.start[n], b = m.sets ? m.sets[Math.min(i + 1, m.sets.length - 1)][n] : a; if (!isFinite(a[0][0]) || !isFinite(b[0][0])) continue;
        const line = this.curve(a.map((p, k) => p.map((q, c) => q + f * (b[k][c] - q)))), s = [0]; for (let k = 1; k < line.length; k++) s.push(s[k - 1] + Math.hypot(...sub(line[k], line[k - 1]))); const total = s[s.length - 1], scale = total / m.sums[n]; let from = 0;
        m.looks[n].forEach(([look, width, d], j) => { const to = from + m.lengths[n][j] * scale; this.piece(mesh, line, s, from, to, look, width, d, eye, close); from = to; }); }
      use(prog, {uVP: VP, uClip: clip ? 1 : 0, uModel: M4.identity}); if (mesh.i.length) { const g = geometry(mesh.v, mesh.i, [3, 3, 3, 3, 2]); draw(g); discard(g); } for (const [key, M] of close) { set('uModel', M); draw(this.links.get(key)); } }
  },
  piece(mesh, line, s, from, to, look, width, d, eye, close) {
    const chain = look.endsWith('chain'), R = chain ? .95 * d : .5 * width, c = LINES[look], M = 8, point = q => { let k = 0; while (k + 2 < s.length && s[k + 1] < q) k++; return this.along(line, s, q, k); }; let last = null;
    const ring = (p, t, l) => { const x = unit(cross(Math.abs(t[1]) < .9 ? [0, 1, 0] : [1, 0, 0], t)), y = cross(t, x), b = mesh.v.length / 14; for (let j = 0; j <= M; j++) { const a = 2 * Math.PI * j / M, e = add(mulS(x, Math.cos(a)), mulS(y, Math.sin(a))); land.vertex(mesh, add(p, mulS(e, R)), e, c, 0, [a * R, l]); } if (last !== null) for (let j = 0; j < M; j++) mesh.i.push(last + j, last + j + 1, b + j, last + j + 1, b + j + 1, b + j); last = b; };
    for (let k = 0; k + 1 < line.length; k++) { const a = Math.max(from, s[k]), b = Math.min(to, s[k + 1]); if (b <= a) continue; const t = unit(sub(line[k + 1], line[k])), rel = sub(eye, line[k]), foot = s[k] + dot(rel, t), off = Math.hypot(...sub(rel, mulS(t, foot - s[k]))), half = off < this.near ? Math.sqrt(this.near ** 2 - off ** 2) : 0, lo = clamp(foot - half, a, b), hi = clamp(foot + half, a, b), at = q => add(line[k], mulS(t, q - s[k]));
      if (!chain || !half || hi <= lo) { ring(at(a), t, a); ring(at(b), t, b); continue; }
      if (lo > a) { ring(at(a), t, a); ring(at(lo), t, lo); } last = null; if (hi < b) { ring(at(hi), t, hi); ring(at(b), t, b); }
      const e = unit(cross(t, Math.abs(t[1]) < .95 ? [0, 1, 0] : [1, 0, 0])), g = cross(e, t); for (let n = Math.ceil(lo / (4 * d)); n * 4 * d < hi && close.length < 700; n++) { const q = Math.SQRT1_2, w = n % 2 ? 1 : -1, y = add(mulS(e, q), mulS(g, w * q)), z = cross(t, y); close.push([look + d, axesAt(t, y, z, at(n * 4 * d))]); } }
  }
};
