// Vehicle shapes, made from simple solids. Body axes: x forward, y starboard, z down (m).
'use strict';
const Mesh = () => ({v: [], i: []});
// Vertex: position 3, normal 3, color 3, metal, roughness, glow
function vert(m, p, n, c) { m.v.push(p[0], p[1], p[2], n[0], n[1], n[2], c[0], c[1], c[2], c[3] || 0, c[4] === undefined ? .5 : c[4], c[5] || 0); return m.v.length / 12 - 1; }
// Frame with its third axis along d.
function frame(d) { d = unit(d); const h = Math.abs(d[2]) < .9 ? [0, 0, 1] : [1, 0, 0], a = unit(cross(h, d)); return [a, cross(d, a), d]; }
const place = (f, o, x, y, z) => add(o, add(add(mulS(f[0], x), mulS(f[1], y)), mulS(f[2], z)));

// Solid of revolution. profile is a list of [distance along the axis, radius].
function lathe(m, o, axis, profile, c, n = 28, colors = null) {
  const f = frame(axis);
  for (let j = 0; j < profile.length - 1; j++) {
    const [z0, r0] = profile[j], [z1, r1] = profile[j + 1], len = Math.hypot(z1 - z0, r1 - r0) || 1;
    const nr = (z1 - z0) / len, nz = -(r1 - r0) / len, col = colors ? colors[j] : c;
    const smooth = (k, l) => { // average with the neighbor when the edge is not sharp
      if (l < 0 || l >= profile.length - 1) return [nr, nz];
      const [a0, b0] = profile[l], [a1, b1] = profile[l + 1], q = Math.hypot(a1 - a0, b1 - b0) || 1, mr = (a1 - a0) / q, mz = -(b1 - b0) / q;
      if (mr * nr + mz * nz < .75) return [nr, nz];
      const s = Math.hypot(nr + mr, nz + mz); return [(nr + mr) / s, (nz + mz) / s];
    };
    const n0 = smooth(0, j - 1), n1 = smooth(1, j + 1), base = m.v.length / 12;
    for (let i = 0; i <= n; i++) {
      const t = 2 * Math.PI * i / n, x = Math.cos(t), y = Math.sin(t), O = [0, 0, 0];
      vert(m, place(f, o, r0 * x, r0 * y, z0), place(f, O, n0[0] * x, n0[0] * y, n0[1]), col);
      vert(m, place(f, o, r1 * x, r1 * y, z1), place(f, O, n1[0] * x, n1[0] * y, n1[1]), col);
      if (i < n) { const b = base + 2 * i; m.i.push(b, b + 2, b + 1, b + 1, b + 2, b + 3); }
    }
  }
}
const rod = (m, a, b, r, c, n = 12) => { const d = sub(b, a), L = Math.hypot(...d); lathe(m, a, d, [[0, 0], [0, r], [L, r], [L, 0]], c, n); };
const pipe = (m, pts, r, c) => { for (let i = 0; i + 1 < pts.length; i++) { rod(m, pts[i], pts[i + 1], r, c); ball(m, pts[i + 1], r, c, 8); } };
function ball(m, o, r, c, n = 16) { const p = []; for (let i = 0; i <= n / 2; i++) { const t = Math.PI * i / (n / 2); p.push([-r * Math.cos(t), r * Math.sin(t)]); } lathe(m, o, [1, 0, 0], p, c, n); }

// Box with rounded edges: a loft of rounded rectangles.
function slab(m, o, s, r, c) {
  const [L, B, H] = s; r = Math.min(r, .49 * L, .49 * B, .49 * H);
  const sections = [];
  for (const [side, order] of [[-1, [0, 1, 2, 3, 4]], [1, [4, 3, 2, 1, 0]]]) for (const k of order) {
    const t = k / 4 * Math.PI / 2, inset = r * (1 - Math.sin(t)), x = side * (L / 2 - r * (1 - Math.cos(t)));
    sections.push(roundRect(o, x, B / 2 - inset, H / 2 - inset, Math.max(r * Math.sin(t), 1e-4)));
  }
  loft(m, sections, c);
}
function roundRect(o, x, b, h, r) {
  const out = [];
  for (const [sy, sz, a0] of [[1, 1, 0], [-1, 1, 1], [-1, -1, 2], [1, -1, 3]])
    for (let k = 0; k <= 4; k++) { const t = (a0 + k / 4) * Math.PI / 2; out.push([o[0] + x, o[1] + sy * (b - r) + r * Math.cos(t), o[2] + sz * (h - r) + r * Math.sin(t)]); }
  return out;
}
// Surface through closed sections, with caps. Normals from the neighbors, split at sharp edges.
function loft(m, sections, c, caps = true) {
  const n = sections[0].length;
  for (let j = 0; j + 1 < sections.length; j++) for (let i = 0; i < n; i++) {
    const a = sections[j][i], b = sections[j][(i + 1) % n], d = sections[j + 1][i], e = sections[j + 1][(i + 1) % n];
    quad(m, a, b, e, d, c, sections, j, i, n);
  }
  if (caps) for (const [s, sign] of [[sections[0], -1], [sections[sections.length - 1], 1]]) {
    const o = mulS(s.reduce(add), 1 / n); let N = [0, 0, 0]; for (let i = 0; i < n; i++) N = add(N, cross(sub(s[i], o), sub(s[(i + 1) % n], o)));
    const inside = sections[sign < 0 ? 1 : sections.length - 2].reduce(add); N = unit(N); if (dot(N, sub(o, mulS(inside, 1 / n))) < 0) N = mulS(N, -1);
    const k = vert(m, o, N, c), f = s.map(p => vert(m, p, N, c)); for (let i = 0; i < n; i++) m.i.push(k, f[i], f[(i + 1) % n]);
  }
}
const faceNormal = (S, j, i, n) => { j = Math.max(0, Math.min(S.length - 2, j)); i = (i + n) % n; const a = S[j][i], b = S[j][(i + 1) % n], d = S[j + 1][i], e = S[j + 1][(i + 1) % n]; return unit(cross(sub(e, a), sub(d, b))); };
function quad(m, a, b, e, d, c, S, j, i, n) {
  const F = faceNormal(S, j, i, n), k = m.v.length / 12;
  for (const [p, jj, ii] of [[a, j, i], [b, j, i + 1], [e, j + 1, i + 1], [d, j + 1, i]]) {
    let N = [0, 0, 0]; for (const [u, w] of [[jj, ii], [jj - 1, ii], [jj, ii - 1], [jj - 1, ii - 1]]) { const q = faceNormal(S, u, w, n); if (dot(q, F) > .6) N = add(N, q); }
    vert(m, p, unit(dot(N, N) > 1e-9 ? N : F), c);
  }
  m.i.push(k, k + 1, k + 2, k, k + 2, k + 3);
}
// Plate in the x-z plane between an outline and a hole (both lists of [x, z], same length).
function plate(m, y, t, outer, inner, c) {
  const n = outer.length, P = (q, s) => [q[0], y + s * t / 2, q[1]];
  for (let i = 0; i < n; i++) {
    const k = (i + 1) % n, flat = (a, b, d, e, N) => { const v = [a, b, d, e].map(p => vert(m, p, N, c)); m.i.push(v[0], v[1], v[2], v[0], v[2], v[3]); };
    for (const s of [-1, 1]) flat(P(outer[i], s), P(outer[k], s), P(inner[k], s), P(inner[i], s), [0, s, 0]);
    for (const [O, g] of [[outer, 1], [inner, -1]]) { const d = [O[k][0] - O[i][0], O[k][1] - O[i][1]], q = Math.hypot(...d) || 1; flat(P(O[i], -1), P(O[k], -1), P(O[k], 1), P(O[i], 1), [g * d[1] / q, 0, -g * d[0] / q]); }
  }
}
// Rounded rectangle outline in the x-z plane with n points.
function outline(x0, x1, z0, z1, r, per = 6) { const o = []; for (const [cx, cz, a] of [[x1 - r, z1 - r, 0], [x0 + r, z1 - r, 1], [x0 + r, z0 + r, 2], [x1 - r, z0 + r, 3]]) for (let k = 0; k < per; k++) { const t = (a + k / (per - 1)) * Math.PI / 2; o.push([cx + r * Math.cos(t), cz + r * Math.sin(t)]); } return o; }
const NACA = t => 5 * t * 1; // thickness factor of a symmetric fin
function fin(m, root, chord, span, tip, sweep, dir, thick, c) { // dir: unit vector of the span, chord along x
  const side = unit(cross([1, 0, 0], dir)), S = [];
  for (const s of [0, .5, .92, 1]) {
    const ch = chord + (tip - chord) * s, x0 = root[0] - sweep * s, th = thick * (s === 1 ? .3 : 1) * ch, pts = [];
    for (let k = 0; k < 16; k++) { const t = 2 * Math.PI * k / 16, x = .5 * (1 + Math.cos(t)), y = Math.sign(Math.sin(t)) * th * (1.4845 * Math.sqrt(1 - x + 1e-9) - .63 * (1 - x) - 1.758 * (1 - x) ** 2 + 1.4215 * (1 - x) ** 3 - .5075 * (1 - x) ** 4); pts.push(add([x0 - ch * (1 - x), root[1], root[2]], add(mulS(dir, s * span), mulS(side, y)))); }
    S.push(pts);
  }
  loft(m, S, c);
}
function propeller(r, hub, blades, c, hubColor, pitch = .5) { // spins about z
  const m = Mesh();
  lathe(m, [0, 0, 0], [0, 0, 1], [[-.55 * hub, 0], [-.5 * hub, hub * .9], [.5 * hub, hub], [1.2 * hub, hub * .7], [1.6 * hub, 0]], hubColor, 16);
  for (let b = 0; b < blades; b++) {
    const S = []; for (let k = 0; k <= 5; k++) {
      const s = k / 5, R = hub * .8 + (r - hub * .8) * s, w = r * (.5 + .5 * Math.sin(Math.PI * Math.min(1, .25 + .75 * s))) * .62 * (k === 5 ? .55 : 1), a = Math.atan2(pitch * r, R + .15 * r), t0 = 2 * Math.PI * b / blades + .35 * s, pts = [];
      for (const [u, h] of [[-.5, 0], [-.2, .05], [.2, .05], [.5, 0], [.2, -.03], [-.2, -.03]]) { const along = u * w, up = h * w; const y = along * Math.cos(a) - up * Math.sin(a), z = along * Math.sin(a) + up * Math.cos(a), t = t0 + y / R; pts.push([R * Math.cos(t), R * Math.sin(t), z]); }
      S.push(pts);
    } loft(m, S, c);
  } return m;
}
// Colors: r, g, b (linear), metal, roughness, glow
const C = {black: [.018, .019, .021, 0, .55], frame: [.03, .032, .036, 0, .62], blue: [.012, .16, .42, 0, .34], anod: [.02, .1, .3, .7, .32], alu: [.55, .57, .6, 1, .34], steel: [.35, .36, .38, 1, .3], dark: [.05, .055, .06, .1, .45], glass: [.05, .07, .085, 0, .05], lens: [.01, .01, .012, 0, .08], yellow: [.86, .37, .012, 0, .33], orange: [.72, .13, .012, 0, .38], white: [.72, .72, .7, 0, .4], grey: [.2, .21, .22, 0, .5], lamp: [1, .97, .85, 0, .2, 6], red: [.6, .02, .01, 0, .3, 1.2], green: [.02, .5, .08, 0, .3, 1.2], board: [.02, .13, .06, 0, .5], copper: [.6, .3, .12, 1, .35], tether: [.9, .36, .02, 0, .6]};

function ducted(m, o, axis, r, L) {
  lathe(m, o, axis, [[-L * .5, r * .86], [-L * .5, r * 1.04], [-L * .36, r * 1.12], [L * .25, r * 1.08], [L * .5, r * .98], [L * .5, r * .88], [0, r * .84], [-L * .5, r * .86]], C.black, 32);
  const f = frame(axis);
  for (let k = 0; k < 3; k++) { const t = 2 * Math.PI * k / 3 + .4, e = [Math.cos(t), Math.sin(t)]; rod(m, place(f, o, .2 * r * e[0], .2 * r * e[1], L * .33), place(f, o, .9 * r * e[0], .9 * r * e[1], L * .33), .055 * r, C.black, 8); }
  lathe(m, o, axis, [[-L * .1, 0], [-L * .1, r * .3], [L * .42, r * .3], [L * .6, r * .16], [L * .64, 0]], C.dark, 20);
}
function buildRov(v) {
  const [L, B, H] = v.size, m = Mesh(), spin = [], G = Mesh();
  const w = .338 / .575 * B, h = H, z0 = -h / 2, z1 = h / 2;  // width of the center part
  for (const s of [-1, 1]) { // side plates with a window, rails and skids
    plate(m, s * w / 2, .0125, outline(-L / 2, L / 2, z0 + .035, z1, .03), outline(-L * .36, L * .36, z0 + .115, z1 - .055, .03), C.frame);
    rod(m, [-L * .49, s * w / 2, z1 - .006], [L * .49, s * w / 2, z1 - .006], .0085, C.black);
    // Foam blocks under blue covers
    slab(m, [0, s * w * .29, z0 + .034], [L * .93, w * .37, .068], .022, C.blue);
    for (const x of [-.33, 0, .33]) slab(m, [L * x, s * w * .29, z0 - .001], [.055, w * .22, .006], .003, C.black);
    for (const x of [-.4, .4]) for (const z of [z0 + .1, z1 - .03]) rod(m, [L * x, s * (w / 2 + .004), z], [L * x, s * (w / 2 + .0105), z], .006, C.steel, 10);
  }
  for (const x of [-.4, .4]) slab(m, [L * x, 0, z1 - .018], [.045, w, .012], .004, C.frame); // cross members
  slab(m, [0, 0, z1 - .012], [L * .62, w * .92, .008], .003, C.frame);
  // Electronics tube with end caps, circuit boards, dome and camera
  const ez = z0 + .083, er = .057;
  lathe(m, [-.155, 0, ez], [1, 0, 0], [[-.02, 0], [-.02, er * 1.03], [.006, er * 1.03], [.006, er * .9]], C.anod, 36);
  lathe(m, [.135, 0, ez], [1, 0, 0], [[-.006, er * .9], [-.006, er * 1.05], [.016, er * 1.05], [.016, er * .92]], C.anod, 36);
  slab(m, [-.01, 0, ez], [.26, .078, .006], .002, C.board); slab(m, [-.03, 0, ez - .018], [.16, .06, .012], .002, C.dark); slab(m, [.05, .012, ez - .012], [.05, .035, .012], .002, C.alu);
  slab(m, [-.02, 0, ez + .02], [.2, .07, .02], .004, C.dark);
  slab(m, [.155, 0, ez], [.012, .042, .042], .004, C.black); rod(m, [.158, 0, ez], [.178, 0, ez], .011, C.black, 20); rod(m, [.176, 0, ez], [.1795, 0, ez], .0085, C.lens, 20);
  lathe(G, [-.15, 0, ez], [1, 0, 0], [[0, er], [.29, er]], C.glass, 40);
  const dome = []; for (let k = 0; k <= 10; k++) { const t = k / 10 * Math.PI / 2; dome.push([.151 + er * .86 * Math.sin(t), er * .95 * Math.cos(t)]); } lathe(G, [0, 0, ez], [1, 0, 0], dome, C.glass, 40);
  for (let k = 0; k < 7; k++) { const t = 2 * Math.PI * k / 7; rod(m, [-.176, .034 * Math.cos(t), ez + .034 * Math.sin(t)], [-.2, .034 * Math.cos(t), ez + .034 * Math.sin(t)], .0065, k % 3 ? C.anod : C.steel, 10); }
  // Battery tube
  lathe(m, [-.17, 0, z1 - .062], [1, 0, 0], [[0, 0], [0, .044], [.02, .044], [.02, .0405], [.3, .0405], [.3, .044], [.32, .044], [.325, .03], [.325, 0]], C.dark, 32, [C.anod, C.anod, C.anod, C.dark, C.anod, C.anod, C.anod, C.anod]);
  // Lights at the front, below the dome
  const lamps = []; for (const s of [-1, 1]) { const o = [L * .43, s * w * .33, z1 - .066]; lathe(m, o, [1, 0, 0], [[-.034, 0], [-.034, .017], [.006, .021], [.006, .0165]], C.anod, 20); lathe(m, o, [1, 0, 0], [[.004, .0165], [.0055, 0]], C.lamp, 20); lamps.push(o); rod(m, add(o, [-.015, 0, .012]), add(o, [-.015, 0, .05]), .006, C.black); }
  // Cables and tether
  for (const s of [-1, 1]) pipe(m, [[-.198, s * .02, ez], [-.215, s * .06, ez + .01], [-.2, s * .12, ez + .03], [-.15, s * .15, ez + .02]], .0036, C.black);
  pipe(m, [[-.198, 0, ez - .02], [-.24, 0, ez - .03], [-.3, .01, ez - .06], [-.4, .03, ez - .13]], .0042, C.tether);
  const prop = propeller(.036, .0105, 3, C.blue, C.steel);
  v.thrusters.forEach((t, k) => {
    const o = t.position, a = t.axis; ducted(m, o, a, .0395, .052);
    if (Math.abs(a[2]) > .5) { // arm of a vertical thruster
      const s = Math.sign(o[1]); slab(m, [o[0], s * (Math.abs(o[1]) + w / 2) / 2 - s * .015, o[2] + .002], [.036, Math.max(.02, Math.abs(o[1]) - w / 2 - .02), .012], .004, C.frame);
      plate(m, s * (w / 2 + .012), .009, outline(o[0] - .035, o[0] + .035, z0 + .06, o[2] + .03, .01), outline(o[0] - .015, o[0] + .015, z0 + .085, o[2] + .005, .006), C.frame);
    } else rod(m, [o[0], o[1], o[2] - .04], [o[0], o[1], z1 - .015], .011, C.black);
    spin.push({mesh: prop, o, a, command: k, rate: 2.2});
  });
  return {body: m, glass: G, spin, lamps, fins: []};
}
function buildAuv(v) {
  const L = v.size[0], R = v.size[1] / 2, m = Mesh(), P = [], col = [], xs = 60;
  for (let k = 0; k <= xs; k++) { // Myring-like hull from tail to nose
    const x = k / xs, tail = .3, nose = .13; let r = 1;
    if (x < tail) { const t = x / tail; r = .16 + .84 * Math.sin(t * Math.PI / 2) ** 1.15; } else if (x > 1 - nose) { const t = (x - 1 + nose) / nose; r = Math.pow(Math.max(0, 1 - t * t), .5); }
    P.push([L * (x - .5), R * r]);
  }
  for (let k = 0; k < xs; k++) { const x = (k + .5) / xs; col.push(x > .93 ? C.black : x < .05 ? C.dark : Math.abs(x - .845) < .009 || Math.abs(x - .6) < .009 || Math.abs(x - .33) < .009 ? C.steel : x > .72 && x < .8 ? C.dark : C.yellow); }
  P.unshift([-.5 * L, 0]); col.unshift(C.dark); lathe(m, [0, 0, 0], [1, 0, 0], P, C.yellow, 44, col);
  for (const y of [-.032, .032]) for (const dx of [-.032, .032]) rod(m, [L * .26 + dx, y, R * .86], [L * .26 + dx, y, R * 1.005], .021, C.black, 18); // DVL
  rod(m, [L * .47, 0, R * .2], [L * .505, 0, R * .2], .014, C.grey, 14);
  fin(m, [.02, 0, -R * .95], .13, .17, .07, .055, [0, 0, -1], .1, C.black); rod(m, [-.045, 0, -R - .165], [-.045, 0, -R - .2], .012, C.red, 12); // antenna mast
  for (const s of [-1, 1]) slab(m, [L * .08, s * R * .985, 0], [.42, .012, .04], .005, C.black); // side-scan sonar
  const ring = L * -.43; const fins = [];
  for (const [dir, command, sign] of [[[0, 0, -1], 0, 1], [[0, 0, 1], 0, 1], [[0, 1, 0], 1, -1], [[0, -1, 0], 1, -1]]) {
    const f = Mesh(); fin(f, [.045, 0, 0], .085, .115, .06, .02, dir, .11, C.black); fins.push({mesh: f, o: add([ring, 0, 0], mulS(dir, R * .5)), a: Math.abs(dir[2]) ? [0, 0, 1] : [0, 1, 0], command, sign});
  }
  return {body: m, spin: [{mesh: propeller(.07, .018, 3, C.copper, C.steel, .7), o: [-L * .5 - .012, 0, 0], a: [-1, 0, 0], command: 2, rate: .006}], lamps: [], fins};
}
function buildUsv(v) {
  const [L, B] = v.size, m = Mesh(), yh = B / 2 - .13, spin = [], stations = 26;
  for (const s of [-1, 1]) {
    const S = [], D = []; for (let k = 0; k <= stations; k++) {
      const x = k / stations, bow = Math.max(0, (x - .62) / .38), w = .135 * Math.pow(Math.max(1e-4, 1 - bow ** 2.4), .62) * (x < .04 ? .92 : 1), keel = .2 - .2 * bow ** 2.6 - .03 * (1 - x) ** 4, deck = -.11 - .075 * bow ** 1.6, pts = [];
      for (let j = 0; j < 22; j++) { const t = 2 * Math.PI * j / 22, cx = Math.cos(t), cz = Math.sin(t), px = Math.sign(cx) * Math.abs(cx) ** .62, pz = Math.sign(cz) * Math.abs(cz) ** (cz > 0 ? .8 : .45); pts.push([L * (x - .5), s * yh + w * px, cz > 0 ? pz * keel : -pz * deck]); }
      S.push(pts);
    } loft(m, S, C.yellow);
    slab(m, [-.1, s * yh, -.116], [L * .62, .17, .012], .005, C.grey); // non-slip deck
    slab(m, [0, s * (yh + .136), -.03], [L * .7, .014, .035], .006, C.black);  // fender
    for (const x of [-.42, .42]) { rod(m, [x, s * yh, -.11], [x, s * yh, -.25], .019, C.alu, 16); rod(m, [x, s * yh, -.113], [x, s * yh, -.125], .04, C.steel, 20); }
    const o = [-L * .44, s * yh, .235]; ducted(m, o, [1, 0, 0], .066, .075); rod(m, [o[0], o[1], o[2] - .06], [o[0], o[1], .1], .015, C.black);
    spin.push({mesh: propeller(.06, .016, 3, C.black, C.steel), o, a: [1, 0, 0], command: s < 0 ? 0 : 1, rate: .28});
    rod(m, [L * .36, s * yh, -.15], [L * .36, s * yh, -.2], .013, s < 0 ? C.red : C.green, 14); // navigation lights
  }
  for (const x of [-.42, .42]) rod(m, [x, -yh, -.25], [x, yh, -.25], .021, C.alu, 18);
  for (const y of [-.2, .2]) rod(m, [-.5, y, -.262], [.5, y, -.262], .017, C.alu, 16);
  slab(m, [-.06, 0, -.35], [.62, .42, .17], .035, C.dark); slab(m, [-.06, 0, -.442], [.56, .37, .016], .007, C.black); // battery and electronics
  slab(m, [.13, 0, -.45], [.12, .2, .012], .004, C.grey); for (const y of [-.13, .13]) slab(m, [-.06, y, -.452], [.3, .02, .02], .006, C.alu);
  const top = -1.12; rod(m, [-.27, 0, -.43], [-.27, 0, top], .017, C.alu, 18); rod(m, [-.27, 0, -.75], [-.02, 0, -.45], .009, C.alu); // mast
  rod(m, [-.27, -.2, top + .13], [-.27, .2, top + .13], .011, C.alu); for (const y of [-.2, .2]) lathe(m, [-.27, y, top + .13], [0, 0, -1], [[0, 0], [0, .05], [.022, .053], [.045, .035], [.05, 0]], C.white, 26); // GNSS
  lathe(m, [-.27, 0, top], [0, 0, -1], [[0, 0], [0, .055], [.05, .055], [.05, 0]], C.black, 26); lathe(m, [-.27, 0, top - .05], [0, 0, -1], [[0, .045], [.025, .045], [.03, 0]], C.lens, 26); // lidar
  rod(m, [-.27, 0, top - .08], [-.27, 0, top - .11], .015, C.white, 14); rod(m, [-.27, .06, top + .13], [-.27, .06, top - .3], .004, C.black);
  slab(m, [-.235, 0, top + .28], [.06, .07, .055], .012, C.white); rod(m, [-.206, 0, top + .28], [-.198, 0, top + .28], .017, C.lens, 18); // camera
  slab(m, [.42, 0, -.255], [.05, .3, .05], .012, C.dark); rod(m, [.42, 0, -.23], [.42, 0, .1], .016, C.alu); rod(m, [.42, 0, .1], [.42, 0, .17], .035, C.black, 22); // sonar pole
  return {body: m, spin, lamps: [], fins: []};
}
// A plain hull from the main dimensions, for vehicles without a model of their own.
function buildShip(v) {
  const m = Mesh(), [L, B, H] = v.size, T = v.hull ? v.hull[2] : .4 * H, S = [], C_ = [[.05, .09, .16, 0, .35], [.62, .63, .62, 0, .4]];
  for (let j = 0; j <= 24; j++) { const s = j / 24, w = .5 * B * (s < .6 ? 1 - .12 * (1 - s / .6) ** 2 : Math.sqrt(Math.max(1 - ((s - .6) / .4) ** 2, 1e-4))), x = L * (s - .5), pts = []; for (let k = 0; k <= 10; k++) { const t = k / 10 * Math.PI; pts.push([x, w * Math.cos(t), T * Math.pow(Math.sin(t), .45) - .02]); } pts.push([x, -w, T - H], [x, w, T - H]); S.push(pts); }
  loft(m, S, C_[0]); slab(m, [-.28 * L, 0, T - H - .22 * H], [.2 * L, .7 * B, .45 * H], .02 * B, C_[1]); return {body: m, spin: [], lamps: [], fins: []};
}
const solidOf = m => { const n = m.v.length / 12, out = new Float32Array(n * 13); for (let i = 0; i < n; i++) { for (let k = 0; k < 12; k++) out[13 * i + k] = m.v[12 * i + k]; out[13 * i + 12] = 1; } return geometry(out, m.i, [3, 3, 3, 3, 1]); };
// A gripper: a tube in front of the vehicle and two jaws that turn about a pin. at: middle of the jaws, w: largest width between them
function buildGripper(at, w) {
  const arm = Mesh(), R = .078, back = [at[0] - R, at[1], at[2]], jaws = [];
  lathe(arm, back, [-1, 0, 0], [[-.012, 0], [-.012, .012], [.01, .017], [.02, .019], [.17, .019], [.18, .012], [.18, 0]], C.anod, 24, [C.black, C.black, C.black, C.anod, C.black, C.black]);
  for (const s of [-1, 1]) slab(arm, [back[0] - .1, at[1] + s * .017, at[2] - .024], [.02, .01, .03], .003, C.frame);
  for (const s of [-1, 1]) { const jaw = Mesh(), y = at[1] + s * .008; // closed: both tips touch in the middle
    pipe(jaw, [[back[0], y, at[2]], [back[0] + .03, at[1] + s * .022, at[2]], [back[0] + .06, at[1] + s * .018, at[2]], [at[0] + .012, at[1] + s * .004, at[2]]], .0052, C.black); slab(jaw, [at[0] + .002, at[1] + s * .004, at[2]], [.034, .007, .018], .002, C.dark); rod(jaw, [back[0], y, at[2] - .008], [back[0], y, at[2] + .008], .006, C.steel, 12);
    jaws.push({g: solidOf(jaw), o: [back[0], y, at[2]], side: s}); }
  return {arm: solidOf(arm), jaws, reach: R};
}
// A deck for drones: plate, white ring and letter H, and posts under it
function buildPad(p) {
  const m = Mesh(), [x, y, z] = p.at, [L, B] = p.size, R = .40 * Math.min(L, B), t = .05, dark = [.05, .06, .065, 0, .7], paint = [.78, .79, .78, 0, .5], edge = [.80, .30, .01, 0, .45], up = z - .0025;
  slab(m, [x, y, z + t / 2], [L, B, t], .012, dark); for (const s of [-1, 1]) { slab(m, [x, y + s * (B / 2 - .02), z - .001], [L, .04, .012], .003, edge); slab(m, [x + s * (L / 2 - .02), y, z - .001], [.04, B, .012], .003, edge); }
  lathe(m, [x, y, z], [0, 0, -1], [[0, R], [.003, R], [.003, .88 * R], [0, .88 * R]], paint, 64); for (const s of [-1, 1]) slab(m, [x, y + s * .30 * R, up], [.86 * R, .13 * R, .004], .001, paint); slab(m, [x, y, up], [.13 * R, .50 * R, .004], .001, paint);
  if (p.posts) for (const sx of [-1, 1]) for (const sy of [-1, 1]) { const a = x + sx * (L / 2 - .12), b = y + sy * (B / 2 - .12); rod(m, [a, b, z + t], [a, b, z + t + p.posts], .028, C.steel, 14); rod(m, [a, b, z + t + .05], [a - sx * .3, b, z + t + .35], .016, C.steel, 10); rod(m, [a, b, z + t + .35], [a - sx * .3, b, z + t + .05], .016, C.steel, 10); }
  return solidOf(m);
}
function buildPerson([, , H]) { // leans back in a life jacket, the head above the water
  const m = Mesh(), skin = [.62, .36, .23, 0, .6], vest = [.85, .20, .01, 0, .5], suit = [.02, .04, .10, 0, .6], top = -H / 2, neck = [-.10, 0, top + .19], hip = [.10, 0, top + .56], way = unit(sub(hip, neck));
  ball(m, [-.13, 0, top + .10], .100, skin, 24); lathe(m, [-.135, 0, top + .085], unit([-.25, 0, -1]), [[0, .107], [.05, .102], [.085, .066], [.098, 0]], [.80, .55, .01, 0, .5], 24); lathe(m, neck, way, [[0, .06], [.015, .14], [.09, .175], [.30, .165], [.36, .14], [.37, 0]], vest, 24);
  for (const s of [-1, 1]) { rod(m, [-.06, s * .15, top + .25], [.12, s * .31, top + .17], .044, vest, 14); rod(m, [.12, s * .31, top + .17], [.34, s * .24, top + .11], .035, skin, 14); ball(m, [.37, s * .23, top + .105], .044, skin, 14); rod(m, [hip[0], s * .08, hip[2] - .04], [hip[0] + .36, s * .11, hip[2] + .10], .068, suit, 14); rod(m, [hip[0] + .36, s * .11, hip[2] + .10], [hip[0] + .66, s * .11, hip[2] + .34], .050, suit, 14); } return solidOf(m);
}
function buildObject(o) {
  if (o.person) return buildPerson(o.box); const m = Mesh(), [L, B, H] = o.box, c = [...o.color, 0, .4];
  if (o.type === 'sphere') ball(m, [0, 0, 0], L / 2, c, 32); else if (o.type === 'cylinder') lathe(m, [0, 0, 0], [1, 0, 0], [[-L / 2, 0], [-L / 2, .46 * B], [-L / 2 + .04 * B, .5 * B], [L / 2 - .04 * B, .5 * B], [L / 2, .46 * B], [L / 2, 0]], c, 32); else slab(m, [0, 0, 0], [L, B, H], .05 * Math.min(L, B, H), c);
  return solidOf(m);
}
const buildVehicle = v => (({rov: buildRov, auv: buildAuv, usv: buildUsv, ship: buildShip})[v.kind] || buildAuv)(v);

// Geometry, moving parts and lamps of a vehicle, from a glTF file (made with Blender) or from the shapes above.
function modelOf(v, file, cable) {
  if (v.frame) return {solid: null, glass: null, moving: [], lamps: [], eye: [0, 0, -v.size[2]]};
  if (file) return readModel(file, cable);
  const b = buildVehicle(v), solid = solidOf;
  return {solid: solid(b.body), glass: b.glass ? solid(b.glass) : null, lamps: b.lamps, eye: v.kind === 'usv' ? [.2, 0, -.95] : null,
    moving: [...b.spin.map(s => { const f = frame(s.a), q = s.mesh.v, w = []; for (let i = 0; i < q.length; i += 12) { const p = place(f, s.o, q[i], q[i + 1], q[i + 2]), n = place(f, [0, 0, 0], q[i + 3], q[i + 4], q[i + 5]); w.push(...p, ...n, ...q.slice(i + 6, i + 12)); } return {g: solid({v: w, i: s.mesh.i}), o: s.o, axis: s.a, command: s.command, rate: s.rate, angle: 0}; }), ...b.fins.map(f => ({g: solid(f.mesh), o: f.o, axis: f.a, command: f.command, turn: -f.sign, angle: 0}))]};
}
// Reads a binary glTF file. Its nodes carry the motion in "extras": spin or turn (number of the command), axis, rate, lamp, eye.
function readModel(text, cable) { // cable: with the first piece of the tether
  const bytes = text instanceof ArrayBuffer ? new Uint8Array(text) : Uint8Array.from(atob(text), c => c.charCodeAt(0)), view_ = new DataView(bytes.buffer), size = view_.getUint32(12, true), json = JSON.parse(new TextDecoder().decode(bytes.subarray(20, 20 + size))), bin = 28 + size, out = {solid: null, glass: null, moving: [], lamps: [], eye: null};
  const read = i => { const a = json.accessors[i], b = json.bufferViews[a.bufferView], n = {SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4}[a.type], [Kind, most] = {5121: [Uint8Array, 255], 5123: [Uint16Array, 65535], 5125: [Uint32Array, 1], 5126: [Float32Array, 1]}[a.componentType], w = b.byteStride || n * Kind.BYTES_PER_ELEMENT, o = bin + (b.byteOffset || 0) + (a.byteOffset || 0), r = new Float32Array(a.count * n), raw = i_ => new Kind(bytes.buffer.slice(o + i_ * w, o + i_ * w + n * Kind.BYTES_PER_ELEMENT)); if (n === 1) return new Kind(bytes.buffer.slice(o, o + a.count * Kind.BYTES_PER_ELEMENT)); for (let k = 0; k < a.count; k++) { const q = raw(k); for (let j = 0; j < n; j++) r[k * n + j] = a.normalized ? q[j] / most : q[j]; } return r; };
  const body = p => [p[0], p[2], -p[1]]; // glTF: x forward, y up, z starboard
  for (const node of json.nodes) {
    const e = node.extras || {}, o = body(node.translation || [0, 0, 0]); if (e.lamp) { out.lamps.push(o); continue; } if (e.eye) { out.eye = o; out.eyeLink = e.link; continue; } if (node.mesh === undefined) continue; const parts = {solid: {v: [], i: []}, glass: {v: [], i: []}};
    for (const p of json.meshes[node.mesh].primitives) { const c = json.materials[p.material]; if (c.name === 'tether' && !cable) continue; const q = c.pbrMetallicRoughness || {}, base = q.baseColorFactor || [1, 1, 1, 1], glow = c.name === 'window' ? -1 : c.emissiveFactor ? Math.max(...c.emissiveFactor) * ((c.extensions && c.extensions.KHR_materials_emissive_strength || {}).emissiveStrength || 1) : 0, t = parts[c.alphaMode === 'BLEND' ? 'glass' : 'solid'], P_ = read(p.attributes.POSITION), N = read(p.attributes.NORMAL), A = p.attributes.COLOR_0 === undefined ? null : read(p.attributes.COLOR_0), m = A ? A.length / (P_.length / 3) : 0, k0 = t.v.length / 13;
      for (let i = 0; i < P_.length / 3; i++) t.v.push(...add(body(P_.subarray(3 * i, 3 * i + 3)), o), ...body(N.subarray(3 * i, 3 * i + 3)), base[0], base[1], base[2], q.metallicFactor === undefined ? 1 : q.metallicFactor, q.roughnessFactor === undefined ? 1 : q.roughnessFactor, glow, A ? A[m * i] : 1); for (const i of read(p.indices)) t.i.push(k0 + i); }
    const make = t => t.i.length ? geometry(t.v, t.i, [3, 3, 3, 3, 1]) : null; if (e.spin === undefined && e.turn === undefined && e.link === undefined) { out.solid = out.solid || make(parts.solid); out.glass = out.glass || make(parts.glass); } else out.moving.push({g: make(parts.solid), o, link: e.link, axis: e.axis || [0, 0, 1], command: e.spin === undefined ? e.turn : e.spin, turn: e.turn === undefined ? 0 : e.gain || 1, rate: e.rate || 1, angle: 0, yaw: e.yaw, pivot: e.pivot});
  }
  return out;
}
