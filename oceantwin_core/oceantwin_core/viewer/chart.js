// The chart: depth areas, structures, routes and vehicles, drawn like a paper chart.
'use strict';
const INK = '#ece7da', DIM = '#97958b', MAGENTA = '#c2307c', PLATE = '#16181a', LINE = '#33373a', AMBER = '#f0a52a', RED = '#e2513a';
const fixed = (x, n) => (Math.abs(x) < .5 * 10 ** -n ? 0 : x).toFixed(n);
const FONT = size => `${size}px OceanTwin, sans-serif`;
const DEPTHS = [[-1e9, '#dfcf9d'], [0, '#a9c79a'], [.6, '#9fc6df'], [5, '#bcd9ea'], [10, '#d8e9f2'], [20, '#f4f6f3']]; // paper chart: land, drying height, shallow to deep water

const chart = {
  view: null,
  prepare() { // the ground as on a paper chart, drawn once
    this.base = null; const t = D.terrain; if (!t) return; const bytes = Uint8Array.from(atob(t.data), c => c.charCodeAt(0)), h = new Int16Array(bytes.buffer), [ni, ei] = t.shape, k = 3, c = document.createElement('canvas'); c.width = ei * k; c.height = ni * k; const g = c.getContext('2d'), im = g.createImageData(c.width, c.height);
    const at = (a, b) => { a = clamp(a, 0, ni - 1.001); b = clamp(b, 0, ei - 1.001); const i = Math.floor(a), j = Math.floor(b), f = a - i, e = b - j, q = (x, y) => h[(i + x) * ei + j + y]; return -t.scale * ((q(0, 0) * (1 - f) + q(1, 0) * f) * (1 - e) + (q(0, 1) * (1 - f) + q(1, 1) * f) * e); };
    const rgb = DEPTHS.map(([, s]) => [1, 3, 5].map(i => parseInt(s.slice(i, i + 2), 16))), band = d => { let b = 0; DEPTHS.forEach(([z], i) => { if (d >= z) b = i; }); return b; };
    let above = []; for (let y = 0; y < c.height; y++) { const row = []; for (let x = 0; x < c.width; x++) { const b = band(at((c.height - 1 - y) / k, x / k)); row.push(b); const edge = x && row[x - 1] !== b || above.length && above[x] !== b, q = edge ? [90, 98, 104] : rgb[b], o = 4 * (y * c.width + x); im.data[o] = q[0]; im.data[o + 1] = q[1]; im.data[o + 2] = q[2]; im.data[o + 3] = 255; } above = row; }
    g.putImageData(im, 0, 0); this.base = {c, west: t.origin[1], north: t.origin[0] + (ni - 1) * t.spacing, w: (ei - 1) * t.spacing, h: (ni - 1) * t.spacing};
  },
  fit(w, h) { const m = 1.22 * Math.max(area.r, 4), s = Math.min(w, h) / (2 * m); return {n: -area.at[2], e: area.at[0], s}; },
  // to: north, east to pixels
  draw(canvas_, see) {
    const r = canvas_.getBoundingClientRect(), k = Math.min(devicePixelRatio || 1, 2), w = r.width, h = r.height; if (!w) return; if (canvas_.width !== Math.round(w * k)) { canvas_.width = Math.round(w * k); canvas_.height = Math.round(h * k); }
    const g = canvas_.getContext('2d'), q = see || this.fit(w, h), X = e => w / 2 + (e - q.e) * q.s, Y = n => h / 2 - (n - q.n) * q.s; this.view = q; g.setTransform(k, 0, 0, k, 0, 0);
    g.fillStyle = DEPTHS[DEPTHS.reduce((b, [z], i) => (D.seabed || 99) >= z ? i : b, 0)][1]; g.fillRect(0, 0, w, h); if (this.base) { const b = this.base; g.imageSmoothingEnabled = true; g.drawImage(b.c, X(b.west), Y(b.north), b.w * q.s, b.h * q.s); }
    if (D.ice) { g.fillStyle = '#f7fafb'; g.strokeStyle = '#7d98a8'; g.lineWidth = 1; for (const a of D.ice.areas) { g.beginPath(); a.forEach((p, i) => g[i ? 'lineTo' : 'moveTo'](X(p[1]), Y(p[0]))); g.closePath(); g.fill(); g.stroke(); } this.channels(g, X, Y, q.s); }
    const step = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find(s => s * q.s > 46) || 10000; g.strokeStyle = 'rgba(60,70,80,.28)'; g.lineWidth = .7; g.fillStyle = '#59605f'; g.font = FONT(9.5); g.textAlign = 'left'; g.textBaseline = 'alphabetic'; g.beginPath();
    for (let e = Math.ceil((q.e - w / 2 / q.s) / step) * step; X(e) < w; e += step) { g.moveTo(X(e), 0); g.lineTo(X(e), h); } for (let n = Math.ceil((q.n - h / 2 / q.s) / step) * step; Y(n) > 0; n += step) { g.moveTo(0, Y(n)); g.lineTo(w, Y(n)); } g.stroke();
    for (const s of D.structures || []) this.structure(g, s, X, Y, q.s);
    for (const s of D.scans || []) if (s.sensor === 'multibeam') { g.fillStyle = s.v.hex; g.globalAlpha = .35; let i = 0; s.count.forEach((n, j) => { if (s.time[j] <= now) for (let a = 0; a < n; a += 6) g.fillRect(X(s.points[i + a][1]) - .7, Y(s.points[i + a][0]) - .7, 1.4, 1.4); i += n; }); g.globalAlpha = 1; }
    for (const v of V) { if (v.path) { g.strokeStyle = MAGENTA; g.lineWidth = 1.2; g.setLineDash([6, 4]); g.beginPath(); v.path.forEach((p, i) => g[i ? 'lineTo' : 'moveTo'](X(p[1]), Y(p[0]))); g.stroke(); g.setLineDash([]); } }
    for (const s of D.plans || []) plansNow(s).forEach((p, i, all) => { p = all[all.length - 1 - i]; const best = i === all.length - 1; g.strokeStyle = best ? '#d4570a' : 'rgba(255,255,255,.75)'; g.lineWidth = best ? 1.8 : .8; g.beginPath(); p.forEach((q, k) => g[k ? 'lineTo' : 'moveTo'](X(q[1]), Y(q[0]))); g.stroke(); });
    for (const v of V) if (v.position) { g.strokeStyle = v.hex; g.lineWidth = 1.5; g.beginPath(); const every = Math.max(1, Math.round(.5 / v.step)); for (let i = 0; i < v.position.length && i * v.step <= now; i += every) g[i ? 'lineTo' : 'moveTo'](X(v.position[i][1]), Y(v.position[i][0])); g.stroke(); }
    for (const o of D.objects || []) { const p = objectAt(o, now), x = X(p[1]), y = Y(p[0]); g.strokeStyle = '#c24a00'; g.lineWidth = 1.8; g.beginPath(); g.arc(x, y, 4.2, 0, 7); g.moveTo(x - 1, y); g.arc(x, y, 1, 0, 7); g.stroke(); }
    for (const v of V) if (v.frame) this.platform(g, v, v.state || stateOf(v, now), X, Y, q.s);
    for (const v of V) { if (v.frame) continue; const s = v.state || stateOf(v, now), x = X(s.position[1]), y = Y(s.position[0]), L = Math.max(5.5, .5 * v.size[0] * q.s), b = Math.max(2.6, .5 * v.size[1] * q.s); g.save(); g.translate(x, y); g.rotate(s.euler[2]); g.beginPath(); g.moveTo(0, -L); g.quadraticCurveTo(b, -L * .3, b, L * .2); g.lineTo(b * .8, L); g.lineTo(-b * .8, L); g.lineTo(-b, L * .2); g.quadraticCurveTo(-b, -L * .3, 0, -L); g.fillStyle = v.hex; g.fill(); g.lineWidth = v.i === selected ? 1.6 : .8; g.strokeStyle = '#15181a'; g.stroke(); g.restore(); }
    // Scale and north
    g.fillStyle = '#23282a'; g.strokeStyle = '#23282a'; g.lineWidth = 1.2; g.beginPath(); g.moveTo(10, h - 9); g.lineTo(10 + step * q.s, h - 9); for (const x of [10, 10 + step * q.s]) { g.moveTo(x, h - 13); g.lineTo(x, h - 5); } g.stroke(); g.fillText(`${step} m`, 14, h - 14); g.beginPath(); g.moveTo(w - 15, 24); g.lineTo(w - 15, 9); g.lineTo(w - 19, 17); g.stroke(); g.textAlign = 'center'; g.fillText('N', w - 15, 34);
  },
  channels(g, X, Y, s) { // broken ice, in points of a pixel or more
    const I = sea.ice; if (!I) return; const [ni, ei] = I.shape, [n0, e0, d] = I.at, k = Math.max(1, Math.floor(1 / (d * s))), w = Math.max(1, k * d * s) + .3; g.fillStyle = '#8fb4c9';
    for (let i = 0; i < ni; i += k) for (let j = 0; j < ei; j += k) { const t = I.cells[i * ei + j]; if (t >= 1 && t < 65535 && (t - 2) * .1 <= now) g.fillRect(X(e0 + j * d), Y(n0 + i * d) - w, w, w); } },
  platform(g, v, s, X, Y, k) { // mooring lines, columns and pontoons from above
    const m = v.mooring, on = v.i === selected; g.save(); g.lineCap = 'round'; g.lineJoin = 'round';
    if (m) { const set = m.sets ? m.sets[clamp(Math.round(now / m.step), 0, m.sets.length - 1)] : m.start; g.strokeStyle = '#4d5659'; g.fillStyle = '#4d5659'; g.lineWidth = 1; set.forEach((line, n) => { if (!isFinite(line[0][0]) || m.broken && m.broken[n] !== null && m.broken[n] !== undefined && now >= m.broken[n]) return; g.beginPath(); line.forEach((p, i) => g[i ? 'lineTo' : 'moveTo'](X(p[1]), Y(p[0]))); g.stroke(); const p = [line[0], line[line.length - 1]].sort((a, b) => b[2] - a[2])[0]; g.fillRect(X(p[1]) - 2, Y(p[0]) - 2, 4, 4); }); }
    g.translate(X(s.position[1]), Y(s.position[0])); g.rotate(s.euler[2]); const least = Math.max(k, 11 / Math.max(v.size[0], v.size[1])), P = p => [p[1] * least, -p[0] * least];
    for (const edge of [on ? 3.2 : 1.8, 0]) { g.strokeStyle = g.fillStyle = edge ? '#15181a' : v.hex; for (const q of v.frame.parts) { g.beginPath();
      if (q.shape === 'tube') { const a = P(q.a), b = P(q.b), r = q.radius * least; if (Math.hypot(a[0] - b[0], a[1] - b[1]) < r) { g.arc(...a, r + edge / 2, 0, 7); g.fill(); } else { g.lineWidth = Math.max(1, 2 * r) + edge; g.moveTo(...a); g.lineTo(...b); g.stroke(); } }
      else { const c = q.center, A = q.axes, h = q.size.map(x => x / 2), at = (i, j, l) => P([0, 1].map(r => c[r] + A[r][0] * i * h[0] + A[r][1] * j * h[1] + A[r][2] * l * h[2])), flat = Math.abs(A[2][2]) > .7 ? (i, j) => at(i, j, 0) : Math.abs(A[2][0]) > .7 ? (i, j) => at(0, i, j) : (i, j) => at(i, 0, j); [[-1, -1], [1, -1], [1, 1], [-1, 1]].forEach(([i, j], n) => g[n ? 'lineTo' : 'moveTo'](...flat(i, j))); g.closePath(); g.fill(); if (edge) { g.lineWidth = edge; g.stroke(); } } } }
    g.restore();
  },
  structure(g, s, X, Y, k) {
    if (s.type === 'buoy') { const p = s.parts[0].a, m = {red: '#c0392b', green: '#2e7d4f', yellow: '#d9a514', white: '#fff'}[s.parts[0].material] || '#444'; g.fillStyle = m; g.strokeStyle = '#1d2122'; g.lineWidth = 1; g.beginPath(); g.moveTo(X(p[1]), Y(p[0]) - 6); g.lineTo(X(p[1]) + 3.6, Y(p[0]) + 2.5); g.lineTo(X(p[1]) - 3.6, Y(p[0]) + 2.5); g.closePath(); g.fill(); g.stroke(); return; }
    if (s.type === 'lighthouse') { const p = s.parts[0].a, x = X(p[1]), y = Y(p[0]); g.fillStyle = MAGENTA; g.beginPath(); g.ellipse(x + 6, y - 6, 7, 2.6, -.8, 0, 7); g.fill(); g.fillStyle = '#1d2122'; g.beginPath(); for (let i = 0; i < 10; i++) { const a = i * Math.PI / 5, r = i % 2 ? 2 : 4.6; g.lineTo(x + r * Math.sin(a), y - r * Math.cos(a)); } g.fill(); return; }
    for (const p of s.parts) { if (p.visual) continue; g.fillStyle = 'rgba(52,50,46,.82)'; if (p.shape === 'box') { const [L, B] = p.size; if (B > 12 && L * B > 1500) g.fillStyle = '#b9b3a4'; const c = Math.cos(p.yaw), q = Math.sin(p.yaw); g.beginPath(); for (const [a, b] of [[1, 1], [1, -1], [-1, -1], [-1, 1]]) g.lineTo(X(p.center[1] + q * a * L / 2 + c * b * B / 2), Y(p.center[0] + c * a * L / 2 - q * b * B / 2)); g.fill(); } else if (p.shape === 'cylinder') { if (Math.hypot(p.a[0] - p.b[0], p.a[1] - p.b[1]) < .5 * p.radius) { g.beginPath(); g.arc(X(p.a[1]), Y(p.a[0]), Math.max(1, p.radius * k), 0, 7); g.fill(); } else { g.strokeStyle = 'rgba(52,50,46,.82)'; g.lineWidth = Math.max(1, 2 * p.radius * k); g.beginPath(); g.moveTo(X(p.a[1]), Y(p.a[0])); g.lineTo(X(p.b[1]), Y(p.b[0])); g.stroke(); } } }
  }
};
