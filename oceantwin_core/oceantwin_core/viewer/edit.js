// The scene editor: a chart with handles, forms and the three-dimensional view. The server builds every change.
'use strict';
const instruments = {load() { chart.prepare(); }, select() {}, labels() {}, update() { editor.draw(); }};
const words = s => s.replace(/_/g, ' '), title = s => words(s)[0].toUpperCase() + words(s).slice(1), copyOf = x => JSON.parse(JSON.stringify(x));
const ICONS = { // small drawings in a square of 20
  plane: 'M10 2V17M10 8L1 11M10 8L19 11M7 17H13', drone: 'M5 5L15 15M15 5L5 15M2 5H8M12 5H18M2 15H8M12 15H18', snake: 'M1 12C4 6 6 6 8 11S12 16 14 10S18 6 19 8',
  buoy: 'M6 14l3-9h2l3 9M4 14h12l-2 3H6zM10 5V2', lighthouse: 'M7 18l1-11h4l1 11zM7.500 7h5V4L10 2 7.500 4zM3 4l3 1M17 4l-3 1', breakwater: 'M1 14l3-3 3 2 3-3 3 2 3-3 3 2M1 17h18', town: 'M2 17V9l4-3 4 3v8zM10 17v-6h7v6M5 12h2M13 14h2',
  bridge: 'M1 13h18M5 17V4M15 17V4M1 10q3-1 4-6q5 11 10 0q1 5 4 6', port: 'M1 16h18M4 16V5h12M4 5L2 8M9 5v5h3V8H9M12 16v-3h6v3', quay: 'M1 9h18v4H1zM3 13v4M8 13v4M13 13v4M17 13v4', pier: 'M1 8h18v2H1zM4 10v7M10 10v7M16 10v7', crane: 'M6 18V6M13 18V6M1 6h18M6 6l4-4 6 4M6 12h7',
  containers: 'M2 12h8v5H2zM10 12h8v5h-8zM6 7h8v5H6z', warehouse: 'M2 17V8l8-4 8 4v9zM6 17v-5h8v5', tanks: 'M2 7c0-3 7-3 7 0v10H2zM11 7c0-3 7-3 7 0v10h-7z', wind_turbine: 'M10 18V8M10 8L4 11M10 8l6 3M10 8V1', platform: 'M2 9h16v3H2zM5 12l-2 7M15 12l2 7M4 16l11-4M7 9V3h3v6', net_pen: 'M2 7c0-3 16-3 16 0s-16 3-16 0v5c0 5 16 5 16 0V7M7 9v7M13 9v7', pipeline: 'M1 13l6-5 6 3 6-6M1 16l6-5 6 3 6-6', wreck: 'M2 9l7 3-1 5-4-1zM10 12l8 0-2 5-6 1zM5 10l1-4 3 1-1 4M1 18h18',
  coast: 'M1 6c5 0 4 5 9 5s4 5 9 5M1 10c4 1 4 4 8 5', island: 'M3 13c2-6 12-7 14 0M1 16c3-2 5 1 9-1 3-1 5 1 9 0', usv: 'M3 11h14l-3 5H6zM8 11V6h4v5', auv: 'M2 10c0-3 12-3 14 0-2 3-14 3-14 0zM16 7v6', rov: 'M3 6h14v4H3zM4 10v6M16 10v6M3 16h14', ship: 'M1 11h18l-3 6H4zM4 11V6h4v5M10 8h6v3'
};
const EXTRA = {coast: ['Coast', 'points'], island: ['Coast', 'point']};

async function ask(path, body) {
  const r = await fetch(path, body === undefined ? {} : {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)}).catch(() => { throw new Error('The editor program does not answer. Is it still running?'); }), data = await r.json();
  if (data.error) throw new Error(data.error); return data;
}

const editor = {
  cfg: null, catalog: {}, models: [], picked: null, vertex: null, tool: null, draft: [], see: null, past: [], future: [], problems: [], shapes: {}, mouse: null, drag: null, loaded: false,

  async start() {
    const s = await ask('start'); this.cfg = s.config; this.catalog = s.catalog; this.models = s.models; $('file').textContent = s.path.split(/[\\/]/).pop(); $('file').title = s.path; $('name').value = s.config.name || '';
    for (const v of this.cfg.vehicles || []) v.start = v.start || [0, 0, 0];
    this.palette(); this.form(); await this.build(); this.fit(); this.tip();
  },
  note(text, good) { const m = $('message'); m.textContent = text; m.className = good ? 'good' : ''; m.hidden = !text; clearTimeout(this.timer); if (good) this.timer = setTimeout(() => { m.hidden = true; }, 6000); },

  // ------------------------------------------------------------ changes
  change(work) { this.past.push(JSON.stringify(this.cfg)); if (this.past.length > 200) this.past.shift(); this.future = []; work(); this.build(); },
  step(from, to) { if (!from.length) return; to.push(JSON.stringify(this.cfg)); this.cfg = JSON.parse(from.pop()); if (!this.item()) this.picked = null; $('name').value = this.cfg.name || ''; this.form(); this.build(); },
  async build() {
    if (this.busy) { this.again = true; return; } this.busy = true;
    try {
      const r = await ask('build', this.cfg);
      for (const v of r.scene.vehicles) if (!v.frame && !(v.model in this.shapes)) { const m = await fetch('model/' + v.model); this.shapes[v.model] = m.ok ? await m.arrayBuffer() : null; }
      r.scene.models = this.shapes; this.problems = r.problems; const sun = JSON.stringify(sunlight); load(r.scene, this.loaded); if (this.loaded && JSON.stringify(sunlight) !== sun) makeSky();
      if (!this.loaded) { this.loaded = true; setView('free'); this.aim(); } if (!$('message').classList.contains('good')) this.note('');
    } catch (e) { this.note(e.message); }
    this.busy = false; if (this.later && !this.again) { this.later = false; this.aim(); } $('undo').disabled = !this.past.length; $('redo').disabled = !this.future.length;
    $('issues').replaceChildren(...this.problems.map(p => { const b = document.createElement('button'); b.textContent = p.text; b.onclick = () => { this.see = {...this.see, n: p.at[0], e: p.at[1]}; const i = this.items().find(x => x.kind === 'vehicle' && x.name === p.vehicle); if (i) this.pick(i.key); }; return b; }));
    if (this.again) { this.again = false; this.build(); }
  },

  // ------------------------------------------------------------ what the scene contains
  items() { // points: the places in the scenario that can be moved, as [object, key]
    const c = this.cfg, w = c.world || {}, out = [], all = a => a.map((_, k) => [a, k]);
    if (w.coast) out.push({key: 'coast', kind: 'coast', type: 'coast', ref: w.coast, points: all(w.coast.line)});
    (w.islands || []).forEach((r, i) => out.push({key: 'islands/' + i, kind: 'island', type: 'island', ref: r, list: w.islands, i, points: [[r, 'at']]}));
    (w.structures || []).forEach((r, i) => { const s = (this.catalog[r.type] || [])[1]; if (s) out.push({key: 'structures/' + i, kind: 'structure', type: r.type, ref: r, list: w.structures, i, shape: s, points: s === 'line' ? [[r, 'from'], [r, 'to']] : s === 'points' ? all(r.points) : [[r, 'at']]}); });
    const route = m => !m ? [] : m.points ? all(m.points) : m.point ? [[m, 'point']] : m.corner ? [[m, 'corner']] : [];
    (c.vehicles || []).forEach((r, i) => out.push({key: 'vehicles/' + i, kind: 'vehicle', type: this.kindOf(r.model), ref: r, name: r.name || r.model, list: c.vehicles, i, points: [[r, 'start'], ...route(r.mission)]}));
    (c.swarms || []).forEach((r, i) => out.push({key: 'swarms/' + i, kind: 'swarm', type: 'swarm', ref: r, name: r.name, list: c.swarms, i, points: route(r.mission)}));
    return out.filter(x => x.points.length);
  },
  item() { return this.items().find(x => x.key === this.picked); },
  kindOf(model) { const m = this.models.find(x => x.name === model); return m ? m.kind : 'usv'; },
  pick(key, vertex = null) { const other = key !== this.picked; this.picked = key; this.vertex = vertex; this.form(); if (other && key) { if (this.busy) this.later = true; else this.aim(); } },
  aim(at) { // point the camera at the picked thing or at a place
    const i = this.item(); let p = at || (i ? this.middle(i) : [this.see ? this.see.n : area.at[2] * -1, this.see ? this.see.e : area.at[0]]), size = 60;
    if (i && !at) { const q = i.points.map(([o, k]) => o[k]), span = Math.max(...q.map(a => Math.hypot(a[0] - p[0], a[1] - p[1]))), v = V.find(v => i.kind === 'vehicle' && v.name === i.name); if (v) { p = i.ref.start; size = 2.2 * v.size[0] + 1.5; } else size = clamp(1.7 * span + ({buoy: 7, lighthouse: 40, town: 150, wind_turbine: 170, crane: 95, tanks: 80, platform: 60, warehouse: 80, net_pen: 40, containers: 70}[i.type] || 30) + (i.ref.radius || 0) * (i.kind === 'island' ? 2.4 : 0), 5, 1500); }
    const h = Math.max(0, land.heightAt(p[1], -p[0])), under = i && i.kind === 'vehicle' && !at ? p[2] || 0 : 0; camera.at = [p[1], Math.abs(under) > .5 ? -under : h + size * .08, -p[0]]; camera.dist = size; if (Math.abs(camera.el) < .08 || camera.el < 0) camera.el = .22; jumped = true;
  },
  middle(i) { const q = i.points.map(([o, k]) => o[k]); return [0, 1].map(d => (Math.min(...q.map(a => a[d])) + Math.max(...q.map(a => a[d]))) / 2); },

  // ------------------------------------------------------------ chart
  fit() {
    const q = this.items().flatMap(i => i.points.map(([o, k]) => o[k]).flatMap(p => { const r = i.ref.radius && i.kind !== 'vehicle' ? i.ref.radius : 0; return [[p[0] - r, p[1] - r], [p[0] + r, p[1] + r]]; })), r = $('map').getBoundingClientRect(); if (!q.length) { this.see = {n: 0, e: 0, s: Math.min(r.width, r.height) / 600}; return; }
    const lo = [0, 1].map(d => Math.min(...q.map(p => p[d]))), hi = [0, 1].map(d => Math.max(...q.map(p => p[d]))); this.see = {n: (lo[0] + hi[0]) / 2, e: (lo[1] + hi[1]) / 2, s: Math.min((r.height - 90) / Math.max(hi[0] - lo[0], 20), (r.width - 60) / Math.max(hi[1] - lo[1], 20))};
  },
  xy(p) { const r = $('map').getBoundingClientRect(); return [r.width / 2 + (p[1] - this.see.e) * this.see.s, r.height / 2 - (p[0] - this.see.n) * this.see.s]; },
  ne(x, y) { const r = $('map').getBoundingClientRect(), g = this.see.s > 8 ? .1 : this.see.s > 1.5 ? .5 : 1, f = v => +(Math.round(v / g) * g).toFixed(1); return [f(this.see.n - (y - r.height / 2) / this.see.s), f(this.see.e + (x - r.width / 2) / this.see.s)]; },
  outline(i) { // corners of a thing with an area
    if (i.type === 'quay' || i.type === 'port') { const a = i.ref.from, b = i.ref.to, L = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, w = (i.ref.width || (i.type === 'port' ? 150 : 25)) * (i.ref.land === 'left' ? -1 : 1), s = [-(b[1] - a[1]) / L * w, (b[0] - a[0]) / L * w]; return [a, b, [b[0] + s[0], b[1] + s[1]], [a[0] + s[0], a[1] + s[1]]]; }
    const r = i.kind === 'island' ? i.ref.radius : i.type === 'town' ? i.ref.radius || 60 : i.type === 'net_pen' ? i.ref.radius || 12.5 : 0, p = i.points[0][0][i.points[0][1]]; return r ? Array.from({length: 40}, (_, k) => [p[0] + r * Math.cos(k * Math.PI / 20), p[1] + r * Math.sin(k * Math.PI / 20)]) : null;
  },
  knob(i) { // the handle that turns or changes the size
    if (!i) return null; const p = i.points[0][0][i.points[0][1]]; if (i.kind === 'island') return {what: 'radius', at: this.xy([p[0], p[1] + i.ref.radius])};
    const turns = i.kind === 'vehicle' || i.kind === 'structure' && this.catalog[i.type][2].some(f => f[0] === 'heading'); if (!turns) return null; const a = (i.ref.heading || 0) * Math.PI / 180, q = this.xy(p); return {what: 'heading', at: [q[0] + 38 * Math.sin(a), q[1] - 38 * Math.cos(a)], from: q};
  },
  find(x, y) {
    const near = (p, d) => Math.hypot(p[0] - x, p[1] - y) < d, list = this.items(), own = this.item(), k = this.knob(own); if (k && near(k.at, 9)) return {i: own, part: k.what};
    for (const i of own ? [own, ...list] : list) { const n = i.points.findIndex(([o, q]) => near(this.xy(o[q]), i.points.length > 1 ? 8 : 11)); if (n >= 0) return {i, part: n}; }
    for (const i of list) { const q = i.points.map(([o, k_]) => this.xy(o[k_])); for (let a = 0; a + 1 < q.length; a++) { const d = [q[a + 1][0] - q[a][0], q[a + 1][1] - q[a][1]], L = d[0] ** 2 + d[1] ** 2 || 1, t = clamp(((x - q[a][0]) * d[0] + (y - q[a][1]) * d[1]) / L, 0, 1); if (near([q[a][0] + t * d[0], q[a][1] + t * d[1]], 6)) return {i, part: 'body', after: a}; } }
    const [n, e] = this.ne(x, y), areas = list.map(i => [i, this.outline(i)]).filter(a => a[1]).sort((a, b) => (a[0].kind === 'island') - (b[0].kind === 'island'));
    for (const [i, q] of areas) { let odd = false; q.forEach((a, k_) => { const b = q[(k_ + 1) % q.length]; if (a[0] > n !== b[0] > n && e < (b[1] - a[1]) * (n - a[0]) / (b[0] - a[0]) + a[1]) odd = !odd; }); if (odd) return {i, part: 'body'}; }
    return null;
  },
  draw() {
    if (!this.see || !D) return; const c = $('map'); chart.draw(c, this.see); const g = c.getContext('2d'), line = (q, close) => { g.beginPath(); q.forEach((p, k) => g[k ? 'lineTo' : 'moveTo'](...this.xy(p))); if (close) g.closePath(); };
    const eye = shared.uEye; if (eye) { const [x, y] = this.xy([-eye[2], eye[0]]), a = Math.atan2(camera.at[0] - eye[0], -(camera.at[2] - eye[2])); g.save(); g.translate(x, y); g.rotate(a); g.fillStyle = 'rgba(22,24,26,.16)'; g.beginPath(); g.moveTo(0, 0); g.lineTo(-22, -46); g.lineTo(22, -46); g.fill(); g.fillStyle = PLATE; g.beginPath(); g.arc(0, 0, 4, 0, 7); g.fill(); g.restore(); }
    for (const i of this.items()) {
      const on = i.key === this.picked, q = i.points.map(([o, k]) => o[k]), out = this.outline(i); g.strokeStyle = on ? '#c25a00' : 'rgba(30,34,36,.55)'; g.lineWidth = on ? 2 : 1;
      if (out && (on || this.drag)) { g.setLineDash([5, 4]); line(out, true); g.stroke(); g.setLineDash([]); } if ((on || i.kind === 'coast' || i.type === 'breakwater' || i.type === 'pipeline') && q.length > 1) { line(q); g.stroke(); }
      if (on || i.kind === 'island' || i.kind === 'structure' && i.shape === 'point' && !['buoy', 'lighthouse'].includes(i.type)) for (const [n, p] of q.entries()) { const [x, y] = this.xy(p), r = on ? 4.5 : 2.5; g.fillStyle = on ? (n === this.vertex ? '#c25a00' : '#fff') : PLATE; g.fillRect(x - r, y - r, 2 * r, 2 * r); if (on) { g.strokeStyle = '#c25a00'; g.lineWidth = 1.6; g.strokeRect(x - r, y - r, 2 * r, 2 * r); } }
      if (on) { const k = this.knob(i); if (k) { g.lineWidth = 1.4; if (k.from) { g.beginPath(); g.moveTo(...k.from); g.lineTo(...k.at); g.stroke(); } g.fillStyle = '#fff'; g.beginPath(); g.arc(...k.at, 5, 0, 7); g.fill(); g.stroke(); } }
    }
    for (const p of this.problems) { const [x, y] = this.xy(p.at); g.strokeStyle = RED; g.lineWidth = 2.4; g.beginPath(); g.arc(x, y, 11, 0, 7); g.stroke(); }
    if (this.tool) { const q = [...this.draft, ...(this.mouse ? [this.ne(...this.mouse)] : [])]; g.strokeStyle = '#c25a00'; g.lineWidth = 2; if (q.length > 1) { line(q); g.stroke(); } for (const p of q) { const [x, y] = this.xy(p); g.fillStyle = '#c25a00'; g.fillRect(x - 4, y - 4, 8, 8); } }
    if (this.mouse) { const [n, e] = this.ne(...this.mouse), h = land.heightAt(e, -n), hs = (D.states || []).length ? Math.hypot(...D.states.map(s => s.hs)) * sea.sheltered(e, -n) : 0; $('place').textContent = `${n} m N, ${e} m E, ` + (h > 0 ? `land ${h.toFixed(1)} m` : `${isFinite(h) && h > -9000 ? (-h).toFixed(1) + ' m deep' : 'no bottom'}, waves ${hs.toFixed(2)} m`); }
  },

  // ------------------------------------------------------------ placing
  tip() {
    const t = this.tool; $('map').style.cursor = t ? 'crosshair' : 'default';
    $('tip').textContent = !t ? (this.item() ? 'Drag to move. Double-click a line to add a point. Delete removes it.' : 'Pick something on the left, or click a thing on the chart.') : t.shape === 'point' ? `Click the place of the ${words(t.type)}.` : t.shape === 'line' ? (this.draft.length ? 'Click the other end.' : `Click one end of the ${words(t.type)}.`) : t.shape === 'route' ? (this.draft.length ? 'Click the points of the route. Enter ends it.' : `Click the start of the ${words(t.type)}.`) : this.draft.length ? 'Click the next points. Enter ends the line.' : `Click the first point of the ${words(t.type)}.`;
    for (const b of $('things').querySelectorAll('button')) b.setAttribute('aria-pressed', !!t && b.dataset.type === t.type);
  },
  take(type, shape) { this.tool = this.tool && this.tool.type === type ? null : {type, shape}; this.draft = []; if (this.tool) { this.picked = null; this.form(); } this.tip(); },
  click(p) { this.draft.push(p); const s = this.tool.shape; if (s === 'point' || s === 'line' && this.draft.length === 2) this.finish(); else this.tip(); },
  finish() {
    const {type, shape} = this.tool, q = this.draft; this.tool = null; this.draft = []; if (q.length < (shape === 'line' || shape === 'points' ? 2 : 1)) return this.tip(); let key;
    this.change(() => {
      const c = this.cfg, w = c.world = c.world || {}, o = c.ocean = c.ocean || {}; if (type !== 'buoy' && shape !== 'route' && this.kindOf(type) !== 'platform' && !o.seabed_depth) o.seabed_depth = 20;
      if (type === 'coast') { w.coast = {line: q, land: 'right', height: 25}; key = 'coast'; }
      else if (type === 'island') { (w.islands = w.islands || []).push({at: q[0], radius: 60, height: 10}); key = 'islands/' + (w.islands.length - 1); }
      else if (shape === 'route' || this.kindOf(type) === 'platform') {
        const kind = this.kindOf(type), deep = kind === 'usv' || kind === 'platform' ? 0 : kind === 'plane' ? -60 : kind === 'drone' ? -10 : Math.max(1, Math.round(Math.min(8, .4 * -land.heightAt(q[0][1], -q[0][0])))), names = (c.vehicles || []).map(v => v.name || v.model); let name = type.split('_')[0], n = 2; while (names.includes(name)) name = `${type.split('_')[0]}_${n++}`;
        const v = {name, model: type, start: [...q[0], deep], heading: q[1] ? Math.round((Math.atan2(q[1][1] - q[0][1], q[1][0] - q[0][0]) * 180 / Math.PI + 360) % 360) : 0}; if (kind === 'platform') { const d = this.models.find(x => x.name === type).depth || 100, open = !w.coast && !(w.islands || []).length && !(w.structures || []).length; if (!o.seabed_depth || open && o.seabed_depth < d) o.seabed_depth = d; } // the open sea gets the depth of the mooring
        else v.mission = q.length > 1 ? {type: 'follow', points: q.slice(1).map(p => [...p, deep])} : {type: 'hold'}; (c.vehicles = c.vehicles || []).push(v); key = 'vehicles/' + (c.vehicles.length - 1);
      } else {
        const s = {type, ...(shape === 'point' ? {at: q[0]} : shape === 'line' ? {from: q[0], to: q[1]} : {points: q}), ...this.catalog[type][3]};
        if (type === 'quay' || type === 'port') { const m = [(q[0][0] + q[1][0]) / 2, (q[0][1] + q[1][1]) / 2], L = Math.hypot(q[1][0] - q[0][0], q[1][1] - q[0][1]), t = [-(q[1][1] - q[0][1]) / L * 60, (q[1][0] - q[0][0]) / L * 60], h = f => land.heightAt(m[1] + f * t[1], -(m[0] + f * t[0])); s.land = h(1) >= h(-1) ? 'right' : 'left'; } // the higher side is the land
        (w.structures = w.structures || []).push(s); key = 'structures/' + (w.structures.length - 1);
      }
    }); this.pick(key); this.tip();
  },
  remove() { const i = this.item(); if (!i) return; this.picked = null; this.change(() => { if (i.kind === 'coast') delete this.cfg.world.coast; else i.list.splice(i.i, 1); }); this.form(); this.tip(); },
  removePoint() { const i = this.item(), k = this.vertex; if (!i || k === null) return; const [list, n] = i.points[k]; if (!Array.isArray(list) || list.length < 2) return; this.vertex = null; this.change(() => list.splice(n, 1)); this.form(); },
  twin() { const i = this.item(); if (!i || i.kind === 'coast') return; const r = copyOf(i.ref), d = 24 / this.see.s, move = p => [+(p[0] - d).toFixed(1), +(p[1] + d).toFixed(1), ...p.slice(2)]; for (const k of ['at', 'from', 'to', 'start']) if (r[k]) r[k] = move(r[k]); if (r.points) r.points = r.points.map(move); if (r.mission && r.mission.points) r.mission.points = r.mission.points.map(move); if (r.name) { const names = i.list.map(x => x.name), base = r.name.replace(/_\d+$/, ''); let n = 2; while (names.includes(`${base}_${n}`)) n++; r.name = `${base}_${n}`; } this.change(() => i.list.push(r)); this.pick(`${i.key.split('/')[0]}/${i.list.length - 1}`); },

  // ------------------------------------------------------------ forms
  palette() {
    const groups = {}; for (const [type, [group, shape]] of [...Object.entries(this.catalog), ...Object.entries(EXTRA)]) (groups[group] = groups[group] || []).push([type, shape, title(type), ICONS[type]]); groups.Coast.sort((a, b) => (b[0] in EXTRA) - (a[0] in EXTRA)); groups.Vehicles = this.models.filter(m => m.kind !== 'platform').map(m => [m.name, 'route', title(m.name), /ship|vessel/.test(m.name) ? ICONS.ship : ICONS[m.kind]]); groups['Floating platforms'] = this.models.filter(m => m.kind === 'platform').map(m => [m.name, 'point', title(m.name), m.turbine ? ICONS.wind_turbine : ICONS.platform]);
    $('things').replaceChildren(...Object.entries(groups).flatMap(([group, list]) => { const h = document.createElement('h2'); h.textContent = group; return [h, ...list.map(([type, shape, text, icon]) => { const b = document.createElement('button'); b.dataset.type = type; b.innerHTML = `<svg viewBox="0 0 20 20" aria-hidden="true"><path d="${icon || ''}"/></svg><span></span>`; b.lastChild.textContent = text; b.onclick = () => this.take(type, shape); return b; })]; }));
  },
  row(name, value, set, {unit = '', help = '', options = null, step = 'any', text = false} = {}) {
    const l = document.createElement('label'); l.className = 'row'; const n = document.createElement('span'), u = document.createElement('span'); n.textContent = name; u.textContent = unit; if (help) { const s = document.createElement('small'); s.textContent = help; n.append(s); }
    let e; if (options) { e = document.createElement('select'); e.append(...options.map(o => new Option(words(String(o)), o))); e.value = value; e.onchange = () => this.change(() => set(e.value)); } else if (typeof value === 'boolean') { e = document.createElement('input'); e.type = 'checkbox'; e.checked = value; e.onchange = () => this.change(() => set(e.checked)); }
    else { e = document.createElement('input'); e.type = text ? 'text' : 'number'; e.step = step; e.value = value ?? ''; e.onchange = () => { if (text ? !e.value.trim() : e.value !== '' && !isFinite(+e.value)) return; this.change(() => set(text ? e.value.trim() : e.value === '' ? undefined : +e.value)); }; }
    l.append(n, e, u); return l;
  },
  form() {
    const f = $('form'), i = this.item(), head = t => { const h = document.createElement('h1'); h.textContent = t; return h; }, sub = t => { const h = document.createElement('h2'); h.textContent = t; return h; }, out = [], put = (o, k) => x => { if (x === undefined) delete o[k]; else o[k] = x; };
    const acts = list => { const d = document.createElement('div'); d.className = 'acts'; for (const [t, work, c] of list) { const b = document.createElement('button'); b.textContent = t; b.className = c || ''; b.onclick = work; d.append(b); } return d; };
    if (!i) {
      const c = this.cfg, o = c.ocean = c.ocean || {}, w = Array.isArray(o.waves) ? o.waves[0] : o.waves || {}, wind = o.wind || {}, cur = o.current || {}, look = c.view || {}, on = (k, obj) => key => x => { if (!o[k]) o[k] = obj; put(obj, key)(x); }, W = on('waves', w), Wi = on('wind', wind), Cu = on('current', cur);
      out.push(head('Sea and run'), this.row('Depth', o.seabed_depth, put(o, 'seabed_depth'), {unit: 'm', help: 'Far from the coast'}), this.row('Visibility', o.visibility ?? 22, put(o, 'visibility'), {unit: 'm', help: 'Under water'}),
        sub('Waves'), this.row('Significant height', w.hs ?? 0, x => { delete w.fetch; delete w.duration; W('hs')(x ?? 0); w.tp = w.tp || 5; }, {unit: 'm', step: .1}), this.row('Peak period', w.tp ?? 5, x => { delete w.fetch; delete w.duration; W('tp')(x || 5); w.hs = w.hs || 0; }, {unit: 's', step: .5}), this.row('Coming from', w.direction_from ?? 0, x => { W('direction_from')(x); if (!w.fetch) { w.hs = w.hs || 0; w.tp = w.tp || 5; } }, {unit: 'deg', step: 5}),
        this.row('Made by the wind over', w.fetch ? w.fetch / 1000 : 0, x => { if (x > 0 && wind.speed) { delete w.hs; delete w.tp; W('fetch')(1000 * x); } else { delete w.fetch; delete w.duration; W('hs')(w.hs || 0); w.tp = w.tp || 5; } }, {unit: 'km', step: 5, help: 'Open water in front of the wind. Height and period follow from the wind. 0: use the values above'}),
        sub('Wind and current'), this.row('Wind speed', wind.speed ?? 0, Wi('speed'), {unit: 'm/s', step: .5}), this.row('Wind from', wind.direction_from ?? 0, Wi('direction_from'), {unit: 'deg', step: 5}), this.row('Current speed', cur.speed ?? 0, Cu('speed'), {unit: 'm/s', step: .1}), this.row('Current to', cur.direction_to ?? 0, Cu('direction_to'), {unit: 'deg', step: 5}),
        this.row('Breaking waves', !!o.surface_effects, put(o, 'surface_effects'), {help: 'Foam, push of breakers, loss of thrust'}), this.row('Calm behind land', o.coast_effects ?? true, put(o, 'coast_effects'), {help: 'Shelter and shallow water change the waves'}),
        sub('Run'), this.row('Duration', c.duration ?? 120, put(c, 'duration'), {unit: 's', step: 10}), this.row('Seed', c.seed ?? 0, put(c, 'seed'), {step: 1, help: 'Another number gives another sea of the same kind'}), sub('Light'), this.row('Height of the sun', look.sun ?? 34, x => { c.view = look; put(look, 'sun')(x); }, {unit: 'deg', step: 1, help: 'Below 0 is night, for example -30'}), this.row('Moon', look.moon ?? 1, x => { c.view = look; put(look, 'moon')(x); }, {step: .1, help: 'At night: 1 is a full moon, 0 is no moon'}), this.row('Clouds', look.clouds ?? .45, x => { c.view = look; put(look, 'clouds')(x); }, {step: .1, help: '0 is clear, 1 is overcast'}));
    } else if (i.kind === 'vehicle' && i.type === 'platform') {
      const r = i.ref, d = this.models.find(x => x.name === r.model) || {}, m = r.mooring || {}, one = (d.piece || {}), M = (k, f = x => x) => x => { r.mooring = {...r.mooring, [k]: f(x)}; if (x === null || x === undefined) delete r.mooring[k]; if (!Object.keys(r.mooring).length) delete r.mooring; };
      out.push(head(words(i.name)), this.row('Name', r.name ?? r.model, x => { r.name = x.replace(/\s+/g, '_'); }, {text: true}), this.row('Model', r.model, x => { r.model = x; delete r.mooring; delete r.turbine; setTimeout(() => this.form()); }, {options: this.models.filter(x => x.kind === 'platform').map(x => x.name)}), this.row('Heading', r.heading ?? 0, put(r, 'heading'), {unit: 'deg', step: 5, help: 'At the start, clockwise from north'}));
      if (r.mooring !== false && (d.lines || d.pretension)) out.push(sub('Mooring lines'));
      if (d.lines) out.push(this.row('Number', m.lines ?? d.lines, M('lines', x => Math.max(1, Math.round(x))), {step: 1, help: 'Spread evenly around the platform'}), this.row('First line', m.first ?? d.first, M('first'), {unit: 'deg', step: 15, help: 'From the bow of the platform, clockwise'}), this.row('Anchors at', (m.anchor || {}).radius ?? d.anchor, M('anchor', x => ({radius: x})), {unit: 'm', step: 10, help: 'Distance from the middle of the platform'}));
      if (d.piece && typeof one.length === 'number') out.push(this.row('Length', ((m.pieces || [])[0] || one).length, M('pieces', x => [{...one, length: x}]), {unit: 'm', step: 1}));
      if (d.pretension) out.push(this.row('Pretension', (m.pretension ?? d.pretension) / 1000, M('pretension', x => 1000 * x), {unit: 'kN', step: 10, help: 'Of each line at the platform. The length follows from it'}));
      if (d.turbine) out.push(sub('Wind turbine'), this.row('Stops at', (r.turbine || {}).stop ?? null, x => { if (x === null || x === undefined) delete r.turbine; else r.turbine = {...r.turbine, stop: x}; }, {unit: 's', step: 10, help: 'Empty: it runs all the time'}));
      const p = document.createElement('p'); p.textContent = 'Every line of its own, other materials, slipped anchors and broken lines are set in the YAML file.'; out.push(p, acts([['Copy', () => this.twin()], ['Delete', () => this.remove(), 'out']]));
    } else if (i.kind === 'vehicle') {
      const r = i.ref, m = r.mission || {type: 'hold'}, under = this.kindOf(r.model) !== 'usv', up = ['plane', 'drone'].includes(this.kindOf(r.model)) ? -1 : 1;
      out.push(head(words(i.name)), this.row('Name', r.name ?? r.model, x => { r.name = x.replace(/\s+/g, '_'); }, {text: true}), this.row('Model', r.model, put(r, 'model'), {options: this.models.filter(x => x.kind !== 'platform').map(x => x.name)}), this.row('Heading', r.heading ?? 0, put(r, 'heading'), {unit: 'deg', step: 5, help: 'At the start, clockwise from north'}));
      if (under) out.push(this.row(up < 0 ? 'Height' : 'Depth', up * r.start[2], x => { r.start[2] = up * (x ?? 0); for (const p of m.points || []) p[2] = up * (x ?? 0); }, {unit: 'm', step: up < 0 ? 5 : .5, help: 'Of the start and of the whole route'}));
      out.push(sub(`Mission: ${words(m.type)}`)); if (!['hold', 'heading', 'test'].includes(m.type)) out.push(this.row('Speed', m.speed, put(m, 'speed'), {unit: 'm/s', step: .1, help: 'Empty for the cruise speed'}));
      out.push(this.row('Navigation', r.navigation || 'truth', put(r, 'navigation'), {options: ['truth', 'sensors'], help: 'Position from the simulation or from the sensors'}), ...(this.kindOf(r.model) === 'usv' ? [this.row('Lights at night', r.lights === false ? 'off' : r.lights || 'underway', x => { if (x === 'underway') delete r.lights; else r.lights = x === 'off' ? false : x; }, {options: ['underway', 'restricted', 'anchored', 'off'], help: 'What the lights tell the others'})] : []), this.row('Digital twin', !!r.twin, x => put(r, 'twin')(x || undefined), {help: 'Finds faults and the current during the run'}));
      out.push(acts([['Longer route', () => this.extend(i)], ...(this.vertex > 0 ? [['Remove this point', () => this.removePoint()]] : []), ['Copy', () => this.twin()], ['Delete', () => this.remove(), 'out']]));
    } else {
      const r = i.ref, fields = i.kind === 'structure' ? this.catalog[i.type][2] : i.kind === 'coast' ? [['land', ['right', 'left'], '', 'Side of the land, seen along the line'], ['height', 25, 'm', 'Height of the hills'], ['hills', 120, 'm', 'Distance to the hills'], ['slope', .12, '', 'Slope of the bottom at the shore'], ['roughness', 1, '', 'How uneven the shore is']] : i.kind === 'island' ? [['radius', 60, 'm', 'Radius at the water line'], ['height', 6, 'm', 'Height of the middle'], ['slope', .35, '', 'Slope of the bottom at the shore']] : [];
      out.push(head(i.name ? words(i.name) : title(i.type)));
      for (const [k, d, unit, help] of fields) out.push(this.row(title(k), r[k] ?? (Array.isArray(d) ? (k === 'mark' ? 'special' : d[0]) : d), put(r, k), {unit, help, options: Array.isArray(d) ? d : null}));
      if (i.points.length === 1 && i.kind !== 'swarm') { const [o, k] = i.points[0]; out.push(sub('Place'), this.row('North', o[k][0], x => { o[k][0] = x ?? 0; }, {unit: 'm'}), this.row('East', o[k][1], x => { o[k][1] = x ?? 0; }, {unit: 'm'})); }
      if (i.kind === 'swarm') { const p = document.createElement('p'); p.textContent = 'The members and the behavior of a swarm are set in the YAML file. The route can be moved here.'; out.push(p); }
      out.push(acts([...(this.vertex !== null && i.points.length > 2 ? [['Remove this point', () => this.removePoint()]] : []), ...(i.kind === 'coast' ? [] : [['Copy', () => this.twin()]]), ['Delete', () => this.remove(), 'out']]));
    }
    f.replaceChildren(...out);
  },
  extend(i) { // one more point of the route, beyond the last one
    this.change(() => { const r = i.ref, q = i.points.map(([o, k]) => o[k]), b = q[q.length - 1], a = q[q.length - 2] || [b[0] - Math.cos((r.heading || 0) * Math.PI / 180), b[1] - Math.sin((r.heading || 0) * Math.PI / 180)], L = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, d = 80 / this.see.s, p = [+(b[0] + (b[0] - a[0]) / L * d).toFixed(1), +(b[1] + (b[1] - a[1]) / L * d).toFixed(1), b[2] || 0]; if (r.mission && r.mission.type === 'follow') r.mission.points.push(p); else r.mission = {type: 'follow', points: [p]}; }); this.form();
  },

  // ------------------------------------------------------------ mouse
  down(e) {
    const c = $('map'), r = c.getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top; c.setPointerCapture(e.pointerId); if (e.button === 1 || e.button === 2) { this.drag = {pan: true, x, y, see: {...this.see}}; return; }
    if (this.tool) return this.click(this.ne(x, y)); if (e.shiftKey) return this.aim(this.ne(x, y));
    const hit = this.find(x, y); if (!hit) { this.drag = {pan: true, x, y, see: {...this.see}, empty: true}; return; }
    const i = hit.i; this.pick(i.key, typeof hit.part === 'number' ? hit.part : null); this.tip(); this.drag = {i, part: hit.part, x, y, before: JSON.stringify(this.cfg), from: this.ne(x, y), points: i.points.map(([o, k]) => [...o[k]])};
  },
  move(e) {
    const r = $('map').getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top, d = this.drag; this.mouse = [x, y]; if (!d) { if (!this.tool) $('map').style.cursor = this.find(x, y) ? 'move' : 'default'; return this.draw(); }
    if (!d.moved && Math.hypot(x - d.x, y - d.y) < 4) return; d.moved = true;
    if (d.pan) { this.see = {...d.see, n: d.see.n + (y - d.y) / d.see.s, e: d.see.e - (x - d.x) / d.see.s}; return this.draw(); }
    const q = this.ne(x, y), {i, points} = d, set = (k, p) => { const [o, key] = i.points[k]; o[key] = [...p.map(v => +v.toFixed(1)), ...points[k].slice(2)]; };
    if (d.part === 'radius') i.ref.radius = Math.max(2, Math.round(Math.hypot(q[0] - points[0][0], q[1] - points[0][1]))); else if (d.part === 'heading') { const a = (Math.atan2(q[1] - points[0][1], q[0] - points[0][0]) * 180 / Math.PI + 360) % 360; i.ref.heading = e.shiftKey ? Math.round(a / 15) * 15 : Math.round(a); }
    else if (d.part === 'body' || i.points.length === 1) points.forEach((p, k) => set(k, [p[0] + q[0] - d.from[0], p[1] + q[1] - d.from[1]]));
    else { set(d.part, q); if (i.kind === 'vehicle' && d.part === 0 && points[1] && points[1][0] === points[0][0] && points[1][1] === points[0][1]) set(1, q); } this.draw();
  },
  up() { const d = this.drag; this.drag = null; if (!d) return; if (d.empty && !d.moved) { this.pick(null); this.tip(); } if (d.i && d.moved) { this.past.push(d.before); this.future = []; this.form(); this.build(); } this.draw(); },
  double(e) { const r = $('map').getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top; if (this.tool) return; const hit = this.find(x, y); if (!hit || hit.after === undefined) return; const i = hit.i, [list] = i.points[Math.min(hit.after + 1, i.points.length - 1)]; if (!Array.isArray(list)) return; const at = i.points[hit.after][0] === list ? i.points[hit.after][1] + 1 : 0, p = this.ne(x, y); this.change(() => list.splice(at, 0, [...p, ...(list[at] || list[at - 1]).slice(2)])); this.form(); }
};

// ---------------------------------------------------------------- events
{
  const c = $('map'); c.onpointerdown = e => editor.down(e); c.onpointermove = e => editor.move(e); c.onpointerup = c.onpointercancel = () => editor.up(); c.onpointerleave = () => { editor.mouse = null; $('place').textContent = ''; }; c.ondblclick = e => editor.double(e); c.oncontextmenu = e => e.preventDefault();
  c.addEventListener('wheel', e => { e.preventDefault(); const r = c.getBoundingClientRect(), x = e.clientX - r.left - r.width / 2, y = e.clientY - r.top - r.height / 2, s = clamp(editor.see.s * Math.exp(-e.deltaY * .0013), .02, 60), q = editor.see; editor.see = {n: q.n - y / q.s + y / s, e: q.e + x / q.s - x / s, s}; editor.draw(); }, {passive: false});
  $('undo').onclick = () => editor.step(editor.past, editor.future); $('redo').onclick = () => editor.step(editor.future, editor.past); $('fit').onclick = () => { editor.fit(); editor.draw(); };
  $('name').onchange = e => { const v = e.target.value.trim().replace(/\s+/g, '_'); if (v) editor.change(() => { editor.cfg.name = v; }); };
  const save = async () => { try { editor.note((await ask('save', editor.cfg)).text, true); } catch (e) { editor.note(e.message); } }; $('save').onclick = save;
  $('run').onclick = async () => { const page = open('about:blank'); try { await ask('run', editor.cfg); page.location = 'replay'; } catch (e) { if (page) page.close(); editor.note(e.message); } };
  addEventListener('keydown', e => { // before the keys of the viewer
    if (/INPUT|SELECT|TEXTAREA/.test(e.target.tagName)) { if (e.key === 'Escape') e.target.blur(); e.stopImmediatePropagation(); return; } if (e.key === ' ' && e.target.tagName === 'BUTTON') { e.stopImmediatePropagation(); return; }
    const k = e.key, cmd = e.ctrlKey || e.metaKey, i = editor.item(); let done = true;
    if (cmd && k === 'z' && !e.shiftKey) $('undo').click(); else if (cmd && (k === 'y' || k === 'z' || k === 'Z')) $('redo').click(); else if (cmd && k === 's') save(); else if (cmd && k === 'd') editor.twin(); else if (k === 'Escape') { editor.tool = null; editor.draft = []; editor.pick(null); editor.tip(); } else if (k === 'Enter' && editor.tool && e.target.tagName !== 'BUTTON') editor.finish(); else if (k === 'Delete') editor.remove();
    else if (/^Arrow/.test(k) && i) { const d = (e.shiftKey ? 10 : 1) * (editor.see.s > 8 ? .1 : 1), m = {ArrowUp: [d, 0], ArrowDown: [-d, 0], ArrowLeft: [0, -d], ArrowRight: [0, d]}[k]; editor.change(() => i.points.forEach(([o, q]) => { o[q] = [+(o[q][0] + m[0]).toFixed(1), +(o[q][1] + m[1]).toFixed(1), ...o[q].slice(2)]; })); editor.form(); } else done = false;
    e.stopImmediatePropagation(); if (done) e.preventDefault();
  }, true);
  window.editor = editor; const go = () => editor.start().catch(e => editor.note(e.message)); if (document.fonts && document.fonts.load) document.fonts.load('16px OceanTwin').finally(go); else go();
}
