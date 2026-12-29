// Instruments: heading tape, depth scale, chart, timeline and plates.
'use strict';
const instruments = {
  plate(id) { const c = $(id), r = c.getBoundingClientRect(), k = Math.min(devicePixelRatio || 1, 2); if (!r.width) return null; if (c.width !== Math.round(r.width * k)) { c.width = Math.round(r.width * k); c.height = Math.round(r.height * k); } const g = c.getContext('2d'); g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, r.width, r.height); return [g, r.width, r.height]; },
  load() {
    $('title').textContent = D.title; document.title = D.title; const s = D.states || [], w = D.wind, c = Math.hypot(...D.current), row = (a, b) => `<div><dt>${a}</dt><dd>${b}</dd></div>`, to = (Math.atan2(D.current[1], D.current[0]) * 180 / Math.PI + 360) % 360;
    $('sea').innerHTML = s.map((x, i) => row(i ? 'Swell' : 'Waves', `${fixed(x.hs, 2)} m, ${fixed(x.tp, 1)} s`)).join('') + row('Wind', w.speed > .05 ? `${fixed(w.speed, 1)} m/s from ${String(Math.round((w.to + 540) % 360)).padStart(3, '0')}°` : 'none') + row('Current', c > .005 ? `${fixed(c, 2)} m/s to ${String(Math.round(to)).padStart(3, '0')}°` : 'none') + row('Visibility', `${visibility} m`);
    const groups = new Map(); for (const v of V) { const k = v.swarm || v.name; if (!groups.has(k)) groups.set(k, []); groups.get(k).push(v); }
    $('vehicles').replaceChildren(...[...groups].map(([name, list]) => { const b = document.createElement('button'); b.style.setProperty('--c', list[0].hex); b.append(document.createElement('i'), Object.assign(document.createElement('b'), {textContent: name.replace(/_/g, ' ')}), Object.assign(document.createElement('span'), {textContent: (list.length > 1 ? `${list.length} × ` : '') + list[0].type.replace(/_/g, ' ')})); b.list = list; b.onclick = () => { const k = list.findIndex(v => v.i === selected); choose(list[(k + 1) % list.length].i); }; return b; }));
    $('labels').replaceChildren(...V.map(v => { const e = document.createElement('div'); e.textContent = v.name.replace(/_/g, ' '); e.style.setProperty('--c', v.hex); v.label = e; return e; }));
    $('time').max = D.duration; $('player').hidden = live || !D.duration; chart.prepare(); shared.uHs = s.length ? Math.hypot(...s.map(x => x.hs)) : 0;
    for (const b of $('views').children) b.onclick = () => setView(b.dataset.view); $('play').onclick = play; $('time').oninput = e => { now = +e.target.value; jumped = true; }; $('rate').onclick = () => { rate = {1: 2, 2: 5, 5: 10, 10: 1}[rate]; this.select(); }; $('marks').onclick = () => { marks = !marks; this.select(); };
    $('sun').oninput = e => { sunlight.height = +e.target.value; clearTimeout(this.wait); this.wait = setTimeout(makeSky, 120); this.select(); }; for (const k of ['day', 'night']) $(k).onclick = () => { if (k === 'night' !== sunlight.height < 0) setNight(k === 'night'); this.select(); }; $('clouds').oninput = e => { sunlight.cover = e.target.value / 100; clearTimeout(this.wait); this.wait = setTimeout(makeSky, 120); };  $('clouds').value = 100 * sunlight.cover;
  },
  select() {
    if (!D) return; for (const b of $('vehicles').children) b.setAttribute('aria-pressed', b.list.some(v => v.i === selected)); for (const b of $('views').children) b.setAttribute('aria-pressed', b.dataset.view === view); $('play').textContent = playing ? '\u2016' : '\u25b6'; $('play').setAttribute('aria-label', playing ? 'Pause' : 'Play'); $('rate').textContent = `${rate}\u00d7`; $('marks').setAttribute('aria-pressed', marks); $('sun').value = sunlight.height; for (const k of ['day', 'night']) $(k).setAttribute('aria-pressed', k === 'night' === sunlight.height < 0);
  },
  labels(VP) {
    for (const v of V) { const p = inWorld(v.state.position), q = project(VP, add(p, [0, v.high ? v.high + 4 : v.surface ? .42 * v.size[0] + .5 : .5 * v.size[2] + .12, 0])), show = marks && q && q[2] > Math.max(3, 1.2 * v.size[0]) && !(view === 'onboard' && v.i === selected) && (V.length < 7 || v.i === selected || q[2] < 25) && q[0] > 0 && q[0] < 1; v.label.hidden = !show; if (show) v.label.style.transform = `translate(${q[0] * canvas.clientWidth}px,${q[1] * canvas.clientHeight}px) translate(-50%,-100%)`; }
  },
  update() {
    const v = V[selected]; if (document.body.classList.contains('bare')) return; if ($('chart').offsetWidth) chart.draw($('chart')); if (!v || !v.state) return; const s = v.state;
    this.tape((s.euler[2] * 180 / Math.PI % 360 + 360) % 360); $('scale').hidden = v.surface; if (!v.surface) this.scale(s.position[2], v);
    $('speed').textContent = fixed(Math.hypot(...s.nu.slice(0, 3)), 2); $('error').textContent = s.error === undefined ? '\u2013' : fixed(s.error, 2); $('sprayed').hidden = !v.icing; if (v.icing) $('iced').textContent = fixed(between(v.icing.t), between(v.icing.t) < 10 ? 2 : 0); $('frozen').hidden = s.ice === undefined; if (s.ice !== undefined) $('icy').textContent = fixed(s.ice / 1e3, Math.abs(s.ice) < 1e5 ? 1 : 0); $('twin').hidden = !s.loss; if (s.loss) this.twin(v, s); const e = (v.events || []).filter(e => e[1] <= now).pop(); $('doing').hidden = !v.events; if (v.events) $('doing').textContent = 'Mission: ' + (e ? e[0] : 'wait');
    $('time').value = now; $('clock').textContent = `${Math.floor(now / 60)}:${String(Math.floor(now % 60)).padStart(2, '0')}`; if (!$('player').hidden) this.line();
  },
  tape(h) {
    const p = this.plate('tape'); if (!p) return; const [g, w, H] = p, k = w / 110; g.fillStyle = PLATE; g.fillRect(0, 0, w, H); g.strokeStyle = g.fillStyle = INK; g.textAlign = 'center'; g.font = FONT(12);
    for (let a = Math.ceil((h - 56) / 5) * 5; a < h + 56; a += 5) { const x = w / 2 + (a - h) * k, big = a % 10 === 0, q = (a + 720) % 360; g.globalAlpha = Math.min(1, 2.2 * (1 - Math.abs(a - h) / 56)); g.lineWidth = big ? 1.5 : 1; g.beginPath(); g.moveTo(x, H - 3); g.lineTo(x, H - (big ? 12 : 8)); g.stroke(); if (a % 30 === 0 || big) { const name = {0: 'N', 90: 'E', 180: 'S', 270: 'W'}[q]; if ((name || q % 30 === 0) && Math.abs(x - w / 2) > 44) g.fillText(name || String(q).padStart(3, '0'), x, H - 17); } } g.globalAlpha = 1;
    g.fillStyle = PLATE; g.fillRect(w / 2 - 27, 0, 54, H - 13); g.fillStyle = INK; g.font = FONT(21); g.fillText(String(Math.round(h) % 360).padStart(3, '0') + '°', w / 2 + 3, H - 18); g.fillStyle = AMBER; g.beginPath(); g.moveTo(w / 2, H - 13); g.lineTo(w / 2 - 5, H - 2); g.lineTo(w / 2 + 5, H - 2); g.fill();
  },
  scale(z, v) {
    if (v.kind === 'plane' || v.kind === 'drone') return this.height(-z);
    const p = this.plate('scale'); if (!p) return; const [g, w, H] = p, bed = -land.heightAt(v.state.position[1], -v.state.position[0]), deep = isFinite(bed) && bed < 9000 ? bed : Math.max(20, 1.4 * z), top = 34, bottom = H - 16, Y = d => top + (bottom - top) * clamp(d / deep, 0, 1); g.fillStyle = PLATE; g.fillRect(0, 0, w, H); g.fillStyle = DIM; g.font = FONT(11); g.textAlign = 'left'; g.fillText('Depth, m', 10, 17);
    const step = [.5, 1, 2, 5, 10, 20, 50, 100, 200].find(s => deep / s < 9) || 500; g.strokeStyle = g.fillStyle = INK; g.lineWidth = 1; g.beginPath(); for (let d = 0; d <= deep; d += step / 5) { const big = Math.abs(d / step - Math.round(d / step)) < .01; g.moveTo(10, Y(d)); g.lineTo(big ? 22 : 16, Y(d)); if (big && Math.abs(Y(d) - Y(z)) > 15) g.fillText(String(Math.round(d * 10) / 10), 27, Y(d) + 4); } g.stroke(); if (isFinite(bed) && bed < 9000) { g.fillStyle = '#8d7b55'; g.fillRect(10, bottom, w - 20, 4); }
    g.fillStyle = AMBER; g.beginPath(); g.moveTo(17, Y(z)); g.lineTo(28, Y(z) - 5.5); g.lineTo(28, Y(z) + 5.5); g.fill(); g.fillStyle = INK; g.font = FONT(19); g.fillText(fixed(z, 1), 32, Y(z) + 7);
  },
  height(z) { // of an aircraft above the water
    const p = this.plate('scale'); if (!p) return; const [g, w, H] = p, most = [20, 50, 100, 200, 500, 1000, 2000, 5000].find(m => z < .9 * m) || 10000, top = 34, bottom = H - 16, Y = h => bottom - (bottom - top) * clamp(h / most, 0, 1), step = most / 5; g.fillStyle = PLATE; g.fillRect(0, 0, w, H); g.fillStyle = DIM; g.font = FONT(11); g.textAlign = 'left'; g.fillText('Height, m', 10, 17);
    g.strokeStyle = g.fillStyle = INK; g.lineWidth = 1; g.beginPath(); for (let k = 0; k <= 25; k++) { const h = k * step / 5, big = k % 5 === 0; g.moveTo(10, Y(h)); g.lineTo(big ? 22 : 16, Y(h)); if (big && Math.abs(Y(h) - Y(z)) > 15) g.fillText(String(h), 27, Y(h) + 4); } g.stroke(); g.fillStyle = '#4f8ba6'; g.fillRect(10, bottom, w - 20, 4);
    g.fillStyle = AMBER; g.beginPath(); g.moveTo(17, Y(z)); g.lineTo(28, Y(z) - 5.5); g.lineTo(28, Y(z) + 5.5); g.fill(); g.fillStyle = INK; g.font = FONT(19); g.fillText(fixed(z, 1), 32, Y(z) + 7);
  },
  twin(v, s) {
    $('current').textContent = `${fixed(Math.hypot(...s.current), 2)} m/s to ${String(Math.round((Math.atan2(s.current[1], s.current[0]) * 180 / Math.PI + 360) % 360)).padStart(3, '0')}°`; const box = $('bars'); if (box.of !== v.name) { box.of = v.name; box.replaceChildren(...s.loss.map((_, i) => { const e = document.createElement('div'); e.innerHTML = '<span></span><i><u></u></i><em></em>'; e.firstChild.textContent = v.commands[i].replace(/_/g, ' ').replace(/ (rad s|rad|rpm)$/, ''); return e; })); }
    s.loss.forEach((x, i) => { const found = (v.detected || []).some(d => d[0] === i && now >= d[1]), e = box.children[i], q = found ? clamp(x, 0, 1) : 0; e.className = found ? 'bad' : ''; e.children[1].firstChild.style.width = 100 * (1 - q) + '%'; e.children[2].textContent = found ? `lost ${fixed(100 * q, 0)} %` : 'healthy'; });
  },
  line() { // timeline with the moments when the digital twin found a fault
    const p = this.plate('line'); if (!p) return; const [g, w, H] = p, X = t => 8 + (w - 16) * t / D.duration, step = [5, 10, 20, 30, 60, 120, 300, 600].find(s => D.duration / s < Math.min(12, w / 36)) || 1200; g.strokeStyle = DIM; g.fillStyle = DIM; g.lineWidth = 1; g.font = FONT(10); g.textAlign = 'center'; g.beginPath(); g.moveTo(8, 13.5); g.lineTo(w - 8, 13.5); for (let t = 0; t <= D.duration + .01; t += step) { g.moveTo(X(t), 9); g.lineTo(X(t), 18); if (X(t) < w - 16) g.fillText(`${Math.floor(t / 60)}:${String(t % 60).padStart(2, '0')}`, Math.max(X(t), 18), H - 3); } g.stroke();
    g.fillStyle = INK; g.fillRect(8, 12, X(now) - 8, 3); for (const v of V) for (const [, t] of v.detected || []) { g.fillStyle = RED; g.beginPath(); g.moveTo(X(t), 11); g.lineTo(X(t) - 4.5, 2); g.lineTo(X(t) + 4.5, 2); g.fill(); } for (const v of V) for (const [, t] of v.events || []) { g.fillStyle = v.hex; g.beginPath(); g.moveTo(X(t), 11); g.lineTo(X(t) - 4.5, 2); g.lineTo(X(t) + 4.5, 2); g.fill(); } g.fillStyle = AMBER; g.fillRect(X(now) - 2, 5, 4, 17);
  }
};

function start() {
  if (window.OCEANTWIN_DATA) return load(window.OCEANTWIN_DATA);
  fetch('scene.json').then(r => r.json()).then(s => {
    if (!s.live) return load(s); const feed = new EventSource('state'); let started = false;
    feed.onmessage = e => { const m = JSON.parse(e.data); s.t = m.t; s.at = performance.now(); (started ? V : s.vehicles).forEach(v => { if (m.vehicles[v.name]) v.now = m.vehicles[v.name]; }); if (!started) { started = true; s.vehicles.forEach(v => { v.start = v.now ? v.now.position : v.start; }); load(s); } };
    feed.onerror = () => { $('message').textContent = 'The connection to the simulation is lost.'; $('message').hidden = false; }; feed.onopen = () => { $('message').hidden = true; };
  }).catch(e => fail('No scene could be loaded. ' + e.message));
}
if (document.fonts && document.fonts.load) document.fonts.load('16px OceanTwin').finally(start); else start();
