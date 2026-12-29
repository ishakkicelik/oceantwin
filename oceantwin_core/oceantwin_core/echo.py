"""Pictures of a side-scan sonar and of an imaging sonar (also called forward-looking or multibeam imaging sonar).

A sonar sends a short pulse and draws how strong the echo is at every range. The picture follows from rays:

1. Rays leave the sonar in all directions of its beam. Each stands for a small solid angle and meets the seabed, a structure or
   another vehicle, see World.hit. What lies behind has no ray and stays dark, so shadows come by themselves.
2. The surface scatters the sound after Lambert's law: a part mu sin^2(g) of the intensity goes back for each square metre, with
   the grazing angle g. For the seabed 10 log mu = -27 dB (K. V. Mackenzie, J. Acoust. Soc. Am. 33, 1961, measured in deep water,
   and used since then for many seabeds). For structures and vehicles we assume -20 dB.
3. The energy of a ray is spread over the ranges that its spot on the surface covers. It falls with range^4 on both ways and with
   the absorption of the water.
4. The beams are those of a line of transducers, (sin x / x)^2 in intensity for one way, with their width measured at half power.
5. Noise is added, and the receiver raises the gain with the time (cylindrical law, range^3, and the absorption). On a flat
   seabed the picture then shows mu sin^2(g) / cos(g), the same at every range for the same angle. Far away the noise grows.
6. Many small scatterers in one cell add up with random phases. The intensity then has an exponential distribution. This is the
   grain (speckle) that every sonar picture has.
7. A smooth surface also works as a mirror that is broken into small facets. Their slopes have a normal distribution. The facets that
   stand right send a part of the sound back, m = R sec^4(b) exp(-tan^2(b) / 2s^2) / (8 pi s^2) for each square metre, with the slope b
   of the right facet, the slope s of the facets in each direction (rms) and the part R of the intensity that a plane mirror would
   throw back (specular point theory of Kodis and Barrick, as printed in Hwang et al., arXiv 2008.11221, eq. 6 to 8). For small s this
   is the echo of a plane mirror. So a plate that faces the sonar flashes, and the side lobes of the beams draw the flash as an arc.
8. Every ray that meets such a surface goes on from a facet and may meet a second surface. That one sends sound straight back to the
   sonar, and back over the mirror. The first echo comes with half of the whole way as its range, from the direction of the second
   surface and, on the same way in the other direction, from that of the mirror. The other one shows the picture behind the mirror.
   These are the ghosts near the surface of the water and in basins. E. Potokar et al., HoloOcean: Realistic sonar simulation, IROS
   2022, count the first echo, too, with another formula for the intensity. A bent mirror, like a pipe, spreads the sound on both ways.

The slope of the water surface comes from the wind, 0.003 + 0.00512 W for both directions together (C. Cox and W. Munk, J. Opt. Soc. Am.
44, 1954), or from the waves when they are steeper. R and s of all other surfaces are assumed. The seabed is no mirror without an entry.

The way back over a mirror counts as if the flat mirror were large. So the second echo of a small and rough plate is too strong.
Not included: ways with more than two reflections, echoes of bubbles, bending of the sound by layers in the water, and the motion of the
sonar between pulse and echo. The intensities of several ways are added without their phases.
"""
from math import asin, radians

import numpy as np

BEYOND = 1.04  # rays that end just behind the last cell still have a part of their echo in it
KINDS = ('seabed', 'structure', 'vehicle', 'surface')
STRENGTH = {'seabed': -27.0, 'structure': -20.0, 'vehicle': -20.0}  # dB, 10 log mu
MIRROR = {'seabed': (0.0, 10.0), 'structure': (0.3, 4.0), 'vehicle': (0.1, 8.0)}  # assumed: R and s in degrees


def pattern(angle, width):
    """Intensity of a beam for the way out and back, 1 in the middle. Angle and width in rad."""
    x = 1.39155738 * np.sin(angle) / np.sin(0.5 * width) / np.pi  # np.sinc(x) = sin(pi x) / (pi x)
    return np.where(np.abs(angle) < 0.5 * np.pi, np.sinc(x) ** 4, 0.0)


def effective_width(width):
    """Width in rad of a beam with sharp edges that gets the same echo from a wide surface."""
    a = np.linspace(-0.5 * np.pi, 0.5 * np.pi, 40001)
    return float(np.trapezoid(pattern(a, width), a) if hasattr(np, 'trapezoid') else np.trapz(pattern(a, width), a))


def fan(height, reach, low, high, count):
    """Edges of vertical angles from low to high in rad below the horizontal. On flat ground most rays end at equal steps of range."""
    height = min(max(height, 1e-3 * reach), 0.999 * reach)
    ground = np.arcsin(height / np.linspace(height, reach, max(count - count // 6, 2)))
    ground = ground[(ground > low + 1e-6) & (ground < high - 1e-6)]
    first = max(asin(height / reach), low)
    parts = [[low, high], ground, np.linspace(low, min(first, high), count // 12 + 2)]
    if high > 0.5 * np.pi:
        parts.append(np.linspace(0.5 * np.pi, high, count // 12 + 2))
    elif not ground.size:
        parts.append(np.linspace(low, high, count))
    return np.unique(np.concatenate(parts))


def facets(share, slope, cosine_in, cosine_out, along):
    """Echo of the facets for each square metre and solid angle. along = |in + out| for the unit vectors away from the surface.

    The right facet stands across the middle of both directions: cos(b) = (cos_in + cos_out) / |in + out|."""
    c2 = np.clip(((cosine_in + cosine_out) / np.maximum(along, 1e-9)) ** 2, 1e-6, 1.0)
    return share / (c2 * c2) * np.exp(-(1.0 / c2 - 1.0) / (2.0 * slope ** 2)) / (8.0 * np.pi * slope ** 2)


def with_mirrors(edge, low, high, count, height, above, reach):
    """More steps of the vertical angle: even ones for walls, and those that meet the surface of the water at even ranges.
    height and above: distances to the ground and to the surface in m, above is None without a surface."""
    parts = [edge, np.linspace(low, high, count // 2 + 1)]
    if above is not None and 0.0 < above < reach and low < 0.0:
        up = -np.arcsin(above / np.linspace(max(above, 1e-3 * reach), reach, count // 3 + 2))
        parts.append(up[(up > low) & (up < high)])
    edge = np.unique(np.concatenate(parts))
    return edge[np.concatenate([[True], np.diff(edge) > 1e-6])]


class Hearing:
    """The beams for a sound from any direction: number of the column, and the pattern for the way out and back."""

    def __init__(self, sonar, R, width):
        self.sonar, self.R, self.width = sonar, R, width  # width: horizontal angle in rad of one ray

    def __call__(self, d):
        return self.sonar(d @ self.R)


class Scene:
    """What the sound can meet, with the properties of the surfaces."""

    def __init__(self, world, others, surface, absorption, strength, mirror, blur=0.0):
        """surface: height of the water in m (NED, down) and slope of its facets, or None. mirror: R and s in degrees for every kind, or
        None. blur: angle in rad between two rays. A flash that is narrower than this is widened, so that no ray misses it."""
        self.world, self.others, self.surface, self.absorption = world, others, surface, absorption
        self.mu = 10.0 ** (0.1 * np.array([-np.inf, *(strength.get(k, -np.inf) for k in KINDS)]))
        self.mirror = mirror is not None
        m = {**MIRROR, **(mirror or {}), **({} if surface is None else {'surface': (1.0, np.degrees(surface[1]))})}
        self.share = np.array([0.0, *(m[k][0] if k in m and self.mirror else 0.0 for k in KINDS)])
        self.slope = np.array([1.0, *(radians(m[k][1]) if k in m else 1.0 for k in KINDS)])
        self.lobe = np.hypot(self.slope, 0.5 * blur)

    def hit(self, origin, d, reach):
        r, normal, kind, bend = self.world.hit(origin, d, reach, self.others)
        if self.surface is not None:
            up = np.flatnonzero(d[:, 2] < -1e-9)
            t = (self.surface[0] - (origin[2] if origin.ndim == 1 else origin[up, 2])) / d[up, 2]
            near = (t > 0.0) & (t < np.minimum(r[up], reach))
            k = up[near]
            r[k], normal[k], kind[k], bend[k] = t[near], [0.0, 0.0, 1.0], 4, 0.0
            above = up[(t <= r[up]) & ~near]  # what stands above the water is out of reach
            r[above], normal[above], kind[above] = np.inf, 0.0, 0
        return r, normal, kind, bend

    def scatter(self, kind, normal, to_source, to_sonar):
        """Echo for each square metre and solid angle: the rough part after Lambert and the facets."""
        a, b = (np.maximum(np.abs(np.sum(normal * v, 1)), 1e-3) for v in (to_source, to_sonar))
        out = self.mu[kind] * a * b
        if self.mirror:
            out = out + facets(self.share[kind], self.lobe[kind], a, b, np.linalg.norm(to_source + to_sonar, axis=1))
        return out


def collect(columns, edges, column, r, spread, e):
    """Energy in every cell. Each echo is spread evenly over its ranges: a ramp of the sum, and a ramp is the sum of two kinks."""
    cell, n = edges[1] - edges[0], edges.size
    spread = np.maximum(spread, 0.5 * cell)
    density = e / spread
    slope, offset = np.zeros(columns * (n + 1)), np.zeros(columns * (n + 1))
    for a, sign in ((r - 0.5 * spread, 1.0), (r + 0.5 * spread, -1.0)):
        k = column * (n + 1) + np.clip(np.ceil((a - edges[0]) / cell), 0, n).astype(int)
        slope += np.bincount(k, sign * density, slope.size)
        offset += np.bincount(k, sign * density * a, slope.size)
    slope, offset = (np.cumsum(v.reshape(columns, n + 1)[:, :n], 1) for v in (slope, offset))
    return np.maximum(np.diff(edges * slope - offset, axis=1), 0.0)


def energy(scene, origin, directions, vertical, angles, weights, edges, rng=None, hear=None):
    """Energy of the echo in every cell of range, shape (columns, cells).

    directions and vertical have the shape (columns, rays, 3): the rays, and the unit vectors toward which their vertical angle
    grows. angles are the steps of the vertical angle, weights the pattern times the horizontal angle, edges those of the cells in m.
    hear(directions): column and pattern for sound from other directions than those of the rays. Without it no second surface counts.
    """
    columns, rays = directions.shape[:2]
    d = directions.reshape(-1, 3)
    r, normal, kind, bend = scene.hit(origin, d, BEYOND * edges[-1])
    seen = np.flatnonzero(kind)
    r, normal, d, up, kind = r[seen], normal[seen], d[seen], vertical.reshape(-1, 3)[seen], kind[seen]
    sine = np.maximum(np.abs(np.sum(normal * d, 1)), 1e-3)
    step, weight = (np.broadcast_to(x, (columns, rays)).ravel()[seen] for x in (angles, weights))
    loss = -0.2 * scene.absorption
    e = scene.scatter(kind, normal, -d, -d) * weight * step / (sine * r ** 2) * 10.0 ** (loss * r)
    out = [(seen // rays, r, r * np.abs(np.sum(normal * up, 1)) / sine * step, e)]
    if hear is not None and scene.mirror:
        out += _second(scene, origin, edges[-1], seen // rays, d, r, normal, kind, bend[seen], weight * step, step, loss, rng, hear)
    return collect(columns, edges, *(np.concatenate(x) for x in zip(*out)))


def widening(d, normal, bend, r, r2):
    """Area of a bundle of sound behind a mirror for each unit of its solid angle at the sonar, across its direction.

    (r + r2)^2 for a flat mirror. A cylinder with the radius a bends the front of the wave, and the bundle grows faster:
    (r + r2) (r + r2 + 2 r r2 c w^2 / a), c = cosine to the normal, w = length of the direction across the axis, seen along the ray."""
    a = np.linalg.norm(bend, axis=1)
    c = np.maximum(np.abs(np.sum(d * normal, 1)), 1e-3)
    across = np.cross(bend / np.maximum(a, 1e-12)[:, None], normal)
    inside = d - np.sum(d * normal, 1)[:, None] * normal  # along the surface, in the plane of the ray and the normal
    inside /= np.maximum(np.linalg.norm(inside, axis=1), 1e-9)[:, None]
    along = np.sum(across * inside, 1) ** 2
    w2 = along / c ** 2 + np.maximum(np.sum(across ** 2, 1) - along, 0.0)
    return (r + r2) * (r + r2 + 2.0 * r * r2 * c * w2 * a)


def _second(scene, origin, reach, column, d, r, normal, kind, bend, solid, step, loss, rng, hear):
    """Echoes of a second surface, over a facet of the first one. Returns columns, ranges, spreads and energies."""
    k = np.flatnonzero((scene.share[kind] > 0.0) & (r < reach) & (solid > 1e-4 * solid.max(initial=0.0)))
    if not k.size:
        return []
    column, d, r, normal, kind, bend, solid, step = (x[k] for x in (column, d, r, normal, kind, bend, solid, step))
    # A facet: the normal of the surface plus a slope in two directions across it
    a = np.where(np.abs(normal[:, 2:]) < 0.7, [[0.0, 0.0, 1.0]], [[1.0, 0.0, 0.0]])
    t1 = np.cross(normal, a)
    t1 /= np.linalg.norm(t1, axis=1)[:, None]
    slopes = scene.slope[kind, None] * rng.standard_normal((k.size, 2))
    facet = normal + slopes[:, :1] * t1 + slopes[:, 1:] * np.cross(normal, t1)
    # A facet that stands across the ray gets more of the sound than one along the ray
    part = scene.share[kind] * np.maximum(np.sum(d * facet, 1) / np.sum(d * normal, 1), 0.0)
    facet /= np.linalg.norm(facet, axis=1)[:, None]
    d2 = d - 2.0 * np.sum(d * facet, 1)[:, None] * facet
    good = np.flatnonzero((part > 0.0) & (np.sum(d2 * normal, 1) > 1e-3))
    p = origin + r[:, None] * d + 1e-4 * normal
    r2, n2, kind2 = np.full(k.size, np.inf), np.zeros((k.size, 3)), np.zeros(k.size, int)
    r2[good], n2[good], kind2[good] = scene.hit(p[good], d2[good], 2.0 * reach)[:3]
    hit = np.flatnonzero((kind2 > 0) & (r + r2 < 2.0 * reach))
    if not hit.size:
        return []
    wide = np.ones(k.size)
    wide[hit] = widening(d[hit], normal[hit], bend[hit], r[hit], r2[hit])
    column, r, r2, n2, kind2, d2, solid, step, part, wide, q = (
        x[hit] for x in (column, r, r2, n2, kind2, d2, solid, step, part, wide, p + np.where(np.isfinite(r2), r2, 0.0)[:, None] * d2))
    s, cosine = r + r2, np.maximum(np.abs(np.sum(n2 * d2, 1)), 1e-3)
    smear = np.sqrt(wide) * step * np.sqrt(np.maximum(1.0 - cosine ** 2, 0.0)) / cosine
    # There and back over the mirror. The way back spreads the sound as much as the way out
    e = part ** 2 * scene.scatter(kind2, n2, -d2, -d2) * solid / (cosine * wide) * 10.0 ** (loss * s)
    out = [(column, s, smear, e)]
    # One way over the mirror, the other one straight. Both directions of this way give an echo
    back = origin - q
    far = np.linalg.norm(back, axis=1)
    back /= np.maximum(far, 1e-6)[:, None]
    there, pattern2 = hear(-back)
    see = np.flatnonzero((np.sum(n2 * back, 1) > 1e-3) & (0.5 * (s + far) < BEYOND * reach) & (far > 0.05) & (pattern2 > 0.0))
    if see.size:
        first = scene.hit(origin, -back[see], 2.0 * reach)[0]
        see = see[first > far[see] - 0.01 * far[see] - 0.02]
    if see.size:
        m = part[see] * scene.scatter(kind2[see], n2[see], -d2[see], back[see]) / (cosine[see] * far[see] ** 2) * 10.0 ** (0.5 * loss * (s + far)[see])
        e = m * np.sqrt(solid[see] * pattern2[see] * step[see] * hear.width)
        out += [(c, 0.5 * (s + far)[see], smear[see], e) for c in (there[see], column[see])]
    return out


def receive(e, edges, width, absorption, noise, looks, rng, factor=1.0):
    """Picture in dB from the energy (…, cells): gain, noise and grain. width is the horizontal angle of the echo in rad."""
    r, cell = 0.5 * (edges[1:] + edges[:-1]), edges[1] - edges[0]
    gain = r ** 3 * 10.0 ** (0.2 * absorption * r)
    floor = 10.0 ** (0.1 * noise) * factor * gain / gain[-1]
    i = e * gain / (width * cell) + floor
    return 10.0 * np.log10(np.maximum(i * rng.gamma(looks, 1.0 / looks, i.shape), 1e-12)).astype(np.float32)


def _mirror(s):
    """The entry mirror of a sonar: false switches the facets and the second surfaces off, a dictionary changes R and s."""
    m = s.get('mirror', False)
    return None if m is False else {k: (float(v[0]), float(v[1])) for k, v in (m if isinstance(m, dict) else {}).items()}


class SideScan:
    """Two fans across the track, one to each side. Every ping gives one line of the picture."""

    def __init__(self, s):
        self.s, self.edges = s, np.linspace(0.0, s['max_range'], int(s['cells']) + 1)
        self.width = effective_width(radians(s['beam_width']))
        a = np.array([-0.4, 0.0, 0.4]) * radians(s['beam_width'])
        self.along, w = a, pattern(a, radians(s['beam_width']))
        self.share = self.width * w / w.sum()

    def _hear(self, side):
        s = self.s

        def hear(d):
            v, along = np.arctan2(d[:, 2], side * d[:, 1]), np.arcsin(np.clip(d[:, 0], -1.0, 1.0))
            return np.ones(len(d), int), pattern(v - radians(s['tilt']), radians(s['vertical_beam'])) * pattern(along, radians(s['beam_width']))
        return hear

    def ping(self, world, others, origin, R, height, absorption, rng, noise=1.0, surface=None):
        s, tilt, fov = self.s, radians(self.s['tilt']), radians(self.s['vertical_beam'])
        low, high, mirror = tilt - fov, min(tilt + fov, 0.5 * np.pi + 0.3), _mirror(s)
        edge = fan(height, BEYOND * s['max_range'], low, high, int(s['rays']))
        if mirror is not None:
            edge = with_mirrors(edge, low, high, int(s['rays']), height, None if surface is None else origin[2] - surface[0], BEYOND * s['max_range'])
        v, step = 0.5 * (edge[1:] + edge[:-1]), np.diff(edge)
        scene = Scene(world, others, surface, absorption, {**STRENGTH, **s['strength']}, mirror, 2.0 * (high - low) / int(s['rays']))
        lines = {}
        for name, side in (('port', -1.0), ('starboard', 1.0)):
            c, sn = np.cos(v), np.sin(v)
            along = self.along[:, None]
            d = np.stack(np.broadcast_arrays(np.sin(along), side * np.cos(along) * c, np.cos(along) * sn), 2)
            up = np.stack(np.broadcast_arrays(0.0 * along, -side * sn, c), 2)
            e = energy(scene, origin, d @ R.T, up @ R.T, step, pattern(v - tilt, fov) * self.share[:, None], self.edges, rng,
                       Hearing(self._hear(side), R, self.width / float(pattern(self.along, radians(s['beam_width'])).sum())))
            lines[name] = receive(e.sum(0), self.edges, self.width, absorption, s['noise'], s['looks'], rng, noise)
        return {'ranges': 0.5 * (self.edges[1:] + self.edges[:-1]), **lines, 'altitude': float(height)}


class ImagingSonar:
    """A fan of narrow beams ahead. Every ping gives a picture of range and direction."""

    def __init__(self, s):
        self.s, self.edges = s, np.linspace(0.0, s['max_range'], int(s['cells']) + 1)
        n = int(s['beams'])
        self.angles = np.radians(np.linspace(-0.5, 0.5, n) * s['fov'])
        step = self.angles[1] - self.angles[0]
        # What each beam hears from the directions of all others
        self.mix = pattern(self.angles[:, None] - self.angles, radians(s['beam_width']))
        self.width, self.step = float(self.mix[n // 2].sum() * step), step

    def _hear(self, d):
        a, v = np.arctan2(d[:, 1], d[:, 0]), np.arcsin(np.clip(d[:, 2], -1.0, 1.0)) - radians(self.s['tilt'])
        column = np.rint((a - self.angles[0]) / self.step).astype(int)
        inside = (column >= 0) & (column < self.angles.size)
        return np.clip(column, 0, self.angles.size - 1), np.where(inside, pattern(v, radians(self.s['vertical_beam'])), 0.0)

    def ping(self, world, others, origin, R, height, absorption, rng, noise=1.0, surface=None):
        s, tilt, fov = self.s, radians(self.s['tilt']), radians(self.s['vertical_beam'])
        level = tilt + asin(max(-1.0, min(1.0, float(R[2, 0]))))  # the axis of the beam below the horizontal
        edge, mirror = fan(height, BEYOND * s['max_range'], level - fov, level + fov, int(s['rays'])), _mirror(s)
        if mirror is not None:
            edge = with_mirrors(edge, level - fov, level + fov, int(s['rays']), height, None if surface is None else origin[2] - surface[0],
                                BEYOND * s['max_range'])
        edge = edge - level
        scene = Scene(world, others, surface, absorption, {**STRENGTH, **s['strength']}, mirror, max(4.0 * fov / int(s['rays']), self.step))
        v, step = 0.5 * (edge[1:] + edge[:-1]), np.diff(edge)
        a = self.angles[:, None]
        c, sn = np.cos(v + tilt), np.sin(v + tilt)
        d = np.stack(np.broadcast_arrays(np.cos(a) * c, np.sin(a) * c, sn + 0.0 * a), 2)
        up = np.stack(np.broadcast_arrays(-np.cos(a) * sn, -np.sin(a) * sn, c + 0.0 * a), 2)
        e = energy(scene, origin, d @ R.T, up @ R.T, step, pattern(v, fov) * self.step, self.edges, rng, Hearing(self._hear, R, self.step))
        echo = receive(self.mix @ e, self.edges, self.width, absorption, s['noise'], s['looks'], rng, noise)
        return {'ranges': 0.5 * (self.edges[1:] + self.edges[:-1]), 'angles': self.angles, 'echo': echo.T}


def flat_echo(angle, strength=STRENGTH['seabed']):
    """What the picture shows in dB for a flat seabed under a grazing angle in rad, in the middle of the beam."""
    return strength + 20.0 * np.log10(np.sin(angle)) - 10.0 * np.log10(np.cos(angle))


def gray(echo, low=-55.0, high=-15.0):
    """Echo in dB as gray values 0 to 255."""
    return np.clip(255.0 * (np.asarray(echo) - low) / (high - low), 0, 255).astype(np.uint8)


def copper(values):
    """Gray values as the brown colors that sonar programs use, last axis red, green, blue."""
    x = np.asarray(values, float) / 255.0
    return (255.0 * np.stack([np.minimum(1.25 * x, 1.0), 0.05 * x + 0.75 * x ** 1.25, 0.02 * x + 0.50 * x ** 1.9], -1)).astype(np.uint8)


def waterfall(pings, low=-55.0, high=-15.0, advance=None):
    """Gray picture of many pings of a side-scan sonar: the first ping at the bottom, port on the left.

    With advance, the way in m from ping to ping, the lines are repeated so that the scale is about the same in both directions.
    """
    rows = np.array([np.concatenate([p['port'][::-1], p['starboard']]) for p in pings[::-1]])
    cell = pings[0]['ranges'][1] - pings[0]['ranges'][0]
    return gray(np.repeat(rows, 1 if not advance else min(max(round(advance / cell), 1), 20), 0), low, high)


def as_fan(ping, size=600, low=-55.0, high=-15.0):
    """Gray picture of one ping of an imaging sonar as seen from above, the sonar at the bottom in the middle."""
    a, r = ping['angles'], ping['ranges']
    half = np.sin(min(a[-1], 0.5 * np.pi)) if a[-1] < 0.5 * np.pi else 1.0
    w = int(round(2 * half * size))
    x, y = np.meshgrid((np.arange(w) + 0.5) / size - half, 1.0 - (np.arange(size) + 0.5) / size)
    distance, angle = np.hypot(x, y) * r[-1], np.arctan2(x, y)
    i = np.clip(np.round((distance - r[0]) / (r[1] - r[0])), 0, r.size - 1).astype(int)
    j = np.clip(np.round((angle - a[0]) / (a[1] - a[0])), 0, a.size - 1).astype(int)
    return np.where((np.abs(angle) <= a[-1]) & (distance <= r[-1]), gray(ping['echo'], low, high)[i, j], 0).astype(np.uint8)


def write_png(path, image):
    """Write a gray (rows, columns) or color (rows, columns, 3) picture of 8 bit."""
    import struct
    import zlib
    image = np.asarray(image, np.uint8)
    rows, columns = image.shape[:2]

    def chunk(name, data):
        return struct.pack('>I', len(data)) + name + data + struct.pack('>I', zlib.crc32(name + data))
    raw = np.column_stack([np.zeros(rows, np.uint8), image.reshape(rows, -1)]).tobytes()
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', columns, rows, 8, 2 if image.ndim == 3 else 0, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))
