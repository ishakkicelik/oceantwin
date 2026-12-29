"""Waves that turn in shallow water.

In shallow water a wave is slower. The part of a crest that is closer to the shore falls behind, so the crest turns toward
the shore, and the height changes because the energy spreads out or comes together. Every wave of the sea gets its own map of
the phase S and of the height:

Phase     |grad S| = k(omega, h), with the wave number k of linear theory at the local depth h. The direction of the wave is the
          one of grad S. This is equation II-3-4 of the Coastal Engineering Manual (EM 1110-2-1100, part II, chapter 3). For
          a straight coast it is the law of Snell, sin(theta) / C = constant. Solved with the fast sweeping method (Zhao 2005)
          and a correction of second order.
Height    The energy flux between two rays stays the same (II-3-12 to 14 of the manual), div(G s) = 0 for G = E Cg / (E0 Cg0)
          with the direction s. The square root of G is the coefficient of refraction Kr. The coefficient of shoaling is
          part of coastal.WaveMap.

At the sides where a wave enters the map, the lines of the same depth are taken as straight outside the map. So the law of
Snell for these lines gives the direction and the height there.

Every wave has one direction at a place, the one that arrives first. Behind a shoal, where waves cross, the others are
missing. Rays know nothing about diffraction, which carries energy across them. So where rays meet they give endless height
and where they leave a place empty they give none. For this reason the energy is the mean over about half a wavelength
around the place, and the coefficient of refraction stays between LEAST and GREATEST. These three values are assumptions.

The waves turn over the natural ground, without the slopes of breakwaters. Not included: turning by a current or by the walls
of a harbor, and the turning of waves that ships make or that walls throw back.

The maps of all waves are similar. They are stored as sums of a few common maps (singular value decomposition), and the
shaders of the picture read the same maps.
"""

import numpy as np

SHALLOWEST = 0.5   # m, the maps use at least this depth
GREATEST = 1.8     # largest coefficient of refraction
LEAST = 0.3        # and smallest one
NOTHING = 0.01     # without a larger change of the wave numbers there is no refraction


def _orders(ni, nj):
    """The diagonals of a grid, for the sweeps. Points of one diagonal do not depend on each other."""
    out = []
    for s in range(ni + nj - 1):
        i = np.arange(max(0, s - nj + 1), min(ni, s + 1))
        out.append((i + 1, s - i + 1))
    return out


def _faces(n):
    """Numbers of the points on both sides of the n + 1 faces along a line of n points."""
    return np.maximum(np.arange(n + 1) - 1, 0), np.minimum(np.arange(n + 1), n - 1)


def solve(k, h, start, fixed):
    """Phase S with |grad S| = k. k: wave numbers (north, east, waves), h: spacing in m, start: S at the points fixed."""
    ni, nj, waves = k.shape
    S = np.full((ni + 2, nj + 2, waves), 1e9)
    keep = np.zeros((ni + 2, nj + 2, waves), bool)
    keep[1:-1, 1:-1] = fixed
    S[keep] = start[fixed]
    f = np.zeros((ni + 2, nj + 2, waves))
    f[1:-1, 1:-1] = h * k
    diagonals = _orders(ni, nj)
    for turn in range(3):
        before = S.copy()
        for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            V, F, K = S[::a, ::b], f[::a, ::b], keep[::a, ::b]
            for i, j in diagonals:
                p = np.minimum(V[i - 1, j], V[i + 1, j])
                q = np.minimum(V[i, j - 1], V[i, j + 1])
                g = F[i, j]
                gap = np.abs(p - q)
                new = np.where(gap >= g, np.minimum(p, q) + g, 0.5 * (np.minimum(p + q, 1e9) + np.sqrt(np.maximum(2.0 * g * g - np.minimum(gap, g) ** 2, 0.0))))
                V[i, j] = np.where(K[i, j], V[i, j], np.minimum(V[i, j], new))
        if np.max(np.abs(S - before)) < 1e-3:
            break
    return S[1:-1, 1:-1]


def phase(k, h, start, fixed):
    """The same as solve(), but the error falls with the square of the spacing.

    solve() takes both slopes between a point and the points before it, so half a spacing too early. The second time it gets
    the wave numbers that belong to these places. They follow from the directions of the first time.
    """
    S = solve(k, h, start, fixed)
    kn, ke = np.gradient(S, h, axis=0), np.gradient(S, h, axis=1)
    size = np.maximum(np.hypot(kn, ke), 1e-9)
    kn, ke = k * kn / size, k * ke / size
    back = np.sign(kn) * np.gradient(kn * kn, axis=0) + np.sign(ke) * np.gradient(ke * ke, axis=1)
    return solve(np.sqrt(k * k - np.clip(0.5 * back, -0.3 * k * k, 0.3 * k * k)), h, start, fixed)


def _smooth(x, width, slopes=True):
    """Mean over width points along the first two axes, three times. slopes: at the sides the slope of x goes on."""
    m = width // 2
    for axis in (0, 1):
        for _ in range(3):
            y = np.moveaxis(x, axis, 0)
            pad = ((m, m), *((0, 0),) * (x.ndim - 1))
            y = np.pad(y, pad, mode='reflect', reflect_type='odd') if slopes else np.pad(y, pad, mode='edge')
            c = np.concatenate([np.zeros((1, *y.shape[1:])), np.cumsum(y, 0)])
            x = np.moveaxis((c[width:] - c[:-width]) / width, 0, axis)
    return x


def spread(G, wet, wavelength, h):
    """Mean of G over about half a wavelength, only over water."""
    width = 2 * np.minimum(np.round(0.25 * wavelength / h), min(wet.shape) // 8).astype(int) + 1
    out, water = G.copy(), wet.astype(float)[..., None]
    for w in np.unique(width[width > 1]):
        i = width == w
        out[..., i] = _smooth(G[..., i] * water, w, False) / np.maximum(_smooth(water, w, False), 0.02)
    return np.where(wet[..., None], out, G)


def sides(depth, k, k0, cn, ce, h):
    """Phase and energy flux at the sides where the waves enter the map: start, fixed points, flux. See the text above."""
    ni, nj, waves = k.shape
    start, fixed, G = np.zeros(k.shape), np.zeros(k.shape, bool), np.ones(k.shape)
    even = _smooth(np.log(depth), 2 * (min(ni, nj) // 24) + 1)
    mn, me = np.gradient(even, axis=0), np.gradient(even, axis=1)
    size = np.maximum(np.hypot(mn, me), 1e-12)
    flat = (size < 1e-9)[..., None]  # nothing turns the waves there, so any line does and the one across the waves is the simplest
    mn, me = np.where(flat, cn, (mn / size)[..., None]), np.where(flat, ce, (me / size)[..., None])  # across the lines of the same depth
    corner = np.where(cn > 0.0, 0, ni - 1), np.where(ce > 0.0, 0, nj - 1)  # the one that the wave meets first
    wave, found = np.arange(waves), []
    for axis, line, inward in ((1, 0, cn), (1, ni - 1, -cn), (0, 0, ce), (0, nj - 1, -ce)):
        at = (line, slice(None)) if axis == 1 else (slice(None), line)
        along = k0 * (me[at] * cn - mn[at] * ce)                 # stays the same
        before = k0 * (mn[at] * cn + me[at] * ce)
        across = np.copysign(np.sqrt(np.maximum(k[at] ** 2 - along ** 2, 0.0)), before)
        kn, ke = mn[at] * across + me[at] * along, me[at] * across - mn[at] * along
        rise = ke if axis == 1 else kn
        S = np.concatenate([np.zeros((1, waves)), np.cumsum(0.5 * h * (rise[1:] + rise[:-1]), 0)])
        S = S - S[corner[1] if axis == 1 else corner[0], wave]
        into = (kn if line == 0 else -kn) if axis == 1 else (ke if line == 0 else -ke)
        value = np.where(np.abs(k[at] / k0 - 1.0) < 1e-3, 1.0, np.abs(before) / k0 * k[at] / np.maximum(np.abs(across), 1e-9))
        found.append((at, S, into > 1e-6 * k0, np.clip(value, LEAST ** 2, GREATEST ** 2), inward > 1e-6))
    # From the first corner along two sides, and from their ends along the other two
    south, north, west, east = (f[1] for f in found)
    first = np.where(corner[0] == 0, south[-1 - corner[1], wave], north[-1 - corner[1], wave])  # at the end of the first row
    other = np.where(corner[1] == 0, west[-1 - corner[0], wave], east[-1 - corner[0], wave])
    more = np.where(corner[0] == 0, 0.0, other), np.where(corner[0] == 0, other, 0.0), np.where(corner[1] == 0, 0.0, first), np.where(corner[1] == 0, first, 0.0)
    found = [(at, S + m, *rest) for (at, S, *rest), m in zip(found, more)]
    # The phase is the one of the open sea at the deepest point of the first two sides.
    x, y = h * np.arange(ni), h * np.arange(nj)
    best, shift = np.zeros(waves), np.zeros(waves)
    for at, S, _, _, used in found:
        i = int(np.argmax(depth[at]))
        north, east = (x[at[0]], y[i]) if isinstance(at[0], int) else (x[i], y[at[1]])
        better = used & (depth[at][i] > best)
        best, shift = np.where(better, depth[at][i], best), np.where(better, k0 * (cn * north + ce * east) - S[i], shift)
    for at, S, on, value, _ in found:
        start[at] = np.where(on, S + shift, start[at])
        G[at] = np.where(on, value, G[at])
        fixed[at] |= on
    return start, fixed, G


def flux(S, fixed, start):
    """Energy flux G along the rays relative to the open sea, from the phase S. start: G at the points fixed."""
    ni, nj, waves = S.shape
    P = np.pad(S, ((1, 1), (1, 1), (0, 0)))
    P[0], P[-1] = 2.0 * P[1] - P[2], 2.0 * P[-2] - P[-3]
    P[:, 0], P[:, -1] = 2.0 * P[:, 1] - P[:, 2], 2.0 * P[:, -2] - P[:, -3]
    # Direction across the faces between the points, from the differences of the phase
    north, east = np.diff(P[:, 1:-1], axis=0), np.diff(P[1:-1], axis=1)
    dn, de = np.pad(0.5 * (north[1:] + north[:-1]), ((1, 1), (0, 0), (0, 0)), mode='edge'), np.pad(0.5 * (east[:, 1:] + east[:, :-1]), ((0, 0), (1, 1), (0, 0)), mode='edge')
    north = north / np.maximum(np.hypot(north, 0.5 * (de[:, 1:-1][_faces(ni)[0]] + de[:, 1:-1][_faces(ni)[1]])), 1e-9)
    east = east / np.maximum(np.hypot(east, 0.5 * (dn[1:-1][:, _faces(nj)[0]] + dn[1:-1][:, _faces(nj)[1]])), 1e-9)
    south_in, north_in = np.maximum(north[:-1], 0.0), np.maximum(-north[1:], 0.0)
    west_in, east_in = np.maximum(east[:, :-1], 0.0), np.maximum(-east[:, 1:], 0.0)
    out = np.maximum(north[1:], 0.0) + np.maximum(-north[:-1], 0.0) + np.maximum(east[:, 1:], 0.0) + np.maximum(-east[:, :-1], 0.0)
    # What comes in over the side of the map is as high as the wave at the side.
    for part, line in ((south_in, (0,)), (north_in, (-1,)), (west_in, (slice(None), 0)), (east_in, (slice(None), -1))):
        out[line] -= part[line]
        part[line] = 0.0
    total = south_in + north_in + west_in + east_in
    out = np.maximum(out, np.maximum(total / GREATEST ** 2, 1e-6))
    G = np.ones((ni + 2, nj + 2, waves))
    keep = np.zeros_like(G, bool)
    keep[1:-1, 1:-1] = fixed | (total < 1e-6)
    G[1:-1, 1:-1] = np.where(fixed, start, 1.0)
    W = [np.pad(w / out, ((1, 1), (1, 1), (0, 0))) for w in (south_in, north_in, west_in, east_in)]
    diagonals = _orders(ni, nj)
    for turn in range(3):
        before = G.copy()
        for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            V, Q = G[::a, ::b], keep[::a, ::b]
            s, n, w, e = (x[::a, ::b] for x in W)
            if a < 0:
                s, n = n, s
            if b < 0:
                w, e = e, w
            for i, j in diagonals:
                new = s[i, j] * V[i - 1, j] + n[i, j] * V[i + 1, j] + w[i, j] * V[i, j - 1] + e[i, j] * V[i, j + 1]
                V[i, j] = np.where(Q[i, j], V[i, j], np.clip(new, LEAST ** 2, GREATEST ** 2))
        if np.max(np.abs(G - before)) < 1e-3:
            break
    return G[1:-1, 1:-1]


def _common(D, weight, error, most):
    """Common maps for the rows of D (waves, points): D = U M with as few maps as the error allows."""
    A = D * weight
    values, vectors = np.linalg.eigh(A @ A.T)
    values, vectors = np.maximum(values[::-1], 0.0), vectors[:, ::-1]
    left = np.append(np.cumsum(values[::-1])[::-1], 0.0) / max(np.sum(weight ** 2) * len(D), 1e-12)
    count = int(np.argmax(np.sqrt(left) < error)) if (np.sqrt(left) < error).any() else len(values)
    count = min(max(4, 4 * int(np.ceil(count / 4))), most, len(values))
    U = vectors[:, :count]
    return U, U.T @ D


class Refraction:
    """Local direction, wave number, phase and height of all waves of a sea."""

    def __init__(self, waves, height, origin, spacing):
        """height: ground on a grid (north, east) in m, origin: place of its first point."""
        self.origin, self.spacing = np.asarray(origin, float), float(spacing)
        from .ocean import wave_number
        ni, nj = height.shape
        depth = np.maximum(-height, SHALLOWEST)
        # Wave number as a function of the depth, for every wave
        nodes = np.geomspace(depth.min(), depth.max() + 1e-6, 90)
        table = np.array([wave_number(waves.omega, d) for d in nodes])
        at = np.clip(np.interp(np.log(depth), np.log(nodes), np.arange(90.0)), 0.0, 88.999)
        low, part = at.astype(int), (at - at.astype(int))[..., None]
        k = table[low] * (1.0 - part) + table[low + 1] * part
        k0, cn, ce = waves.k, waves.cn, waves.ce
        ratio = k / k0
        weight = waves.a ** 2 / max(np.sum(waves.a ** 2), 1e-12)
        wet = height < -SHALLOWEST
        self.active = bool(wet.any() and np.max(np.abs(ratio[wet] - 1.0) @ weight) > NOTHING)
        if not self.active:
            return
        start, fixed, G = sides(depth, k, k0, cn, ce, self.spacing)
        S = phase(k, self.spacing, start, fixed)
        G = spread(flux(S, fixed, G), wet, 2.0 * np.pi / k0, self.spacing)
        x, y = self.spacing * np.arange(ni)[:, None, None], self.spacing * np.arange(nj)[None, :, None]
        delta = (S - k0 * (cn * x + ce * y)).reshape(-1, waves.k.size).T
        size = np.where(wet, 1.0, 0.05).ravel()
        self.U, maps = _common(delta, size, 0.03, 24)
        self.V, tall = _common(0.5 * np.log(np.maximum(G, 0.01)).reshape(-1, waves.k.size).T, size, 0.02, 12)
        maps = maps.reshape(-1, ni, nj)
        self.phases, self.heights = len(maps), len(tall)
        slope = [np.gradient(maps, self.spacing, axis=q) for q in (1, 2)]
        self.maps = np.moveaxis(np.concatenate([maps, *slope, tall.reshape(-1, ni, nj)]), 0, -1)
        self.ground = depth[..., None]
        self.mean = np.sqrt(np.minimum(G, GREATEST ** 2) @ weight)  # for the limit of the height in the surf zone
        self.waves = k0, cn, ce, waves.k * (cn * self.origin[0] + ce * self.origin[1])

    def depth(self, north, east):
        """Water depth in m that the waves feel."""
        return float(self._read(north, east, self.ground)[..., 0])

    def _read(self, north, east, F=None):
        F = self.maps if F is None else F
        x = np.clip((np.asarray(north, float) - self.origin[0]) / self.spacing, 0.0, F.shape[0] - 1.001)
        y = np.clip((np.asarray(east, float) - self.origin[1]) / self.spacing, 0.0, F.shape[1] - 1.001)
        i, j = np.floor(x).astype(int), np.floor(y).astype(int)
        a, b = (x - i)[..., None], (y - j)[..., None]
        return (F[i, j] * (1 - a) + F[i + 1, j] * a) * (1 - b) + (F[i, j + 1] * (1 - a) + F[i + 1, j + 1] * a) * b

    def phase(self, north, east):
        """Phase of every wave minus the one of the open sea, and its coefficient of refraction. Last index: waves."""
        f, n = self._read(north, east), self.phases
        return f[..., :n] @ self.U.T, np.exp(f[..., 3 * n:] @ self.V.T)

    def at(self, north, east):
        """The same, and the wave number and the direction (north, east) of every wave."""
        f, n = self._read(north, east), self.phases
        k0, cn, ce, _ = self.waves
        # Beside the map the phase stays the one of its side, so it has no slope across the side.
        inside = [(np.asarray(x, float) >= o) & (np.asarray(x, float) <= o + self.spacing * (m - 1))
                  for x, o, m in zip((north, east), self.origin, self.maps.shape)]
        kn = k0 * cn + (f[..., n:2 * n] @ self.U.T) * inside[0][..., None]
        ke = k0 * ce + (f[..., 2 * n:3 * n] @ self.U.T) * inside[1][..., None]
        k = np.maximum(np.hypot(kn, ke), 0.2 * k0)
        return f[..., :n] @ self.U.T, np.exp(f[..., 3 * n:] @ self.V.T), k, kn / k, ke / k

    def texture(self):
        """The maps for the shaders, four values in a pixel: rows of the picture, number of phase and of height pixels.

        First one row for each wave with its parts of the common maps, phases before heights. Then the maps one below the
        other, each with the rows of the grid from south to north: phases, slopes to the north, slopes to the east, heights.
        """
        ni, nj, _ = self.maps.shape
        def four(x):
            return np.concatenate([x, np.zeros((*x.shape[:-1], -x.shape[-1] % 4))], -1)
        n = self.phases
        parts = [four(self.maps[..., i:j]) for i, j in ((0, n), (n, 2 * n), (2 * n, 3 * n), (3 * n, None))]
        maps = np.concatenate(parts, -1)
        P, H = parts[0].shape[-1] // 4, parts[3].shape[-1] // 4
        U = np.concatenate([four(self.U), four(self.V)], -1).reshape(len(self.U), P + H, 4)
        out = np.zeros((len(U) + ni * maps.shape[-1] // 4, max(nj, P + H), 4), '<f4')
        out[:len(U), :P + H] = U
        out[len(U):, :nj] = np.moveaxis(maps.reshape(ni, nj, -1, 4), 2, 0).reshape(-1, nj, 4)
        return out, P, H


__all__ = ['Refraction', 'solve', 'flux']
