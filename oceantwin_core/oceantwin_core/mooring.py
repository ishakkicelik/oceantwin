"""Mooring lines: chains, wires and ropes that hold a platform, a ship or a small boat at its place.

Two models of a line:

static    The shape of a line at rest, an elastic catenary that can lie on the seabed with its lower part. The equations are those of
          Jonkman (2007, NREL/TP-500-41958) and Jonkman (2010, NREL/TP-500-47535), here for a line of several pieces, for example
          chain, polyester rope and chain. Fast and exact for slow motions.
dynamic   A chain of points with the mass of the line and the water that moves with it: the lumped-mass model of Hall and Goupee (2015),
          the method of the open-source program MoorDyn. On every point act the tension of the parts on both sides, the weight in
          water, the drag across and along the line in the current, and the seabed as a stiff spring with a damper and friction.
          The steps are implicit, so a chain needs no smaller time step than the rest of the simulation.

The entry mooring of a vehicle, in its own file or in the scenario. Coordinates of the vehicle are forward, starboard and down in m:

    mooring:
      model: dynamic
      lines: 3                                   # so many equal lines, evenly around the vehicle
      first: 180                                 # direction of the first one in degrees, from the bow to starboard
      fairlead: {radius: 5.2, depth: 70}         # where the lines leave the hull
      anchor: {radius: 853.87}                   # on the seabed, measured from the same axis
      pieces: [{type: main, length: 902.2}]      # from the anchor to the hull
      types:
        main: {diameter: 0.09, mass: 77.7066, stiffness: 384.243e+6}

The numbers of a type can also come from its material and its nominal diameter, for a first design:

      types:
        chain: {material: chain, nominal: 0.084}         # chain, studlink_chain, wire, polyester, nylon or hmpe

Every line can also have its own place:

      lines:
        - {from: [30, 10, 18], anchor: [600, 200], pieces: [{type: chain, length: 90}, {type: rope, length: 550}]}

or the lines come from a file of MoorDyn (version 1 and 2):  mooring: {file: my_platform_MoorDyn.dat}.

One piece can have the length auto. It is then found so that the line has the tension of the entry pretension in calm water.
A line breaks when its tension is larger than the entry strength of its weakest piece, or at a chosen time: breaks: [{line: 2, at: 300}].
An anchor can have slipped towards the vehicle since the lines were laid: slipped: [{line: 1, by: 12}], in m.

Not included: bending, torsion, the swinging of a line by its own vortices, and the water motion of the waves at the line.
"""
from math import asinh, atan2, cos, hypot, log, pi, radians, sin, sqrt
from pathlib import Path

import numpy as np

from .entries import check, number
from .frames import cross, rotation_from_euler

TYPE = {  # one kind of chain, wire or rope
    'diameter': None,       # m, of a cylinder with the same volume as the line. It sets the buoyancy, the drag and the added mass
    'mass': None,           # kg/m in air
    'stiffness': None,      # N, the tension that would stretch the line to twice its length
    'weight': None,         # N/m in water. Without this entry it follows from the mass and the diameter
    'width': None,          # m, diameter for the drag where it differs from the one of the volume
    'drag': 1.6,            # across the line. This and the next three: the OC3-Hywind file for MoorDyn in the tests of OpenFAST
    'friction': 0.1,        # along the line, per surface
    'added_mass': 1.0,      # across the line, per volume
    'added_mass_along': 0.0,
    'damping': 0.0,         # N s, inner damping. A negative value is a part of the critical damping of one part of the line, as in MoorDyn
    'strength': None}       # N, tension that breaks the line
ENTRIES = ('model', 'lines', 'first', 'fairlead', 'anchor', 'pieces', 'types', 'file', 'parts', 'pretension', 'depth', 'breaks', 'slipped', 'seabed_friction', 'yaw_stiffness')
# Lines by material and nominal diameter d in m, for a first design: mass / d^2, stiffness and strength as polynomials in d (d, d^2, d^3), diameter of the
# volume / d or density, drag across and along (as in DNV-OS-E301, for the diameter of the volume), added mass across and along (Bureau Veritas NR 493).
# These are the default numbers of the open-source program MoorPy of NREL (BSD 3-Clause License). The stiffness of ropes is that of slow loads
MATERIALS = {
    'chain': (20.0e3, (0.0, 85.6e9, -3.93e7), (9.11e2, 1.21e9, -2.19e9), 1.80, None, 1.333, 0.639, 1.0, 0.5),
    'studlink_chain': (21.9e3, (0.0, 88.0e9, 0.0), (9.11e2, 1.21e9, -2.19e9), 1.89, None, 1.376, 0.741, 1.0, 0.5),
    'wire': (5293.0, (0.0, 97.1e9, 0.0), (0.0, 1022.0e6, 0.0), 1.18, None, 1.021, 0.0, 1.0, 0.0),
    'polyester': (679.0, (0.0, 14.0 * 308.0e6, 0.0), (0.0, 308.0e6, 0.0), None, 1380.0, 2.021, 0.0, 1.1, 0.15),
    'nylon': (585.0, (0.0, 5.0 * 207.0e6, 5.0 * 230.0e6), (0.0, 207.0e6, 230.0e6), None, 1140.0, 1.979, 0.0, 1.1, 0.15),
    'hmpe': (496.0, (0.0, 56.0 * 580.0e6, 56.0 * 651.0e6), (0.0, 580.0e6, 651.0e6), None, 975.0, 1.988, 0.0, 1.1, 0.15)}
LOOKS = ('chain', 'stud_chain', 'rope', 'pipe')
SEABED = 3.0e6, 3.0e5       # stiffness in Pa/m and damping in Pa s/m of the ground, the defaults of MoorDyn


def material(name, d):
    """Entries of a line type for a material and its nominal diameter in m: the bar of a chain, or the rope."""
    mass, EA, strength, wide, density, drag, along, ca, ca_along = MATERIALS[name]
    mass *= d * d
    poly = lambda c: c[0] * d + c[1] * d ** 2 + c[2] * d ** 3
    # The drag along the line counts for the diameter in DNV-OS-E301, here and in MoorDyn for the surface pi d
    return {'diameter': wide * d if wide else sqrt(4.0 * mass / (pi * density)), 'mass': mass, 'stiffness': poly(EA), 'strength': poly(strength), 'drag': drag,
            'friction': along / pi, 'added_mass': ca, 'added_mass_along': ca_along, 'damping': -0.8, 'look': {'chain': 'chain', 'studlink_chain': 'stud_chain'}.get(name, 'rope'), 'nominal': d}


# ---------------------------------------------------------------- the line at rest

def excursion(H, V, pieces, ground=True):
    """Horizontal and vertical distance between the ends of a line with the tension H across and V down at its upper end,
    and how both change with H and V. pieces: (length, weight in water per m, stiffness) from the upper end to the anchor.

    ground: the anchor and the lower part of the line lie on a level seabed. False for a line that hangs free down to its anchor."""
    x = z = a = b = c = 0.0
    top, H = V, max(H, 1e-9 * abs(V))  # a line that hangs exactly upright
    for L, w, EA in pieces:
        x += H * L / EA
        a += L / EA
        if ground and top <= 0.0:  # all of this piece lies on the ground
            x += L
            continue
        low = top - w * L
        hang = L
        if ground and low < 0.0:
            low, hang = 0.0, top / w
            x += L - hang
        T1, T0 = hypot(H, top), hypot(H, low)
        if abs(w) * L > 1e-9 * T1:
            # asinh(top / H) - asinh(low / H) and T1 - T0, written so that no digits are lost when the weight is small against the tension
            g = asinh(w * hang * (top + low) / (top * T0 + low * T1) if low * top > 0.0 else (top * T0 - low * T1) / (H * H)) / w
            x += H * g
            z += hang * (top + low) / (T1 + T0)
            p, q = (top / T1 - low / T0) / w, H * (1.0 / T1 - 1.0 / T0) / w
        else:  # a line without weight is straight
            g = L / T1
            x += H * g
            z += top * g
            p, q = L * H * H / T1 ** 3, -L * H * top / T1 ** 3
        a += g - p
        b += q
        c += p
        for_v = 0.5 * hang * (top + low) / EA
        z += for_v
        c += hang / EA
        top = low if low > 0.0 or not ground else 0.0
    return x, z, a, b, c


def upright(z, pieces):
    """Tension at the lower end of a taut line that stands upright, negative if it would be slack there, and its stretch in m for 1 N."""
    give, below, sag = sum(L / EA for L, _, EA in pieces), sum(L * w for L, w, _ in pieces), 0.0
    for L, w, EA in pieces:
        below -= w * L
        sag += (below + 0.5 * w * L) * L / EA
    return (z - sum(p[0] for p in pieces) - sag) / give, give


def straight_down(z, pieces):
    """Weight in N of the part of a line that hangs from its upper end straight down to the ground z m below, and the stretch in m of this part."""
    parts, left = [], z
    for L, w, EA in pieces:
        parts.append((min(L, left), w, EA))
        left -= parts[-1][0]
        if left <= 0.0:
            break
    V = below = sum(L * w for L, w, _ in parts)
    sag = 0.0
    for L, w, EA in parts:
        below -= w * L
        sag += (below + 0.5 * w * L) * L / EA
    return V, sag


def at_rest(x, z, pieces, ground=True, guess=None):
    """Tension across and down at the upper end of a line whose ends are x apart and whose upper end is z above the lower one,
    and the 2 x 2 matrix of its stiffness there. Newton's method on the equations of the catenary."""
    total, weight = sum(p[0] for p in pieces), sum(p[0] * p[1] for p in pieces)
    if ground and x < total:
        V, sag = straight_down(z, pieces)
        if x <= total + sag - z + 1e-6 * total:  # the line hangs straight down and the rest lies in a heap
            return 1e-6 * max(V, 1.0), V, np.zeros((2, 2))
    if x < 1e-3 * z:  # a tendon that stands almost upright
        low, give = upright(z, pieces)
        if low > 0.0:
            turn, T = 0.0, low
            for L, w, _ in pieces[::-1]:
                turn += log((T + w * L) / T) / w if abs(w) * L > 1e-9 * T else L / T
                T += w * L
            return x / (give + turn), low + weight, np.array([[1.0 / (give + turn), 0.0], [0.0, 1.0 / give]])
    x = max(x, (1e-6 if ground else 1e-4) * total)
    if guess is None:
        w = max(weight / total, 1e-9)
        s = hypot(x, z)
        k = 0.2 if s >= total else sqrt(max(3.0 * ((total * total - z * z) / (x * x) - 1.0), 0.04))
        H, V = 0.5 * w * x / k, 0.5 * w * (z / np.tanh(k) + total)
        if ground and s < total:  # the catenary without stretch that begins on the seabed: its hanging part is sqrt(z^2 + 2 z H / w)
            low, high = 1e-6 * w * z, 1e3 * w * total
            for _ in range(60):
                h = sqrt(low * high)
                hang = sqrt(z * z + 2.0 * z * h / w)
                low, high = (h, high) if total - hang + h / w * asinh(w * hang / h) < x else (low, h)
            if hang < total:
                H, V = h, w * hang
        if s > total:  # stretched: the tension of a straight rod
            T = (s / total - 1.0) / sum(p[0] / p[2] for p in pieces) * total
            H, V = H + T * x / s, V + T * z / s
    else:
        H, V = guess
    H = max(H, 1e-9 * max(weight, 1.0))
    fx, fz, a, b, c = excursion(H, V, pieces, ground)
    for _ in range(200):
        ex, ez = x - fx, z - fz
        if abs(ex) + abs(ez) < 1e-10 * total:
            break
        det = a * c - b * b
        if det <= 1e-13 * a * c:  # numbers of very different size
            a, c = 1.000001 * a + 1e-300, 1.000001 * c + 1e-300
            det = a * c - b * b
        dH, dV = (c * ex - b * ez) / det, (a * ez - b * ex) / det
        if H + dH <= 0.0:  # H stays above zero, and V takes the best value for that
            dH = -0.9 * H
            dV = (ez - b * dH) / c
        part = 1.0
        if ground and V + part * dV <= 0.0:
            part = 0.9 * V / -dV
        # The two distances are the slopes of a convex function of H and V, so a step in this way is good as long as it does not go far past the
        # lowest point: then the slope along the step has changed its sign.
        slope = ex * dH + ez * dV
        for _ in range(60):
            h, v = H + part * dH, V + part * dV
            fx, fz, a, b, c = excursion(h, v, pieces, ground)
            if (x - fx) * dH + (z - fz) * dV > -0.5 * slope:
                break
            part *= 0.5
        H, V = h, v
    if abs(ex) + abs(ez) > 1e-4 * total:  # at the edge between slack and tight the last digits can take very long
        raise ArithmeticError(f'no shape found for a mooring line of {total:g} m between points {x:g} m apart and {z:g} m in height')
    det = max(a * c - b * b, 1e-13 * a * c)
    return H, V, np.array([[c, -b], [-b, a]]) / det


def shape(H, V, pieces, ground, arc):
    """Points of the line at rest: distance from the upper end across and down, for the unstretched lengths arc from the upper end."""
    out = []
    for s in arc:
        left, cut = s, []
        for L, w, EA in pieces:
            if left <= 0.0:
                break
            cut.append((min(L, left), w, EA))
            left -= L
        x, z = excursion(H, V, cut, ground)[:2] if cut else (0.0, 0.0)
        out.append((x, z))
    return np.array(out)


# ---------------------------------------------------------------- one line

class Line:
    """A line of one or more pieces. at: where it leaves the vehicle, body axes. anchor: north, east, down. pieces from the anchor up."""

    def __init__(self, name, at, anchor, pieces, ground=True):
        self.name, self.at, self.anchor, self.pieces, self.ground = name, np.asarray(at, float), np.asarray(anchor, float), pieces, ground
        self.length = sum(p['length'] for p in pieces)
        self.static = [(p['length'], p['weight'], p['stiffness']) for p in pieces[::-1]]
        strong = [p['strength'] for p in pieces if p['strength'] is not None]
        self.strength = min(strong) if strong else None
        self.broken = None
        self.guess = None

    def hold(self, p):
        """Pull on the vehicle at p (north, east, down) and the tension at the anchor, for a line at rest."""
        d = self.anchor - p
        x, z = hypot(d[0], d[1]), d[2]
        try:
            H, V, _ = at_rest(x, z, self.static, self.ground, self.guess)
        except (ArithmeticError, OverflowError, ZeroDivisionError):
            H, V, _ = at_rest(x, z, self.static, self.ground)
        self.guess = (H, V)
        low = V - sum(p[0] * p[1] for p in self.static)
        far = hypot(H, low if not self.ground or low > 0.0 else 0.0)
        return np.array([H * d[0] / x, H * d[1] / x, V]) if x > 1e-9 else np.array([0.0, 0.0, V]), far

    def points(self, p, count):
        """count + 1 points of the line at rest, from the anchor to p."""
        d = self.anchor - p
        x = hypot(d[0], d[1])
        H, V, _ = at_rest(x, d[2], self.static, self.ground)
        s = shape(H, V, self.static, self.ground, np.linspace(0.0, self.length, count + 1))
        e = d[:2] / x if x > 1e-9 else np.array([1.0, 0.0])
        return (p + np.column_stack([s[:, :1] * e, s[:, 1]]))[::-1]


class Chains:
    """The points of all lines of one mooring together. Arrays have one row for every line. Point 0 is the anchor."""

    def __init__(self, lines, parts, rho, g, friction=0.0):
        self.lines, self.n, self.rho, self.g, self.friction = lines, parts, rho, g, friction
        m, n = len(lines), parts
        keys = ('stiffness', 'mass', 'weight', 'volume', 'width', 'drag', 'friction', 'added_mass', 'added_mass_along', 'damping')
        self.l0, self.p = np.zeros((m, n)), {k: np.zeros((m, n)) for k in keys}
        for i, line in enumerate(lines):
            share = self._share([q['length'] for q in line.pieces], n)
            k = 0
            for q, count in zip(line.pieces, share):
                part = slice(k, k + count)
                self.l0[i, part] = q['length'] / count
                for key in keys:
                    self.p[key][i, part] = q[key]
                if q['damping'] < 0.0:  # part of the critical damping of one part of the line between its two halves of mass
                    self.p['damping'][i, part] = -q['damping'] * q['length'] / count * sqrt(q['stiffness'] * q['mass'])
                k += count
        self.x = np.zeros((m, n + 1, 3))
        self.v = np.zeros_like(self.x)
        self.tension = np.zeros((m, n))
        # Rows and columns of the 3 x 3 blocks of the points between the ends in the matrix of a line
        i = np.arange(n - 1)
        self.diagonal = (3 * i[:, None, None] + np.arange(3)[None, :, None], 3 * i[:, None, None] + np.arange(3)[None, None, :])
        j = i[:-1]
        self.beside = (3 * j[:, None, None] + np.arange(3)[None, :, None], 3 * (j[:, None, None] + 1) + np.arange(3)[None, None, :])

    @staticmethod
    def _share(lengths, n):
        """How many of the n parts every piece gets, at least one."""
        if len(lengths) > n:
            raise ValueError(f'a mooring line of {len(lengths)} pieces needs at least as many parts')
        count = [max(1, int(n * x / sum(lengths))) for x in lengths]
        while sum(count) > n:
            count[int(np.argmax(count))] -= 1
        while sum(count) < n:
            count[int(np.argmax([x / c for x, c in zip(lengths, count)]))] += 1
        return count

    def start(self, ends):
        """The shape at rest, so that the simulation begins without a jerk."""
        for i, (line, p) in enumerate(zip(self.lines, ends)):
            d = line.anchor - p
            x = hypot(d[0], d[1])
            H, V, _ = at_rest(x, d[2], line.static, line.ground)
            s = np.concatenate([[0.0], np.cumsum(self.l0[i][::-1])])
            q = shape(H, V, line.static, line.ground, s)
            e = d[:2] / x if x > 1e-9 else np.array([1.0, 0.0])
            self.x[i] = (p + np.column_stack([q[:, :1] * e, q[:, 1]]))[::-1]
            self.x[i, 0], self.x[i, -1] = line.anchor, p
        self.v[:] = 0.0
        self.tension = np.maximum(self._stretch(self.x)[1], 0.0)

    def _stretch(self, x):
        r = np.diff(x, axis=1)
        long = np.sqrt(np.einsum('mni,mni->mn', r, r))
        return r / long[..., None], self.p['stiffness'] * (long / self.l0 - 1.0), long

    def step(self, dt, ends, speeds, current=None, ground=None):
        """Move the points by one time step. ends, speeds: places and velocities of the upper ends after the step.
        current: function of the depths for the velocity of the water. ground: function of north and east for the depth of the seabed.
        Returns the forces on the vehicle at the upper ends and the tensions there and at the anchors."""
        x, v, p, l0, n = self.x, self.v, self.p, self.l0, self.n
        eye = np.eye(3)
        e, stretch, long = self._stretch(x)
        tight = stretch > 0.0
        T = np.where(tight, stretch, 0.0)
        P = e[..., :, None] * e[..., None, :]
        across = eye - P
        # stiffness of every part against a motion of its ends: along the part the elastic one, across the part the one of the tension
        K = (np.where(tight, p['stiffness'] / l0, 0.0))[..., None, None] * P + (T / long)[..., None, None] * across
        D = (np.where(tight, p['damping'] / l0, 0.0))[..., None, None] * P
        middle = 0.5 * (v[:, 1:] + v[:, :-1])
        water = current(0.5 * (x[:, 1:, 2] + x[:, :-1, 2])) if current is not None else np.zeros_like(middle)
        rel = water - middle
        along = np.einsum('mni,mni->mn', rel, e)
        side = np.sqrt(np.maximum(np.einsum('mni,mni->mn', rel, rel) - along ** 2, 0.0))
        half = 0.5 * self.rho * l0 * p['width']
        C = (half * p['drag'] * side)[..., None, None] * across + (half * pi * p['friction'] * np.abs(along))[..., None, None] * P
        moved = self.rho * p['volume'] * l0
        M = (p['mass'] * l0 + moved * p['added_mass_along'])[..., None, None] * eye + (moved * (p['added_mass'] - p['added_mass_along']))[..., None, None] * across
        load = np.einsum('mnij,mnj->mni', C, water)
        load[..., 2] += p['weight'] * l0

        def to_points(q):
            out = np.zeros((q.shape[0], n + 1, *q.shape[2:]))
            out[:, :-1] += 0.5 * q
            out[:, 1:] += 0.5 * q
            return out
        Mp, Cp, F = to_points(M), to_points(C), to_points(load)
        pull = T[..., None] * e
        F[:, :-1] += pull
        F[:, 1:] -= pull
        S = np.zeros_like(Mp)
        if ground is not None:  # the seabed pushes like a spring with a damper on the parts that lie on it
            deep = x[..., 2] - ground(x[..., 0], x[..., 1])
            foot = to_points(p['width'] * l0)
            on = deep > 0.0
            k, c = np.where(on, SEABED[0] * foot, 0.0), np.where(on, SEABED[1] * foot, 0.0)
            F[..., 2] -= k * deep
            S[..., 2, 2] += k
            Cp[..., 2, 2] += c
            if self.friction > 0.0:
                slide = np.hypot(v[..., 0], v[..., 1])
                f = self.friction * k * np.maximum(deep, 0.0) / np.maximum(slide, 0.01)
                Cp[..., 0, 0] += f
                Cp[..., 1, 1] += f
        # Implicit step: (M + dt C + dt^2 K) v_new = M v + dt F(x)
        G = dt * D + dt * dt * K
        A = Mp + dt * Cp + dt * dt * S
        A[:, :-1] += G
        A[:, 1:] += G
        b = np.einsum('mnij,mnj->mni', Mp, v) + dt * F
        speeds = (np.asarray(ends) - x[:, -1]) / dt  # so that the upper end arrives exactly
        inner = b[:, 1:-1].copy()
        inner[:, -1] += np.einsum('mij,mj->mi', G[:, -1], speeds)
        m = len(self.lines)
        big = np.zeros((m, 3 * (n - 1), 3 * (n - 1)))
        big[:, self.diagonal[0], self.diagonal[1]] = A[:, 1:-1]
        big[:, self.beside[0], self.beside[1]] = -G[:, 1:-1]
        big[:, self.beside[1].transpose(0, 2, 1), self.beside[0].transpose(0, 2, 1)] = -G[:, 1:-1]
        new = np.linalg.solve(big, inner.reshape(m, -1, 1)).reshape(m, n - 1, 3)
        v[:, 1:-1], v[:, -1] = new, speeds
        x[:, 1:] += dt * v[:, 1:]
        x[:, -1] = ends
        e, stretch, long = self._stretch(x)
        rate = np.einsum('mni,mni->mn', np.diff(v, axis=1), e)
        self.tension = T = np.where(stretch > 0.0, np.maximum(stretch + p['damping'] / l0 * rate, 0.0), 0.0)
        rest = to_points(load) - np.einsum('mnij,mnj->mni', to_points(C), v)
        up = -T[:, -1:] * e[:, -1] + rest[:, -1]
        return up, np.linalg.norm(up, axis=1), T[:, 0]


# ---------------------------------------------------------------- all lines of a vehicle

class Mooring:
    """The lines of one vehicle. update() after every time step gives the vehicle their pull for the next one."""

    def __init__(self, cfg, simulator, start=None, heading=None):
        check(cfg, ENTRIES, 'the entry mooring')
        cfg = dict(cfg)
        self.sim, self.cfg = simulator, cfg
        v, sea = simulator.vehicle, simulator.ocean
        self.rho, self.g = sea.rho, v.g
        self.place = np.array(simulator.position if start is None else start, float)
        self.place[2] = 0.0
        yaw = simulator.euler[2] if heading is None else heading
        self.turn = np.array([[cos(yaw), -sin(yaw), 0.0], [sin(yaw), cos(yaw), 0.0], [0.0, 0.0, 1.0]])
        if cfg.get('file'):
            cfg = self.cfg = {**read_moordyn(cfg['file']), **{k: q for k, q in cfg.items() if k != 'file'}}
        self.model = cfg.get('model', 'dynamic')
        if self.model not in ('static', 'dynamic'):
            raise ValueError(f"mooring: model must be static or dynamic, not {self.model!r}")
        self.yaw_stiffness, self.heading = number(cfg.get('yaw_stiffness', 0.0), 'yaw_stiffness', 'mooring'), yaw
        types = {n: self._type(n, t) for n, t in (cfg.get('types') or {}).items()}
        self.lines = [self._line(k, q, types) for k, q in enumerate(self._places(cfg))]
        if not self.lines:
            raise ValueError('mooring: there are no lines')
        self.parts = int(cfg.get('parts', 20))
        for q in self.lines:
            q.design = q.anchor.copy()  # its place in the drawing
        for b in cfg.get('slipped') or ():
            check(b, ('line', 'by'), 'an entry of slipped', ('line', 'by'))
            line = self.lines[self._number(b['line'])]
            way = (self.place + self.turn @ line.at - line.anchor)[:2]
            far = hypot(*way)
            if not 0.0 <= number(b['by'], 'by', 'slipped') < far:
                raise ValueError(f"mooring: an anchor can slip by 0 to {far:.0f} m, not {b['by']}")
            line.anchor[:2] += b['by'] / far * way
            if line.ground:
                line.anchor[2] = float(sea.depth_at(line.anchor[0], line.anchor[1]))
        self.breaks = []
        for b in cfg.get('breaks') or ():
            check(b, ('line', 'at'), 'an entry of breaks', ('line', 'at'))
            self.breaks.append((self._number(b['line']), number(b['at'], 'at', 'breaks')))
        if self.parts < 2:
            raise ValueError('mooring: parts must be 2 or more')
        self.reset()

    # what the entry says

    def _number(self, k):
        if not isinstance(k, int) or not 1 <= k <= len(self.lines):
            raise ValueError(f'mooring: there is no line {k}, the first is 1 and the last {len(self.lines)}')
        return k - 1

    def _type(self, name, t):
        what = f"the line type '{name}'"
        if isinstance(t, dict) and t.get('material') is not None:
            if t['material'] not in MATERIALS:
                raise ValueError(f"{what}: material must be one of {', '.join(MATERIALS)}, not {t['material']!r}")
            d = number(t.get('nominal'), 'nominal', what)
            if not 0.0 < d < 1.0:
                raise ValueError(f'{what}: nominal is the diameter in m, for example 0.084')
            t = {**material(t['material'], d), **{k: q for k, q in t.items() if k != 'material'}}
        check(t, (*TYPE, 'look', 'nominal'), what, ('diameter', 'mass', 'stiffness'))
        look, nominal = t.get('look', 'rope'), t.get('nominal')
        if look not in LOOKS:
            raise ValueError(f"{what}: look must be one of {', '.join(LOOKS)}")
        t = {k: (None if t.get(k, d) is None else number(t.get(k, d), k, what)) for k, d in TYPE.items()}
        t['volume'] = 0.25 * pi * t['diameter'] ** 2
        if t['weight'] is None:
            t['weight'] = (t['mass'] - self.rho * t['volume']) * self.g
        else:
            t['volume'] = max(t['mass'] - t['weight'] / self.g, 0.0) / self.rho  # the two entries give the water in the place of the line
        if t['width'] is None:
            t['width'] = t['diameter']
        if min(t['mass'], t['stiffness'], t['diameter']) <= 0.0:
            raise ValueError(f'{what}: diameter, mass and stiffness must be above zero')
        return {**t, 'look': look, 'nominal': nominal or t['diameter'] / (1.8 if 'chain' in look else 1.0)}

    def _places(self, cfg):
        """One dictionary for every line: from, anchor and pieces."""
        lines, common = cfg.get('lines', 3), {k: cfg.get(k) for k in ('pieces', 'pretension')}
        if isinstance(lines, (list, tuple)):
            return [{**common, **q} for q in lines]
        fair, anchor = dict(cfg.get('fairlead') or {}), dict(cfg.get('anchor') or {})
        check(fair, ('radius', 'depth'), 'the entry fairlead', ('radius', 'depth'))
        check(anchor, ('radius', 'depth'), 'the entry anchor', ('radius',))
        out = []
        for k in range(int(lines)):
            a = radians(cfg.get('first', 0.0)) + 2.0 * pi * k / int(lines)
            c, s = cos(a), sin(a)
            out.append({**common, 'from': [fair['radius'] * c, fair['radius'] * s, fair['depth']],
                        'anchor': [anchor['radius'] * c, anchor['radius'] * s, *([anchor['depth']] if 'depth' in anchor else [])]})
        return out

    def _line(self, k, q, types):
        what = f'mooring line {k + 1}'
        check(q, ('from', 'anchor', 'pieces', 'pretension', 'name'), what, ('from', 'anchor', 'pieces'))
        if len(q['anchor']) not in (2, 3) or len(q['from']) != 3:
            raise ValueError(f'{what}: from needs three numbers (forward, starboard, down), anchor two or three')
        p = self.place + self.turn @ [q['anchor'][0], q['anchor'][1], 0.0]
        ground = float(self.sim.ocean.depth_at(p[0], p[1]))
        p[2] = number(q['anchor'][2], 'anchor', what) if len(q['anchor']) == 3 else ground
        if not np.isfinite(p[2]) or p[2] > 5e3:
            raise ValueError(f'{what}: the sea has no depth. Give the entry seabed_depth of the ocean, or the anchor three numbers')
        if p[2] > ground + 0.5:
            raise ValueError(f'{what}: the anchor at {p[2]:.0f} m is below the seabed at {ground:.0f} m. The lines are made for another depth: '
                             'change seabed_depth of the ocean, or anchor and pieces of the mooring')
        pieces = []
        for s in q['pieces']:
            check(s, ('type', 'length'), f'a piece of {what}', ('type', 'length'))
            if s['type'] not in types:
                raise ValueError(f"{what}: there is no line type '{s['type']}', only {sorted(types)}")
            pieces.append({**types[s['type']], 'type': s['type'], 'length': s['length']})
        free = [s for s in pieces if s['length'] == 'auto']
        upper = self.place + self.turn @ np.asarray(q['from'], float)
        lies = p[2] > ground - 0.5
        if free:
            if len(free) > 1 or q.get('pretension') is None:
                raise ValueError(f'{what}: one piece can have the length auto, and then pretension is needed')
            self._fit(free[0], pieces, p - upper, number(q['pretension'], 'pretension', what), lies, what)
        for s in pieces:
            s['length'] = number(s['length'], 'length', what)
            if s['length'] <= 0.0:
                raise ValueError(f'{what}: a length must be above zero')
        return Line(q.get('name') or f'line {k + 1}', q['from'], p, pieces, lies)

    def _fit(self, free, pieces, d, goal, ground, what):
        """Length of the piece auto so that the line has the tension goal at the vehicle."""
        x, z = hypot(d[0], d[1]), d[2]
        rest = sum(number(s['length'], 'length', what) for s in pieces if s is not free)

        def tension(length):
            free['length'] = length
            way = [(s['length'], s['weight'], s['stiffness']) for s in pieces[::-1]]
            if x < 1e-3 * z:
                return upright(z, way)[0] + sum(s[0] * s[1] for s in way)
            H, V, _ = at_rest(x, z, way, ground)
            return hypot(H, V)
        low, high = max(0.5 * hypot(x, z) - rest, 1e-3), x + z - rest + 1e-6
        while tension(low) < goal:
            low *= 0.5
            if low < 1e-3:
                raise ValueError(f'{what}: the pretension of {goal:g} N is not possible')
        if tension(high) > goal:
            raise ValueError(f'{what}: the line hangs with {tension(high):.0f} N by its own weight, more than the pretension of {goal:g} N')
        for _ in range(60):
            middle = 0.5 * (low + high)
            low, high = (middle, high) if tension(middle) > goal else (low, middle)
        free['length'] = 0.5 * (low + high)
        if x < 1e-3 * z and upright(z, [(s['length'], s['weight'], s['stiffness']) for s in pieces[::-1]])[0] <= 0.0:
            raise ValueError(f'{what}: the pretension of {goal:g} N does not carry the weight of the line')

    # in the simulation

    def reset(self):
        for line in self.lines:
            line.broken, line.guess = None, None
        self.chains = None
        if self.model == 'dynamic':
            self.chains = Chains(self.lines, self.parts, self.rho, self.g, number(self.cfg.get('seabed_friction', 0.0), 'seabed_friction', 'mooring'))
            self.chains.start([self._end(q)[0] for q in self.lines])
        self.tension = np.zeros((len(self.lines), 2))  # at the vehicle and at the anchor
        self.before = None
        self.update(first=True)

    def _end(self, line):
        sim = self.sim
        R = sim.R
        r = R @ line.at
        return sim.position + r, R @ (sim.nu[:3] + cross(sim.nu[3:], line.at)), r

    def _ground(self, north, east):
        sea = self.sim.ocean
        if sea.world is not None and sea.world.terrain is not None:
            return -sea.world.terrain(north, east)
        return np.full(np.shape(north), np.inf if sea.seabed_depth is None else sea.seabed_depth)

    def _current(self, depth):
        z = np.linspace(0.0, max(float(depth.max()), 1.0), 9)
        v = np.array([self.sim.ocean.current.velocity(k) for k in z])
        return np.stack([np.interp(depth, z, v[:, 0]), np.interp(depth, z, v[:, 1]), np.zeros_like(depth)], -1)

    def _forces(self, first):
        ends = [self._end(q) for q in self.lines]
        if self.model == 'static' or first:
            pull = []
            for k, (line, (p, _, _)) in enumerate(zip(self.lines, ends)):
                f, far = line.hold(p)
                pull.append(f)
                self.tension[k] = sqrt(f @ f), far
        else:
            pull, top, low = self.chains.step(self.sim.dt, [p for p, _, _ in ends], [s for _, s, _ in ends], self._current, self._ground)
            self.tension[:, 0], self.tension[:, 1] = top, low
        return pull, ends

    def update(self, first=False):
        """After a time step of the vehicle: the lines follow, and their pull acts during the next step."""
        sim = self.sim
        if not first:
            for k, at in self.breaks:
                if self.lines[k].broken is None and sim.t >= at:
                    self.lines[k].broken = sim.t
        pull, ends = self._forces(first)
        force = np.zeros(6)
        for k, (line, f, (_, _, r)) in enumerate(zip(self.lines, pull, ends)):
            if line.broken is None and line.strength is not None and self.tension[k, 0] > line.strength:
                line.broken = sim.t
            if line.broken is not None:
                self.tension[k] = 0.0
                continue
            force[:3] += f
            force[3:] += cross(r, f)
        if self.yaw_stiffness:
            yaw = sim.euler[2] - self.heading
            force[5] -= self.yaw_stiffness * atan2(sin(yaw), cos(yaw))
        # The pull holds for the time now, but it acts during the whole next step. Half a step ahead, from the last two values,
        # it stays exact to the second order. With the value of now a stiff line would feed energy to the vehicle.
        ahead = force if self.before is None else 1.5 * force - 0.5 * self.before
        self.before = force
        R = sim.R
        sim.pulls['mooring'] = np.concatenate([R.T @ ahead[:3], R.T @ ahead[3:]])
        self.load = force

    def points(self):
        """Points of all lines (lines, parts + 1, 3) from the anchor to the vehicle, nan for a broken line."""
        if self.chains is not None:
            out = self.chains.x.copy()
        else:
            out = np.array([q.points(self._end(q)[0], self.parts) for q in self.lines])
        for k, q in enumerate(self.lines):
            if q.broken is not None:
                out[k] = np.nan
        return out

    def curve(self, n=4):
        """A smooth curve through the points of all lines, with n parts between two of them. Sensors, contacts and the viewer use the same one."""
        p = self.points()
        q = np.concatenate([p[:, :1], p, p[:, -1:]], axis=1)
        a, b, c, d = q[:, :-3], q[:, 1:-2], q[:, 2:-1], q[:, 3:]
        t = (np.arange(n) / n)[:, None]
        x = 0.5 * (2.0 * b[:, :, None] + (c - a)[:, :, None] * t + (2.0 * a - 5.0 * b + 4.0 * c - d)[:, :, None] * t ** 2 + (3.0 * b - a - 3.0 * c + d)[:, :, None] * t ** 3)
        return np.concatenate([x.reshape(len(p), -1, 3), p[:, -1:]], axis=1)

    def widths(self, k):
        """Width in m of every part of line k, from the anchor to the vehicle."""
        line = self.lines[k]
        ends = np.cumsum([q['length'] for q in line.pieces])
        long = self.chains.l0[k] if self.chains is not None else np.full(self.parts, ends[-1] / self.parts)
        middle = np.cumsum(long) - 0.5 * long
        return np.array([q['width'] for q in line.pieces])[np.minimum(np.searchsorted(ends, middle), len(ends) - 1)]

    def pull(self, position, euler):
        """Force and moment of the lines at rest on the vehicle at another place, in north, east, down and about its origin."""
        R, out = rotation_from_euler(*euler), np.zeros(6)
        for line in self.lines:
            if line.broken is None:
                r = R @ line.at
                f, _ = line.hold(position + r)
                out[:3] += f
                out[3:] += cross(r, f)
        turned = euler[2] - self.heading
        out[5] -= self.yaw_stiffness * atan2(sin(turned), cos(turned))
        return out

    def stiffness(self, step=0.1):
        """The 6 x 6 matrix of the lines at rest for small motions of the vehicle, in north, east, down and roll, pitch, yaw about its origin."""
        K, position, euler = np.zeros((6, 6)), self.sim.position, np.array(self.sim.euler)
        for j in range(6):
            d = np.zeros(6)
            d[j] = step if j < 3 else 0.01 * step
            K[:, j] = (self.pull(position - d[:3], euler - d[3:]) - self.pull(position + d[:3], euler + d[3:])) / (2.0 * d[j])
        return K


# ---------------------------------------------------------------- files of MoorDyn

def _tables(path):
    """The rows of every section of a MoorDyn file, by the name of the section."""
    out, name = {}, None
    names = (('LINE TYPES', 'types'), ('LINE DICTIONARY', 'types'), ('ROD', 'rods'), ('BOD', 'bodies'), ('POINT', 'points'), ('CONNECTION', 'points'), ('NODE PROP', 'points'),
             ('LINE PROP', 'lines'), ('LINES', 'lines'), ('OPTIONS', 'options'), ('OUTPUT', 'outputs'), ('FAILURE', 'failure'), ('CONTROL', 'control'), ('EXTERNAL', 'external'))
    for text in Path(path).read_text(encoding='utf-8', errors='replace').splitlines():
        text = text.split('#')[0].rstrip() if not text.lstrip().startswith('#') else ''
        if not text.strip():
            continue
        if text.lstrip().startswith('---'):
            title = text.upper()
            name = next((n for key, n in names if key in title), None)
            if name:
                out[name] = []
        elif name:
            out[name].append(text.split())
    return out


def read_moordyn(path):
    """The entry mooring from an input file of MoorDyn, version 1 or 2: fixed points, points on the vessel, and free points that join
    two pieces of the same line. The axes of MoorDyn are x forward, y to port and z up, here y is to starboard and z down."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f'no MoorDyn file {path}')
    t = _tables(path)
    for name in ('types', 'points', 'lines'):
        if not t.get(name):
            raise ValueError(f'{path.name}: the section {name.upper()} of a MoorDyn file is missing')
    for name in ('rods', 'bodies'):
        if len(t.get(name, [])) > 2:
            raise ValueError(f'{path.name}: rods and bodies of MoorDyn are not supported')

    def num(x):
        try:
            return float(x.split('|')[0])
        except ValueError:
            raise ValueError(f'{path.name}: {x!r} is not a number. Files with curves for the stiffness are not supported') from None
    head, types = [h.lower() for h in t['types'][0]], {}
    bending = 'ei' in head or len(head) == 10
    for row in t['types'][2:]:
        d, m, EA, BA, *rest = [num(x) for x in row[1:]]
        cd, ca, cd_along, ca_along = rest[1:5] if bending else (rest[2], rest[0], rest[3], rest[1])  # version 1: Can Cat Cdn Cdt
        types[row[0]] = {'diameter': d, 'mass': m, 'stiffness': EA, 'damping': BA, 'drag': cd, 'added_mass': ca, 'friction': cd_along, 'added_mass_along': ca_along}
    points = {}
    for row in t['points'][2:]:
        kind = row[1].lower()
        kind = 'fixed' if kind in ('fixed', 'fix', 'anchor') else 'vessel' if kind in ('vessel', 'coupled', 'ves', 'fairlead') else 'free' if kind in ('free', 'connect', 'point', 'con') else kind
        if kind not in ('fixed', 'vessel', 'free'):
            raise ValueError(f'{path.name}: the point {row[0]} has the attachment {row[1]}, supported are Fixed, Vessel (Coupled) and Free (Connect)')
        x, y, z = (num(q) for q in row[2:5])
        points[row[0]] = kind, [x, -y, -z], [num(q) for q in row[5:7]]
    numbers = all(q[2] not in types for q in t['lines'][2:])
    pieces, version1 = [], not numbers and t['lines'][2][1] in types and not bending
    for row in t['lines'][2:]:
        if version1:  # line, type, length, parts, anchor, fairlead
            kind, length, count, a, b = row[1:6]
        else:
            kind, a, b, length, count = row[1:6]
        if kind not in types:
            raise ValueError(f'{path.name}: the line {row[0]} has the unknown type {kind}')
        for q in (a, b):
            if q not in points:
                raise ValueError(f'{path.name}: the line {row[0]} ends at the point {q}, which is not in the file')
        pieces.append({'ends': [a, b], 'type': kind, 'length': num(length), 'parts': int(num(count))})
    lines, used = [], set()
    for k, first in enumerate(pieces):
        ends = [points[q][0] for q in first['ends']]
        if k in used or 'fixed' not in ends:
            continue
        way, at, parts = [], first['ends'][ends.index('fixed')], 0
        anchor, piece, i = points[at][1], first, k
        while True:
            used.add(i)
            way.append({'type': piece['type'], 'length': piece['length']})
            parts += piece['parts']
            at = piece['ends'][1 - piece['ends'].index(at)]
            if points[at][0] != 'free':
                break
            if any(points[at][2]):
                raise ValueError(f'{path.name}: the free point {at} has a mass or a volume. Weights and floats at a line are not supported')
            follow = [j for j, q in enumerate(pieces) if j not in used and at in q['ends']]
            if len(follow) != 1:
                raise ValueError(f'{path.name}: at the free point {at} more than two lines meet. A line that branches is not supported')
            i, piece = follow[0], pieces[follow[0]]
        if points[at][0] != 'vessel':
            raise ValueError(f'{path.name}: the line {k + 1} does not lead to the vessel')
        lines.append({'from': points[at][1], 'anchor': anchor, 'pieces': way, 'parts': parts})
    if len(used) < len(pieces):
        raise ValueError(f'{path.name}: {len(pieces) - len(used)} lines do not begin at a fixed point')
    out = {'types': types, 'parts': max(q.pop('parts') for q in lines), 'lines': lines}
    for row in t.get('options', []):
        if len(row) > 1 and row[1].lower() in ('frictioncoefficient', 'mu_kt'):
            out['seabed_friction'] = num(row[0])
    return out


def write_moordyn(mooring, path, title='Mooring system written by OceanTwin'):
    """The lines as an input file of MoorDyn version 2, for example to repeat a run with OpenFAST. Pieces are joined by free points."""
    x0, turn = mooring.place, mooring.turn
    named = {}
    for line in mooring.lines:
        for q in line.pieces:
            named.setdefault(q['type'], q)
    row = lambda *x: '  '.join(f'{v:>14.8g}' if isinstance(v, float) else f'{v:>12}' for v in x)
    out = ['--------------------- MoorDyn Input File ------------------------------------', title, 'FALSE    Echo      - echo the input file data (flag)',
           '----------------------- LINE TYPES ------------------------------------------',
           row('TypeName', 'Diam', 'MassDen', 'EA', 'BA/-zeta', 'EI', 'Cd', 'Ca', 'CdAx', 'CaAx'), row('(-)', '(m)', '(kg/m)', '(N)', '(N-s/-)', '(-)', '(-)', '(-)', '(-)', '(-)')]
    for name, q in named.items():
        d = sqrt(4.0 * q['volume'] / pi)  # MoorDyn takes the buoyancy from the diameter
        wide = q['width'] / d if d > 0.0 else 1.0
        out.append(row(name.replace(' ', '_'), d, q['mass'], q['stiffness'], q['damping'], 0.0, q['drag'] * wide, q['added_mass'], q['friction'] * wide, q['added_mass_along']))
    points, lines = [], []

    def point(kind, p):
        points.append(row(len(points) + 1, kind, float(p[0]), -float(p[1]), -float(p[2]), 0.0, 0.0, 0.0, 0.0))
        return len(points)
    for line in mooring.lines:
        rest = line.points(mooring._end(line)[0], 200)
        way = np.linspace(0.0, line.length, 201)
        below, done = point('Fixed', turn.T @ (line.anchor - x0)), 0.0
        share = Chains._share([q['length'] for q in line.pieces], mooring.parts)
        for k, (q, count) in enumerate(zip(line.pieces, share)):
            done += q['length']
            last = k == len(line.pieces) - 1
            p = line.at if last else turn.T @ (np.array([np.interp(done, way, c) for c in rest.T]) - x0)
            above = point('Vessel' if last else 'Free', p)
            lines.append(row(len(lines) + 1, q['type'].replace(' ', '_'), below, above, float(q['length']), count, '-'))
            below = above
    out += ['---------------------- POINTS --------------------------------', row('ID', 'Attachment', 'X', 'Y', 'Z', 'M', 'V', 'CdA', 'CA'),
            row('(-)', '(-)', '(m)', '(m)', '(m)', '(kg)', '(m^3)', '(m^2)', '(-)'), *points,
            '---------------------- LINES --------------------------------------', row('ID', 'LineType', 'AttachA', 'AttachB', 'UnstrLen', 'NumSegs', 'LineOutputs'),
            row('(-)', '(-)', '(-)', '(-)', '(m)', '(-)', '(-)'), *lines,
            '---------------------- OPTIONS ---------------------------------------', '0.001    dtM', f'{SEABED[0]:g}    kBot', f'{SEABED[1]:g}    cBot',
            f'{max(q.anchor[2] for q in mooring.lines):.3f}    WtrDpth', f'{mooring.g:g}    g', f'{mooring.rho:g}    rho', f"{mooring.cfg.get('seabed_friction', 0.0):g}    FrictionCoefficient",
            '1.0      dtIC', '60.0     TmaxIC', '4.0      CdScaleIC', '0.001    threshIC',
            '------------------------ OUTPUTS --------------------------------------------', *(f'FairTen{k + 1}' for k in range(len(lines))), 'END',
            '------------------------- need this line --------------------------------------']
    Path(path).write_text('\n'.join(out) + '\n', encoding='utf-8', newline='\n')
    return path


__all__ = ['Mooring', 'Line', 'Chains', 'at_rest', 'excursion', 'shape', 'read_moordyn', 'write_moordyn']
