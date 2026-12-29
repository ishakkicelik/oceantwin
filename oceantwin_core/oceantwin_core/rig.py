"""Shapes of a platform for Gazebo and RViz: its columns and deck, the turbine with its blades, and the mooring lines.

fixed(vehicle)      parts that never move against the platform, as the parts of a structure
nacelle(turbine)    parts of the nacelle and the hub, x along the shaft into the wind, y to the side, z up, from the hub
blade(turbine)      triangles of one blade by material: x out along the blade, y the way of its front edge, z down the wind
moving(sim)         place and attitude of nacelle, blades and pieces of the lines at this moment

The viewer draws the same shapes in offshore.js. The thickness of the blades is assumed, the forces on them come from the table of the turbine.
"""
from math import cos, pi, radians, sin

import numpy as np

from .frames import cross
from .view import _frame

THICK = np.array([[0.13, 1.0], [0.19, 0.42], [0.25, 0.35], [0.35, 0.30], [0.44, 0.25], [0.55, 0.21], [0.65, 0.18], [1.0, 0.18]])  # of the chord, over the radius


def fixed(vehicle):
    return _frame(vehicle)['parts']


def nacelle(turbine):
    long, wide = turbine.box
    r, white, x = turbine._rotor['hub_radius'], 'steel_white', -1.5 - 0.5 * turbine.box[0]
    return [{'shape': 'box', 'center': [x, 0, 0], 'size': [long, wide, wide], 'yaw': 0.0, 'pitch': 0.0, 'material': white},
            {'shape': 'box', 'center': [x - 0.12 * long, 0, 0.5 * wide + 0.3], 'size': [0.45 * long, 0.62 * wide, 0.6], 'yaw': 0.0, 'pitch': 0.0, 'material': white},
            {'shape': 'tube', 'a': [-1.6, 0, 0], 'b': [2.2, 0, 0], 'radius': 1.12 * r, 'top': 0.8 * r, 'material': white},
            {'shape': 'tube', 'a': [2.2, 0, 0], 'b': [2.8, 0, 0], 'radius': 0.8 * r, 'top': 0.25 * r, 'material': white}]


def blade(turbine, along=40, around=22):
    """(n, 3, 3) corner points of the triangles of one blade."""
    rows, hub = np.array([[q[0], q[1], q[2], q[3]] for q in turbine.cfg['blade']], float), turbine._rotor['hub_radius']  # radius, twist, length, chord
    R = rows[-1, 0] + 0.5 * rows[-1, 2]
    r = np.linspace(hub, R, along + 1)
    chord, twist = np.interp(r, rows[:, 0], rows[:, 3]), np.radians(np.interp(r, rows[:, 0], rows[:, 1]))
    chord[-2:] *= [0.8, 0.25]
    h = np.interp(r / R, THICK[:, 0], THICK[:, 1])
    ring = np.clip((h - 0.42) / 0.58, 0.0, 1.0)[:, None]  # round at the root
    q = 2.0 * pi * np.arange(around) / around
    x = 0.5 - 0.5 * np.cos(q)
    wing = 5.0 * h[:, None] * (0.2969 * np.sqrt(x) - 0.126 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1015 * x ** 4) * np.sign(np.sin(q))
    y = (ring * 0.5 * np.sin(q) + (1.0 - ring) * wing) * chord[:, None]
    e = (0.25 + 0.25 * ring - x) * chord[:, None]
    c, s = np.cos(twist)[:, None], np.sin(twist)[:, None]
    p = np.stack([np.repeat(r[:, None], around, 1), c * e + s * y, -s * e + c * y], -1)
    a, b, d, f = p[:-1], np.roll(p, -1, 1)[:-1], np.roll(p, -1, 1)[1:], p[1:]
    t = np.concatenate([np.stack([a, b, d], 2).reshape(-1, 3, 3), np.stack([a, d, f], 2).reshape(-1, 3, 3)])
    out = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    middle = np.repeat(p.mean(1)[:-1], around, 0)
    if np.sum(out * (t.mean(1) - np.concatenate([middle, middle]))) < 0.0:
        t = t[:, ::-1]
    return t


def moving(sim, truth=None):
    """(name, place in north, east, down, 3 x 3 matrix of the axes) for every part that moves. truth: another place and attitude of the platform."""
    p, R = (sim.position, sim.R) if truth is None else truth
    out, t = [], getattr(sim.vehicle, 'turbine', None)
    if t is not None:
        side = np.array([-sin(t.yaw), cos(t.yaw), 0.0])
        up = cross(t.ahead, side)
        up = up if up[2] < 0.0 else -up
        hub = p + R @ t.hub
        out.append(('nacelle', hub, R @ np.column_stack([t.ahead, cross(up, t.ahead), up])))
        cone, n = radians(t._rotor.get('cone', 0.0)), t._rotor['blades']
        for k in range(n):
            a = t.angle + 2.0 * pi * k / n
            x = cos(cone) * (cos(a) * up - sin(a) * side) + sin(cone) * t.ahead
            y = cross(x, t.ahead)
            y = y / np.sqrt(y @ y)
            z = cross(x, y)
            c, s = cos(t.pitch), sin(t.pitch)
            out.append((f'blade_{k + 1}', hub, R @ np.column_stack([x, c * y - s * z, c * z + s * y])))
    if sim.mooring is not None:
        points = sim.mooring.points()
        for k, line in enumerate(points):
            for i, (a, b) in enumerate(zip(line[:-1], line[1:])):
                name = f'line_{k + 1}_{i + 1}'
                if not np.isfinite(a).all() or not np.isfinite(b).all():  # broken: it lies on the ground, out of the picture
                    out.append((name, np.array([0.0, 0.0, 1e4]), np.eye(3)))
                    continue
                d = (b - a) / max(np.linalg.norm(b - a), 1e-9)
                e = np.array([-d[1], d[0], 0.0]) if abs(d[2]) < 0.999 else np.array([0.0, 1.0, 0.0])
                e = e / np.linalg.norm(e)
                out.append((name, 0.5 * (a + b), np.column_stack([d, e, cross(d, e)])))
    return out


def pieces(sim):
    """Length, width in the picture and color of every piece of the lines, in the order of moving()."""
    out = []
    if sim.mooring is None:
        return out
    points = sim.mooring.points()
    for k, line in enumerate(sim.mooring.lines):
        ends = np.cumsum([q['length'] for q in line.pieces])
        share = np.linalg.norm(np.diff(points[k], axis=0), axis=1)
        middle = (np.cumsum(share) - 0.5 * share) * ends[-1] / max(share.sum(), 1e-9)
        for length, m in zip(share, middle):
            q = line.pieces[int(min(np.searchsorted(ends, m), len(ends) - 1))]
            chain = str(q.get('look') or 'rope').endswith('chain')
            out.append((float(length), 1.9 * float(q.get('nominal') or q['diameter']) if chain else float(q['width']), (0.13, 0.095, 0.07) if chain else (0.62, 0.38, 0.03) if q.get('look') == 'pipe' else (0.30, 0.33, 0.36)))
    return out


__all__ = ['fixed', 'nacelle', 'blade', 'moving', 'pieces']
