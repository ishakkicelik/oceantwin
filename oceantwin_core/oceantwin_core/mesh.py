"""Triangles of the structures and the ground, for RViz, Gazebo and other programs.

Points are in north, east, down. The corners of a triangle are ordered so that its normal points
outward by the right-hand rule in these axes.
"""
import re
from functools import lru_cache
from pathlib import Path

import numpy as np

from .world import _rotation

_CORNERS = 0.5 * np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
_FACES = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                   [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])


@lru_cache
def materials():
    """Color (linear RGB), metal and roughness of every material, from the table of the viewer."""
    text = (Path(__file__).parent / 'viewer' / 'land.js').read_text(encoding='utf-8')
    number = r'\s*([\d.]+)\s*'
    rows = re.findall(rf'(\w+): \[\[{number},{number},{number}\],{number},{number},', text)
    return {name: tuple(float(x) for x in values) for name, *values in rows}


def material_of(name):
    table = materials()
    return table.get(name) or table['lamp' if name.startswith('lamp') else 'concrete']


def srgb(color):
    """Linear color values as they are written in image files and in RViz."""
    c = np.asarray(color, float)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * np.maximum(c, 1e-9) ** (1.0 / 2.4) - 0.055)


def box_triangles(part):
    """(12, 3, 3) array of corner points."""
    turn = np.asarray(part['axes'], float) if 'axes' in part else _rotation(part['yaw'], part['pitch'])
    p = _CORNERS * part['size'] @ turn.T + part['center']
    return p[_FACES]


def cylinder_triangles(part, sides=12):
    """(4 sides, 3, 3) array for a cylinder or a cone with flat ends."""
    a, b = np.asarray(part['a'], float), np.asarray(part['b'], float)
    d = (b - a) / np.linalg.norm(b - a)
    x = np.cross(d, [1.0, 0.0, 0.0] if abs(d[0]) < 0.9 else [0.0, 1.0, 0.0])
    x /= np.linalg.norm(x)
    y = np.cross(d, x)
    w = 2.0 * np.pi * np.arange(sides + 1) / sides
    ring = np.outer(np.cos(w), x) + np.outer(np.sin(w), y)
    p, q = a + part['radius'] * ring, b + part['top'] * ring
    p0, p1, q0, q1 = p[:-1], p[1:], q[:-1], q[1:]
    A, B = np.broadcast_to(a, p0.shape), np.broadcast_to(b, p0.shape)
    return np.concatenate([np.stack(t, 1) for t in ((p0, p1, q1), (p0, q1, q0), (A, p1, p0), (B, q0, q1))])


def triangles_of(parts, sides=12):
    """Corner points of all parts for each material."""
    out = {}
    for part in parts:
        t = box_triangles(part) if part['shape'] == 'box' else cylinder_triangles(part, sides)
        out.setdefault(part['material'], []).append(t)
    return {m: np.concatenate(t) for m, t in out.items()}


def ground_grid(terrain, most=250):
    """North, east and height above the water of the ground on at most most x most points."""
    step = max(1, int(np.ceil(max(terrain.height.shape) / most)))
    h = terrain.height[::step, ::step]
    return (terrain.origin[0] + terrain.spacing * step * np.arange(h.shape[0]),
            terrain.origin[1] + terrain.spacing * step * np.arange(h.shape[1]), h)


def grid_triangles(north, east, height):
    """(n, 3, 3) array for a surface over a grid. height is positive up."""
    N, E = np.meshgrid(north, east, indexing='ij')
    p = np.stack([N, E, -np.asarray(height, float)], 2)
    a, b, c, d = p[:-1, :-1], p[1:, :-1], p[1:, 1:], p[:-1, 1:]
    return np.concatenate([np.stack([a, c, b], 2).reshape(-1, 3, 3), np.stack([a, d, c], 2).reshape(-1, 3, 3)])
