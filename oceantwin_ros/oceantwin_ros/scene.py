"""The sea, the coast and the structures for RViz, and a map for path planners."""
import array

import numpy as np
from geometry_msgs.msg import Point, Vector3
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from oceantwin_core.mesh import grid_triangles, ground_grid, material_of, srgb, triangles_of

from .convert import MAP, header, point, quaternion


def color(rgb, alpha=1.0):
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(alpha))


def _mesh(name, triangles, colors, k=0, t=0.0):
    """One marker for many triangles, given in north, east, down. colors: one, or one for each triangle."""
    m = Marker(header=header(t, MAP), ns=name, id=k, type=Marker.TRIANGLE_LIST, action=Marker.ADD,
               scale=Vector3(x=1.0, y=1.0, z=1.0))
    m.pose.orientation.w = 1.0
    m.points = [Point(x=e, y=n, z=-d) for n, e, d in triangles.reshape(-1, 3).tolist()]
    if isinstance(colors, ColorRGBA):
        m.color = colors
    else:
        m.color.a = 1.0
        m.colors = [c for c in colors for _ in range(3)]
    return m


def _ground_color(h):
    """Sand near the water line, green on land, darker with the depth."""
    if h > 3.0:
        return color((0.36, 0.42, 0.26))
    if h > -1.0:
        return color((0.76, 0.68, 0.50))
    f = np.exp(h / 25.0)
    return color((0.12 + 0.45 * f, 0.22 + 0.40 * f, 0.30 + 0.20 * f))


def static_scene(world):
    """Land, seabed and structures."""
    out = MarkerArray()
    if world is None:
        return out
    if world.terrain is not None:
        p = grid_triangles(*ground_grid(world.terrain))
        height = np.round(-p[:, :, 2].mean(1))
        table = {h: _ground_color(h) for h in np.unique(height)}
        out.markers.append(_mesh('ground', p, [table[h] for h in height]))
    for k, s in enumerate(world.structures):
        parts = triangles_of(s['parts'])
        colors = [c for m, p in parts.items() for c in [color(srgb(material_of(m)[:3]))] * len(p)]
        out.markers.append(_mesh(s['name'], np.concatenate(list(parts.values())), colors, k + 1))
    return out


def objects(loose, t):
    """One marker for each loose object."""
    out = MarkerArray()
    for k, o in enumerate(loose):
        length, width, height = (float(x) for x in o.box)
        m = Marker(header=header(t, MAP), ns='objects', id=k, action=Marker.ADD, color=color(srgb(o.color)),
                   type={'sphere': Marker.SPHERE, 'cylinder': Marker.CYLINDER, 'box': Marker.CUBE}[o.type])
        R = o.R
        if o.type == 'cylinder':  # a cylinder of RViz stands
            R, length, height = R @ np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]), height, length
        m.scale = Vector3(x=length, y=width, z=height)
        m.pose.position, m.pose.orientation = point(o.position), quaternion(R)
        out.markers.append(m)
    return out


def sea(ocean, center, t, size=120.0, cells=40):
    """The water surface around a point, from the same waves that move the vehicles."""
    step = size / cells
    middle = step * np.round(np.asarray(center[:2]) / step)
    north, east = (middle[k] + step * (np.arange(cells + 1) - cells / 2) for k in (0, 1))
    N, E = np.meshgrid(north, east, indexing='ij')
    height = np.zeros_like(N) if ocean.waves is None else ocean.elevation(N, E, t)
    m = _mesh('sea', grid_triangles(north, east, height), color((0.08, 0.32, 0.42), 0.6), t=t)
    m.lifetime = Duration(seconds=2.0).to_msg()
    return m


def chart(world, draft=1.0):
    """Map for path planners: 100 on land, in shallow water and at structures, 0 in free water."""
    if world.terrain is not None:
        origin, extent = world.terrain.origin, world.terrain.spacing * (np.array(world.terrain.height.shape) - 1)
    else:
        p = np.concatenate([q[:, :, :2].reshape(-1, 2) for s in world.structures for q in triangles_of(s['parts']).values()])
        origin = p.min(0) - 60.0
        extent = p.max(0) + 60.0 - origin
    cell = max(1.0, float(np.ceil(max(extent) / 1000.0)))
    size = np.ceil(np.asarray(extent) / cell).astype(int)
    N, E = np.meshgrid(*(origin[k] + cell * (np.arange(size[k]) + 0.5) for k in (0, 1)), indexing='ij')
    blocked = world.height(N, E) > -draft
    if world.structures:
        q = np.column_stack([N.ravel(), E.ravel(), np.zeros(N.size)])
        gap = np.concatenate([world.clearance(x) for x in np.array_split(q, max(1, len(q) // 2000))])
        blocked |= gap.reshape(N.shape) < 0.7 * cell
    m = OccupancyGrid(header=header(0.0, MAP))
    m.info.resolution, m.info.width, m.info.height = cell, int(size[1]), int(size[0])
    m.info.origin.position.x, m.info.origin.position.y = float(origin[1]), float(origin[0])
    m.info.origin.orientation.w = 1.0
    m.data = array.array('b', (100 * blocked.astype(np.int8)).ravel().tobytes())
    return m
