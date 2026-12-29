"""Cameras and lamps of the vehicles, and what they can see.

Gazebo makes the pictures. This module holds the place and the lens of every camera and tells where the known things of the
scene are in the picture: other vehicles, loose objects, buoys and lighthouses. With these boxes a detector can be trained and checked without
drawing them by hand.

    sensors:
      camera: {width: 1280, height: 720, fov: 70, rate: 20}      # change the camera that every vehicle has
      camera_down: {position: [0, 0, 0.2], tilt: 90}             # one more. Its name begins with camera
      camera: false                                             # no camera

    lamps: {lumens: 3000}                                         # brighter lamps, {lumens: 0} or false switches them off

position is in body axes in m (forward, starboard, down), pan is positive to starboard, tilt is positive down. fov is the
horizontal angle of view. The camera of a drone hangs under it and looks 60 degrees down. noise is the standard deviation of the brightness, 1 is white.
"""
from math import cos, log, pi, radians, sin, tan

import numpy as np

from .frames import rotation_from_euler

DEFAULTS = {'width': 960, 'height': 540, 'fov': 80.0, 'rate': 15.0, 'position': None, 'pan': 0.0, 'tilt': 3.0, 'noise': 0.0}


class Camera:
    """An ideal camera without distortion. Axes of the picture as usual: x to the right, y down, z along the view."""

    def __init__(self, name, settings, vehicle):
        unknown = set(settings) - set(DEFAULTS)
        if unknown:
            raise ValueError(f'unknown entries {sorted(unknown)} of the camera {name}, available: {sorted(DEFAULTS)}')
        s = {**DEFAULTS, **({'tilt': 60.0} if vehicle.kind == 'drone' else {}), **settings}
        self.name, self.width, self.height, self.rate, self.noise = name, int(s['width']), int(s['height']), float(s['rate']), float(s['noise'])
        if not 1.0 <= s['fov'] <= 170.0 or min(self.width, self.height) < 8 or self.rate <= 0.0:
            raise ValueError(f'the camera {name} needs a fov between 1 and 170 deg, a picture of at least 8 pixels and a rate above 0')
        self.fov, self.pan, self.tilt = radians(s['fov']), radians(s['pan']), radians(s['tilt'])
        L, B, H = vehicle.size
        self.robot = vehicle if vehicle.joints else None  # its cameras are on the last link, places are from the beginning of this link
        if self.robot is not None:
            L = 2.0 * vehicle.length[-1]
        ahead = [0.52 * L, 0.0, -(0.45 * H + 0.12 * B) if vehicle.on_surface else -0.1 * H]
        if vehicle.kind == 'drone':
            ahead = [0.12 * L, 0.0, 0.25 * vehicle.legs]
        self.position = np.array(ahead if s['position'] is None else s['position'], float)
        self.focal = 0.5 * self.width / tan(0.5 * self.fov)
        a, b, c, d = cos(self.pan), sin(self.pan), cos(self.tilt), sin(self.tilt)
        # Columns: the axes of the picture in body axes
        self.R = np.array([[-b, -a * d, a * c], [a, -b * d, b * c], [0.0, c, d]])

    @property
    def matrix(self):
        """The camera matrix K."""
        return np.array([[self.focal, 0.0, 0.5 * self.width], [0.0, self.focal, 0.5 * self.height], [0.0, 0.0, 1.0]])

    def pose(self, position, R):
        """Place and axes of the camera (north, east, down) for a vehicle at position with attitude R."""
        if self.robot is not None:
            turn, place = self.robot.poses(self.robot.inner[:self.robot.joints])
            position, R = position + R @ place[-1], R @ turn[-1]
        return position + R @ self.position, R @ self.R

    def project(self, points, position, R):
        """Pixels (x, y) and distance along the view of points in north, east, down. Points behind the camera give nan."""
        eye, axes = self.pose(position, R)
        q = (np.atleast_2d(points) - eye) @ axes
        z = np.where(q[:, 2] > 0.05, q[:, 2], np.nan)
        return np.column_stack([self.focal * q[:, 0] / z + 0.5 * self.width, self.focal * q[:, 1] / z + 0.5 * self.height]), z

    def boxes(self, sim, others=(), smallest=3.0, objects=None):
        """Boxes of the vehicles, loose objects, buoys and lighthouses in the picture.

        others are pairs of a name and the simulator of a vehicle, objects are the loose objects of the scenario. Of a floating object
        the box has only the part above the water when the camera is above it too. Returns dictionaries with id, label, box (left, top, right,
        bottom in pixels), distance in m and point (the middle in the axes of the picture). What stands behind a structure, behind land or outside the picture is left out, and
        so is everything smaller than smallest pixels. Waves and fog can still hide a thing that is in the list.
        """
        out, world = [], sim.ocean.world
        eye, axes = self.pose(sim.position, sim.R)
        things = []
        for name, o in others:
            points = _corners(*o.vehicle.size[:2], _tall(o.vehicle), _low(o.vehicle)) if o.vehicle.kind != 'platform' else _platform(o.vehicle, eye[2] < 0.0)
            things.append((name, o.vehicle.name, points @ o.R.T + o.position, 0.5 * max(np.ptp(points, 0).max(), max(o.vehicle.size))))
        for m in world.marks if world is not None else ():
            wide, tall = m['size']
            things.append((m['name'], m['label'], _corners(wide, wide, tall, -m['base']) + [*m['at'], 0.0], wide))
        for name, o in (objects or {}).items():
            if o.holder is not None:
                continue
            water, low = -float(sim.ocean.elevation(o.position[0], o.position[1], sim.t)) - o.position[2], o.half
            if eye[2] < o.position[2] + water:
                low = min(low, water)
                if low < -o.half:
                    continue  # the camera is in the air and the object under water
            points = _corners(*o.box[:2], low + o.half, low) @ rotation_from_euler(0.0, 0.0, o.yaw).T + o.position
            things.append((name, 'person' if o.person else 'object', points, 0.5 * max(o.box)))
        for name, label, points, reach in things:
            (x, y), z = (q.T for q in self.project(points, sim.position, sim.R))
            if np.isnan(z).any():
                continue
            box = np.array([x.min(), y.min(), x.max(), y.max()])
            seen = np.clip(box, 0.0, [self.width, self.height] * 2)
            if min(seen[2:] - seen[:2]) < smallest:
                continue
            middle = 0.5 * (points.min(0) + points.max(0))
            way = middle - eye
            distance = float(np.linalg.norm(way))
            if world is not None and distance > reach + 1.0:
                hit = world.cast(eye, (way / distance)[None], distance - reach)[0]
                if np.isfinite(hit) and hit < distance - reach - 0.5:
                    continue
            out.append({'id': name, 'label': label, 'box': seen.tolist(), 'distance': distance, 'point': (way @ axes).tolist()})
        return out


def _low(vehicle):
    """Lower edge of the part that can be seen: the waterline of a surface vehicle."""
    return 0.0 if vehicle.on_surface else 0.5 * vehicle.size[2]


def _tall(vehicle):
    return vehicle.size[2] - (vehicle.draft if vehicle.on_surface else 0.0)


def _corners(length, beam, height, below):
    x, y, z = np.meshgrid([-0.5 * length, 0.5 * length], [-0.5 * beam, 0.5 * beam], [below - height, below], indexing='ij')
    return np.column_stack([x.ravel(), y.ravel(), z.ravel()])


def _platform(vehicle, above):
    """Corners of all columns, decks, blades and the tower of a platform in body axes. above: the part over the water, otherwise the part below it."""
    boxes, tubes = vehicle.shape()
    corner = _corners(2.0, 2.0, 2.0, 1.0)
    out = [middle + (corner * half) @ np.asarray(axes).T for middle, half, axes in boxes]
    for a, b, radius in tubes:
        a, b = np.asarray(a, float), np.asarray(b, float)
        way = (b - a) / max(float(np.linalg.norm(b - a)), 1e-9)
        out += [p + corner * radius * np.sqrt(np.maximum(1.0 - way ** 2, 0.0)) for p in (a, b)]
    points = np.concatenate(out)
    points[:, 2] = np.minimum(points[:, 2], 0.0) if above else np.maximum(points[:, 2], 0.0)
    return points


def cameras(config, vehicle):
    """The cameras of a vehicle from its entry sensors, by name. Takes these entries out of config."""
    found = {n: config.pop(n) for n in [n for n in config if n.startswith('camera') and not (isinstance(config[n], dict) and 'code' in config[n])]}
    found = {'camera': {}, **found}
    for n in found:
        if not n.isidentifier():
            raise ValueError(f"the camera name '{n}' may have only letters, digits and _")
    return {n: Camera(n, c if isinstance(c, dict) else {}, vehicle) for n, c in found.items() if c is not None and c is not False}


LAMP = {'points': None, 'lumens': 1500.0, 'beam': 135.0, 'pan': 0.0, 'tilt': 0.0}


def lamps(entry, vehicle):
    """The lamps of a vehicle from its model and from the entry lamps of the scenario.

    points are their places in body axes in m, lumens is the light of each one, beam the angle in degrees between the
    directions where the strength is half of that on the axis. The strength at the angle a from the axis is taken as
    I cos(a)^m. m follows from the beam, and I from the light of all directions: lumens = 2 pi I / (m + 1).
    Returns dictionaries with position, direction (body axes), candela (I) and width (m).
    """
    own = vehicle.cfg.get('lamps')
    if entry is False or (own is None and not entry):
        return []
    s = {**LAMP, **(own or {}), **(entry if isinstance(entry, dict) else {})}
    if set(s) - set(LAMP):
        raise ValueError(f'unknown entries {sorted(set(s) - set(LAMP))} of the lamps, available: {sorted(LAMP)}')
    if not 5.0 <= s['beam'] < 180.0 or s['lumens'] < 0.0:
        raise ValueError('the lamps need a beam between 5 and 180 deg and lumens from 0')
    points = [[0.5 * vehicle.size[0], 0.0, 0.0]] if s['points'] is None else s['points']
    width = log(0.5) / log(cos(radians(0.5 * s['beam'])))
    pan, tilt = radians(s['pan']), radians(s['tilt'])
    ahead = np.array([cos(pan) * cos(tilt), sin(pan) * cos(tilt), sin(tilt)])
    return [{'position': np.array(q, float), 'direction': ahead, 'candela': s['lumens'] * (width + 1.0) / (2.0 * pi), 'width': width}
            for q in points if s['lumens'] > 0.0]
