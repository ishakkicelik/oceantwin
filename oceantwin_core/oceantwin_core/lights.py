"""Lights at night: vessels, aircraft, sea marks and structures.

Vessels show the lights of the COLREGs (rules 21 to 23, 27 and 30, annex I). The strength of each light in candela follows from
its range in nautical miles with the formula of annex I, section 8.

    vehicles:
      - {model: survey_usv, lights: underway}      # the default for everything that floats
      - {model: supply_vessel, lights: restricted} # red, white and red above each other: she cannot give way
      - {model: artemis, lights: anchored}         # white lights fore and aft
      - {model: otter, lights: false}              # dark

A vehicle file can say where its lights are, in m from the middle of the vehicle forward, to starboard and down:

    lights: {masthead: [[81.4, 0, -22.2], [-56.2, 0, -39.5]], side: [-54, 10, -18.2], stern: [-91.1, 0, -8]}

side is the green light, the red one is its mirror image. Without this entry the places follow from the size of the vehicle.
Boats below 7 m have their white light less than the 1 m above the sidelights that annex I asks for: their mast is too short.
Sea marks have the rhythms of the IALA system, region A. The strength of flood lights and street lamps is assumed.
Lights are only seen and do not change how anything moves.
"""
from math import cos, exp, log, pi, sin

import numpy as np

from .structures import SPOTS

STATES = ('underway', 'restricted', 'anchored')
PLACES = ('masthead', 'side', 'stern', 'all_round', 'search')
ALL_ROUND = 360.0
MASTHEAD, SIDE, STERN = 225.0, 112.5, 135.0  # deg, rule 21
FLOOD = 200e3    # lm of a high mast in a port, assumed. It gives 20 lux on 100 m x 100 m of ground
STREET = 15e3    # lm of a street lamp on a bridge, assumed
WORK = 20e3      # lm of a lamp on a crane or a deck, assumed
SEARCH = 4e5      # cd of a search light with a beam of 14 deg, assumed
WARNING = 2000.0  # cd of a red light for aircraft of medium intensity


def candela(miles, clearness=0.8):
    """Strength of a light that is seen at a distance in nautical miles: annex I of the COLREGs, section 8.

    3.43e6 T D^2 K^-D with the threshold T = 2e-7 lux. K = 0.8 is the clearness of the air for vessels. For sea marks
    the nominal range has a visibility of 10 miles, K = 0.05^(1/10).
    """
    return 3.43e6 * 2e-7 * miles ** 2 * clearness ** -miles


def nominal(miles):
    """Strength of a sea mark in cd from its nominal range in nautical miles."""
    return candela(miles, exp(log(0.05) / 10.0))


def ranges(length):
    """Ranges of the masthead light, of the other lights and of the sidelights in nautical miles, rule 22."""
    if length >= 50.0:
        return 6.0, 3.0, 3.0
    if length >= 12.0:
        return (5.0 if length >= 20.0 else 3.0), 2.0, 2.0
    return 2.0, 2.0, 1.0


def light(at, color, strength, toward=0.0, arc=ALL_ROUND, **more):
    """toward: middle of the arc in degrees from ahead, positive to starboard. flash: [period, [on, off], ...] in s."""
    return {'at': [float(x) for x in at], 'color': color, 'candela': float(strength), 'toward': float(toward), 'arc': float(arc), **more}


def _places(vehicle):
    """Where the lights are, from the vehicle file or from the size."""
    own = vehicle.cfg.get('lights')
    if own:
        if not isinstance(own, dict) or set(own) - set(PLACES):
            raise ValueError(f'the lights of {vehicle.name} can have the entries {list(PLACES)}, got {own}')
        return {k: np.atleast_2d(np.asarray(v, float)) for k, v in own.items()}
    L, B, H = vehicle.size
    deck = H - getattr(vehicle, 'draft', 0.0)
    if L >= 20.0:  # annex I, section 2: not below 6 m, not below the beam, but 12 m are enough
        high = deck + min(max(6.0, B), 12.0)
        mast = [[0.27 * L, 0.0, -high]] + ([[-0.25 * L, 0.0, -high - 4.5]] if L >= 50.0 else [])
        return {'masthead': np.array(mast), 'side': np.array([[0.2 * L, 0.5 * B, -deck - 0.6 * (high - deck)]]), 'stern': np.array([[-0.49 * L, 0.0, -deck - 1.0]])}
    side = deck + 0.12 * L
    top = side + (1.0 if L >= 7.0 else 0.14 * L)
    return {'masthead': np.array([[0.0, 0.0, -top]]), 'side': np.array([[0.05 * L, 0.35 * B, -side]]), 'stern': np.array([[-0.48 * L, 0.0, -deck - 0.05 * L]])}


def _vessel(vehicle, state):
    L, p = vehicle.size[0], _places(vehicle)
    far, around, aside = (candela(m) for m in ranges(L))
    mast = p['masthead']
    if state == 'anchored':  # rule 30: one light fore, from 50 m on a second lower one aft
        out = [light(mast[0], 'white', around, name='anchor')]
        if L >= 50.0:
            stern = p['stern'][0]
            out.append(light([stern[0], stern[1], max(stern[2], mast[0][2] + 4.5)], 'white', around, name='anchor'))
        return out
    x, y, z = p['side'][0]
    out = [light([x, y, z], 'green', aside, 0.5 * SIDE, SIDE, name='side'), light([x, -y, z], 'red', aside, -0.5 * SIDE, SIDE, name='side')]
    if L < 12.0:  # rule 23 (d): one white light all around instead of the masthead light and the sternlight
        out.append(light(mast[0], 'white', around, name='all round'))
    else:
        out += [light(m, 'white', far, 0.0, MASTHEAD, name='masthead') for m in (mast if L >= 50.0 else mast[:1])]
        out.append(light(p['stern'][0], 'white', around, 180.0, STERN, name='stern'))
    if state == 'restricted':  # rule 27 (b), the lights are 2 m apart, 1 m on small vessels
        gap = 2.0 if L >= 20.0 else 1.0
        top = mast[np.argmin(mast[:, 2])] - [0.0, 0.0, gap]
        out += [light(top - [0.0, 0.0, k * gap], c, around, name='restricted') for k, c in enumerate(('red', 'white', 'red'))]
    return out


def _aircraft(vehicle):
    """Red to port, green to starboard, white to the back, and a white flash."""
    L, B, H = vehicle.size
    own = _places(vehicle) if vehicle.cfg.get('lights') else {}
    x, y, z = own['side'][0] if 'side' in own else (0.0, 0.5 * B, 0.0)
    tail = own['stern'][0] if 'stern' in own else (-0.5 * L, 0.0, 0.0)
    top = own['all_round'][0] if 'all_round' in own else (0.0, 0.0, -0.5 * H)
    return [light([x, y, z], 'green', candela(1.0), 55.0, 110.0, name='side'), light([x, -y, z], 'red', candela(1.0), -55.0, 110.0, name='side'),
            light(tail, 'white', candela(1.0), 180.0, 140.0, name='stern'),
            light(top, 'white', candela(2.6), flash=[1.0, [0.0, 0.1]], name='flash')]  # 3 statute miles


def _drone(vehicle):
    """The lamps on its arms show the pilot where its front is: red ahead. The white flash is seen from 3 statute miles."""
    L, B, H = vehicle.size
    own = _places(vehicle) if vehicle.cfg.get('lights') else {}
    x, y, z = own['side'][0] if 'side' in own else (0.325 * L, 0.333 * B, 0.0)
    back = 'white' if vehicle.name == 'firefly' else 'green'
    return [light([i * x, j * y, z], 'red' if i > 0 else back, candela(1.0), name='arm') for i in (1, -1) for j in (1, -1)] + [
        light((0.0, 0.0, -0.5 * H), 'white', candela(2.6), flash=[1.0, [0.0, 0.1]], name='flash')]


def _floating_platform(vehicle):
    """White light with the letter U in Morse code, red lights for aircraft and lamps on the deck. A turbine is yellow and red."""
    turbine = getattr(vehicle, 'turbine', None)
    boxes = [(np.minimum(m.a, m.b) - m.half(), np.maximum(m.a, m.b) + m.half(), m.round) for m in vehicle.members]
    out = []
    if turbine is not None:
        x, z = max(0.5 * turbine.cfg['tower']['diameter'][0], 1.0), min(max(-min(low[2] for low, *_ in boxes), 6.0), 15.0)
        out += [light([s * (x + 0.4), 0.0, -z], 'yellow', nominal(5.0), 0.0 if s > 0 else 180.0, 200.0, flash=[5.0, [0.0, 1.0]], name='mark') for s in (1, -1)]
        out.append(light(np.asarray(turbine.hub) - [0.0, 0.0, 0.5 * turbine.box[1] + 2.6], 'red', WARNING, flash=[2.0, [0.0, 1.0]], name='aircraft'))
        return out
    decks = [q for q in boxes if q[0][2] < 0.0 and not q[2]] or [q for q in boxes if q[0][2] < 0.0] or boxes
    low, high, _ = max(decks, key=lambda q: np.prod(q[1][:2] - q[0][:2]))
    a, b, top = 0.49 * (high[:2] - low[:2]), 0.5 * (high[:2] + low[:2]), -low[2]
    peak = min(boxes, key=lambda q: q[0][2])
    out += [light([b[0] + i * a[0], b[1] + i * a[1], -top - 1.5], 'white', nominal(10.0), flash=MORSE_U, name='mark') for i in (-1, 1)]
    out.append(light([*0.5 * (peak[0] + peak[1])[:2], peak[0][2] - 0.6], 'red', WARNING, name='aircraft'))
    out += [_down([b[0] + 0.8 * i * a[0], b[1] + 0.8 * j * a[1], -top - 9.0], WORK, 9.0) for i in (-1, 0, 1) for j in (-1, 1)]
    return out


def lights(entry, vehicle, ice=False):
    """The lights of a vehicle in its body axes, from the entry `lights` of the scenario: a state, or false for none.

    ice: there is ice in the scenario. An icebreaker under way then uses its search lights.
    """
    if entry is None or entry is True:
        entry = 'underway'
    if entry is not False and entry not in STATES:
        raise ValueError(f"lights must be one of {', '.join(STATES)} or false, got '{entry}'")
    if entry is False:
        return []
    if vehicle.kind == 'platform':
        return _floating_platform(vehicle)
    if vehicle.kind == 'drone':
        return _drone(vehicle)
    if vehicle.kind == 'plane':
        return _aircraft(vehicle)
    if vehicle.on_surface:
        out = _vessel(vehicle, entry)
        if ice and entry != 'anchored':
            for x, y, z in _places(vehicle).get('search', ()):
                a, b, wide = 0.07 * np.sign(y), 0.12, log(0.5) / log(cos(pi * 7.0 / 180.0))
                out.append({'at': [float(x), float(y), float(z)], 'color': 'white', 'candela': SEARCH, 'dir': [cos(a) * cos(b), sin(a) * cos(b), sin(b)], 'width': wide, 'name': 'search'})
        return out
    own = vehicle.cfg.get('lights')  # a flash light to find an AUV at the surface
    return [light(p, 'white', candela(2.0), flash=[2.0, [0.0, 0.15]], name='flash', afloat=True) for p in _places(vehicle).get('all_round', ())] if own else []


# ---------------------------------------------------------------- sea marks and structures

MORSE_U = [15.0, [0.0, 0.5], [1.5, 2.0], [3.0, 4.5]]
RHYTHM = {  # IALA system: color, flashes
    'port': ('red', [4.0, [0.0, 0.8]]), 'starboard': ('green', [4.0, [0.0, 0.8]]), 'special': ('yellow', [5.0, [0.0, 1.0]]),
    'safe_water': ('white', [10.0, [0.0, 2.5]]), 'danger': ('white', [10.0, [0.0, 1.0], [2.0, 3.0]])}


def _down(at, lumens, over):
    """A lamp that lights the ground below: the strength at an angle a from below is I cos(a), so its light in all directions is pi I.
    over is its height above the ground that it lights."""
    return {'at': [float(x) for x in at], 'color': 'warm', 'candela': lumens / pi, 'over': float(over)}


def _middle(part):
    return np.asarray(part['center'], float) if part['shape'] == 'box' else 0.5 * (np.asarray(part['a'], float) + np.asarray(part['b'], float))


def structure_lights(kind, parts, cfg=None):
    """The lights of a structure (north, east, down) from its parts that have a lamp."""
    cfg = cfg or {}
    lamps = [(p['material'], _middle(p), p) for p in parts if p['material'].startswith('lamp')]
    if kind == 'buoy':
        mark = cfg.get('mark') or next((k for k, c in SPOTS.items() if lamps and lamps[0][0] == 'lamp_' + c), 'special')
        color, flash = RHYTHM[mark]
        return [light(p, color, nominal(4.0), flash=flash, name=mark) for _, p, _ in lamps]
    if kind == 'lighthouse':  # two beams that turn once in 20 s: a flash every 10 s
        return [{'at': p.tolist(), 'color': 'white', 'candela': nominal(18.0), 'beams': 2, 'turn': 20.0, 'width': 3.0, 'name': 'lighthouse'} for _, p, _ in lamps]
    out, floods = [], []
    for name, p, part in lamps:
        if name == 'lamp_red':
            strong = kind == 'bridge'
            out.append(light(p, 'red', WARNING if strong else 32.0, name='aircraft'))
        elif name == 'lamp_white':
            out.append(light(p, 'white', candela(3.0), name='passage'))
        elif kind == 'bridge':
            out.append(_down(p, STREET, 9.0))
        else:
            floods.append(p)
    if floods:  # the lamps of one mast count as one, those of a crane stay single
        points, left = np.array(floods), np.ones(len(floods), bool)
        while left.any():
            near = left & (np.linalg.norm(points - points[np.argmax(left)], axis=1) < 3.5)
            mast = near.sum() > 3
            out.append(_down(points[near].mean(0), FLOOD if mast else WORK * near.sum(), 27.0 if mast else 25.0))
            left &= ~near
    if kind == 'wind_turbine':
        high = min((p for p in parts if p['shape'] == 'box'), key=lambda p: p['center'][2])
        x, y, z = high['center']
        out.append(light([x, y, z - 0.5 * high['size'][2] - 0.5], 'red', WARNING, flash=[2.0, [0.0, 1.0]], name='aircraft'))
        out += [light([x + 4.0 * cos(a), y + 4.0 * sin(a), -11.0], 'yellow', nominal(5.0), np.degrees(a), 200.0, flash=[5.0, [0.0, 1.0]], name='mark')
                for a in (high['yaw'], high['yaw'] + pi)]
    elif kind == 'platform':
        deck = min((p for p in parts if p['shape'] == 'box' and p['material'] == 'steel'), key=lambda p: p['center'][2])
        (x, y, z), s, a = deck['center'], 0.47 * deck['size'][0], deck['yaw']
        top = min(min(p['a'][2], p['b'][2]) if p['shape'] != 'box' else p['center'][2] - 0.5 * p['size'][2] for p in parts)
        at = [[x + s * (i * cos(a) - j * sin(a)), y + s * (i * sin(a) + j * cos(a))] for i, j in ((1, 1), (-1, -1), (1, -1), (-1, 1))]
        out += [light([*q, z - 2.0], 'white', nominal(10.0), flash=MORSE_U, name='mark') for q in at[:2]]
        out += [_down([*q, z - 8.0], WORK, 8.0) for q in at]
        out.append(light([x, y, top - 0.5], 'red', 32.0, name='aircraft'))
    elif kind == 'net_pen':
        net = next(p for p in parts if p['material'] == 'net')
        (x, y, _), r = net['a'], net['radius'] + 0.3
        out += [light([x + r * cos(a), y + r * sin(a), -1.6], 'yellow', nominal(2.0), flash=[5.0, [0.0, 1.0]], name='mark') for a in np.radians([0.0, 90.0, 180.0, 270.0])]
    return out


def strength(one, bearing):
    """Strength in cd that a light shows towards a bearing in degrees from ahead of its vehicle. Without its flashes."""
    if 'over' in one or 'beams' in one:
        raise ValueError('only for the lights of vessels, aircraft and marks')
    off = abs((bearing - one['toward'] + 180.0) % 360.0 - 180.0)
    return one['candela'] if one['arc'] >= 360.0 or off <= 0.5 * one['arc'] else 0.0


def is_on(one, t):
    """True when a light with a rhythm shines at the time t."""
    if 'flash' not in one:
        return True
    period, *parts = one['flash']
    return any(a <= t % period < b for a, b in parts)


__all__ = ['candela', 'is_on', 'light', 'lights', 'nominal', 'ranges', 'strength', 'structure_lights']
