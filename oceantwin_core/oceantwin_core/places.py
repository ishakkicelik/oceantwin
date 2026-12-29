"""Real places: a measured map together with the usual sea of the season, the tide and the tidal current.

    place: golden_gate            # or monterey_canyon, maui
    time: 2027-07-15 14:00        # UTC. The name of a month works too: july
    ocean:
      waves: {hs: 3.0}            # only what shall be different

Without other entries the waves, the wind and the water temperature are the means of that time of the year, and the tide
and the tidal current are those of that hour. Every entry of ocean and world in the scenario goes before them, also a
single number as above. `waves: null` or `current: {tidal: false}` switches a part off.

The numbers and their sources are in maps/places.yaml. What to keep in mind:
  - The means are those of one buoy or one model point near the edge of the map. A single day can be very different.
    Around Golden Gate and Monterey the wind turns a lot in winter, see wind_steadiness (1: always the same direction).
  - The tidal current is measured at one point and is the same everywhere on the map. NOAA has no harmonic current for
    Monterey, where the tidal current is weak, so there is none.
  - The water level is that of the start and stays. The tidal current goes on with the time.
  - Not for navigation.
"""
from copy import deepcopy
from datetime import datetime, timedelta
from pathlib import Path

import numpy as np
import yaml

from .tide import Tide, utc

HERE = Path(__file__).parent
MONTHS = ('january', 'february', 'march', 'april', 'may', 'june', 'july', 'august', 'september', 'october', 'november', 'december')
YEAR = 2026  # for a month without a year
_read = {}


def places():
    """All places with their numbers."""
    if not _read:
        with open(HERE / 'maps' / 'places.yaml', encoding='utf-8') as f:
            _read.update(yaml.safe_load(f))
    return _read


def when(time):
    """The time of a scenario in UTC. A month is its 15th day at noon."""
    text = str(time).strip().lower()
    for i, name in enumerate(MONTHS):
        if text in (name, name[:3]):
            time = datetime(YEAR, i + 1, 15, 12)
    try:
        return utc(time)
    except ValueError:
        raise ValueError(f"time must be like '2027-07-15 14:00' (UTC) or the name of a month, not '{time}'") from None


def season(values, time):
    """A value for a day from the twelve monthly means, which stand for the middle of each month."""
    t = when(time)
    middle = [datetime(t.year + (m - 1) // 12, (m - 1) % 12 + 1, 1) + timedelta(days=14.5) for m in range(0, 14)]
    x = [(m - middle[0]).total_seconds() for m in middle]
    at = (t.replace(tzinfo=None) - middle[0]).total_seconds()
    return float(np.interp(at, x, [values[-1], *values, values[0]]))


def climate(name, time):
    """The entry ocean and the water level in m above the zero of the map for a place and a time."""
    p, month = places()[name], when(time).month - 1  # directions are those of the month, between north and south there is no mean
    level = p['zero'] + float(Tide(p['tide']['constants'], when(time))())
    ocean = {'seabed_depth': p['depth'], 'visibility': p['visibility'], 'temperature': round(season(p['temperature'], time), 1),
             'surface_effects': True,
             'waves': {'hs': round(season(p['hs'], time), 2), 'tp': round(season(p['tp'], time), 1),
                       'direction_from': p['waves_from'][month]},
             'wind': {'speed': round(season(p['wind'], time), 1), 'direction_from': p['wind_from'][month]}}
    if p.get('tidal_current'):
        c = p['tidal_current']
        ocean['current'] = {'profile': c['profile'],
                            'tidal': {'time': when(time).strftime('%Y-%m-%d %H:%M'), **{k: c[k] for k in ('direction_to', 'mean', 'constants')}}}
    return ocean, round(level, 3)


def _over(usual, given):
    """given goes before usual, entry by entry."""
    if isinstance(usual, dict) and isinstance(given, dict):
        return {**usual, **{k: _over(usual.get(k), v) for k, v in given.items()}}
    return deepcopy(given)


def at_place(cfg):
    """The scenario with all entries of its place written out. A scenario without a place stays as it is."""
    if not cfg.get('place'):
        if cfg.get('time') is not None:
            raise ValueError('time needs a place in the scenario')
        return cfg
    name = cfg['place']
    if name not in places():
        raise ValueError(f"unknown place '{name}', available: {sorted(places())}")
    if cfg.get('time') is None:
        raise ValueError(f"the place '{name}' needs a time, for example: time: 2027-07-15 14:00, or: time: july")
    ocean, level = climate(name, cfg['time'])
    given = cfg.get('ocean') or {}
    if isinstance(given.get('current'), dict) and 'speed' in given['current'] and 'tidal' not in given['current']:
        ocean.pop('current', None)  # a current of the user replaces that of the tide
    world = {'terrain': {'file': str(HERE / 'maps' / places()[name]['map']), 'water_level': level}}
    return {**{k: v for k, v in cfg.items() if k not in ('place', 'time')},
            'ocean': _over(ocean, given), 'world': _over(world, cfg.get('world') or {})}
