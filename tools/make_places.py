"""Writes oceantwin_core/maps/places.yaml: the usual sea of every month, the tide and the tidal current of the maps.

    python tools/make_places.py folder        # folder keeps what was read, so that a second run needs no network

Sources, all free to use (not for navigation):
  waves, wind, temperature   NDBC buoys, monthly means of 2016 to 2025 (one of them 2007 to 2025), from the ERDDAP server of NOAA CoastWatch
  Maui, waves and wind       the regional models SWAN and WRF of PacIOOS, University of Hawaii, every 49 h and 25 h, 2021 to 2025
  tide and tidal current     harmonic constants of NOAA CO-OPS
"""
import csv
import io
import json
import sys
import urllib.request
from pathlib import Path

import numpy as np

ERDDAP = 'https://coastwatch.pfeg.noaa.gov/erddap/tabledap/cwwcNDBCMet.csv'
PACIOOS = 'https://pae-paha.pacioos.hawaii.edu/erddap/griddap/'
COOPS = 'https://api.tidesandcurrents.noaa.gov/mdapi/prod/webapi/stations/'
OUT = Path(__file__).parents[1] / 'oceantwin_core' / 'oceantwin_core' / 'maps' / 'places.yaml'
YEARS, MODEL_YEARS = (2016, 2025), range(2021, 2026)
PLACES = {
    'golden_gate': {
        'title': 'Golden Gate, San Francisco, California', 'map': 'golden_gate.tif', 'zero': 0.969, 'depth': 30, 'visibility': 4,
        'waves': ('46237', 'San Francisco Bar, 15 km west of the bridge'), 'wind': ('46026', 'San Francisco, 33 km west of the bridge'),
        'tide': ('9414290', 'San Francisco'), 'current': ('SFB1203', (18, 15), 'Golden Gate, 0.46 nmi east of the bridge')},
    'monterey_canyon': {
        'title': 'Monterey Canyon, California', 'map': 'monterey_canyon.tif', 'zero': 0.905, 'depth': 90, 'visibility': 8,
        'waves': ('46236', 'Monterey Canyon Outer, 12 km west of the middle of the map', (2007, 2025)), 'wind': ('46092', 'MBARI M1 in Monterey Bay'),
        'tide': ('9413450', 'Monterey'), 'current': None},
    'maui': {
        'title': 'Lahaina, Maui, Hawaii', 'map': 'maui.tif', 'zero': -0.238, 'depth': 40, 'visibility': 25,
        'waves': None, 'point': (20.87, -156.73), 'temperature': ('51213', 'Kaumalapau, Lanai'),
        'tide': ('1615680', 'Kahului'), 'current': ('HAI1120', (14, 7), 'off Lahaina')}}


def read(folder, name, address):
    path = folder / name
    if not path.is_file():
        with urllib.request.urlopen(urllib.request.Request(address, headers={'User-Agent': 'python'}), timeout=120) as r:
            path.write_bytes(r.read())
    return path.read_text(encoding='utf-8')


def buoy(folder, station, years=YEARS):
    """Rows of (month, hs, tp, from, temperature, wind, wind to east, wind to north), one for every month of the years."""
    text = read(folder, f'm_{station}_{years[0]}.csv', ERDDAP + '?station%2Ctime%2CWVHT%2CDPD%2CMWD%2CWTMP%2CWSPD%2CWSPU%2CWSPV'
                f'&station=%22{station}%22&time%3E={years[0]}-01-01T00:00:00Z&time%3C{years[1] + 1}-01-01T00:00:00Z'
                '&orderByMean(%22station%2Ctime%2F1month%22)')
    return np.array([[float(r[1][5:7]), *(float(x or 'nan') for x in r[2:])] for r in list(csv.reader(io.StringIO(text)))[2:]])


def model(folder, data, short, names, at, step):
    """Rows of (month, value, ...) of a PacIOOS model at one point."""
    lat, lon, level = at

    def one(job):
        year, name = job
        address = (f'{PACIOOS}{data}.csv?{name}[({year}-01-02T00:00:00Z):{step}:({year}-12-30T00:00:00Z)]{level}[({lat})][({lon})]')
        return list(csv.reader(io.StringIO(read(folder, f'{short}_{name}_{year}.csv', address))))[2:]
    got = {job: one(job) for job in ((y, n) for y in MODEL_YEARS for n in names)}  # the server wants one request at a time
    rows = []
    for y in MODEL_YEARS:
        columns = [{r[0]: float(r[-1]) for r in got[y, n]} for n in names]
        rows += [[float(t[5:7]), *(c[t] for c in columns)] for t in columns[0] if all(t in c for c in columns)]
    return np.array(rows)


def monthly(rows, column):
    return [float(np.nanmean(rows[rows[:, 0] == m, column])) for m in range(1, 13)]


def mean_direction(angle, month):
    a = np.radians(angle)
    return [float(np.degrees(np.arctan2(np.nanmean(np.sin(a[month == m])), np.nanmean(np.cos(a[month == m])))) % 360) for m in range(1, 13)]


def main_direction(angle, strength, month):
    """Mean direction inside the quarter with the most energy, and the part of the energy that comes from there.

    North and south swell meet at Lahaina. The mean of all directions would point to the land."""
    out = []
    for m in range(1, 13):
        a, w = np.radians(angle[month == m]), strength[month == m] ** 2
        inside = [np.cos(a - c) > np.cos(np.pi / 4) for c in np.radians(np.arange(0, 360, 5))]
        k = max(inside, key=lambda i: w[i].sum())
        out.append((np.degrees(np.arctan2((w * np.sin(a))[k].sum(), (w * np.cos(a))[k].sum())) % 360, w[k].sum() / w.sum()))
    return np.array(out).T.tolist()


def wind(rows, speed, east, north):
    """Speed, direction from and steadiness. The last is 1 when the wind never turns and 0 when it comes from everywhere."""
    s, e, n = monthly(rows, speed), np.array(monthly(rows, east)), np.array(monthly(rows, north))
    return s, (np.degrees(np.arctan2(-e, -n)) % 360).tolist(), (np.hypot(e, n) / s).tolist()


def constants(folder, name, address, amplitude, phase, label):
    c = json.loads(read(folder, name, address))['HarmonicConstituents']
    return c, {x[label]: [x[amplitude], x[phase]] for x in c if x[amplitude] > 0}


def text_of(values, digits):
    return '[' + ', '.join(f'{x:.{digits}f}' for x in values) + ']'


def main(folder):
    folder.mkdir(parents=True, exist_ok=True)
    out = ['# The usual sea of the maps in oceantwin_core/maps, see oceantwin_core/places.py. Written by tools/make_places.py.',
           '# Every list has the means of January to December. The sources of the numbers are in the entries source.',
           '# hs in m, tp in s, directions in degrees from which waves and wind come, wind in m/s as measured by the buoy, temperature in deg C.',
           '# zero: mean sea level of 1983 to 2001 above the zero of the map, in m. depth: where the waves come in, in m.',
           '# depth and visibility are assumed. Tide: amplitude in m, tidal current in m/s, phase in degrees against Greenwich.']
    for name, p in PLACES.items():
        note = []
        if p['waves']:
            w, v = buoy(folder, p['waves'][0], *p['waves'][2:]), buoy(folder, p['wind'][0])
            hs, tp, come, temperature = monthly(w, 1), monthly(w, 2), mean_direction(w[:, 3], w[:, 0]), monthly(w, 4)
            speed, direction, steady = wind(v, 5, 6, 7)
            for kind, s, rows, k in (('waves and temperature', p['waves'], w, 1), ('wind', p['wind'], v, 5)):
                n = [int(np.isfinite(rows[rows[:, 0] == m, k]).sum()) for m in range(1, 13)]
                note.append(f'{kind} NDBC {s[0]} ({s[1]}) {(s[2:] or [YEARS])[0][0]}-{(s[2:] or [YEARS])[0][1]}, {min(n)} to {max(n)} years for each month')
        else:
            lat, lon = p['point']
            w = model(folder, 'swan_maui', 'sw', ('shgt', 'pper', 'pdir'), (lat, lon + 360, '[(0.0)]'), 49)
            v = model(folder, 'wrf_mo', 'wr', ('Uwind', 'Vwind'), (lat, -156.72, ''), 25)
            v = np.column_stack([v, np.hypot(v[:, 1], v[:, 2])])
            hs, tp, come = monthly(w, 1), monthly(w, 2), main_direction(w[:, 3], w[:, 1], w[:, 0])[0]
            speed, _, steady = wind(v, 3, 1, 2)
            direction = main_direction(np.degrees(np.arctan2(-v[:, 1], -v[:, 2])), v[:, 3], v[:, 0])[0]
            temperature = monthly(buoy(folder, p['temperature'][0]), 4)
            note.append(f'waves and wind PacIOOS models SWAN and WRF at {lat} N {-lon} W, {MODEL_YEARS[0]}-{MODEL_YEARS[-1]}, '
                        f'temperature NDBC {p["temperature"][0]} ({p["temperature"][1]}). Directions: the quarter with the most energy')
        out += ['', f'{name}:', f'  title: {p["title"]}', f'  map: {p["map"]}', f'  zero: {p["zero"]}', f'  depth: {p["depth"]}', f'  visibility: {p["visibility"]}',
                f'  source: "{"; ".join(note)}"', f'  hs: {text_of(hs, 2)}', f'  tp: {text_of(tp, 1)}', f'  waves_from: {text_of(come, 0)}',
                f'  wind: {text_of(speed, 1)}', f'  wind_from: {text_of(direction, 0)}', f'  wind_steadiness: {text_of(steady, 2)}', f'  temperature: {text_of(temperature, 1)}']
        station, where = p['tide']
        _, c = constants(folder, f'h_{station}.json', f'{COOPS}{station}/harcon.json?units=metric', 'amplitude', 'phase_GMT', 'name')
        out += ['  tide:', f'    source: NOAA CO-OPS {station} ({where})',
                '    constants: {' + ', '.join(f'{n}: [{a:.3f}, {g:.1f}]' for n, (a, g) in c.items()) + '}']
        if p['current']:
            station, bins, where = p['current']
            found = [constants(folder, f'c_{station}_{b}.json', f'{COOPS}{station}/harcon.json?units=metric&bin={b}',
                               'majorAmplitude', 'majorPhaseGMT', 'constituentName') for b in bins]
            first, c = found[0]
            profile = [[x[0][0]['binDepth'], x[1]['M2'][0] / c['M2'][0]] for x in found]
            out += ['  tidal_current:', f'    source: NOAA CO-OPS {station} ({where})', f'    direction_to: {first[0]["azi"]}',
                    f'    mean: {first[0]["majorMeanSpeed"] / 100:.4f}', f'    profile: [{", ".join(f"[{d}, {f:.3f}]" for d, f in profile)}]',
                    '    constants: {' + ', '.join(f'{n}: [{a / 100:.4f}, {g:.1f}]' for n, (a, g) in c.items()) + '}']
    OUT.write_text('\n'.join(out) + '\n', encoding='utf-8', newline='\n')
    print(OUT, len(out), 'lines')


if __name__ == '__main__':
    main(Path(sys.argv[1]))
