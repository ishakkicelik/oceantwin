"""Cut the three maps of OceanTwin out of the coastal elevation models of NOAA NCEI.

    python tools/make_maps.py            shows what would be loaded, and how much
    python tools/make_maps.py --load     loads the parts and writes oceantwin_core/oceantwin_core/maps/*.tif

The parts come from the ArcGIS image server of NOAA, from one model each and at its own points, so nothing is
interpolated. The heights are rounded to 0.1 m, nothing else is changed. The records of the models say: "Not subject to
copyright protection within the United States" and "Not to be used for navigation".
"""
import argparse
import io
import json
import sys
import urllib.parse
import urllib.request
from pathlib import Path

import numpy as np

SERVER = 'https://gis.ngdc.noaa.gov/arcgis/rest/services/DEM_mosaics/DEM_all/ImageServer'
MAPS = {
    # name: name and number of the model on the server, then the middle and the size (north, east) in m of our part
    'golden_gate': ('san_francisco_bay_ca_navd88v2', 175, (37.8199, -122.4600), (8000, 12000)),
    'monterey_canyon': ('monterey_navd88', 161, (36.8000, -121.8300), (10000, 10000)),
    'maui': ('lahaina', 80, (20.8700, -156.7000), (10000, 10000)),
}
FOLDER = Path(__file__).resolve().parents[1] / 'oceantwin_core' / 'oceantwin_core' / 'maps'


def ask(path, **values):
    with urllib.request.urlopen(f'{SERVER}{path}?{urllib.parse.urlencode(values)}', timeout=300) as answer:
        return answer.read()


def window(entry):
    """First row and column of our part, counted from the north-west, its size, and the grid of the model."""
    from oceantwin_core.world import metres_per_degree
    name, number, (lat, lon), size = entry
    found = json.loads(ask(f'/{number}', f='json'))['attributes']['Name']
    if found != name:
        raise ValueError(f'number {number} on the server is now {found}, not {name}')
    info = json.loads(ask(f'/{number}/info', f='json'))
    west, north, dx, dy = info['origin']['x'], info['origin']['y'], info['pixelSizeX'], info['pixelSizeY']
    a, b = metres_per_degree(lat)
    half_n, half_e = 0.5 * size[0] / a, 0.5 * size[1] / b
    i, j = round((north - lat - half_n) / dy), round((lon - half_e - west) / dx)
    rows, columns = round(2.0 * half_n / dy) + 1, round(2.0 * half_e / dx) + 1
    e = info['extent']
    if min(i, j) < 0 or north - (i + rows) * dy < e['ymin'] - 1e-9 or west + (j + columns) * dx > e['xmax'] + 1e-9:
        raise ValueError(f'{name}: the part is larger than the model')
    return i, j, rows, columns, (north, west, dy, dx)


def cut(entry, part):
    """Heights from north to south, and the position of the middle of the north-western cell."""
    from PIL import Image
    i, j, rows, columns, (north, west, dy, dx) = part
    box = west + j * dx, north - (i + rows) * dy, west + (j + columns) * dx, north - i * dy
    data = ask('/exportImage', bbox=','.join(f'{x:.12f}' for x in box), bboxSR=4326, imageSR=4326, size=f'{columns},{rows}', format='tiff',
               pixelType='F32', interpolation='RSP_NearestNeighbor', noData=-99999, adjustAspectRatio='false', f='image',
               mosaicRule=json.dumps({'mosaicMethod': 'esriMosaicLockRaster', 'lockRasterIds': [entry[1]]}))
    if data[:2] not in (b'II', b'MM'):
        raise ValueError('the server did not send a picture: ' + data[:300].decode('latin-1'))
    h = np.asarray(Image.open(io.BytesIO(data)), float).copy()
    if h.shape != (rows, columns):
        raise ValueError(f'{entry[0]}: the server sent {h.shape} points instead of {(rows, columns)}')
    h[(h < -9000.0) | (h > 9000.0)] = np.nan
    return h, north - (i + 0.5) * dy, west + (j + 0.5) * dx


def check(entry, h, part, count=12):
    """Largest difference in m between our part and single points that the server is asked for."""
    i, j, rows, columns, (north, west, dy, dx) = part
    rng = np.random.default_rng(1)
    r, c = rng.integers(0, rows, count), rng.integers(0, columns, count)
    points = [[west + (j + b + 0.5) * dx, north - (i + a + 0.5) * dy] for a, b in zip(r, c)]
    answer = json.loads(ask('/getSamples', geometry=json.dumps({'points': points, 'spatialReference': {'wkid': 4326}}),
                            geometryType='esriGeometryMultipoint', interpolation='RSP_NearestNeighbor', returnFirstValueOnly='true', f='json',
                            mosaicRule=json.dumps({'mosaicMethod': 'esriMosaicLockRaster', 'lockRasterIds': [entry[1]]})))
    here = {s['locationId']: float(s['value']) for s in answer['samples']}
    return max(abs(here[k] - h[r[k], c[k]]) for k in here), len(here)


def write(path, height, north, west, dy, dx):
    from PIL import Image
    from PIL.TiffImagePlugin import ImageFileDirectory_v2
    tags = ImageFileDirectory_v2()
    for tag, kind, value in ((33550, 12, (dx, dy, 0.0)), (33922, 12, (0.0, 0.0, 0.0, west, north, 0.0)),
                             (34735, 3, (1, 1, 0, 3, 1024, 0, 1, 2, 1025, 0, 1, 2, 2048, 0, 1, 4326)), (42113, 2, '-32768')):
        tags.tagtype[tag] = kind
        tags[tag] = value
    h = np.where(np.isfinite(height), np.round(height, 1), -32768.0).astype(np.float32)
    path.parent.mkdir(exist_ok=True)
    Image.fromarray(h).save(path, tiffinfo=tags, compression='tiff_adobe_deflate')


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('names', nargs='*', default=[], help=', '.join(MAPS))
    p.add_argument('--load', action='store_true', help='load the data from NOAA')
    o = p.parse_args()
    total = 0.0
    for name in o.names or MAPS:
        entry = MAPS[name]
        part = window(entry)
        n = part[2] * part[3]
        total += 4e-6 * n
        print(f'{name}: {entry[0]}, {part[2]} x {part[3]} points, {4e-6 * n:.1f} MB')
        if o.load:
            h, north, west = cut(entry, part)
            worst, count = check(entry, h, part)
            if worst > 0.01:
                raise ValueError(f'{name}: single points differ by up to {worst:.2f} m')
            write(FOLDER / f'{name}.tif', h, north, west, *part[4][2:])
            print(f'  {np.nanmin(h):.1f} m to {np.nanmax(h):.1f} m, {int(np.isnan(h).sum())} points without a value, {count} single points '
                  f'agree within {worst:.4f} m, file {(FOLDER / (name + ".tif")).stat().st_size / 1e6:.1f} MB')
    print(f'together {total:.1f} MB from {SERVER}')


if __name__ == '__main__':
    sys.path.insert(0, str(FOLDER.parents[1]))
    main()
