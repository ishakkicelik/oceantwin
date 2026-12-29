# Your own place

The program has no map of the world. But it reads the two common formats for depth maps, so any area for which you have depths can become a scene.

## Where to get depths {#sec:depth-sources}

\index{GEBCO}\index{EMODnet}Three free sources cover most needs. The map of GEBCO covers all oceans with one point every 15 seconds of arc, about 450 m, and is in the public domain [@gebco2025]. The map of EMODnet covers the seas around Europe with one point about every 115 m under the licence CC BY 4.0 [@emodnet2024]. NOAA has fine models of the coasts of the United States like the three in this book [@ncei]. Many countries, ports and universities have surveys of their own.

A grid step of 450 m is good for the open sea. It is useless for a harbour, because the harbour is smaller than one step. Between two points the program draws a straight line. A rock, a wreck or a dredged channel between them is not there.

## Read the map {#sec:own-map}

\index{terrain!from a file}\index{GeoTIFF}\index{ESRI ASCII grid}The file must be an ESRI ASCII grid (`.asc`) or a GeoTIFF (`.tif`) with north at the top. One entry is enough:

```yaml
world:
  terrain: {file: my_bay.tif, origin: [41.02, 29.01], size: 6000}
```

@@table terrain-entries small first
Entries of `terrain`.

| Entry | Meaning | Without the entry |
|:--|:--|:--|
| `file` | the map, beside the scenario | |
| `origin` | the point of the map that becomes (0, 0): latitude and longitude, or east and north in m if the map is in metres | the middle |
| `size` | size of the part around the origin in m, one number or north and east | the whole map |
| `spacing` | distance of the points in the program in m | as in the file, at most about 1500 points on the longer side |
| `missing` | height of cells without a value in m | 3, so they are land |
| `depth_positive` | `true` when the file has depths instead of heights | `false` |
| `water_level` | height of the water in the map in m, for tide or another zero | 0 |
@@

\index{resampling}The program changes degrees into metres with {eq:metres} and computes the heights on its own grid with bilinear interpolation. Where its grid is coarser than the file, it takes means, so that single peaks do not disappear by chance.

Bridges, quays, buoys and all other structures go on top of the map as usual. Waves come in from the open sides and follow {ch:coast} with these depths. The entry `seabed_depth` of the ocean should be the depth where the waves come in.

@@in world.py: Terrain.read, _resample, _read_ascii, _read_tiff

## A complete example {#sec:own-map-example}

This script writes a small map of an invented bay. In practice you have a file from a survey instead. The format shows what an ASCII grid looks like: six lines with the size and the place, then one line for each row from north to south.

```python
import numpy as np

cell = 10.0                                   # m
north, east = np.meshgrid(np.arange(1000, -1001, -cell),
                          np.arange(-1000, 1001, cell), indexing='ij')
shore = 600.0 - 250.0 * np.cos(np.pi * north / 1000.0)
height = np.clip(-0.02 * (shore - east), -14.0, 12.0)
shoal = 9.0 * np.exp(-((north - 150)**2 + (east - 60)**2) / 120.0**2)
height = np.minimum(height + shoal, np.where(height > 0, height, -1.5))

with open('my_bay.asc', 'w') as f:
    f.write(f'ncols {height.shape[1]}\nnrows {height.shape[0]}\n')
    f.write(f'xllcenter 500000\nyllcenter 4540000\ncellsize {cell}\n')
    f.write('nodata_value -9999\n')
    np.savetxt(f, height, fmt='%.2f')         # first the northern row
```

The scenario beside it has the name `my_bay.yaml`:

```yaml
name: my_bay
duration: 190
seed: 1
ocean:
  seabed_depth: 14
  waves: {hs: 0.4, tp: 4, direction_from: 270}
  wind: {speed: 5, direction_from: 270}
world:
  terrain: {file: my_bay.asc, water_level: 0.3}
vehicles:
  - name: boat
    model: survey_boat
    start: [-60, -120, 0]
    sensors: {multibeam: {}}
    mission: {type: follow, speed: 2.0,
              points: [[-60, -120, 0], [120, -20, 0], [150, 120, 0]]}
```

@@example
The route leads over the shoal. `oceantwin run my_bay.yaml` ends after 175 s and prints `under_keel_min_m 1.256`: at the shallowest place there are only 1.3 m of water below the keel. With `water_level: 0.3` the shoal lies 1.8 m below the surface, and the survey boat has a draft of 0.28 m. The rest is taken by the waves, the pitch and the squat of 1.6 cm.
@@

Look at the scene with `oceantwin edit my_bay.yaml` before a long run. The editor shows the depth lines and warns when a route runs aground.

## With tide and seasons {#sec:own-climate}

\index{climate!own}The entries `place` and `time` work for your own place as soon as the program knows its climate. Add it to the file `maps/places.yaml` in the form of the three others, or give it in Python:

```python
from oceantwin_core.places import places, climate

places()['my_bay'] = {
    'title': 'My bay', 'map': 'my_bay.asc', 'zero': 0.0,
    'depth': 14, 'visibility': 6,
    'hs': [0.9, 0.9, 0.8, 0.6, 0.5, 0.4, 0.4, 0.4, 0.5, 0.6, 0.8, 0.9],
    'tp': [5.5, 5.5, 5.2, 4.8, 4.5, 4.2, 4.2, 4.2, 4.5, 4.8, 5.2, 5.5],
    'waves_from': [270] * 12,
    'wind': [6, 6, 5, 5, 4, 4, 4, 4, 4, 5, 5, 6], 'wind_from': [280] * 12,
    'temperature': [9, 9, 10, 12, 16, 20, 23, 24, 22, 18, 14, 11],
    'tide': {'constants': {'M2': [0.4, 30.0], 'S2': [0.12, 65.0]}}}

ocean, level = climate('my_bay', '2027-07-15 14:00')
```

Every list has twelve means from January to December. The numbers above are invented. For a real place take the means of a buoy or of a weather model, and the harmonic constants of the nearest tide gauge. The constants need the phase against Greenwich in degrees and the amplitude in m. Hydrographic offices publish them.

@@in places.py: places, climate
