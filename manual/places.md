[Manual](README.md) · [OceanTwin](../README.md)

# Places and maps

## Draw a scene

![The scene editor](../media/editor.jpg)

`oceantwin edit` opens a chart. Click to place a coast, a bridge, a port, buoys, vehicles and routes, drag them, and see the result in 3-D at once. The editor warns when a route runs aground or through a structure. It saves a plain YAML file.

## Places that come with it

| Scenario | Place |
|---|---|
| `harbor_passage` | a bay with an island, a container port, a breakwater, a cable-stayed bridge and marked fairway |
| `narrow_channel` | a narrow channel with ships that meet |
| `dock` | a dock between two quays, with a warehouse that keeps the wind away |

![The bay and its harbor in Gazebo](../media/gazebo_bay_harbor.jpg)

These three are invented, so you can change them as you like: `oceantwin edit harbor_passage` opens a copy with the bay and its harbor, put your own vehicle there.

## Real places

| Scenario | Place | Size | Tide, tidal current |
|---|---|---|---|
| `golden_gate` | Golden Gate, San Francisco, with the bridge | 12 x 8 km | yes, yes |
| `monterey_canyon` | the head of Monterey Canyon, California | 10 x 10 km | yes, no |
| `maui` | Lahaina, Maui, Hawaii | 10 x 10 km | yes, yes |

The depths are measured, one point every 10 m, from NOAA. With a date the sea of that season follows:

```yaml
place: golden_gate
time: 2027-07-15 14:00     # UTC, or only the month: july
ocean:
  waves: {hs: 3.0}         # what you write here goes before the usual value
```

Waves, wind and water temperature are the means of several years for that part of the year. They come from buoys of NOAA. Off Maui, waves and wind come from models of the University of Hawaii. Tide and tidal current are calculated for the hour. `waves: null` or `current: {tidal: false}` switches a part off.

The clearness of the water and the look of the ground are assumed. The tidal current is measured at one point and the same everywhere on the map. The maps were made from 2007 to 2012, and sand moves. **Do not navigate with them.**

![A container ship on its way to the Golden Gate Bridge, in Gazebo](../media/gazebo_golden_gate.jpg)

![Monterey Canyon and Maui in Gazebo, above and under water](../media/gazebo_monterey_maui.jpg)

## Use your own place

OceanTwin brings no map of the whole world. Take the depth map of your own area, as ESRI ASCII grid (`.asc`) or GeoTIFF (`.tif`), and put it into the scene:

```yaml
world:
  terrain: {file: my_bay.tif, origin: [41.02, 29.01], size: 6000}   # latitude, longitude, metres
```

The origin becomes the point (0, 0) of the scene, and the GNSS messages in ROS 2 use it. Bridges, quays and buoys go on top of the map as usual. Cells without a value count as land, change it with `missing: -20`. If the file has positive depths, add `depth_positive: true`. Add the tide with `water_level: 1.2`.

Free maps: [GEBCO](https://www.gebco.net/data-products-gridded-bathymetry-data/gebco2025-grid) covers all oceans with a point every 15 arc-seconds (about 450 m), public domain. [EMODnet](https://emodnet.ec.europa.eu/en/emodnet-bathymetry-dtm-2024-release) covers the seas around Europe with a point about every 115 m, CC BY 4.0. Between two points the ground is a straight line, so rocks and wrecks are missing. Do not navigate with it.
