# The sea and the scene

A scenario file has five parts: the sea (`ocean`), the scene (`world`), the vehicles (`vehicles`), groups of vehicles (`swarms`) and the light and the camera of the picture (`view`). You can write it with any text editor or draw it in the browser. This chapter is about the first two parts and the last one.

## Change the sea {#sec:change-sea}

\index{ocean (entry)}Everything about the water and the wind stands under `ocean`. {tab:ocean-entries} lists the entries and the chapter with the physics and all options.

@@table ocean-entries small first
Entries of `ocean`.

| Entry | Example | Read more |
|:--|:--|:--|
| `seabed_depth` | `20`, in m; without it the water is deep | {sec:dispersion} |
| `wind` | `{speed: 8, direction_from: 270, gust: natural}` | {tab:wind-options} |
| `waves` | `{hs: 1.5, tp: 6, direction_from: 240}` or `{fetch: 20000}` | {tab:wave-options} |
| `current` | `{speed: 0.5, direction_to: 90}` | {tab:current-options} |
| `surface_effects` | `true` for breaking waves and hits on the bow | {tab:breaking-options} |
| `vehicle_effects` | `false` switches off squat, suction and the waves of ships | {sec:shallow-options} |
| `coast_effects` | `false` lets waves and wind pass over the ground and through structures without a change | {ch:coast} |
| `visibility` | `10`, in m, only for the picture and the camera | {sec:light} |
| `water` | `{depth: [0, 10], temperature: [20, 15], salinity: [36, 37]}`, layers, only for the sensors | {sec:density} |
| `temperature` | `15`, in degrees, the same at all depths, only for the sensors | {sec:density} |
| `air_temperature` | `-8`, in degrees, for cold seas: heavier air and ice from spray | {sec:spray-ice} |
| `ndbc_file` | a file of a wave buoy of NOAA | {sec:wave-options} |
@@

\index{wind sea}\index{swell}A sea of two parts is a list. Here a wind sea from the southwest runs over a long swell from the northwest:

```yaml
ocean:
  seabed_depth: 60
  wind: {speed: 9, direction_from: 230, gust: natural}
  waves:
    - {fetch: 40000, spreading: 2}
    - {hs: 1.2, tp: 12, direction_from: 310, spreading: 15}
  current: {speed: 0.4, direction_to: 180, wind_driven: true}
  surface_effects: true
```

@@example
The program finds 0.94 m and 4.4 s for the wind sea and adds the swell of 1.2 m. The two heights add as squares, so the whole sea has a significant height of 1.52 m.
@@

\index{season}\index{time (entry)}For one of the three real places the entries `place` and `time` are enough. The program then sets waves, wind, temperature, tide and current. A value that you write yourself is used instead of the usual one:

```yaml
place: golden_gate
time: 2027-01-12 01:30       # UTC, or only a month: january
ocean:
  waves: {hs: 4.0}           # a storm; the rest stays as in January
vehicles:
  - {name: boat, model: survey_boat, start: [-200, -2500, 0], heading: 90,
     mission: {type: hold}}
```

{tab:two-seasons} shows how much the date changes.

@@table two-seasons small
Golden Gate at two dates, computed with `climate()`.

| | 12 January, 01:30 UTC | 15 July, 14:00 UTC |
|:--|--:|--:|
| Significant wave height | 2.21 m | 1.22 m |
| Peak period | 13.8 s | 12.3 s |
| Waves from | 269° | 255° |
| Wind | 5.9 m/s from 22° | 5.0 m/s from 295° |
| Water temperature | 11.9 °C | 14.3 °C |
| Water level | 0.34 m | 0.31 m |
@@

\index{seed}The number `seed` decides about everything that is random: the phases of the waves, the gusts and the noise of the sensors. The same number gives the same run. Another number gives another sea with the same statistics.

## Draw a scene in the browser {#sec:editor}

\index{editor}Type `oceantwin edit my_scene.yaml`. The editor opens in the browser. When the file does not exist, it starts with an open sea of 20 m depth and small waves. {fig:photo_editor} shows the editor with a harbour.

@@fig photo_editor
The scene editor with the scenario `harbor_passage`. Left: the list of things that you can place. Middle: the chart. Right: the 3-D view and the form of the selected thing.
@@

The work is simple. Choose a thing in the list on the left and click on the chart. A buoy needs one click, a quay needs two, and a breakwater or a route needs one click for each corner. A floating platform needs one click too. The chart shows it from above with its lines and anchors, and its form has the entries of the mooring ({fig:photo_field}). Drag the points to move them. The form on the right shows all values of the selected thing with their units. After each change the program builds the scene again, and the 3-D view shows it with the same ground and the same calm water as in a later run.

\index{route!check}The editor checks the routes. It warns when a route runs aground, when a vehicle on the surface has less than 1 m of water below its keel, and when a route passes through a structure. The button Run computes the scenario and opens the replay.

The editor writes an ordinary YAML file. The ready scenarios stay as they are: `oceantwin edit harbor_passage` makes a copy in the current folder. Comments of an older file are lost when you save, so the program keeps it with the ending `.bak`. Nobody else in the network can open the page.

@@in edit.py: Editor, problems, to_yaml, handler

## The scene as text {#sec:scene-text}

\index{coast (entry)}\index{island}\index{structures}The same scene is quick to write by hand once you know the few entries of `world`. The shore, islands and the seabed are described in {sec:seabed}, and maps in {ch:ownplace}. Structures form a list. Each has a `type` and a place.

@@table structures small first long
Structures. A line runs from the first to the second point. All lengths in m.

| Type | Place | Values and what the program takes without them |
|:--|:--|:--|
| `buoy` | `at` | `mark` (meaning after IALA, region A), `radius` 1.1 |
| `lighthouse` | `at` | `height` 20, `house` true, `heading` |
| `breakwater` | `points` | `height` 3, `width` 5, `slope` 1.5 |
| `town` | `at` | `radius` 60, `count` 25 houses, `seed` |
| `bridge` | `from`,&nbsp;`to` | `style` girder, cable_stayed or suspension, `clearance` 14, `width` 12, `tower`, `piers`, `traffic` 0.35, `color` |
| `port` | `from`,&nbsp;`to` | `width` 150, `land` right or left, `cranes`, `height` 3.2, `color`, `seed` |
| `quay` | `from`,&nbsp;`to` | `width` 25, `land`, `height` 2.6, `rails` |
| `pier` | `from`,&nbsp;`to` | `width` 3, `height` 1.8, `spacing` 5 |
| `crane` | `at` | `heading`, `lift` 30, `reach` 38, `gauge` 18, `base` 2.6, `color` |
| `containers` | `at` | `heading`, `bays` 4, `rows` 5, `tiers` 4, `base` 2.6, `seed` |
| `warehouse` | `at` | `heading`, `color` |
| `tanks` | `at` | `heading`, `radius` 11, `height` 14, `along` 3, `across` 2 |
| `wind_turbine` | `at` | `hub_height` 90, `rotor` 126, `rpm` 9, `heading` |
| `platform` | `at` | `size` 26, `deck_height` 16, `heading`; it stands on the ground, {ch:offshore} has the floating ones |
| `net_pen` | `at` | `radius` 12.5, `depth` 12 |
| `pipeline` | `points` | `diameter` 0.6 |
| `wreck` | `at` | `length` 38, `beam` 7.5, `heel` 25, `debris` 9, `heading`, `seed` |
@@

\index{solids}Solid parts throw back the rays of sonar, radar and lidar. Walls, quays and breakwaters stop the waves and throw them back ({sec:shelter}, {sec:reflection}). Buildings slow the wind behind them ({sec:wind-shelter}), and a wall pulls a ship that passes close to it ({sec:hull-flow}). The wind turbine has the main dimensions of the 5 MW reference turbine of @jonkman2009.

@@in structures.py: CATALOG; world.py: World.from_config, World

## A small port {#sec:small-port}

\index{example!small port}This is a complete scene with a shore, a breakwater, a quay and a pier. It is one of the examples of this book, `small_port.yaml`. {fig:photo_small_port} shows it.

```yaml
name: small_port
duration: 100
seed: 3
ocean:
  seabed_depth: 14
  visibility: 8
  wind: {speed: 7, direction_from: 200, gust: natural}
  waves: {fetch: 20000}
  current: {speed: 0.2, direction_to: 90}
  surface_effects: true
world:
  coast: {line: [[60, -500], [80, -150], [95, 0], [90, 180], [50, 500]],
          land: left, height: 30, hills: 120, slope: 0.12}
  structures:
    - {type: breakwater, points: [[85, -190], [-40, -170], [-85, -60]],
       width: 6, height: 3.5}
    - {type: quay, from: [70, -90], to: [70, 60], width: 30, land: left}
    - {type: crane, at: [84, -40], heading: 180}
    - {type: warehouse, at: [125, 20], heading: 90}
    - {type: pier, from: [80, 130], to: [15, 130]}
    - {type: lighthouse, at: [-85, -58], height: 12, house: false}
    - {type: buoy, at: [-110, -10], mark: port}
    - {type: buoy, at: [-110, 40], mark: starboard}
    - {type: town, at: [190, -120], radius: 80, count: 25}
view: {focus: survey, sun: 30, sun_from: 230, clouds: 0.35}
vehicles:
  - name: survey
    model: survey_boat
    start: [40, 20, 0]
    heading: 180
    mission: {type: follow, speed: 2.0,
              points: [[40, 20, 0], [-60, 15, 0], [-150, 15, 0]]}
  - name: otter
    model: otter
    start: [30, 90, 0]
    heading: 180
    mission: {type: survey, corner: [-20, 60], length: 60, width: 40,
              spacing: 20, depth: 0}
```

@@fig photo_small_port
The small port in the viewer of the program.
@@

The wind of 7 m/s and 20 km of open water give waves of 0.52 m and 3.2 s. The ground falls from the shore with the slope 0.12, and the depth is 7.9 m in the middle of the basin and 12.2 m outside. When the second point of the route is moved onto the breakwater, the editor says: "The route of survey runs aground at -40 m north, -170 m east."

The survey boat leaves the quay and passes between the buoys. The Otter surveys a field in the basin at the same time. This scene runs slower than real time on a laptop, because every wave is followed around the breakwater and back from the walls. With `coast_effects: false` it is faster, but then the breakwater does not stop the waves.

## Light and camera {#sec:view-entry}

\index{view (entry)}The entry `view` changes the picture and nothing in the physics.

@@table view-entries small first
Entries of `view`.

| Entry | Meaning |
|:--|:--|
| `focus` | name of the vehicle that the camera follows |
| `sun` | height of the sun above the horizon in degrees, below 0 it is night |
| `moon` | light of the moon at night: 1 for a full moon, 0 for none |
| `sun_from` | direction of the sun in degrees |
| `clouds` | share of the sky with clouds, 0 to 1 |
| `white_balance` | below the water: 0 leaves the colours, 1 makes a white plate at 2 m grey |
| `camera` | first place of the camera: `distance` and `height` in m, `angle` in degrees, where 0 is behind the vehicle and 90 on its port side, and `fov`, the height of the picture in degrees |
@@

In the viewer the same things can be changed while the replay runs. The space bar starts and stops the time. The keys 1, 2 and 3 choose the view: beside the vehicle, on board, or the whole area. The key n goes to the next vehicle, and h hides the instruments. The buttons Day and Night change the light, and the slider below them sets the height of the sun.

\index{night}\index{lights}At night the moon stands opposite to the sun, and the vehicles carry the lights of the rules of the road: masthead lights, sidelights and a sternlight, each with its own sector. The entry `lights` of a vehicle says what they tell the others: `underway`, which is the default, `restricted` for a vessel that cannot give way, `anchored`, or `false` for none. The places of the lamps are in the file of the vehicle. Buoys, lighthouses, bridges, ports and platforms have lights of their own. All this changes only the picture: no sensor sees the lights, and Gazebo has no night.
