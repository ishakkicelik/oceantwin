# The first run

At the end of this chapter you have run a ready scenario, looked at it in the browser, and written a scenario of your own.

## Start {#sec:start}

\index{installation}You need Python 3.10 or newer. Open a terminal in the main folder of the project and install the core:

```bash
pip install -e oceantwin_core
oceantwin list
```

The option `-e` leaves the files where they are, so every change that you make in them works at once. The second command shows the names of all vehicles and scenarios. When the terminal does not find `oceantwin`, write `python -m oceantwin_core` instead. The program needs only NumPy, PyYAML and Pillow, and `pip` gets them by itself. It is free software under the MIT licence, so you may use and change it, also in a product. Now run a scenario and look at it:

```bash
oceantwin view rov_inspection
```

\index{viewer}The program computes 150 s of a dive with the BlueROV2 and opens the result in the browser. This takes about five seconds. The page is one single file, `rov_inspection.html`. It needs no server and no network, so you can send it to somebody. Drag with the mouse to look around, and use the bar at the bottom to go back and forth in time.

Larger scenes need more time. `oceantwin view usv_harbor_patrol` takes about half a minute for five minutes of a patrol of the Otter. `oceantwin view harbor_passage` shows two ships in a bay with a port, a bridge and a breakwater. It takes about a minute and a half to compute, because the program follows the waves around the breakwater and back from the walls. {fig:photo_survey_boat} is a view from this scene.

@@fig photo_survey_boat
The survey boat in the scenario `harbor_passage`, in the viewer of the program.
@@

@@table commands small first
The commands of the program. `oceantwin run --help` shows the options of one of them.

| Command | What it does |
|:--|:--|
| `oceantwin list` | shows all vehicles and scenarios |
| `oceantwin run NAME` | runs a scenario and prints the results |
| `oceantwin view NAME` | runs it and opens it in the browser |
| `oceantwin edit FILE` | opens the scene editor ({sec:editor}) |
| `oceantwin benchmark NAME --seeds 5` | runs it in five different seas and prints a table |
| `oceantwin benchmark imazu` | runs the encounters of ships ({sec:colregs}); `fields` tests planners, `swarm` tests swarms and `rov` compares controllers of an ROV |
| `oceantwin identify FILE` | compares an ROV model with a recording ({sec:identify}) |
| `oceantwin roll MODEL` | finds how a boat rolls and which waves are dangerous ({sec:safe-region}), or reads a roll test ({sec:roll-test}) |
| `oceantwin hull FILE.stl --draft 2.95` | measures the drawing of a ship's hull and prints the entries for its file ({sec:hull-drawing}) |
| `oceantwin platform FILE` | prints weight, periods and mooring lines of a floating platform ({sec:own-platform}) |
| `oceantwin gazebo NAME -o FOLDER` | writes the world for Gazebo ({ch:ros}) |
| `oceantwin ardupilot FILE` | prepares a run with ArduPilot ({sec:ardupilot}) |
@@

@@in cli.py: main, run, view, benchmark

## A scenario of your own {#sec:own-scenario}

\index{scenario}\index{YAML}Write this text into a file with the name `first.yaml`:

```yaml
name: first
duration: 150
seed: 1
ocean:
  seabed_depth: 15
  wind: {speed: 8, direction_from: 270, gust: natural}
  waves: {fetch: 5000}
  current: {speed: 0.3, direction_to: 90}
vehicles:
  - name: boat
    model: otter
    start: [0, 0, 0]
    navigation: sensors
    mission: {type: follow, speed: 1.2,
              points: [[60, 0, 0], [60, 40, 0], [0, 40, 0]]}
```

It says: the water is 15 m deep. The wind comes from the west with 8 m/s, and it had 5 km of open water to make waves. A weak current goes to the east. An Otter drives along three sides of a rectangle and must find its way with its own sensors. Run it:

```bash
oceantwin run first.yaml
```

@@table first-result small
The output of `oceantwin run first.yaml` and what it means.

| Output | Value | Meaning |
|:--|--:|:--|
| `finish_time_s` | 127.340 | the last point was reached at this time |
| `path_error_rms_m` | 0.723 | distance from the path, root mean square |
| `path_error_max_m` | 2.334 | the largest distance, here in a corner |
| `navigation_error_rms_m` | 0.321 | difference between the estimated and the true position |
| `navigation_error_max_m` | 0.881 | the largest difference |
| `slam_max_kN` | 0.103 | the strongest hit of the bow on the water |
@@

\index{results}With `--save results` the program writes one CSV file for each vehicle, with a row for every 0.1 s, and the numbers above in the file `metrics.json`. With `--plot track.png` it draws the track. For the plot you need matplotlib.

When you make a mistake in the file, the program tells you which entry it does not know and which entries are possible. A wrong name such as `heding` gives the message `unknown entries ['heding'] in a vehicle. Did you mean 'heading'?` and a list of all names that are allowed. When a vehicle runs aground or into a wall, the program goes on, but it prints a warning at the end.

@@in scenario.py: load_scenario, run_scenario, Result, Result.save

## The same in Python {#sec:python-run}

A scenario is a dictionary in Python. You can read it from a file, change it and run it. This script tries three winds:

```python
import numpy as np
from oceantwin_core.scenario import load_scenario, run_scenario

for wind in (4, 8, 12):
    cfg = load_scenario('first.yaml')
    cfg['ocean']['wind']['speed'] = wind
    result = run_scenario(cfg)
    boat, m = result.vehicles['boat'], result.metrics['boat']
    roll = np.degrees(boat['euler'][:, 0])
    print(wind, m['path_error_rms_m'], roll.std())
```

@@table first-winds small
The result of the script. The wave height follows from the wind and the 5 km of open water ({sec:wind-sea}).

| Wind (m/s) | Significant wave height (m) | Mean distance from the path (m) | Roll, standard deviation (deg) |
|--:|--:|--:|--:|
| 4 | 0.15 | 0.61 | 2.5 |
| 8 | 0.30 | 0.72 | 3.6 |
| 12 | 0.44 | 0.81 | 4.9 |
@@

`result.vehicles` has the complete history of every vehicle: `time`, `position`, `euler`, `nu` (the six velocities), `command` and `estimate`. From here on you can do your own plots and your own statistics.
