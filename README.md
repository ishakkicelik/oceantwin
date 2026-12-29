<div align="center">

<a href="https://ishakkicelik.github.io/oceantwin/"><img src="media/banner.jpg" alt="OceanTwin: simulator and digital twin for underwater robots, survey boats and ships" width="100%"></a>

[![tests](https://github.com/ishakkicelik/oceantwin/actions/workflows/tests.yml/badge.svg)](https://github.com/ishakkicelik/oceantwin/actions/workflows/tests.yml)
[![license: MIT](https://img.shields.io/badge/license-MIT-257de0)](LICENSE)
[![DOI of the program](https://img.shields.io/badge/program-10.5281%2Fzenodo.25706613-257de0)](https://doi.org/10.5281/zenodo.25706613)
[![DOI of the book](https://img.shields.io/badge/book-10.5281%2Fzenodo.25706568-f47230)](https://doi.org/10.5281/zenodo.25706568)

[**Open the demo**](https://ishakkicelik.github.io/oceantwin/) ·
[Short guide](book/OceanTwin_Guide.pdf) ·
[Book](book/OceanTwin_Book.pdf) ·
[Manual](manual/README.md) ·
[Pictures and videos](manual/gallery.md)

<a href="https://ishakkicelik.github.io/oceantwin/"><img src="media/moving/harbor_ship.webp" alt="A container ship of 175 m passes below a bridge in front of a port" width="100%"></a>

</div>

You write a short text file: which sea, which vehicles, what they should do. OceanTwin calculates the waves, the wind and the current, moves every vehicle in them, gives each one its sensors with their errors, and shows the run in your browser. Then you can put your own controller, planner or sensor in the place of ours.

The core needs only Python, NumPy, PyYAML and Pillow and runs on Windows and Linux. With ROS 2 Jazzy the same vehicles and sensors are topics, and Gazebo Harmonic shows them.

## See it move

| | |
|---|---|
| [![An ROV with eight thrusters](media/moving/rov_inspection.webp)](manual/features.md#vehicles) | [![A boat looks for a way between piles](media/moving/find_a_way.webp)](manual/features.md#a-planner-that-finds-its-own-way) |
| **An ROV inspects a wall** and steers with what its sensors tell it. [Vehicles](manual/features.md#vehicles) | **A boat finds its way.** White lines are ways that it thinks about. [Planner](manual/features.md#a-planner-that-finds-its-own-way) |
| [![A boat scans a floating wind turbine](media/moving/turbine_inspection.webp)](manual/platforms.md) | [![A robot follows an anchor chain](media/moving/mooring_inspection.webp)](manual/platforms.md) |
| **A boat scans a floating wind turbine** of 5 MW with its lidar. [Platforms](manual/platforms.md) | **A robot looks for a slack anchor chain** below a drilling platform. [Platforms](manual/platforms.md) |
| [![Six boats search an area](media/moving/swarm_search.webp)](manual/features.md#control-and-navigation) | [![Water runs over the deck of a supply vessel](media/moving/water_on_deck.webp)](manual/features.md#water-on-deck) |
| **Six boats share a search area** by radio. When one fails, the others take its lane. [Swarms](manual/features.md#control-and-navigation) | **Water runs over the deck** of a supply vessel in high waves, in Gazebo. [Water on deck](manual/features.md#water-on-deck) |

[![A container ship in front of the port at night](media/night_harbor.jpg)](manual/features.md#night-and-lights)

**Night is new.** Ships carry the lights of the rules of the road, buoys flash, and the port is lit. Press Night in any run. It is newer than release 0.1.0, so install it from the repository. [Night and lights](manual/features.md#night-and-lights)

Eight finished runs open in the browser without installing anything: [**demo**](https://ishakkicelik.github.io/oceantwin/). More is in the [gallery](manual/gallery.md).

## Start

```
pip install https://github.com/ishakkicelik/oceantwin/releases/download/v0.1.0/oceantwin_core-0.1.0-py3-none-any.whl
oceantwin view rov_inspection
```

The first line downloads 26 MB. The second one calculates a dive in about five seconds and opens it in the browser. When Windows does not find `oceantwin`, write `python -m oceantwin_core` instead.

**Now your own.** Save this as `first.yaml`. A place is `[north, east, down]` in metres:

<table><tr><td>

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
    mission:
      type: follow
      points: [[60, 0, 0], [60, 40, 0], [0, 40, 0]]
      speed: 1.2
```

</td><td width="50%">

![The boat of first.yaml after one minute](book/figures/guide_first.jpg)

</td></tr></table>

```
oceantwin view first.yaml
```

The [short guide](book/OceanTwin_Guide.pdf) goes on from here to a test of your own in 31 pages. ROS 2, Gazebo, Docker and the whole repository are in [Installation](manual/install.md).

## What do you want to do?

| I want to | Type or open | Read |
|---|---|---|
| see what is there | `oceantwin list` | [What is inside](manual/features.md) |
| draw a harbor and routes with the mouse | `oceantwin edit my_harbor.yaml` | [Places and maps](manual/places.md) |
| test my controller, sensor or planner | `controller: {code: my_file.py:MyClass}` | [Test your own code](manual/own_code.md) |
| train a policy with Gymnasium | [examples/learn_to_reach.py](examples/learn_to_reach.py) | [Test your own code](manual/own_code.md#a-policy-that-learns) |
| connect my ROS 2 nodes | `ros2 launch oceantwin_ros sim.launch.py scenario:=fleet` | [Installation](manual/install.md#ros-2-and-gazebo), [ROS 2 node](manual/own_code.md#a-ros-2-node) |
| let the real ArduPilot steer | `oceantwin ardupilot examples/ardupilot_boat.yaml` | [Test ArduPilot](manual/ardupilot.md) |
| use my own ROV | `oceantwin identify dive.csv --model bluerov2_heavy` | [Fit the model to your own ROV](manual/fit_your_rov.md) |
| use my own ship | `oceantwin hull my_ship.stl --draft 2.95` | [Your own ship](manual/features.md#your-own-ship-from-its-drawing) |
| design a floating platform with its lines | `oceantwin platform oc4_semi --wind 11.4` | [Platforms and moorings](manual/platforms.md) |
| sail at a real place | `oceantwin view golden_gate` | [Real places](manual/places.md#real-places) |
| know how a boat rolls and when it turns over | `oceantwin roll supply_vessel` | [Stability](manual/features.md#stability-and-capsize) |

![The vehicles, not to the same scale](media/vehicles.jpg)

*Some of the vehicles, not to the same scale. Picture made in Blender with the same shapes that the simulator shows.*

## How it works

<img src="media/figures/idea_parts.png" alt="The parts of the program and the data between them" width="640">

Everything begins with the scenario. The waves that you see are the waves that move the vehicles. The digital twin runs beside a vehicle, estimates the current and finds a thruster that has failed. The [book](book/OceanTwin_Book.pdf) has all formulas with their sources.

## How far can you trust it?

We compared the parts with printed values, exact solutions and measurements, and turned the comparisons into tests that run on Windows and Ubuntu. [VERIFICATION.md](VERIFICATION.md) has the results. Some examples:

| Part | Compared with | Difference |
|---|---|---|
| Turning circle of the container ship | figures of Son and Nomoto (1981) | 3 m in 960 m |
| Resistance of a ship | example of Holtrop and Mennen (1982) | 1.1 % |
| Force of the 5 MW wind turbine | report of NREL (2009) | 2 %, 5 % at the rated wind |
| Tide at three places | predictions of NOAA | 1.2 cm |
| Resistance in level ice | 6 tests in an ice tank, printed by Fan et al. (2019) | 5.4 % |
| Velocity of a real BlueROV2 Heavy after 1 s, model fitted to it | recordings in a tank | 0.05 to 0.08 m/s |

![Power, force and pitch of the wind turbine next to the report of NREL](media/figures/offshore_turbine.png)

*The wind turbine of 5 MW: the line is the program, the dots are the report of NREL (2009).*

[How we checked it](manual/checks.md) has all of them, also those that fit badly.

**And where not:**

- Only one vehicle, the BlueROV2 Heavy, was compared with recordings of a real vehicle. The published coefficients did not fit it well, so fit the model to your own.
- The waves are linear. This is not a flow solver (CFD).
- The platforms are for a first design and for testing robots. They do not replace the calculations that a class society asks for.
- Some numbers of sensors and materials are assumed. The files say which ones.
- The ROS 2 and Gazebo packages are new and were tested on one computer only, with Ubuntu 24.04 in WSL 2.
- No map here is a chart. Do not use them for navigation.

The complete list is in [Limits](manual/limits.md).

## What is in this repository

| Folder | Content |
|---|---|
| [oceantwin_core](oceantwin_core) | the simulator, the viewer and the scene editor, without ROS |
| [oceantwin_ros](oceantwin_ros), [oceantwin_msgs](oceantwin_msgs), [oceantwin_gazebo](oceantwin_gazebo) | the packages for ROS 2 and Gazebo |
| [manual](manual/README.md) | the pages behind this one, with pictures |
| [book](book) | the book (312 pages) and the short guide (31 pages), with their text, figures and examples |
| [examples](examples) | own controller, sensor, planner, learning, ArduPilot, camera |
| [docs](docs) | the pages of the demo |
| [media](media) | pictures and videos, with the scenario of each one |
| [tools](tools), [verification](verification) | how everything was made and checked |

## How to cite

| | DOI |
|---|---|
| The program, version 0.1.0 | [10.5281/zenodo.25706613](https://doi.org/10.5281/zenodo.25706613) |
| The book | [10.5281/zenodo.25706568](https://doi.org/10.5281/zenodo.25706568) |

[CITATION.cff](CITATION.cff) has the same for reference managers. On GitHub, use *Cite this repository* on the right.

## Development credits

| Contributor | Role |
|---|---|
| **[Ismail Hakki Celik](https://github.com/ishakkicelik)** | Lead developer and copyright holder of OceanTwin, author of the book |
| **Claude** (Anthropic) | AI assistance with visualization and testing |

## License and help

| | License | It means |
|---|---|---|
| Program, vehicles, hull designs, pictures and videos | [MIT](LICENSE) | use it and change it, also in a product, and keep the copyright line |
| Text and figures of the book and the guide | [CC BY 4.0](book/LICENSE.md) | share it and change it, and name the author |
| What comes from others | [THIRD_PARTY.md](THIRD_PARTY.md) | every source with its own license |

Something is wrong, or a vehicle is missing? Open an [issue](https://github.com/ishakkicelik/oceantwin/issues). [CONTRIBUTING.md](CONTRIBUTING.md) says how to add something of your own.

## Acknowledgments

I began developing OceanTwin while studying the motion and control of the BlueROV2. I thank my advisor, Dr. Jeffrey M. Falzarano of the Department of Ocean Engineering at Texas A&M University, for his guidance on that work.

I also thank the Ministry of National Education of the Republic of Türkiye (MEB) for supporting my graduate studies through the 1416 Scholarship Program.

## Models and sources

The equations of motion follow Thor I. Fossen’s *Handbook of Marine Craft Hydrodynamics and Motion Control*. Several vehicle models use parameters from the [Marine Systems Simulator (MSS)](https://github.com/cybergalactic/MSS). The RexROV 2 model comes from the [UUV Simulator](https://github.com/uuvsimulator/rexrov2). I designed the hulls of NIVALIS and ARTEMIS 56 for OceanTwin.

The path planner implements model predictive path integral control (MPPI) as described by [Williams et al.](https://arxiv.org/abs/1707.02342). The work of [Coates et al. on searching for drifting objects](https://arxiv.org/abs/2606.12019) inspired the way OceanTwin displays the candidate trajectories.

[THIRD_PARTY.md](THIRD_PARTY.md) lists the sources and their licenses.
