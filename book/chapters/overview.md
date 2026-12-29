# What the program is

\index{OceanTwin}OceanTwin is a simulator of the sea and of the vehicles in it. You describe a scene in a text file: the wind, the waves, the coast, a few vehicles and their tasks. The program then computes how everything moves, step by step, with the formulas of this book. You can look at the result in a browser, read it as numbers, or connect your own program and steer a vehicle yourself.

It is also a digital twin. One part of the program runs beside a vehicle, gets the same commands, and finds out what is wrong when the vehicle does not behave as the model says ({ch:twin}).

## What it is good for {#sec:purpose}

A test at sea is expensive, and the sea is never the same twice. In the simulator you can repeat a storm as often as you like, break a thruster at a chosen second, and know the true position of the vehicle at every moment. So the program is made for three kinds of work.

**Testing a control or navigation program.** It gets noisy sensor data and gives commands, as on the real vehicle. The same waves come again with the same seed, so two controllers can be compared fairly.

**Planning.** A mission in a strong current, below a bridge, beside a wind turbine, or in shallow water can be tried before the vehicle goes into the water.

**Learning and teaching.** The code is plain Python. Every formula is in a small function that you can call alone.

Fifteen vehicles come with the program. Six are underwater robots: the BlueROV2 with six or with eight thrusters, the working robot RexROV 2, the robot Eelume that bends like a snake, and the torpedo-shaped AUVs REMUS 100 and LAUV. There is a small AUV for swarms, too. On the surface there are three boats without crew from 2 to 9 m, two supply vessels, a container ship, a yacht and an icebreaker. Some of them follow real vehicles, others are published examples, and four are our own designs that nobody has built. {ch:vehicles} describes all of them, and {ch:ownvehicle} shows how to add another one. There are also four floating platforms with their moorings, two of them with a wind turbine ({ch:offshore}).

## The parts and how they work together {#sec:parts}

{fig:idea_parts} shows the parts. Everything begins with the scenario, one file in the format YAML. It creates the world with its sea, and the vehicles.

@@fig idea_parts
The parts of the program. Black arrows are data that flow in every step. The twin in magenta is optional.
@@

\index{time step!order of work}In each time step, which is 0.02 s unless the scenario says otherwise, the program does the following for every vehicle:

1. The sensors whose turn it is read the true state and add their errors.
2. The navigation filter makes an estimate of the position and the velocity from the readings. Without a filter the vehicle knows the truth.
3. Every 0.05 s the twin compares the vehicle with its model, and the autopilot computes new commands.
4. The actuators move toward these commands.
5. The forces of the water, the wind, the waves, the actuators, the ground and the other vehicles are added up, and the equation of motion gives the state after the step.

\index{seed}All random things, such as the phases of the waves, the gusts and the noise of the sensors, come from one number, the `seed`. The same scenario with the same seed gives the same result on each run. All vehicles are in the same sea: the wave that lifts the ship also reaches the small boat a moment later.

@@in agent.py: Agent, Agent.step; scenario.py: run_scenario; simulator.py: Simulator.step

## The folders {#sec:folders}

@@table folders small
Where to find what.

| Folder | Content |
|:--|:--|
| `oceantwin_core/oceantwin_core` | the program itself: sea, vehicles, sensors, control, twin |
| `oceantwin_core/oceantwin_core/config` | one YAML file for each vehicle |
| `oceantwin_core/oceantwin_core/scenarios` | the ready scenarios |
| `oceantwin_core/oceantwin_core/maps` | depth data and climate of the real places |
| `oceantwin_core/oceantwin_core/viewer` | the picture in the browser and the scene editor |
| `oceantwin_core/test` | the tests ({ch:checks}) |
| `oceantwin_ros`, `oceantwin_msgs`, `oceantwin_gazebo` | the packages for ROS 2 and Gazebo ({ch:ros}) |
| `examples` | small programs that you can copy and change |
| `tools` | scripts that made the maps, the climate data and the reference data, and `verify.py`, which runs all tests |
| `verification` | the records of the last tests |
| `docker` | a Dockerfile for the core and for ROS 2 with Gazebo |
@@

The core needs Python 3.10 or newer, NumPy, PyYAML and Pillow. It runs on Windows and Linux. ROS 2 and Gazebo are needed only when you want to connect ROS nodes or see camera pictures.

@@fig photo_harbor
The scenario `harbor_passage` in the viewer of the program. A container ship passes the port. The waves in the picture are the waves that move the ships.
@@

## What it is not {#sec:not}

The program does not solve the flow around a hull. It uses formulas and tables that others have measured or computed, and this makes it fast. On our laptop the single boat of the scenario `usv_harbor_patrol` runs about 12 times as fast as real time, the two vehicles of `golden_gate` five times, and the twelve of `swarm_school` four times. When the shape of a hull or the pressure on a plate is the question, you need a program for fluid dynamics. {ch:limits} lists what is missing.
