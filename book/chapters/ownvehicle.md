# Your own vehicle

A vehicle is a text file. To add one you write such a file and give its name in the scenario. No line of Python is needed as long as the vehicle fits one of the five types. Floating platforms have a file of their own kind, and {sec:own-platform} shows it.

## Change a ready vehicle {#sec:change-vehicle}

\index{vehicle file}The files of the ready vehicles are in the folder `oceantwin_core/oceantwin_core/config`. The quickest way to a new vehicle is a copy. Take `survey_boat.yaml` or `otter.yaml` into your own folder, give it another name and change what is different: more mass, a stronger propeller, another draft. Then name the file in the scenario:

```yaml
vehicles:
  - {name: boat, model: my_boat.yaml, start: [0, 0, 0]}
```

The path of this file counts from the folder in which you type the command.

In Python you can also change single values of a ready vehicle, for example for a study with ten different drafts:

```python
from oceantwin_core.vehicles import load_vehicle

for draft in (0.24, 0.28, 0.32):
    boat = load_vehicle('survey_boat', draft=draft)
    print(draft, round(boat.mass), round(boat.gm, 2))
```

It prints 564 kg and 0.64 m, 658 kg and 0.51 m, 752 kg and 0.41 m. The deeper boat is heavier, and its metacentric height is smaller.

@@in vehicles.py: load_vehicle, load_config, available_vehicles

## Choose the type {#sec:vehicle-types}

@@table vehicle-types small first
The types of vehicles and what their files need.

| `type` | For | What the file needs |
|:--|:--|:--|
| `rov` | robots with fixed thrusters in any arrangement | mass, inertia, added mass and drag for six directions, and the place, direction and strength of each thruster |
| `auv` | torpedo-shaped AUVs with one propeller and fins | length, diameter, the curve of the propeller, area of the fins |
| `usv` | catamarans with two propellers | size and distance of the hulls, mass, load, thrust of the propellers |
| `ship` | single hulls with tunnel thrusters and drives that turn | main dimensions, form coefficients, thrusters |
| `rudder_ship` | ships with fixed propellers and rudders behind them | as for `ship`, and the form of the hull, the power and the rudders. {sec:hull-drawing} shows how to get the form |
| `snake` | robots with links and joints | length, mass and drag of each link, the joints and the thrusters |
| `container_ship` | the S175 only | its coefficients belong to this one hull |
@@

The type `ship` needs the least data, because the program estimates the added mass, the stiffness and the damping from the main dimensions with the formulas of {ch:motion}. The type `usv` does the same when the file has no entry `hydrodynamics`. So if you start from `otter.yaml`, delete this entry, `table_payload`, `damping_ratios` and `quadratic_damping`, because their numbers belong to the Otter alone. For an ROV there is no such shortcut. Its drag depends on frames, cables and floats and has to be measured or taken from a paper.

An outboard engine or a pod is a drive that turns, so it fits `ship` with an entry `max_angle_deg`. A rudder is something else. It needs water that flows past it, so it does almost nothing when the ship stands still. For ships with rudders take `rudder_ship`. It works with one propeller and one rudder, too, but its standard numbers are those of a ship with two of each.

## From a data sheet {#sec:data-sheet}

\index{example!work boat}\index{data sheet}Take a work boat of 10 m. The data sheet gives the length of 10.0 m, the beam of 3.2 m, the draft of 0.7 m, the displacement of about 10 t and the speed of 4.5 m/s. It has one steerable drive at the stern and a small bow thruster. The boat is invented for this example. This is the complete file `workboat.yaml`:

```yaml
name: workboat
type: ship
size: [10.0, 3.2, 1.6]               # length, beam, height of the hull in m
draft: 0.7
block_coefficient: 0.45
waterplane_coefficient: 0.78
center_of_gravity: [-0.3, 0.0, -0.25]    # forward, starboard, down in m
center_of_flotation: -0.3
gyration_radii: [1.1, 2.5, 2.5]      # 0.35 B and 0.25 L
time_constants: [15.0, 10.0, 1.2]    # surge, sway, yaw in s
damping_ratios: [0.3, 0.15, 0.3]     # heave, roll, pitch
damping_at_speed: clarke
crossover_speed: 0.7
max_speed: 4.5                       # m/s with full thrust
thrusters:
  - {name: bow, type: tunnel, position: [3.8, 0.0], max_thrust: 900.0,
     max_rpm: 1800, depth: 0.4, radius: 0.12}
  - {name: stern, type: azimuth, position: [-4.8, 0.0], max_thrust: 5000.0,
     max_rpm: 1200, max_angle_deg: 35.0, depth: 0.6, radius: 0.22}
thruster_time_constant: 0.3
azimuth_rate_deg: 30.0
windage: {frontal_area: 5.0, lateral_area: 13.0, height: 0.8, offset: 0.3}
control:
  yaw_bandwidth: 0.8
  speed_bandwidth: 0.4
  position_bandwidth: 0.25
  max_yaw_rate: 0.12
  lookahead: 30.0
  acceptance_radius: 6.0
  cruise_speed: 3.0
  hold_radius: 5.0
```

@@table data-sheet small first long
How to find the values.

| Entry | Where it comes from |
|:--|:--|
| `block_coefficient` | $C_B = \nabla/(L\,B\,T)$ with the volume $\nabla$, mass over density |
| `waterplane_coefficient` | area of the waterline over $L\,B$; 0.75 for a pointed boat, 0.8 for a full ship |
| `center_of_gravity` | from the middle of the waterline; the third value is negative above the water |
| `gyration_radii` | without better data 0.35 of the beam for roll, 0.25 of the length for pitch and yaw |
| `time_constants` | how fast the boat loses its speed; guess, then compare with a coasting test |
| `damping_ratios` | 0.15 for roll is a hull with a small keel; better is a test, {sec:roll-test} |
| `crossover_speed` | the speed where quadratic drag takes over from linear drag; we scale 2 m/s of the 83 m ship with the square root of the length |
| `max_speed`, `max_thrust` | together they give the quadratic drag, {eq:ship-resistance} |
| `depth`, `radius` | place and size of the propeller, for the loss of thrust near the surface ({sec:thrust-loss}) |
| `windage` | areas above the water, seen from ahead and from the side, height of their middle and its distance ahead of midships ({sec:wind-load}) |
| `control` | see {sec:first-tests} |
@@

@@in vehicles.py: Ship; hydrodynamics.py: ship_added_mass, clarke_damping

## From a drawing of the hull {#sec:hull-drawing}

\index{hull drawing}\index{STL file}\index{commands!oceantwin hull}If you have designed a ship, you have its drawing. Every program for ship design and for CAD can write the hull as an STL file, a surface of small triangles. The program can measure this file:

```bash
oceantwin hull my_ship.stl --draft 2.95 --speed 4 6 8
```

The drawing must have x forward and z up, in m. For a drawing in mm add `--scale 0.001`. The program prints the entries for the vehicle file. These are the first ones for the hull of ARTEMIS 56:

```yaml
size: [52.5, 10.08, 6.95]
draft: 2.95
block_coefficient: 0.4864
waterplane_coefficient: 0.7964
entrance_length: 21.9
center_of_flotation: -3.96
center_of_buoyancy_height: 1.848
```

After them come the righting arm at large angles, the values for the resistance, and the angles that an icebreaker needs. With `--speed` it also prints the resistance of {eq:holtrop} at these speeds. For this hull it is 17.7, 44.7 and 101.1 kN.

All values are integrals over the triangles below the water. With the outward normal $\vect n$ and the draft $T$ the volume is, for example,

$$ {#eq:hull-volume}
V = \int_S (z-T)\,n_z\,dS
$$

The plane of the water needs no triangles, because $z-T$ is zero there. The hull may be open at the top. For the righting arm it must be closed with a deck, and without one this entry is missing. For a hull whose exact values are known, the results agree within 0.1 %.

What the drawing cannot tell are the weights, the engine, the propellers and the rudders. You must add them, and the damping of the roll, too.

@@in hullform.py: Hullform, entries

## First tests {#sec:first-tests}

\index{turning circle}Do not start with a long mission. Look at the numbers first, then at two simple manoeuvres. The script `workboat_test.py` in the folder `book/examples` does it:

```python
import numpy as np
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

boat = load_vehicle('workboat.yaml')
print('mass', boat.mass, 'kg, metacentric height', boat.gm, 'm')
print('periods of heave, roll and pitch', boat.periods)

sim = Simulator(boat, dt=0.02)
for k in range(3000):                      # 60 s ahead
    sim.step([0, 1200, 0.0])               # rpm bow, rpm stern, angle (rad)
print('top speed', sim.nu[0])
for k in range(5000):                      # then the drive to 35 degrees
    sim.step([0, 1200, np.radians(-35)])
print('speed in the turn', np.hypot(*sim.nu[:2]))
```

@@example
{fig:own_boat} shows the run. The mass is 10 332 kg, which fits the 10 t of the data sheet. The metacentric height is 1.19 m. The periods of heave, roll and pitch are 1.8, 2.3 and 1.6 s. The boat reaches 4.48 m/s, and in the turn it slows down to 2.26 m/s and sails a circle with a diameter of 20.9 m, about two lengths.
@@

@@fig own_boat
The two manoeuvres with the work boat in calm and deep water.
@@

When one of these numbers is wrong, change the file before you go on. When the mass is wrong, look at the block coefficient. A short roll period and a large metacentric height mean a stiff boat. A higher centre of gravity makes it softer. The program refuses a boat with a negative metacentric height.

\index{controller!tuning}The values under `control` come last. A boat that turns too fast for its drive leaves the path at each corner and swings around the next line. That happened here: with `max_yaw_rate: 0.25` and `lookahead: 18` the boat left the path by 8.1 m at a corner of 56°. With 0.12 rad/s and 30 m it was 3.1 m at the same corner, now even with waves of 0.6 m. A longer look-ahead distance gives a calmer way back to the line ({sec:los}), and a smaller turn rate keeps the drive away from its limit.

## Numbers from a recording {#sec:identify}

\index{identification}\index{example!recording of a dive}The numbers of another vehicle are only a start. For an ROV you can do better. Record a dive with the commands to the thrusters and the measured velocity, and give the file to the program:

```bash
oceantwin identify dive.csv --model bluerov2_heavy
oceantwin identify dive.csv --model bluerov2_heavy --fit my_rov.yaml
```

The first command only tests. The model starts from the measured state, gets the recorded commands, and must say what the velocity is one second later. Then it starts again from the next measured state. The error is compared with the plainest guess, that the velocity stays as it is. A model that is worse than this guess is of no use for control.

The second command looks for better coefficients with the method of prediction errors [@ljung1999]. It changes added mass, drag, thrust and the places of the thrusters until the predictions fit best. It uses the first half of the recording for the search and the second half for the test. The result is a new vehicle file.

@@table identify small
Error of the predicted velocity after one second, for recordings of a real BlueROV2 Heavy in a tank [@fernandezayala2026]. The numbers are from the half that the search did not see. Speeds in m/s, turn rates in rad/s.

| | Surge | Sway | Heave | Roll | Pitch | Yaw |
|:--|--:|--:|--:|--:|--:|--:|
| The velocity stays as it is | 0.184 | 0.119 | 0.044 | 0.329 | 0.615 | 1.047 |
| Model with published coefficients | 0.137 | 0.146 | 0.313 | 0.903 | 4.022 | 0.888 |
| Model after `identify` | 0.084 | 0.061 | 0.047 | 0.161 | 0.268 | 0.321 |
@@

{tab:identify} shows why this step matters. The published coefficients do not fit this robot well, most of all in pitch. The recording shows about half of the thrust of the data sheet. After the search the errors are smaller by a factor of 1.6 to 15.

The coefficients predict well, but they are not the true ones. Two dives of the same robot give an added mass in surge of 3 kg and of 11 kg. Mass and thrust cannot be separated either, because the motion shows only their ratio. Move in all directions during the recording, and do it in still water without a pull of the cable.

@@in identify.py: Model, compare, fit, read

## A roll test in the harbor {#sec:roll-test}

\index{decay test}\index{example!roll test}The roll damping of a boat is hard to guess and easy to measure. Choose calm water without wind. Heel the boat, let it go, and record the roll angle until it lies still. Do not hold it with a line while it rolls, and leave the propeller off. Write the time in s and the angle in degrees into the two columns of a CSV file. Then run:

```bash
oceantwin roll work_boat.yaml --decay test.csv
oceantwin roll work_boat.yaml --decay test.csv --fit my_boat.yaml
```

The first command finds the natural frequency and the damping. It solves {eq:roll-decay} many times and changes the values until the curve lies on the recording as well as possible. The guideline of the ITTC describes this way of reading a roll test, too [@ittc2024]. The second command writes a new vehicle file with the entry `roll_damping`. It changes only the damping. When the period of the test does not fit the file, first correct the centre of gravity or the gyration radius.

@@fig motion_rolltest
A test of the method with known values. Left: the recorded roll and the equation with the values that the search found. Right: the damping ratio for each amplitude, {eq:roll-ratio}.
@@

@@example
We have no recording of a real boat, so {fig:motion_rolltest} shows a test with the simulator. The survey boat got a damping of $a = 0.25$ 1/s and $b = 0.30$ 1/rad. We let it go at 20° and added a random error of 0.3° to each angle. The search found $a = 0.244 \pm 0.009$ and $b = 0.316 \pm 0.032$. The natural frequency was right within 0.1 %. The two parts of the damping are hard to tell apart, because a little more of one looks like a little less of the other. Their sum is what counts for the motion, and it was right within 3 %.
@@

You can also let the simulator make such a recording: `oceantwin roll survey_boat --release 20 --save test.csv`.

@@in roll.py: fit_decay, decay_test, write_damping

## Water on deck, wind and wave drift {#sec:own-extras}

With `depth`, the height from the keel to the deck, the boat gets a righting arm that also holds at large angles, and it can capsize ({sec:capsize}).

Three more entries make the model more complete when you have the data.

With `deck` the vehicle can take water on deck ({sec:deck}). You give some stations along the deck with their half width and their height above the waterline, the height of the bulwark and the area of the freeing ports. `survey_boat.yaml` and `supply_vessel.yaml` show how.

In `windage` the entry `shape` chooses the measured coefficients of a hull type after @blendermann1994, for example `supply_vessel`. {tab:wind-shapes} lists all types. Without the entry the program takes the speed boat.

The slow push of the waves uses a measured or computed table only for the ships that have one. For your hull the program takes the general formula of {sec:drift}.

## A 3-D model {#sec:own-model}

\index{model of the shape, 3-D}A new vehicle needs no picture. The viewer draws a plain hull from the main dimensions, and an ROV or an AUV gets the shape of the ready ones. In Gazebo it is a simple box. If your vehicle looks like a ready one, write for example `model: survey_boat` into the vehicle file, and it gets that shape. The shape has no effect on the forces. A shape of your own is a binary glTF file (`.glb`) with x forward, y up and z to starboard in the folder `viewer/models`.

@@in view.py: _vehicle, _models; viewer/models.js: buildShip, readModel; gazebo.py: write_world
