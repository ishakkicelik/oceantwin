[Manual](README.md) · [OceanTwin](../README.md)

# What is inside

Every part has its own section. The menu at the top right of this page on GitHub lists them. The mathematics is in the [book](../book/OceanTwin_Book.pdf).

## Vehicles

Under water: BlueROV2 with six thrusters, BlueROV2 Heavy with eight (three published parameter sets), the 1.9 t RexROV 2, the snake robot Eelume, the AUVs REMUS 100 and LAUV Marie, and a micro AUV for swarms. On the water: the catamaran Otter, two survey boats of 4 and 9 m, the 9 m one with a gyro against rolling, the supply vessels Northern Clipper and one of 83 m, a 175 m container ship, the 56 m yacht ARTEMIS 56 and the icebreaker NIVALIS. The micro AUV, the smaller survey boat, ARTEMIS 56 and NIVALIS are designs of our own.

![The vehicles, not to the same scale](../media/vehicles.jpg)

## Your own ship from its drawing

`oceantwin hull my_ship.stl --draft 2.95 --speed 4 6 8` measures the drawing of a hull and prints the entries for a vehicle file: displacement, form coefficients, stability and, after Holtrop and Mennen, the resistance.

## Floating platforms and wind turbines

Two floating wind turbines of 5 MW (the spar OC3-Hywind and the OC4 semi-submersible), a tension-leg platform and a semi-submersible for drilling, with their mooring lines. You can write your own platform as a list of columns and lines, load a mooring file of MoorDyn, let a line break, or send a robot to inspect it: see [Platforms](platforms.md).

## Sea

Directional waves after JONSWAP, Pierson-Moskowitz and Torsethaugen, swell on top of a wind sea, current with depth profile, wind with gusts, and measured sea states from NDBC buoys. The picture is drawn from the same waves that move the vehicles.

![Sea](../media/figures/wave_components.png)

*Left: the 60 waves that make a sea of 2 m, each point is one wave. Right: the surface at one place, the sum of all these waves.*

## Wind

The wind can make the waves: give the open water in front of it, `waves: {fetch: 60000}`, and height and period follow from the wind speed, the fetch, the duration and the depth. The wind is weaker near the water than at 10 m, its gusts have a measured spectrum (`gust: natural`), and they travel, so a boat downwind feels the same gust later. Behind buildings and large ships it is calmer, and the water there is smooth. The wind can also drive a current at the surface, `current: {wind_driven: true}`. Every hull has the wind load of its type after Blendermann (1994).

![Wind](../media/figures/wind_building.png)

*Calm air behind a building of 30 x 12 x 10 m in a wind of 10 m/s. The orange point is the end of the calm zone at the ground.*

## Slow push of the waves

Waves that a hull throws back push it along with the groups of the waves. The container ship and the supply vessels use calculated tables from MSS, every other hull uses a formula with its length, beam and draft.

## Coast

Land and breakwaters shelter the water behind them, waves change with the depth, turn toward the shore and break on the beach. A harbor is calm for the boat, not only in the picture. Quays and breakwaters throw waves back, the waves of the sea and the waves of ships, and a wall stops the waves of a ship that passes on its other side. Between two quays the waves run to and fro until they are weak. Try `oceantwin view dock`.

![Coast](../media/figures/coast_breakwater.png)

*Waves of 6 s meet a breakwater. Dark blue is a high wave. Left: one direction. Middle: a normal wind sea. Right: the height across the edge of the shadow.*

## Sea ice

An icebreaker opens a channel in level ice, the channel stays open and is full of floes, and a small boat behind it has to push them aside. An AUV can dive under the ice without GNSS. The resistance follows Lindqvist (1989), the floes hit the boat one by one, short waves end at the edge of the ice, and the water below it is at its freezing point. Try `oceantwin view icebreaker` and `oceantwin view under_the_ice`. The turning circle of a ship in thick ice and the force of slow floes are still too small, see chapter 15 of the book.

![NIVALIS opens a channel in ice of 0.7 m](../media/icebreaker.jpg)

The points of the hull of NIVALIS are in [nivalis.json](../tools/blender/nivalis.json).

The ice is drawn in our viewer only, also the ice from spray. Gazebo shows the ship and the sea without it.

![NIVALIS and the supply vessel in open water, in Gazebo](../media/gazebo_nivalis.jpg)

![Sea ice](../media/figures/ice_level.png)

*Left: the resistance of ice of three thicknesses for NIVALIS, and the push that is left after the resistance of the water. Right: the speed with full power.*

## Cold air and ice from spray

In a storm with cold air the spray freezes on the ship. The ice makes it heavier and less stable, and with enough ice it can roll over. OceanTwin computes how fast the ice grows after Overland (1990), its weight, and what it does to draft, trim, roll and stability. Cold air is also denser, so the wind pushes harder. All of this is only used when the scenario has an `air_temperature` below the freezing point of the sea. Every other scenario stays as it is. Try `oceantwin view spray_ice`.

![ARTEMIS 56 after six hours in a storm at -8 °C, with 80 t of ice](../media/spray_ice.jpg)

![Cold air and ice from spray](../media/figures/ice_spray.png)

*Left: growth of the ice in 58 measured cases (NOAA, 1985) and in the program. The scatter is large. Right: the righting arm of ARTEMIS 56 gets smaller with every hour.*

## Water on deck

When a wave rises above the edge of a ship's deck, water runs over it, moves with the ship and leaves over the edges and through the freeing ports. Its weight and its free surface act on the ship. The container ship, the supply vessel and the survey boat have their decks in their files in `config/`, with the entry `deck:` your own ship can have one, too.

![Water on deck](../media/moving/water_on_deck.webp)

*Water runs over the deck of the supply vessel. Recorded in Gazebo.*

## Stability and capsize

A boat that heels far is held by the shape of its hull, not by the straight line of a small-angle model. OceanTwin calculates the righting arm at every angle from a simple hull with the length, beam, draft, depth and fullness of the vehicle. When the edge of the deck goes under water the arm gets smaller, and beyond the angle of vanishing stability the boat turns over: at 54 degrees for the supply vessel, at 100 degrees for the survey boat. [This video](../media/gazebo_passing_ship.mp4) shows how a breaking wave does it. Your own boat needs only the entry `depth:` in its file.

![Stability and capsize](../media/figures/motion_capsize.png)

*Left: the righting arm of four vehicles, divided by its largest value. Right: the survey boat under a moment that grows for 20 s. Above the largest arm it turns over.*

## Roll damping and the way to a capsize

`oceantwin roll supply_vessel` tells how a boat rolls and from which wave height a capsize becomes possible, `--map safe.png` draws the states from which it comes back. `oceantwin roll my_boat.yaml --decay test.csv --fit new.yaml` finds the linear and the quadratic roll damping from a roll test with a real boat. The ideas come from the work of Jeffrey M. Falzarano and co-authors on nonlinear ship rolling and capsizing, 1992 to 2015; the book names the papers. The code is our own.

![Roll damping and the way to a capsize](../media/figures/motion_rolltest.png)

*A test of the method with known values. Left: the recorded roll and the equation that the search found. Right: the damping ratio for each amplitude.*

## Tether

An ROV can hang on a cable: `tether: {to: boat, length: 60}`. The current bends the cable, it can lie on the seabed, and when it is tight it stops the ROV and pulls the boat. Too much pull breaks it. The usual values are those of the Fathom ROV Tether. Try `oceantwin view tethered_rov`. ROS 2 has the cable as `/rov/tether` and its pull as `/rov/tether/tension`.

![Tether](../media/figures/motion_tether.png)

*A cable between a boat and an ROV, 25 m away and 15 m deep. Left: cables of four lengths in a current of 0.5 m/s. Right: the pull on the ROV.*

## Gripper

An ROV with `gripper: {}` picks up loose objects, carries them and puts them down. The object has its own weight, buoyancy, drag and added mass. In the jaws it makes the ROV heavier and pulls the bow down, and when it is too heavy it slips out. Opening and force of the jaws are those of the Newton Subsea Gripper, the friction is assumed. The mission `{type: carry, object: instrument, to: [5, -2.6]}` does the whole job, or you close the jaws yourself with `/rov/gripper/close` in ROS 2. Try `oceantwin view rov_gripper`.

![An ROV carries an instrument, picture from Gazebo](../media/gazebo_gripper.jpg)

## Breaking waves

Whitecaps cover the area that was measured at sea for the same wind. Breakers push boats, propellers lose thrust when they come out of the water, and wind noise shortens the range of sonar and acoustic modems. Switch it on with `surface_effects: true`.

## Ship waves

Every hull that moves makes waves, also a hull that you add yourself, because they follow from its length, beam, draft and speed, with a height taken from measurements of real ships. They rock other boats, can put water on the deck of a small one, reach an ROV near the surface and change with the depth: in shallow water the wake opens until it stands across the course at the critical speed. Gazebo draws the same waves.

![Ship waves](../media/figures/wake_pattern.png)

*Waves behind the supply vessel at 7 m/s, in deep water and in water of 8 m. Note the different color scales.*

## Contact

A vehicle stops at the ground, at walls and piles, and at other vehicles. It bounces, rubs along, or comes to rest. The results list every hit with its speed, impulse and lost energy, and ROS 2 writes it into the log.

## Narrow and shallow water

Ships sink deeper and trim (squat), lose speed, and are pulled toward walls and toward each other. A bow that falls back into the water gets an impact force. Try `oceantwin run narrow_channel`. Switch all of it off with `vehicle_effects: false` below `ocean:`.

![Narrow and shallow water](../media/figures/squat.png)

*Left: the highest wave of two ships at one ship length from their track. Right: how deep the bow of the container ship sinks in water of 11.5 m.*

## Structures

Bridges (girder, cable-stayed, suspension), a complete container port, quays, piers, cranes, tanks, lighthouses, buoys after IALA, wind turbines, platforms, net pens, pipelines, a wreck, towns. Radar, lidar, sonar and multibeam see the same solids that you see.

## Light under water

The sun reaches the ground through the waves, so in shallow water it makes the moving net of light that every diver knows. OceanTwin follows the rays through the same waves that move the vehicles, to eight depths. The net is sharp in the first metres and gone at about 25 m. Red light is lost first, then green, so the picture turns green and then blue, how fast depends on the clearness of the water, `visibility: 12`. Below that the lamps of the vehicle take over. They light the ground and the structures, lose their red on the way, and the water in front of them glows.

![The same ROV from 2.5 m to 150 m in Gazebo](../media/gazebo_depths.jpg)

## Night and lights

This is newer than release 0.1.0. To have it, download the repository and type `pip install -e oceantwin_core` in its main folder.

Press **Night** in the viewer, or write the height of the sun below the horizon into the scenario. The moon stands opposite to the sun. `moon` goes from 1, a full moon, to 0, no moon.

```yaml
view: {sun: -30, moon: 1, clouds: 0.4}
vehicles:
  - {model: supply_vessel, lights: restricted}  # red, white, red: she cannot give way
  - {model: artemis, lights: anchored}
  - {model: otter, lights: false}               # dark
```

![A container ship in front of the port at night](../media/night_harbor.jpg)

*The ship shows you her port side: two white masthead lights, the one aft is higher, and the red sidelight.*

Boats and ships carry the lights of the COLREGs: masthead lights, a green light to starboard, a red one to port and a sternlight. You see each of them only from the sides that rule 21 gives, so you can tell from the lights which way a ship goes. Their strength in candela follows from the range in nautical miles with the formula of annex I. Without an entry `lights` a vehicle is under way.

Buoys flash in their color, a lighthouse turns, and platforms, wind turbines, bridges and ports have their own lights. The lamps near the camera light the sea, the ice and the solids around them and leave their trails on the waves. In ice an icebreaker switches on its search lights. The lamps of an ROV are the same ones as by day.

| | |
|---|---|
| ![The icebreaker NIVALIS lights the ice ahead](../media/night_icebreaker.jpg) | ![A robot lights an anchor chain](../media/night_chain.jpg) |

What is assumed: the light of street lamps, port masts, deck lamps and search lights, the periods of the buoys, and which windows are lit. The night is only in the picture. It changes no motion and no sensor.

## Sensors

Every sensor has noise, a rate, and if you want a bias, delay, gaps and faults. Each one is switched on by its name below `sensors:`.

| For | Names |
|---|---|
| Navigation | `imu`, `ahrs`, `gnss`, `pressure`, `dvl`, `altimeter`, `usbl`, `lbl`, `magnetometer` |
| Seeing | `lidar`, `radar`, `ais`, `sonar`, `multibeam`, `sidescan`, `imaging_sonar`, cameras |
| Water, wind and sound | `ctd`, `adcp`, `anemometer`, `transmissometer`, `hydrophone` |
| The vehicle itself | `battery`: when it is empty, the propellers stop |

The two picture sonars follow the energy of each ray from the seabed or a structure back to the sonar. Shadows, the dark column of water below the vehicle and the grain of the picture come out of this by themselves. Smooth walls and the surface of the water also work as mirrors, so a wall flashes and ghosts appear in a basin. Try `oceantwin run wreck_search --save out`, it writes this picture and a table for each instrument:

![Side-scan sonar picture of a wreck and a pipeline](../media/sidescan_wreck.png)

The wreck and the pipeline are invented, and the picture has not been compared with a recording of a real sonar. Which default values come from a data sheet and which are assumed is written at the top of `instruments.py`.

![Sensors](../media/figures/sensor_rays.png)

*Left: echoes of the radar of a boat in `harbor_passage`. Right: one ping of a multibeam sonar.*

## Control and navigation

Path following, station keeping, dynamic positioning, survey patterns, a Kalman filter for AHRS, DVL, pressure, GNSS, USBL and LBL, and swarms with an acoustic link that has time slots, delay and losses. Boats that share a search area avoid each other and take over the lane of a boat that fails.

![Control and navigation](../media/figures/navigation_dvl.png)

*How far the estimated position of an ROV is from the true one. In the gray time the DVL gives nothing.*

## Rules of the road

With `avoid: true` a boat or ship keeps clear of others after the rules of COLREG for ships with an engine that see each other: who overtakes, who gives way in a crossing, both to starboard when they meet head-on. Afterwards OceanTwin says who had to do what and which rule was broken. Other ships can follow a known track, `track: {start: [800, -300], course: 90, speed: 6}`. The 22 encounters of Imazu, the usual test for this, are ready: `oceantwin view imazu_07`. In the published tables two of them come twice, so these are 20 different starts. Narrow channels, traffic lanes and fog are not covered.

![Rules of the road](../media/figures/colregs_encounters.png)

*Four encounters with survey boats. The blue boat follows the rules, the gray one keeps its course.*

## A planner that finds its own way

With `planner: true` a boat, ship or AUV goes around piles, quays, shallow water and other vehicles. It tries 500 ways every 0.3 s and takes the mean of the good ones (model predictive path integral control, MPPI). You can watch it think: `oceantwin view find_a_way`. White lines are ways that it thought about, orange is what it does. ROS 2 has them as `/boat/plans`.

The mathematics is in chapter 21 of the [book](../book/OceanTwin_Book.pdf).

![A planner that finds its own way](../media/moving/find_a_way.webp)

*White: ways that the planner tries. Orange: the way that it takes. [The whole video](../media/find_a_way.mp4).*

## Digital twin

It runs beside the vehicle, estimates the current and finds out which thruster has failed and by how much. The controller can then go on with the healthy ones. It needs about 25 s to learn the current, and all thrusters should work during this time. When the DVL is lost it knows the velocity only poorly, so then it is careful and reports a weak thruster later or not at all.

![Digital twin](../media/figures/twin_failure.png)

*One thruster stops at 60 s, the twin finds it at 67 s. Top: the estimated loss of all eight thrusters. Bottom: the estimated current.*
