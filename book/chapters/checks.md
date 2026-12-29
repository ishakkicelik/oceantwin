# The checks

A simulator can look right and be wrong. This chapter lists what was compared with what. There are three kinds of checks. In the first the program is compared with another program. In the second it is compared with a formula or an exact solution. In the third it is compared with measurements. The third kind is the most valuable and the rarest.

All checks of this chapter are in the folder `oceantwin_core/test`, except where the text says something else. You can run them yourself:

```bash
pip install pytest
python tools/verify.py
```

\index{tests}\index{VERIFICATION.md}This runs all tests, several at a time, and writes the file `VERIFICATION.md`. It says what passed on which system, for which version of the code, and how large the largest difference of each comparison was. We ran it on 28 December 2026 with Python 3.12. All 677 tests passed on Windows and on Ubuntu. On Ubuntu we also ran 14 more with ROS 2 and Gazebo, and they passed, too. With eight tests at a time this takes three to six minutes on our laptop. The tables below show the largest difference next to the one that the test allows.

## Vehicle models {#sec:check-vehicles}

\index{MATLAB}\index{MSS}The models of the REMUS 100, the Otter, the supply vessel and the container ship were first written by others in MATLAB. The ROV, its controller and its estimator were first a MATLAB and Simulink model of our own. For these comparisons both programs get the same states and commands, and the test compares the accelerations. The files of MSS are those of 25 December 2026, and for the supply vessel those of 20 November 2025, see {sec:supply}.

@@table check-models small
Models compared with MATLAB. The difference is relative for the models and absolute for the closed loop.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| ROV, both sets of data | our MATLAB model, 200 random states | 2e-15 | 1e-10 |
| REMUS 100 | `remus100.m`, 200 random states | 1e-14 | 1e-10 |
| Otter | `otter.m`, 200 random states | 3e-15 | 1e-10 |
| Catamaran without tables | `otter_legacy.m`, 200 random states | 2e-15 | 1e-10 |
| Supply vessel | `osv.m`, 200 random states | 7e-15 | 1e-9 |
| Container ship | `container.m`, 200 random states | 3e-14 | 1e-9 |
| BlueROV2 and Heavy, data of Fossen | `blueROV2.m`, `blueROV2Heavy.m`, 200 random states | 3e-14 | 1e-10 |
| LAUV Marie | `lauvMarie.m`, 200 random states | 4e-13 | 1e-10 |
| Survey USV and its gyro | `surveyUSV.m`, 200 random states | 3e-13 | 1e-10 |
| Northern Clipper | `northernClipper.m`, 200 random states | 2e-8 | 1e-5 |
| Eelume | `eelume.m`, 100 random states | 6e-13 | 1e-9 |
| Eelume, 120 s with a changing shape | `SIMeelume.m` | 3e-15 m | 1e-6 m |
| Wind load | `blendermann94.m` | 5e-16 | 1e-9 |
| Controller of the ROV | our MATLAB model | 1e-13 | 1e-10 |
| ROV with controller and estimator, a whole run | our Simulink model | 7e-9 | 1e-7 |
| The same with sensor noise | our Simulink model | 4e-8 | 1e-6 |
@@

\index{rounding error}A computer keeps about 16 digits, so differences near 1e-15 are only rounding. One of the whole runs separates after 88 s. The command to one thruster is then 1461.500002, almost exactly between two whole numbers. MATLAB rounds it to one side and Python to the other, and from there on the two runs differ by up to 0.007. The test allows 0.02 for this case. A start position that is moved by 1e-9 m has the same effect on two runs of the same program.

\index{noise!of Simulink}Runs with noise are usually compared only by their mean values. Here we could do better. The program has a copy of the noise generator of Simulink and starts it with the same numbers, so each run gets the same noise as in Simulink.

These numbers say that the copy is exact. They do not say that the original describes the real vehicle well. We compared only one model with recordings of a real vehicle, the BlueROV2 in {sec:identify}. For the container ship there are turns of a ship model in a tank, see the next section.

@@in rovstudy.py: random_number_block; test/test_models_against_matlab.py; test/test_ships_against_matlab.py; test/test_craft_against_matlab.py; test/test_control_against_matlab.py; test/test_rovstudy.py

## Turning circles and zigzags {#sec:check-maneuvers}

\index{turning circle}\index{zigzag test}\index{MSS}A comparison of accelerations does not test the path. MSS comes with the usual tests of ship handling. In the turning circle the rudder goes to one side and stays there. In the zigzag the rudder changes its side each time the heading has reached a given angle. In the pull-out the rudder comes back after a long turn, and a ship that is stable on its course must stop turning. MSS also has a simulator with a controller for each vehicle. We ran all of these tests in MATLAB for the four vehicles that we share, and gave our vehicles the same commands.

@@table check-maneuvers small
Whole runs compared with MSS. The difference is the largest distance between the two vehicles at the same time.

| Test of MSS | Time | Largest difference | Allowed |
|:--|--:|--:|--:|
| Container ship: turning circle, `exTurnCircle.m` | 700 s | 0.21 m | 0.5 m |
| Container ship: zigzag 20-10, `exZigZag.m` | 600 s | 0.32 m | 0.6 m |
| Container ship: rudder step of 5° | 200 s | 0.17 m | 0.4 m |
| Container ship: change of course, `SIMcontainer.m` | 600 s | 0.005 m | 0.05 m |
| Otter: two missions of `SIMotter.m` | 1000 s | 4e-6 m | 1e-5 m |
| Supply vessel: holding a position, `SIMosv.m` | 250 s | 7e-9 m | 1e-6 m |
| REMUS 100: two missions of `SIMremus100.m` | 1400 s | 2e-5 m | 1e-3 m |
| REMUS 100: zigzag 20-20, `exZigZag.m` | 100 s | 5e-11 m | 1e-6 m |
@@

The circle of the container ship is 1.4 km wide, so 0.21 m is little. It comes from the steering gear and the shaft, which our program moves once in a time step. In the pull-out both ships stop turning, and the rates at the end differ by $10^{-7}$ degrees per second.

For {tab:check-maneuvers} two vehicles are set as in MSS. The Otter takes the data for 80 kg, and the weight of its load acts as in `otter.m`, see {sec:otter}. The supply vessel has three simplifications of the older files. They put the current into the plane of the hull and not into that of the water. One of the Coriolis terms has the speed over ground instead of the speed through the water. And the sum for the flow across the hull has 21 strips that together are 5 % longer than the ship. OceanTwin does not do this in normal use, and MSS does not do it any more either. Without the three the supply vessel ends up to 4 m away from that of MSS in the same mission.

\index{Matsumoto}**Compared with the paper and with measurements.** @son1981 print a turning circle and a zigzag of their own. We read the numbers from their figures. The size of our circle agrees within 3 m, the largest headings of the zigzag within 0.5°, and the largest heel within 0.2° in both tests. The paper also shows steady turns of a ship model that Matsumoto measured in a tank. {fig:maneuvers} has them at the bottom right. Our rate of turn $r'=rL/V$ differs from the measured one by 0.019 on average (rms), at most by 0.033. With the numbers of `container.m` the average is 0.020, so the measurements hardly tell the two apart. The speed is less good. At 35° of rudder the model ship kept 56 % of its speed, and ours keeps 46 %. The curve in the paper has the same error. The paper does not give the metacentric height of the model in the tank. We used 3 m, as its authors did.

@@fig maneuvers
The container ship. Top: the turning circle and the zigzag of MSS, both with the numbers of MSS. Bottom left: the turning circle of @son1981 at 24.15 knots with 15° of rudder, for three metacentric heights. The rings are the outermost points of the circles printed in the paper. Bottom right: steady turns, compared with tests of a ship model.
@@

@@in test/test_maneuvers.py; tools/make_maneuver_reference.m

## Sea and wind {#sec:check-sea}

@@table check-sea small long
Checks of the sea in open water and of the wind.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| Dispersion, conservation of water, movement of the surface | linear theory, 60 components | about 1e-7 | own script |
| Significant height of a simulated sea | the wanted 2 m | 0.5 % | 1 % |
| Highest wave in three hours, mean of several seas | theory of Rayleigh | 0.92 of it | 0.87 to 1 |
| Mean direction, spread | the wanted 250°, exact value 31.5° | 0.2°, 0.03° | 1°, 5 % |
| Height of a wind sea, 15 m/s and 50 km | growth law of the Coastal Engineering Manual | 1.8 % | 3 % |
| Strength of the gusts | turbulence of ISO 19901-1 | 11 % | 12 % |
| Wind behind a building | wind tunnel, @snyder1994 | 0.11 of the free wind (rms) | 0.12 |
| Foam at 8 and 12 m/s | area after @monahan1980 | 3 % | 35 % |
| Current that the wind drives | profile of DNV-RP-C205 | exact | 1e-12 |
| Waves on a current with shear | exact solution | below 2e-4 | 2e-4 |
| Slow push of the waves, waves from the side | ShipX and WAMIT, four ships | 28 % | 35 % |
@@

The wind tunnel and the area of the foam are measurements. The rest compares with theory or with another program. The slow push has the largest differences. It is a small force, but it moves a vehicle that has no control of its position.

@@in test/test_weather.py; test/test_wind.py; test/test_breaking.py

## Coast and walls {#sec:check-coast}

Exact solutions exist only for simple shapes: a straight beach, a thin wall, a corner. {tab:check-coast} compares the program with them.

@@in test/test_coastal.py; test/test_refraction.py; test/test_reflection.py

@@table check-coast small
Checks of the waves near the coast.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| Shelter behind a breakwater | exact solution of Sommerfeld | 0.060 of the wave height (rms) | 0.08 |
| Waves that turn on a beach | table II-3-1 of the Coastal Engineering Manual | 0.17°, 0.016 m for a wave of 1 m | 0.7°, 0.025 m |
| Waves on a slanting coast | law of Snell | 0.008 of the height | 0.03 |
| Waves on a round shoal | exact rays | 0.001 rad, 0.2 % of the height | 0.12 rad, 6 % |
| Wave in front of a wall | standing wave | 0.003 m for a wave of 1 m | 0.02 m |
| Wall of a finite length | integral of Rayleigh and Sommerfeld | 0.042 (rms) | 0.09 |
| Reflection of a stone wall | example II-7-4 of the manual | 0.372 instead of 0.37 | 0.005 |
| Waves in a corner | three mirror images | 2.5 % of the amplitude | 3 % |
| Energy in a channel | sum of the modes of the channel | 3 % | 15 % |
| The same waves with their phase | sum of the modes of the channel | 0.42 of the wave (rms) | 0.45 |
@@

## Ships in waves and in shallow water {#sec:check-ships}

\index{ship motions!accuracy}{tab:check-ships} compares the loads and the ship waves. Heave and pitch deserve a remark. The program does not solve the flow around the hull. It uses the simple loads of {ch:seakeeping}, and in head sea the pitch of the supply vessel is wrong by almost 30 % of the slope of the wave. For waves shorter than 1.5 ship lengths no comparison was made. The motions of ships in short waves are therefore a rough picture.

@@table check-ships small
Checks of the loads on ships and of the waves that ships make.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| Heave of the container ship | ShipX, waves of at least 1.5 ship lengths | 0.11 of the wave height | 0.12 |
| Pitch of the container ship | the same | 0.11 of the slope | 0.13 |
| Heave of the supply vessel | the same | 0.21 | 0.21 |
| Pitch of the supply vessel | the same | 0.28 | 0.29 |
| Hull in very long waves | the hull moves like the water | 0.1 % | 3 % |
| Angle of the ship waves | 19.47° in deep water | below 0.01° | 0.01° |
| Energy of the ship waves | integral of Michell | 0.01 % | 1 % |
| Height of the ship waves | formula of @kriebel2005 from measurements | not more than 2 % higher | 10 % |
| The same formula | example printed in the source, 1.78 inches | 9 % | 25 % |
| Pull of a wall far away | dipole and its image | 0.7 % | 3 % |
| Water on deck: break of a dam | exact solution of Ritter | 4 mm for water of 1 m | 12 mm |
| Period of the sloshing | $2L/\sqrt{gh}$ | 0.2 % | 3 % |
| Time to empty a deck through its ports | exact solution | 0.1 % | 3 % |
| Heel and trim by water on deck | hydrostatics | 0.8 % | 5 % |
| Righting arm of a box | exact formula | rounding | |
| Righting arm of a ship hull | sum over 4 million small cells | below 2 cm | 2 cm |
| Sag of a cable | catenary, 20 m | below 3 cm | 3 cm |
| Tension of a cable across a stream | exact solution | below 1 % | 1 % |
@@

@@in test/test_ship_motions.py; test/test_wake.py; test/test_deck.py

## Hulls and ice {#sec:check-ice}

The two ships with rudders were never built, so nothing about them can be measured. We can only check the methods behind them. {tab:check-ice} has these checks. Three of them use measurements: the ship model in level ice, the one between floes, and the ice from spray on ships at sea.

@@table check-ice small
Checks of the resistance, of the hull drawing and of the ice.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| Resistance of a ship | example printed in @holtrop1982 | 1.1 % | 1.5 % |
| Volume, waterline and stability from a drawing | exact values of a simple hull (Wigley) | 0.06 % | 0.3 % |
| Turning circle of NIVALIS: advance | rule of the IMO, at most 4.5 lengths | 3.1 | 4.5 |
| Turning circle of NIVALIS: width | rule of the IMO, at most 5 lengths | 2.4 | 5 |
| Resistance in level ice | 12 calculated values of @fan2019 | 0.9 % | 1 % |
| The same, bow first | tests in an ice tank, 6 runs, @fan2019 | 5.4 % | 9 % |
| Resistance between floes, large ship | table 4 of @huang2021 | 3.2 % | 3.5 % |
| Single floes, Froude number 0.12 and 0.18 | tests in a tank, @huang2021 | 33 % | 35 % |
| Freezing point of sea water | value printed in @fofonoff1983 | 5e-7 °C | 1e-6 °C |
| Viscosity | table of the @ittc2011 | 0.05 % | 0.1 % |
| Ice from spray, all 58 cases together | ships at sea, @pease1985 | 13 % | 15 % |
| The same, cases in another class | ships at sea, @pease1985 | 28 % | 30 % |
| Roll period of a ship with ice | the period from its new stability and inertia | 0.05 % | 1.5 % |
@@

@@in test/test_ice.py; test/test_floes.py; test/test_icing.py

## Platforms and wind turbines {#sec:check-offshore}

{sec:offshore-check} compares the platforms with their reports and with a tank test. {tab:check-offshore} has the same checks in short form. The motion in regular waves is not among the automatic tests, because its calculation takes too long. `make_offshore.py` in the folder of the figures repeats it.

@@table check-offshore small
Checks of the platforms, their lines and the wind turbine.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| Displaced water of the two wind turbines | reports of NREL | 0.015 % | 0.2 % |
| Stiffness of the water in heave | reports of NREL | 0.4 % | 0.5 % |
| Stiffness of the lines in surge, heave, pitch and yaw | reports of NREL | 1.0 % | 1.5 % |
| Pull of the lines at rest | reports of NREL | 2.6 % | 3 % |
| Moment of the water that rights the wind turbines | reports of NREL | 0.9 % | 1 % |
| Metacentric height of the drilling platform | @kim1971 | 0.1 % | 1 % |
| Natural periods, wind turbines | reports of NREL | 5.2 % | 8 % |
| Natural periods, tension-leg platform | @xu2022 | 6.3 % | 8 % |
| Natural periods, drilling platform on level springs | tank test, @kim1971 | 1.5 % | 8 % |
| Period of a free motion in the simulation, heave and pitch | period from weight and stiffness | below 2 % | 2 % |
| Decay of its heave | tank test, @kim1971 | 1.1 % | 8 % |
| Pitch of the blades, 12 to 25 m/s | table 7-1 of @jonkman2009 | 0.28° | 0.4° |
| Force in the shaft, 5 to 25 m/s | figure 9-1 of @jonkman2009 | 4.6 % | 6 % |
| Best power coefficient | value printed in @jonkman2009 | 1.9 % | 3 % |
| Moving line that comes to rest | {eq:catenary} | passed | |
| Force on a column in short waves | tables of the Bessel functions | below 0.01 % | 0.01 % |
@@

The decay of the heave is no independent check, because we chose the drag and the damping of this platform so that it fits. We have not compared the lines with a run of MoorDyn or OpenFAST.

@@in test/test_floating.py; test/test_mooring.py; test/test_turbine.py; test/test_inspection.py

## Rolling and capsize {#sec:check-roll}

{sec:roll-damping} and {sec:safe-region} use one equation for the roll. For a righting arm of the form $x-x^3$ it has exact solutions, and {tab:check-roll} uses them. The table also compares the equation with the whole simulator, where the boat moves in all six directions.

@@table check-roll small
Checks of the roll of a boat.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| Equivalent damping of a regular roll | energy that is lost in one period | rounding | 1e-6 |
| Edge of the safe region | exact solution | 2e-6 | 1e-5 |
| The same in a steady wind | exact solution | 3e-6 | 1e-4 |
| Critical wave of Melnikov | exact solution | 8e-6 | 1e-4 |
| Area of the safe region in calm water | exact solution, $4\sqrt2/3$ | 0.07 % | 2 % |
| Roll in low waves from the side, three boats | the equation alone, against the simulator | 3.2 % | 5 % |
| Energy of a boat that rolls and heaves without damping | its energy at the start | 0.001 % | 0.01 % |
| Damping that a roll test in the simulator finds, four boats | the damping in the file of the boat | 7.4 % | 12 % |
| Heave of a boat that carries more water than it weighs | the same run with a quarter of the time step | 4 mm | 50 mm |
@@

No recording of a real boat is part of these checks. A roll test with your own boat, see {sec:roll-test}, would be the next step.

@@in test/test_roll.py; test/test_deck.py

## Places, light and control {#sec:check-rest}

@@table check-rest small
The other checks.

| Part | Compared with | Largest difference | Allowed |
|:--|:--|--:|--:|
| Tide at the three places, 48 hours | prediction of NOAA | 0.54 cm | 1.2 cm |
| Tidal current at two places, 48 hours | prediction of NOAA | 0.38 cm/s | 1 cm/s |
| Light of the lamps in all directions | 1500 lm of the data sheet | below 0.01 % | 0.01 % |
| Light of the sun from above | 105.3 klx | 1.9 % | 3 % |
| Light below one single wave | lens formula | 0.3 % | 2 % |
| Net of light | mean light stays the same | exact | 1e-5 |
| Boxes in the camera picture | geometry of a buoy at a known place | 2 pixels | 2 pixels |
| Density, sound speed and conductivity of sea water | values printed in @fofonoff1983 | 5e-9 | 1e-7 to 1e-6 |
| Absorption of sound, 0.2 to 1000 kHz | @francois1982 | 8 % | 12 % |
| Magnetic field, 100 places | test values of the World Magnetic Model 2025 | 0.0007 nT | 0.001 nT |
| Sonar pictures of a flat seabed | law of Lambert and pattern of the beam | 0.02 dB | 0.4 dB |
| Sonar echo of a smooth plate and of a smooth cylinder | flat and bent mirrors | 0.02 % | 3 % |
| Range of sonar ghosts below calm water | mirror images | 0.02 m | 0.08 m |
| Strength of these ghosts | mirror images | 2.6 % | 10 % to 15 % |
| Lost energy of two ships that collide | @minorsky1959; momentum and angular momentum as in @chen2000 | 1e-15 | 1e-9 |
| Impulse and lost energy of an ROV at a quay | {eq:contact-momentum} and {eq:contact-rules} | 0.02 % and 0.4 % | 3 % and 5 % |
| Speed of a loose sphere that sinks | exact solution | 0.002 % | 1 % |
| Momentum when the gripper takes an object | momentum of the two bodies before | 1e-15 | 1e-9 |
| Place where the ROV puts an object down, in waves and current | the wanted place | 1.7 cm | 6 cm |
| Fault of a thruster | the twin finds the right one and no other, between 50 and 80 s | passed | |
| Current found by the twin | four currents of 0.35 to 0.6 m/s | below 0.02 m/s | 0.02 m/s |
| AUV that loses its DVL | the twin reports no fault | passed | |
| Rules of the road | 22 encounters of Imazu, 20 different starts | no broken rule | |
| Failed member of a swarm | the others pass it with more than 1 m between the hulls | passed | |
| Same seed | the same run, bit for bit | exact | 0 |
@@

@@in test/test_climate.py; test/test_lamps.py; test/test_camera.py; test/test_gripper.py; test/test_system.py; test/test_colregs.py

\index{Gazebo!check}Three checks are not part of the tests, because they need more than Python. Two of them were made by hand. The surface of the sea in the picture of Gazebo is the same as the surface that acts on the vehicles, with a difference below 1 mm (rms). The waves of a supply vessel at 7 m/s beside a quay differ by less than 1 cm at 512 points between Gazebo and the simulator. The third is ArduPilot. `tools/check_ardupilot.py` starts the real programs and drives a boat and an ROV with them. The records are in `verification/ardupilot`, and {sec:ardupilot} shows the results.
