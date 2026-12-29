# The vehicles

The program comes with fifteen vehicles ({fig:vehicles}). Each vehicle is a text file with numbers, and the formulas of the last five chapters turn these numbers into a model. This chapter has the most important numbers of each file and says where they come from. The four floating platforms have a chapter of their own ({ch:offshore}).

@@table vehicle-list small first
The vehicles. The speed is what the model reaches with full power in calm and deep water, computed with the program.

| Vehicle | Kind | Length (m) | Mass | Speed (m/s) | Origin |
|:--|:--|--:|--:|--:|:--|
| BlueROV2 | six thrusters | 0.46 | 11.5 kg | 1.5 | @mss2026 |
| BlueROV2 Heavy | eight thrusters | 0.46 | 11.5 kg | 0.8 to 2.4 | three sets of data |
| RexROV 2 | working ROV | 2.6 | 1863 kg | 1.9 | @manhaes2016 |
| Eelume | snake robot | 5.95 | 190 kg | 1.4 | file of @mss2026 |
| REMUS 100 | AUV | 1.6 | 31.9 kg | 2.5 | @mss2026 |
| LAUV Marie | AUV | 2.15 | 34 kg | 2.5 | @mss2026 |
| Micro AUV | small AUV | 0.9 | 4.8 kg | 2.6 | own design |
| Otter | catamaran | 2.0 | 55 kg | 3.1 | @mss2026 |
| Survey boat | monohull | 4.2 | 658 kg | 3.0 | own design |
| Survey USV | monohull, gyro | 9.0 | 5500 kg | 4.2 | @mss2026 |
| ARTEMIS 56 | motor yacht | 52.5 | 777 t | 8.5 | own design |
| Northern Clipper | supply vessel | 76.2 | 6000 t | up to 3 | @fossen1996 |
| Supply vessel | ship | 83 | 4977 t | 7.6 | @mss2004 |
| NIVALIS | icebreaker | 120 | 15 795 t | 9.7 | own design |
| Container ship | ship | 175 | 21 753 t | 7.3 | @son1981 |
@@

The length of a ship is the length of its waterline. The speed of the container ship is the one for 70 rpm, with which the file starts. Within this project only the BlueROV2 Heavy was compared with recordings of the real vehicle, see {sec:identify}. The models that existed in MATLAB before give the same motion as the original, see {sec:check-vehicles}. The container ship was also compared with turns of a ship model in a tank. How good the models are for a real REMUS or a real Otter depends on the original work.

@@fig vehicles w=100
The 3-D models of the vehicles. They are not drawn to the same scale. The shapes of NIVALIS and ARTEMIS 56 come from the drawings of their hulls, the others were drawn from photographs. They are for the eye only and have no effect on the forces.
@@

## BlueROV2 and BlueROV2 Heavy {#sec:bluerov2}

\index{BlueROV2}The BlueROV2 Heavy of Blue Robotics is a small underwater robot with eight thrusters. Four of them stand at 45° and push in the horizontal plane. The other four push up and down. So the robot can move in all six directions. Many research groups use it, and several sets of data for it are published. The program has three.

@@table bluerov2
Three sets of data for the BlueROV2 Heavy. The six values are for surge, sway, heave, roll, pitch and yaw.

| | `bluerov2_heavy` | `bluerov2_heavy _benzon` | `bluerov2_heavy _fossen` |
|---|---|---|---|
| Source | @wu2018 | @benzon2022 | @mss2026 |
| Water (kg/m³) | salt, 1028 | fresh, 1000 | salt, 1025 |
| Mass (kg) | 11.5 | 13.5 | 11.5 |
| Buoyancy minus weight (N) | 2.0 | −1.0 | 3.6 |
| Inertia (kg m²) | 0.16, 0.16, 0.16 | 0.26, 0.23, 0.37 | 0.16, 0.16, 0.16 |
| Added mass (kg, kg m²) | 5.5, 12.7, 14.57, 0.12, 0.12, 0.12 | 6.36, 7.12, 18.68, 0.189, 0.135, 0.222 | 5.17, 11.07, 23.02, 0.284, 0.196, 0.162 |
| Linear drag (kg/s, kg m²/s) | 4.03, 6.22, 5.18, 0.07, 0.07, 0.07 | 13.7, 0, 33, 0, 0.8, 0 | 4.17, 5.64, 6.90, 0.40, 0.37, 0.064 |
| Quadratic drag (kg/m, kg m²) | 18.18, 21.66, 36.99, 1.55, 1.55, 1.55 | 141, 217, 190, 1.19, 0.47, 1.5 | 61.8, 49.1, 111.2, 2.01, 1.86, 0.32 |
| Largest push forward (N) | 113 | 113 | 113 |
| Speed for this push (m/s) | 2.38 | 0.85 | 1.32 |
@@

The first two sets do not agree. The quadratic drag forward differs by a factor of almost eight, and so does the picture of how fast the robot is. This is normal for such data: the robots had different equipment, and the tests were different. The maker gives 1 m/s in the data sheet of 2016 [@bluerov2016] and 1.5 m/s on the product page of today, both for the robot with six thrusters. So one set is too fast and the other one is a little too slow. If you work with a real robot, measure its speed at a known thrust first and then correct the drag in the file. The digital twin of {ch:twin} can help, because it shows the force that is missing in the model.

The third set is that of Fossen. The added mass was computed with the program Capytaine [@capytaine2019] from a 3-D model of the robot. Its file has only linear drag in the three directions, so it is made for slow motion. We added a quadratic part with one drag coefficient of 0.83 on the front, the side and the top. The coefficient is assumed, and it comes from the next vehicle.

The smaller **BlueROV2** has only six thrusters, two of them vertical. It cannot pitch by itself, and its weight keeps it level. The file `bluerov2` has the data of Fossen for this robot. The data sheet says that it pushes with 9 kgf and runs at 1.5 m/s. From this follows a drag of 88 N at 1.5 m/s, and so the coefficient of 0.83. The model therefore reaches the speed of the data sheet because we set it so.

The thrusters are the T200 of {sec:t200}. The time constant of 0.1 s is assumed. The robot carries four lamps with 1500 lumens each, see {ch:cameras}.

## REMUS 100 {#sec:remus}

\index{REMUS 100}The REMUS 100 is a torpedo-shaped AUV with one propeller and four fins at the tail. It must keep moving to steer, and it saves energy on long ways. The numbers come from the file `remus100.m` of @mss2026.

@@table remus
Data of the REMUS 100 and of the micro AUV.

| | REMUS 100 | Micro AUV |
|---|---|---|
| Length, diameter (m) | 1.6, 0.19 | 0.9, 0.10 |
| Mass (kg) | 31.9 | 4.83 |
| Centre of gravity below the middle (m) | 0.02 | 0.012 |
| Added mass: forward, side (kg) | 0.86, 30.3 | 0.12, 4.61 |
| Inertia: roll, yaw (kg m²) | 0.117, 4.22 | 0.0048, 0.198 |
| Drag coefficient $C_{D0}$, with the frontal area | 0.42 | 0.42 |
| Damping ratio: roll, pitch | 0.3, 0.8 | 0.3, 0.8 |
| Propeller: diameter (m), largest rpm | 0.14, 1525 | 0.08, 2600 |
| Fins: area (m²), largest angle | 0.0133, 20° | 0.006, 20° |
| Lag: propeller, fins (s) | 1.0, 0.1 | 0.3, 0.08 |
| Natural period: roll, pitch (s) | 1.0, 7.0 | 0.7, 5.1 |
@@

The mass follows from the size, because the vehicle is a spheroid that floats without weight. The factor `hull_scale` of 1.0096 makes the spheroid a little larger, so that the mass is 31.9 kg.

## Micro AUV {#sec:micro_auv}

\index{micro AUV}The micro AUV is our own design. It is a small torpedo-shaped vehicle for tests with swarms. No such vehicle exists. The dimensions, the fins and the propeller are free choices. The hydrodynamic numbers follow from them with the formulas of the REMUS 100. In the file, each value that is a choice has the note "design".

## LAUV Marie {#sec:lauv}

\index{LAUV}The LAUV is a light AUV of the company OceanScan-MST. The one with the name Marie belongs to NTNU in Trondheim. It is 2.15 m long, has a diameter of 0.15 m and a mass of 34 kg. The added mass and the damping of the bare hull are those of the file `lauvMarie.m` of @mss2026. This file has no propeller and no fins. We took the fins of a shorter LAUV with the same diameter, from the open model `lauv_gazebo`. The propeller is that of the REMUS 100, and we set its shaft speed so that the vehicle reaches the 2.5 m/s that NTNU gives for it. Propeller and place of the fins are assumed.

## RexROV 2 {#sec:rexrov2}

\index{RexROV 2}Robots that work on oil fields are as large as a car. The RexROV 2 is the model of such a robot, 2.6 m long and with a mass of 1.9 t. It became known with the UUV Simulator [@manhaes2016], for which it was made. No such vehicle exists. Its authors took the numbers from the ROV SF 30k of NTNU [@berg2012].

It has six thrusters that point in different directions. The program assumes that each can push with 1540 N. With them the robot can move in all six directions, but the force to the front needs a mixture of several thrusters. It reaches 1.9 m/s. The buoyancy is 1.4 % larger than the weight, so without thrust it rises slowly. The scenario `deep_work` sends it from a ship down to a platform, on a cable.

## Eelume {#sec:eelume}

\index{Eelume}The Eelume is a robot like a snake for work at pipelines and wells on the seabed. It is 5.95 m long and has nine links, eight joints and twelve thrusters of 50 N. The model comes from the file `eelume.m`, and its author describes the method in @schmidt2018. {sec:snake} has the equations.

Straight and with all thrusters ahead it would run at 1.4 m/s. It does not stay straight at this speed, because a long body in a stream wants to turn across it. The autopilot uses at most 100 N, which is enough for 0.9 m/s. In the scenario `snake_robot` it swims slowly along a pipeline and changes its shape on the way, first to a U and then to a wave. The middle link stays within 0.33 m of its path, 0.08 m on average.

The file of the original gives the latitude in degrees to a function that wants radians. So its gravity is 9.7975 m/s² and not the 9.8218 of Trondheim. We use the right value. The largest angle of a joint, 80°, and the lag of the thrusters are assumed.

## Otter {#sec:otter}

\index{Otter}The Otter of Maritime Robotics is an electric catamaran of 2 m. The data come from the file `otter.m` of @mss2026.

\index{Capytaine}The added mass, the damping by the waves that the hulls make, and the stiffness come from the program Capytaine [@capytaine2019]. The same source has its results for the boat with 55 kg and with 80 kg. They depend on the frequency of the motion. We take one mean value for each, weighted with a wave spectrum, as in the original. Our file has these mean values, and what the symmetry of the boat makes zero is exactly zero there. For another load the program takes a value between the two. Below 55 kg and above 80 kg it keeps the nearest one.

To this comes the damping by friction and eddies. In heave the waves do all the damping. In roll and pitch the ratios 0.2 and 0.1 of {eq:damping-ratio} come on top. The time constant to the side is only 0.5 s. A comment in the original file says that it was chosen to match measured responses.

@@table otter
Data of the Otter.

| | |
|---|---|
| Length, width (m) | 2.0, 1.08 |
| Mass without load (kg) | 55 |
| Each hull: width, distance from the middle (m) | 0.25, 0.395 |
| Block coefficient, waterline coefficient of a hull | 0.40, 0.75 |
| Draft (m), from the mass | 0.134 |
| Added mass: forward, side (kg) | 3.4, 67 |
| Time constants: forward, side, yaw (s) | 5.0, 0.5, 1.0 |
| Largest thrust of one propeller: ahead, astern (N) | 119.7, 66.7 |
| Natural period: heave, roll, pitch (s) | 1.0, 1.1, 1.0 |
| Metacentric height: across, along (m) | 1.8, 2.4 |
@@

The entry `payload` puts an extra mass on the boat. It changes the draft, the inertia, the trim and the metacentric height. The original uses the data for 80 kg with every load, and its payload does not lower the metacentric height when it lies higher. Here OceanTwin differs on purpose. The radius of the propellers and their depth are read from a picture of the maker. They are only used for the loss of thrust near the surface.

## Survey boat {#sec:survey_boat}

\index{survey boat}The survey boat is our own design of a boat without crew. No such boat exists. The file needs little more than the main dimensions, because all other numbers come from the published formulas of {ch:motion}. So it is a good example for your own boat, and {ch:ownvehicle} uses it as a model.

## Survey USV {#sec:survey_usv}

\index{survey USV}This boat of 9 m and 5.5 t is larger. It is an example hull of @mss2026 and not a boat that you can buy. It carries a gyro against rolling ({sec:gyro}). The original has the hull and the gyro, but no engines, no resistance at speed and no wind. We added two drives of 1500 N at the stern and a bow thruster. These are free choices, and the file marks them with "design". The boat reaches 4.2 m/s.

## Supply vessel {#sec:supply}

\index{supply vessel}A supply vessel brings goods to platforms at sea and must hold its place in wind and waves. The model is the file `osv.m` of @mss2004 in its state of November 2025. It has two tunnel thrusters at the bow and two azimuth thrusters at the stern. The matrix of the added mass comes from potential theory for a similar ship. The model is made for low speed. It has a very strong damping in yaw and does not keep a straight course above about 3 m/s, so the cruise speed in the file is 2.5 m/s.

There is a newer `osv.m` with another hull. Its damping is a mean over a wave spectrum, and it acts on slow motions as well. We tried it in MATLAB. A side current of 0.5 m/s pushes the ship that lies still with 2061 kN, and the older model with 72 kN. The drag of the side area alone, {eq:cross-flow}, would be 35 kN. We had no measurements to compare with, and stayed with the older model, which is closer to this simple estimate.

## Northern Clipper {#sec:clipper}

\index{Northern Clipper}The Northern Clipper is a real supply vessel of 76.2 m. @fossen1996 found the numbers for surge, sway and yaw in trials at sea with the ship itself. This makes the model rare: most others come from formulas or from a tank. It is made for holding a position and for slow manoeuvres below 3 m/s. The six thrusters are those of the example in MSS and not those of the real ship. The source has nothing about heave, roll and pitch. For these motions we assumed the beam, the draft and the form of a usual supply vessel, so do not use the model to study its rolling. For the picture it borrows the shape of the supply vessel of 83 m.

## Container ship {#sec:container}

The ship of 175 m has the hull S175. The model is that of @son1981, see {sec:container-model}. It has one propeller and one rudder. The metacentric height is only 0.30 m, so the ship rolls slowly and leans in a turn. The model cannot stop. Give this ship a course with way ahead. {tab:ships} has its data next to those of the survey boat and of the supply vessel.

@@table ships
Data of the three monohulls.

| | Survey boat | Supply vessel | Container ship |
|---|---|---|---|
| Length, beam (m) | 4.2, 1.3 | 83, 18 | 175, 25.4 |
| Draft (m) | 0.28 | 5.0 | 8.5 |
| Mass | 658 kg | 4977 t | 21 753 t |
| Block coefficient | 0.42 | 0.65 | 0.56 |
| Waterline coefficient | 0.75 | 0.80 | 0.709 |
| Metacentric height (m) | 0.51 | 2.07 | 0.30 |
| Natural period: heave, roll, pitch (s) | 1.1, 1.4, 1.0 | 6.6, 10.5, 6.5 | 8.3, 33, 8.3 |
| Damping ratio: heave, roll, pitch | 0.3, 0.15, 0.3 | 0.2, 0.15, 0.3 | 0.23, model, 0.23 |
| Added mass from | {eq:clarke-mass} | MSS file | model |
| Main thrust | 520 N, azimuth ±35° | 420 and 655 kN, azimuth | propeller 6.5 m, rudder ±35° |
| Bow thrusters | 120 N | 2 × 300 kN | none |
@@

## NIVALIS, an icebreaker {#sec:nivalis}

\index{NIVALIS}\index{icebreaker!NIVALIS}NIVALIS is our own design of a research ship for the Arctic. The points of its hull are in `tools/blender/nivalis.json`. The hull was drawn in a program for ship design, with a flat bow that slides onto the ice. The program measured this drawing with the command of {sec:hull-drawing}. Weights, engines and rudders are those of the design. The ship exists only on paper. No classification society has approved its strength, its power in ice or its stability.

@@table big-ships
Data of the two ships with rudders. $L$ is the length of the waterline.

| | NIVALIS | ARTEMIS 56 |
|---|---|---|
| Length: waterline, over all (m) | 120, 125 | 52.5, 56 |
| Beam at the waterline, draft (m) | 23.8, 8.5 | 10.08, 2.95 |
| Mass (t) | 15 795 | 777 |
| Block coefficient, waterline coefficient | 0.63, 0.86 | 0.49, 0.80 |
| Metacentric height (m) | 3.61 | 1.33 |
| Natural period: heave, roll, pitch (s) | 7.1, 10.2, 6.3 | 3.8, 7.3, 3.6 |
| Damping ratio: heave, roll, pitch | 0.2, 0.075, 0.3 | 0.2, 0.075, 0.3 |
| Power, propellers | 2 × 8 MW, 4.2 m | 2 × 1 MW, 1.6 m |
| Bollard pull (kN) | 1620 | 212 |
| Rudders | 2 × 12.2 m² | 2 × 3.81 m² |
| Top speed (m/s) | 9.7 | 8.5 |
| Resistance (kN) at a speed (m/s) | 201 at 5.1, 747 at 8.7 | 48 at 6, 126 at 8.5 |
| Turning circle, rudder 35°: advance, width | 3.1 $L$, 2.4 $L$ | 3.1 $L$, 2.3 $L$ |
| Angle of the stem, of the waterline | 22°, 23.3° | |
@@

The bow has an angle of only 22° to the water. This is what lets it break ice: in {eq:ice-bending} a flat bow needs much less force than a steep one. In ice of 1 m NIVALIS runs at 3.1 m/s, and ice of 2 m stops it. {ch:ice} has the details. In open water it can turn within 2.4 lengths. The rules of the International Maritime Organization ask for an advance of at most 4.5 lengths and a width of at most 5, so both ships are well inside. These circles come from our model with the numbers of a ferry for the rudders ({sec:two-rudders}), and not from a test.

The time constants, the damping and the radii of gyration of both ships are assumed. The efficiency of the propellers, 0.65 for NIVALIS and 0.54 for ARTEMIS 56, is assumed as well, and the top speed depends on it.

## ARTEMIS 56, a yacht {#sec:artemis}

\index{ARTEMIS 56}ARTEMIS 56 is a motor yacht of 56 m with three decks, also our own design. Its hull is slender and has a small bulb at the bow. A script in the folder `tools/blender` draws it from a few curves, so you can change the lines and measure the new hull. The weights and the places of the shafts and rudders are those of the design, the engines and the propellers are assumed. The design has fins against rolling. They are not in the model, so this ship rolls more than it should at speed. Its stability and its strength have not been approved.

The scenario `same_sea` lets five ships and boats run side by side through the same waves, among them these two.

## Wind and deck {#sec:outline-data}

The area above the water, its height and its middle are in the entry `windage`. We measured these values on the 3-D models. {sec:wind-load} has the table. The entries for water on deck are measured in the same way, see {sec:deck}. If you know the real ship, replace these values.

@@in bluerov2.yaml; bluerov2_heavy.yaml; bluerov2_heavy_benzon.yaml; bluerov2_heavy_fossen.yaml; remus100.yaml; micro_auv.yaml; lauv_marie.yaml; rexrov2.yaml; eelume.yaml; otter.yaml; survey_boat.yaml; survey_usv.yaml; northern_clipper.yaml; supply_vessel.yaml; container_ship.yaml; nivalis.yaml; artemis.yaml
