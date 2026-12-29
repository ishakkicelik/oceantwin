# What the program cannot do

Every model leaves something out. This list helps you to decide whether the program fits your question.

## Vehicles

No vehicle here was measured by us. The numbers come from papers, from published models and from data sheets, and the two sets of data for the BlueROV2 show how far such numbers can be apart ({sec:bluerov2}). The micro AUV, the survey boat, the yacht ARTEMIS 56 and the icebreaker NIVALIS do not exist, and the survey USV is an example hull. For them all coefficients are estimates.

The supply vessel follows a model of November 2025. A newer version has another hull and other data, and we kept the older one ({sec:supply}).

The model of the supply vessel was made for low speed and does not keep a straight course above about 3 m/s. That of the Northern Clipper ends at 3 m/s, too. The container ship can only go ahead. In a hard turn it loses too much speed: with 35° of rudder 46 % are left, where a ship model in a tank kept 56 % ({sec:check-maneuvers}).

The righting arm at large angles belongs to a simple hull with the main dimensions of the vehicle, except for NIVALIS and ARTEMIS 56, whose hulls we could measure ({sec:capsize}). Openings, deckhouses and the change of the arm in a wave are missing. The roll damping of our boats is a guess of the usual size and not a measurement, and it decides a lot in high waves ({sec:safe-region}). The damping of the motions in waves does not depend on the frequency, so the hull has no memory of the waves that it made a moment ago. For waves shorter than 1.5 ship lengths we had no measured data to compare with. There are none for turning circles and zigzags of a full-size ship either, only for a ship model with the hull of our container ship.

A vehicle stops at the ground, at a wall and at another vehicle, but nothing bends or breaks ({sec:contact}). The hull is a simple block for this, and parts that stick out are missing. The program gives the impulse of a hit, not the force, because the force depends on how the hull gives way. Buoys do not stop a boat, and a boat that has capsized goes through everything.

The members of a swarm know their own place exactly unless the scenario gives them `navigation: sensors`. The radar and the sonar that show a failed member have no error, and one place gives out the lanes of a search ({sec:coverage}).

The cable of a robot does not bend, does not swing by itself and does not get caught ({sec:tether}). Nets are not part of the model. A vehicle stops at a mooring line, but the line does not feel it, and nothing gets caught. A loose object moves but does not turn, and nothing except the ground stops it ({sec:gripper}).

The resistance of NIVALIS and ARTEMIS 56 comes from a regression over other ships, and their rudders have the numbers of a small ferry ({sec:two-rudders}). A real ship of this kind gets tests with a model before it is built.

## Ice

The ice is one flat sheet that stays where it is. Ridges, pressure, drifting ice and ice in the propellers are missing, and in real ice these are the things that stop ships. The breaking straight ahead was compared with tests in an ice tank, and for one of the ships in the literature the same method is 23 to 27 % too high. The turning in ice was fitted to two real icebreakers and is still too easy in thick ice. A slow boat between floes feels too little force ({ch:ice}).

Ice from spray grows with a rate that was measured on ships of 20 to 75 m, and a single case can be wrong by a factor of two or more. It covers the ship evenly and never breaks off ({sec:spray-ice}).

## Platforms

The platforms and their lines are for a first design and for tests of robots and boats ({ch:offshore}). The columns do not shield each other from the waves, a moving platform makes no waves, and the slow push of the waves is missing. The motion in waves was compared with one tank test. In waves from ahead with periods of 10 to 16 s the surge is about 40 to 75 % larger than in the tank ({sec:offshore-check}). The tower and the blades of the wind turbine are stiff, and the wind is the same over the whole rotor. The program does not check the rules of a class society.

The tests of the lines are with printed numbers of the reports, not with a run of MoorDyn or OpenFAST and not with a line in the sea. The two inspections were made in the simulator only.

## Waves

\index{linear waves}The waves are linear. Real steep waves have sharper crests and flatter troughs. The program finds the places where waves break and takes the energy near the shore away, but it does not compute the flow in a breaker. The push of a breaker on a hull has coefficients that we assumed ({sec:breaker-push}).

Waves turn over the ground, but not in a current that changes from place to place. Each wave has one direction at each point. Behind a shoal, where waves cross, some of them are missing. Ship waves and waves that come back from a wall do not turn. The height is averaged over half a wavelength and kept between 0.3 and 1.8 times the height without turning. These three values are assumptions.

Reflected waves are followed until they are below 3 % of their first height. At the free end of a wall the height is right, but the small shift of the phase is missing.

## Wind and current

The gusts are equally strong at all heights and as wide as the whole scene. Buildings and large ships give shelter. Hills do not, and the faster wind at the corners of a building is missing.

The current that the wind drives has the direction of the wind. The deflection by the rotation of the earth is missing, and so is the effect of a coast. The tidal current comes from one point and is the same everywhere on the map. It does not go around the piers of a bridge or into a bay.

## Ships near walls and other ships

The hull is a line of sources and the water has no friction. So the pull of a wall and of another ship has the right direction and order of size, but it is no basis for judging a real passage. Squat uses mean coefficients of cargo ships. For small boats they are a guess. The waves of a ship come from the theory of thin ships and are scaled to a formula from measurements on ships. For small boats and catamarans this formula is outside its range. A ship that turns makes the waves of a straight course.

Water on deck comes from waves only. The water that the bow piles up and water that falls from above are missing, so a fast ship gets less water than a real one.

## Sensors and light

The sensors have noise, bias, delay and gaps, but not every error of the real world. Sonar and radar see each solid as a clean echo. The two picture sonars know the grain, the shadows and the noise of a picture, and ghosts over one mirror ({sec:sonar-ghosts}). Echoes from fish and bubbles do not exist, and no sound is reflected more than twice. How well walls and vehicles reflect is assumed. The pictures have not been compared with a recording of a real sonar. Several noise values are assumptions, and {sec:instruments} says which. The position by satellite is not worse near a bridge. The hydrophone gives levels and no direction, and it does not hear its own vehicle.

\index{visibility!limits}The light under water has three colours and not a full spectrum. The clarity of the water is one number for the whole scene. The camera chooses its exposure and colours in the way that we wrote down for it, not like a certain real camera. Shadows are soft ellipses of the four nearest vehicles.

## Rules of the road

The method follows the rules for two power-driven vessels that see each other. Narrow channels, traffic lanes, sailing boats, fishing boats and fog are not covered. The judge of the encounters is our own reading of the rules. The members of a swarm keep clear of each other with a simpler method and do not follow all of the rules.

The planner of {sec:planner} looks about half a minute ahead. A deep dead end or a long quay across the route is too large for it. It knows the true chart and the true places of the others, and it knows no rules of the road.

## Maps

The three depth maps are from the years 2007 to 2012, and sand moves. The bridge and the depth map are there, but quays, buoys, wrecks and cables of the real places are not. The clarity of the water and the look of the ground are assumed. No map of this program is a chart. Do not use it for navigation.

## What it is good for

\index{use of the program}The program is made to test software: a controller, an estimator, a planner, a detector, a swarm. For this work it matters that the sea has the right periods and heights, that the vehicle answers with the right delay and size, that the sensors fail in typical ways and that the same test can run again and again. It is also a place to learn how these things work together. Use it to find mistakes early, on land. The last test belongs to the real vehicle in real water.
