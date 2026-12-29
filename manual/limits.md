[Manual](README.md) · [OceanTwin](../README.md)

# Limits

What is missing, what is assumed, and where the numbers do not fit. Read this before you trust a result.

## Compared with reality

- We compared only one vehicle model with recordings of a real vehicle, the BlueROV2 Heavy, see [Fit the model to your own ROV](fit_your_rov.md). For the others we did not. The parameters come from the sources named in each file in `config/`.
- The container ship was compared with turns of a ship model in a tank. It turns at the right rate but loses too much speed: with 35 degrees of rudder 46 % of the speed are left, measured were 56 %.
- This is not a flow solver (CFD). The waves are linear. The spray is only in the picture.
- NIVALIS and ARTEMIS 56 are designs on paper. No classification society has approved them. Their rudders have the coefficients of a small ferry, their damping and the efficiency of their propellers are assumed.
- The speed of the BlueROV2 with six thrusters is that of its data sheet because we chose its drag so. LAUV Marie has the propeller of the REMUS 100. The Eelume feels no waves.
- `identify` finds numbers that predict well, not the true ones: from two dives of the same ROV it finds an added mass in surge of 3 kg and of 11 kg. Current and the pull of a tether are not in it, and it works for ROVs only.
- The micro AUV, the survey boat, ARTEMIS 56, NIVALIS and RexROV 2 do not exist as real vehicles.

## Waves, coast and wind

- The shape of the ship waves comes from thin-ship theory. This theory alone gives far too high waves for large and slow ships, so the height is scaled down to a formula from measurements of displacement ships. For small boats and catamarans that formula is outside its range. A turning ship has the waves of a straight course.
- The height and the place of the bow wave come from Noblesse et al. (2008), who studied fine bows, so for a full bow it may be too high. How fast it gets lower to the side of the ship is our estimate.
- Waves turn over the ground only, not in a current. Every wave has one direction at a place, so where waves cross behind a shoal some of them are missing. Ship waves and waves from a wall do not turn. The method follows rays, which know nothing about diffraction, so the height is evened out over half a wavelength and kept between 0.3 and 1.8 of the height without turning. These three values are assumptions.
- Waves are followed from wall to wall until they are below 3 % of their first height. At the free ends of a wall the height is right, but the small shift of the phase there is missing.
- The gusts are as wide as the scene and equally strong at all heights. Buildings and large ships shelter from the wind, hills do not. The stronger wind at the corners of a building is missing. The current that the wind drives has the direction of the wind, without the turn that the rotation of the earth causes, and it knows no coast.
- The slow push of the waves has no turning moment. The formula for hulls without a table has no effect of speed.
- Coefficients of the breaking-wave push are assumptions and marked as such in `breaking.py`.

## Ships and stability

- Water on deck comes from the waves only. The water that piles up at the hull, the own bow wave and water that falls from above are missing, so ships at speed get less water than real ones. When a boat leans more than 75 degrees the run says that it capsized, and from then on it only drifts. The heights of the bulwarks and the freeing ports are typical values, not those of real ships.
- The righting arm belongs to a simple hull with the main dimensions of the vehicle, not to its drawing, except for NIVALIS and ARTEMIS 56. How full the simple hull is in the middle is assumed. For the container ship this alone changes the arm by 0.13 to 0.26 m between 30 and 60 degrees. The hull is closed up to its deck: no water runs in through openings, and forecastle and deckhouses do not help. Trim while heeling, and the change of the arm between the crest and the trough of a wave, are missing. So OceanTwin shows how a boat capsizes, but it does not prove that a real one is safe.
- Ships act on each other through their waves and through the pull of potential flow. The change of the drag and of the rudder force beside another ship is missing. The propeller loses thrust near the surface after a formula, the air that it draws in is not calculated.
- The damping of ship motions does not depend on the frequency of the waves (no radiation memory). Heave and pitch are compared for waves of 1.5 ship lengths and more. For shorter waves, and for turning circles and zigzags of real ships, we had no measured data to compare with.
- Squat follows Tuck (1966) with the mean coefficients that Ha and Gourlay (2017) give for cargo ships. For small boats these coefficients are a guess.
- The pull of walls and other ships comes from potential flow with the hull as a line of sources. It has no viscous part, so do not use it to judge a real passage. The deadrise angle of 20 degrees for the bow impact is an assumption.
- The supply vessel follows `osv.m` of November 2025, which is made for positioning. It does not keep a straight course above 3 m/s. The model of the Northern Clipper is valid below 3 m/s, too, and its motions in heave, roll and pitch are assumed.

## Platforms and ice

- The platforms make no waves, their columns do not shield each other, the slow push of the waves is missing, and tower and blades do not bend. The lines were compared with printed numbers, not with a run of MoorDyn or OpenFAST. The deck and the depth of water of the drilling platform are our choice, and its chains are chosen to be as stiff as the springs in the tank.
- The ice is flat and does not move. Ridges, pressure, drift and ice in the propellers are missing. Ice from spray covers the ship evenly and never breaks off, its growth was measured on ships of 20 to 75 m, and a single case can be wrong by a factor of two or more. In ice of 1.4 m NIVALIS turns within 10 lengths, two real icebreakers needed 13 to 17.

## Robots, tether and twin

- The tether has no bending stiffness and does not swing by its own vortices, which raises the drag of a tight cable. It does not feel the motion of the water in waves, does not get caught at structures, and has no winch. Gazebo does not show it. The digital twin does not know the tether, so it takes its pull for a bit more current.
- The digital twin finds a weak thruster only when the vehicle uses it. A thruster that has failed before the start can be taken for current.
- A vehicle stops at the ground, at structures and at other vehicles, but nothing bends, breaks or leaks. For this the hull is a block with round edges, a ship has a wedge as its bow, and thrusters or frames that stick out are missing. How much a hull bounces (0.2) and rubs (0.4) is assumed, change it with `contact: {restitution: 0.1, friction: 0.3}`. The time of a hit is one step of the simulation, so read the impulse and not a force. Buoys give way, and a boat that has capsized touches nothing. The digital twin does not know what a wall is: when an ROV leans on one, the push of the wall looks like a current to it (0.14 instead of 0.20 m/s in our test).

## Swarms and planning

- The members of a swarm know their own place exactly unless you give them `navigation: sensors`. The radar of the boats and the sonar of the AUVs, which show a member that has failed, work without an error, and the 15 m of the sonar are assumed. One place gives the lanes to the boats, as a station on land would do.
- A wide formation needs wide turns. A member goes at most 1.35 times as fast as the formation, so the outermost one falls behind when the turn is sharper than about three times the half width. In our test 24 AUVs in a circle of 54 m were about 3 m away from their places (rms), because the path turns with a radius of 50 m.
- The boats of a swarm avoid each other, but they do not follow the complete rules of the road (COLREG). A vehicle outside a swarm avoids nobody without `avoid` or `planner`.
- The planner looks as far as its horizon, about half a minute for a small boat. A deep dead end or a long quay across the route is too big for it. It knows the true chart and the true places of the others, not what a sensor sees, and it knows no rules of the road.

## Sensors, light and sound

- The light under water has three colors, not a full spectrum. The clearness of the water is one number, `visibility`, and the same everywhere. Shadows of the vehicle in the glow of its lamps are missing. How the camera chooses exposure, contrast and white balance is our choice, not that of a real camera.
- The night is made for the viewer. Gazebo has none and shows daylight with a low sun, with a warning. The stars are a random field, not the real sky, and the moon has no phases, only a brightness. Lamps throw no shadows, only the moon does, and a picture is lit by the lamps that matter most at that place, the others are only points of light. Boats below 7 m have their white light less than the 1 m above the sidelights that the COLREGs ask for, because their mast is too short. No sensor sees the lights, and `avoid` does not look at them.
- The sonar pictures know straight ways and ways over one mirror (a wall, a pipe, a vehicle or the surface of the water). Ways with more than two reflections, bubbles and the bending of the sound in layers are missing. How well walls and vehicles reflect is assumed. All seabeds have the same strength of echo, -27 dB. That of structures and vehicles, -20 dB, and the noise of the sonar are assumptions.
- The hydrophone gives levels, no sound and no direction. It hears the sea and ships of the classes in `noise.py`, not the own vehicle, and small electric boats are silent. The hydrophone does not know the ice.
- The battery has the voltage curve of one measured cell type, scaled to the size of the pack. Only the BlueROV2 has the energy of its real pack. For the other vehicles the energy, the load of the electronics and the efficiency are assumptions, so a computed endurance is only as good as the numbers that you put in. The container ship has no data for its shaft power, so it can have no battery.

## Maps

- `harbor_passage`, `narrow_channel` and `dock` are invented. No map here is a chart, do not use them for navigation.
