# Verification

Written by `tools/verify.py`, do not edit it by hand.

Verification answers one question: does the program calculate what its equations say? It does not say how close a vehicle in the simulator is to one real vehicle. For that see [Limits](manual/limits.md).

## Tests

| System | Date | Part | Passed | Failed | Skipped | Code |
|---|---|---|---|---|---|---|
| Ubuntu 24.04.5 LTS | 2026-12-29 | core | 741 | 0 | 0 | older, 7ec23da2608686a6 |
| Ubuntu 24.04.5 LTS | 2026-12-29 | ROS 2 and Gazebo | 15 | 0 | 0 | older, 7ec23da2608686a6 |
| Windows 11 | 2026-12-29 | core | 761 | 0 | 0 | this version |

The fingerprint of this version of the code is `050cf0496769a1bd`. The software: Ubuntu 24.04.5 LTS: Python 3.12.3, numpy 1.26.4, scipy 1.11.4, matplotlib 3.6.3, pillow 10.2.0, pytest 7.4.4, ROS jazzy, Gazebo 8.16.0; Windows 11: Python 3.12.10, numpy 2.4.1, scipy 1.16.3, matplotlib 3.10.8, pillow 12.0.0, pytest 9.0.2.

## Largest difference that was measured

From the same run. The test fails when the difference is above the limit.

| What | Compared with | Largest difference | Limit | Unit | Test |
|---|---|---|---|---|---|
| ROV with controller in a current, runs of 120 and 180 s | our Simulink model | 1e-8 | 1e-7 | m, m/s, rad | `test_control_against_matlab.py` |
| Otter and REMUS 100: a turn of 120 s | MSS | 3e-8 | 1e-6 | m, m/s, rad | `test_control_against_matlab.py` |
| Tide at the three real places | predictions of NOAA | 0.0054 | 0.012 | m | `test_climate.py` |
| Tidal current at two of them | predictions of NOAA | 0.38 | 1 | cm/s | `test_climate.py` |
| Shelter behind a breakwater, rms | solution of Sommerfeld | 0.06 | 0.08 | of the wave height | `test_coastal.py` |
| Energy of a collision at a right angle | formula of Minorsky (1959) | 0 | 1e-9 | relative | `test_contact.py` |
| Energy of a collision away from the middle | momentum and angular momentum, Chen (2000) | 4e-16 | 1e-9 | relative | `test_contact.py` |
| Impulse of an ROV at a wall, whole simulation | (1 + e) M v | 2e-4 | 0.03 | relative | `test_contact.py` |
| Lost energy of an ROV at a wall, whole simulation | (1 - e^2) M v^2 / 2 | 0.0039 | 0.05 | relative | `test_contact.py` |
| Kalman filter of the ROV: state after every step | our MATLAB code | 2e-10 | 1e-8 | m, m/s, rad | `test_control_against_matlab.py` |
| BlueROV2: acceleration at 200 random states | blueROV2.m of MSS | 3e-14 | 1e-10 | relative | `test_craft_against_matlab.py` |
| BlueROV2 Heavy of Fossen: acceleration at 200 random states | blueROV2Heavy.m of MSS | 2e-14 | 1e-10 | relative | `test_craft_against_matlab.py` |
| LAUV Marie: acceleration at 200 random states | lauvMarie.m of MSS | 4e-13 | 1e-10 | relative | `test_craft_against_matlab.py` |
| BlueROV2: 120 s with a constant load in a current | blueROV2.m of MSS | 1e-7 | 1e-6 | m | `test_craft_against_matlab.py` |
| BlueROV2 Heavy of Fossen: 120 s with a constant load in a current | blueROV2Heavy.m of MSS | 2e-7 | 1e-6 | m | `test_craft_against_matlab.py` |
| LAUV Marie: 120 s with a constant load in a current | lauvMarie.m of MSS | 2e-10 | 1e-6 | m | `test_craft_against_matlab.py` |
| Survey USV: acceleration at 200 random states | surveyUSV.m of MSS | 3e-13 | 1e-10 | relative | `test_craft_against_matlab.py` |
| Gyrostabilizer: acceleration of the gimbal at 200 random states | surveyUSV.m of MSS | 2e-14 | 1e-10 | relative | `test_craft_against_matlab.py` |
| Survey USV: free roll for 20 s without the gyro | surveyUSV.m of MSS | 5e-13 | 1e-9 | rad | `test_craft_against_matlab.py` |
| Survey USV: free roll for 20 s with the gyro | surveyUSV.m of MSS | 3e-13 | 1e-9 | rad | `test_craft_against_matlab.py` |
| Northern Clipper: surge, sway and yaw at 200 random states | northernClipper.m of MSS | 2e-8 | 1e-5 | relative | `test_craft_against_matlab.py` |
| Skywalker X8: acceleration at 200 random states | skywalkerX8.m of MSS | 2e-14 | 1e-9 | relative | `test_craft_against_matlab.py` |
| Skywalker X8: acceleration of the propeller at 200 random states | skywalkerX8.m of MSS | 3e-16 | 1e-9 | relative | `test_craft_against_matlab.py` |
| Skywalker X8: flight of 90 s along four points | SIMskywalkerX8.m of MSS | 3e-9 | 1e-5 | m | `test_craft_against_matlab.py` |
| Eelume: accelerations of the base and the joints at 100 random states | eelume.m of MSS | 9e-13 | 1e-9 | relative | `test_craft_against_matlab.py` |
| Eelume: 120 s with a changing shape in a current | SIMeelume.m of MSS | 3e-15 | 1e-6 | m | `test_craft_against_matlab.py` |
| Eelume: joint angles in these 120 s | SIMeelume.m of MSS | 7e-16 | 1e-6 | rad | `test_craft_against_matlab.py` |
| Break of a dam of 1 m, mean depth | solution of Ritter | 0.0041 | 0.012 | m | `test_deck.py` |
| Heave of a flooded boat | the same run with a quarter of the time step | 0.0037 | 0.05 | m | `test_deck.py` |
| Echo of a plate that faces the sonar | image source | 2e-8 | 0.03 | relative | `test_echo_mirrors.py` |
| Echo of a smooth cylinder | curved mirror | 2e-4 | 0.03 | relative | `test_echo_mirrors.py` |
| Range of the echo and of its two ghosts below calm water | image sources | 0.022 | 0.08 | m | `test_echo_mirrors.py` |
| Strength of the ghost behind calm water | the image itself without water | 0.0011 | 0.15 | relative | `test_echo_mirrors.py` |
| Strength of the ghost with one way over calm water | image sources | 0.026 | 0.1 | relative | `test_echo_mirrors.py` |
| Width of a bundle of sound behind a mirror | traced rays | 8e-9 | 1e-4 | relative | `test_echo_mirrors.py` |
| Energy of a ghost below rough water, slope 0.03 | calm water | 0.096 | 0.15 | relative | `test_echo_mirrors.py` |
| Displaced water of oc3_hywind | report of NREL | 1e-5 | 0.2 | % | `test_floating.py` |
| Stiffness of the water in heave, oc3_hywind | report of NREL | 0.18 | 0.5 | % | `test_floating.py` |
| Displaced water of oc4_semi | report of NREL | 0.015 | 0.2 | % | `test_floating.py` |
| Stiffness of the water in heave, oc4_semi | report of NREL | 0.4 | 0.5 | % | `test_floating.py` |
| Righting moment of the water, oc3_hywind | report of NREL | 0.18 | 1 | % | `test_floating.py` |
| Righting moment of the water, oc4_semi | report of NREL | 0.86 | 1 | % | `test_floating.py` |
| Metacentric height of drilling_semi | report of 1971 | 0.12 | 1 | % | `test_floating.py` |
| Natural period in surge, oc3_hywind | printed value | 0.77 | 8 | % | `test_floating.py` |
| Natural period in heave, oc3_hywind | printed value | 2.9 | 8 | % | `test_floating.py` |
| Natural period in pitch, oc3_hywind | printed value | 1.6 | 8 | % | `test_floating.py` |
| Natural period in heave, oc4_semi | printed value | 1 | 8 | % | `test_floating.py` |
| Natural period in pitch, oc4_semi | printed value | 5.2 | 8 | % | `test_floating.py` |
| Natural period in surge, issc_tlp | printed value | 2.6 | 8 | % | `test_floating.py` |
| Natural period in heave, issc_tlp | printed value | 2.8 | 8 | % | `test_floating.py` |
| Natural period in pitch, issc_tlp | printed value | 0.64 | 8 | % | `test_floating.py` |
| Natural period in yaw, issc_tlp | printed value | 6.3 | 8 | % | `test_floating.py` |
| Natural period in heave, drilling_semi | printed value | 1.5 | 8 | % | `test_floating.py` |
| Natural period in pitch, drilling_semi | printed value | 1.1 | 8 | % | `test_floating.py` |
| Decay of heave of drilling_semi, first part | tank test of 1971 | 1.8 | 8 | % | `test_floating.py` |
| Decay of heave of drilling_semi, part that grows with the amplitude | tank test of 1971 | 1.4 | 8 | % | `test_floating.py` |
| Factor of the resistance in floes | Huang et al. (2021), table 4 | 0.032 | 0.035 | relative | `test_floes.py` |
| Resistance of a ship model in floes, Froude number 0.12 and 0.18 | tank tests in Huang et al. (2021) | 0.33 | 0.35 | relative | `test_floes.py` |
| Freezing point of sea water | UNESCO (1983), check value | 5e-7 | 1e-6 | deg C | `test_floes.py` |
| Viscosity of fresh water and sea water | ITTC procedure 7.5-02-01-03 (2011) | 5e-4 | 0.001 | relative | `test_floes.py` |
| Speed of a sinking sphere | V tanh(a t / V) | 2e-5 | 0.01 | of the final speed | `test_gripper.py` |
| Speed of an object that slides over the seabed | balance of drag and friction | 5e-16 | 0.01 | of the current | `test_gripper.py` |
| Momentum when the gripper takes an object | momentum of the two bodies before | 2e-15 | 1e-9 | N s and N m s | `test_gripper.py` |
| Place where the ROV puts an object down, in waves and current | the wanted place | 0.017 | 0.06 | m | `test_gripper.py` |
| Force of the jaws of an ROV that hovers | weight of the object in water | 3e-4 | 0.02 | relative | `test_gripper.py` |
| resistance in level ice | Fan et al. (2019), 12 values | 0.0086 | 0.01 |  | `test_ice.py` |
| resistance in level ice, bow first | ice tank, Fan et al. (2019), 6 runs | 0.054 | 0.09 |  | `test_ice.py` |
| resistance of a ship in calm water | example of Holtrop and Mennen (1982) | 0.011 | 0.015 |  | `test_ice.py` |
| advance of NIVALIS in lengths | IMO MSC.137(76), at most 4.5 | 3.1 | 4.5 |  | `test_ice.py` |
| tactical diameter of NIVALIS in lengths | IMO MSC.137(76), at most 5 | 2.4 | 5 |  | `test_ice.py` |
| volume of a hull from its drawing | exact values of a Wigley hull | 6e-4 | 0.003 |  | `test_ice.py` |
| waterplane of a hull from its drawing | exact values of a Wigley hull | 3e-4 | 0.003 |  | `test_ice.py` |
| midship of a hull from its drawing | exact values of a Wigley hull | 6e-4 | 0.003 |  | `test_ice.py` |
| bm of a hull from its drawing | exact values of a Wigley hull | 9e-5 | 0.003 |  | `test_ice.py` |
| bm_long of a hull from its drawing | exact values of a Wigley hull | 9e-5 | 0.003 |  | `test_ice.py` |
| Ice from spray, mean rate of 58 cases | cases at sea (NOAA) | 13 | 15 | % | `test_icing.py` |
| Ice from spray, cases in another class | cases at sea (NOAA) | 28 | 30 | % | `test_icing.py` |
| Roll period of a ship with ice, share of that without | mass and stability | 0.046 | 1.5 | % | `test_icing.py` |
| Sonar pictures of a flat seabed | law of Lambert and pattern of the beam | 0.03 | 0.4 | dB | `test_instruments.py` |
| Container ship: track of the turning circle, 700 s | container.m of MSS | 0.21 | 0.5 | m | `test_maneuvers.py` |
| Container ship: heel in the turning circle | container.m of MSS | 0.0065 | 0.02 | deg | `test_maneuvers.py` |
| Container ship: track of the zigzag, 600 s | zigzag.m of MSS | 0.32 | 0.6 | m | `test_maneuvers.py` |
| Container ship: heading in the zigzag | zigzag.m of MSS | 0.073 | 0.15 | deg | `test_maneuvers.py` |
| Container ship: rate of turn in the pull-out | container.m of MSS | 1e-7 | 0.001 | deg/s | `test_maneuvers.py` |
| Container ship: track after a rudder step of 5 deg | container.m of MSS | 0.17 | 0.4 | m | `test_maneuvers.py` |
| Container ship: track of SIMcontainer.m, 600 s | SIMcontainer.m of MSS | 0.0051 | 0.05 | m | `test_maneuvers.py` |
| Otter: heading steps, 1000 s | SIMotter.m of MSS | 4e-6 | 1e-5 | m | `test_maneuvers.py` |
| Otter: waypoints, 1000 s | SIMotter.m of MSS | 9e-7 | 1e-5 | m | `test_maneuvers.py` |
| Supply vessel: dynamic positioning, 250 s | SIMosv.m of MSS, November 2025 | 7e-9 | 1e-6 | m | `test_maneuvers.py` |
| REMUS 100: steps of heading and depth, 1400 s | SIMremus100.m of MSS | 2e-5 | 1e-4 | m | `test_maneuvers.py` |
| REMUS 100: waypoints, 1400 s | SIMremus100.m of MSS | 2e-5 | 0.001 | m | `test_maneuvers.py` |
| REMUS 100: zigzag 20-20, 100 s | zigzag6dof.m of MSS | 5e-11 | 1e-6 | m | `test_maneuvers.py` |
| Container ship: size of the turning circle for three GM | Fig. 9 of Son and Nomoto (1981) | 3 | 6 | m | `test_maneuvers.py` |
| Container ship: largest heel in the turn | Fig. 9 of Son and Nomoto (1981) | 0.048 | 0.5 | deg | `test_maneuvers.py` |
| Container ship: largest headings in the zigzag for two GM | Fig. 14 of Son and Nomoto (1981) | 0.43 | 0.8 | deg | `test_maneuvers.py` |
| Container ship: largest heel in the zigzag | Fig. 14 of Son and Nomoto (1981) | 0.17 | 0.8 | deg | `test_maneuvers.py` |
| Container ship: rate of turn r' in steady turns to 35 deg of rudder | model tests of Matsumoto | 0.033 | 0.045 |  | `test_maneuvers.py` |
| Container ship: speed V/V0 in steady turns | model tests of Matsumoto | 0.11 | 0.12 |  | `test_maneuvers.py` |
| BlueROV2 Heavy: acceleration at 200 random states | our Simulink model | 2e-15 | 1e-10 | relative | `test_models_against_matlab.py` |
| REMUS 100: acceleration at 200 random states | remus100.m of MSS | 1e-14 | 1e-10 | relative | `test_models_against_matlab.py` |
| Otter: acceleration at 200 random states | otter.m of MSS | 4e-15 | 1e-10 | relative | `test_models_against_matlab.py` |
| Catamaran without tables: acceleration at 200 random states | otter_legacy.m of MSS | 3e-15 | 1e-10 | relative | `test_models_against_matlab.py` |
| Lines of oc3_hywind, stiffness of the lines in surge | report of NREL | 0.0032 | 1.5 | % | `test_mooring.py` |
| Lines of oc3_hywind, stiffness of the lines in heave | report of NREL | 0.013 | 1.5 | % | `test_mooring.py` |
| Lines of oc3_hywind, stiffness of the lines in pitch | report of NREL | 0.1 | 1.5 | % | `test_mooring.py` |
| Lines of oc3_hywind, stiffness of the lines in yaw | report of NREL | 0.058 | 1.5 | % | `test_mooring.py` |
| Lines of oc3_hywind, pull of the lines at rest | report of NREL | 0.011 | 3 | % | `test_mooring.py` |
| Lines of oc4_semi, stiffness of the lines in surge | report of NREL | 0.95 | 1.5 | % | `test_mooring.py` |
| Lines of oc4_semi, stiffness of the lines in heave | report of NREL | 0.1 | 1.5 | % | `test_mooring.py` |
| Lines of oc4_semi, stiffness of the lines in pitch | report of NREL | 0.68 | 1.5 | % | `test_mooring.py` |
| Lines of oc4_semi, stiffness of the lines in yaw | report of NREL | 0.78 | 1.5 | % | `test_mooring.py` |
| Lines of oc4_semi, pull of the lines at rest | report of NREL | 2.6 | 3 | % | `test_mooring.py` |
| Wave from a short wall, rms | integral of Rayleigh and Sommerfeld | 0.042 | 0.09 | of the wave height | `test_reflection.py` |
| Waves in a channel, rms with the phase | exact modes of the channel | 0.42 | 0.45 | of the wave | `test_reflection.py` |
| Waves on a beach: direction | table II-3-1, Coastal Engineering Manual | 0.17 | 0.7 | deg | `test_refraction.py` |
| Waves on a beach: height | table II-3-1, Coastal Engineering Manual | 0.016 | 0.025 | of the wave height | `test_refraction.py` |
| Waves on a round shoal: phase | exact rays, logarithmic spirals | 0.0012 | 0.12 | rad | `test_refraction.py` |
| Equivalent roll damping, regular roll | energy lost in one period | 2e-16 | 1e-6 |  | `test_roll.py` |
| Equivalent roll damping, irregular roll | mean over a normal distribution | 8e-13 | 1e-6 |  | `test_roll.py` |
| Edge of the safe region | tanh, the exact solution for GZ = x - x^3 | 2e-6 | 1e-5 |  | `test_roll.py` |
| Edge of the safe region in a steady wind | exact solution for GZ = x - x^3 | 3e-6 | 1e-4 |  | `test_roll.py` |
| Critical wave of Melnikov | closed form for GZ = x - x^3 | 8e-6 | 1e-4 |  | `test_roll.py` |
| Area of the safe region in calm water | 4 sqrt(2) / 3, the exact one | 7e-4 | 0.02 |  | `test_roll.py` |
| Damping that a roll test in the simulator finds | damping in the file of the boat | 0.074 | 0.12 |  | `test_roll.py` |
| Roll in regular waves from the side | the roll equation alone | 0.032 | 0.05 |  | `test_roll.py` |
| Energy of a boat that rolls and heaves without damping | its energy at the start | 1e-5 | 1e-4 |  | `test_roll.py` |
| ROV with sensor noise, runs of 120 and 180 s | our Simulink model | 4e-8 | 1e-6 | m, m/s, rad | `test_rovstudy.py` |
| ROV with sensor noise: rms error of each axis | table of the study | 2e-8 | 1e-5 | m, deg | `test_rovstudy.py` |
| Container ship: heave in waves of 1.5 ship lengths and more | ShipX tables in MSS | 0.11 | 0.12 | of the wave height | `test_ship_motions.py` |
| Container ship: pitch in the same waves | ShipX tables in MSS | 0.11 | 0.13 | of the wave slope | `test_ship_motions.py` |
| Supply vessel: heave in waves of 1.5 ship lengths and more | ShipX tables in MSS | 0.21 | 0.21 | of the wave height | `test_ship_motions.py` |
| Supply vessel: pitch in the same waves | ShipX tables in MSS | 0.28 | 0.29 | of the wave slope | `test_ship_motions.py` |
| Supply vessel: acceleration at 200 random states | osv.m of MSS, November 2025 | 7e-15 | 1e-9 | relative | `test_ships_against_matlab.py` |
| Container ship: acceleration at 200 random states | container.m of MSS | 3e-14 | 1e-9 | relative | `test_ships_against_matlab.py` |
| Righting arm of a box, 0 to 21.8 degrees | wall-sided formula | 2e-11 | 1e-9 | m | `test_stability.py` |
| Righting arm of two boxes, 0 to 13 degrees | wall-sided formula | 3e-12 | 1e-9 | m | `test_stability.py` |
| Righting arm of a ship hull at 10, 30, 50 and 80 degrees | sum over 4 million cells | 0.0021 | 0.02 | m | `test_stability.py` |
| Cable between two points: sag of 20 m | catenary | 0.013 | 0.03 | m | `test_tether.py` |
| Cable between two points: force at its end | catenary | 6e-4 | 0.005 | relative | `test_tether.py` |
| Towed cable: angle to the stream | balance of weight and drag | 2e-9 | 0.05 | deg | `test_tether.py` |
| Cable across a stream of 0.5 m/s: tension | exact solution without weight | 0.0038 | 0.01 | relative | `test_tether.py` |
| Pitch of the blades at 12 to 25 m/s, NREL 5-MW turbine | report of NREL | 0.28 | 0.4 | deg | `test_turbine.py` |
| Force in the shaft at 5 to 25 m/s, NREL 5-MW turbine | report of NREL, read from the graph | 4.6 | 6 | % | `test_turbine.py` |
| Largest power coefficient, NREL 5-MW turbine | report of NREL | 1.9 | 3 | % | `test_turbine.py` |
| Energy of the ship waves before the scaling | wave resistance integral of Michell | 1e-4 | 0.01 | relative | `test_wake.py` |
| Ship waves beside the track, rms | direct integration of the wave integral | 0.16 | 0.2 | of the rms wave | `test_wake.py` |
| Height of the waves of a container ship | printed example, ERDC/CHL CHETN-IX-46 | 0.093 | 0.25 | relative | `test_wake.py` |
| Density of sea water | UNESCO Technical Paper 44 | 5e-9 | 1e-7 | kg/m3 | `test_water.py` |
| Speed of sound in sea water | UNESCO Technical Paper 44 | 5e-9 | 1e-6 | m/s | `test_water.py` |
| Conductivity of sea water | UNESCO Technical Paper 44 | 4e-9 | 1e-7 | ratio | `test_water.py` |
| Absorption of sound, 0.2 to 1000 kHz | Francois and Garrison (1982) | 0.078 | 0.12 | relative | `test_water.py` |
| Magnetic field of the earth, 100 places | test values of the World Magnetic Model 2025 | 7e-4 | 0.001 | nT | `test_water.py` |
| Slow push of the waves from the side, four ships | ShipX and WAMIT tables in MSS | 0.28 | 0.35 | relative | `test_weather.py` |
| Wind behind a building, rms | wind tunnel, Snyder and Lawson (1994) | 0.11 | 0.12 | of the free wind | `test_wind.py` |

## ArduPilot in the loop

See [verification/ardupilot/README.md](verification/ardupilot/README.md).
