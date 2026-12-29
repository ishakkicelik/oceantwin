[Manual](README.md) · [OceanTwin](../README.md)

# How we checked it

`python tools/verify.py` runs all tests and writes [VERIFICATION.md](../VERIFICATION.md): what passed on which system, and the largest difference in every comparison. The records of the ArduPilot runs are in [verification/ardupilot](../verification/ardupilot/README.md).

MSS means its files of 25 December 2026 (commit 801cd77). The supply vessel and the tables of the slow wave push come from its files of 20 November 2025. The newer `osv.m` has another hull. In our tests a side current of 0.5 m/s pushed it with 2061 kN and the older one with 72 kN, so we stayed with the older one.

## Vehicles and their control

| Part | Compared with | Agreement |
|---|---|---|
| ROV plant, controllers, estimator, closed loop | our MATLAB/Simulink model | see `test/test_models_against_matlab.py`, `test_control_against_matlab.py` |
| ROV with controller, estimator and sensor noise, with the noise of Simulink | the same runs in Simulink | equal within 0.009 mm and 0.0016 deg |
| REMUS 100, Otter, catamaran without tables, supply vessel, container ship | `remus100.m`, `otter.m`, `otter_legacy.m`, `osv.m`, `container.m` of MSS at 200 random states each | see `test/test_models_against_matlab.py`, `test_ships_against_matlab.py` |
| BlueROV2, BlueROV2 Heavy with the data of Fossen, LAUV Marie, survey USV with its gyro, Eelume | the files of MSS with the same names, 100 to 200 random states each | numerical precision, `test/test_craft_against_matlab.py` |
| Northern Clipper | `northernClipper.m` of MSS | 2e-8 relative |
| Tether | catenary, towed cable, cable across a stream, each with its exact solution | sag within 3 cm of 20 m, angle within 0.05 deg, tension within 1 % |
| Digital twin in strong current | four currents of 0.35 to 0.6 m/s, healthy ROV | current within 0.02 m/s, no false alarm |
| ArduPilot connection | ArduRover and ArduSub 4.7.3, driven with `examples/ardupilot_drive.py` | three points passed at less than 3 m, speed down 0.49 m/s as ArduSub wants, depth held within 0.15 m after the dive and 0.05 m later; the numbers change a little from run to run, the last ones are in [verification/ardupilot](../verification/ardupilot/README.md) |
| Contact | energy of ship collisions after Minorsky (1959), momentum of two vehicles, an ROV that swims against a quay | 1e-15; the ROV in the whole simulation 0.4 % |
| Coefficients from a recording | a simulated vehicle with known coefficients, and recordings of a real BlueROV2 Heavy | mass with added mass within 12 %, see [Fit the model to your own ROV](fit_your_rov.md) |

## Ships

| Part | Compared with | Agreement |
|---|---|---|
| Resistance of a ship from its form | example printed by Holtrop and Mennen (1982) | within 1.1 % |
| Hull measured from its drawing | exact values of a Wigley hull | within 0.1 % |
| Turning circle, zigzag, pull-out and the simulators of these four | the same runs in MSS | container ship within 0.4 m after 600 to 700 s, the others within 0.00002 m, `test/test_maneuvers.py` |
| Turning circle and zigzag of the container ship | figures of Son and Nomoto (1981) | circle of 960 m within 3 m, headings within 0.5 deg |
| Steady turns of the container ship | model tests of Matsumoto in the same paper | rate of turn r' within 0.033; the ship loses too much speed, 46 % are left at 35 deg of rudder, measured 56 % |
| Slow push of the waves, formula, waves from the side | ShipX and WAMIT results for four ships in MSS | within 35 % for each ship and sea |
| Heave and pitch of the container ship and the supply vessel in waves | tables of the program ShipX for the S175 and a supply vessel, in MSS | waves of at least 1.5 ship lengths: heave within 0.12 and 0.21 of the wave height, pitch within 0.13 and 0.29 of the slope of the wave |
| Pull of a wall far away | formula for a dipole and its image | `test/test_wake.py` |

## Stability, roll and water on deck

| Part | Compared with | Agreement |
|---|---|---|
| Righting arm at large angles | wall-sided formula for a box and for two boxes; sum over 4 million cells for a ship hull | numerical precision; within 2 cm |
| Capsize | a boat under a slowly growing moment | heels to the angle of the arm, turns over above the largest arm, `test/test_stability.py` |
| Roll and heave without damping | energy of the survey boat and the supply vessel over eight rolls | constant within 0.01 %, `test/test_roll.py` |
| Safe region of a rolling boat, critical wave | exact solutions for an arm of the form x - x^3 | 1e-4 |
| Roll in low waves from the side | the roll equation alone against the simulator with all six motions, three boats | within 5 % |
| Roll test | known damping of simulated boats, with an error of the angle | damping ratio within 12 %; no recording of a real boat yet |
| Water on deck | break of a dam, period of sloshing, weight of the water, loss of stability by the free surface | `test/test_deck.py` |

## Platforms and wind turbines

| Part | Compared with | Agreement |
|---|---|---|
| Floating wind turbines OC3-Hywind and OC4: displaced water, righting moment, stiffness of the lines, natural periods | reports of NREL (2010, 2014) | 0.02 %; 1 %; 1 %; 5 % |
| Wind turbine of 5 MW: force in the shaft, pitch of the blades | report of NREL (2009) | 2 % (5 % at the rated wind); 0.3 deg |
| Tension-leg platform and drilling platform: natural periods | printed values; tank test of 1971 | 6 %; 2 % |

## Ice

| Part | Compared with | Agreement |
|---|---|---|
| Turning circle of NIVALIS and ARTEMIS 56 | limits of IMO MSC.137(76) | inside the limits; no test of a model or a ship |
| Resistance in level ice | 12 calculated values and 6 tests in an ice tank, both in Fan et al. (2019) | 0.9 %; 5.4 % |
| Growth of ice from spray | 58 cases of ships at sea near Alaska, NOAA (1985) | 13 % too little over all cases; right class in 72 % |
| Resistance between floes | tests in a tank, Huang et al. (2021) | 9 to 33 % too low, at the lowest speed 66 % |
| Freezing point and viscosity of sea water | UNESCO Technical Paper 44; ITTC 7.5-02-01-03 | 1e-6 deg C; 0.05 % |

## Waves and coast

| Part | Compared with | Agreement |
|---|---|---|
| Waves | linear theory: dispersion, continuity, surface and bottom condition | numerical precision |
| Height and period of a wind sea | JONSWAP growth law against a second law, from the Coastal Engineering Manual | height within 3 % |
| Highest wave in 3 hours, mean direction, spread | theory for a random sea | `test/test_weather.py` |
| Waves that a wall throws back | standing wave, mirror image of a ship, integral of Rayleigh and Sommerfeld for a short wall, example II-7-4 of the Coastal Engineering Manual | `test/test_reflection.py` |
| Waves between two walls | an inner corner and a channel, each compared with its mirror images | `test/test_reflection.py` |
| Waves that turn in shallow water | table II-3-1 of the Coastal Engineering Manual | angle within 0.7 deg, height within 0.025 m for a wave of 1 m |
| The same on a slanting coast, and on a round shoal | law of Snell; exact rays, which are logarithmic spirals | `test/test_refraction.py` |
| Shelter behind a breakwater | exact solution of Sommerfeld | 0.06 rms of the wave height, relative to the open sea |
| Tide at the three real places, tidal current at two | predictions of NOAA for the same stations | tide within 1.2 cm, current within 1 cm/s |
| Height of the ship waves | measurements, formula of Kriebel and Seelig (2005) | not higher than measured, `test/test_wake.py` |
| Energy of the ship waves before they are scaled to that height | wave resistance integral of Michell | within 1 %, `test/test_wake.py` |
| Shape of the ship waves, deep and shallow | direct numerical integration for four hulls and speeds | mean error 3 to 16 % of the wave height, `test/test_wake.py` |

## Wind and current

| Part | Compared with | Agreement |
|---|---|---|
| Wind load on a hull | `blendermann94.m` of MSS | numerical precision |
| Size of the gusts | turbulence of ISO 19901-1 | within 12 % |
| Wind behind a building | wind tunnel, Snyder and Lawson (1994) | 0.11 rms of the free wind, `test/test_wind.py` |
| Current that the wind drives | profile of DNV-RP-C205, waves on this profile | `test/test_wind.py` |

## Water, sound and sensors

| Part | Compared with | Agreement |
|---|---|---|
| Net of light under the waves | law of Snell, one single wave, amount of light | `test/test_lamps.py` |
| Side-scan and imaging sonar over a flat seabed | law of Lambert times the pattern of the beam, by hand | within 0.4 dB, `test/test_instruments.py` |
| Mirrors and ghosts in the sonar pictures | echo of a flat plate and of a cylinder, mirror images of a target below calm water, traced rays behind a bent mirror | echo within 0.02 %, ghosts within 0.03 m and 3 %, `test/test_echo_mirrors.py` |
| Density, sound speed and conductivity of sea water | check values of UNESCO Technical Paper 44 | `test/test_water.py` |
| Magnetic field of the earth | official test values of the World Magnetic Model 2025 | `test/test_water.py` |
| Noise of a ship in shallow water | normal modes of the same channel | `test/test_noise.py` |

## Planning, rules and swarms

| Part | Compared with | Agreement |
|---|---|---|
| Planner between obstacles | random fields of piles with a crossing boat, three vehicles | no hit in 36 runs, and a hit in all 36 without the planner; `oceantwin benchmark fields` |
| Swarm of 12 boats and 24 AUVs | eight random cases with waves, wind, current and members that fail | no contact, smallest gap 4.1 m for boats and 1.5 m for AUVs, all lanes finished; `oceantwin benchmark swarm` |
| Rules of the road | the 22 encounters of Imazu (1987), full models | survey boat: never closer than 35 m, container ship: never closer than 1485 m, no broken rule in both; `oceantwin benchmark imazu`. The judge is our own reading of the rules |

## Pictures

| Part | Compared with | Agreement |
|---|---|---|
| Foam area | Monahan and O'Muircheartaigh (1980) | `test/test_breaking.py` |
| Ship waves and reflected waves in the picture of Gazebo | the same waves in the simulator, at 512 points | difference below 1 cm for a supply vessel at 7 m/s beside a quay; made with a script by hand |
| Picture of the sea | the surface that acts on the vehicles | below 1 mm rms |

## Aircraft (experimental)

| Part | Compared with | Agreement |
|---|---|---|
| Aircraft, drone (experimental) | `skywalkerX8.m` of MSS, a flight of 90 s; the X500 with the rotor model of Gazebo, 3 s; 18 minutes of hovering named by the maker | numerical precision; within 3 cm; within 1.5 minutes. No comparison with a recording of a real flight |

## Turning circle and zigzag in pictures

![Turning circle and zigzag of the container ship next to MSS, the paper and model tests](../media/maneuvers.png)

The top row has the turning circle and the zigzag of MSS, once with MSS in MATLAB and once with OceanTwin. Bottom left is the turning circle of Son and Nomoto (1981) for three metacentric heights, bottom right are steady turns next to the tests of a ship model.
