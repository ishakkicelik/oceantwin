[Manual](README.md) · [OceanTwin](../README.md)

# Drones and aircraft (experimental)

A drone can take off from a boat, search the water, call the boat by radio and land on its deck again. **Aviation is not our field.** We are naval engineers. We took the models from published work, tested the equations, and flew the missions only in the simulator. If you know aircraft or drones, please check this part, improve it and tell us what is wrong.

| | |
|---|---|
| Drones | X500 (numbers from PX4-gazebo-models), AscTec Firefly (numbers and rotor model from RotorS, Furrer et al. 2016) |
| Aircraft | flying wing Skywalker X8, model of `skywalkerX8.m` in MSS, coefficients from the flight tests of Løw-Hansen et al. (2025) |
| Controller of the drones | Lee, Leok and McClamroch (2010) |
| Ground effect above water and deck | Sanchez-Cuevas et al. (2017), Cheeseman and Bennett (1955), as printed by Kan et al. (2019) |
| Scenarios | `drone_search`, `air_sea_survey`, `air_sea_swarm` |
| What is missing | stall, start and landing of the aircraft, the turbulence behind the house of a ship, rotors that hit something. Camera and radio have assumed ranges, and the pictures are not analyzed |

![The drone on the deck of the survey USV, in Gazebo](../media/gazebo_drone_deck.jpg)

[THIRD_PARTY.md](../THIRD_PARTY.md) has the full sources and licenses.
