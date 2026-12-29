# Pictures and videos

| Folder | Content |
|---|---|
| `moving/` | short pieces of the videos below, as moving pictures for the pages of the manual. `passing_ship.webp` and `water_on_deck.webp` come from Gazebo |
| `figures/` | figures of the [book](../book/OceanTwin_Book.pdf), made by the programs in `book/figures` |
| `scenarios/` | scenarios that were written for a picture |

The GitHub sharing card (`social_preview.jpg`) uses the OceanTwin logo and the harbor scene from `harbor.jpg`. `banner.jpg` has parts of three pictures of the viewer: `rov_inspection`, `harbor.jpg` and `turbine_inspection.jpg`.

The files whose names begin with `gazebo_` are recordings of Gazebo with the ROS 2 nodes running. All others were made with the viewer of OceanTwin and `tools/capture.py`. Only `vehicles.jpg` was made in Blender.

| File | Scenario | Time in s | Speed |
|---|---|---|---|
| `harbor.jpg` | `harbor_passage` | 112 | |
| `vehicles.jpg` | the shapes of the vehicles, `book/figures/render_vehicles.py` | | |
| `icebreaker.jpg` | `icebreaker` | | |
| `icebreaker.mp4` | `icebreaker` | 260 to 308 | 6x |
| `survey_boat.jpg` | `harbor_passage` | 150 | |
| `find_a_way.jpg` | `find_a_way`. White: some of the ways that the planner tries, line: the way it takes | | |
| `find_a_way.mp4` | `find_a_way` | 6 to 69 | 3x |
| `harbor_ship.mp4` | `harbor_passage` | 100 to 124 | 2x |
| `harbor_boat.mp4` | `harbor_passage` | 60 to 70 | 1x |
| `swarm_search.mp4` | `swarm_search` | 36 to 56 | 2x |
| `swarm_school.mp4` | `scenarios/swarm_school_clear_water.yaml` | 40 to 50 | 1x |
| `big_swarm.mp4` | `big_swarm`: boats, AUVs with `visibility: 60`, then the whole run from above | 38 to 45, 55 to 62, 8 to 328 | 1x, 1x, 20x |
| `rov_inspection.mp4` | `rov_inspection` | 30 to 40 | 1x |
| `editor.jpg` | `oceantwin edit harbor_passage` | | |
| `gazebo_narrow_channel.jpg` | `narrow_channel` | 11 | |
| `gazebo_survey_boat_calm.jpg` | `scenarios/calm_survey_boat.yaml` | 30 | |
| `gazebo_bay_harbor.jpg` | the place of `harbor_passage` with waves of 0.9 m and one boat | | |
| `gazebo_island_beach.jpg` | `scenarios/island_beach.yaml` | | |
| `gazebo_waves_1m_2m.mp4` | `scenarios/waves_1m.yaml`, `scenarios/waves_2m.yaml` | 17 s each | 1x |
| `imazu_survey_boat.png`, `imazu_container_ship.png` | `oceantwin benchmark imazu --model survey_boat --plot ...`, the same with `container_ship` | | |
| `gazebo_depths.jpg` | `scenarios/depth_20m.yaml`, the depth of the vehicle and of the seabed changed for each picture | | |
| `gazebo_golden_gate.jpg` | `golden_gate` | | |
| `gazebo_monterey_maui.jpg` | `monterey_canyon`, `maui` | | |
| `gazebo_water_on_deck.mp4` | `scenarios/water_on_deck.yaml` | 7 to 24 | 1x |
| `platforms.jpg` | `oc3_hywind`, `oc4_semi`, `issc_tlp`, `drilling_semi`, four pictures | | |
| `turbine_inspection.jpg`, `turbine_inspection.mp4` | `turbine_inspection` | 150; 100 to 212 | 8x |
| `mooring_inspection.jpg`, `mooring_inspection.mp4` | `mooring_inspection` | 215; 185 to 241 | 4x |
| `night_harbor.jpg` | `harbor_passage` with the button Night, camera `{dist: 215, el: .09, az: -1.35}` | 0 | |
| `night_icebreaker.jpg` | `icebreaker` with the button Night, camera `{dist: 120, el: .16, az: 2.7}` | 50 | |
| `night_chain.jpg` | `mooring_inspection` with the button Night | 150 | |
| `sidescan_wreck.png` | `oceantwin run wreck_search --duration 150 --save out`, part of `auv_sidescan.png` | | |
| `gazebo_nivalis.jpg` | `same_sea`: NIVALIS, behind it the supply vessel | about 1 | |
| `gazebo_drone_deck.jpg` | `drone_search`, the drone waits on its deck | about 1 | |
| `gazebo_gripper.jpg` | `rov_gripper`, with a camera in front of the vehicle | 42 | |
| `gazebo_passing_ship.mp4` | `scenarios/passing_ship.yaml`, the gray line without the ship | 8.5 to 29.5 | 1x, 0.3x while the boat turns over |

`swarm_school.mp4` uses clear water and a smaller distance between the vehicles than the built-in scenario `swarm_school`, so that more of them can be seen at once.
