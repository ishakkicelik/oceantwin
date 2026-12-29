# Run a scenario and look at it

A *scenario* is a small text file. It says what the sea is like, which vehicles are in it and what they do. The program comes with 30 of them.

## Your first run {#sec:first-run}

```bash
oceantwin view rov_inspection
```

The program computes 150 s of a dive in about five seconds. Then the browser opens and shows the result.

@@fig guide_rov w=70
The scenario `rov_inspection` in the browser. The dashed line is the route, the orange line is the way that the vehicle took.
@@

@@table view-keys small first
How to use the page.

| You want to | Do this |
|:--|:--|
| turn the view | drag with the mouse |
| come closer or go away | turn the mouse wheel |
| start and stop the time | space bar |
| go to another moment | click on the bar at the bottom |
| change the view | keys 1 (beside the vehicle), 2 (on board), 3 (whole area) |
| go to the next vehicle | key n |
| hide the instruments | key h |
@@

The page is one file, `rov_inspection.html`, in the folder where you typed the command. It works without a network, so you can send it to somebody who does not have the program.

## Numbers instead of pictures {#sec:numbers}

```bash
oceantwin run rov_inspection
```

```console
rov_inspection: 150 s simulated in 4.8 s
rov
  finish_time_s                103.420
  path_error_rms_m             0.038
  path_error_max_m             0.098
  navigation_error_rms_m       0.036
  navigation_error_max_m       0.243
  energy_wh                    0.471
```

The ROV reached the end of its route after 103 s. On average it was 4 cm away from the route, and 10 cm at most. The navigation error is the distance between the true place and the place that the vehicle believes from its sensors.

To keep the data, add a folder and a picture:

```bash
oceantwin run rov_inspection --save results --plot rov.png
```

The folder `results` then has one CSV file for each vehicle, one more for each measuring instrument, and the numbers above in `metrics.json`. Excel, MATLAB and Python can read them.

## Which one next? {#sec:which}

@@table good-ones small first
Good scenarios to look at first, and the time to compute them on our laptop. Walls and many vehicles take longer.

| Command | What you see | Time |
|:--|:--|--:|
| `oceantwin view rov_thruster_failure` | a thruster breaks, the twin finds it and the ROV goes on | 14 s |
| `oceantwin view wreck_search` | an AUV finds a wreck with its side-scan sonar | 52 s |
| `oceantwin view usv_harbor_patrol` | a small boat on patrol in wind and waves | 26 s |
| `oceantwin view harbor_passage` | two ships, a port, a bridge and a breakwater | 95 s |
| `oceantwin view turbine_inspection` | a boat scans a floating wind turbine, see {sec:inspections} | 99 s |
| `oceantwin view mooring_inspection` | an ROV follows the chains of a drilling platform | 121 s |
| `oceantwin view icebreaker` | a ship breaks ice, and a small boat follows | 69 s |
@@

## What else it can do {#sec:more}

This guide shows the first steps. The program can do more, and one command is enough to see each of these:

@@table more-things small first
More to try. The last column is the chapter of the book `OceanTwin_Book.pdf` that explains it.

| Command | What you get | Chapter |
|:--|:--|--:|
| `oceantwin benchmark imazu` | a table: do ships keep the rules of the road? | {n:swarms} |
| `oceantwin roll supply_vessel` | a table: which waves can capsize this ship? | {n:motion} |
| `oceantwin view find_a_way` | a boat finds its own way through a field of piles | {n:swarms} |
| `oceantwin view tethered_rov` | an ROV on a cable, which the current pulls | {n:motion} |
| `oceantwin view rov_gripper` | a gripper picks up an instrument from the seabed | {n:motion} |
| `oceantwin view snake_robot` | a robot like a snake swims along a pipeline | {n:motion} |
| `oceantwin view same_sea` | five vessels from 9 m to 175 m in the same waves | {n:vehicles} |
@@

Two more things need something from you. With a recording of your own ROV, `oceantwin identify` tells you how well the model fits and finds better numbers for it ({book:ownvehicle}). And if you want to train a controller by trial and error, the program has environments for Gymnasium ({book:owncode}).
