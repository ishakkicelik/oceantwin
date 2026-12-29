# ArduPilot in the loop

Written by `tools/check_ardupilot.py` on 2026-12-29 for the code `7ec23da2608686a6`. The numbers come from the true track in OceanTwin, not from what ArduPilot believes. ArduPilot and OceanTwin wait for each other in every step, but the pilot sends its commands by the clock on the wall, so a second run gives slightly different numbers.

![Tracks](ardupilot.png)

## Otter with ArduRover

- Program: ArduRover V4.7.3 (d9c5097c), SHA-256 `dd30abdc809bc37fcf4f7319afe44f7b1e4ccb6019193e1914fcf9bd72d19ebc`
- ArduPilot: `ardurover --model JSON:127.0.0.1 --home 36.750000,-122.100000,0,0 --defaults boat.parm -I0 --rate 400`
- OceanTwin: `oceantwin run scenario.yaml --save out`
- Pilot: `python examples/ardupilot_drive.py boat --port 5760`
- Files: [boat/scenario.yaml](boat/scenario.yaml), [boat/boat.parm](boat/boat.parm), [boat/commands.txt](boat/commands.txt), [boat/track.csv](boat/track.csv)

| Check | Measured | Limit | Unit | |
|---|---|---|---|---|
| true distance to the point 60 m north, 0 m east | 0.41 | 4 | m | passed |
| true distance to the point 60 m north, 50 m east | 0.76 | 4 | m | passed |
| true distance to the point 0 m north, 50 m east | 1.91 | 4 | m | passed |

## BlueROV2 Heavy with ArduSub

- Program: ArduSub V4.7.3 (d9c5097c), SHA-256 `87e955381041528776432ec3e0d766903d33f6c14f7fd24c43e7acd63de36283`
- ArduPilot: `ardusub --model JSON:127.0.0.1 --home 36.750000,-122.100000,0,0 --defaults rov.parm -I1 --rate 400`
- OceanTwin: `oceantwin run scenario.yaml --save out`
- Pilot: `python examples/ardupilot_drive.py rov --port 5770`
- Files: [rov/scenario.yaml](rov/scenario.yaml), [rov/rov.parm](rov/rov.parm), [rov/commands.txt](rov/commands.txt), [rov/track.csv](rov/track.csv)

| Check | Measured | Limit | Unit | |
|---|---|---|---|---|
| speed down in the last 5 s of 8 s, difference to the 0.49 m/s that ArduSub wants | 0.01 | 0.05 | m/s | passed |
| change of depth, no stick for 8 s | 0.13 | 0.15 | m | passed |
| change of heading, no stick for 8 s | 2.60 | 10 | deg | passed |
| change of depth, no stick for 10 s | 0.02 | 0.15 | m | passed |
| change of heading, no stick for 10 s | 7.28 | 10 | deg | passed |
