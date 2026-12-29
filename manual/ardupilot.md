[Manual](README.md) · [OceanTwin](../README.md)

# Test ArduPilot

The real ArduPilot program can steer a vehicle of OceanTwin. ArduPilot sends its motor signals, OceanTwin answers with position, speed and acceleration, and waits for ArduPilot in every step, so a slow computer does not change the result. Get SITL, the version of ArduPilot that runs on a computer, from [ardupilot.org](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html). Then:

```
oceantwin ardupilot examples/ardupilot_boat.yaml   # writes boat.parm and prints the command that starts ArduPilot
oceantwin run examples/ardupilot_boat.yaml         # in a second terminal
```

`examples/ardupilot_rov.yaml` does the same with ArduSub and the BlueROV2 Heavy. For your own scenario one line is enough: `controller: {code: "oceantwin_core.ardupilot:ArduPilot"}`. It works for ROVs with eight thrusters, boats with two propellers, ships with one or two rudders and boats with steerable drives.

No ground station at hand? `examples/ardupilot_drive.py` arms the vehicle and drives it, without any other package:

```bash
python examples/ardupilot_drive.py boat        # three points in GUIDED mode
python examples/ardupilot_drive.py rov         # down, hold the depth, ahead, turn
```

We ran this with the real programs, version 4.7.3. ArduRover brought the Otter to all three points in waves of 0.4 m, 6 m/s wind and a current of 0.2 m/s, each time to 3 m in about 35 s. ArduSub took the BlueROV2 Heavy down to 4.1 m at 0.49 m/s, the speed that its own formula gives for this stick, and then held depth and heading without the sticks. The parameter file that OceanTwin writes lowers the noise of ArduPilot's simulated barometers from 0.2 m to 0.01 m. With 0.2 m the ROV moves up and down by about 0.3 m while it holds its depth. The script sends the sticks 20 times per second. With gaps ArduSub thinks that the pilot is gone. In the waves ArduRover says "Accels inconsistent" for the first 25 s before it arms. ArduSub reported no position in this test, so try depth and heading there, not missions. It also repeats the message "yaw alignment complete". We do not know why and saw no effect on the vehicle.
