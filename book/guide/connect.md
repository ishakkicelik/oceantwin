# ROS 2, Gazebo and ArduPilot

Use these when your software already speaks to one of them.

## Install ROS 2 and Gazebo {#sec:ros}

You need Ubuntu 24.04. On Windows it runs inside WSL. Open a terminal as administrator, type `wsl --install -d Ubuntu-24.04`, and restart the computer when Windows asks for it.

Then, in Ubuntu, in the main folder of the project:

```bash
sudo bash tools/install_ubuntu.sh
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

The first line installs ROS 2 Jazzy and Gazebo Harmonic. These are many packages, so it takes a while. In every new terminal you need the two lines with `source` again.

## Drive a boat with ROS 2 {#sec:drive}

Terminal 1 starts the simulator with three vehicles, `usv`, `auv` and `rov`, and shows them in RViz:

```bash
ros2 launch oceantwin_ros sim.launch.py scenario:=fleet
```

Terminal 2 looks at the position of the boat, and then drives it:

```bash
ros2 topic list
ros2 topic echo --once /usv/odom
ros2 topic pub -r 5 /usv/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 1.0}, angular: {z: 0.1}}"
```

The boat goes 1 m/s forward and turns slowly to the left. Stop the command with Ctrl+C. One second later the autopilot takes over and holds the place. That is on purpose: a real boat must not go on when the link breaks. So your node has to send its commands again and again.

@@table ros-topics small first
The topics that you need first. `NAME` is the name of the vehicle.

| Topic | What it is |
|:--|:--|
| `/NAME/odom` | position and velocity as the vehicle knows them |
| `/NAME/ground_truth/odom` | the true ones, to check your software |
| `/NAME/imu/data`, `/NAME/gnss/fix`, ... | the sensors |
| `/NAME/cmd_vel` | speed forward and turn rate |
| `/NAME/cmd_course` | heading or course, speed and depth |
| `/NAME/goal_pose`, `/NAME/follow_path` | go to a point, follow a path |
| `/NAME/hold` | service: stay here |
@@

`scenario:=` also takes the full path of your own file. {Book:ros} has the complete table and a small node to start from.

## See it in Gazebo {#sec:gz}

```bash
ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=narrow_channel
```

@@fig photo_channel w=70
The scenario `narrow_channel` in Gazebo.
@@

The first picture needs about half a minute. The motion comes from OceanTwin and not from the physics of Gazebo. Gazebo draws the water and the pictures of the cameras. Your node gets them on the topic `/NAME/camera`. With `gui:=false` no window opens, and the cameras still work.

For image processing there is a ready example. Start it in the folder `examples`:

```bash
ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=$PWD/find_buoys.yaml
python3 find_buoys.py
```

The node finds the buoys in the picture and prints how large its errors are. Put your own detector in the place of its function `find`.

## Steer with ArduPilot {#sec:ap}

ArduPilot has a version that runs on a computer (SITL). It can steer a boat or an ROV of this program as if it were real.

1. Get SITL for boats (`ardurover`) or ROVs (`ardusub`) from the ArduPilot project.
2. Let OceanTwin write the parameters:

```bash
oceantwin ardupilot examples/ardupilot_boat.yaml
```

```console
boat: wrote boat.parm. Start ArduPilot in that folder with
  ardurover --model JSON:127.0.0.1 --home 36.750000,-122.100000,0,0
  --defaults boat.parm -I0
and then: oceantwin run examples/ardupilot_boat.yaml
```

3. Do what it says, in two terminals. ArduPilot waits until the simulator runs.
4. Connect your ground station and send a mission, as to a real boat.

For your own scenario one line is enough:

```yaml
    controller: {code: "oceantwin_core.ardupilot:ArduPilot"}
```

We tested this with ArduPilot 4.7.3. The records are in `verification/ardupilot`.
