# ROS 2, Gazebo and other programs

The core of the program runs with Python alone. For work with a real robot three connections to other programs exist: ROS 2 for nodes, Gazebo for camera pictures, and ArduPilot for the autopilot program of a real boat or robot.

## ROS 2 {#sec:ros-node}

\index{ROS 2}The packages are made for ROS 2 Jazzy on Ubuntu 24.04, and Gazebo Harmonic belongs to this version. The script `tools/install_ubuntu.sh` installs both, also inside WSL 2 on Windows. Build the packages in the workspace and start a scenario:

```bash
colcon build
source install/setup.bash
ros2 launch oceantwin_ros sim.launch.py scenario:=fleet
```

This starts the simulator as one node and RViz with a fitting view. `scenario` is the name of a ready scenario or the full path of your file. `rviz:=false` leaves RViz out, and `real_time_factor:=0.0` runs as fast as possible.

\index{topic}Each vehicle has its own topics that begin with its name. They exist only for the sensors that the vehicle has. Axes and units follow REP 103 ({sec:enu}): x is east, y is north and z is up.

@@table topics small long
The most important topics and services of a vehicle with the name `boat`.

| Name | Type | Content |
|:--|:--|:--|
| `/boat/odom` | Odometry | position and velocity as the vehicle knows them |
| `/boat/ground_truth/odom` | Odometry | the true position and velocity |
| `/boat/imu/data` | Imu | acceleration, turn rate, attitude |
| `/boat/gnss/fix` | NavSatFix | latitude and longitude |
| `/boat/pressure`, `/boat/dvl`, `/boat/altimeter` | FluidPressure, Dvl, Range | depth, speed over ground, height above ground |
| `/boat/usbl/pose`, `/boat/lbl` | PoseWithCovarianceStamped, AcousticRanges | position from the USBL, distances to the transponders |
| `/boat/ctd`, `/boat/adcp`, `/boat/wind` | Ctd, WaterProfile, Wind | water, current in layers, wind |
| `/boat/imu/mag`, `/boat/battery`, `/boat/sound_levels` | MagneticField, BatteryState, SoundLevels | compass field, battery, noise in the water |
| `/boat/sidescan/image`, `/boat/imaging_sonar/image` | Image | the pictures of the two sonars |
| `/rov/tether`, `/rov/tether/tension` | Path, Float64 | shape of the cable and its pull in N |
| `/rig/mooring/lines`, `/rig/mooring/tension` | Marker, Float64MultiArray | shape of the mooring lines of a platform and their tension in N |
| `/rov/gripper/width`, `/rov/gripper/load`, `/rov/gripper/holds` | Float64, Float64, String | opening of the jaws in m, their load in N, name of the object |
| `/rov/gripper/open`, `/rov/gripper/close` | service | move the jaws |
| `/oceantwin/objects` | MarkerArray | the loose objects, for RViz |
| `/boat/lidar/points`, `/boat/multibeam/points`, `/boat/sonar/points`, `/boat/radar/points` | PointCloud2 | hits of the rays |
| `/boat/ais` | AisReports | position, course and speed of other vessels |
| `/boat/camera`, `/boat/camera_info` | Image, CameraInfo | the picture, from Gazebo |
| `/boat/camera/true_boxes` | Detection2DArray | where the known things are in the picture |
| `/boat/status`, `/boat/twin` | MissionStatus, TwinState | progress of the mission, result of the digital twin |
| `/boat/cmd_vel` | Twist | command: speed forward and turn rate, for an ROV also to the side and up |
| `/boat/cmd_course` | Course | command: heading or course, speed, depth |
| `/boat/goal_pose`, `/boat/follow_path` | PoseStamped, Path | command: go to a point, follow a path |
| `/boat/cmd_actuators` | ActuatorCommand | command: thrusters and rudders without the autopilot |
| `/boat/hold`, `/boat/stop` | service | stay at the place, switch the actuators off |
| `/boat/set_actuator_fault` | service | damage or repair one actuator |
@@

A sensor of your own gets a topic with its name. When direct commands to the actuators stop for 1 s, the vehicle stops its actuators, as a careful real boat would do. With `cmd_vel` it is similar. After 1 s without a new message the autopilot takes over and holds the place.

@@in oceantwin_ros/oceantwin_ros/simulator.py: SimulatorNode; oceantwin_ros/oceantwin_ros/vehicle.py: VehicleInterface; oceantwin_ros/oceantwin_ros/convert.py: ned, point

## A node of your own {#sec:own-node}

\index{example!circle node}This node lets a boat sail circles around a point. It reads the position and sends a course.

```python
from math import atan2, hypot, pi

import rclpy
from oceantwin_msgs.msg import Course
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Circle(Node):
    def __init__(self):
        super().__init__('circle')
        self.east = self.declare_parameter('east', 40.0).value
        self.north = self.declare_parameter('north', 0.0).value
        self.radius = self.declare_parameter('radius', 25.0).value
        self.out = self.create_publisher(Course, '/boat/cmd_course', 10)
        self.create_subscription(Odometry, '/boat/odom', self.on_odom, 10)

    def on_odom(self, message):
        place = message.pose.pose.position          # x is east, y is north
        de, dn = place.x - self.east, place.y - self.north
        error = hypot(de, dn) - self.radius         # m, positive outside
        inward = max(-1.2, min(1.2, error / 10.0))  # rad
        course = Course(header=message.header, speed=1.2, over_ground=True)
        course.direction = atan2(de, dn) + pi / 2 + inward
        self.out.publish(course)


rclpy.init()
rclpy.spin(Circle())
```

Start the simulator with the scenario `circle.yaml` (folder `book/examples`) and the node in a second terminal. The course is the direction across the line from the centre to the boat, and the boat turns inward when it is too far outside.

@@example
We ran the node with ROS 2 Jazzy. In waves of 0.3 m and a current of 0.2 m/s the Otter was between 26.1 m and 26.6 m from the point during the last 30 s. The wanted radius is 25 m. The error stays, because the rule has no integral part.
@@

The same node can run on a real boat when its driver has the same two topics. Compare `/boat/odom` with `/boat/ground_truth/odom` to see how good the navigation is. On a real boat the second topic does not exist.

## Pictures in Gazebo {#sec:gazebo}

\index{Gazebo}Gazebo draws the sea, the vehicles and the pictures of the cameras. The motion comes from this program and not from the physics of Gazebo.

```bash
ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=narrow_channel
ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=my.yaml gui:=false
```

The second form opens no window and makes only the pictures of the cameras. The launch file writes the world with `write_world`, starts Gazebo, connects the topics and starts the simulator. Two plug-ins do the work inside Gazebo. The first moves the vehicles to the poses that the simulator sends. The simulator runs 0.06 s ahead, and the plug-in interpolates, so each vehicle is at its right place when a picture is taken. When the computer is slow, the time in Gazebo waits for the simulator. The second plug-in draws the water. It has the same wave components as the simulator, so a camera sees the same wave that lifts the boat.

\index{start time}\index{cache}The first start of a scene is the slowest one, because the program must compute how the waves change near the coast, the sky, the light under water and the surface of the ground. It keeps these results in the folder `~/.cache/oceantwin` and takes them again when the input and the code are the same. When the folder is larger than 2 GB, the program deletes the oldest results. You can delete the whole folder at any time. The environment variable `OCEANTWIN_CACHE` names another folder, or `off` to keep nothing. On the laptop of the project, with a graphics card RTX 5060 and WSL 2, a scene needs about half a minute until the first picture of a camera.

The bridge, the port with its cranes and containers, the trucks and the tanks in {fig:photo_bay} come from a few lines under `world`. The beach and the island in {fig:photo_island} come from the entries `coast` and `islands`. Floating platforms and wind turbines ({ch:offshore}) move and turn in Gazebo too, but a chain is a plain tube there, without links. The three real places in Gazebo are in {ch:places}.

@@fig photo_bay
The harbour of `harbor_passage` in Gazebo.
@@

@@fig photo_island
An invented island in front of a beach, in Gazebo.
@@

@@in oceantwin_gazebo/launch/gazebo.launch.py; gazebo.py: write_world; cache.py: kept, LIMIT; oceantwin_gazebo/src/poses.cpp: Poses; oceantwin_gazebo/src/sea.cpp

## Image processing {#sec:image-processing}

\index{image processing}\index{detector}\index{example!find buoys}The folder `examples` of the program has a complete case with the scenario `find_buoys.yaml` and the node `find_buoys.py`. An Otter follows a marked channel. The node takes each picture, looks for red and green areas, joins the parts of one buoy and draws a box around it. From the height of the box it computes the distance: a buoy of 4.35 m that is $h$ pixels high is at the distance $f \cdot 4.35/h$, where $f$ is the focal length in pixels ({eq:pinhole}).

```bash
ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=find_buoys.yaml
python3 find_buoys.py
python3 find_buoys.py --ros-args -p save:=pictures
```

The program knows where the buoys are, so the node can compare. Every five seconds it prints how many buoys it found and how large the errors of direction and distance are. The third command saves pictures with labels in the format of YOLO. With them you can train a neural network without drawing boxes by hand. To test your own detector, put it in the place of the function `find`.

A few settings make such a test harder and closer to the real world: a lower sun (`view`), more waves, less `visibility` below the water, and `noise` of the camera ({tab:camera-entries}).

## The viewer {#sec:viewer}

\index{viewer}For a quick look you need neither ROS nor Gazebo. `oceantwin view` makes one HTML file that runs in every modern browser. It draws the same waves, the ground, the structures and the vehicles with WebGL. It also shows the tracks, the instruments and a chart, and you can move in time. The viewer is a good way to show a result to somebody who has nothing installed. Its colours below the water follow the same laws as in {sec:light}, but the net of light on the ground is a simple pattern.

With `tools/capture.py` you can make pictures and videos of a replay without opening a window. The pictures of the viewer in this book were made this way. {fig:photo_maui} is the scene of {fig:gazebo_maui} in the viewer.

@@fig photo_maui
The start of the scenario `maui` in the viewer of the program.
@@

@@in view.py: replay_of, page; viewer/viewer.js; tools/capture.py

## ArduPilot {#sec:ardupilot}

\index{ArduPilot}\index{software in the loop}Many real boats and robots are steered by ArduPilot. Its developers offer a version that runs on a computer. This version can steer a vehicle of our program. ArduPilot computes the signals for the motors, our program computes the motion and sends it back.

One line in the scenario makes the connection:

```yaml
vehicles:
  - name: boat
    model: otter
    controller: {code: "oceantwin_core.ardupilot:ArduPilot"}
```

The next command writes a file with the parameters that fit the vehicle and prints how to start ArduPilot:

```bash
oceantwin ardupilot ardupilot_boat.yaml
oceantwin run ardupilot_boat.yaml
```

For the Otter the file says that the vehicle is a boat, that output 1 drives the port propeller and output 3 the starboard propeller, and that pulses run from 1100 to 1900 µs with 1500 µs for stop. The printed command starts `ardurover` with the connection `JSON:127.0.0.1`. Then choose a mode in your ground station and send a mission as to a real boat.

\index{lockstep}The two programs work in lockstep. ArduPilot sends the pulses of its outputs to the UDP port 9002, our program answers with time, turn rate, acceleration, position, attitude and velocity, and then it waits for the next pulses. So a slow computer changes the duration of the test and not its result. The connection works for ROVs with eight thrusters, boats with two propellers, ships with a rudder and boats with drives that turn. It was written from the public description of the interface [@ardupilot] and tested with the real programs, version 4.7.3. The program `examples/ardupilot_drive.py` plays the pilot.

@@table ardupilot small
Two runs with ArduPilot 4.7.3. The distances come from the true track in our program and not from what ArduPilot believes.

| Vehicle | Task | Result |
|:--|:--|:--|
| Otter with ArduRover, waves of 0.4 m, wind 6 m/s, current 0.2 m/s | pass three points | true distance to each point less than 3 m |
| BlueROV2 Heavy with ArduSub | go down to 4.1 m, then hold without the sticks for 8 s and for 10 s | speed down 0.49 m/s, as ArduSub wants; then the depth changes by less than 0.15 m and 0.05 m, the heading by less than 8° |
@@

The numbers change a little from run to run. The folder `verification/ardupilot` has the complete record of the last two runs: the scenario, the parameters, the commands, the tracks and a picture. The script `tools/check_ardupilot.py` makes it again. It needs about five minutes and a quiet computer, because the pilot sends its commands by the clock on the wall.

One hint for ArduSub: send the positions of the sticks all the time, also when they are in the middle. When they stop, ArduSub thinks that the pilot is gone.

The simulated barometers of ArduPilot have a noise of 0.2 m. An ROV that holds its depth with such a sensor moves up and down by about 0.3 m. The parameter file of our program sets the noise to 0.01 m, close to that of our pressure sensor ({sec:nav-sensors}).

@@in ardupilot.py: ArduPilot, parameters, explain
