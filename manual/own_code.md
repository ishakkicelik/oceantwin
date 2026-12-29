[Manual](README.md) · [OceanTwin](../README.md)

# Test your own code

You can put your own part in place of ours. Begin in Python, it is the fastest way. A ROS 2 node is the closest to the real vehicle.

## A controller in Python

Write a class with `update(state, dt, measurements)` that returns one number for each actuator, and name it in the scenario. It replaces the built-in autopilot.

```yaml
vehicles:
  - name: boat
    model: otter
    controller: {code: heading_control.py:HeadingControl, heading: 45}
    sensors:
      thermometer: {code: thermometer.py:Thermometer, rate: 2}
```

## A sensor in Python

Write a class with `measure(sim, rng, others)` that returns a dictionary. It gets a rate, a delay and dropouts like the built-in sensors, and in ROS 2 it has its own topic, here `/boat/thermometer`. The built-in sensors can be changed or switched off in the same place, for example `dvl: {noise: 0.01}` or `gnss: false`.

## A method to avoid collisions

Write a class with `update(t, position, velocity, path, speed, others)` that returns `None` to stay on the route, or a course and a speed. Then let it meet 1 to 3 ships in the 22 encounters of Imazu:

```bash
oceantwin benchmark imazu --model survey_boat --avoid own_avoidance.py:TurnToStarboard --plot tracks.png
```

It prints the closest distance and the broken rules for each encounter. Without `--avoid` it uses the method of OceanTwin, so you have something to compare with. The class of this example is in [examples](../examples/own_avoidance.py).

![Tracks of the survey boat in the 22 encounters](../media/imazu_survey_boat.png)

The picture shows the method of OceanTwin in blue. The number is the closest distance. The boat wanted to keep 36 m, that is 30 m or 8 lengths, whichever is more, and half the length of the other boat.

## A planner

Write a class like the one in [examples/own_planner.py](../examples/own_planner.py), which gets the chart and the other vehicles and returns a course and a speed. Then send it through 20 random fields of piles, each with a second boat that crosses its route:

```bash
oceantwin benchmark fields --model survey_boat --planner own_planner.py:Whiskers
```

Without `--planner` it uses the one of OceanTwin.

## A policy that learns

`learning.py` has environments for reinforcement learning with the interface of [Gymnasium](https://gymnasium.farama.org) (`pip install gymnasium`): go to a point, stay at a point, or a task of your own in any scenario.

```python
import gymnasium, oceantwin_core.learning
env = gymnasium.make('oceantwin/Reach-v0', model='otter')   # or bluerov2_heavy, remus100, ...
```

With PPO from Stable-Baselines3 an Otter needed 53 000 steps, a few minutes on our laptop, until it reached the point in 40 of 40 seas that it had never met. With random commands it reached one. The result can get worse for a while when the training goes on, so test it from time to time. [examples/learn_to_reach.py](../examples/learn_to_reach.py) does the training and writes a film for the browser.

## A ROS 2 node

Start `ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=my_test.yaml` and connect your node to the topics of the vehicle, as on the real one. Read `/boat/odom`, `/boat/imu/data`, `/boat/gnss/fix`, `/boat/camera` and so on, and write `/boat/cmd_vel`, `/boat/cmd_course`, `/boat/follow_path` or, without the autopilot, `/boat/cmd_actuators`. `/boat/ground_truth/odom` tells how good your navigation is. Send `cmd_vel` and `cmd_actuators` again and again, as a joystick does: after 1 s without a new message the vehicle holds its place or stops its motors.

`oceantwin benchmark my_test.yaml --seeds 20` repeats a Python test in 20 different seas and prints the distance to the route in the `mission` of the vehicle. The same seed gives the same sea, so two controllers can be compared fairly. A complete example is in [examples](../examples/own_code.yaml). A scenario with `code` runs that code, so read it first when it comes from somebody else.
