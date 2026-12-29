# Connect your own code

You have written a controller and want to know how it works in waves. You do not have to change the program for this.

## The controller {#sec:controller}

Save this as `heading_control.py` beside your scenario. It keeps the heading of the Otter with its two propellers:

```python
from math import atan2, pi, radians


class HeadingControl:
    def __init__(self, vehicle, heading=0.0, speed=60.0, kp=60.0, kd=80.0):
        self.heading, self.speed = radians(heading), speed
        self.kp, self.kd = kp, kd

    def update(self, state, dt, measurements):
        yaw = atan2(state.R[1, 0], state.R[0, 0])
        error = (self.heading - yaw + pi) % (2.0 * pi) - pi
        turn = self.kp * error - self.kd * state.nu[5]
        turn = min(max(turn, -40.0), 40.0)
        return [self.speed + turn, self.speed - turn]   # rad/s
```

The program calls `update` 20 times per second. `state` has the `position`, the rotation matrix `R` and the velocities `nu` (forward, right, down, and three turn rates). `measurements` has the last value of every sensor. Return one number for each actuator. For the Otter these are the speeds of the port and the starboard propeller.

## The scenario {#sec:code-scenario}

In `steer.yaml` one line connects the two, the line with `controller`:

```yaml
vehicles:
  - name: boat
    model: otter
    controller: {code: heading_control.py:HeadingControl, heading: 45}
```

Before the colon stands the file, after it the class. Everything else in the braces goes to `__init__`. So `heading: 45` sets the wanted heading, and you can try `kp: 90` without touching the code.

```bash
oceantwin view steer.yaml
```

@@fig guide_steer
Heading of the Otter with this controller. After 20 s its mean is 43.5° and not the wanted 45°, because wind and waves push the bow and the controller has no integral part.
@@

This is a good example of what such a test shows. On calm water the same controller reaches 45°.

## Is it better than before? {#sec:better}

One run says little. Take 20 seas and compare the tables of the old and the new version. Both meet the same waves:

```bash
oceantwin benchmark steer.yaml --seeds 20
```

A sensor or a rule for keeping clear of ships works in the same way, with `code` in the entry `sensors` or `avoid`. {Book:owncode} has a complete example of each.

If your code is a ROS 2 node, go to {sec:ros}. If it runs on ArduPilot, go to {sec:ap}.

@@note
A scenario with `code` runs the Python file that it names. Read it first when you got it from somebody else.
@@
