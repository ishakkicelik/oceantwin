# Your own code

A sensor, a controller or a rule for keeping clear can be a class in a Python file of yours. The scenario names the file and the class. The program loads it and calls it at the right times. You do not change any file of the program.

## How it is connected {#sec:code-entry}

\index{code (entry)}The entry `code` has the form `file.py:Class`. The path counts from the folder of the scenario file. The form `package.module:Class` works for an installed package. All other entries beside `code` go to the class as arguments with the same name.

@@table code-places small
Where your own code can stand.

| Entry of a vehicle | Function of your class | It returns |
|:--|:--|:--|
| `sensors: {name: {code: ...}}` | `measure(sim, rng, others)` | a dictionary with numbers, or `None` for no measurement |
| `controller: {code: ...}` | `update(state, dt, measurements)` | one number for each actuator |
| `avoid: {code: ...}` | `update(t, position, velocity, path, speed, others, world)` | `None`, or a course and a speed |
@@

A scenario with such an entry runs the code in the file. Read the file first if somebody else wrote it.

@@in own.py: load, resolve

## A sensor {#sec:own-sensor}

\index{sensor!own}\index{example!dye sensor}This sensor measures a dye that leaves a pipe and drifts away with the current. The formula of the plume is invented for the example.

```python
from math import exp


class DyeSensor:
    def __init__(self, source=(60.0, -40.0), strength=100.0, noise=0.5):
        self.north, self.east = source
        self.strength, self.noise = strength, noise

    def measure(self, sim, rng, others):
        away = sim.position[1] - self.east       # m, the current runs east
        value = 0.0
        if away > 0.0:
            width = 4.0 + 0.12 * away            # m, the plume grows
            across = sim.position[0] - self.north
            value = self.strength * 4.0 / width \
                * exp(-0.5 * (across / width) ** 2)
        return {'dye': value + self.noise * rng.standard_normal()}
```

`sim` is the simulator of the vehicle. It has the true `position` in north, east and down, the attitude `R`, the velocities `nu`, the time `t` and the `ocean`. So your sensor can ask for the depth below it with `sim.ocean.depth_at(n, e)` or for the wind with `sim.ocean.wind.at(n, e)`. `rng` makes random numbers. Use it and not one of your own, then the same seed gives the same measurements.

An Otter carries the sensor through the area on parallel lanes ({fig:own_dye}):

```yaml
vehicles:
  - name: boat
    model: otter
    start: [20, -60, 0]
    sensors:
      dye: {code: my_code.py:DyeSensor, rate: 2, source: [60, -40]}
    mission: {type: survey, corner: [20, -30], length: 80, width: 120,
              spacing: 20, depth: 0, speed: 1.5}
```

The entries `rate`, `latency` and `dropout` work as for the ready sensors, and so do the faults of {sec:sensor-faults}. After a run the measurements are in `result.own['boat', 'dye']`. Each one also has its `time`.

@@in sensors.py: Sensors; scenario.py: run_scenario

@@fig own_dye
The measurements of the sensor along the way of the boat. Grey: less than 2. The largest value is 77 in the first lane, 10 m behind the pipe.
@@

## A controller {#sec:own-controller}

\index{controller!own}\index{example!heading controller}A controller replaces the autopilot. It gets the `state` 20 times per second and returns one number for each actuator. `state` has the `position`, the attitude `R` and the velocities `nu`. With `navigation: sensors` they come from the navigation filter, otherwise they are the true ones. `measurements` has the last value of each sensor, also of your own.

The names and units of the actuators differ between vehicles. `load_vehicle('otter').command_names` prints them: `port_rad_s` and `starboard_rad_s` for the Otter, `bow_rpm`, `stern_rpm` and `stern_angle_rad` for the survey boat, and eight forces in N for the BlueROV2. When your controller returns too few numbers or a number that is not finite, the program stops and says which vehicle and which names it expects.

Two more names are read when they exist. `period` is the time between two calls in seconds. `attach(sim)` is called once at the start and gives you the simulator. Use it for tests with the truth, and leave it out when the controller shall later run on a real boat.

The next class keeps the heading of an Otter with its two propellers. For the error $e$ of the heading and the turn rate $r$ the command is $u = k_p e - k_d r + k_i\int e\,dt$.

```python
from math import atan2, pi, radians


class HeadingPI:
    period = 0.05                          # s between two calls

    def __init__(self, vehicle, heading=0.0, speed=60.0,
                 kp=60.0, kd=80.0, ki=8.0):
        self.heading, self.speed = radians(heading), speed
        self.kp, self.kd, self.ki, self.total = kp, kd, ki, 0.0

    def update(self, state, dt, measurements):
        yaw = atan2(state.R[1, 0], state.R[0, 0])
        error = (self.heading - yaw + pi) % (2.0 * pi) - pi
        turn = self.kp * error - self.kd * state.nu[5] \
            + self.ki * self.total
        if abs(turn) < 40.0:               # not at the limit
            self.total += error * dt
        turn = min(max(turn, -40.0), 40.0)
        return [self.speed + turn, self.speed - turn]   # rad/s
```

In the scenario one line is new:

```yaml
    controller: {code: my_code.py:HeadingPI, heading: 45}
```

\index{integral part}The folder `examples` of the program has a simpler controller without the last part of the sum. {fig:own_heading} compares the two. Wind and waves push the bow of the Otter to one side. Without the integral the controller needs an error to push back, and the heading stays at 43.1° instead of 45°. With the integral the mean is 44.9°.

@@fig own_heading
Heading of the Otter with two controllers in the same sea. The wanted heading is 45°.
@@

@@in agent.py: Agent.step; autopilot.py: State

## A rule for keeping clear {#sec:own-avoid}

\index{collision avoidance!own}A class for `avoid` works together with the autopilot. As long as it returns `None`, the vehicle follows its route. When it returns a course and a speed, the autopilot steers this course. The simplest rule turns 40° to starboard while another ship is close and comes closer:

```python
from math import atan2, hypot, radians


class TurnToStarboard:
    def __init__(self, vehicle, distance=None):
        self.distance = distance or 40.0 * vehicle.size[0]

    def update(self, t, position, velocity, path, speed, others,
               world=None):
        for place, v, length in others.values():
            dn, de = place[0] - position[0], place[1] - position[1]
            closing = dn * (v[0] - velocity[0]) \
                + de * (v[1] - velocity[1]) < 0.0
            if closing and hypot(dn, de) < self.distance:
                n, e = path[1] - path[0]
                return atan2(e, n) + radians(40), speed
        return None
```

Then let it meet other ships in the encounters of {sec:colregs}:

```bash
oceantwin benchmark imazu --model survey_boat \
  --avoid own_avoidance.py:TurnToStarboard
```

@@table own-avoid small
Six encounters of Imazu with the survey boat: the simple rule above and the method of the program. Computed with `encounters.run_all`.

| Encounter | Simple rule: closest distance | Rules broken | Method of the program: closest distance | Rules broken |
|:--|--:|:--|--:|:--|
| 1, head-on | 53 m | none | 41 m | none |
| 2, crossing from starboard | 54 m | none | 42 m | none |
| 3, overtaking | 80 m | none | 40 m | none |
| 4, crossing from port | 35 m | rule 17 | 43 m | none |
| 7, two ships | 66 m | none | 37 m | none |
| 16, three ships | 93 m | none | 37 m | none |
@@

The simple rule keeps more distance, but it turns in encounter 4, where the boat has the right of way and must keep its course. The table of the program shows this as a broken rule 17. In these six cases the boat sails between 63 m and 118 m farther than on the straight route.

@@in encounters.py: run_all; colregs.py: judge

## A vehicle that learns {#sec:learning}

\index{reinforcement learning}\index{Gymnasium}\index{learning}A program can also find out by trying what the actuators have to do. This is reinforcement learning. It needs very many tries, and a simulator is a cheap place for them. The file `learning.py` has the interface of Gymnasium [@towers2024], which most libraries for reinforcement learning understand:

```python
import gymnasium
import oceantwin_core.learning        # tells Gymnasium the names

env = gymnasium.make('oceantwin/Reach-v0', model='otter')
observation, info = env.reset(seed=1)
for _ in range(600):
    action = env.action_space.sample()                 # your method
    observation, reward, terminated, truncated, info = \
        env.step(action)
    if terminated or truncated:
        observation, info = env.reset()
```

Gymnasium is a package of its own: `pip install gymnasium`. There are two tasks. In `Reach` the vehicle goes to a point at a random place, 10 m to 40 m away. A vehicle that turns wide gets a longer way and more time, for example 55 m to 109 m and 195 s for the REMUS 100. In `Hold` it stays at a point while current, wind and waves push. An action is one number between -1 and 1 for each actuator, ten times per second. With `action='velocity'` it is a speed and a turn rate, and the autopilot does the rest. Each episode has a new sea, and the same seed gives the same sea again.

The observation has the way to the goal, the velocities, the direction of the vertical and the last action. With `rays=16` it also has 16 distances to walls, shallow water and other vehicles. In `Reach` the reward of a step is

$$ {#eq:reward}
r = \frac{d_{k-1} - d_k}{U\,\Delta t} - 0.05\,\overline{a^2}
$$

$d$ is the distance to the goal, $U$ the usual speed of the vehicle, $\Delta t$ the time of a step and $a$ the action. The goal gives 20 more. A hit or a capsized boat costs 20 and ends the episode.

@@example
**Does it learn?** The file `learn_to_reach.py` in the folder `examples` uses the method PPO [@schulman2017] from Stable-Baselines3 [@raffin2021]. After some training the vehicle makes 40 trips in seas that it has never met. {tab:learning} shows our results. They are from one training for each vehicle, with one seed, so another training can need more or fewer steps. At the end the example writes a film of a trip for the browser.

More training is not always better. The Otter reached the goal in all 40 trips after 53 248 steps and in every later test. But the mean time of a trip was 14 s, 10 s, 14 s and 11 s in the four tests, so it did not get better all the time. Test it from time to time and keep the best state.

The Otter and the ROV learn the task completely, the REMUS 100 does not. It needs more than 20 m of radius for a turn and has to pass a point at another depth within 5 m, and when it misses the point the way back is long. The last 100 000 steps of its training did not help: it reached the point in 26 trips before them and in 24 after them.
@@

@@table learning small
Trips that reached the goal in time, out of 40. The time is 60 s, and 195 s for the REMUS 100.

| Vehicle | Actuators | Random actions | Steps of training | After training | Mean time of a trip (s) |
|:--|--:|--:|--:|--:|--:|
| Otter | 2 | 1 | 53 248 | 40 | 14 |
| BlueROV2 Heavy | 8 | 0 | 204 800 | 40 | 16 |
| BlueROV2 Heavy, longer | 8 | 0 | 409 600 | 40 | 10 |
| REMUS 100 | 3 | 0 | 409 600 | 24 | 41 |
@@

For your own task write a class from `OceanEnv` with the functions `observe`, `reward` and `finished`, and change the scenario in `setup`, for example the wind. Every scenario of this book can be used. The other vehicles in it keep their autopilots. What a vehicle learns here is good for this model of the vehicle. It also finds the weak places of the model. The BlueROV2 of {tab:learning} learns to drive at more than 2 m/s, because the drag of @wu2018 allows it, but the maker gives 1.5 m/s for the real robot, see {sec:bluerov2}. Before you let it steer a real vehicle, test it with other coefficients, for example with `bluerov2_heavy_benzon`, with `navigation: sensors`, and with a person who can stop it.

@@in learning.py: OceanEnv, Reach, Hold, command_range

## Compare fairly {#sec:benchmark}

\index{benchmark}\index{seed}One run in one sea says little. Repeat it with several seeds:

```bash
oceantwin benchmark my_code.yaml --seeds 20
```

The program runs the scenario in 20 different seas, several at a time, and prints for each vehicle the mean distance from the path, the largest distance, the mean navigation error and how many runs reached the end. Two controllers with the same seeds meet the same waves and the same gusts, so the difference comes from the controllers. In Python the function `run_many` does the same, and `run_scenario` gives you the complete history for your own numbers.

@@in cli.py: benchmark; scenario.py: run_many
