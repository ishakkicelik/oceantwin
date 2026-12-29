# Test a swarm

## Four boats share an area {#sec:four}

Below `swarms` you describe a whole group with one entry:

```yaml
name: four_boats
duration: 260
dt: 0.04
seed: 1
ocean:
  seabed_depth: 15
  waves: {hs: 0.4, tp: 4, direction_from: 250}
swarms:
  - name: boat
    model: survey_boat
    count: 4
    start: [-15, 45, 0]
    formation: {shape: line, spacing: 14}
    behavior: coverage
    link: {type: radio}
    mission: {type: survey, corner: [0, 0], length: 120, width: 90,
              spacing: 15, depth: 0, speed: 2.2}
    failures: [{member: 1, time: 40}]
```

The program divides the area into lanes and gives them to the boats. After 40 s one boat stops. The others notice that it is silent, and they share its lanes. (`member` counts from 0, so 1 is `boat_02`.)

```bash
oceantwin view four_boats.yaml
```

@@fig guide_swarm w=62
The tracks of the four boats at the end. `boat 02` stopped in its first lane. `boat 01` finished its own lane, took over this one and went around `boat 02`.
@@

@@table behaviors small first
What a group can do: the entry `behavior`.

| Name | The group |
|:--|:--|
| `formation` | keeps a shape and follows a path |
| `coverage` | searches an area together and fills the gaps when a member fails |
| `flock` | moves like a school of fish, without fixed places |
@@

`dt: 0.04` makes the time step twice as long as usual. This halves the waiting time.

## How they talk {#sec:talk}

With `link: {type: radio}` or `link: {type: acoustic}` the members know about each other only what comes through this link. Each one has its turn to send. A message can be lost, and under water it needs time, because sound travels 1500 m in a second. In a group of 24 AUVs each one is heard only every 24 s. Without the entry `link` everybody knows everything at once, which no real group can do.

## A hard test {#sec:hard}

```bash
oceantwin benchmark swarm --runs 8
```

This makes eight random cases with 12 boats and 24 AUVs each: other waves, wind, current and failures. For each case the program prints the smallest gap between two hulls, the share of the area that was searched and the share of the messages that arrived. One case takes about five minutes on our laptop, so begin with `--runs 1`. {Book:swarms} describes the rules of the members.
