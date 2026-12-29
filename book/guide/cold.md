# Ice and cold

## Break the ice {#sec:icebreaker}

```bash
oceantwin view icebreaker
```

The icebreaker `nivalis` opens a channel in ice of 0.7 m, and a boat of 9 m follows it.

@@fig guide_ice w=62
The scenario `icebreaker`. The ship leaves a channel full of broken pieces behind it. The small chart shows the boat (blue), which follows in this channel.
@@

For ice in your own scenario give its corners and its thickness. A corner is written as `[north, east]`. Save this file as `ice.yaml`:

```yaml
name: ice
duration: 500
dt: 0.04
seed: 1
ocean:
  seabed_depth: 100
  ice:
    areas: [[[0, -300], [4000, -300], [4000, 300], [0, 300]]]
    thickness: 0.7
vehicles:
  - name: ship
    model: nivalis
    start: [-300, 0, 0]
    initial_speed: 6
    mission: {type: follow, speed: 8, points: [[3900, 0, 0]]}
```

The ship wants to go at 8 m/s. In the ice it reaches 4.9 m/s. Change the thickness to 1.2 m, and only 2.2 m/s are left. In ice of 2.2 m it stops.

Only `nivalis` can break ice. For all other ships and boats the edge of the ice is a wall. An AUV can dive below it: look at `oceantwin view under_the_ice`.

## A storm in cold air {#sec:spray-ice}

```bash
oceantwin view spray_ice
```

In a storm the bow throws water over the ship, and in cold air this water freezes. Two lines switch it on. The first stands below `ocean`, the second in the entry of the ship:

```yaml
  air_temperature: -8
```

```yaml
    icing: {hours: 6}
```

The second line means that the ship has been in this weather for six hours before the start. In `spray_ice` the yacht `artemis` of 56 m then carries 80 t of ice. Its metacentric height, which says how stable it is, falls from 1.33 m to 0.68 m. Without a cold `air_temperature` there is no ice of this kind.

@@note
The growth of the ice was measured on ships of 20 to 75 m. For other lengths the program gives a warning. {Book:ice} has the formulas and their limits.
@@
