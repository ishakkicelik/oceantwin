# Platforms and wind turbines

The program has four floating platforms with their mooring lines. Two carry a wind turbine of 5 MW, and two are for oil and gas. You can look at them, send your robots there, change their lines, and build your own.

## Two inspections that are ready {#sec:inspections}

```bash
oceantwin view turbine_inspection
```

A boat goes once around a floating wind turbine and scans it with a lidar.

@@fig guide_turbine w=80
The scenario `turbine_inspection`. The bright dots are the points that the lidar has hit. The small chart shows the turbine from above with its three chains.
@@

In the second scenario a working robot follows two chains of a drilling platform with its sonar. The anchor of one chain has slipped, and the robot must find out which one. This time look at the numbers:

```bash
oceantwin run mooring_inspection
```

```console
  inspected_lines
    line                       1
    ...
    tension_kN                 474.804
    tension_in_drawing_kN      789.617
    true_tension_kN            472.586
    ...
    slack                      True
    slip_of_anchor_m           11.846
```

The drawing of the platform says that chain 1 has a tension of 790 kN. The robot finds 475 kN and calls the chain slack. The true value is 473 kN, and only the simulator knows it. In the file the anchor has slipped by 12 m.

To use these missions with your own vehicles, write one of these lines:

@@table inspect-lines small first
The two inspections. `of` is the name of the platform in the same file.

| Vehicle | Write |
|:--|:--|
| ROV | `sensors: {sonar: {}}` and `mission: {type: inspect, of: rig, lines: [1, 2]}` |
| boat | `sensors: {lidar: {}}` and `mission: {type: inspect, of: turbine, distance: 60}` |
@@

The usual lidar looks to the side and does not see the blades. Copy the entry `lidar` from `turbine_inspection.yaml` if you need them.

## A turbine in your own sea {#sec:own-turbine}

Save this file as `wind.yaml`:

```yaml
name: floating_wind
duration: 600
dt: 0.05
seed: 1
ocean:
  seabed_depth: 200
  waves: {hs: 2, tp: 8, direction_from: 230}
  wind: {speed: 10, direction_from: 230}
vehicles:
  - name: turbine
    model: oc4_semi
```

A platform needs no mission. Its lines hold it. They were made for one depth of water, so `seabed_depth` must fit:

@@table platform-depths small first
The platforms and their depth of water.

| Model | What it is | Depth |
|:--|:--|--:|
| `oc3_hywind` | wind turbine on one deep cylinder | 320 m |
| `oc4_semi` | wind turbine on a float with three large columns | 200 m |
| `issc_tlp` | platform for oil and gas on eight steel tubes | 450 m |
| `drilling_semi` | drilling platform with eight chains | 150 m |
@@

Type `oceantwin run wind.yaml --save wind`. The program says that the wind pushes the turbine 9.9 m away on average, that it leans by 2.9°, and that it makes 5.0 MW. The file `turbine.csv` in the folder `wind` has the motion and the tension of every line. The speed of the wind is that at 10 m above the water. At the hub, 90 m above the water, it is stronger.

You can also draw it. In the editor scroll down to *Floating platforms*, click a name and then the chart. Thin lines on the chart show the chains. On the right you change their number, their direction and their length.

## Break a chain {#sec:break-chain}

Add one line below `model: oc4_semi`, with four spaces before it:

```yaml
    mooring: {breaks: [{line: 1, at: 200}]}
```

After 200 s the chain that carries most of the load breaks. The turbine drifts away, and at the end it is 478 m from its place. The two other chains still hold.

## Your own platform {#sec:own-platform}

Copy `my_platform.yaml` from the folder `book/examples`. It has four columns, a deck and four chains, and it is made for 100 m of water. One command shows how it behaves in a wind of 18 m/s and a current of 0.6 m/s:

```bash
oceantwin platform my_platform.yaml --wind 18 --current 0.6
```

Now change `lines: 4` to `lines: 8` and `first: 45` to `first: 22.5`, and type it again:

@@table four-or-eight small first
The same platform with four and with eight chains.

| | 4 chains | 8 chains |
|:--|--:|--:|
| Distance from its place | 3.3 m | 1.7 m |
| Largest tension | 733 kN | 683 kN |
| Times below the strength of the chain | 11.2 | 12.0 |
| Time of one swing back and forth | 81 s | 57 s |
@@

In the same way you change the columns, the weights or the thickness of the chain. To use the platform in a scenario, write `model: my_platform.yaml`. If you have your lines in a file of MoorDyn, write `mooring: {file: my_lines.dat}`.

@@note
This is for a first design and for testing robots and boats. It does not replace the calculations that a class society asks for. {Book:offshore} has the formulas, and it shows where the results differ from measurements.
@@
