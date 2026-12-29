[Manual](README.md) · [OceanTwin](../README.md)

# Platforms and moorings

![The four floating platforms](../media/platforms.jpg)

A platform is one YAML file with its columns, its weights and its lines. `oceantwin platform` shows the draft, the stability, the natural periods and the tension of every line:

```bash
oceantwin platform oc4_semi --wind 11.4 --current 0.5
oceantwin platform my_platform.yaml --wind 18 --current 0.6 --response   # an example is in book/examples
```

The waves act on the columns with Morison's equation, and round columns get the correction of MacCamy and Fuchs. Lines are elastic catenaries, or rows of masses with the method of MoorDyn. The rotor is computed from its blades with blade element momentum theory, as in OpenFAST. We wrote the code ourselves and took the methods from the papers.

![The wind turbine of 5 MW in steady wind. The dots are the values in the report of NREL (2009).](../media/figures/offshore_turbine.png)

*The wind turbine of 5 MW in steady wind. The dots are the values in the report of NREL (2009).*

Two missions show what it is good for. In `mooring_inspection` a working robot follows two chains with its sonar and finds the one whose anchor has slipped, from the shape of the chain alone. In `turbine_inspection` a survey boat goes around a wind turbine and scans it with a lidar.

| | |
|---|---|
| [![The robot beside a chain](../media/mooring_inspection.jpg)](../media/mooring_inspection.mp4) | [![The boat in front of the turbine](../media/turbine_inspection.jpg)](../media/turbine_inspection.mp4) |

**This is for a first design and for testing robots and boats. It does not replace the calculations that a class society asks for.** In regular waves the heave of the drilling platform has the shape of a tank test of 1971, but its peak is 11 % lower, and the surge in waves shorter than 18 s is too large. The [book](../book/OceanTwin_Book.pdf) shows the comparison and says what is missing.
