# Platforms and their moorings {#ch:offshore}

\index{platform}\index{offshore structures}Far from the coast stand the largest machines of the sea: platforms that drill for oil and turbines that take power from the wind. In deep water they float, and only their lines keep them in place. Robots and boats without crew do more and more of the inspection there. So the program has such platforms, with their columns, their lines and their turbine. They are vehicles like all others: they have a file, they move in the same waves, and the sensors of the other vehicles see them.

This chapter tells how they are computed and how far the results agree with published ones. It then shows how to build your own platform, and two inspections from start to end.

@@fig photo_platforms w=100
The four platforms in the viewer of the program. Top: the wind turbines `oc3_hywind` and `oc4_semi`. Bottom: the tension-leg platform `issc_tlp` and the drilling platform `drilling_semi`. The decks of the lower two are drawn freely and only the sensors use them.
@@

## Four platforms {#sec:platform-list}

\index{spar}\index{semi-submersible}\index{tension-leg platform}A platform must not dance in the waves, and there are three ways to reach this. A **spar** is a deep and heavy cylinder. Its weight is so low that it stands upright like a fishing float. A **semi-submersible** carries its deck on columns that stand far apart. Most of its body is deep below the waves, and only the thin columns pass through the surface. A **tension-leg platform** has more buoyancy than weight. Vertical steel tubes pull it down, and they are so stiff that it can hardly move up and down.

@@table platform-list small first
The platforms of the program. The periods are those of the program for free motions in surge, heave and pitch.

| File | Kind | Draft (m) | Displaced water (t) | Water (m) | Lines | Periods (s) | Data from |
|:--|:--|--:|--:|--:|:--|:--|:--|
| `oc3_hywind` | spar with turbine of 5 MW | 120 | 8230 | 320 | 3 lines | 124, 30, 30 | @jonkman2010 |
| `oc4_semi` | semi-submersible with turbine of 5 MW | 20 | 14 270 | 200 | 3 chains | 114, 17, 26 | @robertson2014 |
| `issc_tlp` | tension-leg platform | 35 | 54 510 | 450 | 8 steel tubes | 105, 1.8, 1.8 | @xu2022, @yu2020 |
| `drilling_semi` | semi-submersible for drilling | 21.3 | 23 390 | 150 | 8 chains | 84, 20, 35 | @kim1971 |
@@

The first two are the platforms with which research groups all over the world compared their programs. The third was made for the same purpose and was never built. The drilling platform was tested as a model in a tank. Its report gives springs instead of chains, so we chose chains that are about as stiff. The depth of 150 m is our choice, too.

## A body made of columns {#sec:morison}

\index{Morison's equation}\index{strip theory}The file of a platform is a list of columns, pontoons and braces. The program cuts each of them into short pieces and computes the force of the water on every piece. For a piece that is thin compared with the length of the wave, the force across its axis is

$$ {#eq:morison}
dF = \Big[\rho A\,\dot u + C_a\,\rho A\,(\dot u-\dot v) + \tfrac12\,\rho\,C_d\,D\,|u-v|\,(u-v)\Big]\,ds
$$

Here $u$ is the velocity of the water in the waves and the current, $v$ is that of the piece, $A$ is the area of the section, $D$ is the diameter and $ds$ is the length of the piece. The first part is the pressure of the wave. The second is the added mass, and the third is the drag. This is Morison's equation for a body that moves. The open program @openfast offers the same method. The two numbers $C_a$ and $C_d$ come from the reports. Where a file has no numbers, the program takes $C_a=1$ and $C_d=0.7$ for round pieces, and for rectangular ones the added mass of the section from the theory of flow without vortices and $C_d=2$. The two drag numbers are assumed.

\index{MacCamy and Fuchs}A column of 12 m is not thin for a short wave. The wave is thrown back, and the force is smaller than {eq:morison} says. For a vertical cylinder @maccamy1954 found the exact answer. The program multiplies the wave force on round columns with the factor

$$ {#eq:maccamy}
\kappa = \frac{2}{\pi\,(ka)^2\,\big|H_1'(ka)\big|}
$$

and shifts its phase accordingly. $k$ is the wave number, $a$ is the radius, and $H_1'$ is the derivative of the Hankel function of order one.

The buoyancy is computed for the part of each piece that is under water at this moment. So a platform that leans gets its righting moment from the geometry, and no stiffness has to be entered. If the weights in the file do not add up to the displaced water, the entry `ballast` adds the missing weight at the place you give.

@@in floating.py: Member, Strips, Floater, short_wave_factor

## The lines {#sec:mooring-lines}

\index{mooring}\index{catenary}\index{anchor}A chain between a platform and its anchor hangs in a curve, and its lower part lies on the ground. When the wind pushes the platform away, the chain lifts from the ground and becomes straighter. This gives the force that brings the platform back.

@@fig offshore_lines
The lines of the spar. Left: the shape of the line ahead when the platform moves back. Right: the force of all three lines. The dashed line has the stiffness that @jonkman2010 printed for small offsets.
@@

For a line at rest the shape has an exact formula. $H$ is the horizontal and $V$ the vertical pull at the upper end, $w$ is the weight in water for each metre, $L$ is the length, and $E\!A$ says how much the line stretches. If a part of it lies on the ground, the horizontal and the vertical distance between its ends are

$$ {#eq:catenary}
\begin{aligned}
x &= L-\frac{V}{w}+\frac{H}{w}\,\operatorname{arsinh}\frac{V}{H}+\frac{H L}{E\!A}\\
z &= \frac{H}{w}\left(\sqrt{1+\frac{V^2}{H^2}}-1\right)+\frac{V^2}{2\,E\!A\,w}
\end{aligned}
$$

These are the equations of @jonkman2007 without the friction of the ground. The program knows $x$ and $z$ and searches $H$ and $V$. It does this for lines of several pieces as well, for example chain, rope and chain. This is the model `static`.

\index{lumped-mass model}The model `dynamic` also knows that a line has a mass and moves through water. It replaces the line by a row of points with springs between them. For each point

$$ {#eq:lumped}
\big(m+m_a\big)\,\ddot{\vect r}_i = \vect T_{i+1}-\vect T_i+\vect W_i+\vect D_i+\vect B_i
$$

with the tension $\vect T$ of the parts on both sides, the weight in water $\vect W$, the drag $\vect D$ and the push of the ground $\vect B$. This is the method of @hall2015, which is known from the open program MoorDyn. We wrote our own code for it. A chain is a very stiff spring, and a simple time step would have to be tiny. So the program solves all points of a line together for the end of the step, and steps of 0.05 s are enough in our tests.

The numbers of a line can be given directly, or by material and thickness: `chain`, `studlink_chain`, `wire`, `polyester`, `nylon` and `hmpe`. The mass, the stiffness and the strength then come from the formulas of the open program @moorpy. They are for a first design. For a real one take the sheet of the maker.

@@in mooring.py: excursion, at_rest, Chains.step, Mooring, material

## The wind turbine {#sec:turbine}

\index{wind turbine}\index{blade element momentum theory}Both wind turbines carry the 5-MW turbine of @jonkman2009. It was never built, but its report gives every number: the blades, the airfoils, the generator and the controller. The hub is at a height of about 90 m and the rotor has a diameter of 126 m.

The program cuts each blade into 17 elements. Each element is a small wing with the lift and the drag of its airfoil. It slows the wind down, and by how much follows from the balance of momentum. This is the blade element momentum theory, with the correction of @buhl2005 for a rotor that takes a lot from the wind, and solved in the way of @ning2014. The result is two tables, one for the power and one for the thrust:

$$ {#eq:turbine}
\begin{aligned}
P&=\tfrac12\,\rho_a\,\pi R^2\,U^3\,C_P(\lambda,\beta)\\
F&=\tfrac12\,\rho_a\,\pi R^2\,U^2\,C_T(\lambda,\beta)
\end{aligned}
\qquad\text{with}\quad \lambda=\frac{\Omega R}{U}
$$

$U$ is the wind at the hub relative to the hub, which moves with the platform. $R$ is the radius, $\Omega$ is the speed of the rotor, and $\beta$ is the pitch of the blades.

@@fig offshore_turbine
The turbine in steady wind. The dots are values of @jonkman2009: the force in the shaft was read from figure 9-1, and the pitch is from table 7-1.
@@

In weak wind the generator keeps $\lambda$ at its best value. From about 11.4 m/s on, the blades turn out of the wind so that the power stays at 5 MW. Therefore the thrust is largest just before this point: 706 kN at 11 m/s, but only 277 kN at 25 m/s. {fig:offshore_turbine} compares the turbine with the report. The report shows the force in the shaft. The shaft is tilted by 5°, so this force has a part of the weight of the rotor in it, 94 kN, and we added the same part to the thrust. Then the difference is about 2 % or less, except at the rated wind of 11.4 m/s, where it is 5 %. There the program already turns the blades by 1.5°, and the report has 0°. Between 12 and 25 m/s the pitch differs by 0.28° at most. The best power coefficient is 1.9 % away from the printed 0.482.

A controller that is good on land can make a floating turbine unstable. The wind drops when the platform leans back, the blades turn, the thrust grows, and the motion gets larger. So both platforms have the slower controller that @jonkman2010 made for the spar.

With `turbine: {model: nrel_5mw, stop: 60}` the turbine stops after 60 s, as it would for an inspection.

@@in turbine.py: performance, Turbine

## How far you can trust it {#sec:offshore-check}

\index{validation!platforms}The first comparison is with the reports from which the data come. It shows that the program reads the data in the right way and that lines, water and weights work together.

@@table platform-check small first
Values of the program and printed values.

| Platform | Value | Program | Printed |
|:--|:--|--:|--:|
| `oc3_hywind` | displaced water (m³) | 8029 | 8029 |
| | moment of the water in pitch (MN m/rad) | −5008 | −4999 |
| | stiffness of the lines in surge (kN/m) | 41.18 | 41.18 |
| | periods of surge, heave, pitch (s) | 124.0, 30.4, 29.9 | 125, 31.3, 29.4 |
| `oc4_semi` | displaced water (m³) | 13 919 | 13 917 |
| | moment of the water in pitch (MN m/rad) | −381 | −378 |
| | stiffness of the lines in surge (kN/m) | 70.1 | 70.8 |
| | period of pitch (s) | 25.6 | 27.0 |
| `issc_tlp` | periods of surge, heave (s) | 105.3, 1.75 | 102.7, 1.80 |
| | periods of pitch, yaw (s) | 1.84, 87.4 | 1.85, 82.2 |
| `drilling_semi` | metacentric height (m) | 4.65 | 4.65 |
| | periods of heave, pitch without the chains (s) | 20.6, 38.9 | 20.3, 38.5 |
@@

The printed periods of the first two platforms come from frequencies with two digits. Those of the drilling platform were measured with the model in the tank. It hung on soft level springs, so we compare it without our chains. With them the pitch is faster, 35.5 s. A free motion in the simulation has the same periods as the ones that the program computes from weight and stiffness, within 2 %.

The second comparison is harder, because it is with measured motions in waves. @kim1971 tested a model of the drilling platform in waves from ahead. {fig:offshore_waves} shows the motion for each metre of wave amplitude.

@@fig offshore_waves
The drilling platform in regular waves from ahead, 7.3 m high. The dots were measured with a model in waves of 4.6 to 11 m [@kim1971], and we read them from the graphs. The squares are the calculation of the same report for the surge. The program has the level springs of the tank here instead of the chains, and waves of deep water.
@@

We set the drag and a small linear damping so that the heave dies out as fast as in the tank. So the height of the peak near 22 s is no independent check, but the rest is. The heave has the right shape: the small hump at 15 s, the hollow at 18 s and the peak near the natural period. The peak is too low, 1.24 where the tests reached 1.40. At 20 s, where the curve is steep, the program gives 0.68 and the tests gave 0.95 to 1.17. The surge is right for waves longer than 18 s. In shorter waves it is too large: at 12 s it is 0.49 and not 0.28, and at 14 s it is 0.65 and not 0.45 to 0.48. The calculation of the report is also too high at 14 to 18 s. We do not know the whole reason. The model in the tank had fins along its hulls, which we left out. The pitch is close to the tests from 12 to 18 s, mostly a little above them. It is too large at 10 s, about twice as large at 20 s, and too small above 23 s.

@@note
Use the platforms for a first design, for teaching, and as a place where robots and boats are tested. They do not replace the calculations that a class society asks for. Those need a program with a panel method, tests with a model, and safety factors.
@@

Some effects are missing. The platform makes no waves when it moves, and the waves do not run back and forth between its columns. The slow push of the waves, which moves large platforms with the period of their lines, is not there. The tower and the blades do not bend. The wind is the same over the whole rotor, and lines do not swing in the current by themselves.

## Your own platform {#sec:own-platform}

\index{platform!of your own}\index{commands!oceantwin platform}A platform needs one file. This one is `my_platform.yaml` in the folder `book/examples`:

```yaml
name: my_platform
type: platform
depth: 100
members:                       # forward, starboard, down in m
  - {from: [20, 20, -12], to: [20, 20, 15],
     diameter: 9, repeat: 4, color: orange}
  - {from: [20, -15.5, 15], to: [20, 15.5, 15],
     width: 7, height: 6, repeat: 4, color: orange}
  - {from: [-25, 0, -13], to: [25, 0, -13],
     width: 50, height: 2, load: false}
masses:
  - {mass: 5.0e+6, at: [0, 0, -4],
     inertia: [3.0e+9, 3.0e+9, 5.0e+9]}
ballast: {at: [0, 0, 15]}
wind:
  - {area: 600, at: [0, 0, -12]}
mooring:
  lines: 4
  first: 45
  fairlead: {radius: 30, depth: 10}
  anchor: {radius: 500}
  pretension: 6.0e+5
  pieces: [{type: chain, length: auto}]
  types:
    chain: {material: chain, nominal: 0.09}
```

The first member is a column of 9 m, and `repeat: 4` puts four of them evenly around the middle. The second is a pontoon with a rectangular section. It ends at the side of the columns, because water that is in two members counts twice. The third is the deck. With `load: false` it has no buoyancy, but sensors see it. The `length: auto` finds the length of the chain that gives the tension of the entry `pretension`.

One command shows what a designer asks first:

```bash
oceantwin platform my_platform.yaml --wind 18 --current 0.6
```

@@example
The program answers that the platform displaces 9251 t and needs 4102 t of ballast. The metacentric height is 4.16 m without the lines. The periods are 81 s in surge, 15.8 s in heave and 23.4 s in pitch. The heave is a warning: the long waves of a heavy storm have such periods, and a larger draft or thinner columns would make the heave slower. In the wind of 18 m/s and the current it moves 3.3 m, and the largest tension is 733 kN, 11 times below the strength of the chain.
@@

With `--response` the command also simulates regular waves and prints the motion for each metre of wave amplitude. If the platform would turn over, the program says so.

**The lines in a scenario.** All entries of `mooring` can be changed where the platform is used, so the file stays as it is:

```yaml
vehicles:
  - name: rig
    model: my_platform.yaml
    mooring: {breaks: [{line: 1, at: 300}]}
```

@@table mooring-entries small first
Entries of `mooring` that change a line or the whole system.

| Entry | Meaning |
|:--|:--|
| `model` | `static` or `dynamic` |
| `lines`, `first` | number of equal lines and the direction of the first one in degrees, or a list with a place for each line |
| `fairlead`, `anchor` | where the lines leave the hull, and where the anchors are |
| `pieces` | pieces from the anchor to the hull, each with its type and length |
| `types` | material and thickness, or diameter, mass and stiffness |
| `pretension` | tension in calm water in N, for the piece with the length `auto` |
| `yaw_stiffness` | more stiffness in yaw in N m/rad, as the report of the spar has it |
| `breaks` | lines that break at a chosen time |
| `slipped` | anchors that have moved towards the platform, in m |
| `file` | a file of MoorDyn, version 1 or 2 |
@@

\index{MoorDyn}A line also breaks when its tension is larger than its strength. If you already have a mooring in a file of MoorDyn, `mooring: {file: my_lines.dat}` reads it, and the function `write_moordyn` writes one. In the editor ({ch:scene}) you can place a platform with a click and change its lines in a form ({fig:photo_field}).

@@fig photo_field w=100
Two floating wind turbines and the route of a boat in the scene editor. The black lines are the chains, and the small squares are their anchors.
@@

@@example
The scenario `my_storm.yaml` has waves of 5 m, a wind of 18 m/s and a current of 0.6 m/s, all from ahead. Line 1 breaks after 300 s. Before that the platform is on average 4.8 m away from its place. After it, it drifts to a new place 79 m away. The tension of line 4 grows from 814 kN to 1317 kN on average, and its largest value is 1692 kN. The chain holds 4.8 times as much.
@@

@@in offshore.py: study, response; mooring.py: read_moordyn, write_moordyn

## A robot looks for a slack chain {#sec:mooring-inspection}

\index{inspection!of mooring lines}An anchor can slip in a storm. From above nobody sees it, but the chain has lost a part of its tension, and the other chains carry more. In the scenario `mooring_inspection` the anchor of chain 1 of the drilling platform has slipped by 12 m. The working robot RexROV 2 follows two chains from 20 to 65 m of depth and must find out which one is slack. It does not know that something happened.

@@fig photo_chain w=100
RexROV 2 beside chain 1 at a depth of 57 m, in the viewer of the program. The small dots on the chain are the points of its sonar.
@@

The robot has the drawing of the mooring. The platform tells it through the cable where it is itself. The horizontal fan of the sonar cuts the chain in one place, and the robot keeps its distance of 4 m from the place that it measures, not from the drawing. While it dives along the chain, it collects some 400 points.

\index{tension from the shape of a line}A line at rest has only one shape for each tension. So the program moves the anchor of the drawing along the line until the drawn chain goes through the measured points. The tension of this chain is the result ({fig:offshore_rov}).

@@table rov-result small first
Results of the robot. The true tension is the mean over the time of the measurement.

| | Tension in the drawing (kN) | Found (kN) | True (kN) | Slip found (m) | Slip true (m) |
|:--|--:|--:|--:|--:|--:|
| Chain 1 | 790 | 475 | 473 | 11.8 | 12 |
| Chain 2 | 731 | 729 | 729 | 0.1 | 0 |
@@

The program calls a chain slack when it has less than 80 % of the tension in its drawing. This limit is assumed. So chain 1 is found and chain 2 is not. These errors are smaller than those of a real inspection. In the simulation the drawing has the right weight and length of the chain, and a real chain is worn and overgrown. The same shape could also come from a chain that is too long. The robot can only say that the tension is gone, not why.

@@fig offshore_rov
The points of the sonar and the chain that was fitted to them, both as distance from the drawing. The two axes at the bottom have different scales.
@@

@@in inspection.py: LineInspection

## A boat scans a wind turbine {#sec:turbine-inspection}

\index{inspection!of a wind turbine}\index{lidar!inspection}In the scenario `turbine_inspection` the survey USV goes once around `oc4_semi` and scans it with a lidar. The turbine is stopped for this after 40 s. The boat gets the place of the turbine through AIS, and the lidar watches the distance. If something comes nearer than 70 % of the planned distance, the boat turns away.

@@example
The round takes 300 s. The lidar makes 258 scans with 144 659 points on the turbine, and it hits every place that the program checks, about one for each metre of the tower, the blades and the columns above the water. The boat never comes nearer than 59.4 m. From the points of every scan the program also finds the axis of the tower. One scan has an error of 0.41°. The mean over all scans gives a lean of 0.02°, and the true mean is 0.06°. A lean of one degree would be found, one of a few hundredths of a degree would not.
@@

The lidar has a range of 250 m, a noise of 0.03 m and beams up to 63° above the horizon. It returns a clean echo from every surface. Rain, spray and wet blades make a real scan worse, and this is not in the model.

@@fig photo_turbine w=100
The survey USV in front of the wind turbine, in the viewer of the program. The dots are the points of one scan.
@@

@@fig offshore_usv
Left: the way of the boat, relative to the turbine. Right: the points of the lidar after the rotor had stopped, seen from behind and in the axes of the platform.
@@

@@in inspection.py: TowerInspection
