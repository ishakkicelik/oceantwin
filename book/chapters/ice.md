# Sea ice {#ch:ice}

\index{sea ice}\index{icebreaker}In the north the sea has a lid. A ship must break it before it can move, and it leaves a channel full of pieces behind it. Other boats can follow in this channel. A robot can dive below the ice, but it cannot come up. This chapter tells how the program computes the ice, what a ship feels in it, and what is different about the water below it. At the end it shows what cold air and spray do to a ship.

{fig:photo_ice} shows the scenario `icebreaker`. The ship NIVALIS opens a channel in ice of 0.7 m, and a boat of 9 m without crew follows it.

@@fig photo_ice w=100
NIVALIS in ice of 0.7 m with 0.1 m of snow, in the viewer of the program. The channel stays open behind the ship. Scenario: `icebreaker`.
@@

## The sheet {#sec:ice-sheet}

\index{level ice}The ice is a flat sheet that does not move. The entry `ice` says where it is, how thick it is and how strong:

```yaml
ocean:
  ice:
    areas: [[[0, -900], [2600, -900], [2600, 900], [150, 900]]]
    thickness: 0.7        # m
    snow: 0.1             # m
    strength: 500.0e+3    # Pa, when it bends
```

Each area is a list of corners, north and east in m. The program puts a grid with cells of 1 m over the ice, and each cell remembers when it was broken. All vehicles of a scenario share this grid. So the channel of one ship is open for all others, and the viewer can draw it at each moment. Very large areas get larger cells.

The other values have a default: the modulus of elasticity $E$ is 2 GPa, the density $\rho_i$ is 900 kg/m³, Poisson's ratio $\nu$ is 0.3, and the friction $\mu$ between the hull and the ice is 0.1. A third of the snow counts as ice, as in @fan2019.

## Breaking the ice {#sec:ice-breaking}

\index{ice resistance}\index{Lindqvist, method of}An icebreaker does not cut the ice. Its bow is flat and slides onto the sheet. The weight of the ship bends the sheet down until it breaks. Then the hull pushes the pieces down and to the side, and they slide along the bottom. @lindqvist1989 made a simple method from this picture. It needs only the main dimensions of the ship, two angles of the bow, and the ice. The resistance has three parts.

At the stem the ice is crushed. With the thickness $h$ in m and the strength $\sigma$ in Pa this part is

$$ {#eq:ice-crushing}
R_c = \frac{\sigma h^2}{2}\;\frac{\tan\varphi + \mu\,\dfrac{\cos\varphi}{\cos\psi}}{1 - \mu\,\dfrac{\sin\varphi}{\cos\psi}},\qquad \tan\psi = \frac{\tan\varphi}{\sin\alpha}
$$

$\varphi$ is the angle between the stem and the water, and $\alpha$ is the angle between the waterline of the bow and the centre line. $\psi$ is the angle between the side of the bow and the water that follows from the two. Along the bow the sheet breaks because it bends:

$$ {#eq:ice-bending}
R_b = \frac{27}{64}\,\sigma B\,\frac{h^{1.5}}{\sqrt{\dfrac{E}{12(1-\nu^2)\,\rho g}}}\left(\tan\psi + \frac{\mu\cos\varphi}{\cos\psi\,\sin\alpha}\right)\left(1+\frac{1}{\cos\psi}\right)
$$

with the beam $B$ in m. The broken ice wants to float, and the ship must push it down and rub along it:

$$ {#eq:ice-down}
\begin{aligned}
R_s = (\rho-\rho_i)\,g\,h\,B\,\Big[&\frac{T(B+T)}{B+2T} + \mu\Big(0.7L - \frac{T}{\tan\varphi} - \frac{B}{4\tan\alpha}\\
&+ T\cos\varphi\cos\psi\sqrt{\frac{1}{\sin^2\varphi}+\frac{1}{\tan^2\alpha}}\Big)\Big]
\end{aligned}
$$

where $T$ is the draft and $L$ the length in m. All parts grow with the speed $u$:

$$ {#eq:ice-total}
R = (R_c+R_b)\left(1+1.4\,\frac{u}{\sqrt{gh}}\right) + R_s\left(1+9.4\,\frac{u}{\sqrt{gL}}\right)
$$

The papers that repeat this method do not agree on the number in {eq:ice-bending}. @fan2019 print 37/64, @hu2015 and @wang2019 print 27/64. With 37/64 our code gives the twelve calculated values of @fan2019 within 0.9 %. {tab:ice-tank} compares both with the measurements in the ice tank. With 27/64 the values are closer when the ship moves ahead, so the program uses this number.

@@table ice-tank
Resistance of a ship of 118 m in level ice, bow first. The measured values come from tests with a model in an ice tank and are given for the full size [@fan2019].

| Thickness (m) | Speed (m/s) | Measured (kN) | With 27/64 (kN) | With 37/64 (kN) |
|---|---|---|---|---|
| 1.59 | 1.92 | 1622 | 1556 | 1599 |
| 1.62 | 1.45 | 1445 | 1392 | 1429 |
| 1.65 | 0.72 | 1198 | 1193 | 1224 |
| 0.95 | 3.77 | 1270 | 1203 | 1251 |
| 0.95 | 3.21 | 1141 | 1102 | 1146 |
| 0.95 | 2.51 | 926 | 976 | 1015 |
@@

The method is not always this good. The same ship was also tested with the stern first, and there the difference goes up to 24 % with 27/64 and 27 % with 37/64. For the tanker MT Uikku @zhou2013 found that the method gives 23 to 27 % more than the tests in a tank. For a new ship you should expect an error of this size.

@@in ice.py: lindqvist

## How fast, and how thick {#sec:ice-speed}

A ship runs at the speed where the push of its propellers equals the resistance. The curves of {fig:ice_level} (left) show both for NIVALIS. Where they cross, the ship keeps its speed.

@@fig ice_level
Left: the resistance of ice of three thicknesses for NIVALIS, and the push that is left after the resistance of the water. Right: the speed with full power.
@@

@@example
NIVALIS makes 9.7 m/s in open water with full power. In ice of 0.5 m it makes 6.5 m/s, in 1.0 m 3.1 m/s, and in 1.5 m only 1.1 m/s. Ice of 2 m stops the ship. At 3 m/s in ice of 1.0 m the breaking takes 619 kN and the pushing down takes 723 kN.
@@

A ship that is stuck cannot be pushed back by the ice. The ice only holds it. The program treats this like friction: the force is as large as it must be to stop the ship, and not larger than the ice can give. It computes the force for the speed at the end of the time step. So a ship in thick ice comes to rest and does not tremble.

## Turning in ice {#sec:ice-turning}

\index{turning circle!in ice}In open water a ship turns because it slides to the side. In ice the long sides of the hull press against the sheet, and the ship runs almost on rails. The method of Lindqvist says nothing about this, because it only knows the way straight ahead. This part is our own.

The program divides the waterline into short pieces. Each piece that moves into whole ice gets a part of the breaking force, at a right angle to the waterline. Steep sides cannot bend the ice down, so they need more force. The program takes the ratio from the last two brackets of {eq:ice-bending}, but not more than 3 times the value at the bow. Where the hull leans outward, the ice breaks 1.2 m beyond it, so the channel is wider than the ship. Straight ahead the sum of all pieces is exactly that of {eq:ice-total}.

@@fig ice_turn
Turning circles in level ice with full rudder and full power. The measured values are for two real icebreakers, read from a figure of @riska2010.
@@

We chose the two numbers 3 and 1.2 m with the measured circles of {fig:ice_turn}. So the figure is no independent check. It also shows where the model is wrong. In ice of 0.7 m the circle of NIVALIS lies among the measured ones. In thin ice it is too wide, and in ice of 1.4 m it is too tight: 10 ship lengths against 13 to 17. NIVALIS has another hull than the two measured ships, and this explains a part of it, but we do not know how much. Use the turns in thick ice with care.

@@in ice.py: HullInIce, Ice

## Pieces in the channel {#sec:floes}

\index{ice floes}\index{channel in ice}Behind the ship the channel is full of broken pieces. For the icebreaker this is not important. For a small boat it is a field of rocks that swim. {fig:photo_ice_boat} shows the boat that follows NIVALIS.

@@fig photo_ice_boat w=100
The survey USV of 9 m in the channel of NIVALIS, in the viewer of the program. The boat pushes the pieces to the side.
@@

How large are the pieces? A sheet that bends has a natural length

$$ {#eq:ice-length}
\ell = \left(\frac{E h^3}{12(1-\nu^2)\,\rho g}\right)^{1/4}
$$

\index{characteristic length of ice}It is 8.9 m for ice of 0.7 m. The program takes pieces with a mean diameter of $\ell/3$, here 3.0 m. This is an assumption. It fits to the pieces of about 1 to 3 m that were seen behind the icebreaker Araon [@jeong2018]. The pieces cover 60 % of the water, which is assumed, too. The entry `floes` changes both numbers. With the entry `broken: true` the whole area is a field of such floes and not a sheet.

**A small boat** meets single pieces. The program treats each piece as a round disc with a mass, a place and a speed. The boat hits discs, the discs hit each other, and the edge of the whole ice stops them. A contact acts like a spring with a damper, and it is so short that only the masses, the speeds and one number matter. This number is the restitution, the part of the speed that is left after a hit. We assume 0.2. The friction is 0.35 between two pieces and 0.05 at the hull [@huang2020]. The water slows a disc of the diameter $d$, of which the thickness $t$ is under water, by

$$ {#eq:floe-drag}
F = \tfrac12\,\rho\,d\,t\,u^2 + 0.015\,\rho\,\tfrac{\pi}{4}d^2u^2
$$

with the coefficients that @loken2022 use for a floe of 4 m × 3 m × 1 m. Only the discs near a boat are computed, so the size of the area does not matter for the time that a run needs.

**A large ship** does not feel single pieces. If the pieces are smaller than half its beam, the program uses the mean resistance of @huang2021:

$$ {#eq:floe-resistance}
R = 0.13665\,\gamma\cos\alpha_w\;\rho_i\,h\,d\,u^2\,\frac{B}{L}\,C^{1.5}\left(\frac{u}{\sqrt{gL}}\right)^{-0.8}
$$

$C$ is the part of the water that is covered. $\gamma$ is the angle of the bow at the centre line in degrees, and $\alpha_w$ is the angle of the waterline. Our code gives the three factors that the paper prints in its table 4 within 3.2 %. The paper used ships with $\gamma$ between 58° and 90°. The bow of NIVALIS has 22°, so there the formula leaves the range for which it was made. The value is small next to the breaking of the ice: 43 kN at 4 m/s in ice of 0.7 m.

**Old channels.** \index{channel in ice!old}A channel that ships use all winter is filled with many small pieces that freeze again and again. The entry `channels` makes such channels. For them the program uses the formula of the Finnish-Swedish ice class rules [@riska1997, printed in @karulina2019].

@@table floe-tank
Resistance of a ship model of 4.4 m in floes of about 0.2 m. The measured values are read from a figure of @huang2021. The computed ones come from the single discs.

| Water covered | Froude number | Measured (N) | Computed (N) |
|---|---|---|---|
| 60 % | 0.06 | 3.0 | 1.0 |
| 60 % | 0.12 | 4.2 | 3.4 |
| 60 % | 0.18 | 10.3 | 6.9 |
| 70 % | 0.06 | 5.4 | 1.8 |
| 70 % | 0.12 | 6.8 | 6.1 |
| 70 % | 0.18 | 14.4 | 13.1 |
@@

{tab:floe-tank} compares the discs with tests in a tank. They give too little. At the two higher speeds the force is 9 to 33 % below the measured one, and at a Froude number of 0.06 it is only a third. Real pieces are not round, they turn over, and they slide below the hull. The discs do none of this. So a slow boat in the program moves a little too easily through the ice.

@@note
The largest force of a single hit depends on how long the contact lasts, and this time is a choice. The boat loses the right amount of speed, but do not use the peaks of the force to design a hull.
@@

@@in floes.py: Floes, HullInFloes, floe_resistance, spring

## Waves and ice {#sec:ice-waves}

\index{waves!in ice}Waves that run into a field of floes slowly lose their height. @meylan2014 measured this in the Antarctic between floes of 10 to 25 m. The amplitude falls with $e^{-kx}$ over the way $x$ in m, with

$$ {#eq:ice-damping}
k = 1.06\times10^{-3} f^2 + 2.3\times10^{-2} f^4
$$

where $f$ is the frequency in Hz [@meylan2014, with the numbers of @swan2024]. Short waves die first ({fig:ice_waves}, left). A wave with a period of 4 s has half of its height after 4.4 km, and a wave of 10 s only after 54 km. So a small field of floes does not calm the sea.

@@fig ice_waves
Left: height of waves of four periods on their way through a field of floes. Right: the height of the waves that break a whole sheet of three thicknesses. The curves begin at the period below which the waves stop at the edge.
@@

A whole sheet is different. It is stiff for short waves, and they end at its edge. Waves that are longer than $2\pi\ell$ bend the sheet and run through it. For ice of 0.7 m this limit is a wave of 56 m with a period of 6 s. In nature the change is smooth, and a part of each wave is thrown back. The sharp limit is an assumption.

Long waves can also break the sheet. A sheet that follows a wave with the amplitude $a$ and the wave number $k_i$ has at its surface the stress

$$ {#eq:ice-stress}
\sigma_w = \frac{E\,h\,k_i^2\,a}{2(1-\nu^2)},\qquad \left(\frac{E h^3}{12(1-\nu^2)}\,k_i^4 + \rho g\right)k_i = \rho\,\omega^2
$$

The second equation gives the wave number below the ice in deep water. It says that a wave gets longer when it carries a stiff sheet. The program adds up the stress of all waves and compares it with the strength. If the waves would break the sheet, it gives a warning, and you should use a field of floes. {fig:ice_waves} (right) shows how little is enough. Waves of 8 s with a height of 0.4 m break ice of 0.7 m.

@@in ice.py: Sheet.damping, Sheet.factor, Ice.bending

## The water below the ice {#sec:ice-water}

\index{freezing point}\index{viscosity}Water with ice on it is at its freezing point. This point depends on the salinity, and the program computes it with the formula of @fofonoff1983. The salinity is 32 in every scenario with ice, if the entry `water` does not say something else. This value is assumed. {tab:ice-water} shows what changes.

@@table ice-water
The water at the surface, computed with the program.

| | Below the ice | Usual water |
|---|---|---|
| Salinity | 32 | 35 |
| Temperature (°C) | −1.75 | 15 |
| Density (kg/m³) | 1025.7 | 1026.0 |
| Kinematic viscosity (m²/s) | 1.96 × 10⁻⁶ | 1.19 × 10⁻⁶ |
| Sound speed (m/s) | 1437 | 1507 |
@@

The density is almost the same. The cold makes the water denser and the lower salinity makes it lighter. The viscosity is what counts. It comes from @sharqawy2010, the formula that the @ittc2011 uses. Because of it the friction of NIVALIS at 6 m/s is 7 % larger than at 15 °C, and that of a small boat is about 10 % larger. The program uses the viscosity for the ships whose resistance comes from {sec:holtrop} and for the drag of the AUVs. The other models have fixed drag numbers from their sources, which do not know the temperature. The slower sound changes the ranges of the sonar and of the acoustic positioning ({sec:instruments}).

The ice also takes the light. For the pictures the program uses $e^{-1.5h}$ for the ice and $e^{-10h_s}$ for the snow with the thickness $h_s$, both in m. The two numbers are our choice, and they are the same for all colours. For blue-green light @grenfell1977 measured values between 0.6 and 16 per metre in snow and in different kinds of sea ice. Below ice of 1.2 m with 0.3 m of snow less than 1 % of the daylight is left, so a camera needs lamps.

**A vehicle below the ice.** The lower side of the ice is a wall. An AUV that rises touches it and slides along it. The scenario `under_the_ice` sends the REMUS 100 under ice of 1.2 m and back. It runs with its own sensors and without GPS, because no radio signal goes through the ice and the water. After 557 s it is back in open water, and its own position is wrong by 0.25 m on average. This is possible because the Doppler log sees the seabed at 40 m all the time. In deep water it would lose the ground, and the error would grow.

## Ice from spray {#sec:spray-ice}

\index{ice from spray}\index{icing of ships}\index{air_temperature (entry)}In a storm the bow throws spray over the ship. If the air is cold enough, this water freezes on the decks and walls. The ice makes the ship heavier, and it lies high above the water. Ships have rolled over because of it. {fig:photo_spray} shows such a ship.

@@fig photo_spray w=100
ARTEMIS 56 after six hours in a storm with air of −8 °C, in the viewer of the program. The ship carries 80 t of ice. Scenario: `spray_ice`.
@@

All of this belongs to cold seas only. It starts when the scenario gives the ocean an air temperature below the freezing point of the sea. A scenario without the entry `air_temperature` does not use a single line of this section.

```yaml
ocean:
  waves: {hs: 3.6, tp: 8.6, direction_from: 20}
  wind: {speed: 14, direction_from: 20}
  temperature: 2          # of the sea, in deg C
  air_temperature: -8
vehicles:
  - name: artemis
    model: artemis
    icing: {hours: 6}     # in this weather before the start
```

\index{density of the air}**Cold air** is heavier. Its density follows from the gas law at the pressure of the standard atmosphere,

$$ {#eq:air-density}
\rho_a = \frac{101\,325}{287.05\,(T_a + 273.15)}
$$

in kg/m³ with the air temperature $T_a$ in °C. It is 1.39 kg/m³ at −20 °C. The load of the same wind on a ship is then 14 % larger than with the usual 1.224 kg/m³. The rotors of a drone and its barometer use this density, too.

**How fast the ice grows.** \index{Overland, method of}@overland1990 found one number that says how bad the icing is:

$$ {#eq:icing-rate}
P = \frac{V\,(T_f - T_a)}{1 + 0.3\,(T_w - T_f)}
$$

$V$ is the wind speed in m/s, $T_w$ is the temperature of the sea and $T_f$ its freezing point ({sec:ice-water}). A strong wind and cold air make more ice, and warm water makes less. {tab:icing-classes} gives the growth. Between its limits the program draws straight lines.

@@table icing-classes small
Growth of the ice after @overland1990, printed again in @overland2025. The limit of 4 cm per hour is in @guest2005.

| $P$ (m °C/s) | Growth (cm per hour) | Class |
|:--|:--|:--|
| below 22.4 | below 0.7 | light |
| 22.4 to 53.3 | 0.7 to 2 | moderate |
| 53.3 to 83 | 2 to 4 | heavy |
| above 83 | above 4, the program stays at 4 | extreme |
@@

Four more rules decide whether ice forms at all. The sea must be colder than 7 °C. The waves must be higher than 4 % of the length of the ship, because lower ones throw no spray on it. Both limits are those of @guest2005. In ice there is no spray. Spray seldom gets higher than 15 m above the sea [@lozowski], so the program puts none there.

@@example
In the scenario `spray_ice` the wind has 14 m/s, the air −8 °C and the sea 2 °C. $P$ is 39, and the ice grows by 1.4 cm per hour. After six hours it is 8.4 cm thick.
@@

{fig:ice_spray} (left) compares this with ships at sea. @pease1985 collected 85 cases from the waters of Alaska. In 58 of them the ship was in open water with the wind from ahead or from the side. Over all 58 cases together the program gives 13 % less ice than was measured. In 72 % of the cases it finds the right class: light, moderate or heavier. A single case can be wrong by a factor of two or more. With the wind from behind there is less spray. In the 15 cases of this kind the ships got 0.53 of the computed ice. The program uses this factor when the wind comes from more than 120° off the bow. It is our own number, and it comes from the same 15 cases.

@@fig ice_spray
Left: growth of the ice in 58 measured cases of @pease1985 and in the program. Right: the righting arm of ARTEMIS 56 after some hours in the weather of `spray_ice`.
@@

**What the ice weighs.** @ryerson2000 cut samples from the ice on a ship of 115 m. The mean density of five samples from decks is 887 kg/m³. A square metre of deck carried 1.4 times as much ice as a square metre of wall. The program takes both numbers. The areas are in the file of each ship under `icing_surfaces`, and we measured them on our 3-D models. A row has the height above the water, the area, the place along the ship and its length:

```yaml
icing_surfaces:
  above: [[7.1, 477, -4.2, 49]]     # everything that one sees from above
  side: [[4.4, 413, -0.4, 45]]      # one side, the other one is the same
```

**What the ship feels.** The program adds the mass, the weight and the inertia of the ice to those of the ship. The ship lies deeper, and it is less stable:

$$ {#eq:icing-gm}
GM' = \frac{m\,GM - m_i\,z_i}{m + m_i}
$$

$m_i$ is the mass of the ice and $z_i$ its height above the point about which the ship turns. The righting arm at large angles gets smaller in the same way.

@@example
After six hours ARTEMIS 56 carries 80 t of ice, 10 % of its own mass. It lies 19 cm deeper, and $GM$ falls from 1.33 m to 0.68 m. The period of its roll grows from 7.1 s to 10.7 s. Such a slow roll feels gentle, and in this sea the ship even rolls less than without ice. This is no good sign. The largest righting arm is only 0.20 m instead of 0.53 m, see {fig:ice_spray} (right). After twelve hours almost nothing of it is left, and in the program the ship rolls over after 26 s.
@@

**The load of the rules.** \index{High-Speed Craft Code}A designer does not wait for a storm. The rules of the IMO for fast ships ask for 30 kg on each square metre of deck and 7.5 kg on each square metre of side [@hsc2008]. The entry `icing: {allowance: 1.0}` puts this load on the ship. For ARTEMIS 56 it is 21 t. For NIVALIS it is 106 t, but this ship is so large that it sinks by only 4 cm.

@@table icing-entries
Entries for ice from spray. Only one of the first three can be used for a ship.

| Entry of the vehicle | Meaning |
|---|---|
| `icing: {hours: 6}` | the ship was in this weather for six hours before the start |
| `icing: {thickness: 3}` | the ice on the decks is 3 cm thick at the start |
| `icing: {allowance: 1.0}` | the load of the rules, times this number. It does not grow |
| `growth: false` | next to `hours` or `thickness`: the ice stays as it is |
| `icing: false` | no ice from spray on this ship |
@@

In cold air and without any of these entries, the ice of a ship of 15 to 150 m begins at zero and grows during the run.

@@note
The growth was measured on ships of 20 to 75 m. For other lengths the program gives a warning. The ice covers the whole ship evenly. On a real ship there is more at the bow and on the side of the wind, and the ship leans to that side. No ice breaks off, and nobody on board removes it. The area for the wind and the resistance of the ship stay as they were.
@@

@@in icing.py: icing_rate, Icing; ocean.py: Ocean.air_density

## What you can change {#sec:ice-change}

{tab:ice-entries} has all entries of `ice`. A ship that can break ice has an entry `ice` in its own file, with the angles of its bow and its waterline. The command `oceantwin hull` measures them on a drawing of the hull ({sec:hull-drawing}). Every other vehicle cannot break ice, and the edge stops it.

@@table ice-entries
Entries of `ice`. Only the first two are needed.

| Entry | Meaning | Default |
|---|---|---|
| `areas` | corners of each area, north and east in m | |
| `thickness` | m | |
| `snow` | m | 0 |
| `strength`, `modulus` | Pa | 500 kPa, 2 GPa |
| `density`, `poisson`, `friction` | kg/m³, and two numbers | 900, 0.3, 0.1 |
| `broken` | `true` for a field of floes | `false` |
| `floes` | `size` in m, `cover`, `restitution`, `contact` in s | $\ell/3$, 0.6, 0.2 |
| `channels` | list of old channels: `points`, `width`, `thickness` | none |
| `margin`, `side` | the two numbers of {sec:ice-turning} | 1.2 m, 3 |
| `cell` | size of the grid in m | 1 |
@@

## What is missing {#sec:ice-missing}

The ice does not move. There is no wind and no current on it, no pressure in the ice, and no ridges. A ridge is a wall of broken ice that can be many metres thick, and it can stop a ship that breaks the level ice beside it with ease. The propellers do not hit ice, and the ice does not lift the bow, so the ship does not ride up on the sheet.

Gazebo does not show the ice, only the viewer does. This is also true for the ice from spray. Its weight works in Gazebo, too. In the pictures the pieces tilt and sink beside the hull, and thin cracks run ahead of the bow. This is only drawn and has no effect on the forces. NIVALIS itself is a design on paper, see {sec:nivalis}. Nobody has measured it in ice.

@@in icebreaker.yaml; under_the_ice.yaml; spray_ice.yaml
