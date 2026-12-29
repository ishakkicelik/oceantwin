# Wind

Wind acts on a vehicle in three ways. It pushes the part of the hull above the water, it raises the waves, and it drags the upper layer of the water along. This chapter is about the wind itself and about the push on the hull. The waves that the wind makes are in {ch:waves}, the current that it drives is in {ch:current}.

A scenario describes the wind with a few lines:

```yaml
ocean:
  wind: {speed: 10, direction_from: 270, gust: natural}
```

The `speed` is the mean wind at a height of 10 m above the water, in m/s. This height is the usual one for weather reports. The `direction_from` is the direction from which the wind comes, in degrees clockwise from north, so a wind with 270 blows from west to east. The entry `gust` adds gusts. Without it the wind is steady.

## Wind and height {#sec:wind-height}

\index{wind!profile}The water slows the air down. The wind is weak near the surface and grows with the height, fast at first and then slowly. A small boat therefore feels much less wind than the weather report says, and a ship with a high deckhouse feels almost all of it.

The program uses the profile of the Norwegian Petroleum Directorate [@npd1995], which is also part of the standard @iso19901:

$$ {#eq:wind-profile}
U(z) = U_{10}\left[1 + 0.0573\,\sqrt{1 + 0.15\,U_{10}}\;\ln\frac{z}{10}\right]
$$

Here $U(z)$ is the mean wind in m/s at the height $z$ in m, and $U_{10}$ is the mean wind at 10 m. The number 0.15 has the unit s/m. The term in front of the logarithm grows with the wind, because a strong wind makes a rougher sea and a rough sea slows the air more.

@@in ocean.py: Wind.factor, Wind.at

A logarithm goes to minus infinity at the surface, so the code sets two limits. The height is never taken below 0.05 m, and the result is never less than 0.1 of $U_{10}$. The entry `profile: false` switches the profile off. Then the wind is the same at every height. {fig:wind_profile} shows the profile for three winds.

@@fig wind_profile
Mean wind and height after {eq:wind-profile}. The points on the right are the heights at which the wind acts on four vehicles. This height is the centre of the side area of the hull above the water.
@@

@@example
With $U_{10}$ = 10 m/s the factor in front of the logarithm is 0.0906. At a height of 1 m the wind is 7.9 m/s. The Otter is a low catamaran, and the centre of its side area is only 0.20 m above the water. It feels a wind of 6.5 m/s. The supply vessel has its centre at 7.3 m and feels 9.7 m/s.
@@

## Gusts {#sec:gusts}

\index{gusts}The wind at sea is never steady. It rises and falls over seconds and minutes. The program describes these changes with a spectrum, which tells how much of the change belongs to every frequency. The spectrum of NPD for the wind along its mean direction is

$$ {#eq:gust-spectrum}
\begin{aligned}
S_u(f) &= 3.2\,U_{10}^2\left(\frac{z}{10}\right)^{0.45}\left(1+x^{\,n}\right)^{-5/(3n)}\\
x &= 172\,f\left(\frac{z}{10}\right)^{2/3}\left(\frac{U_{10}}{10}\right)^{-0.75}
\end{aligned}
$$

where $f$ is the frequency in Hz, $n = 0.468$, and $S_u$ has the unit m²/s² per Hz. The variable $x$ is the frequency without a unit.

@@in ocean.py: gust_spectrum, Wind

The program cuts the range from 1/600 Hz to 0.5 Hz into 48 bands. The bands have equal width on a logarithmic scale. Every band gives one cosine wave. Its amplitude is

$$ {#eq:gust-amplitude}
a_j = \sqrt{2\,S_u(f_{j})\,\Delta f_j}
$$

where $\Delta f_j$ is the width of the band and $f_j$ is its middle. The real frequency of the wave is a random one inside the band, and its phase $\varphi_j$ is random, too. The gust along the wind is the sum

$$ {#eq:gust-sum}
u'(t, s) = \sum_{j=1}^{48} a_j\cos\!\left(2\pi f_j\left(t - \frac{s}{U_{10}}\right) + \varphi_j\right)
$$

where $s$ is the distance along the wind in m and $t$ is the time in s. The term $s/U_{10}$ lets the gusts travel with the mean wind.\index{Taylor's hypothesis} This is the hypothesis of Taylor: a gust keeps its shape while the wind carries it. A boat 200 m downwind of another boat feels the same gust 20 s later when the mean wind is 10 m/s. {fig:wind_gusts} shows this.

@@fig wind_gusts
Left: spectrum of the gusts for three winds at 10 m. The blue band is the range that the program uses. Right: the wind at two places on a line along the wind, computed with seed 4.
@@

Changes that are slower than ten minutes are not in the sum. They belong to the mean wind of the scenario. Gusts across the wind come from a second sum with other random numbers. Its amplitudes are 0.8 of the first ones. This value is an assumption.

You can set the size of the gusts in two ways. With `gust: natural` it follows from {eq:gust-spectrum}. For a wind of 10 m/s the standard deviation is then 0.87 m/s. With a number, for example `gust: 1.5`, the program scales all amplitudes so that the standard deviation has this value in m/s.

A test compares the natural size with the turbulence of ISO 19901-1, as given by @jeans2024. It is $0.06\,(1 + 0.043\,U_{10})$ of the mean wind. The two agree within 12 %.

@@note
All vehicles of a scene feel the same gust across the whole width of the wind, and the gust is equally strong at all heights. Both are assumptions. They are good enough for one boat, but two boats that lie side by side get gusts that are more alike than in nature.
@@

## Wind behind buildings and ships {#sec:wind-shelter}

\index{shelter from wind}\index{wind!behind buildings}Behind a warehouse or a large ship the water is calm. A small boat that leaves this lee gets the full wind within seconds, and its autopilot must react. For harbour work this matters more than the exact spectrum of the gusts, so the program computes the wind behind every building of the scene.

The flow behind a block has two regions. In the calm zone right behind the wall the air turns back and blows toward the building. Farther away the air flows in the normal direction again, but more slowly than the free wind. The difference fades out over a long distance.

@@fig wind_building
Wind behind a building with a width of 30 m, a length of 12 m and a height of 10 m, in a free wind of 10 m/s. The darker the colour, the calmer the air. Inside the line 0 the air turns back. The orange point is the end of the calm zone at the ground, 30 m behind the wall.
@@

**The calm zone.** Its length at the ground is given by @fackrell1984:

$$ {#eq:fackrell}
L_r = \frac{1.8\,W}{\left(L/H\right)^{0.3}\left(1 + 0.24\,W/H\right)}
$$

$W$ is the width of the building across the wind, $L$ its length along the wind and $H$ its height, all in m. The ratio $L/H$ is kept between 0.3 and 3, the range of the measurements. The zone has the shape of a quarter of an ellipsoid. At the height $z$ and at the distance $y$ from the middle line it reaches

$$ {#eq:zone}
d = L_r\sqrt{\left(1-\frac{z^2}{H^2}\right)\left(1-\frac{4y^2}{W_b^2}\right)}
$$

where $W_b$ is the width of the box around the building across the wind.

The wind in the zone follows @rockle1990, as given by @bagal2004 and @bernard2023. With the distance $x$ from the lee wall, the wind as part of the free wind is

$$ {#eq:near-wake}
\frac{u}{U} =
\begin{cases}
-\min\!\left[\left(1-\dfrac{x}{d}\right)^{2},\,0.27\right]\dfrac{U(H)}{U(z)} & x < d\\[3mm]
1-\left(\dfrac{d}{x}\right)^{1.5} & x \ge d
\end{cases}
$$

The original models make the whole air flow consistent in a second step. OceanTwin leaves this step out, because it would need a grid around every building. Instead it limits the wind that turns back to 0.27 of the wind at the roof. This is the strongest value in the wind tunnel of @snyder1994. It was measured at a height of $0.1H$, so below this height $U(0.1H)$ takes the place of $U(z)$ in the first line.

**The far wake.** Far behind the building the program uses the model of @taylor1993 with the numbers of @pardyjak2004. The wind is reduced by

$$ {#eq:far-wake}
\frac{\Delta u}{U} = \min(P,\,1)\;
\left[\Phi\!\left(\frac{y+W/2}{b}\right)-\Phi\!\left(\frac{y-W/2}{b}\right)\right]\frac{U(H)}{U(z_w)}
$$

with

$$ {#eq:far-wake-terms}
\begin{aligned}
P &= \frac{0.6\,c_D\,c_H^{1.5}}{x/H}\;\zeta\,e^{-\alpha\zeta^{1.5}}, &
\zeta &= \frac{z}{\sqrt{xH}}, &
b &= 0.5\sqrt{xH},\\[1mm]
c_H &= \frac{1}{2\kappa^2}\ln\frac{H+z_0}{z_0}, &
\alpha &= 0.8\,c_H^{0.75}
\end{aligned}
$$

Here $c_D = 0.4$ is the drag coefficient of the building, $\kappa = 0.4$ is the constant of von Kármán, and $\Phi$ is the normal distribution. $z_0$ is the roughness length of a logarithmic profile with the same slope as {eq:wind-profile} at 10 m. For a wind of 10 m/s it is 0.16 mm. The height $z_w$ is the larger one of $z$ and $\zeta\sqrt{xH}$.

The deficit of the original formula has its largest value at some height above the ground and goes to zero at the ground. The wind tunnel does not show this drop. So the program does not let $\zeta$ go below the place of the largest deficit, $\zeta = (1.5\,\alpha)^{-2/3}$. The original formula is also made for a narrow building. The two terms with $\Phi$ treat a wide building as a row of narrow ones.

At every point the smaller one of {eq:near-wake} and $1 - \Delta u/U$ counts. The same rule holds where the wakes of several buildings overlap: the calmer one counts.

@@in shelter.py: Blocks, Blocks.part, Shelter.part; ocean.py: Wind.roughness

**Buildings at an angle.** A building with the length $l$ and the width $w$ that stands at the angle $\beta$ to the wind gets an effective width and length after @nelson2008:

$$ {#eq:turned-building}
\begin{aligned}
W_b &= l\,|\sin\beta| + w\,|\cos\beta|, & L_b &= l\,|\cos\beta| + w\,|\sin\beta|,\\
W &= l\,w/L_b, & L &= l\,w/W_b
\end{aligned}
$$

**What counts as a building.** The function `buildings` looks at all structures of the scene. Parts that touch each other, such as the containers of a stack, become one block with their mean height. Parts with a thickness of 2 m or less let the wind pass, so the legs of a crane give no lee. Large ships count, too. The program looks at their positions again every 0.2 s, because they move.

@@in shelter.py: buildings, THIN, Shelter.ships

@@example
For the building in {fig:wind_building} the calm zone has a length of 29.7 m. On the middle line at a height of 2 m, the air blows back with 0.32 of the free wind at 5 m behind the wall. At a distance of 30 m it stands still. At 50 m the wind has 0.32 of its free value, at 100 m it has 0.73, and at 200 m it has 0.90.
@@

A test compares the model with values from the wind tunnel of @snyder1994. The differences must stay below 0.12 of the free wind as a root mean square. The wind that gets stronger at the corners of a building is not in the model, and the air in front of the building is not slowed down. Hills give no lee.

## The push on the hull {#sec:wind-load}

\index{wind!load}\index{Blendermann}The wind pushes the hull and turns it. A ship that lies still in a side wind drifts sideways, and most ships also turn. The program uses the method of @blendermann1994 with the coefficients listed in `blendermann94.m` [@mss2026]. It is made from wind tunnel tests of many ship types.

First the program finds the wind that the hull feels. It takes the wind at the height of the centre of the side area, turns it into the axes of the vehicle and subtracts the velocity of the vehicle:

$$ {#eq:relative-wind}
\vect{v}_{r} = \mat{R}^{\T}\vect{v}_{w} - \vect{v},\qquad
V_r^2 = v_{r,x}^2 + v_{r,y}^2,\qquad
\gamma = \operatorname{atan2}(-v_{r,y},\,-v_{r,x})
$$

$\gamma$ is the direction from which the wind comes, measured from the bow. It is zero for a wind from ahead and $\pi/2$ for a wind from starboard. The forces and moments are

$$ {#eq:blendermann}
\begin{aligned}
X &= -\frac{c_l\cos\gamma}{D}\,q\,A_F, &
Y &= -\frac{c_t\sin\gamma}{D}\,q\,A_L,\\[1mm]
K &= \kappa_w\,z_w\,Y, &
N &= \left[\frac{s_L}{L} - 0.18\left(|\gamma| - \frac{\pi}{2}\right)\right]L\,Y
\end{aligned}
$$

with

$$ {#eq:blendermann-terms}
q = \tfrac{1}{2}\,\rho_a V_r^2,\qquad
D = 1 - \frac{\delta}{2}\left(1 - \frac{c_l\,A_F}{c_t\,A_L}\right)\sin^2 2\gamma
$$

$X$ is the force along the hull, $Y$ the force to starboard, $K$ the heeling moment and $N$ the turning moment. $A_F$ and $A_L$ are the areas of the hull above the water, seen from ahead and from the side, in m². $L$ is the length of the hull, $s_L$ is the distance of the centre of the side area in front of the middle of the hull, and $z_w$ is the height of this centre above the water. The density of the air is $\rho_a$ = 1.224 kg/m³. For cold seas it can follow from the temperature, see {sec:spray-ice}. The numbers $c_t$, $c_l$, $\delta$ and $\kappa_w$ depend on the type of ship. For $c_l$ there are two values, one for a wind from ahead and one for a wind from behind.

@@in vehicles.py: Vehicle.wind_force, Vehicle._wind_on, WIND_SHAPES

@@table wind-shapes small
Coefficients of Blendermann (1994) in `WIND_SHAPES`.

| Type in the program | $c_t$ | $c_l$ ahead | $c_l$ astern | $\delta$ | $\kappa_w$ |
|---|---|---|---|---|---|
| `car_carrier` | 0.95 | 0.55 | 0.60 | 0.80 | 1.2 |
| `cargo_vessel` | 0.85 | 0.65 | 0.55 | 0.40 | 1.7 |
| `container_ship` | 0.90 | 0.55 | 0.55 | 0.40 | 1.4 |
| `diving_support_vessel` | 0.90 | 0.60 | 0.80 | 0.55 | 1.7 |
| `ferry` | 0.90 | 0.45 | 0.50 | 0.80 | 1.1 |
| `fishing_vessel` | 0.95 | 0.70 | 0.70 | 0.40 | 1.1 |
| `supply_vessel` | 0.90 | 0.55 | 0.80 | 0.55 | 1.2 |
| `passenger_liner` | 0.90 | 0.40 | 0.40 | 0.80 | 1.2 |
| `research_vessel` | 0.85 | 0.55 | 0.65 | 0.60 | 1.4 |
| `speed_boat` | 0.90 | 0.55 | 0.60 | 0.60 | 1.1 |
| `tanker` | 0.70 | 0.90 | 0.55 | 0.40 | 3.1 |
| `tender` | 0.85 | 0.55 | 0.55 | 0.65 | 1.1 |
@@

The areas come from the outlines of the 3-D models of the project. They are in the file of each vehicle under `windage`. If the entry has no `shape`, the program uses the values of a speed boat. {fig:wind_load} shows the load on the supply vessel.

@@table windage small
Areas of the hulls above the water. Source: the files in `config/`, taken from the outlines of the 3-D models.

| Vehicle | Type | $A_F$ (m²) | $A_L$ (m²) | $z_w$ (m) | $s_L$ (m) |
|---|---|---|---|---|---|
| Otter | `speed_boat` | 0.28 | 0.66 | 0.20 | 0.0 |
| Survey boat | `speed_boat` | 1.08 | 2.63 | 0.36 | 0.1 |
| Supply vessel | `supply_vessel` | 381 | 890 | 7.3 | 9.9 |
| Container ship | `container_ship` | 686 | 3383 | 10.5 | 1.9 |
@@

@@fig wind_load
Wind load on the supply vessel at rest, for a wind of 10 m/s at the height of its side area. The wind comes from starboard, and the force across the ship is negative because it points to port.
@@

@@example
The supply vessel lies still, and a wind of 12 m/s blows from starboard. At a height of 7.3 m the wind has 11.6 m/s. The force is 66.4 kN to port. The turning moment is −657 kN m, so the bow turns to port, because the deckhouse stands in the front part of the ship.
@@

A long hull can lie with one end behind a warehouse and with the other end in the free wind. When a scene has something that gives lee, the program cuts every hull of 8 m or more into five parts. Every part gets the wind at its own place and a fifth of the load, and the different forces turn the ship. Shorter hulls use one point.

Underwater vehicles have no `windage`, so the wind does not push them. They still feel its waves near the surface.

## What you can change

@@table wind-options small
Entries of `wind` in a scenario.

| Entry | Meaning | Unit | Default |
|---|---|---|---|
| `speed` | mean wind at a height of 10 m | m/s | 0 |
| `direction_from` | direction from which it comes | degrees | 0 |
| `gust` | standard deviation of the gusts, or `natural` | m/s | 0 |
| `profile` | wind changes with the height | true, false | true |
| `components` | number of cosine waves in the gusts | | 48 |
@@

The lee of buildings belongs to the effects of the coast. `coast_effects: false` in the `ocean` entry switches it off, together with the shelter from waves. The gusts follow from the `seed` of the scenario. The same seed gives the same gusts, so you can test two controllers in the same wind.
