# Breaking waves

When the wind gets stronger, some crests become too steep and break. White foam rolls down the front of the crest. For a small boat this is the moment that matters, because the water in the roller moves with the speed of the wave and hits the hull. Breaking also brings air into the water. Air makes propellers weaker and stops sound.

One line in a scenario switches these effects on:

```yaml
ocean:
  surface_effects: true
```

## Where waves break {#sec:where-break}

\index{breaking waves}\index{whitecaps}@barthelemy2018 studied when a wave breaks. The best sign is the ratio of the speed of the water at the crest to the speed of the crest itself. For one linear wave this ratio is $a\,k$, the steepness. For a sea of many waves the program uses the sum

$$ {#eq:breaking-b}
B = \sum_i a_i\,k_i\cos\theta_i
$$

with the angle $\theta_i$ of {eq:elevation}. A crest breaks where $B$ is larger than a limit $B_0$. The strength of the breaking grows smoothly from 0 to 1 over the next 16 % above the limit:

$$ {#eq:strength}
q = x^2(3-2x),\qquad x = \frac{B - B_0}{0.16\,B_0}\ \text{ limited to } 0\ldots1
$$

A linear sea is not a perfect picture of a breaking sea, so the limit cannot be taken from the paper directly. The program finds it from the foam. @monahan1980 measured which part of the sea is white at a wind of $U_{10}$ in m/s:

$$ {#eq:whitecaps}
W = 3.84\times10^{-6}\;U_{10}^{\,3.41}
$$

The program takes 1500 random points on its sea and watches them for one minute. A point that breaks gets white, and its foam fades with $e^{-t/\tau}$ and $\tau = 3$ s. This time is an assumption inside the range from 0.2 to 10.4 s that @callaghan2012 measured. The program then moves the limit until the mean white area is $W$. The limit is never below 0.15, so a gentle swell does not break in a strong wind. {fig:break_foam} shows $W$ and the crests that break in one moment.

@@in breaking.py: Breaking, Breaking._find_limit, Breaking._strength, whitecap_coverage

@@fig break_foam
Left: the white part of the sea after {eq:whitecaps}. Right: the crests that break at one moment, in a wind of 12 m/s after 100 km of open water. Light blue is higher than the still water.
@@

A test looks at new points and new times. The white area agrees with {eq:whitecaps} within 35 %. The viewer draws the foam with the same $B$ and the same limit. So a boat gets a hit where you see the foam.

## The push of a breaker {#sec:breaker-push}

\index{breaker push}The program needs the speed and the height of the crest. It takes them from the sum of the waves at the place:

$$ {#eq:crest}
C = \frac{1}{B}\sum_i a_i\,\omega_i\cos\theta_i,\qquad H = \frac{2\,B\,C^2}{g}
$$

$C$ is the speed of the crest in m/s, and $H$ is the height in m of the single wave that has this steepness and this speed. For one regular wave both values are exact. The program keeps $C$ between 0.5 m/s and the speed of the fastest wave of the sea. The roller of a breaker has an area of about $0.9\,H^2$ in a cut across the crest. @svendsen1984 found this number in the measurements of @duncan1981. The program spreads it over a length of four wave heights, so the moving layer has the thickness

$$ {#eq:roller}
d = \min\!\left(\frac{0.9\,H}{4},\; D\right)
$$

where $D$ is the height of the hull. The force on a part of the hull with the width $b$ is

$$ {#eq:breaker-force}
\vect{F} = \tfrac12\,\rho\,C_b\,q\,d\,b\;|\vect{v}_r|\,\vect{v}_r
$$

$\vect{v}_r$ is the velocity of the crest relative to the hull, and $b$ is the width of the part as seen from the crest. The coefficient $C_b$ is 1. This is a typical value for a flat side with water that can flow around it. The coefficient and the length of four wave heights are assumptions of the project. A hull shorter than 10 m has three parts, a longer one has nine. The program sums up the forces of all parts and their moments, so a breaker that hits only the bow turns the boat. A breaker from behind pushes only while it is faster than the boat.

A robot just below the surface feels a weaker push. The strength falls to zero when the water above the robot is $0.3\,H$ deep. Below 3 m the program does not look for breakers.

@@in breaking.py: Breaking.at, Breaking.apply, DEFAULTS

@@example
A breaker with a height of 1 m runs with 6 m/s against the side of an Otter that lies still. The Otter is 2 m long and weighs 55 kg. The layer has a thickness of 0.225 m, and the force at full strength is 8.3 kN. This is 15 times the weight of the boat. The push lasts only for a short time, because the boat soon moves with the crest.
@@

The model gives the size and the direction of the push of a spilling breaker. It does not give the sharp pressure peak of a plunging breaker, and it has no spray. Water that comes onto the deck of a ship is in {sec:deck}.

## Propellers near the surface {#sec:immersion}

\index{propeller!near the surface}\index{thrust loss}A propeller that comes near the surface draws in air. When it leaves the water, it pushes nothing. The program multiplies the thrust with the factor

$$ {#eq:immersion}
\beta_h = \begin{cases}
0 & h_s/R < -0.48\\
1 - 0.675\left(1 - 0.769\,h_s/R\right)^{1.258} & -0.48 \le h_s/R \le 1.3\\
1 & h_s/R > 1.3
\end{cases}
$$

$h_s$ is the depth of the shaft below the local surface in m, and $R$ is the radius of the propeller in m. The formula is from measurements of @minsaas1983 as given in equation (2.75) of @smogeli2006. The program computes the depth for each propeller at every step, with the waves and the motion of the hull. So the thrusters of a small boat lose their grip one after the other in steep waves ({fig:break_thrust}, left).

@@in breaking.py: immersion_factor, Breaking.apply; vehicles.py: Vehicle.set_immersion

@@fig break_thrust
Left: the factor of {eq:immersion}. Right: the range of an acoustic link as a function of the wind. The numbers are the ranges at a wind of 5 m/s.
@@

@@example
A propeller with its shaft exactly at the surface has 0.33 of its thrust. When the shaft is one radius deep, it has 0.89.
@@

## Sound in a rough sea {#sec:noise}

\index{acoustic range}\index{absorption of sound}Underwater robots talk with sound. The wind makes noise at the surface, and the listener needs a stronger signal. The program follows @lucani2008. The absorption of sound in sea water, in dB per km for a frequency $f$ in kHz, is the formula of Thorp:

$$ {#eq:thorp}
\alpha = \frac{0.11\,f^2}{1+f^2} + \frac{44\,f^2}{4100+f^2} + 2.75\times10^{-4} f^2 + 0.003
$$

Over a distance of $r$ metres the signal loses

$$ {#eq:transmission-loss}
TL(r) = 15\log_{10} r + \alpha\,\frac{r}{1000}
$$

in dB. The part of the noise that depends on the wind $w$ in m/s is $7.5\sqrt{w}$ dB. If a modem reaches the range $r_0$ at a wind of 5 m/s, the program finds the range $r$ in another wind from

$$ {#eq:acoustic-range}
TL(r) = TL(r_0) - 7.5\left(\sqrt{w} - \sqrt{5}\right)
$$

The frequency is 25 kHz without another entry. {fig:break_thrust} shows the range on the right. Swarms and the messages of the vehicles use this range, see {ch:swarms}.

@@in breaking.py: absorption, wind_noise, acoustic_range

@@example
At 25 kHz sea water takes 6.1 dB per km. A modem that reaches 1000 m at a wind of 5 m/s reaches 533 m at 10 m/s and 294 m at 15 m/s.
@@

Air bubbles stop the sound of a Doppler log and of an altimeter while a breaker passes. {ch:sensors} describes this.

## What you can change {#sec:breaking-options}

@@table breaking-options small
Entries of `surface_effects`. With `true` all of them have the default.

| Entry | Meaning | Unit | Default |
|---|---|---|---|
| `coefficient` | $C_b$ in {eq:breaker-force} | | 1 |
| `roller_length` | length of the roller in wave heights | | 4 |
| `foam_time` | time in which the foam fades | s | 3 |
| `softness` | width of the step in {eq:strength} | | 0.16 |
@@
