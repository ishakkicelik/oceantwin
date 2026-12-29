# Waves

The surface of the sea looks irregular, but it can be described well by a sum of many simple waves. Each simple wave has its own height, length and direction. The program builds the sea from such a sum. The first part of this chapter tells how much energy each wave gets. The second part tells what the water does under the waves.

All waves here are linear waves. This means that the height of a wave is small compared with its length. The crests and the troughs of a linear wave have the same shape, and waves pass through each other without a change. Real waves have sharper crests. {ch:limits} says what this means for the results.

A scenario gives the waves in one of two ways:

```yaml
ocean:
  waves: {hs: 1.5, tp: 6, direction_from: 250}   # height and period known
```

```yaml
ocean:
  wind: {speed: 9, direction_from: 250}
  waves: {fetch: 40000}                          # the wind makes the waves
```

## Height and period {#sec:hs-tp}

\index{significant height}\index{peak period}Two numbers describe a sea state. The significant height $H_s$ is about the mean of the highest third of all waves. The program uses the exact definition of today: $H_s$ is four times the standard deviation of the surface. The peak period $T_p$ is the period of the waves that carry the most energy. The peak frequency in rad/s is $\omega_0 = 2\pi/T_p$.

A spectrum $S(\omega)$ tells how the energy is shared among the frequencies. Its unit is m² s. The area under the curve is the variance of the surface, so

$$ {#eq:hs}
H_s = 4\sqrt{\int_0^\infty S(\omega)\,\dd\omega}
$$

## The spectra {#sec:spectra}

The program has three spectra. The entry `spectrum` chooses one of them. All three are the ones of the function `waveSpectrum.m` in the Marine Systems Simulator [@mss2026], and a test compares them with it.

\index{JONSWAP spectrum}**JONSWAP.** This is the default. It comes from measurements in the North Sea [@hasselmann1973] and belongs to a sea that is still growing. It has a high and narrow peak:

$$ {#eq:jonswap}
\begin{aligned}
S(\omega) &= (1-0.287\ln\gamma)\;\alpha\,g^2\omega^{-5}
\exp\!\left[-\frac54\left(\frac{\omega_0}{\omega}\right)^4\right]\gamma^{\,b}\\
\alpha &= \frac{5}{16}\,\frac{H_s^2\,\omega_0^4}{g^2},\qquad
b = \exp\!\left[-\frac{(\omega-\omega_0)^2}{2\,\sigma^2\omega_0^2}\right]
\end{aligned}
$$

with $\sigma = 0.07$ for $\omega < \omega_0$ and $\sigma = 0.09$ above. The acceleration of gravity is $g = 9.81$ m/s² in all formulas of the sea. The peak factor $\gamma$ is 3.3 without another entry. You can set it with `options: {gamma: 2}`. With `gamma: null` the program takes it from the steepness of the sea as DNV does. It uses $k = T_p/\sqrt{H_s}$, with the period in s and the height in m. Then $\gamma$ is 5 for $k \le 3.6$, $\exp(5.75 - 1.15\,k)$ up to $k = 5$, and 1 above.

\index{Pierson-Moskowitz spectrum}**Pierson-Moskowitz.** This is the spectrum of a sea that no longer grows [@pierson1964]. The program uses the form with height and period:

$$ {#eq:pm}
S(\omega) = \frac{123\,H_s^2}{T_z^4}\;\omega^{-5}\exp\!\left(-\frac{495}{T_z^4\,\omega^4}\right),\qquad T_z = 0.710\,T_p
$$

$T_z$ is the mean period between two upward crossings of the still water line, in s.

\index{Torsethaugen spectrum}**Torsethaugen.** Often an old swell and a new wind sea exist at the same time. This spectrum has two peaks and was made for the Norwegian Sea [@torsethaugen1996]. {sec:torsethaugen} has its formulas. {fig:wave_spectra} compares the three spectra.

@@in ocean.py: jonswap, pierson_moskowitz, torsethaugen, SPECTRA

@@fig wave_spectra
Left: two spectra with the same height and the same peak period. The areas under both curves are equal. Right: the spectrum of Torsethaugen has a main peak and a second, lower one.
@@

A scenario can also have a list of several sea states. Each has its own height, period, direction and spectrum, and the program adds them. This is the best way to describe a swell from the west and a wind sea from the north:

```yaml
ocean:
  waves:
    - {hs: 1.2, tp: 13, direction_from: 270, spreading: 8}
    - {hs: 0.6, tp: 4, direction_from: 10}
```

## Waves that the wind makes {#sec:wind-sea}

\index{fetch}\index{wave growth}Wind needs distance and time to raise waves. The distance over open water is called the fetch $F$, in m. The program uses the laws from the JONSWAP measurements [@hasselmann1973] in the form of @stewart2008:

$$ {#eq:fetch}
H_s = 4\sqrt{1.67\times10^{-7}\;\frac{U_{10}^2}{g}\,F},\qquad
\omega_0 = 22\left(\frac{g^2}{U_{10}\,F}\right)^{1/3}
$$

Three limits stop the growth.

*The sea is fully grown.* At some point the waves travel as fast as the wind and take no more energy. After @pierson1964, as given by Stewart, this happens at

$$ {#eq:full}
H_s = 0.22\,\frac{U_{10}^2}{g},\qquad T_p = 2\pi\,\frac{1.026\,U_{10}}{0.877\,g}
$$

*The wind began only a short time ago.* The @cem2 gives the fetch that leads to the same waves as a wind of the duration $t$ in s:

$$ {#eq:duration}
F_t = 5.23\times10^{-3}\left(\frac{g\,t}{u_*}\right)^{3/2}\frac{u_*^2}{g},\qquad
u_* = U_{10}\sqrt{0.001\,(1.1+0.035\,U_{10})}
$$

$u_*$ is the friction velocity in m/s. The program takes the smaller one of $F$ and $F_t$.

*The water is shallow.* The same manual limits the period to

$$ {#eq:growth-depth}
T_p \le 9.78\sqrt{h/g}
$$

where $h$ is the water depth in m. When this limit acts, the height becomes the height that belongs to the limited period in {eq:fetch}. The height is also never more than $0.6\,h$. {fig:wave_growth} shows the growth for three winds.

@@in ocean.py: wind_sea

@@fig wave_growth
Waves made by three winds. The curves become flat where the sea is fully grown.
@@

@@example
A wind of 10 m/s over 20 km of open water gives waves of 0.74 m with a peak period of 3.6 s. Over 100 km it gives 1.65 m and 6.2 s. If the same wind has blown for only three hours, the waves reach 0.56 m and 3.0 s, however long the fetch is. The fully grown sea of this wind has 2.24 m and 7.5 s.
@@

The program can also read a measured sea. The entry `ndbc_file` names a text file of a buoy of the National Data Buoy Center. The function takes height, period and direction of the waves and the wind from the most recent row, or from the row given with `ndbc_time`. The buoy reports the strongest gust. The program takes the difference between this gust and the mean wind as three standard deviations.

@@in ocean.py: read_ndbc, Ocean.from_config

## From the spectrum to single waves {#sec:components}

\index{wave components}The program cuts the spectrum into $N$ bands and makes one wave from each. $N$ is 60 without another entry. The amplitude of wave $i$ is

$$ {#eq:amplitude}
a_i = \sqrt{2\int_{\text{band } i} S(\omega)\,\dd\omega}
$$

and its frequency $\omega_i$ is a random one inside the band. The bands do not have the same width. If they had, only about ten waves near the peak would carry the whole sea, and the highest waves would be too low. If all bands had the same energy, there would be too few short waves. The program goes the middle way: half of the rule gives equal energy, the other half gives equal width. The bands cover the range from $0.45\,\omega_0$ to $4\,\omega_0$. At the end all amplitudes are scaled so that the sea has exactly the height $H_s$.

\index{spreading of waves}Waves do not all run in one direction. The angle $\mu$ between a wave and the mean direction follows the distribution

$$ {#eq:spreading}
D(\mu) \propto \cos^{s}\mu,\qquad -\frac{\pi}{2} \le \mu \le \frac{\pi}{2}
$$

The exponent $s$ is the entry `spreading`. Its default is 2, which is a wide spread for a wind sea. A swell has nearly parallel crests, so a value of 8 or more is a better choice. With `spreading: 0` all waves run in the same direction. The program does not draw the angles at random. It walks through the distribution with steps of the golden ratio, 0.618 of the whole range. So waves with neighbouring frequencies get very different directions, and every part of the spectrum still has the right mean direction.

The surface is then the sum

$$ {#eq:elevation}
\zeta(n,e,t) = \sum_{i=1}^{N} a_i\cos\theta_i,\qquad
\theta_i = k_i\,(n\cos\beta_i + e\sin\beta_i) - \omega_{e,i}\,t + \varphi_i
$$

$\zeta$ is the height of the surface above the still water in m, positive up. $n$ and $e$ are the position to north and east in m. $\beta_i$ is the direction in which the wave runs, $k_i$ is its wave number in rad/m and $\varphi_i$ is a random phase. The frequency $\omega_{e,i}$ is nearly the same as $\omega_i$. {sec:doppler} explains the difference. {fig:wave_components} shows the waves of one sea and their sum.

@@in ocean.py: SeaState, WaveField, WaveField._spread, WaveField.elevation

@@fig wave_components
Left: the waves that make a sea with a height of 2 m and a period of 8 s. The area of each point shows the energy of the wave. Right: the surface at one place, the sum of all these waves.
@@

The random numbers follow from the entry `seed` of the scenario. The same seed always gives the same sea. This is useful when you compare two controllers. A test runs twelve seas of three hours each. The significant height is right within 1 %, and the highest wave lies between 0.87 and 1.0 of the value that the distribution of Rayleigh gives. Measured seas also lie a little below this value.

A sea cannot be steeper than its waves can carry. When $2\pi H_s/(g\,T_p^2)$ is more than 0.075, the program gives a warning and names a period that is long enough. At this value the highest wave of the sea, about $1.9\,H_s$, would be steeper than 1/7, which is the limit of a single wave. Waves of 2 m need a period of at least 4.1 s.

## Wave length and depth {#sec:dispersion}

\index{dispersion relation}Long waves run faster than short waves. The length $L = 2\pi/k$ follows from the frequency and the depth through the dispersion relation

$$ {#eq:dispersion}
\omega^2 = g\,k\tanh(k\,h)
$$

In deep water the last term is 1, and a wave of the period $T$ has the length $gT^2/2\pi$. When the depth is less than about half a wave length, the wave feels the seabed ({fig:wave_depth}). It becomes shorter and slower, and its period stays the same. The equation cannot be solved for $k$ directly. The program uses the method of Newton until the change is below $10^{-14}$.

@@in ocean.py: wave_number

@@fig wave_depth
Left: the length of waves with periods of 4, 8 and 12 s. Right: the largest velocity of the water under a wave with an amplitude of 1 m and a period of 8 s.
@@

@@example
A wave of 8 s is 99.9 m long in deep water. In water of 10 m depth it is 70.9 m long. A wave of 4 s is 25.0 m long in deep water, and 24.7 m in 10 m of water. It hardly feels the seabed.
@@

## The water under the waves {#sec:orbital}

\index{orbital velocity}The water does not travel with the wave. In deep water each small part of it moves in a circle. Near the seabed the circle becomes a flat ellipse. The velocity decreases with the depth, so a robot that dives deep enough has calm water. At the depth $z$ below the still water the velocity to north, to east and down is

$$ {#eq:orbital}
\begin{aligned}
u_n &= \sum_i a_i\,\omega_i\cos\beta_i\;\frac{\cosh k_i(h-z)}{\sinh k_i h}\,\cos\theta_i\\
u_e &= \sum_i a_i\,\omega_i\sin\beta_i\;\frac{\cosh k_i(h-z)}{\sinh k_i h}\,\cos\theta_i\\
w &= -\sum_i a_i\,\omega_i\;\frac{\sinh k_i(h-z)}{\sinh k_i h}\,\sin\theta_i
\end{aligned}
$$

In deep water both fractions become $e^{-k_i z}$. Above the still water line the program uses the values of $z = 0$. The code writes the fractions with exponential functions only, because $\cosh$ and $\sinh$ get too large for a computer when the water is very deep.

A force on a body in moving water depends also on the acceleration of the water. The function therefore returns three things: the velocity, its rate of change at a fixed place and its nine derivatives in space. The rate of change is the derivative of {eq:orbital} with respect to the time, with the frequency $\omega_{e,i}$. {ch:motion} shows how the vehicles use these values. Large ships do not use the velocity at one point. They use the mean over the hull, see {ch:seakeeping}.

@@in ocean.py: WaveField.flow, WaveField.at, Ocean.flow

@@example
A wave of 1 m amplitude and 8 s moves the water at the surface with 0.79 m/s in deep water. At a depth of 10 m it is still 0.42 m/s. If the seabed is at 10 m, the water moves with 1.11 m/s at the surface and with 0.78 m/s forward and back along the seabed.
@@

## Waves on a current {#sec:doppler}

\index{Doppler shift}\index{encounter frequency}A current carries the waves along. Someone at a fixed place then counts more crests per minute if the current runs with the waves, and fewer if it runs against them. The frequency at a fixed place is

$$ {#eq:doppler}
\omega_{e} = \omega + \vect{k}\cdot\vect{U}
$$

$\vect{U}$ is the current that the wave feels. If the current changes with the depth, a short wave feels only the upper layer and a long wave feels the deeper water too. {sec:current-waves} gives the formula for this mean.

The program keeps the wave length and the height of the waves when it adds a current. In nature a current against the waves also makes them shorter and higher. This effect is not in the model.

@@example
A wave with a period of 4 s arrives every 3.4 s when a current of 1 m/s runs with it. When the same current runs against it, it arrives every 4.8 s.
@@

## The spectrum of Torsethaugen {#sec:torsethaugen}

This section gives the full set of formulas for readers who need them. The height is in m and the periods are in s. The limit between wind sea and swell is $T_f = 6.6\,H_s^{1/3}$. Two helpers are

$$
n = 0.5\sqrt{H_s} + 3.2,\qquad
\Gamma_p(H,T) = 35\left(1+3.5\,e^{-H_s}\right)\left(\frac{2\pi H}{g\,T^2}\right)^{0.857}
$$

The spectrum is the sum of a wind part and a swell part. Each part has a height $H$, a period $T$, a shape number $M$ and a peak factor $\gamma$. {tab:torsethaugen} gives them.

@@table torsethaugen small
The two parts of the spectrum of Torsethaugen. The left column is for a wind sea with some swell, the right column for a swell with some wind sea.

| | $T_p < T_f$ | $T_p \ge T_f$ |
|---|---|---|
| $\varepsilon$, at most 1 | $(T_f - T_p)/(T_f - 2\sqrt{H_s})$ | $(T_p - T_f)/(25 - T_f)$ |
| $r$ | $0.7 + 0.3\,e^{-(\varepsilon/0.5)^2}$ | $0.6 + 0.4\,e^{-(\varepsilon/0.3)^2}$ |
| height of the wind part | $r H_s$ | $\sqrt{1-r^2}\,H_s$ |
| height of the swell part | $\sqrt{1-r^2}\,H_s$ | $r H_s$ |
| period of the wind part $T_w$ | $T_p$ | $\left[G_0(M_w) H_w^2/(16\,s_4\,0.4^n)\right]^{1/(n-1)}$ |
| period of the swell part | $T_f + 2$ | $T_p$ |
| $M$ of the wind part $M_w$ | 4 | $4\,(1 - 0.7\,e^{-H_s/3})$ |
| $M$ of the swell part | 4 | 4 |
| $\gamma$ of the wind part | $\Gamma_p(H_w, T_p)$ | 1 |
| $\gamma$ of the swell part | 1 | $\Gamma_p(H_s, T_f)\,(1 + 6\varepsilon)$ |
@@

The limit of 1 for $\varepsilon$ is from @torsethaugen2004. It matters for a sea that is steeper or longer than those from which the spectrum was made. In the table $H_w$ is the height of the wind part and $s_4 = 0.08\,(1 - e^{-H_s/3})$. With $x = \omega T/2\pi$ each part is

$$ {#eq:torsethaugen}
S(\omega) = \frac{H^2\,T}{16\cdot 2\pi}\,G_0\,A_\gamma\,x^{-n}\exp\!\left(-\frac{n}{M}\,x^{-M}\right)\gamma^{\,b},\quad
b = \exp\!\left[-\frac{(x-1)^2}{2\sigma^2}\right]
$$

with the same $\sigma$ as in JONSWAP and

$$
\begin{aligned}
G_0(M) &= \left[\frac1M\left(\frac nM\right)^{-(n-1)/M}\,\Gamma\!\left(\frac{n-1}{M}\right)\right]^{-1},\qquad
A_\gamma = \frac{1 + f_1\,(\ln\gamma)^{f_2}}{\gamma}\\
f_1 &= 4.1\left(n - 2M^{0.28} + 5.3\right)^{\,0.96 - 1.45\,M^{0.1}}\\
f_2 &= \left(2.2\,M^{-3.3} + 0.57\right) n^{\,0.53 - 0.58\,M^{0.37}} + 0.94 - 1.04\,M^{-1.9}
\end{aligned}
$$

$\Gamma$ is the gamma function.

## What you can change {#sec:wave-options}

@@table wave-options small
Entries of one sea state under `waves`. Give either `hs` and `tp` or `fetch`.

| Entry | Meaning | Unit | Default |
|---|---|---|---|
| `hs` | significant height | m | |
| `tp` | peak period | s | |
| `fetch` | open water in front of the scene, the wind makes the waves | m | |
| `duration` | time since the wind began, only with `fetch` | s | no limit |
| `direction_from` | direction from which the waves come | degrees | 0, or the wind |
| `spectrum` | `jonswap`, `pierson_moskowitz` or `torsethaugen` | | `jonswap` |
| `spreading` | exponent of {eq:spreading} | | 2 |
| `components` | number of waves | | 60 |
| `options` | settings of the spectrum, for example `gamma` | | |
@@

More components give a finer sea and a slower program. The value of 60 is enough for the motion of vehicles. The Gazebo picture adds shorter waves for the eye, but these do not act on the vehicles.
