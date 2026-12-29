# Current

A current carries everything with it. A vehicle that floats without power moves with the water and does not feel it. A vehicle that wants to stay at its place must swim against it all the time. For a small robot a current of half a metre per second is already strong.

The simplest entry gives the speed in m/s and the direction to which the water flows:

```yaml
ocean:
  seabed_depth: 30
  current: {speed: 0.5, direction_to: 90, profile: power, sigma: 0.05}
```

Note the difference: a wind with 90 comes from the east, a current with 90 flows to the east. This is the usual convention in weather reports and in current tables.

## Current and depth {#sec:current-profile}

\index{current!profile}The seabed slows the water down. The entry `profile` tells how the current changes with the depth $z$. With `uniform`, the default, it is the same everywhere. With `power` it follows the power law

$$ {#eq:power-law}
U_c(z) = U_{c,0}\left(1-\frac{z}{h}\right)^{1/7}
$$

where $U_{c,0}$ is the current at the surface and $h$ is the water depth in m. The curve is nearly straight in the upper half and falls fast near the seabed. You can also give your own profile as a list of pairs. Each pair has a depth in m and a factor:

```yaml
  current:
    speed: 0.8
    direction_to: 200
    profile: [[0, 1.0], [15, 0.7], [16, 0.2], [40, 0.1]]
```

This example has a fast layer above slow water, as in a river mouth. {fig:current_profile} shows three other profiles. The entry `vertical` adds a steady flow downward in m/s.

@@in ocean.py: Current, Current.velocity, Current.shear

@@fig current_profile
Left: three currents in water of 30 m. Right: the current that waves of different periods feel, for the same three profiles.
@@

## Slow changes {#sec:current-noise}

\index{Gauss-Markov process}The current in nature is never quite steady. The entry `sigma` adds a slow random change, separately to north and to east. It is a Gauss-Markov process with the standard deviation $\sigma$ in m/s and the time constant $\tau$ in s. At every step $\Delta t$ the program sets

$$ {#eq:gauss-markov}
x_{n+1} = a\,x_n + \sqrt{1-a^2}\;\sigma\,\xi_n,\qquad a = e^{-\Delta t/\tau}
$$

where $\xi_n$ is a normal random number with mean 0 and standard deviation 1. The square root keeps the standard deviation at $\sigma$ for every step size. Without another entry $\tau$ is 300 s. The change is the same for all vehicles at the same time, and it follows the depth profile.

@@in ocean.py: GaussMarkov

## Current from the wind {#sec:wind-drift}

\index{current!driven by wind}Wind drags the upper water along. DNV gives a simple rule for this [@dnvc205, 4.1.4]. The surface moves with a part $k_w$ of the mean wind, and the current falls in a straight line to zero at a depth of 50 m:

$$ {#eq:wind-driven}
\vect{U}_w(z) = k_w\,\vect{U}_{10}\left(1-\frac{z}{d}\right),\qquad z < d
$$

DNV gives 0.015 to 0.03 for $k_w$. With `wind_driven: true` the program uses 0.02. You can also write the number itself. In water that is less than 50 m deep, the current ends at the seabed. So $d$ is the smaller one of 50 m and the water depth. This, and the direction exactly along the wind, are assumptions of the project. In nature the rotation of the earth turns the current away from the wind, and water piles up in front of a coast. Neither effect is in the model.

@@in ocean.py: Current.driven_by

@@example
A wind of 10 m/s from the south drives a current of 0.20 m/s to the north at the surface. In 30 m of water it is 0.10 m/s at half the depth.
@@

## The current of the tide {#sec:tidal-current}

\index{current!tidal}In a bay with a narrow mouth the tide makes the strongest current. The entry `tidal` adds it from harmonic constants. {ch:tide} explains the method. The current flows along one line: to the direction `direction_to` with the flood and back with the ebb. The program computes the new value every 5 s.

A tidal current flows along a line only in a channel. In open water it turns through all directions within a tide. The program has only the line.

## What waves feel {#sec:current-waves}

\index{current!and waves}A short wave moves only the upper layer of the water, so it feels only the current there. A long wave reaches deeper. The current that shifts the frequency of a wave in {eq:doppler} is a mean over the depth [@stewart1974; @kirby1989]:

$$ {#eq:kirby}
\tilde{\vect{U}} = \frac{2k}{\sinh 2kh}\int_0^h \vect{U}(z)\cosh\!\big(2k(h-z)\big)\,\dd z
$$

For the table of a profile the program computes the integral with 800 steps. For the straight line of the current from the wind it uses the exact result.

@@in ocean.py: Current.under_waves

@@example
A current with the power law has 0.50 m/s at the surface. A wave of 3 s in 30 m of water feels 0.497 m/s of it. A wave of 15 s feels 0.449 m/s.
@@

The waves keep the shift that belongs to the start of the run. A tidal current that turns later does not change them any more.

## What you can change {#sec:current-options}

@@table current-options small
Entries of `current` in a scenario.

| Entry | Meaning | Unit | Default |
|---|---|---|---|
| `speed` | current at the surface | m/s | 0 |
| `direction_to` | direction to which it flows | degrees | 0 |
| `vertical` | flow downward | m/s | 0 |
| `profile` | `uniform`, `power` or a list of pairs | | `uniform` |
| `sigma` | standard deviation of the slow changes | m/s | 0 |
| `tau` | time constant of the slow changes | s | 300 |
| `wind_driven` | `true` or the number $k_w$ | | off |
| `tidal` | harmonic constants, see {ch:tide} | | off |
@@
