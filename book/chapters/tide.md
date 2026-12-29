# Tide

The moon and the sun pull on the sea. The water level at a coast rises and falls once or twice a day, and in narrow places the water runs in and out with it. The heights and the times are different at every place, but they repeat in a regular way. For more than a hundred years people have used this to print tide tables. The program uses the same method.

## A sum of cosines {#sec:tide-method}

\index{tide}\index{harmonic constants}\index{constituent}The tide is a sum of cosine waves, which are called constituents. Each belongs to a regular motion of the moon or the sun. The largest one is usually M2, the moon that passes twice a day with a period of 12.42 h. The height of the water at the time $t$ is

$$ {#eq:tide}
h(t) = h_0 + \sum_j f_j\,H_j\cos\!\left(V_j(t) + u_j - g_j\right)
$$

$H_j$ and $g_j$ are the harmonic constants of the place: the amplitude in m and the phase in degrees against Greenwich. They come from years of measurements with a tide gauge, and nobody can compute them from the moon alone, because they depend on the shape of the whole ocean basin. The other three terms are astronomy. $V_j$ is the angle of the constituent at Greenwich. $f_j$ and $u_j$ are small corrections that come from the slow turn of the orbit of the moon. $h_0$ is the mean. For a tidal current the same formula gives the speed in m/s along the main direction, positive with the flood.

@@in tide.py: Tide, WAVES, SUMS

## Where the sun and the moon are {#sec:astronomy}

The angle $V$ of a constituent is made from five angles in degrees:

$$ {#eq:tide-argument}
V = n_T\,T + n_s\,s + n_h\,h + n_p\,p + n_{p_1}\,p_1 + c
$$

$T$ is the hour angle of the mean sun. It is 180° plus 15° for each hour of the day in UTC. $s$ is the mean longitude of the moon and $h$ that of the sun. $p$ is the longitude of the perigee of the moon, the place of its orbit where it is closest to the earth, and $p_1$ is the same for the sun. The whole numbers $n$ and the constant $c$ are in {tab:constituents}. The longitudes are those of @meeus1998. With $c_T$ as the time in centuries of 36525 days since noon of 1 January 2000,

$$ {#eq:longitudes}
\begin{aligned}
s &= 218.3164477 + 481267.88123421\,c_T - 0.0015786\,c_T^2\\
h &= 280.46646 + 36000.76983\,c_T + 0.0003032\,c_T^2\\
p &= 83.3532465 + 4069.0137287\,c_T - 0.0103200\,c_T^2\\
p_1 &= 282.93735 + 1.71946\,c_T\\
N &= 125.0445479 - 1934.1362891\,c_T + 0.0020754\,c_T^2
\end{aligned}
$$

$N$ is the longitude of the node of the moon, the point where its orbit crosses the orbit of the sun. It goes once around in 18.6 years.

@@in tide.py: astronomy, speed, utc

The speed of a constituent is the change of $V$ in one hour. The program computes the angle once for the start and then lets it grow with this speed.

Shallow water adds constituents with shorter periods. They are sums of the ones in the table, and so are their angles. Their factor is the product of the single factors. The program knows M4 = 2 M2, M6 = 3 M2, M8 = 4 M2, S4 = 2 S2, S6 = 3 S2, MN4 = M2 + N2, MS4 = M2 + S2, MK3 = M2 + K1, 2MK3 = 2 M2 − K1, 2SM2 = 2 S2 − M2.

@@table constituents small
The constituents of the program with the numbers of {eq:tide-argument}. The column *factor of* names the constituent in {tab:node-factors} that gives $f$ and $u$. A dash means $f = 1$ and $u = 0$.

| Name | $T$ | $s$ | $h$ | $p$ | $p_1$ | $c$ (°) | factor of | speed (°/h) | period (h) |
|---|--:|--:|--:|--:|--:|--:|---|--:|--:|
| M3 | 3 | −3 | 3 | 0 | 0 | 0 | M3 | 43.4762 | 8.28 |
| K2 | 2 | 0 | 2 | 0 | 0 | 0 | K2 | 30.0821 | 11.97 |
| R2 | 2 | 0 | 1 | 0 | −1 | 180 | – | 30.0411 | 11.98 |
| S2 | 2 | 0 | 0 | 0 | 0 | 0 | – | 30.0000 | 12.00 |
| T2 | 2 | 0 | −1 | 0 | 1 | 0 | – | 29.9589 | 12.02 |
| L2 | 2 | −1 | 2 | −1 | 0 | 180 | L2 | 29.5285 | 12.19 |
| LAM2 | 2 | −1 | 0 | 1 | 0 | 180 | M2 | 29.4556 | 12.22 |
| M2 | 2 | −2 | 2 | 0 | 0 | 0 | M2 | 28.9841 | 12.42 |
| NU2 | 2 | −3 | 4 | −1 | 0 | 0 | M2 | 28.5126 | 12.63 |
| N2 | 2 | −3 | 2 | 1 | 0 | 0 | M2 | 28.4397 | 12.66 |
| MU2 | 2 | −4 | 4 | 0 | 0 | 0 | M2 | 27.9682 | 12.87 |
| 2N2 | 2 | −4 | 2 | 2 | 0 | 0 | M2 | 27.8954 | 12.91 |
| OO1 | 1 | 2 | 1 | 0 | 0 | −90 | OO1 | 16.1391 | 22.31 |
| J1 | 1 | 1 | 1 | −1 | 0 | −90 | J1 | 15.5854 | 23.10 |
| K1 | 1 | 0 | 1 | 0 | 0 | −90 | K1 | 15.0411 | 23.93 |
| S1 | 1 | 0 | 0 | 0 | 0 | 0 | – | 15.0000 | 24.00 |
| P1 | 1 | 0 | −1 | 0 | 0 | 90 | – | 14.9589 | 24.07 |
| M1 | 1 | −1 | 1 | 1 | 0 | −90 | M1 | 14.4967 | 24.83 |
| O1 | 1 | −2 | 1 | 0 | 0 | 90 | O1 | 13.9430 | 25.82 |
| RHO | 1 | −3 | 3 | −1 | 0 | 90 | O1 | 13.4715 | 26.72 |
| Q1 | 1 | −3 | 1 | 1 | 0 | 90 | O1 | 13.3987 | 26.87 |
| 2Q1 | 1 | −4 | 1 | 2 | 0 | 90 | O1 | 12.8543 | 28.01 |
| MF | 0 | 2 | 0 | 0 | 0 | 0 | MF | 1.0980 | 327.86 |
| MSF | 0 | 2 | −2 | 0 | 0 | 0 | MSF | 1.0159 | 354.37 |
| MM | 0 | 1 | 0 | −1 | 0 | 0 | MM | 0.5444 | 661.31 |
| SSA | 0 | 0 | 2 | 0 | 0 | 0 | – | 0.0821 | 4382.91 |
| SA | 0 | 0 | 1 | 0 | 0 | 0 | – | 0.0411 | 8765.81 |
@@

## The 18.6 years {#sec:nodes}

\index{node factor}The orbit of the moon is tilted by 5.145° against the orbit of the sun. The direction of this tilt turns once in 18.6 years. In some years the moon therefore goes farther north and south than in others, and the daily tides are stronger. The factors $f$ and the angles $u$ describe this. The formulas are those of @schureman1958, which NOAA uses, too.

First the program computes the angle $I$ between the orbit of the moon and the equator, and two helpers $\nu$ and $\xi$. With $\omega = 23.452°$ and $i = 5.145°$,

$$ {#eq:schureman}
\begin{aligned}
\cos I &= \cos i\cos\omega - \sin i\sin\omega\cos N\\
\tan a &= \frac{\cos\frac12(\omega-i)}{\cos\frac12(\omega+i)}\tan\frac N2,\qquad
\tan b = \frac{\sin\frac12(\omega-i)}{\sin\frac12(\omega+i)}\tan\frac N2\\
\nu &= a - b,\qquad \xi = N - a - b
\end{aligned}
$$

{tab:node-factors} has the factors of the main constituents.

@@table node-factors small
Factors $f$ and angles $u$ of the constituents of the moon.

| Name | $f$ | $u$ |
|---|---|---|
| M2 | $\cos^4\frac I2 \,/\, 0.9154$ | $2\xi - 2\nu$ |
| O1 | $\sin I\cos^2\frac I2 \,/\, 0.3800$ | $2\xi - \nu$ |
| K1 | $\sqrt{0.8965\sin^2 2I + 0.6001\sin 2I\cos\nu + 0.1006}$ | $-\nu'$ |
| K2 | $\sqrt{19.0444\sin^4 I + 2.7702\sin^2 I\cos 2\nu + 0.0981}$ | $-2\nu''$ |
| M3 | $\cos^6\frac I2 \,/\, 0.8758$ | $3\xi - 3\nu$ |
| J1 | $\sin 2I \,/\, 0.7214$ | $-\nu$ |
| OO1 | $\sin I\sin^2\frac I2 \,/\, 0.0164$ | $-2\xi - \nu$ |
| MF | $\sin^2 I \,/\, 0.1578$ | $-2\xi$ |
| MM | $\left(\frac23 - \sin^2 I\right)/\, 0.5021$ | 0 |
@@

In the table

$$
\tan\nu' = \frac{\sin 2I\sin\nu}{\sin 2I\cos\nu + 0.3347},\qquad
\tan 2\nu'' = \frac{\sin^2 I\sin 2\nu}{\sin^2 I\cos 2\nu + 0.0727}
$$

MSF has the factor of M2 and the angle of M2 with the other sign. L2 and M1 depend also on the perigee. With $P = p - \xi$ and $t = \tan^2\frac I2$,

$$ {#eq:l2m1}
\begin{aligned}
f_{L2} &= f_{M2}\sqrt{1 - 12\,t\cos 2P + 36\,t^2}\\
u_{L2} &= u_{M2} - \arctan\frac{\sin 2P}{1/(6t) - \cos 2P}\\
f_{M1} &= f_{O1}\sqrt{\tfrac14 + \tfrac32\,\kappa\cos 2P + \tfrac94\,\kappa^2},\qquad \kappa = \frac{\cos I}{\cos^2\frac I2}\\
u_{M1} &= \xi - \nu + \arctan\!\left(\frac{5\cos I - 1}{7\cos I + 1}\tan P\right) - p
\end{aligned}
$$

@@in tide.py: node_factors

The factors change very slowly, as {fig:tide_factors} shows. The program computes them once for the start of the run.

@@fig tide_factors
Left: the factor $f$ of three constituents over 20 years. Right: the eight largest amplitudes at San Francisco. Data: NOAA CO-OPS.
@@

@@example
In 2025 the factor of O1 was 1.18, and in 2034 it will be 0.81. The daily tide of the moon is then almost a third weaker than in 2025. The factor of M2 goes the other way, from 0.96 to 1.04.
@@

## Compared with NOAA {#sec:tide-check}

\index{NOAA CO-OPS}The project has the harmonic constants of three tide gauges and two current stations of NOAA, see {ch:mapdata}. NOAA also publishes its own predictions for these stations [@coops]. The file `test/data/noaa_tides.csv` has 48 hourly values from 1 July 2026. {fig:tide_noaa} shows both. The largest difference in this figure is 0.4 cm for the tide and 0.4 cm/s for the current. The test allows 1.2 cm and 1 cm/s for the three places.

@@fig tide_noaa
Tide above mean sea level and tidal current along the main direction, for two days in July 2026. The lines are the program, the points are the predictions of NOAA.
@@

This comparison shows that the program does the same mathematics as NOAA. It does not show how the sea will really behave. Wind and air pressure also move the water level, and no harmonic constant knows the weather. A storm can push the water at a coast far above the prediction.

## How a scenario uses the tide {#sec:tide-use}

At one of the three real places you only write the name of the place and the time. The program then sets the water level of the map and the current:

```yaml
place: golden_gate
time: 2027-07-15 14:00
```

The water level is the one of the start and stays the same during the run. The current goes on with the time. For your own place you can give the constants of the current in the scenario:

```yaml
ocean:
  current:
    tidal:
      time: 2027-07-15 14:00
      direction_to: 70          # direction of the flood in degrees
      mean: 0.05                # m/s
      constants: {M2: [0.62, 211], K1: [0.21, 98], O1: [0.14, 85]}
```

Each constituent has its amplitude in m/s and its phase in degrees against Greenwich.
