# Sensors

A real robot does not know where it is. It has a few instruments, each with its own error, and it must work out the rest. A program for such a robot is only tested well when it gets the same kind of data. So the simulator gives every vehicle a set of sensors with noise, limited range and gaps.

## How a sensor works in the program {#sec:sensor-rate}

\index{sensor!rate}Every sensor has a `rate` in Hz. At its own times it reads the true state of the vehicle, adds the errors and gives the result. Between two readings there is nothing. All sensors can have a `dropout`, the probability that a reading is lost, and a `latency`, the time in s that the reading needs on its way. Each sensor has its own random numbers. They come from the seed of the scenario, so the same seed gives the same noise.

\index{noise!of a sensor}The noise is Gaussian. The number in the settings is the standard deviation of one reading. A new random number is drawn each time, so the noise has no memory. Real instruments also drift slowly. Only the IMU has this in a simple form, as a constant bias.

\index{sensor!suite}Each type of vehicle has the usual set of the sensors in {tab:sensor-defaults}. An ROV has `imu`, `ahrs`, `pressure` and `dvl`. An AUV has the same and `gnss` for the time at the surface. Boats and ships have `imu`, `ahrs` and `gnss`, and a ship has an AIS receiver, too. A scenario changes the numbers, adds a sensor or removes one:

```yaml
vehicles:
  - name: rov
    model: bluerov2_heavy
    sensors:
      dvl: {noise: 0.005, rate: 8}
      usbl: {noise: 0.1, rate: 1.0}
      sonar: {}
      gnss: false
```

@@table sensor-defaults small
The navigation sensors and their settings without an entry in the scenario. The numbers are typical orders of magnitude for small vehicles. They do not describe one product.

| Name | Measures | Rate (Hz) | Noise and limits |
|:--|:--|--:|:--|
| `imu` | acceleration and turn rate | 50 | 0.02 m/s² and 0.002 rad/s; bias with a standard deviation of 0.02 m/s² and 0.0005 rad/s |
| `ahrs` | roll, pitch and heading | 50 | 0.005 rad, 0.005 rad and 0.015 rad |
| `pressure` | pressure, from it the depth | 10 | 100 Pa, about 1 cm |
| `dvl` | velocity over the ground, height above it | 5 | 0.01 m/s, works from 0.2 to 50 m above the ground |
| `gnss` | position and velocity at the surface | 1 | 0.8 m and 0.05 m/s, works to a depth of 0.2 m |
| `usbl` | position relative to a transceiver | 0.5 | {eq:usbl}, range 500 m, 5 % lost, 0.5 s late |
@@

@@in sensors.py: Sensors, Sensors.measure, DEFAULTS, SUITES

## What the navigation sensors measure {#sec:nav-sensors}

\index{IMU}**IMU.** An accelerometer does not feel gravity itself. It feels the force that holds it against gravity. For a vehicle at rest it shows 9.81 m/s² upward. The program computes the reading at the origin of the vehicle as

$$ {#eq:imu}
\begin{aligned}
\vect f &= \dot{\vect v} + \vect\omega\times\vect v - \mat R^{T}\,[0,\,0,\,g]^{T} + \vect b_a + \sigma_a\,\vect n\\
\vect\omega_m &= \vect\omega + \vect b_g + \sigma_g\,\vect n
\end{aligned}
$$

with the velocity $\vect v$ in m/s and the turn rate $\vect\omega$ in rad/s, both in body axes, and the rotation $\mat R$ from body axes to north, east, down ({ch:axes}). $\vect n$ stands for new random numbers with the standard deviation 1. The two biases $\vect b_a$ and $\vect b_g$ are drawn once at the start of a run and then stay constant.

\index{AHRS}**AHRS.** It gives the three Euler angles with noise. The entry `heading_bias` in rad adds a constant error to the heading, like a compass that was not calibrated.

\index{pressure sensor}**Pressure.** The pressure is $p = 101\,325 + \rho g z$ in Pa at the depth $z$ in m below the calm water. The pressure of the waves is not in it. The depth comes back from the same formula.

\index{DVL}**Doppler log (DVL).** It gives the velocity over the ground in body axes and the height above the ground. When a breaker passes over the hull, bubbles stop the sound and there is no reading.

\index{GNSS}**GNSS.** It gives the position and the velocity, north and east. An underwater vehicle gets it only when it is less than 0.2 m below the local surface. For ROS 2 the position becomes latitude and longitude with the shape of the earth after WGS 84. For the north and east distances $N$ and $E$ in m from the origin at the latitude $\varphi_0$,

$$ {#eq:geodetic}
\varphi = \varphi_0 + \frac{N\,w^3}{a(1-e^2)},\qquad
\lambda = \lambda_0 + \frac{E\,w}{a\cos\varphi_0},\qquad
w = \sqrt{1-e^2\sin^2\varphi_0}
$$

in radians, with $a$ = 6 378 137 m and $e^2$ = 0.00669438. The formula treats the scene as flat. This is fine for a map of some kilometres.

\index{USBL}**USBL.** A ship or a buoy with a transceiver measures the direction and the distance to a transponder on the vehicle. The error grows with the distance $r$ in m:

$$ {#eq:usbl}
\sigma = \sqrt{\sigma_0^2 + (k\,r)^2}
$$

with $\sigma_0$ = 0.5 m and $k$ = 0.005. The transceiver is at the point `reference`, which is 1 m below the origin when nothing else is written. The name of another vehicle is also possible. The transceiver then moves with this vehicle. The reading arrives 0.5 s late.

@@example
At a distance of 200 m the error of one USBL reading has a standard deviation of $\sqrt{0.5^2 + 1.0^2}$ = 1.1 m in each direction. A DVL with 0.01 m/s gives a position by adding up the velocity. After one minute at 5 Hz the random part of its error is only about 0.03 m. The two complement each other: the DVL is precise for a short time, and the USBL does not drift.
@@

@@in sensors.py: Sensors._imu, Sensors._ahrs, Sensors._pressure, Sensors._dvl, Sensors._gnss, Sensors._usbl, ned_to_geodetic

## Sensors that see the surroundings {#sec:ray-sensors}

\index{sonar}\index{lidar}\index{radar}\index{multibeam}\index{altimeter}Altimeter, sonar, multibeam, lidar and radar send rays into the scene. {sec:ray-casting} explains how a ray finds the ground, a structure or another vehicle. The result has the range of each ray, its direction, and the points of all echoes.

@@table ray-sensors small
Sensors with rays. They are in a vehicle only when the scenario names them.

| Name | Pattern | Rate (Hz) | Rays | Range (m) | Noise (m) |
|:--|:--|--:|--:|--:|--:|
| `altimeter` | one ray down | 5 | 1 | 100 | 0.02 |
| `sonar` | flat fan ahead, 120° | 2 | 96 | 40 | 0.03 |
| `multibeam` | fan across the track, 120° | 2 | 96 | 150 | 0.03 |
| `lidar` | 8 rings within 30°, all round | 5 | 8 x 180 | 100 | 0.03 |
| `radar` | flat, all round | 0.4 | 360 | 3000 | 3 |
@@

The entries `beams`, `fov`, `max_range`, `tilt` (sonar) and `position` change the pattern. The first three have the plain meaning, and `position` is the place on the vehicle in body axes. Without it the lidar stands above the deck, the radar above the lidar, the sonar at the bow and the others at the bottom of the hull. The radar has a level platform, so roll and pitch do not move its picture. {fig:sensor_rays} shows one turn of the radar and one ping of the multibeam sonar. Sound stays below the surface, and light and radar waves stay above it. While a breaker passes, bubbles stop the altimeter and both sonars, too.

\index{AIS}**AIS.** The receiver gives position, course, speed, heading, length and beam of all surface vehicles within 20 km, every 5 s and without an error.

\index{sonar!range in noise}With `surface_effects: true` the noise of the wind makes the range of the acoustic links shorter ({sec:noise}). The sonars keep their range.

@@note
In these sensors a ray is a thin line. Real beams have a width, side lobes and an echo strength. So they are good for navigation, mapping and obstacle avoidance. For pictures of the seabed use the two sonars of {sec:sonar-pictures}.
@@

@@fig sensor_rays
Left: echoes of the radar of a boat in the scenario `harbor_passage`. The port, the breakwater and the towers of the bridge give the lines. Right: one ping of a multibeam sonar below an Otter in the scenario `maui`. Every third ray is drawn.
@@

@@in sensors.py: Sensors._scan, Sensors._directions, Sensors.mount, Sensors._ais

## Pictures of the seabed {#sec:sonar-pictures}

\index{side-scan sonar}\index{imaging sonar}\index{sonar!picture}Two sonars draw pictures. The `sidescan` looks to both sides of the track and makes one line of the picture with each ping. The `imaging_sonar` looks ahead and makes a fan with each ping, like a video camera for sound.

Both follow the energy of the sound. The program sends many rays into the beam. A ray that meets the ground at the distance $r$ under the grazing angle $\gamma$ brings back the energy

$$ {#eq:echo}
\dd E = \mu\,\sin\gamma\;\frac{b(\alpha)}{r^2}\;10^{-0.2\,a\,r}\;\dd\Omega
$$

$\dd\Omega$ is the solid angle of the ray, $b(\alpha)$ is the pattern of the beam for the way out and back, and $a$ is the absorption of the water in dB/m [@ainslie1998]. $\mu$ is the strength of the echo. This is the law of Lambert, and for the seabed $10\log_{10}\mu$ is $-27$ dB after @mackenzie1961. For structures and vehicles we assume $-20$ dB.

\index{speckle}The energy goes into the cells of distance that the spot of the ray covers. Then the receiver raises the gain with the time, noise is added, and each cell gets a random factor. The factor is there because many small stones in one cell send back waves with random phases. Their sum is strong in one cell and weak in the next. This is the grain that every sonar picture has. Shadows need no extra rule. Behind a wreck there is no ray, so the picture stays dark.

@@fig photo_sidescan
A side-scan picture from the scenario `wreck_search`. The AUV moves up in the picture. Left: a wreck with its shadow. Right: a pipeline. The black band in the middle is the water below the vehicle. The wreck and the pipeline are invented.
@@

The frequency of 450 kHz and the beam of 0.5° by 50° of the side-scan belong to a product that you can buy. The same is true for the 750 kHz and the view of 130° by 20° of the imaging sonar. Everything else is assumed. On a flat seabed the picture agrees with a calculation by hand within 0.4 dB. We have not compared it with a recording of a real sonar.

## Mirrors and ghosts in a sonar picture {#sec:sonar-ghosts}

\index{ghost in a sonar picture}\index{sonar!ghost}A smooth wall does not only scatter the sound. It also works as a mirror. The surface of the water is an even better mirror, because almost no sound leaves the water. In a basin or close to the surface a real sonar therefore shows things that are not there.

The program builds a mirror from many small facets with random slopes. The facets that stand in the right direction send this part of the sound back for each square metre [@hwang2020]:

$$ {#eq:facets}
m = \frac{R}{8\pi s^2\cos^4\beta}\,\exp\left(-\frac{\tan^2\beta}{2 s^2}\right)
$$

$\beta$ is the slope that a facet needs to throw the sound back. $s$ is the usual slope of the facets in each direction (rms), and $R$ is the part of the intensity that a perfectly smooth surface throws back. For a small $s$ the formula gives the echo of a flat mirror. So a wall flashes where it faces the sonar, and the side lobes of the beams make a short arc out of this flash.

@@fig sonar_ghosts
The imaging sonar in an invented basin, 18 m wide and 5 m deep. Left: straight ways only. Right: the same ping with mirrors. The end wall flashes where it faces the sonar, the corners are bright, and ghosts appear behind the walls.
@@

Most of the sound leaves the wall in another direction and meets a second surface. From there it can come back in two ways. When it goes straight to the sonar, the range in the picture is half of the whole way. HoloOcean has this kind of ghost, too, with another formula for its strength [@potokar2022]. When it goes back over the wall, the picture shows the second surface behind the wall, like the room behind a mirror.

You can check a ghost by hand. In {fig:sonar_ghosts} two ghosts of the end wall cross straight ahead of the sonar. The sound goes over a side wall to the end wall. This is as far as from the mirror image of the sonar, 18 m to the side: $\sqrt{12.5^2 + 18^2}$ = 21.9 m. The way back is 12.5 m. Half of the sum is 17.2 m, and there the lines cross.

A pipe is a bent mirror and spreads the sound in all directions, so its ghosts are weak. Waves make the surface rough, and its ghosts become wide and weak. The program takes the slope of the water surface from the wind [@cox1954], $2s^2 = 0.003 + 0.00512\,W$ with the wind $W$ in m/s, or from the waves when they are steeper. The other values are assumed: $R$ = 0.3 and $s$ = 4° for structures, 0.1 and 8° for vehicles. The seabed is no mirror. You can give your own values in the scenario, or write `mirror: false` for straight ways only:

```yaml
    sensors:
      imaging_sonar: {mirror: {structure: [0.5, 3]}}
```

Some things are still missing: ways with more than two reflections, echoes from bubbles, and layers in the water that bend the sound. The program adds the strength of all ways and leaves out their phases. It treats a flat mirror as a large one, so the picture behind a small rough plate is too strong.

@@in echo.py: energy, pattern, facets, widening, SideScan, ImagingSonar

## Water, wind, sound and the battery {#sec:instruments}

Eight more sensors measure the sea and the vehicle itself. Like the others they are switched on by their name.

@@table instruments small
Sensors for the water, the wind, the sound and the supply.

| Name | Measures | Rate (Hz) | Noise and limits |
|:--|:--|--:|:--|
| `ctd` | conductivity, temperature and pressure, and from them salinity, density and sound speed | 4 | 0.0003 S/m, 0.002 °C, 0.02 dbar |
| `adcp` | current in up to 30 layers of 1 m below or above the vehicle, with four beams | 1 | 0.03 m/s in each beam, range 100 m |
| `anemometer` | wind as the moving vehicle feels it | 5 | 0.1 m/s in each axis |
| `magnetometer` | magnetic field of the earth, of steel bodies and of the vehicle | 10 | 20 nT |
| `transmissometer` | how clear the water is | 4 | 0.01 1/m |
| `hydrophone` | noise of the sea and of ships in bands from 20 Hz to 20 kHz | 1 | 1 dB |
| `lbl` | distances to transponders at known places on the seabed | 0.5 | 0.1 m and 0.2 % of the distance, range 1000 m |
| `battery` | voltage, current and charge | 1 | 0.02 V and 0.02 A |
@@

\index{CTD}\index{sea water}**Water.** The entry `water` of the ocean gives the temperature and the salinity, as one value or in layers. Density, conductivity and sound speed follow from the standard formulas for sea water [@fofonoff1983]. The layers also change the buoyancy of a vehicle that dives into them ({ch:water}).

\index{LBL}**LBL.** Three or more transponders stand on the seabed. The vehicle measures how long the sound needs to each of them and computes the distance with a sound speed that it assumes, 1500 m/s when nothing else is written. The true sound speed is a little different, so each distance has an error that does not go away with the mean of many readings. This happens at sea, too.

\index{magnetometer}**Magnetometer.** The field of the earth comes from the World Magnetic Model 2025 [@wmm2025]. A steel body, for example a wreck, acts like a small magnet. You must give its strength, because no formula knows it. A vehicle also has a field of its own. With `hard_iron` and `soft_iron` you can test if your compass calibration works.

\index{hydrophone}**Hydrophone.** Ships make noise after the model of @macgillivray2021, which was fitted to 1862 ships that passed a hydrophone. The sea makes noise by wind, distant ships and turbulence [@lucani2008]. The result is a level in dB for each band. There is no sound to listen to and no direction. Small electric boats are silent, because we found no data for them.

For a ship with the speed $v$ in knots and the length $l$, the level at 1 m is

$$ {#eq:ship-noise}
\begin{aligned}
L_s = {}& 191 - 20\log_{10}f_p - 10\log_{10}\!\left[\left(1-\frac{f}{f_p}\right)^2 + D^2\right]\\
& + 60\log_{10}\frac{v}{v_c} + 20\log_{10}\frac{l}{91.4\ \mathrm{m}}
\end{aligned}
$$

in dB for 1 Hz of the frequency $f$. $v_c$ is the usual speed of ships of this class, $f_p = 480/v_c$ and $D$ = 3, for cruise ships 4. Cargo ships have a second formula of the same kind below 100 Hz. In shallow water the sound goes back and forth between the surface and the ground. The program adds up the direct way and all these mirror images:

$$ {#eq:image-sum}
p = \sum_j \frac{1}{r_j}\left(-e^{-2(k\sigma\sin\theta_j)^2}\right)^{n_j}\,V(\theta_j)^{m_j}\,e^{\mathrm{i}kr_j}\,10^{-a r_j/20}
$$

The way $j$ has the length $r_j$ and the angle $\theta_j$ to the horizontal. It has met the surface $n_j$ times and the ground $m_j$ times. $k = 2\pi f/c$ is the wave number, $\sigma$ the standard deviation of the waves, and $a$ the absorption in dB/m. The ground reflects like a second fluid with the density $\rho_2$ times that of the water and the sound speed $c_2$:

$$ {#eq:rayleigh}
V(\theta) = \frac{\rho_2c_2\sin\theta - c\,\sqrt{1-(c_2/c)^2\cos^2\theta}}{\rho_2c_2\sin\theta + c\,\sqrt{1-(c_2/c)^2\cos^2\theta}}
$$

The usual ground is sand with $\rho_2$ = 1.9 and $c_2$ = 1650 m/s, and it takes 0.8 dB from the sound on each wavelength. The loss on the way is $-10\log_{10}$ of the mean of $|p|^2$ over the band.

\index{battery}**Battery.** The voltage of a cell falls with the charge and with the current as in the model of @tremblay2009:

$$ {#eq:battery}
V = V_0 - R\,i - K\,\frac{Q}{Q-q}\,(q + i_f) + A\,e^{-Bq}
$$

$Q$ is the capacity in Ah, $q$ the charge taken out, $i$ the current in A, and $i_f$ the current filtered with 30 s. This is the form for a battery that is being discharged. The constants are measured values of one type of cell with 2.3 Ah: $V_0$ = 3.366 V, $R$ = 0.01 Ω, $K$ = 0.0076, $A$ = 0.264 V and $B$ = 26.5 1/Ah. A pack has cells in series and in parallel.

\index{momentum theory}The thrusters of the BlueROV2 take the power of their data sheet. For the other vehicles the program computes the least power that a propeller with the disc area $A_p$ needs for the thrust $T$ in water that comes with the speed $u$:

$$ {#eq:disc-power}
P = T\left(\frac u2 + \sqrt{\frac{u^2}{4} + \frac{T}{2\rho A_p}}\right)
$$

A real propeller and its motor need more. The program divides $P$ by an efficiency of 0.5, which is an assumption. When the battery is empty, the propellers stop.

@@note
Most of the noise values in {tab:instruments} are assumptions. The head of the file `instruments.py` says which numbers come from a data sheet. Put the values of your own device into the scenario before you trust a result.
@@

The scenario `wreck_search` has all of these sensors except the anemometer. With `oceantwin run wreck_search --save out` you get one table for each instrument and the picture of {fig:photo_sidescan}.

@@in instruments.py: Instruments, DEFAULTS; water.py: Water, density, sound_speed; magnetic.py: earth_field, dipole; noise.py: ship_source_level, sea_noise, transmission_loss, bottom_reflection; battery.py: Battery, disc_power

## Faults of sensors {#sec:sensor-faults}

\index{fault!sensor}A test of a robot should also have bad days. The entry `sensor_faults` of a vehicle breaks a sensor for some time:

```yaml
    sensor_faults:
      - {sensor: dvl, type: dropout, start: 50, end: 110}
      - {sensor: pressure, type: bias, value: 5000, start: 120}
      - {sensor: gnss, type: noise, value: 4, start: 0, end: 60}
```

There are four types. `dropout` gives no readings. `bias` adds the value to the reading, in its own unit. `freeze` repeats the last reading with a new time, which is how some broken instruments behave. `noise` multiplies the standard deviation by the value. Without `end` the fault stays until the end of the run.

@@in sensors.py: Sensors._fault, FAULTS
