# Navigation

The controller of a vehicle needs position, velocity and attitude. With `navigation: truth` it gets the true values. This is good for a first test of a controller. With `navigation: sensors` it gets an estimate that a filter makes from the noisy sensors of {ch:sensors}, and then the vehicle can also be wrong about where it is.

## The idea of the filter {#sec:filter-idea}

\index{Kalman filter}\index{navigation filter}The filter is a Kalman filter. It works in two steps that repeat. In the first step it predicts how the vehicle moved since the last time. In the second step it compares the prediction with a measurement and moves the estimate toward the measurement. How far it moves depends on which of the two is more certain, so the filter also keeps track of its own uncertainty.

The state has nine numbers: position $\vect p$ and velocity $\vect v^n$ in north, east, down, and the bias $\vect b_a$ of the accelerometer:

$$ {#eq:nav-state}
\vect x = \begin{bmatrix}\vect p\\ \vect v^n\\ \vect b_a\end{bmatrix}
$$

The attitude is not part of the state. It comes directly from the AHRS, and the turn rate comes from the gyroscope. This makes the filter simple, but an error of the compass stays in the result.

## Prediction {#sec:nav-predict}

\index{strapdown navigation}The IMU gives the force $\vect f$ of {eq:imu} fifty times per second. The acceleration over the ground follows when the filter takes away the bias, turns the result to north, east, down and adds gravity again:

$$ {#eq:nav-predict}
\begin{aligned}
\vect a &= \mat R\,(\vect f - \vect b_a) + [0,\,0,\,g]^T\\
\vect p &\leftarrow \vect p + h\,\vect v^n + \tfrac12 h^2\vect a\\
\vect v^n &\leftarrow \vect v^n + h\,\vect a
\end{aligned}
$$

with the time $h$ in s between two readings. The uncertainty is the matrix $\mat P$. It grows in every step:

$$ {#eq:nav-cov}
\mat P \leftarrow \mat F\,\mat P\,\mat F^T + \mat Q,\qquad
\mat F = \begin{bmatrix}\mat I & h\mat I & \mat 0\\ \mat 0 & \mat I & -h\mat R\\ \mat 0 & \mat 0 & \mat I\end{bmatrix}
$$

$\mat Q$ is diagonal with $10^{-6}h$ for the position, $4\times10^{-3}h$ for the velocity and $10^{-6}h$ for the bias, in SI units. These numbers are tuned by hand. At the start $\mat P$ has the variances 0.25 m², 0.04 m²/s² and 0.0025 m²/s⁴.

Without other sensors the error would grow with the square of the time. A bias of 0.02 m/s² alone gives 1 m after ten seconds and 36 m after one minute.

## Correction {#sec:nav-correct}

A measurement $\vect z$ with the matrix $\mat H$ and the noise $\mat R_s$ corrects the estimate:

$$ {#eq:nav-correct}
\begin{aligned}
\vect y &= \vect z - \mat H\vect x,\qquad \mat S = \mat H\mat P\mat H^T + \mat R_s,\qquad \mat K = \mat P\mat H^T\mat S^{-1}\\
\vect x &\leftarrow \vect x + \mat K\vect y\\
\mat P &\leftarrow (\mat I-\mat K\mat H)\,\mat P\,(\mat I-\mat K\mat H)^T + \mat K\mat R_s\mat K^T
\end{aligned}
$$

\index{Joseph form}The last line is the Joseph form. It keeps $\mat P$ symmetric and positive even with small rounding errors.

@@table nav-sensors small
How the filter uses each sensor.

| Sensor | Compared with | Standard deviation in the filter |
|:--|:--|:--|
| `pressure` | depth | noise of the sensor, at least 0.02 m |
| `dvl` | $\mat R^T\vect v^n$ | 1.5 times the noise of the sensor |
| `gnss` | position and velocity, north and east | noise of the sensor |
| `usbl` | position at the time of the measurement | the value of {eq:usbl} |
| none, for boats and ships | depth 0 | 0.3 m |
@@

A boat has no sensor for its height, so the filter is told at each GNSS reading that the mean height is zero.

\index{outlier}Before a measurement is used, it must pass a gate. A reading with $n$ numbers is thrown away when $\vect y^T\mat S^{-1}\vect y > 25 + 3n$. This is roughly a step of more than five standard deviations.

\index{latency}The USBL arrives late. The vehicle has moved on, so it would be wrong to compare the reading with the present position. The filter keeps its last 1000 estimates, looks up the one that belongs to the time of the measurement, and applies the difference to the present state.

The autopilot also needs the acceleration of the vehicle for its feedback ({ch:control}). The filter computes the linear part from the IMU. The angular part is the change of the gyroscope signal, smoothed with a time constant of 0.1 s.

@@in sensors.py: NavigationFilter, NavigationFilter.update, NavigationFilter._predict, NavigationFilter._update

## What it does in a run {#sec:nav-run}

{fig:navigation_dvl} shows the ROV of the scenario `rov_inspection`. It moves in front of a wall at a depth of 6 to 9 m in swell and current. For one minute the Doppler log fails.

@@fig navigation_dvl
Distance between the estimated and the true position. In the gray time the Doppler log gives nothing. Computed with the scenario `rov_inspection`, seed 1.
@@

With all sensors the error is some centimetres. Without the log the two runs differ. The run with a USBL stays within 0.52 m, because each reading brings the estimate back. The run without one drifts to about 1 m. When the log comes back, the filter knows the velocity again, but the lost position does not return. An error of about 1.8 m stays until the end.

@@note
A low error in the simulator is no promise for the sea. The simulated DVL has no scale error and is mounted exactly straight. A DVL that is turned by 1° on a real vehicle gives an error of 1.7 m after 100 m, and no filter of this kind can see it. Add such errors with `sensor_faults` and with `heading_bias` before you trust a mission.
@@

## A second filter with the full model {#sec:rov-ekf}

\index{extended Kalman filter}The module `estimation.py` has another filter for the ROV. It is the filter of the MATLAB model from which a part of the project comes. It knows the equations of motion of {ch:motion}, so it can predict from the commands of the thrusters alone. Its state has twelve numbers, the six velocities, the position and the Euler angles, and it runs 20 times per second. The equations are not linear, so the filter linearises them at each step with small differences of $10^{-6}$. The correction is that of {eq:nav-correct} with $\mat H = \mat I$. The scenarios use the first filter. The second one is there for comparison with the MATLAB model, and a test does this.

@@in estimation.py: RovEkf
