# Axes, units and time

Many errors in programs for vehicles come from axes and signs. This chapter fixes them once. All other chapters use what is written here.

## Units {#sec:units}

\index{units}Inside the program all quantities are in SI units: metres, seconds, kilograms, newtons, radians. In the scenario files angles are in degrees, because people think in degrees. The speed is in m/s everywhere. One knot is 0.514 m/s.

\index{direction!from and to}Wind and waves are named after the direction from which they come, and a current after the direction to which it goes. This is the custom of sailors and weather services. The names of the entries say it: `direction_from` and `direction_to`. Directions count clockwise from north, so 90° is east.

## North, east, down {#sec:ned}

\index{NED}\index{FRD}The program uses two sets of axes [@fossen2021]. The first one is fixed to the earth. Its axes point north, east and down, with the origin at the calm water surface. A depth of 5 m is z = +5, and the top of a mast 10 m above the water is z = −10. The second one is fixed to the vehicle. It points forward, to starboard and down. {fig:idea_axes} shows both.

@@fig idea_axes
The axes inside the program and in ROS 2, seen from above. A circle with a cross is an axis that points away from you, a circle with a dot one that points toward you.
@@

\index{Euler angles}\index{rotation matrix}The attitude is given by three angles: roll $\phi$, pitch $\theta$ and heading $\psi$, all in rad. Roll is positive when the starboard side goes down, pitch is positive when the bow goes up, and the heading grows when the vehicle turns to starboard. The matrix $\mat R$ turns a vector from the axes of the vehicle to north, east, down:

$$ {#eq:rotation}
\mat R = \begin{bmatrix}
c_\psi c_\theta & -s_\psi c_\phi + c_\psi s_\theta s_\phi & s_\psi s_\phi + c_\psi c_\phi s_\theta\\
s_\psi c_\theta & c_\psi c_\phi + s_\phi s_\theta s_\psi & -c_\psi s_\phi + s_\psi s_\theta c_\phi\\
-s_\theta & c_\theta s_\phi & c_\theta c_\phi
\end{bmatrix}
$$

Here $s$ and $c$ stand for sine and cosine. The other way round it is $\mat R^T$. The turn rates $p$, $q$, $r$ around the axes of the vehicle are not the rates of the three angles. They belong together through

$$ {#eq:euler-rate}
\begin{bmatrix}\dot\phi\\ \dot\theta\\ \dot\psi\end{bmatrix} =
\begin{bmatrix}1 & s_\phi t_\theta & c_\phi t_\theta\\ 0 & c_\phi & -s_\phi\\ 0 & s_\phi/c_\theta & c_\phi/c_\theta\end{bmatrix}
\begin{bmatrix}p\\ q\\ r\end{bmatrix}
$$

with $t$ for the tangent. The controller of the ROV puts the two matrices together into the matrix $\mat J$ with six rows and six columns.

\index{quaternion}{eq:euler-rate} fails when the vehicle points straight up or down, because then $c_\theta$ is zero. So the program does not compute with the angles. It keeps the attitude as a quaternion $q = [w, x, y, z]$ with the length 1, which has no such point:

$$ {#eq:quaternion}
\dot q = \frac12\begin{bmatrix}
-xp - yq_b - zr\\ wp + yr - zq_b\\ wq_b - xr + zp\\ wr + xq_b - yp
\end{bmatrix}
$$

where $q_b$ is the pitch rate. After each step the quaternion is divided by its length, so rounding errors do not grow. The three angles are computed from it when somebody needs them.

@@in frames.py: rotation_from_euler, euler_rate_matrix, jacobian, quaternion_from_euler, quaternion_rate, euler_from_rotation

## The change at the border to ROS {#sec:enu}

\index{ENU}\index{FLU}ROS uses other axes: east, north, up for the world and forward, left, up for the vehicle [@rep103]. The program changes the axes at one place only, in the node for ROS 2. A vector of the world changes as (north, east, down) to (east, north, -down), and a vector of the vehicle as (x, y, z) to (x, −y, −z). Each rule also works in the other direction. The heading becomes the yaw angle of ROS with

$$ {#eq:yaw}
\psi_{ROS} = \frac{\pi}{2} - \psi
$$

@@example
A boat has the heading 50°, 1.2 m/s forward and a turn rate of 0.1 rad/s to starboard. In ROS its yaw is 40°, the forward speed is again 1.2 m/s, and the turn rate is −0.1 rad/s. When a node of yours makes a boat turn to the wrong side, look at this sign first.
@@

@@in frames.py: world_ned_enu, body_frd_flu, rotation_ned_enu, yaw_ned_enu

## Position on the earth {#sec:origin}

Each scene has an origin. For the real places it is the middle of the map with a known latitude and longitude ({ch:places}). GNSS data in ROS 2 come from {eq:geodetic}. For an invented scene you can set any origin as a parameter of the ROS 2 node.

## From one moment to the next {#sec:integration}

\index{Runge-Kutta method}\index{time step}The equation of motion gives an acceleration. The new velocity, position and attitude follow with the classical method of Runge and Kutta. For the state $\vect s$ and its rate $\vect f(t, \vect s)$, one step of the length $h$ in s is

$$ {#eq:rk4}
\begin{aligned}
\vect k_1 &= \vect f(t, \vect s), & \vect k_2 &= \vect f(t+\tfrac h2, \vect s+\tfrac h2\vect k_1),\\
\vect k_3 &= \vect f(t+\tfrac h2, \vect s+\tfrac h2\vect k_2), & \vect k_4 &= \vect f(t+h, \vect s+h\vect k_3),
\end{aligned}
$$

$$ {#eq:rk4-sum}
\vect s(t+h) = \vect s + \frac h6\left(\vect k_1 + 2\vect k_2 + 2\vect k_3 + \vect k_4\right)
$$

The forces of the moving water, the wind and the added mass are computed four times in a step. Some things are computed only once, at the beginning of the step, and stay constant during it: the actuators, the drift force of the waves, the breakers, the walls and other ships, and the water on deck. They change slowly compared with the step.

@@example
An Otter drives for 20 s in waves of 0.8 m with fixed propeller speeds. With a step of 0.02 s its place differs by at most 1.7 cm from a run with 0.005 s, and its angles by 0.18°. With 0.04 s the numbers are 3.9 cm and 0.41°, and with 0.1 s they are 11.2 cm and 1.1°. The error grows in proportion to the step, because the actuators are updated once per step.
@@

The entry `dt` of the scenario sets the step. The value 0.02 s is good for single vehicles. The scenarios with a swarm use 0.04 s to save time. Commands and control work in their own rhythm of 0.05 s.

@@in simulator.py: Simulator, Simulator.step
