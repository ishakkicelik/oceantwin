# Guidance and control

The autopilot turns a mission into commands for the actuators. It has two layers. The guidance decides where to go: which course, which speed, which depth. The control decides how hard to push so that the vehicle does it. Both run every 0.05 s. The commands stay constant in between, as with a real computer.

## Missions and modes {#sec:modes}

\index{autopilot}\index{mission}All vehicles understand the same few orders. A scenario gives one of them as the `mission`:

```yaml
mission: {type: hold}
mission: {type: go_to, point: [40, 10, 5], yaw: 90}
mission: {type: follow, points: [[0, 0, 5], [80, 0, 5]], speed: 1.2}
mission: {type: survey, corner: [0, 0], length: 200, width: 100,
          spacing: 25, depth: 15}
mission: {type: heading, heading: 45, speed: 1.5, depth: 10}
mission: {type: carry, object: instrument, to: [5, -2.6]}
mission: {type: test, path: maneuvers}
```

Points are north, east and down in m, angles are in degrees. A fourth number in a point is the heading at this point, which only an ROV can use. `follow` takes as many points as you like. The type `survey` makes parallel lines. They start at `corner`, run along `heading` and cover the `width` to the right of it. The type `carry` needs an ROV with a gripper ({sec:gripper}). The type `test` is for ROVs. It gives one of four fixed paths for comparing controllers: `maneuvers` with heave, roll and pitch one after the other, `survey`, `figure_eight` and `inspection_loop`.

From Python and from ROS 2 there are two more orders: a course over the ground, and a velocity. A velocity order must be repeated. When no new one comes for 1 s, the vehicle holds its place. This protects the vehicle when the link to the operator breaks.

What a vehicle does at the end depends on what it can do. An ROV stops at the last point. A boat such as the Otter stays there and drives back when it has drifted more than a given radius. A torpedo-shaped AUV cannot stop, so it circles around the point. A ship with enough thrusters uses dynamic positioning, and a ship with one propeller circles.

@@in autopilot.py: Autopilot, make_autopilot; trajectories.py: lawnmower

## The ROV: control in six directions {#sec:rov-control}

\index{ROV!control}\index{trajectory}The ROV can move in all directions, so its guidance gives a complete reference for each moment: position, attitude, and their first and second derivatives. A leg from one point to the next follows the smooth step

$$ {#eq:quintic}
b(s) = s^3\,(10 - 15s + 6s^2),\qquad s = t/T,\qquad T = \frac{15}{8}\,\frac{d}{U}
$$

for the distance $d$ in m and the speed $U$ in m/s. Speed and acceleration are zero at both ends. The highest speed is in the middle and equals $U$, and this gives the factor 15/8. Between two legs the vehicle waits for 1 s. When a point has no heading, the vehicle first turns toward it.

The controller is a PID controller for each of the six directions, with additions that use the model [@wu2018; @fossen2021]. The error $\vect e$ is the difference between the reference and the state in position and Euler angles. The force and the moment in body axes are

$$ {#eq:rov-pid}
\begin{aligned}
\vect\tau = {}& \mat J^T\Big(\mat K_p\vect e + \mat K_i\!\int\!\vect e\,dt + \mat K_d(\dot{\vect\eta}_d - \mat J\vect\nu)\Big)\\
& + \vect g(\mat R) + \vect\tau_{ff} + \mat K_a(\dot{\vect\nu}_d - \dot{\vect\nu}_f)
\end{aligned}
$$

Each part has its own work. The first line is the PID, and $\mat J$ is the matrix that turns body velocities into the rates of position and Euler angles ({ch:axes}). $\vect g(\mat R)$ is the weight and buoyancy of {eq:restoring}, so the controller does not have to find them out by itself. $\vect\tau_{ff}$ is the force that the model of {ch:motion} needs to follow the reference in still water. The last term compares the wanted acceleration $\dot{\vect\nu}_d$ with the measured one $\dot{\vect\nu}_f$, which is filtered with 0.25 s. It makes the vehicle behave as if it were heavier, so a wave moves it less.

\index{gains}The gains follow from one number for each direction, the bandwidth $\omega$ in rad/s. With the mass or inertia $m$ of the direction, $a = 0.2\,\omega$, $m_e = m + k_a$ and $k_a = 0.25\,m$,

$$ {#eq:rov-gains}
\begin{aligned}
k_p &= m_e\left(\omega^2 + 2\omega a + \frac{s}{m}\right)\\
k_d &= m_e(2\omega + a) - d_l\\
k_i &= m_e\,a\,\omega^2
\end{aligned}
$$

where $s$ is the stiffness of roll and pitch from the low centre of gravity, and $d_l$ is the linear damping. Added mass is part of $m$. A mass with these gains has its poles at $-\omega$, $-\omega$ and $-0.2\,\omega$: the error disappears without oscillation, and the slow part of it, for example from a steady current, disappears about five times slower. The BlueROV2 has a bandwidth of 1 rad/s for the position and 2 rad/s for the angles. The integrals are limited to 2 m s for the position, 0.5 rad s for roll and pitch and 1 rad s for the heading.

You can switch the two additions off with the entry `autopilot: {mode: pid}`. The other modes are `pid_gc`, `pid_af` and the default `pid_af_gc`. `gc` means compensation of gravity, `af` means feedback of the acceleration. Without `gc` the stiffness $s$ is taken off $k_p$ again. The scenario `rov_maneuvers` is a good path to compare them.

@@in controllers.py: TrajectoryController, TrajectoryController.wrench, TrajectoryController.feedforward; trajectories.py: blend, WaypointTrajectory, ManeuverTest, SmoothPath; autopilot.py: HoverAutopilot

## Following a line {#sec:los}

\index{line of sight}\index{ALOS}A boat or a torpedo-shaped AUV cannot push itself sideways. It can only steer. To come back to a line, it aims at a point on the line some distance ahead. This distance is the lookahead $\Delta$ in m. A short lookahead brings the vehicle back fast but makes it swing. A long one is calm and slow. {fig:guidance_los} shows the angles.

@@fig guidance_los w=62
The boat is at the distance $y$ from the line and aims at a point that lies the lookahead $\Delta$ further.
@@

A steady current pushes the vehicle off the line, and simple aiming leaves a constant error. The program uses the adaptive law of @fossen2023, which learns the missing angle:

$$ {#eq:alos}
\chi_d = \chi_p - \hat\beta - \arctan\frac{y}{\Delta},\qquad
\dot{\hat\beta} = \gamma\,\Delta\,\frac{y}{\sqrt{\Delta^2 + y^2}}
$$

$\chi_p$ is the direction of the line, $y$ the distance from it, positive to starboard, and $\hat\beta$ the learned angle. The gain is $\gamma = \min(0.001,\;0.1\,U/\Delta^2)$. The second limit is an addition of the project. It keeps the learning slower than the path following, otherwise a large ship would swing.

The result is the wanted course over the ground. The heading must be a different one when the vehicle drifts. The program measures the angle between the heading and the course over the ground, smooths it with a time constant of at least 2 s, and takes it off:

$$ {#eq:crab}
\psi_{want} = \chi_d - \chi_{crab}
$$

\index{crab angle}Sailors call this angle the crab angle. The time constant of the filter is $1.5\,L/U$ for long ships, because a long ship drifts sideways in each turn and the filter must not react to that.

**The next leg.** The vehicle changes to the next line when it is closer to the corner than $\max(r,\;R_t\tan(\kappa/2))$, where $r$ is the acceptance radius, $\kappa$ the angle of the corner and $R_t = 1.2\,U/r_{max}$ the turning radius for the highest turn rate $r_{max}$. The distance is never more than half of a leg. So a ship starts its turn early and does not shoot over the corner.

**A circle.** For a circle of the radius $R$ around a point, at the distance $d$ from the point and in the direction $\theta$ from it, the course is

$$ {#eq:loiter}
\chi_d = \theta + \frac{\pi}{2} + \arctan\frac{2(d-R)}{R}
$$

The first two terms run along the circle, clockwise. The last one leads to it.

@@fig guidance_crab
An Otter follows a path in a current of 0.5 m/s to the east. The arrows show the heading. On the way north the bow points 21° into the current, and the course over the ground stays north.
@@

@@example
In {fig:guidance_crab} the boat drives with 1.2 m/s. On the leg to the north its heading settles at −21.2° and its course at 0.0°. The distance from the line is 0.01 m on average (root mean square) between 40 m and 95 m north. After the corner it needs 26 s until it stays within 0.25 m of the new line.
@@

@@in guidance.py: LineOfSight, Loiter, CourseFilter; autopilot.py: ForwardAutopilot

## Keeping heading, speed and depth {#sec:heading-control}

\index{heading control}The wanted heading first goes through a filter that gives a smooth reference $\psi_d$ with a limited turn rate $r_d$. Then a controller for each type of vehicle does the rest. All of them use the same idea as for the ROV: a bandwidth $\omega$ sets the gains, and a slow integral removes what is left. In the formulas $e = \psi_d - \psi$ is the error of the heading and $r$ the turn rate.

**Boats with two propellers.** The yaw moment and the forward force of the Otter are

$$ {#eq:usv-control}
\begin{aligned}
N &= M_{66}\left[\omega^2 e + 2\omega(r_d - r) + 0.1\,\omega^3\!\int\! e\,dt\right] + N_d(r_d)\\
X &= M_{11}\left[2\omega_u(U_d-u) + \omega_u^2\!\int\!(U_d-u)\,dt\right] + R(U_d)
\end{aligned}
$$

with $\omega$ = 1.5 rad/s and $\omega_u$ = 0.5 rad/s. $M$ is the mass matrix, $R$ the resistance of {eq:usv-resistance} and $N_d$ the yaw damping with its factor. The two forces are then shared between the two propellers. When a propeller reaches its limit, steering goes first and speed second.

\index{Nomoto model}**Vehicles with a rudder.** A rudder does not give a moment that is known in advance. Its effect grows with the speed. The program uses the first-order model of Nomoto, $T\dot r + r = K\delta$, and solves it for the rudder angle:

$$ {#eq:nomoto}
\begin{aligned}
\delta &= \frac{1}{K}\left[r_d + T\left(\omega^2 e + 2\omega(r_d-r)\right) + 0.1\,\omega\!\int\! e\,dt\right]\\
T &= c_T/U,\qquad K = c_K\,U
\end{aligned}
$$

The numbers $c_T$ in m and $c_K$ in 1/m are in the vehicle file as `yaw_time_constant` and `yaw_gain`. They were found from turns of the model. REMUS 100 has 0.8 m and 0.25 1/m, the container ship 250 m and 0.010 1/m.

\index{depth control}**Depth of an AUV.** An AUV with fins changes its depth by pitching. The wanted pitch angle leads to the wanted depth in the same way as the line of sight leads to a line, with the entry `depth_lookahead` $\Delta_z$:

$$ {#eq:depth-control}
\theta_d = \arctan\frac{(z-z_d) + I_z}{\Delta_z},\qquad |\theta_d|\le\theta_{max}
$$

$I_z$ is a slow integral of the depth error. It finds the small pitch angle that a vehicle needs when it is not exactly neutral. The stern planes make the moment for this pitch, and the program divides by the dynamic pressure, because planes lose their effect at low speed. The propeller gets the speed at which thrust and drag are equal, plus 300 rpm for each m/s that is missing and a slow integral.

@@in autopilot.py: UsvAutopilot, AuvAutopilot, RudderAutopilot

## Ships with many thrusters {#sec:dp}

\index{dynamic positioning}\index{thrust allocation!ship}The supply vessel and the survey boat have more than one thruster, and some of them can turn. Dynamic positioning (DP) holds a ship at a point without an anchor. With the error of the position in body axes, $e_x$ and $e_y$,

$$ {#eq:dp}
\begin{aligned}
X &= M_{11}\left(\omega_p^2 e_x - 2\omega_p u + 0.1\,\omega_p^3 I_x\right)\\
Y &= M_{22}\left(\omega_p^2 e_y - 2\omega_p v + 0.1\,\omega_p^3 I_y\right)\\
N &= M_{66}\left(\omega^2 e - 2\omega r + 0.1\,\omega^3 I_\psi\right)
\end{aligned}
$$

where $\omega_p$ is the entry `position_bandwidth` and $I$ stands for the integrals. For the supply vessel $\omega_p$ is 0.1 rad/s, so it reacts within some tens of seconds. It does not fight each single wave, and this is what a real DP system should do, too.

The three forces are then divided among the thrusters. An azimuth thruster counts as two thrusters, one along the ship and one across. The program looks for the forces with the smallest sum of $(f_i/f_{i,max})^2$, so a strong thruster takes more than a weak one. Three rules make the result usable. Tunnel thrusters work only below 45 % of the highest speed, because the flow along the hull takes their effect away. A drive that can turn only 35° changes the direction of its propeller when the force must point backward. A drive that can turn all round reverses its propeller when it would have to turn by more than 115° for a force below 30 % of its maximum.

On a path the ship uses {eq:usv-control} for the force and the moment, and the tunnel thrusters help against sideways drift at low speed.

@@in autopilot.py: ShipAutopilot, ShipAutopilot.allocate

You can replace all of this by your own controller. {sec:own-controller} shows how.
