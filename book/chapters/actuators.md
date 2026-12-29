# Thrusters, propellers and rudders

A vehicle in the program moves only because something pushes it. The controller gives commands to thrusters, propellers and rudders, and these make the vector $\vect\tau$ of {eq:motion}. This chapter shows how a command becomes a force. The time that a motor needs is part of it.

## The lag of a motor {#sec:lag}

\index{lag}\index{thruster!lag}A propeller does not reach a new speed at once. The program describes this with a first-order lag. With the time constant $\tau$ in s, the time step $h$ in s, the command $c$ and the state $x$,

$$ {#eq:lag}
x_{k+1} = e^{-h/\tau}\,x_k + \left(1-e^{-h/\tau}\right)c_k
$$

This is the exact solution for a command that stays constant during a step. After the time $\tau$ the thruster has reached 63 % of the new value. The force of a step uses the state $x_k$, so it knows only the commands of earlier steps. A real control loop with a computer behaves in the same way.

@@in actuators.py: Lag

## Thrusters of the ROV {#sec:t200}

\index{thruster!T200}\index{PWM}The BlueROV2 Heavy has eight T200 thrusters of Blue Robotics. A motor controller receives pulses, and the width of a pulse in microseconds tells it how strong to push. The width of 1500 µs means stop. The maker has measured the force, the power and the shaft speed for many pulse widths [@bluerobotics2019]. The program has the table for 16 V ({fig:actuator_t200}).

@@fig actuator_t200
Force and power of one T200 thruster at 16 V, measured by the maker. Between 1472 and 1528 µs the propeller stands still.
@@

The controller asks for a force. The program looks up the smallest pulse that gives this force and rounds it to a whole microsecond. Then it reads the force of this pulse from the same table. So the force differs a little from the requested one, as on the real vehicle. A new pulse goes out every 0.02 s, and the lag has a time constant of 0.1 s. This value is an assumption. The table was measured in still water, and the program does not reduce the thrust when the vehicle moves.

\index{thrust allocation}**Which thruster does what.** Each thruster has a place $\vect r_i$ from the origin and a direction $\vect e_i$. The forces $\vect f$ of all thrusters give

$$ {#eq:allocation}
\vect\tau = \mat K\,\vect f,\qquad
\mat K = \begin{bmatrix}\vect e_1 & \cdots & \vect e_8\\ \vect r_1\times\vect e_1 & \cdots & \vect r_8\times\vect e_8\end{bmatrix}
$$

The controller needs the way back. Eight thrusters can make the same push in many ways. The program takes the one with the smallest sum of squares, $\vect f = \mat K^{+}\vect\tau$, with the pseudoinverse $\mat K^{+}$ [@fossen2021]. If the digital twin has found that a thruster is weak, its column of $\mat K$ gets smaller, and the others take over. A thruster with less than 10 % of its force gets no command at all.

@@example
The robot should push forward with 60 N. The four horizontal thrusters stand at 45°, so each gets $60\times0.354 = 21$ N. For 20 N the pulse is 1716 µs, the table gives 20.06 N, and the thruster takes 87 W.
@@

@@in actuators.py: ThrusterCurve; vehicles.py: Rov.allocate, Rov.actuate

## Propeller and fins of the AUVs {#sec:propeller}

\index{propeller}\index{advance ratio}The thrust of a propeller falls when the vehicle goes faster, because the blades then meet the water at a smaller angle. The usual measure is the advance ratio $J = (1-w)U/(nD)$ with the shaft speed $n$ in turns per second, the diameter $D$ in m and the wake fraction $w$. The thrust $T_p$ in N and the torque $Q_p$ in N m are

$$ {#eq:propeller}
\begin{aligned}
T_p &= \rho D^4 n^2\left(K_{T0} + \frac{K_{T1}-K_{T0}}{J_1}\,J\right)\\
Q_p &= \rho D^5 n^2\left(K_{Q0} + \frac{K_{Q1}-K_{Q0}}{J_1}\,J\right)
\end{aligned}
$$

for a propeller that turns forward. When it turns backward, only the first number stays and the sign changes. The numbers are in the vehicle file: $K_{T0} = 0.4566$, $K_{T1} = 0.1798$, $K_{Q0} = 0.0700$, $K_{Q1} = 0.0312$ and $J_1 = 0.6632$. They are the values of `remus100.m`. The propeller sucks water away from the stern, so only 90 % of the thrust moves the vehicle. This is the thrust deduction of 0.1. {fig:actuator_propeller} shows the thrust at three shaft speeds. One tenth of the torque acts on the hull in roll, also as in that file.

@@fig actuator_propeller w=88
Left: thrust of the REMUS 100 propeller. Right: resistance of the supply vessel, {eq:ship-resistance}.
@@

\index{rudder!of an AUV}**Fins.** A rudder with the area $A$ and the angle $\delta$ in rad makes a side force that grows with the square of the speed through the water,

$$ {#eq:fin}
F = \tfrac12\rho\,(u_r^2+v_r^2)\,A\,C\,\delta
$$

with $C = 0.5$ for the rudder and 0.7 for the stern planes. The force acts at the end of the hull, at the distance $a$ from the middle, so the moment is $aF$. It also brakes with $F\delta$. For the stern planes $w_r$ replaces $v_r$. A positive rudder turns the vehicle to starboard, and a positive stern plane pushes the nose down. The angle is limited to 20°. A fin works only while the vehicle moves. An AUV of this kind cannot steer after it has stopped.

@@in vehicles.py: Auv.propulsion, Auv._actuator_force

## The two propellers of the Otter {#sec:otter-thrust}

\index{Otter!thrust}The Otter has one fixed propeller at each hull and no rudder. The thrust is

$$ {#eq:otter-thrust}
F = k\,|n|\,n,\qquad N = y_p\,(F_{port}-F_{starboard})
$$

with the shaft speed $n$ in rad/s. The factor $k$ is 0.01108 N s² forward and 0.006445 N s² astern. One propeller gives at most 119.7 N forward and 66.7 N astern. The boat steers with different speeds on the two sides, and $y_p = 0.395$ m is the arm.

@@in vehicles.py: Usv.actuator_wrenches, Usv.shaft_speed

## Thrusters of a ship {#sec:ship-thrusters}

\index{tunnel thruster}\index{azimuth thruster}The supply vessel and the survey boat have two kinds of thrusters. A tunnel thruster lies across the hull and pushes to the side. An azimuth thruster can turn about a vertical axis and pushes in the direction $\alpha$. For a thruster at $(x, y)$ with the shaft speed $n$,

$$ {#eq:ship-thruster}
F = F_{max}\,\frac{|n|\,n}{n_{max}^2},\qquad
\begin{bmatrix}X\\Y\\N\end{bmatrix} = F\begin{bmatrix}\cos\alpha\\ \sin\alpha\\ x\sin\alpha - y\cos\alpha\end{bmatrix}
$$

A tunnel thruster has only the side force and its moment. The shaft speed follows with the lag of {eq:lag}. The angle turns with a limited rate, 12° per second for the supply vessel and 40° per second for the survey boat. An azimuth drive that can turn all the way round takes the shorter way. The drive of the survey boat can turn only 35° to each side.

@@in vehicles.py: Ship.actuate, Ship.actuator_wrenches

## Propeller and rudder of the container ship {#sec:ship-rudder}

\index{rudder!of a ship}The rudder of the container ship stands in the stream of the propeller. The stream is faster than the ship, so the rudder works better while the propeller pushes. The thrust coefficient is $K_T = 0.527-0.455\,J$. With the propeller diameter $D = 6.533$ m and all speeds divided by $U$, the flow at the propeller and at the rudder is

$$ {#eq:rudder-flow}
\begin{aligned}
u_P &= u\left[(1-0.184) + 1.09\,(v - 0.526\,r)^2\right]\\
u_R &= 0.921\,\sqrt{u_P^2 + 8\cdot0.631\,\frac{K_T\,n^2D^2}{\pi\,U^2}}\\
v_R &= \gamma\,v - 0.156\,r - 0.275\,r^3 + 1.96\,r^2v
\end{aligned}
$$

\index{flow straightening}The hull straightens the flow before it reaches the rudder, so only a part $\gamma$ of the sideways speed arrives there. With one propeller the two sides are not alike: $\gamma$ is 0.088 when the ship drifts to starboard ($v>0$), as in a turn to port, and 0.193 when it drifts to port. The force on the rudder is

$$ {#eq:rudder-force}
F_N = -\frac{6.13\,\Lambda}{\Lambda+2.25}\,\frac{A_R}{L^2}\,(u_R^2+v_R^2)\,\sin\!\left(\delta+\arctan\frac{v_R}{u_R}\right)
$$

with the aspect ratio $\Lambda = 1.8219$ and the rudder area $A_R = 33.04$ m². All these numbers come from @son1981. The rudder goes to 35° and turns with at most 3° per second. Close to its goal it slows down with a time constant of 2.5 s, as in the paper. The autopilot of the file uses at most 10°. The shaft is that of `container.m`. It needs $5.65/n$ seconds to follow a new command, with $n$ in turns per second, and 18.83 s below 0.3 turns per second.

@@in vehicles.py: ContainerShip.horizontal, ContainerShip.actuator_rates

## Two propellers and two rudders {#sec:two-rudders}

\index{propeller!of a ship}\index{bollard pull}The type `rudder_ship` is for ships with fixed propellers and rudders behind them. NIVALIS and ARTEMIS 56 use it. Often nothing is known about the propellers of a new ship except the power $P$ and the diameter $D$. From these two follows the bollard pull, the push of a ship that lies still. For two propellers it is

$$ {#eq:bollard}
T_B = 0.98\,(P\,D)^{2/3}
$$

with $T_B$ in kN, $P$ in kW and $D$ in m. When the ship moves, the push gets smaller. @juva2002 give a curve for the part that is left after the resistance of the water. Together with this resistance the thrust is

$$ {#eq:ship-thrust}
\frac{T}{T_B} = n'^2 - \frac{n'x}{3} - \left(\frac23 - \frac{R(u_{max})}{T_B}\right)x^2,\qquad n' = \frac{n}{n_{max}},\quad x = \frac{u}{u_{max}}
$$

At full power and at the top speed the thrust is then exactly the resistance. We read the two formulas in @zhou2020. For other shaft speeds we assume that the thrust grows with $n^2$ when $u/n$ stays the same, as it does for every propeller.

\index{MMG model}The rudder follows the standard method of the Japanese towing tanks, called MMG [@yasukawa2015]. The flow at the rudder is

$$ {#eq:mmg-flow}
\begin{aligned}
u_R &= \varepsilon\sqrt{\eta\left[u_P + \kappa\left(\sqrt{u_P^2+\frac{8\,T_p}{\rho\pi D^2}} - u_P\right)\right]^2 + (1-\eta)\,u_P^2}\\
v_R &= -\gamma_R\,(v + x_R\,r)
\end{aligned}
$$

$u_P$ is the speed of the water at the propeller, $T_p$ is the thrust of one propeller without the loss at the hull, and $\eta$ is the part of the rudder that stands in its stream. The force is that of {eq:rudder-force} with these two speeds. The hull turns with the rudder, because the water that the rudder throws to the side also pushes on the stern. The numbers $\varepsilon$, $\kappa$ and $\gamma_R$, the wake and the effect on the hull are those of a ferry with two propellers and two rudders [@wicaksono2021]. For another ship they are only a first guess.

When the ship goes astern, the rudders have no stream and do little. The autopilot uses the rudders first. What they cannot do at low speed, it does with different thrusts of the two propellers.

@@in rudder_ship.py: RudderShip.thrust, RudderShip.rudder_force, RudderShip.allocate

## A gyro against rolling {#sec:gyro}

\index{gyrostabilizer}Small boats roll a lot. A heavy wheel that turns fast in the hull can take a part of it away. The wheel stands in a frame, the gimbal, that can lean forward and backward. When the boat rolls with the rate $p$, the wheel wants to lean, and when it leans, it pushes against the roll. With the spin $K$ of the wheel in N m s and the angle $a$ of the gimbal this is

$$ {#eq:gyro}
\begin{aligned}
\text{moment on the hull:}\quad & -K\,\dot a\cos a\\
\text{gimbal:}\quad & I\,\ddot a = K\,p\cos a + T - G\sin a - (B + D\,|\dot a|)\,\dot a
\end{aligned}
$$

$I$ is the inertia of the gimbal, $G\sin a$ its weight, $B$ and $D$ its friction, and $T$ the torque of a small motor. The controller lets the gimbal lean with the rate $(k/K)\,p\cos a - l\,a$. The first part makes the moment $-k\,p\cos^2 a$ on the hull, which is damping. The second part brings the gimbal back to the middle. The model and the controller are those of `surveyUSV.m` in @mss2026. The entry works for every boat:

```yaml
gyro: {rotor_mass: 60, rotor_radii: [0.12, 0.24], rpm: 8000}
```

@@example
The survey USV of 9 m runs at 2 m/s with waves of 0.3 m and 3 s from the side. Without the gyro it rolls with a standard deviation of 2.1°, and with the gyro of 1.4°. In waves of 0.8 m and 4.5 s the gyro helps less: 3.1° and 2.5°. The gimbal can lean only 60°, and against higher waves the wheel is too small.
@@

A gyro moves fast, so the time step must be small. For the survey USV it must stay below 0.023 s, and the program says so if it does not. The entry `gyro: false` takes it out. When the gimbal reaches the end of its way, it stops at once. The small knock that this gives to the hull is not in the model.

@@in gyro.py: Gyro

## When a thruster loses its force {#sec:thrust-loss}

\index{thruster!loss of force}The force of each thruster is multiplied by a factor $\gamma_i$ between 0 and 1. The sea changes it when a propeller comes too close to the surface and sucks air, see {sec:immersion}. The scenario can also weaken an actuator from a certain time on. In this example the second one (the count starts at 0) has only 30 % of its force after 60 s:

```yaml
actuator_faults: [{actuator: 1, loss: 0.7, start: 60}]
```

The autopilot does not know this. The twin has to find it, see {ch:twin}.

@@in vehicles.py: Vehicle.gain, Vehicle.set_immersion; agent.py: Agent
