# Equations of motion

Every vehicle in the program is a rigid body with six ways to move. It can go forward, to the side and down, and it can turn about each of these three directions. One equation tells how the six velocities change under the forces. This chapter builds this equation piece by piece. The structure follows the book of @fossen2021. Most of the models come from his Marine Systems Simulator, a collection of MATLAB files that this book calls MSS [@mss2026]. MSS is still growing. This book means its state of 25 December 2026. Only the supply vessel follows an older state, see {sec:supply}.

## The six velocities {#sec:six-velocities}

\index{velocity vector}\index{body axes}The velocities are measured in the axes of the vehicle. The first axis points forward, the second to starboard and the third down. The vector

$$ {#eq:nu}
\vect{\nu} = \begin{bmatrix} u & v & w & p & q & r\end{bmatrix}^{\T}
$$

has the velocities $u$, $v$, $w$ in m/s along these axes and the turn rates $p$, $q$, $r$ in rad/s about them. Sailors have names for them: surge, sway, heave, roll, pitch and yaw. The forces and moments have the same order. $\vect\tau = [X, Y, Z, K, M, N]^{\T}$ has three forces in N and three moments in N m.

## One equation for all {#sec:equation}

\index{equation of motion}The water moves, too. Drag and most other forces of the water depend on the velocity of the vehicle relative to the water, not on the velocity over the ground. With the water velocity $\vect{u}_w$ in north, east and down and the rotation matrix $\mat R$ from {ch:axes}, the relative velocity is

$$ {#eq:relative}
\vect\nu_r = \vect\nu - \begin{bmatrix}\mat R^{\T}\vect u_w\\ \vect 0\end{bmatrix}
$$

The equation of motion is

$$ {#eq:motion}
\begin{aligned}
\mat M_{RB}\,\dot{\vect\nu} &+ \mat C_{RB}\,\vect\nu
+ \mat M_A\,\dot{\vect\nu}_r + \mat C_A(\vect\nu_r)\,\vect\nu_r + \vect d(\vect\nu_r) + \vect g\\
&= \vect\tau + \vect\tau_{wind} + \vect\tau_{water} + \vect\tau_{push}
\end{aligned}
$$

@@table motion-terms small
The terms of {eq:motion}.

| Term | Meaning | Section |
|---|---|---|
| $\mat M_{RB}\,\dot{\vect\nu}$ | inertia of the vehicle itself | {sec:mass} |
| $\mat C_{RB}\,\vect\nu$ | its forces from turning axes | {sec:coriolis} |
| $\mat M_A\,\dot{\vect\nu}_r$ | inertia of the water that must move away | {sec:added-mass} |
| $\mat C_A\,\vect\nu_r$ | the same for turning axes | {sec:coriolis} |
| $\vect d(\vect\nu_r)$ | drag and lift | {sec:damping} |
| $\vect g$ | weight and buoyancy | {sec:restoring} |
| $\vect\tau$ | thrusters, propellers and rudders | {ch:actuators} |
| $\vect\tau_{wind}$ | wind on the hull | {ch:wind} |
| $\vect\tau_{water}$ | pressure in water that speeds up | {sec:moving-water} |
| $\vect\tau_{push}$ | breakers, slow wave push, other ships, water on deck | {ch:seakeeping}, {ch:shallow} |
@@

The program solves the equation for $\dot{\vect\nu}$ and integrates it in time, see {sec:integration}.

@@in vehicles.py: Vehicle, Vehicle._fluid, Rov.acceleration, Auv.acceleration, Usv.acceleration, Ship.acceleration

## Mass and inertia {#sec:mass}

\index{mass matrix}The origin of the body axes is a fixed point of the vehicle, for example the middle of the waterline. The centre of gravity is usually somewhere else, at $\vect r_g$. The mass matrix of a body with the mass $m$ in kg and the inertia $\mat I_g$ in kg m² about its centre of gravity is

$$ {#eq:mrb}
\mat M_{RB} = \mat H^{\T}(\vect r_g)\begin{bmatrix} m\mat 1 & \mat 0\\ \mat 0 & \mat I_g\end{bmatrix}\mat H(\vect r_g),\qquad
\mat H(\vect r) = \begin{bmatrix}\mat 1 & \mat S^{\T}(\vect r)\\ \mat 0 & \mat 1\end{bmatrix}
$$

$\mat S(\vect r)$ is the matrix that makes the cross product, $\mat S(\vect r)\,\vect b = \vect r\times\vect b$. For ships the inertia is not known directly. The vehicle file then has the radii of gyration $r_{xx}$, $r_{yy}$, $r_{zz}$, and $I = m\,r^2$.

@@in hydrodynamics.py: transform, rigid_body_mass; frames.py: skew

## Added mass {#sec:added-mass}

\index{added mass}Someone who moves a plate quickly under water feels that it is heavier than in air. The plate must push water out of its way, and this water needs a force to speed up. The effect is called added mass. It acts only while the velocity changes. For a robot in water it is as large as its own mass, so nobody can leave it out.

**Long bodies.** The two torpedo-shaped vehicles are treated as a spheroid, an ellipsoid with a circular cross-section, with the half length $a$ and the half width $b$ in m. For this shape the exact values are known [@lamb1932; @imlay1961]. With $e = \sqrt{1-(b/a)^2}$ and $\ell = \ln\frac{1+e}{1-e}$,

$$ {#eq:lamb}
\begin{aligned}
\alpha_0 &= \frac{2(1-e^2)}{e^3}\left(\frac{\ell}{2}-e\right), &
\beta_0 &= \frac{1}{e^2} - \frac{1-e^2}{2e^3}\,\ell\\
k_1 &= \frac{\alpha_0}{2-\alpha_0}, &
k_2 &= \frac{\beta_0}{2-\beta_0}
\end{aligned}
$$

$$
k' = \frac{e^4(\beta_0-\alpha_0)}{(2-e^2)\left[2e^2-(2-e^2)(\beta_0-\alpha_0)\right]}
$$

The added mass is $k_1 m$ forward, $k_2 m$ to the side and down, and $k' I_y$ for pitch and yaw. A smooth spheroid has none in roll. The fins of a real vehicle have some, so roll gets 0.3 of the inertia as in `remus100.m`.

**ROV.** An open frame has no simple shape. The six values come from the sources in {ch:vehicles}.

**Boats and ships.** Forward the program uses the formula of @soding1982 for surface ships,

$$ {#eq:soding}
m_{A,x} = \frac{2.7\,\rho}{L^2}\left(\frac{m}{\rho}\right)^{5/3}
$$

where $L$ is the length in m. For the side and for turning it uses the regression of @clarke1983 for merchant ships. With the beam $B$, the draft $T$, the block coefficient $C_B$ and $s = \pi (T/L)^2$,

$$ {#eq:clarke-mass}
\begin{aligned}
Y'_{\dot v} &= s\left[1 + 0.16\,C_B\frac BT - 5.1\left(\frac BL\right)^2\right]\\
Y'_{\dot r} &= s\left[0.67\,\frac BL - 0.0033\left(\frac BT\right)^2\right]\\
N'_{\dot v} &= s\left[1.1\,\frac BL - 0.041\,\frac BT\right]\\
N'_{\dot r} &= s\left[\frac1{12} + 0.017\,C_B\frac BT - 0.33\,\frac BL\right]
\end{aligned}
$$

These numbers have no unit. The matrix has $\frac12\rho L^3\,Y'_{\dot v}$ for the side, $\frac12\rho L^5\,N'_{\dot r}$ for yaw, and $\frac12\rho L^4$ times the mean of $Y'_{\dot r}$ and $N'_{\dot v}$ between them. Heave gets the mass of the ship, roll 0.2 and pitch 0.8 of the inertia. These three fractions are those of `otter_legacy.m`. The survey boat uses this estimate. {fig:motion_added_mass} shows how the added mass depends on the shape. The Otter and the supply vessel have full matrices from potential theory in their files, and the container ship has the values of its own model. A catamaran of your own does not have such a matrix. It gets two more fixed values of that file: 1.5 times the mass of the hull to the side and 1.7 times the inertia in yaw.

@@in hydrodynamics.py: spheroid_mass, spheroid_added_mass, surge_added_mass, ship_added_mass

@@fig motion_added_mass
Left: the added mass of a spheroid as part of its own mass, after {eq:lamb}. For turning it is the inertia. Right: mass and added mass of the BlueROV2 Heavy.
@@

@@example
The REMUS 100 has a mass of 31.9 kg. Forward the added mass is only 3 % of this, because the nose cuts through the water. To the side it is 95 %.
@@

## Forces from turning axes {#sec:coriolis}

\index{Coriolis force}The axes of the vehicle turn with it. When a boat runs straight on over the ground and its axes turn, the velocity in its own axes changes although no force acts. Extra terms take care of this. For a symmetric mass matrix $\mat M$, split into four blocks of 3 by 3, with $\vect v = [u, v, w]^{\T}$ and $\vect\omega = [p, q, r]^{\T}$,

$$ {#eq:coriolis}
\mat C(\vect\nu)\,\vect\nu = \begin{bmatrix}
\vect\omega\times(\mat M_{11}\vect v + \mat M_{12}\vect\omega)\\
\vect v\times(\mat M_{11}\vect v + \mat M_{12}\vect\omega) + \vect\omega\times(\mat M_{21}\vect v + \mat M_{22}\vect\omega)
\end{bmatrix}
$$

The same formula works for the added mass, with the relative velocity. There it has a strong effect. The added mass to the side is larger than forward, and this makes a moment that turns a long body across the flow. It is called the Munk moment. Without a rudder or a fin a torpedo-shaped body cannot run straight.

For the mass of the vehicle itself, all types except the ROV use a form that depends only on the turn rates [@fossen2021, section 10.3]:

$$ {#eq:coriolis-cg}
\mat C_{RB}\,\vect\nu = \begin{bmatrix}
m\,\vect\omega\times(\vect v + \vect\omega\times\vect r_g)\\
-(\mat I_g\,\vect\omega)\times\vect\omega + \vect r_g\times\big[m\,\vect\omega\times(\vect v + \vect\omega\times\vect r_g)\big]
\end{bmatrix}
$$

\index{Munk moment}For the added mass of the AUVs and of the Otter the products that give pitch and yaw moments from the speed are left out, as in `remus100.m` and `otter.m`. The largest of them is the Munk moment, which turns a long body across its way. On a real vehicle the flow around the hull and the fins works against it, and nobody has measured this part for these vehicles.

@@in hydrodynamics.py: coriolis_force, coriolis_force_cg; hydrodynamics.py: reduced_coriolis_force

## Weight and buoyancy {#sec:restoring}

\index{restoring force}\index{buoyancy}A body under water has its weight $W$ at the centre of gravity $\vect r_g$ and its buoyancy $B$ at the centre of buoyancy $\vect r_b$, both in N. With $\vect k = \mat R^{\T}[0, 0, 1]^{\T}$, the direction down in the axes of the vehicle, the term on the left side of {eq:motion} is

$$ {#eq:restoring}
\vect g = -\begin{bmatrix}(W-B)\,\vect k\\ (W\vect r_g - B\,\vect r_b)\times\vect k\end{bmatrix}
$$

If the centre of gravity is below the centre of buoyancy, the moment brings the vehicle back upright.

\index{metacentric height}A boat at the surface is different. When it goes deeper, it displaces more water and gets more buoyancy. When it heels, the centre of the buoyancy moves to the low side. For small angles this acts like springs:

$$ {#eq:stiffness}
Z = -\rho g A_w\,z,\qquad K = -\rho g\nabla\,\overline{GM}_T\,\phi,\qquad M = -\rho g\nabla\,\overline{GM}_L\,\theta
$$

$A_w$ is the area of the waterline in m², $\nabla$ is the volume of the displaced water in m³, $z$ is the way down in m, and $\phi$ and $\theta$ are roll and pitch in rad. The metacentric heights $\overline{GM}$ in m are

$$ {#eq:gm}
\overline{GM} = \overline{KB} + \frac{I_w}{\nabla} - \overline{KG},\qquad
\overline{KB} = \frac13\left(\frac{5T}{2} - \frac{\nabla}{A_w}\right)
$$

$\overline{KB}$ and $\overline{KG}$ are the heights of the centre of buoyancy and of the centre of gravity above the keel. $I_w$ is the second moment of the waterline area in m⁴. For a ship across the hull it is

$$ {#eq:munro}
I_{w,T} = \frac{6\,C_w^3}{(1+C_w)(1+2C_w)}\;\frac{L B^3}{12}
$$

with the coefficient $C_w = A_w/(LB)$. Along the hull it is $0.7\,L^3B/12$, or another factor from the file of the vehicle. A catamaran has two slim hulls. The program adds the two waterlines, with the factor 0.8 along the hull, and the term with the distance of the hulls from the middle, $2 A\,y_p^2$, where $A$ is the waterline area of one hull. This term makes a catamaran so stiff in roll. The Otter does not need the formulas, because its file has the stiffness from the drawing of its hull. The stiffness acts at the centre of the waterline area, which is a little behind the middle of the ship. The matrix is moved there with $\mat H$ from {eq:mrb}.

@@in hydrodynamics.py: restoring_force; vehicles.py: Usv, Ship

## Large angles and capsize {#sec:capsize}

\index{righting arm}\index{capsize}The springs of {eq:stiffness} are right for small angles. A boat that heels to 40° is another matter. The side that dips into the water first makes the boat stiffer. Then the edge of the deck goes under water, and from there on the help gets weaker. Finally the water turns the boat over.

For large angles the program uses the righting arm $\overline{GZ}$. It is the horizontal distance in m between the line of the weight and the line of the buoyancy. The roll moment is $K = -\rho g\nabla\,\overline{GZ}(\phi)$ with

$$ {#eq:gz}
\overline{GZ}(\phi) = \overline{GM}_T\sin\phi + \left[\,\overline{KN}(\phi) - \overline{KM}\sin\phi\,\right]
$$

The first part depends on the loading and comes from the vehicle file. The bracket depends only on the shape of the hull. $\overline{KN}$ is the arm measured from the keel, and $\overline{KM}$ is the height of the metacentre above the keel for the same shape.

To find $\overline{KN}$ the program builds a simple hull with the length, beam, draft, block coefficient and waterline coefficient of the vehicle. Above the waterline its sides are vertical up to the deck. The program then heels this hull in steps of 2.5°. At each angle it looks for the waterline that leaves the displacement unchanged, cuts the hull there, and takes the centre of the part under water. For a box this gives the known formula for vertical sides,

$$ {#eq:wall-sided}
\overline{GZ} = \sin\phi\left(\overline{GM}_T + \tfrac12\,\overline{BM}\tan^2\phi\right)
$$

until the edge of the deck reaches the water. $\overline{BM}$ is $I_{w,T}/\nabla$.

@@fig motion_capsize
Left: the righting arm of four vehicles, divided by its largest value. The largest values are 0.91 m for the supply vessel, 0.61 m for the container ship, 0.18 m for the survey boat and 0.33 m for the Otter. Right: the survey boat under a moment that grows for 20 s.
@@

\index{vanishing stability}The angle at which the arm becomes zero is the angle of vanishing stability. Beyond it the boat does not come back by itself. It is 54° for the supply vessel, 57° for the container ship, 67° for the Otter and 100° for the survey boat. At a heel of 75° the program says that the boat has capsized and writes the time into the results. After that the boat only drifts.

@@example
In {fig:motion_capsize} a moment grows slowly on the survey boat. With 0.8 of the largest righting moment the boat heels to 27° and stays there. When the moment passes the largest value, the boat turns over within a few seconds. With linear stability the same moment gives a heel of 24° and nothing else happens. The old model would have called this boat safe.
@@

A sea can do this without any help. In the scenario `media/scenarios/passing_ship.yaml` the survey boat lies in waves of 2.5 m, and a ship of 83 m passes at a distance of about 14 m. The waves of the ship push the boat almost 8 m to the side. After 26 s it lies with its side to the waves, and a breaking wave hits it. The push of the breaker ({sec:breaker-push}) gives a roll moment of more than 1.3 kN m, but the largest righting moment is only 1.1 kN m. The boat turns over within about a second. In the same sea without the ship the boat lies 3 m away at this moment. There the breaker is weaker, and the boat never rolls more than 19°. The result is the same with an eighth of the time step. It needs an unlucky moment, though: we tried 16 seas with the same wave height, and only this one turned the boat over. The coefficient of the breaker is an assumption, so this shows how a capsize happens and not in which sea a real boat is lost.

\index{buoyancy!direction}The buoyancy does not act along the mast. Water pushes at a right angle to its own surface, so a heeled boat that sinks deeper is pushed up and not to the side. In waves the surface leans, and the push leans with it. The program turns the force of {eq:stiffness} in heave to this direction. A simple test shows that the parts fit together. We heeled the survey boat by 29°, pushed it down and let it go without any damping. It rolled and moved up and down for eight periods, and its energy stayed the same within 0.01 %.

A vehicle file needs one more number for this, the entry `depth`, the height from the keel to the deck in m. Without it, or with `stability: linear`, the moment grows with the angle without end as in {eq:stiffness}. The comparisons in {ch:checks} use the linear form, because the original models have it.

For NIVALIS and ARTEMIS 56 the arm is measured on the drawing of the hull ({sec:hull-drawing}). For all others the result belongs to the simple hull and not to the drawing of a real ship. How full this hull is in the middle is an assumption. For the container ship this alone changes the arm by 0.13 to 0.26 m between 30° and 60°. The hull is closed up to its deck, so no water runs in through a hatch. Deckhouses do not help. A wave crest at midships makes the arm of a real ship smaller for a moment, and this effect is missing. So you can see how a boat capsizes and compare two designs. You cannot prove with it that a real boat is safe.

@@in stability.py: Righting, form_arm, arms, monohull; vehicles.py: Vehicle.righting_arm; simulator.py: OVER

## Drag and lift {#sec:damping}

\index{damping}\index{drag}**ROV.** Each of the six motions has its own drag with a linear and a quadratic part:

$$ {#eq:rov-drag}
d_i = \left(D_{l,i} + D_{q,i}\,|\nu_{r,i}|\right)\nu_{r,i}
$$

**The linear part of the others.** For a slow motion the drag is close to a linear function. The program describes it with time constants, as in @fossen2021. A boat without power loses its side speed with the time constant $T_2$, so $D_{22} = M_{22}/T_2$, where $M_{22}$ is the mass with the added mass. In heave, roll and pitch the vehicle swings. There the file has the damping ratio $\zeta$, and

$$ {#eq:damping-ratio}
D_{ii} = 2\,\zeta_i\,\omega_i\,M_{ii},\qquad \omega_i = \sqrt{G_{ii}/M_{ii}}
$$

$\omega_i$ is the natural frequency in rad/s and $G_{ii}$ is the stiffness of {eq:stiffness}. On the AUVs the linear drag forward fades with $e^{-3U}$, where $U$ is the speed through the water in m/s. At speed the next two parts take over. The damping of the Otter has one more source, the waves that its hulls make, see {sec:otter}. {fig:motion_decay} shows how two hulls swing back.

@@fig motion_decay
The hulls of the survey boat and of the supply vessel are tilted by 10° and let go in calm water. The small boat rolls with a period of 1.4 s, the large ship with 10.5 s.
@@

\index{cross-flow drag}**Flow across the hull.** A hull that moves to the side has eddies behind it. The program cuts the hull into 20 strips and adds the drag of all strips:

$$ {#eq:cross-flow}
\begin{aligned}
Y &= -\tfrac12\rho\,T\,C_d\sum_j |v_r + x_j r|\,(v_r + x_j r)\,\Delta x\\
N &= -\tfrac12\rho\,T\,C_d\sum_j x_j\,|v_r + x_j r|\,(v_r + x_j r)\,\Delta x
\end{aligned}
$$

$x_j$ is the middle of the strip, measured from the middle of the hull, and $\Delta x = L/20$ its width in m. $T$ is the draft, or the diameter for an AUV. The same two sums with $w_r + x_j q$ give the force down and the pitch moment, with the beam in place of the draft. The sign of $x_j$ does not matter there, because the strips lie evenly ahead of the middle and behind it. On a catamaran both hulls have this drag, and in roll one of them goes down while the other one comes up. For boats and ships $C_d$ comes from the measurements of @hoerner as a function of $B/2T$. For the AUVs it is the drag of a cylinder with a finite length from @dnvc205. It depends on the Reynolds number, which is the speed across the hull times the diameter, divided by the viscosity of the water. {fig:motion_drag} shows both curves.

@@fig motion_drag
Drag coefficients for a flow across the hull. Left: ship sections, with three vehicles. Right: the REMUS 100. The jump near $2\times10^5$ comes from the change between two tables of the source.
@@

\index{lift}**A slender body at an angle.** A torpedo-shaped body that moves with the angle of attack $\alpha = \arctan(w_r/u_r)$ makes lift like a short wing [@beard2012]. With the diameter $D$, the area $S = 0.7\,LD$ and the aspect ratio $A\!R = D^2/S$,

$$ {#eq:lift-drag}
C_L = \frac{\pi\,A\!R\;\alpha}{1+\sqrt{1+(A\!R/2)^2}},\qquad
C_D = C_{D0} + \frac{C_L^2}{0.3\,\pi\,A\!R}
$$

$C_{D0}$ is the drag straight ahead. It is $0.42\,\pi b^2/S$. The number 0.42 is a measured value of @allen2000 for the REMUS. The forces are

$$ {#eq:lift-force}
\begin{aligned}
X &= \tfrac12\rho U^2 S\left(-C_D\cos\alpha + C_L\sin\alpha\right)\\
Z &= \tfrac12\rho U^2 S\left(-C_D\sin\alpha - C_L\cos\alpha\right)
\end{aligned}
$$

**Resistance of a ship.** At low speed the resistance of the supply vessel and of the survey boat is linear, at high speed it is quadratic. A smooth function goes from one to the other:

$$ {#eq:ship-resistance}
R(u) = (1-\eta)\,\frac{m+m_{A,x}}{T_1}\,u + \eta\,\frac{\sum F_{max}}{u_{max}^2}\,|u|\,u,\qquad
\eta = \tanh\frac{|u|}{u_c}
$$

$T_1$ is the time constant forward and $m_{A,x}$ is from {eq:soding}. $u_{max}$ is the speed at which the full thrust $\sum F_{max}$ of the main thrusters equals the resistance, and $u_c$ is the entry `crossover_speed`. So you do not need to know the resistance curve of a new ship. Its top speed and its thrust are enough. A catamaran has the same two parts with another change from one to the other, as in `otter.m`:

$$ {#eq:usv-resistance}
R(u) = \left(D_{11}\,e^{-3|u|} + \frac{\sum F_{max}}{u_{max}^2}\,|u|\right)u
$$

with $u$ in m/s in the exponent.

The yaw damping of the Otter grows with the turn rate by the factor $1 + 5\,|r|$ and its roll damping with $1 + 5\,|p|$, both rates in rad/s. These factors are those of `otter.m`. A catamaran without the entry `quadratic_damping` has $1 + 10\,|r|$ in yaw and no such factor in roll.

**Side forces at speed.** A hull that runs forward at a small angle to its way makes lift, too. With the entry `damping_at_speed: clarke` a ship gets the linear terms of @clarke1983:

$$ {#eq:clarke-damping}
\begin{bmatrix}Y\\N\end{bmatrix} = -\tfrac12\rho L^2 s\,|u_r|
\begin{bmatrix}
1+0.4\,C_B\frac BT & L\left(-\frac12+2.2\frac BL-0.08\frac BT\right)\\[1mm]
L\left(\frac12+2.4\frac TL\right) & L^2\left(\frac14+0.039\frac BT-0.56\frac BL\right)
\end{bmatrix}
\begin{bmatrix}v_r\\r\end{bmatrix}
$$

The survey boat uses this. The supply vessel does not, because its model is made for keeping a position at low speed.

@@in hydrodynamics.py: CrossFlowDrag, hoerner_drag, cylinder_drag, lift_drag_force, clarke_damping; vehicles.py: Ship.surge_resistance, Usv.resistance

## Resistance from the form of a ship {#sec:holtrop}

\index{resistance!of a ship}\index{Holtrop, method of}{eq:ship-resistance} needs the top speed of the ship. If the form of the hull is known, the resistance can be estimated without it. The type `rudder_ship` uses the method of @holtrop1982 in the version of @holtrop1984. It is a regression: many model tests and trials of merchant ships, tugs and trawlers were put into one set of formulas. The resistance is the sum

$$ {#eq:holtrop}
\begin{aligned}
R &= (1+k_1)\,\tfrac12\rho u^2 S\,C_F + R_W + R_B + R_{TR} + R_A + R_{APP}\\
C_F &= \frac{0.075}{\left(\log_{10}\dfrac{uL}{\nu} - 2\right)^2}
\end{aligned}
$$

$S$ is the wetted surface in m², $\nu$ is the kinematic viscosity in m²/s, and $C_F$ is the friction line of the ITTC. The factor $1+k_1$ adds the effect of the form. $R_W$ is the resistance of the waves, $R_B$ that of a bulb near the surface, $R_{TR}$ that of a transom under water, $R_A$ an allowance for a real hull that is not as smooth as a model, and $R_{APP}$ that of the rudders, shafts and fins. The formulas for these parts are long, and we do not repeat them here. They need the main dimensions, four coefficients of the form and the areas of the transom and the bulb. The method is made for Froude numbers up to 0.4.

Our code gives the resistance of the example in the paper of 1982 within 1.1 %. This checks the code and not the method. For a hull that is not like the ships behind the regression the error can be much larger.

@@in resistance.py: friction, holtrop; rudder_ship.py: RudderShip.surge_resistance

## Roll damping {#sec:roll-damping}

\index{roll damping}Of all motions of a boat the roll dies down most slowly. The waves that the hull makes take only a little of its energy. Most of the rest is lost in eddies at the bilge and at the keel and in the friction along the hull. The eddies take more and more when the boat rolls harder, so one fixed damping ratio is not enough for large angles. @falzarano2015 review the methods with which this damping has been predicted, and describe the method of today in detail.

For a boat that rolls freely in calm water the program can use

$$ {#eq:roll-decay}
\ddot\phi + 2a\,\dot\phi + b\,|\dot\phi|\,\dot\phi + c\,\dot\phi^3 + \omega_4^2\,\frac{\overline{GZ}(\phi)}{\overline{GM}_T} = 0
$$

$\omega_4$ is the natural frequency of the roll in rad/s. The damping has a linear, a quadratic and a cubic part with $a$ in 1/s, $b$ in 1/rad and $c$ in s/rad². This is the form that the guideline of the ITTC uses [@ittc2024]. In the vehicle file it looks like this:

```yaml
roll_damping: {linear: 0.25, quadratic: 0.3}
```

Without this entry the roll keeps the linear damping of {eq:damping-ratio}. To compare the two, we ask which linear damping would take the same energy out of one roll with the amplitude $\phi_a$. The answer is a damping ratio that grows with the angle:

$$ {#eq:roll-ratio}
\zeta_4(\phi_a) = \frac{1}{\omega_4}\left[a + \frac{4}{3\pi}\,b\,\omega_4\phi_a + \frac38\,c\,(\omega_4\phi_a)^2\right]
$$

The program does not calculate $a$, $b$ and $c$ from the shape of the hull. Formulas for this exist, but we had no data to check our own version of them. The values come from a test with the boat, and {sec:roll-test} shows how to do it.

@@in roll.py: equivalent_damping, equivalent_damping_irregular; vehicles.py: Vehicle.roll_resistance, Vehicle.roll_damping

## From where does a boat come back? {#sec:safe-region}

\index{safe region}\index{capsize!safe region}At every moment a rolling boat has an angle and a rate. From some of these states it comes back, from others it turns over. In calm water one closed curve lies between the two kinds. Its corners are the angles of vanishing stability on both sides. The left picture of {fig:motion_safe} shows it.

Waves change this picture. @falzarano1992 studied a small ship in regular waves with the methods of dynamical systems. In low waves the edge of the safe region is a smooth line. In higher waves it becomes a fractal. Narrow tongues of lost states reach into the safe region, as in the middle picture. Two runs that begin almost in the same state can then end differently, and nobody can say before which of them capsizes. @falzarano1995 combine this view of the first rolls with the steady roll that a ship reaches after many waves. The program does the same with the data of your boat.

It uses one equation for the angle $x$ between the deck and the surface of the wave. The boat lies with its side to regular waves of the height $H$, the frequency $\Omega$ and the wave number $k = \Omega^2/g$:

$$ {#eq:roll-wave}
\begin{aligned}
\ddot x + 2a\,\dot x + b\,|\dot x|\,\dot x + c\,\dot x^3 + \omega_4^2\,\frac{\overline{GZ}(x)}{\overline{GM}_T} &= m + f\cos\Omega t\\
f &= \tfrac12\,\mu\,s\,k\,H\,\Omega^2
\end{aligned}
$$

$m$ is a steady push, for example of the wind, in rad/s². $s$ is the share of the wave slope that the hull feels, because a wide hull lies across a part of a short wave. $\mu$ is the share of the hull itself in the moment of inertia of the roll. The water around the hull has the other share, and it turns with the wave anyway.

\index{Melnikov}The method of Melnikov [@guckenheimer1983] gives the wave at which the edge begins to break up. Follow the edge once from one corner to the other. On this way the damping takes energy and the wave can give some. When the wave can give as much as the damping takes, the first tongues appear:

$$ {#eq:melnikov}
f_c = \frac{\int\left(2a\,v^2 + b\,|v|^3 + c\,v^4\right)\mathrm dt}{\left|\int v\,e^{\mathrm i\Omega t}\,\mathrm dt\right|}
$$

$v$ is the roll rate on the edge in calm water, and the integrals go over the whole way. One command does the work:

```bash
oceantwin roll supply_vessel
oceantwin roll supply_vessel --height 12 --period 10.2 --map safe.png
```

@@fig motion_safe
States from which a ship comes back, in blue. Left and middle: a ship with the hull of our supply vessel and a damping ratio of 0.05, in calm water and in waves with its own roll period of 10.2 s. The black line is the edge in calm water without damping. Right: how much of the area inside this line is left when the waves grow, for two dampings. The dashed line is the wave of {eq:melnikov}.
@@

@@example
The two ships in {fig:motion_safe} have the same hull and the same righting arm. Only the damping is different. With a ratio of 0.05 the edge begins to break up in waves of 7.7 m. In waves of 12 m a fifth of the safe states is lost, in waves of 15 m more than half. With 0.15, the value in our vehicle file, nothing like this happens below 23 m, and a wave of this length cannot be higher without breaking. @falzarano2010 report the same tendency for a patrol vessel. They write that the amount of damping has a large effect on its critical behaviour, and that most rules for stability look only at the righting arm.
@@

The wave of {eq:melnikov} is not the wave that turns the boat over from rest. It is the wave from which the safe region gets smaller, and the theory behind it is made for small damping and small waves. The equation also knows nothing of sway, heave, speed, breaking waves and water on deck. @falzarano1994 found for an ocean survey vessel that a large roll is closely tied to sway and yaw, so this matters. In low waves the equation and the simulator with all six motions agree within 5 %. In very high waves they do not. When the waves grew slowly and water could come on deck, our supply vessel turned over in the simulator at about 20 m with both dampings. For the ratio 0.15 this is below the wave of {eq:melnikov}. So use the map to compare two designs and to find the dangerous periods, and then test these waves in the simulator. No map can say that a real boat is safe.

@@in roll.py: RollMotion.push, RollMotion.curve, RollMotion.melnikov, RollMotion.critical_height, RollMotion.safe_map, RollMotion.safe_share

## The container ship {#sec:container-model}

\index{container ship}The container ship does not use the terms above for its motion in the plane of the water and in roll. It has the model of @son1981, which was made from tests with a model of this ship. The forces are polynomials in $v$, $r$ and $\phi$ with about 60 measured coefficients. They are in Table 2 of the paper and in the class, so this book does not print them again. The variables have no unit there: speeds are divided by the speed of the ship $U$, turn rates by $U/L$, and forces by $\frac12\rho L^2U^2$.

\index{metacentric height}The metacentric height has a large effect on this ship, so the roll moment needs care. The side force $Y'_H$ of the hull acts 0.65 of the draft above the keel. With the height $\overline{KM}$ = 10.39 m of the metacentre, the roll moment of the hull and the damping of the roll are

$$ {#eq:ship-roll}
K' = -\frac{\overline{KM}-\overline{GM}-0.65\,T}{L}\,Y'_H - 0.000021\,\phi - \frac{L}{U}\,(I'_x+J'_x)\,\kappa\,\omega_4\,p'
$$

where $\omega_4$ is the natural frequency of the roll. The number $\kappa$ is 0.1 up to a Froude number of 0.1 and 0.2 from 0.2 on, with a straight line between them. The righting moment and the moment of the rudder come on top.

**The axes.** The model knows roll, but no heave and no pitch. Its $v$ and $r$ lie in the axes of the leaning ship. In the paper the ship then moves sideways with $v\cos\phi$ and turns with

$$ {#eq:ship-yaw}
\dot\psi = r\cos\phi
$$

A ship that leans and stays level fore and aft has a pitch rate in its own axes, and {eq:euler-rate} needs this rate as well. The program therefore takes $v$ and $r$ of the model from the motion in the plane of the water, and turns its accelerations back into the axes of the ship. A gyroscope on board then measures what it would measure on a real ship.

**The paper and the MATLAB file.** The file `container.m` differs from the paper in four places. It uses one value for the flow at the rudder where the paper has two ({sec:ship-rudder}). It leaves out that the centre of gravity lies 0.018 of the length behind midship. It has a constant roll damping. And it has $-0.000588$ for a coefficient of the roll moment that is $-0.000558$ in the paper. {eq:ship-roll} gives the second number, so the first is a typing error. OceanTwin follows the paper. The entry `coefficients: mss` in the vehicle file gives the numbers of `container.m`. {sec:check-maneuvers} compares both with measured turns.

For heave and pitch the program adds two simple oscillators with the natural frequency

$$ {#eq:heave-frequency}
\omega_3 = \sqrt{\frac{g}{2T}}
$$

after @jensen2004. The model is made for a ship that moves forward. Below 1 m/s the program computes the forces for 1 m/s, so the ship cannot stop or go astern. {fig:motion_turn} shows its turning circles.

@@in vehicles.py: ContainerShip, ContainerShip.horizontal, ContainerShip.acceleration

@@fig motion_turn
Turning circles in calm water. The rudder goes over at the origin. The container ship needs more than a kilometre to turn round.
@@

@@example
With 10° of rudder the container ship turns with a radius of 704 m. Its speed falls from 7.3 to 5.9 m/s during the turn, and it leans 3.8° to the outside. The REMUS 100 turns with a radius of 21.6 m at the same rudder angle.
@@

## In water that speeds up {#sec:moving-water}

\index{Froude-Krylov force}Under a wave the water itself speeds up and slows down. The pressure that moves the water also acts on a body in it. For a body with the volume $\nabla$ this force is

$$ {#eq:froude-krylov}
\vect F = \rho\nabla\,\mat R^{\T}\left(\frac{\partial\vect u_w}{\partial t} + (\nabla\vect u_w)\,\vect u_w\right)
$$

at the centre of buoyancy. The bracket is the acceleration of the water at this place, from {eq:orbital} and the current. The second part of the load is in the added mass. The term $\mat M_A\,\dot{\vect\nu}_r$ needs the change of the water velocity that the vehicle meets on its way:

$$ {#eq:path-rate}
\frac{\dd}{\dd t}\left(\mat R^{\T}\vect u_w\right) = \mat R^{\T}\left(\frac{\partial\vect u_w}{\partial t} + (\nabla\vect u_w)\,\mat R\,\vect v\right) - \vect\omega\times\left(\mat R^{\T}\vect u_w\right)
$$

The last part is there because the axes turn. With both parts a small robot without power moves with the water, as it should.

Robots and small boats take the water velocity at one point. This is good while the waves are much longer than the vehicle. Boats at the surface and ships need more care, see {ch:seakeeping}.

@@in vehicles.py: Vehicle._fluid; ocean.py: Ocean.flow

## Contact with the ground, walls and other vehicles {#sec:contact}

An underwater vehicle cannot leave the water. When its centre comes closer than half its height to the surface, the program holds it there and takes away the part of its velocity that points up.

\index{contact}\index{collision}At the ground, at a structure and at another vehicle the program computes a contact. A hit is short. The forces of the water have no time to change anything, only the impulse at the point of contact counts. The water around the hull has to change its motion together with the hull, so the mass in this moment is the rigid mass and the added mass together:

$$ {#eq:contact-momentum}
(\mat M_{RB} + \mat M_A)\,(\vect\nu^{+} - \vect\nu^{-}) = \sum_i \mat J_i^{\T}\,\vect p_i
$$

$\vect\nu^{-}$ and $\vect\nu^{+}$ are the velocities before and after the hit, $\vect p_i$ is the impulse at point $i$, and $\mat J_i$ gives the velocity of this point. The energy of ship collisions has been found from the momentum with the added mass since @minorsky1959.

The impulse can push but not pull. It is as large as needed to send the point back with a part $e$ of the speed $v_n$ of the approach. Friction works along the surface, and its impulse is at most $\mu$ times the one that pushes:

$$ {#eq:contact-rules}
v_n^{+} = -e\,v_n^{-}, \qquad p_n \ge 0, \qquad |\vect p_t| \le \mu\,p_n
$$

Several points can touch at the same time. The program goes through them again and again until nothing changes any more, a method known from computer games [@catto2005]. When two vehicles meet, the same impulse acts on both in opposite directions, so their momentum together stays the same.

A vehicle that lies on the ground or leans on a wall must not bounce, and it must not creep. So only the speed from before the time step bounces, not the speed that the weight gives in one step.

For the contact the hull is a block with round edges, and a ship has a wedge as its bow. The program assumes $e = 0.2$ and $\mu = 0.4$. Both depend on the material, and you can change them in the scenario:

```
contact: {restitution: 0.1, friction: 0.3}
```

With `contact: false` nothing stops a vehicle. The results list every contact with its partner, its time, the speed, the impulse and the lost energy.

@@in contact.py: Contact, solve, meet, between; simulator.py: Simulator._limit_position

@@example
A BlueROV2 Heavy swims against a quay with 0.4 m/s. Its mass with the added mass is 17.0 kg. The impulse is $(1 + 0.2)\cdot 17.0\cdot 0.4$ = 8.16 N s, and $\tfrac12(1 - 0.2^2)\cdot 17.0\cdot 0.4^2$ = 1.31 J are lost. The simulation gives 8.15 N s and 1.30 J.
@@

## The cable of a robot {#sec:tether}

\index{tether}\index{cable}Most ROVs hang on a cable, the tether. It carries data, but it also pulls. In a current the drag of 50 m of cable can be larger than the drag of the robot. The entry `tether` puts a cable between an ROV or AUV and another vehicle, or a fixed place:

```yaml
vehicles:
  - {name: boat, model: survey_boat, start: [0, 0, 0],
     mission: {type: hold}}
  - name: rov
    model: bluerov2_heavy
    start: [0, 6, 14]
    tether: {to: boat, at: [-1.9, 0, -0.2], length: 60}
```

\index{lumped mass}The cable is a chain of 20 parts, a method that goes back to @walton1960 and is common today [@hall2015]. On each part act its weight minus its buoyancy, the drag, and the tension. With the velocity $\vect v_r$ of the water relative to the part, split into $\vect v_n$ across the cable and $\vect v_t$ along it, the drag on a part of the length $l_0$ and the diameter $d$ is

$$ {#eq:cable-drag}
\vect F = \tfrac12\rho\,d\,l_0\left(C_n|\vect v_n|\,\vect v_n + \pi C_t|\vect v_t|\,\vect v_t\right)
$$

with $C_n$ = 1.2 and $C_t$ = 0.01 from @benzon2022. The added mass across the cable is that of a cylinder. On the ground the cable lies still.

\index{constraint}**Why the tension needs care.** The cable is very stiff. As a normal spring it would need time steps of less than a millisecond. The program does it in another way. It asks which tensions $T_i$ make each part just as long at the end of the time step as it should be, $l_0(1+T_i/EA)$, and solves for all of them at once. $EA$ is the stiffness in N. A cable can pull but not push, so no tension may be negative. The mass of the robot and that of the boat are in the same equations. A cable that becomes tight therefore stops the robot, and the robot pulls the boat. This is known as a constraint with compliance [@servin2006; @macklin2016].

@@fig motion_tether
A cable between a boat and an ROV that is 25 m away and 15 m deep, in a current to the east. Left: cables of 30, 33, 40 and 50 m in a current of 0.5 m/s. Right: the pull of the cable of 40 m on the ROV.
@@

The usual values belong to the Fathom ROV Tether of Blue Robotics: 7.6 mm thick, 43 g per metre, and a breaking load of 1520 N. When the tension is higher than this, the cable breaks and pulls no more. In fresh water this cable floats without weight. In the sea it rises a little.

@@example
{fig:motion_tether} shows how much a cable matters. In a current of 0.5 m/s, 40 m of cable pull at the ROV with 12.5 N. At 1 m/s it is 49 N, because the drag grows with the square of the speed. A shorter cable is not always better: a cable that is almost straight has a small bow, and a small bow needs a high tension.
@@

The results have the tension at the robot, the largest tension of the run, and the shape of the cable. The viewer draws it, and ROS 2 has the topics `/rov/tether` and `/rov/tether/tension`. The scenario `tethered_rov` shows a BlueROV2 that looks at a pipeline below a survey boat.

The model has no bending stiffness. A tight cable in a current also swings because of the vortices behind it, and this raises its drag. The program does not include this, and it does not include the motion of the water in waves. The cable passes through structures, and there is no winch.

@@in tether.py: Tether, Tether.step, Tether.lay, Tether.update

## A gripper and loose objects {#sec:gripper}

\index{gripper}\index{loose object}\index{mission!carry}An ROV often has to pick something up. The scenario `rov_gripper` shows it. The objects are in a list, the ROV gets the entry `gripper`, and the mission `carry` does the work:

```yaml
objects:
  - {name: instrument, type: cylinder, size: [0.05, 0.28],
     mass: 1.6, at: [3, 1.5], heading: 110}
vehicles:
  - name: rov
    model: bluerov2_heavy
    start: [0, 0, 7]
    gripper: {}
    mission: {type: carry, object: instrument, to: [5, -2.6]}
```

An object is a `sphere`, a `cylinder` or a `box`. Without a depth in `at` it lies on the seabed.

@@fig photo_gripper
An ROV carries the instrument of the scenario `rov_gripper`. The picture is from Gazebo.
@@

**A loose object.** It has the mass $m$ and the volume $V$, and it moves but does not turn. With its velocity $\vect v$, the velocity $\vect u$ of the water and $\vect v_r = \vect v - \vect u$ its motion is

$$ {#eq:loose-object}
(m + C_a\rho V)\,\dot{\vect v} = (m - \rho V)\,\vect g + \rho V(1 + C_a)\,\dot{\vect u} - \tfrac12\rho\,C_d\,|\vect v_r|\,\mat A\,\vect v_r + \vect F_s
$$

$\mat A$ has the area of the object across each of its axes and $\vect F_s$ is the force of the seabed. Its friction holds the object until the water pushes harder. At the surface only the part of the object below the water counts, so a light object floats with the right draft. A sphere has $C_a$ = 0.5 and $C_d$ = 0.47. For cylinders and boxes both are 1.0, which we assumed. You can give other numbers with `added_mass` and `drag`.

@@example
A sphere of 0.1 m and 1 kg weighs 4.5 N in sea water. It sinks with the speed at which the drag is just as large, $\sqrt{2\cdot 4.5/(1025\cdot 0.47\cdot 0.00785)}$ = 1.55 m/s.
@@

**In the jaws.** When the jaws close around an object, it becomes a part of the ROV. Its mass, added mass, weight and buoyancy are added to those of the ROV at the place of the jaws. The momentum of both together does not change in this moment. The centre of gravity moves forward, so the ROV puts its bow down until the autopilot has found the new thrust. The autopilot and the digital twin do not know the object. They only see that the ROV behaves in another way.

\index{friction!of the jaws}The jaws hold the object with friction. With the force $F_j$ of the jaws and the coefficient $\mu_j$ they can carry

$$ {#eq:jaws}
F_{max} = 2\,\mu_j\,F_j
$$

The program computes in every time step how much force the object needs, with its weight in water, its drag and its acceleration. When this is more than $F_{max}$, the object slips out and falls.

The opening of 62 mm and the force of 97 N belong to the Newton Subsea Gripper [@newtongripper]. The place of the jaws, $\mu_j$ = 0.4, the time of 1 s to close and the largest distance of 5 cm at which they reach an object are our assumptions.

@@example
The instrument weighs 10.2 N in water, and the jaws can carry $2\cdot 0.4\cdot 97$ = 78 N. In the current and the waves of the scenario the ROV puts it down 3 cm from the wanted place, in calm water 1 mm. When it lifts the instrument, the bow goes down by 23°, and it takes about 20 s until less than 5° are left. When it lets go, the bow comes up by 34°, because the autopilot still pushes against a weight that is gone. In calm water it also carries the same instrument with a mass of 5 kg, but then the bow jumps up almost to the vertical when it lets go. With 8 kg the autopilot does not lift it from the ground, and with 9 kg it slips out of the jaws.
@@

The mission knows the true place of the object. To find it with a camera or a sonar is a task for your own program. In ROS 2 the services `/rov/gripper/close` and `/rov/gripper/open` move the jaws, and three topics give their width, their load and the name of the object that they hold.

Loose objects do not touch vehicles and structures, and they do not roll on the ground. The gripper itself has no drag and no weight. In Gazebo the jaws do not move.

@@in gripper.py: LooseObject, Gripper, Carry

## A robot with joints {#sec:snake}

\index{snake robot}\index{joint}The Eelume is a robot like a snake. Nine links hang together with eight joints, and a motor in each joint bends the body. When it bends, its mass, its drag and the place of its thrusters change. So {eq:motion} is not enough. The program looks at every link alone. The velocity of link $i$ follows from the velocity $\nu$ of the middle link and from the rates $\dot\theta$ of the joints:

$$ {#eq:snake-links}
\nu_i = \mat J_i(\theta)\begin{bmatrix}\nu\\ \dot\theta\end{bmatrix}
$$

The matrix $\mat J_i$ depends on the shape. Each link is a cylinder with its own mass and added mass $\mat M_i$, its own drag, weight and buoyancy. The forces of all links add up to one equation for the whole robot:

$$ {#eq:snake-motion}
\sum_i \mat J_i^{\top}\mat M_i\mat J_i\begin{bmatrix}\dot\nu\\ \ddot\theta\end{bmatrix}
= \begin{bmatrix}0\\ \tau_m\end{bmatrix} + \sum_i \mat J_i^{\top}\left(f_i - \mat M_i a_i\right)
$$

$\tau_m$ are the torques of the motors in N m, $f_i$ are all other loads on the link, and $a_i$ is the part of its acceleration that comes from the speeds alone. The robot does not feel waves, and all links are in the same current.

The shape is an entry of the autopilot. It is a list with a time in s and the eight angles in degrees. This part of the scenario `snake_robot` bends the robot to a U after 40 s:

```yaml
autopilot:
  shape:
    - [0, [0, 0, 0, 0, 0, 0, 0, 0]]
    - [40, [40, 0, 40, 0, 40, 0, 40, 0]]
```

Joints 1, 3, 5 and 7 bend it to the side, the others up and down. The thrusters and the motors work together, because a thrust far from the middle also bends the body. The gains of the controller come from @mss2026. With these gains a bent robot answers so fast that a usual digital controller needs steps below 6 ms. So the program computes the feedback for the state at the end of the step, a method of @tan2011. It is stable with the usual step.

@@in snake.py: Snake, Snake.motion; autopilot.py: SnakeAutopilot

## Compared with MATLAB {#sec:mss-check}

Tests compare the accelerations of all models with the original MATLAB files for many states. The ROV, the REMUS 100, the Otter and the container ship agree within a relative difference of $10^{-10}$, the supply vessel within $10^{-9}$. Whole runs agree as well: the turning circle, the zigzag and the simulators of MSS are in {sec:check-maneuvers}. This says nothing about how close the models are to the real vehicles. For that you need measurements, and {ch:limits} comes back to this.
