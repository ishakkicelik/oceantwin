# Hulls in waves

A cork follows every wave. A long ship does not, because several crests and troughs lie under it at the same time and their pushes cancel. This chapter shows how the program computes the motion of a floating hull in waves. It has two more parts: the slow push that makes a ship drift, and the water that comes on deck.

## The ship as a box {#sec:box}

\index{wave load}\index{box model}The program replaces the hull under water by a box and takes the mean of each wave over this box. The method and its formulas come from @jensen2004. The box has the same volume, the same waterline area and the same resistance against pitch as the real hull. With the block coefficient $C_B$, the waterline coefficient $C_w$ and the factor $C_I$ of the longitudinal inertia,

$$ {#eq:box}
L' = \sqrt{\frac{C_I}{C_w}}\,L,\qquad
B' = C_w\sqrt{\frac{C_w}{C_I}}\,B,\qquad
T' = \frac{C_B}{C_w}\,T
$$

A wave has the amplitude $a$ in m, the wave number $k$ in rad/m and the angle $\beta$ to the bow, where 0 means that it comes from behind. The wave number has the parts $k_x = k\cos\beta$ along the hull and $k_y = k\sin\beta$ across it. Two functions tell how much of the wave the hull feels:

$$ {#eq:box-mean}
\mu(\xi) = \frac{\sin\xi}{\xi},\quad
\sigma(\xi) = \frac{3\,(\mu(\xi)-\cos\xi)}{\xi^2},\quad
\xi_x = \tfrac12k_xL',\quad \xi_y = \tfrac12k_yB'
$$

$\mu$ is the mean height over the length and $\sigma$ is the mean slope. Both are 1 for a very long wave and go to zero for a short one. The surface that the hull feels has the height $\zeta_e$, the roll angle $\phi_e$ and the pitch angle $\theta_e$. For one wave with the phase $\vartheta$ of {eq:elevation} they are

$$ {#eq:effective-surface}
\begin{aligned}
\zeta_e &= a\,e^{-kT'}\,\mu(\xi_x)\,\mu(\xi_y)\cos\vartheta\\
\phi_e &= \phantom{-}a\,k_y\,e^{-kT'}\,\mu(\xi_x)\,\sigma(\xi_y)\sin\vartheta\\
\theta_e &= -a\,k_x\,e^{-kT'}\,\sigma(\xi_x)\,\mu(\xi_y)\sin\vartheta
\end{aligned}
$$

The factor $e^{-kT'}$ is there because the wave is weaker at the keel than at the surface. The velocity of the water gets the same factors. Sideways the hull feels the water at half the draft, with $e^{-kT'/2}$, and up and down it feels the water at the keel. The program adds all waves of the sea.

@@in ocean.py: WaveField.hull, _over_a_length; vehicles.py: equivalent_box

## The forces on the hull {#sec:wave-forces}

\index{seakeeping}The hull is at rest relative to the water when it moves with the surface that it feels. Every difference makes a force:

$$ {#eq:wave-motion}
\mat M_{RB}\,\dot{\vect\nu} + \mat M_A\,(\dot{\vect\nu}-\dot{\vect\nu}_w) + \mat D\,(\vect\nu-\vect\nu_w) + \mat G\,(\vect\eta-\vect\eta_e) = \vect F_{FK} + \dots
$$

$\vect\nu_w$ is the mean velocity of the water at the hull with its turn rates. $\vect\eta_e$ holds $-\zeta_e$, $\phi_e$ and $\theta_e$, and $\mat G$ is the stiffness of {sec:restoring}. $\vect F_{FK}$ is the mass of the ship times the acceleration of the water in the plane of the sea, as in {eq:froude-krylov}. The dots are the other forces of {eq:motion}.

This form has a good property. In very long waves the ship rides up and down like the water around it, whatever its coefficients are. A test checks this for three hulls with waves of 40 times the natural time $\sqrt{L/g}$.

The container ship uses the same surface and the same velocities in the equations of its own model. For heave and pitch, with the frequency $\omega_3$ of {eq:heave-frequency},

$$ {#eq:container-heave}
\begin{aligned}
\ddot z &= \omega_3^2(-\zeta_e - z) - 2\zeta_3\omega_3\,w_r + \tfrac12\dot w_w\\
\ddot\theta &= \omega_3^2(\theta_e-\theta) - 2\zeta_3\omega_3\,(q-q_w) + \tfrac12\dot q_w
\end{aligned}
$$

The damping ratio comes from the waves that a heaving hull makes, with the wave number $k_3=\omega_3^2/g$:

$$ {#eq:heave-damping}
\zeta_3 = \frac{\left[2\sin(\tfrac12k_3B)\,e^{-k_3T}\right]^2}{B}\sqrt{\frac{1}{8k_3^3T}}
$$

@@in vehicles.py: Ship._water, Ship.acceleration, ContainerShip.acceleration

@@fig sea_heave_pitch
Motion of the container ship at rest in waves from ahead. The dots are results of the program ShipX, a strip method, from the tables of @mss2004.
@@

\index{ShipX}{fig:sea_heave_pitch} compares the result with ShipX, a program that ship designers use. For waves longer than about one ship length the two agree well. For shorter waves the box is too simple, but there the ship hardly moves. The tests allow a difference of 0.12 in heave and 0.13 in pitch for the container ship, and 0.21 and 0.29 for the supply vessel, for waves from 1.5 to 4 ship lengths from three directions. These limits hold for size and phase together. The comparison is for a ship without speed. Roll is not part of it, because roll depends most of all on the damping, and that is an entry of the vehicle file ({sec:roll-damping}).

## The Otter {#sec:otter-waves}

A catamaran of 2 m has two slim hulls. The program takes the height of the surface at four points, 0.35 $L$ ahead of and behind the middle of each hull. The mean of the four is the heave of the surface. The difference between the sides gives the roll and the difference between bow and stern gives the pitch. The rates come from the same points 0.05 s earlier and later. The forces are those of {eq:wave-motion}, with the matrices of {sec:otter}. This is good for waves longer than the boat. Ripples that are shorter than 2 m can fall between the points.

@@in vehicles.py: Usv.surface, Usv.acceleration

## The slow push of the waves {#sec:drift}

\index{drift force}A floating hull throws a part of each wave back. The wave leaves some of its push on the hull, like a ball that bounces off a wall. This force is small compared with the forces that rock the hull. But it always points the same way, and so a ship without power drifts with the waves.

For a wave of the amplitude $a$ the mean force on a straight wall is $\frac12\rho g a^2$ per metre. On a hull it is

$$ {#eq:drift}
\bar F_x = \tfrac12\rho g a^2\,\alpha(k)\int \sin^2\!\chi\; n_x\,\dd s,\qquad
\bar F_y = \tfrac12\rho g a^2\,\alpha(k)\int \sin^2\!\chi\; n_y\,\dd s
$$

The integral goes over the part of the waterline that the wave hits. $\chi$ is the angle between the wave direction and the waterline and $(n_x, n_y)$ is the direction into the hull [@faltinsen1980]. The program takes a parabola for the waterline. $\alpha$ is the part of the wave energy that comes back. Long waves go under the hull. @fujii1975 give for a wall with a draft, as printed in @tsujimoto2008,

$$ {#eq:thrown-back}
\alpha = \frac{\pi^2I_1^2(x)}{\pi^2I_1^2(x)+K_1^2(x)},\qquad x = 2\,k\,T
$$

with the modified Bessel functions $I_1$ and $K_1$. In the original formula $x$ is $kT$, for a hull that is held in place. A free hull also makes waves by its own motion. The factor 2 is our own fit. It gives the best agreement with the side force on four ships in the tables of @mss2004. With it the force is within 35 % of the tables for these ships, for sea states with peak periods of 6, 8 and 10 s.

The container ship and the supply vessel do not need this estimate. For them there are tables from ShipX [@mss2004], which also know the effect of the speed.

@@fig sea_drift
Left: the part of the wave energy that a free hull throws back, {eq:thrown-back}. Right: the side force on the supply vessel in waves of 2 m with a peak period of 7 s from the side.
@@

\index{Newman's approximation}**Groups of waves.** Real waves come in groups, and the push is strong in a group of high waves. @newman1974 found a simple rule for two waves with different frequencies: take the geometric mean of their two mean forces. With this rule the force at any time is

$$ {#eq:newman}
F(t) = \left|\sum_i a_i\sqrt{Q_i^{+}}\;e^{\ii\vartheta_i}\right|^2 - \left|\sum_i a_i\sqrt{Q_i^{-}}\;e^{\ii\vartheta_i}\right|^2
$$

$Q_i$ is the mean force of wave $i$ for an amplitude of 1 m. $Q^{+}$ holds the positive values and $Q^{-}$ the negative ones [@standing1987]. This costs almost no time, because each sum is computed only once.

**Short waves.** The sea in the program ends at four times the peak frequency, see {sec:components}. The shorter waves have less than one per cent of the energy, but a small boat throws all of them back. Their push is added as a steady force.

@@example
Waves of 1 m with a peak period of 4 s come from the side. The Otter feels a mean push of 12 N and the survey boat one of 90 N. In {fig:sea_drift} the mean on the supply vessel is 117 kN, but in the highest group it is 872 kN for a short time.
@@

@@in drift.py: WaveDrift, thrown_back, waterline; vehicles.py: Vehicle.drift_force

## Water on deck {#sec:deck}

\index{water on deck}\index{green water}When a wave rises above the edge of a deck, water runs over it. It flows from side to side, and it leaves over the edges and through the freeing ports, the openings low in the bulwark. Its weight and its motion act on the ship. @dillingham1981 and @dillingham1986 computed this with the equations for shallow water. The program does the same, with a newer way to solve them.

The deck is covered by a grid of cells, for the supply vessel 11 by 8. In each cell $h$ is the depth of the water in m, and $u$ and $v$ are its velocities relative to the deck in m/s. Without the yaw rate the equations are

$$ {#eq:shallow-water}
\begin{aligned}
\frac{\partial h}{\partial t} + \frac{\partial (hu)}{\partial x} + \frac{\partial (hv)}{\partial y} &= q_{in}\\
\frac{\partial (hu)}{\partial t} + \frac{\partial}{\partial x}\left(hu^2+\tfrac12g'h^2\right) + \frac{\partial (huv)}{\partial y} &= h f_x - g'h\frac{\partial z_d}{\partial x}
\end{aligned}
$$

and the same for $v$. $z_d$ is the height of the deck. $f_x$, $f_y$ and $g'$ are the acceleration that free water has relative to the moving deck. It contains gravity, the acceleration of the ship and its turn rates. When the ship rolls, $f_y$ grows, and the water runs to the low side. The yaw rate $r$ adds $2rhv$ and $-2rhu$ to the two equations.

\index{shallow water equations}The flow between two cells comes from the method of Harten, Lax and van Leer with the treatment of the slope by @audusse2004. This scheme keeps the volume exactly, and water at rest stays at rest. The time step is limited to 0.8 of the largest stable one.

**Over the edge and through the ports.** An opening has water of the level $h_1$ on one side and $h_2$ on the other. The law of Bernoulli gives the speed at each height $z$, and the flow per metre of length is

$$ {#eq:over-edge}
q = 0.6\int\sqrt{2g'\Delta h(z)+v_s^2}\;\dd z
$$

$\Delta h$ is the difference of the two water levels at the height $z$, and $v_s$ is the speed of the water toward the edge. At the ports it is taken as zero. The factor 0.6 is common in calculations of how ships flood [@dankowski2015; @flare2020]. The level outside is the sum of all waves at the edge, minus the height of the moving edge.

**Forces.** Everything that the water on deck gains or loses in momentum, it takes from the ship. The force down is the weight of the water in the accelerated ship, $\rho h g'$ per square metre. On a tilted deck this weight also has a part along the deck. The ship sinks deeper under the weight, and the extra buoyancy takes this part away again. A small boat can carry more water than it weighs itself. So the program moves the boat and the water on its deck as one mass in every time step. Without this the computed motion would become unstable. Water that can move from side to side also makes the ship less stable. This comes out of the equations by itself. A hand calculation gives the loss of metacentric height as $i/\nabla$, where $i$ is the second moment of area of the free surface. A test finds the heel of a ship with water on deck within 5 % of this calculation. {fig:sea_deck} shows a run in high waves.

@@fig sea_deck
The supply vessel in waves of 6 m with a peak period of 10 s from the side. Top: mass of the water on deck. Bottom: the depth when most water is on deck. It is deepest in the corner at the stern.
@@

\index{freeing port}The program does not know everything here. The water that piles up at the side of the ship, its own bow wave, spray and water that falls from above are left out. Waves of other ships do count. Together with the righting arm of {sec:capsize} the weight of the water can turn a boat over. The freeing ports of the supply vessel have the smallest area that the Load Line Convention allows for a well of this length [@loadline].

@@in deck.py: Deck, Well, through, hll

The vehicle file describes a deck with a few rows: the distance from the middle, the half width and the height above the water. {ch:ownvehicle} shows how to add one.
