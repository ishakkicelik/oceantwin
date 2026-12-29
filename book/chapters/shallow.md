# Shallow water, walls and other ships

A ship pushes water aside and leaves waves behind it. In the open sea nobody else notices. In a harbour the ground is close, the walls are close, and small boats lie at the side. There the ship sinks deeper, the wall pulls it, and its waves shake the others. The program computes all this from the length, the beam, the draft, the volume and the speed of the hull. So it also works for a new vehicle.

All formulas of this chapter are for a flow without friction. They are good estimates, but they do not replace a computation of the flow around a hull.

## Squat {#sec:squat}

\index{squat}\index{sinkage}Under a ship in shallow water there is little room, so the water must flow faster there. Where water flows faster, its pressure is lower. The ship sinks deeper and changes its trim. This is called squat. A ship that runs too fast in a shallow channel can touch the ground because of it.

The measure for the speed is the depth Froude number $F_h = U/\sqrt{gh}$, with the speed $U$ through the water in m/s and the depth $h$ in m. @tuck1966 found the form of the law, and @ha2017 give the coefficients. The bow and the stern go down by

$$ {#eq:squat}
s_b = c_b\,\frac{V}{L^2}\,\frac{F_h^2}{\sqrt{F_c^2-F_h^2}},\qquad
s_s = c_s\,\frac{V}{L^2}\,\frac{F_h^2}{\sqrt{F_c^2-F_h^2}}
$$

where $V$ is the volume of the displaced water in m³ and $L$ the length in m. The program has two sets of coefficients. For slender ships with a block coefficient below 0.76 they are $c_b = 1.562$ and $c_s = 1.072$, the mean of nine container ships. For full ships they are 1.969 and 0.508, the mean of five tankers and bulk carriers.

In open water the critical value $F_c$ is 1. In a channel it is smaller, because the walls leave even less room [@delefortrie2024]:

$$ {#eq:critical}
F_c = \left[2\sin\!\left(\tfrac13\arcsin(1-m)\right)\right]^{3/2},\qquad m = \frac{0.98\,B\,T}{b\,h}
$$

$m$ is the blockage, the part of the channel that the ship fills. $b$ is the width of the water in m, which the program measures to both sides. The formula goes to infinity at the critical speed. A real ship does not, so the program keeps the value for $0.9\,F_c$ from there on. {fig:squat} shows the sinkage on the right.

@@fig squat
Left: the highest wave of two ships at one ship length from their track in deep water, {eq:kriebel}. Right: sinkage of the bow of the container ship in water of 11.5 m.
@@

@@example
The container ship has a draft of 8.5 m. In 11.5 m of water at 6 m/s its bow goes down by 0.42 m in open water. In a channel of 145 m the critical speed is only 6.1 m/s, and the bow goes down by 1.15 m.
@@

The mean of both values lowers the hull and the difference turns it. The results of a run have the largest squat and the smallest water depth below the keel.

\index{resistance!in shallow water}The faster flow below the hull also makes more friction. @raven2016 gives for the increase of the viscous resistance (see also @raven2019)

$$ {#eq:raven}
\frac{\Delta R}{R} = 0.57\left(\frac{T}{h}\right)^{1.79}
$$

The program uses it for the whole resistance, because its simple models do not split the parts. With 8.5 m of draft in 11.5 m of water the increase is 33 %.

@@in wake.py: sinkage, critical_froude, shallow_resistance, Neighbors._shallow

## The flow around a hull {#sec:hull-flow}

\index{source}To know what a ship does to its neighbours, the program needs the flow around it. A hull pushes water out at the bow and takes it back at the stern. Sources and sinks do the same. The program puts 14 of them on a line along the ship. With the section area $S(x)$, a parabola over the length, the part between $x_j$ and $x_{j+1}$ has the strength

$$ {#eq:sources}
q_j = -U\left[S(x_{j+1})-S(x_j)\right]
$$

in m³/s, where $x$ points to the bow. All strengths are scaled a little so that the sum of $q_jx_j$ is exactly $UV$. A source makes the velocity

$$ {#eq:induced}
\vect u(\vect r) = \sum_j\frac{q_j}{4\pi}\,\frac{\vect r-\vect r_j}{\left(|\vect r-\vect r_j|^2+r_c^2\right)^{3/2}}
$$

The small radius $r_c$ keeps the value finite inside the hull. It is half the width of the hull, and a tenth of the width for the images of the next paragraph. The free surface acts like a mirror for slow ships, so the strengths are doubled. The seabed is a mirror, too. The program adds two images above and two below, if the depth is less than three ship lengths.

\index{suction}**A wall.** Behind a wall stands the image of the ship at the same distance. The water between the ship and its image flows faster, and the pressure falls. The wall pulls the ship. The force on a source in a stream is given by the law of Lagally,

$$ {#eq:lagally}
\vect F = -\rho\sum_j q_j\,\vect u(\vect r_j)
$$

\index{bank effect}The program looks for walls on both sides at the bow, in the middle and at the stern. It does this every 0.5 s with the rays of {sec:ray-casting}. A sloping bank counts as a wall at the place where the water is half as deep as below the ship, or as deep as 1.5 drafts if this is less. An underwater vehicle feels the ground in the same way.

**Two ships.** Another ship feels the pressure of this flow along its whole length. Each section with the volume $V_i$ gets the force

$$ {#eq:passing}
\vect F_i = \rho V_i\left[(\nabla\vect u)\,(\vect u-\vect U_o)\right]
$$

where $\vect U_o$ is the velocity of the other ship over the ground. The bracket is the acceleration of the water at this place. Small vehicles take the flow at their middle as an extra current. When a ship passes, it first pushes the other one away, then pulls it, and pushes it away again ({fig:suction}, right).

@@fig suction
Left: the pull of a wall on the container ship. Right: a container ship passes the supply vessel at 4.5 m/s in water of 11.5 m, with 50 m between the two tracks. A negative force pulls the vessel toward the passing ship.
@@

@@in wake.py: Hull.sources, induced, Neighbors._suction, Neighbors._pressure, Neighbors._find_walls

## Waves behind a ship {#sec:wake}

\index{wake}\index{ship waves}Every ship leaves the same pattern, a wedge with two kinds of waves. The transverse waves follow the ship, and the divergent waves run out to the sides. The reason is simple. A wave stays in the pattern only if its crest keeps up with the ship. For a wave that runs at the angle $\psi$ to the course this means

$$ {#eq:stationary}
k\cos^2\psi = \frac{g}{U^2}\tanh(kh)
$$

with the wave number $k$. @michell1898 found how high these waves are behind a thin hull. The surface at the distance $x$ behind the ship and $y$ beside its track is an integral over all angles,

$$ {#eq:michell}
\zeta = \int A(\psi)\,\sin\left[k(\psi)\,(x\cos\psi-y\sin\psi)\right]\dd\psi
$$

$$ {#eq:amplitude}
\begin{aligned}
A &= -\frac{U^2}{\pi g}\;k^3\cos^2\!\psi\;\cdot 2S_mL\,\frac{\sin e-e\cos e}{e^3}\cdot P,\qquad e = \tfrac12kL\cos\psi\\
P &= \frac{1}{\tanh kh - kh/\cosh^2 kh}\int_0^1\tfrac32(1-s^2)\,\frac{\cosh k(h-sT)}{\cosh kh}\,\dd s
\end{aligned}
$$

$S_m = 1.5\,V/L$ is the largest section area in m². $P$ tells how much the deeper parts of the hull add to the waves. In deep water it is the integral of $\frac32(1-s^2)\,e^{-ksT}$. A submerged vehicle has one depth instead of the integral. A catamaran gets the factor $2\cos(k\,y_p\sin\psi)$ for its two hulls with the section area of one.

\index{stationary phase}At a point far behind the ship only two angles matter, those at which the phase of {eq:michell} does not change with $\psi$. The program finds them once for each speed and puts them in a table. This is the method of stationary phase. So the wake at any point is the sum of just two waves,

$$ {#eq:two-waves}
\zeta = \sum_{j=1}^{2}A(\psi_j)\sqrt{\frac{2\pi}{x\,|c_j|}}\;\sin\left[k_j(x\cos\psi_j-y\sin\psi_j)\pm\tfrac\pi4\right]
$$

where $c_j$ is the second derivative of the phase divided by $x$. The waves of the ship become plane waves for a boat that crosses them, and all formulas of {ch:waves} and {ch:seakeeping} hold for them.

In deep water the edge of the wake is always at 19.5° to the track. In shallow water it opens [@pethiyagoda2015]. Above the critical speed the transverse waves cannot follow, and only the divergent waves are left. {fig:wake_pattern} shows the waves in deep and in shallow water.

\index{Kriebel and Seelig}**Not too high.** The theory of Michell is made for thin hulls. For full and slow ships it gives waves that are far too high. @kriebel2005 made a formula from measured ship waves. The largest wave at one ship length from the track, from crest to trough, has the height

$$ {#eq:kriebel}
\begin{aligned}
H &= \left[1+8\tanh^3\!\left(0.45\left(\frac{L}{L_e}-2\right)\right)\right](F'-0.1)^2\,\frac{U^2}{g}\\
F' &= \frac{U}{\sqrt{gL}}\,\exp\!\left(2.5\,(1-C_B)\frac Th\right)
\end{aligned}
$$

$L_e$ is the length of the entrance, from the stem to the full width of the waterline. The program scales its waves down to this height when the theory gives more. The program took the formula from a report of the US Army Corps of Engineers [@scully2017].

@@fig wake_pattern
Waves behind the supply vessel at 7 m/s. In water of 8 m the depth Froude number is 0.79. The wedge is wider and the waves are higher. Note the different colour scales.
@@

A wave also cannot get too steep. The amplitude $a$ is limited so that $ka$ stays below 0.30. The waves end behind the ship where the phase of the transverse waves reaches 260 rad, or at 0.6 of the way that the ship has run. The energy of the waves travels with half the speed of the ship in deep water, so the pattern grows behind the ship.

A test compares the energy of these waves with the resistance integral of Michell. They agree within 1 %.

@@in wake.py: WaveTable, WaveTable.amplitude, WaveTable.at, measured_height, Hull.waves

## The bow wave {#sec:bow-wave}

\index{bow wave}At the stem the water rises. @noblesse2008 give its height from the speed, the draft and half the entrance angle $\alpha_e$ of the waterline,

$$ {#eq:bow-wave}
z_b = \frac{2.2}{1+U/\sqrt{gT}}\;\frac{\tan\alpha_e}{\cos\alpha_e}\;\frac{U^2}{g}
$$

but not more than $U^2/2g$, the height that the water can reach with its own speed. For the container ship at 7 m/s it is 1.1 m high.

The own bow wave has no effect on the ship that makes it. But a small boat that comes near the bow of a large ship feels it. The program takes the height of the water at 15 points below the boat. Their mean lifts the boat, and their slope turns it and pushes it away. Along the hull the water rises as a parabola to the crest and then falls like a wave of the length $2\pi U^2/g$. How fast it gets lower to the side is our own estimate: over a distance of one draft, or over the height of the wave if that is larger.

@@in wake.py: bow_wave, Hull.bow_surface

## The bow falls on the water {#sec:slamming}

\index{slamming}In high waves the bow of a small boat comes out of the water and falls back. The water must get out of the way very quickly, and it hits the bottom hard. The program looks at six pieces of the fore body, from $0.17L$ to $0.47L$ ahead of the middle. Each has the form of a wedge with the deadrise angle $\beta$. @wagner1932 found that the wetted half width of a wedge is $c = \frac\pi2\,z/\tan\beta$ at the depth $z$ of its keel. The force for a piece with the length $\Delta x$ is

$$ {#eq:slam}
F = \tfrac12\rho\pi^2\,\frac{c\,\dot z^2}{\tan\beta}\,\Delta x
$$

It acts while the piece goes down and as long as $c$ is smaller than the half width of the hull. The deadrise angle is 20° for every vehicle, which is an assumption. You can change it in the scenario.

@@in wake.py: Neighbors._slam

## What you can change {#sec:shallow-options}

All these effects are on from the start. The entry `vehicle_effects` in the part `ocean` turns single effects off or changes the deadrise angle:

```yaml
ocean:
  seabed_depth: 11.5
  vehicle_effects: {waves: true, suction: false, deadrise: 25}
```

The names are `waves`, `suction`, `shallow` and `slamming`. With `vehicle_effects: false` a vehicle does not feel any of them.

Some effects are missing. The program has no model for the flow under a keel that almost touches the ground. It has no lift of a hull that drifts, and no moment that turns the bow away from a bank. A ship that speeds up quickly makes other waves than the table for its speed.
