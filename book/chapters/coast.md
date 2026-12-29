# Waves near the coast

Far from land a sea looks the same everywhere. Near the coast it changes from place to place. A breakwater stops the waves, shallow water turns them and makes them higher, the surf limits them, and a quay throws them back. A boat that works in a harbour meets all of these effects within a few hundred metres.

The program computes them once, when it loads a scene. The results are maps of the wave height and of the wave direction. The vehicles, the sensors and the pictures read the same maps, so a harbour that looks calm is calm for the boat, too. The entry `coast_effects: false` under `ocean` switches everything in this chapter off.

## Shelter behind a breakwater {#sec:shelter}

\index{diffraction}\index{breakwater}\index{shelter from waves}Light behind a wall leaves a sharp shadow. Waves on the water do not. They bend around the end of a breakwater into the calm area. This is called diffraction. The exact solution for a thin wall goes back to Sommerfeld, and @penney1952 used it for breakwaters.

The program looks at each direction of the sea on its own. For a wave from one direction, every point in the scene is either in the shadow of an obstacle or it is not. The important quantity is the position beside the line of the shadow, without a unit:

$$ {#eq:sigma}
\sigma = 2\sqrt{\frac{k\,r}{\pi}}\;\sin\frac{\gamma}{2}
$$

Here $k$ is the wave number in rad/m, $r$ is the distance to the end of the breakwater in m, and $\gamma$ is the angle between the direction from which the wave comes and the direction in which the end of the breakwater is seen. $\sigma$ is negative in the shadow. The height of the wave as part of the open sea is then

$$ {#eq:edge}
F(\sigma) = \left|\frac{1+i}{2}\int_{-\infty}^{\sigma} e^{-i\pi u^2/2}\,\dd u\right|
$$

This is the first part of the solution of Sommerfeld. The second part describes the wave that the breakwater throws back, and the program treats that in {sec:reflection}. On the line of the shadow $F$ is exactly one half.

An obstacle can have two ends, for example a small island or a pier. With $\sigma_a$ and $\sigma_b$ for both sides the height is

$$ {#eq:two-edges}
\frac{H}{H_0} = \begin{cases}
F(\sigma_a) + F(\sigma_b) - 1 & \text{open view, limited to } 0 \ldots 1.2\\[1mm]
\sqrt{F(-\sigma_a)^2 + F(-\sigma_b)^2} & \text{in the shadow, at most 1}
\end{cases}
$$

The program uses 90 directions with steps of 4° and adds the energies. This is the usual method for a sea with many directions [@goda1978; @cem2]. Four wave lengths stand for the whole spectrum. They belong to 0.9, 1.05, 1.3 and 1.7 times the peak frequency and have 30, 30, 25 and 15 % of the energy.

@@in coastal.py: edge, WaveMap, _directions, WaveMap._edge_beside

@@fig coast_breakwater
Waves of 6 s from the north meet a breakwater that ends at the origin, in 15 m of water. Dark blue is a high wave. Left: all waves run in one direction. Middle: a normal wind sea with spread directions. Right: the function $F$ of {eq:edge}.
@@

@@example
Look at the point 100 m behind the breakwater in {fig:coast_breakwater} and 100 m away from its end, on the calm side. When all waves come from the north, the height is 0.12 of the open sea. In the spread sea it is 0.30. A real wind sea therefore reaches much farther into a harbour than a swell.
@@

A test compares the map with the exact solution at 20 points behind a breakwater. The difference must stay below 0.08 as a root mean square.

## Shallow water makes waves higher {#sec:shoaling}

\index{shoaling}\index{group velocity}The energy of waves travels with the group velocity

$$ {#eq:group}
c_g = \frac{\omega}{2k}\left(1 + \frac{2kh}{\sinh 2kh}\right)
$$

in m/s, where $h$ is the depth in m. In shallow water the waves get slower. The energy that arrives per second stays the same, so the waves must become higher:

$$ {#eq:shoaling}
\frac{H}{H_0} = \sqrt{\frac{c_{g,0}}{c_g}}
$$

The index 0 means the depth of the scenario, `seabed_depth`.

\index{surf zone}This growth ends in the surf. @thornton1982 measured the waves on a natural beach. In the inner surf zone the root mean square height was 0.42 of the depth, whatever the sea outside was. For the significant height this gives the limit $0.42\sqrt2\,h = 0.594\,h$. The program does not cut the height sharply. It uses the smooth form

$$ {#eq:surf}
f' = \frac{f}{\left[1 + \left(\dfrac{f\,K_r H_s}{0.594\,h}\right)^{4}\right]^{1/4}}
$$

where $f$ is the height as part of the open sea after shelter and shoaling, $f'$ is the value that the program uses, and $K_r$ is the change by refraction from the next section.

@@in coastal.py: WaveMap._group, SATURATED

@@fig coast_beach
Left: the significant height on a beach with a slope of 1 to 20, for waves of 9 s. The coast is on the right. Right: the angle between the crests and the coast. The lines are the program, the points are table II-3-1 of the @cem2.
@@

@@example
A sea of 1 m with a period of 9 s runs up the beach in {fig:coast_beach}. It grows to 1.18 m at a depth of 3 m. Then it breaks. At a depth of 2 m it has 1.05 m left. A sea of 2 m is cut down to 1.18 m at the same place.
@@

## Shallow water turns the waves {#sec:refraction}

\index{refraction}\index{Snell's law}On a beach the waves arrive almost parallel to the shore, even when they run along the coast outside. The part of a crest that is in shallower water is slower and falls behind. So the whole crest turns toward the shore.

For a straight coast this is the law of Snell: $k\sin\theta$ stays the same, where $\theta$ is the angle between the direction of the wave and the line to the shore. For a real seabed the program uses the general form. It describes each wave by its phase $S(n, e)$ in rad. The crests are the lines on which $S$ is a multiple of $2\pi$. The phase follows from

$$ {#eq:eikonal}
\left|\nabla S\right| = k(\omega, h)
$$

and the wave runs in the direction $\vect{s} = \nabla S/|\nabla S|$. This is equation II-3-4 of the @cem2. The program solves it on a grid with the fast sweeping method [@zhao2005]. For each grid point it takes the smaller phases $p$ and $q$ of its neighbours in both directions of the grid and sets

$$ {#eq:sweep}
S = \begin{cases}
\min(p,q) + k\Delta & |p-q| \ge k\Delta\\[1mm]
\tfrac12\left(p + q + \sqrt{2k^2\Delta^2 - (p-q)^2}\right) & \text{otherwise}
\end{cases}
$$

where $\Delta$ is the spacing of the grid. It walks through the grid in four directions until nothing changes. Then it corrects the wave numbers for the place at which this formula takes the slope, and solves again. With this second round the error falls with the square of the spacing.

The height follows from the energy between two rays. If the rays come closer, the wave gets higher. With $G$ as the energy flux relative to the open sea,

$$ {#eq:flux}
\nabla\cdot(G\,\vect{s}) = 0,\qquad K_r = \sqrt{G}
$$

$K_r$ is the coefficient of refraction. The full change of the height is the product of shelter, shoaling and $K_r$.

@@in refraction.py: solve, phase, flux, spread, Refraction

Three numbers in this part are assumptions of the project. Rays know nothing about diffraction, so at a point where rays meet the formula gives an infinite height. The program therefore takes the mean of $G$ over about half a wave length and keeps $K_r$ between 0.3 and 1.8. The water depth in the maps is at least 0.5 m. Another simplification is that each wave has only one direction at a place. Behind a shoal, where two parts of a wave cross, the later one is missing.

Every one of the 60 waves gets its own phase and height. This would be a lot of data. The maps of the waves are similar, however, so the program stores only a few common maps and builds each wave from them (singular value decomposition).

If the depth in the scene changes the wave numbers by less than 1 %, there is nothing to turn and the program leaves this step out.

@@fig coast_headland
A coast with a headland and two bays. The dashed lines are the depths of 12, 9, 6 and 3 m. Left: the crests turn toward the shore. Right: the headland collects the waves and the bays spread them.
@@

@@example
On the coast of {fig:coast_headland} the waves at the headland are 1.16 times higher than on a straight coast without refraction. In the bays they have 0.89 of this height.
@@

## Waves that come back {#sec:reflection}

\index{reflection of waves}\index{standing wave}A vertical wall works like a mirror. The wave that comes back looks as if it came from a second sea behind the wall. In front of the wall both waves add up to a standing wave: at some distances the water moves up and down with nearly double height, and at others it stays almost still.

A part of the energy is lost at the wall. For slopes of stones and for beaches the program uses the formula of @seelig1981 as given in the @cem2:

$$ {#eq:reflection}
C_r = \frac{a\,I_r^2}{b + I_r^2},\qquad I_r = \frac{\tan\alpha}{\sqrt{H/L_0}}
$$

$C_r$ is the height of the wave that comes back divided by the height of the wave that arrives. $\alpha$ is the angle of the slope, $H$ is the wave height at the wall in m, and $L_0 = gT_p^2/2\pi$ is the wave length in deep water. For breakwaters of stones $a = 0.6$ and $b = 6.6$. For beaches $a = 0.5$ and $b = 5.5$. For the vertical wall of a quay the manual recommends the fixed value 0.9. {fig:coast_walls} compares the three.

@@in reflection.py: coefficient, QUAY, STONES, BEACH

@@fig coast_walls
Left: {eq:reflection} for three kinds of walls. Right: the wave height in front of a quay with a length of 120 m. A regular wave with a height of 1 m and a period of 4 s comes from the south-west.
@@

The program finds all walls of a scene that stand in the water: the edges of quays and ports, both sides of each breakwater, and the coast line. A wave with the direction $\beta$ leaves a wall with the direction $2\delta - \beta$, where $\delta$ is the direction of the wall. A wall has a finite length, so it sends back a beam. The height inside the beam is $F(\sigma_a) + F(\sigma_b) - 1$ with the same function $F$ as behind a breakwater, now for both ends of the wall.

When the beam meets another wall, the same rules apply again. In a channel or a dock the waves go back and forth in this way until they have less than 3 % of their height. Where two walls meet in a corner of 90° the method gives the exact solution. In other corners a small wave that the corner itself sends out is missing.

Ships make waves, too, and walls throw these back. {ch:shallow} describes them. The program follows them over up to four walls.

@@in reflection.py: find_walls, Reflections, Reflections.of_the_sea, Reflections.of_a_hull, opening

Tests compare the result with exact solutions. For a wall of finite length the differences stay below 0.09 of the wave height, for a corner of 90° below 0.03. In a channel the energy of the waves agrees with the exact solution, a sum of the modes of the channel, within 3 %. The single waves do not arrive in exactly the right phase, so at one place and one time the surface differs by 0.42 of the wave (rms). Trust the mean height in a channel, not the single crest.

The integral in {eq:edge} would be too slow for the graphics card. The reflection module and the pictures use a short formula for it from the handbook of @abramowitz1964, with an error below 0.002.

@@example
A wave of 1 m and 6 s meets a breakwater of stones with a slope of 1 to 1.5. The wave length in deep water is 56 m, and $C_r$ is 0.47. A beach with a slope of 0.12 sends back only 0.06. A quay sends back 0.90, so in front of a quay the waves stand up to 1.9 m high.
@@

## What is missing {#sec:coast-missing}

The shelter is found with straight rays, and the turned waves come afterwards. Behind an island the waves that turn around it are therefore too low. The wind makes no new waves behind the shelter. A current does not turn the waves. Waves that a wall has thrown back run straight on, although shallow water would turn them again. Waves do not push the mean water level up on the beach, and they make no current along it.
