# Swarms and traffic

One vehicle that works alone is only half of the story. Several small robots can search an area faster than one large ship, and every boat on the sea meets other boats. This chapter shows how a group of vehicles works together over a poor radio or sound link, and how a boat keeps clear of others.

## A swarm in the scenario {#sec:swarm}

\index{swarm}The entry `swarms` creates a group of equal vehicles:

```yaml
swarms:
  - name: school
    model: micro_auv
    count: 12
    start: [0, 0, 7]
    formation: {shape: school, spacing: 7}
    behavior: formation
    link: {type: acoustic}
    mission: {type: follow, speed: 1.0,
              points: [[120, 0, 7], [150, 60, 8.5]]}
    failures: [{member: 4, time: 90}]
```

There are three behaviours. In a `formation` each member has a fixed place. In a `flock` the members only keep near to each other, like fish. In a `coverage` the members share the lanes of a survey. The shapes are `column`, `line`, `wedge`, `grid`, `circle` and `school`, a loose group in three layers. An ROV cannot be a member, because the group moves with forward speed.

\index{failure of a member}The list `failures` switches a member off at a given time. Its motors stop, it sends nothing more, and the others must manage without it.

@@in swarm.py: Swarm, offsets

## The link between the members {#sec:link}

\index{acoustic link}\index{time slots}Each member knows only its own position and what the others have told it. Under water the link is sound, and sound is slow. Only one member can speak at a time, so the members take turns. With slots of 1 s and twelve members, each one is heard every 12 s.

@@table links small
The three types of link. The entries can be changed below `link`.

| Type | Slot (s) | Speed (m/s) | Bits per second | Message (bytes) | Range (m) | Loss at short range |
|:--|--:|--:|--:|--:|--:|--:|
| `acoustic` | 1 | 1500 | 480 | 32 | 1000 | 5 % |
| `radio` | 0.02 | $3\times10^8$ | 250 000 | 64 | 5000 | 1 % |
| `ideal` | 0 | no delay | no limit | 0 | no limit | 0 |
@@

A message arrives after the time for sending and the time that the signal needs on its way. It gets lost with the probability

$$ {#eq:link-loss}
p(d) = p_0 + (1-p_0)\left(\frac{d}{d_{max}}\right)^4
$$

at the distance $d$ in m, where $p_0$ is the loss at short range and $d_{max}$ the range. The fourth power is an assumption: the link is good over most of its range and then fails quickly. With `surface_effects: true` the wind makes the acoustic range shorter ({sec:noise}).

A message has the time, the position and the velocity of the sender. Between two messages the others must guess where it is. In a formation all members know the plan, so they assume that the sender moves with its place, and that its last known distance to this place fades with the rate $k_p$ of {eq:formation}. Without a plan they assume that it goes on with its last velocity, for at most 15 s or 1.5 rounds of messages. A member that was silent for 60 s or for three rounds is forgotten.

The plan makes a large difference. With 24 members each one is heard every 24 s, and at 1 m/s it moves 24 m in this time.

@@in link.py: LINKS, Link, Link.step; acoustics.py: AcousticChannel

## Formation and flock {#sec:formation}

\index{formation}A point moves along the path with the speed $U$ of the mission. The corners of the path are rounded so that the outer members can keep up. Each member has its place $\vect p_s$ relative to this point. It wants the horizontal velocity

$$ {#eq:formation}
\vect v = U\,\vect d + r\begin{bmatrix}-a_e\\ a_n\end{bmatrix} + k_p\,(\vect p_s-\vect p) + \vect v_{sep}
$$

$\vect d$ is the direction of the path, and $r$ is the turn rate of the formation. The second term is the extra speed that a member needs at the arm $(a_n, a_e)$ in a turn: the outer ones must be faster. The third term pulls the member to its place with $k_p$ = 0.12 1/s, at most with 60 % of $U$. The last term keeps members apart:

$$ {#eq:separation}
\vect v_{sep} = k_s\,U\sum_j\left(\frac{d_s}{d_j}-1\right)\frac{\vect p-\vect p_j}{|\vect p-\vect p_j|}\qquad\text{for } d_j<d_s
$$

with $k_s$ = 0.6 and the distance $d_j$ to the member $j$. The safe distance $d_s$ is the larger one of 2.5 vehicle lengths and 0.45 times the spacing. The autopilot of each member then keeps this course and speed.

\index{flocking}In a flock the members have no places. The pull to the place is replaced by three weaker rules: go with the mean velocity of the neighbours, go to their middle, and follow the common goal. Neighbours are the members within 3.5 times the spacing.

\index{failure of a member}A failed member says nothing more, so the others need another way to see it. Boats see it on the radar within 300 m. An AUV sees it with a sonar that looks 15 m ahead, and changes its depth by two vehicle lengths to pass it. The 15 m are our assumption, and both sensors work without an error here. An AUV that has failed and lies outside this distance is unknown to the others.

At the end of the path a group of boats stops, and each boat holds its place. An AUV with one propeller cannot stop, because its fins need the flow. The members then go around on circles of the same size, side by side, so the distances between them stay the same.

@@in swarm.py: Swarm._formation, Swarm._flock, Swarm._apart

@@fig swarm_tracks
Left: twelve micro AUVs in the scenario `swarm_school`, with their places at 0, 100, 180 and 259 s. Two of them fail and drift. Right: six survey boats share the lanes of the scenario `swarm_search`. One fails after 70 s, and the others take its lane.
@@

The school in {fig:swarm_tracks} has twelve vehicles with a spacing of 7 m. The members keep their places within 0.8 m (rms), and no two of them come closer than 4.3 m. The largest errors come in the sharp turn after 160 s. The link delivers 94 % of the messages, close to the 95 % that the link can reach at short range. Two members fail at 90 s and 130 s, and the school goes on without them.

## Sharing an area {#sec:coverage}

\index{coverage}In the behaviour `coverage` the mission is a survey, and each line of it is one job. A free member takes the open lane that begins or ends nearest to it. When a member fails, its lane goes back to the list. When the list is empty, a free member can take over a lane whose owner is still on the way to it and has more than twice as far to go. Without this rule a boat at the other end of the area can keep the last lane while a free one waits beside it. The assignment is made in one place, so it assumes that somebody has the overview, for example a station on land.

Boats that work side by side must not hit each other when they turn. Each member tries 46 choices: 15 changes of course between −120° and 120° at full speed, at half and at a quarter of it, and a stop. It follows each choice for 30 s into the future with its own turn rate, compares the way with the ways of the others, and takes the one with the lowest cost. Small changes cost little, coming close costs much, and a turn to port costs more than one to starboard. Below 1.5 vehicle lengths two hulls can touch, and this costs more than everything else together. The distance to keep is 3.1 vehicle lengths, but not more than 0.9 of the distance between the lanes. The idea comes from @johansen2016, the weights are our own.

Three more rules came from runs that went wrong. A boat that stops for another one holds its place, because wind and current could push it into the other one. A boat that has waited for some time accepts a longer way around and less room, about two vehicle lengths instead of three. Otherwise it could wait for ever behind a boat that has failed. And a member with nothing left to do goes back to a finished lane and waits there, away from the ends, where the others turn.

In the scenario `swarm_search` six boats cover eleven lanes of 260 m in 391 s, although one of them fails after 70 s. The smallest distance between two boats is 13.2 m, and the radio delivers 99 % of the messages.

@@in swarm.py: give_way, tracks, Swarm._coverage

## A hard test {#sec:swarm-test}

\index{swarm!test}\index{big swarm (scenario)}One run that works proves little. `oceantwin benchmark swarm --runs 8` makes eight different cases. In each one, twelve survey boats share an area of 150 m by 345 m by radio, and 24 micro AUVs swim below them in formation with an acoustic link. Chance decides the waves, the wind, the current, the formation, and which members fail at what time. Up to three boats and six AUVs fail. For each case the program measures the free space between the hulls, not between their middles.

@@table swarm-runs small
Eight random cases of 330 s with 12 boats and 24 AUVs. The gap is the smallest free space between two hulls while at least one of the two still works. The error is the distance of the AUVs from their places (rms).

| Run | Waves (m) | Boats failed | Gap (m) | Ready after (s) | AUVs failed | Gap (m) | Shape | Error (m) |
|--:|--:|--:|--:|--:|--:|--:|:--|--:|
| 1 | 0.69 | 1 | 6.6 | 272 | 6 | 1.8 | grid | 0.7 |
| 2 | 0.38 | 2 | 6.2 | 291 | 3 | 2.0 | school | 0.6 |
| 3 | 0.32 | 3 | 4.5 | 329 | 5 | 1.8 | grid | 0.5 |
| 4 | 0.62 | 2 | 7.0 | 298 | 4 | 2.0 | circle | 3.0 |
| 5 | 0.53 | 1 | 4.1 | 278 | 2 | 2.3 | grid | 0.6 |
| 6 | 0.50 | 1 | 6.0 | 244 | 5 | 1.5 | circle | 3.2 |
| 7 | 0.22 | 1 | 6.1 | 269 | 2 | 6.3 | school | 0.6 |
| 8 | 0.68 | 3 | 4.3 | 310 | 2 | 4.1 | school | 0.7 |
@@

No boat and no AUV that still worked touched another one. The smallest gaps were 4.1 m for the boats and 1.5 m for the AUVs. In all eight cases the boats finished their 24 lanes and passed at least 99.5 % of the area, although one to three of them failed on the way. The radio delivered 99 % of the messages and the acoustic link about 95 %.

We ran the cases 9 to 16 with the boats alone. Again no boat touched another one. The smallest gap was 4.1 m, and all lanes were finished after 268 s to 322 s. Two boats that have failed can still drift into each other, because nobody steers them. The program counts this apart from the other gaps. It did not happen in these cases, but it can happen in yours.

One thing did not go well. In cases 4 and 6 the AUVs were about 3 m away from their places. There they formed a circle 54 m wide, and the path turns with a radius of only 50 m. The outermost AUV would need 1.54 times the speed of the formation, but a member goes at most 1.35 times as fast, so it falls behind. Give a wide formation long legs, or choose a narrow shape.

The scenario `big_swarm` is a similar run that you can open in the viewer. It needs several minutes to compute.

@@in swarmtest.py: scenario, gap, smallest_gap, searched, run

## Rules of the road {#sec:colregs}

\index{COLREG}\index{collision avoidance}Outside of a swarm, a boat or ship keeps clear of others when its entry says so:

```yaml
vehicles:
  - name: ship
    model: container_ship
    mission: {type: follow, points: [[20000, 0, 0]]}
    avoid: true                       # or {distance: 1400, range: 12000}
  - name: ferry
    model: supply_vessel
    track: {start: [8000, 5000], course: 270, speed: 6}
```

\index{track}The second vehicle in this example has a `track`. It moves along a known line and does not react to anybody. A list of times and places works, too, so you can replay ships from a recording. Such a ship makes waves and appears on radar and AIS like any other.

\index{closest approach}First the program must know if there is a risk. For two ships with the distance vector $\vect d$ and the relative velocity $\vect w$, the time and the distance of the closest approach are

$$ {#eq:cpa}
t_c = -\frac{\vect d\cdot\vect w}{|\vect w|^2},\qquad d_c = |\vect d + t_c\vect w|
$$

The program sees a risk when $t_c$ is in the near future and $d_c$ is smaller than the wanted distance. This is 8 ship lengths or 30 m, whichever is larger, plus half the length of the other ship. How far it looks ahead depends on how fast the ship can turn.

What a ship then has to do follows from the convention [@colreg1972]. The program looks at the bearing of the other ship and at its course.

@@table colregs small
The roles of the convention as the program uses them. Angles count from the bow.

| Situation | Test | What to do |
|:--|:--|:--|
| Overtaking (rule 13) | the other one sees me more than 112.5° from its bow, and I am faster | keep clear |
| Head-on (rule 14) | courses opposite within 10°, and the other one is within 10° of my bow | both turn to starboard |
| Crossing (rule 15), other ship to starboard | none of the above | give way, do not cross ahead of it |
| Crossing, other ship to port | none of the above | keep course and speed, act late if the other one does not (rule 17) |
@@

A duty stays until the other ship is past and clear. The convention gives no number for "nearly opposite courses". The 10° are a choice of the project, as are the distances and the times.

The ship tries 45 choices: 15 courses at full speed, at 60 % and stopped. It follows each one into the future in 60 steps and adds up a cost for coming close, for a turn to port when the rules forbid it, for crossing ahead of a ship that has the right of way, for shallow ground and for structures. The method is again that of @johansen2016 with our own weights. The other ships are known without an error, as from a perfect AIS.

\index{Imazu encounters}The 22 encounters of @imazu1987 are the usual test for such methods. The program uses the positions printed by @waltz2023. In these tables number 8 has the same start as number 5, and number 22 the same as number 15, so there are 20 different cases. In each one, one to three ships would all meet the own ship at one point if nobody did anything. {fig:colregs_encounters} shows the first four. `oceantwin view imazu_07` opens one of them, and `oceantwin benchmark imazu` runs all 22 and prints the smallest distance and the broken rules. A judge that does not know the method looks at each run afterwards and says who had to give way and whether it did.

@@fig colregs_encounters
Four encounters of Imazu with survey boats. The blue boat goes north and follows the rules. The gray one keeps its course. The dots mark equal times.
@@

{fig:imazu_all} shows all tracks. In all 22 encounters the survey boat keeps at least 35 m from the others and breaks no rule. The container ship keeps at least 1485 m. We ran all of them again for this book. The judge is part of the project, so "no broken rule" means: no broken rule in the way the project reads the convention.

@@note
This part of the program covers ships with an engine that see each other. Narrow channels, traffic lanes, sailing boats, fishing boats and fog are missing. It is a tool to compare methods. It is not a guide for a real watch.
@@

@@in colregs.py: approach, situation, Avoidance, judge; encounters.py: TABLE, encounter; track.py: Track

@@fig imazu_all
All 22 encounters with a survey boat, made with `oceantwin benchmark imazu --model survey_boat --plot tracks.png`. The blue boat starts at the bottom. Above each picture is the smallest distance between the middles of two boats. In number 16 the boat only slows down.
@@

## A planner that finds its own way {#sec:planner}

\index{planner}\index{MPPI}A mission gives a route. Sometimes there is a pile, a quay or shallow water on this route. With `planner: true` a boat, ship or AUV looks for a way around it:

```yaml
vehicles:
  - name: boat
    model: survey_boat
    mission: {type: follow, points: [[120, 0]]}
    planner: true          # or {samples: 800, clearance: 4, horizon: 30}
```

The method is known as model predictive path integral control, in short MPPI [@williams2017]. The idea is simple. The program takes its last plan and makes 500 copies with random changes. It follows each copy into the future with a small model of the vehicle and gives it a cost. The new plan is the mean of all copies, in which the good ones count more. {fig:photo_find_a_way} shows some of the copies as white lines.

@@fig photo_find_a_way
The scenario `find_a_way`. The white lines are ways that the boat thinks about. The orange line is the way that it takes.
@@

### The plan and the model

A plan $\vect u$ has 12 pieces. Each piece has a turn rate $r_c$ and a speed $U_c$. The program looks $T_h$ seconds ahead, the time of a half turn and of eight vehicle lengths:

$$ {#eq:mppi-horizon}
T_h = \frac{\pi}{r_{top}}+\frac{8L}{U}
$$

$r_{top}$ is 80 % of the turn rate that the autopilot allows, $L$ is the length and $U$ the speed on the route. For the survey boat this is about half a minute. The full model of the vehicle would be too slow for 500 copies. So the vehicle is a point that turns and changes its speed with a delay:

$$ {#eq:mppi-model}
\dot r=\frac{r_c-r}{T_r},\qquad \dot u=\frac{U_c-u}{T_u},\qquad \dot\chi=r,\qquad \dot{\vect p}=u\begin{bmatrix}\cos\chi\\ \sin\chi\end{bmatrix}
$$

$\chi$ is the course and $\vect p$ the place. The delay $T_r$ follows from the bandwidth of the autopilot, and $T_u=4L/U$. Both delays are linear, so the program computes the turn rates and speeds of all copies with one product of matrices. All 500 copies together take about 25 ms on our laptop.

### The cost

Each copy $i$ is followed in 48 steps and gets the cost

$$ {#eq:mppi-cost}
\begin{aligned}
S_i = {}& 0.4\,\overline{\min\left(\frac{d^2}{(c+L/2)^2},4\right)} + 0.3\,\overline{\left(1-\frac{u}{U}\right)^2} + 3\,\frac{|\vect p_{end}-\vect g|}{U\,T_h}\\
& + 6\,\overline{n^2} + 1.5\,\max n + H
\end{aligned}
$$

The bar is the mean over the steps. The first term is for the distance $d$ from the route, the second for lost speed, and the third for the distance between the end of the plan and the point $\vect g$ of the route where it should end. The next two keep the vehicle away from things. With the free space $f$ around the hull and the wanted clearance $c$, the larger one of $L$ and two beams, the nearness is

$$ {#eq:mppi-near}
n=1-\frac{f}{c}\quad\text{for } f<c,\qquad n=0\quad\text{otherwise}
$$

The hull is three circles in a row. $f$ comes from a grid with the distance to the nearest structure or shallow place, and from the straight way of each other vehicle. $H$ is zero for a free way. For a way that hits something after the share $s$ of its time, $H=20+40\,(1-s)$, so an early hit is worse than a late one. All these numbers are our choice. Those who drive close to walls for their work will want others.

### The mean

Why is the mean the right answer? The method asks which distribution of plans is best when low cost is wanted, but the plans should not move far from pure chance. The answer is a density that is proportional to $\exp(-S/\lambda)$ times the density of the random plans. Its mean is the wanted plan. The copies were not drawn around zero but around the last plan $\bar{\vect u}$, and this is corrected with one more term in the exponent:

$$ {#eq:mppi}
\begin{aligned}
w_i &= \exp\left(-\frac{\tilde S_i-\tilde S_{min}}{\lambda}\right),\qquad \tilde S_i=S_i+\lambda\,\bar{\vect u}^T\mat\Sigma^{-1}\vect u_i\\
\vect u_{new} &= \bar{\vect u}+\mat F\,\frac{\sum_i w_i\,\vect\varepsilon_i}{\sum_i w_i}
\end{aligned}
$$

$\vect\varepsilon_i=\vect u_i-\bar{\vect u}$ is the random change with the covariance $\mat\Sigma$. Its standard deviation is half of $r_{top}$ for the turn rate and a quarter of $U$ for the speed. $\lambda$ = 0.05 decides how many plans have a say. When it is small, only the best ones count. In the scenario `find_a_way` the best two or three plans usually hold 95 % of the weight, and in open water it can be 60. $\mat F$ is a filter of Savitzky and Golay over five pieces. It takes the jitter out of the plan. A small boat does all of this again about every 0.3 s.

@@fig planner_moment
One moment of the scenario `find_a_way`, 26 s after the start. Left: all 500 ways (blue: free, orange: they hit something), the piers (gray) and the new plan (black). Right: the costs without the last term of {eq:mppi}. The 153 ways that hit something are far more expensive than all others.
@@

The mean has one weak point. When half of the plans go left of a pile and half go right, their mean goes into the pile. So the program tests the mean plan, too. If it hits something and a single plan does not, the boat takes the best single plan. This is our addition, and so are five plans that are never random: hard to port and hard to starboard, each with full and with half speed, and stop. A tenth of the copies is drawn around zero instead of the last plan, so that a plan that has become bad is forgotten.

The planner sees only as far as $T_h$. A long quay across the route or a deep dead end is too large for it. It knows all structures and the depth from the scenario, and the other vehicles on the surface without an error. It expects that they go straight on.

### How well it works

The command `oceantwin benchmark fields` sends a vehicle through random fields of piles, and in each field a second boat crosses the route. We made 36 runs with three types of vehicles. The boat is timed so that both arrive at the crossing together. With the planner there was no hit. Without it every run had one, with the boat or with a pile. You can put your own planner into the same test, see `examples/own_planner.py`.

@@in mppi.py: Mppi, Mppi.update, Chart; fields.py: scenario
