# The water and the seabed

This chapter covers the rest of the sea: the properties of the water, the ground below it, and the light in it.

## Density and temperature {#sec:density}

\index{density of the water}\index{temperature}Without other entries the density of the sea water is $\rho = 1025$ kg/m³ at all depths. The entry `rho` under `ocean` changes it, for example to 1000 for a lake. The density acts on the buoyancy, on the drag and on the added mass.

\index{layers of the water}\index{salinity}The entry `temperature` is one number in °C for the whole water, and the three real places give it for the season. The entry `water` describes layers, with a temperature and a salinity for each depth, and the density then follows from them:

```yaml
ocean:
  water: {depth: [0, 10, 15], temperature: [20, 19, 12],
          salinity: [35, 35, 36]}
```

A vehicle is loaded so that it floats, or hangs in the water, as its file says. This holds at the place where it starts. When a robot then dives into a layer with a higher density, it becomes lighter, and in fresher or warmer water it becomes heavier. The CTD measures these layers. The travel time of the LBL and the absorption in the sonar pictures follow from them, too ({sec:instruments}). Without an entry the water has 15 °C and a salinity of 35. Below ice it is at its freezing point ({sec:ice-water}).

A sound beam is always a straight line. In the real sea, layers of different temperature bend the sound, and a sonar can then miss an object that is in range. The program does not show this. The messages between the vehicles, the USBL and the simple sonars use a fixed 1500 m/s.

## The seabed {#sec:seabed}

\index{seabed}The simplest seabed is a flat one. The entry `seabed_depth` gives its depth in m, and without another entry this is all. The seabed gives the depth for the waves and for the current, it reflects the sound of the altimeter, the Doppler log and the sonar, and it slows down a ship that passes over it.

\index{terrain}A scene with a coast has a height map: a regular grid with the height of the ground at each point, in m above the calm water. Between the points the height is interpolated in both directions. There are three ways to get such a map.

**From a drawing.** The entry `coast` has the coast line as a list of points, and the program makes the ground around it. With the distance $s$ to the coast line in m, measured into the sea, the depth is

$$ {#eq:beach}
d(s) = h\left(1 - e^{-s\,\beta/h}\right)
$$

where $h$ is the depth far from the coast and $\beta$ is the slope at the water line, the entry `slope`. So the beach begins with the slope $\beta$ and runs out smoothly into the flat ground. On land the height grows with $1 - e^{-s/s_0}$ to the entry `height`, where $s_0$ is the entry `hills`. Over the first 15 m from the water the land rises by another 0.12 m per metre, so that it has a clear edge. A smooth random pattern makes the coast and the hills look natural. The entry `roughness: 0` gives an exact coast line. An island is a round coast with its own radius and slope. A breakwater is a ridge with a flat top and straight sides. All these shapes are invented. They look like a coast, but nobody has measured them.

**From a measured map.** The entry `terrain` reads a file with real depths. {part:5} is about this.

**From your own file.** The formats of the map files are simple, so you can write one yourself. {sec:own-map-example} shows how.

{fig:seabed_coast} shows what the program makes from a drawing.

@@in world.py: Terrain, Terrain.generate, Terrain.read, Terrain.flatten

@@fig seabed_coast
Left: the ground across a straight coast after {eq:beach}, for three slopes and a depth of 20 m. Right: an island with a radius of 30 m in 12 m of water. The random pattern gives it its shape.
@@

Quays and ports stand in dug-out ground. The program lowers the map under them, so that a ship can lie at the wall.

## How a beam finds the ground {#sec:ray-casting}

\index{ray casting}Many parts of the program must know how far it is from one point to the next surface in a certain direction. The sonar, the altimeter, the radar, the lidar and the boxes in the camera pictures all use one function for it. For boxes and cylinders, from which all structures are made, the answer is exact. For the height map the function first takes 97 steps along the beam, close together at the start and wider at the end. It looks for the first step that is below the ground and then halves the step eight times. A thin rock between two steps far away can be missed.

@@in world.py: World.cast, World._ground, Solids.cast, Solids.distance

The same module gives the distance from a vehicle to the nearest structure. The results of a run use it to report a collision.

## Light under water {#sec:light}

\index{light under water}A camera under water sees a different world. The colours change with the depth, far things disappear, and near the surface a net of bright lines moves over the ground. An image program that works on land can fail there, so the pictures of Gazebo and of the viewer follow the physics of light in water as far as this is practical. The motion of the vehicles does not depend on any of it.

**Clear and turbid water.** \index{visibility}The entry `visibility` gives the distance in m at which a dark object disappears. From this distance $V$ the program takes the attenuation of the light per metre as $c = 4.8/V$, a rule that was found with black disks under water [@zaneveld2003]. A part of the loss is absorption $a$, where the light turns into heat. The rest is scattering $b$, where the light only changes its direction. Both have the unit 1/m, and both have three values, for red, green and blue:

$$ {#eq:water-optics}
\begin{aligned}
\mat a &= (0.27,\;0.048,\;0.010) + 0.212\,c^{1.5}\,(0.093,\;0.247,\;0.756)\\
\mat b &= (0.93,\;1.0,\;1.13)\,\max(c - a_g,\;0.02)
\end{aligned}
$$

The first part of $\mat a$ is pure water. It takes the red light first. The second part is the yellow matter of rivers and plants. It takes the blue light, and it grows when the water is turbid. $a_g$ is the value of $\mat a$ for green. The numbers for the yellow matter are our own estimate. Without an entry the visibility is 22 m.

@@in gazebo.py: optics; viewer/viewer.js: opticsOf

**The surface from above.** \index{colour of the sea}The surface reflects the sky and the sun, and a part of the light comes back out of the water. The program averages the law of Fresnel over the slopes of the small waves [@neyret2010]. These slopes grow with the wind [@cox1954], so the water behind a building or an island looks smoother. The strength of the sunlight follows from the height of the sun for a clear sky [@gillette1983].

**Daylight and depth.** \index{daylight}The daylight falls with $e^{-Kd}$ at the depth $d$ in m. The number $K$ follows from the absorption and the scattering with two equations of @kirk1984:

$$ {#eq:kirk}
K = \frac{1}{\mu}\sqrt{a^2 + (0.425\,\mu - 0.190)\,a\,b}
$$

Here $\mu$ is the cosine of the angle between the light and the vertical, just below the surface. Light that comes at a slant has a longer way to the same depth. For the sun at the height $h_s$ above the horizon the bending at the surface gives $\mu_s = \sqrt{1-\cos^2 h_s/1.34^2}$. For a cloudy sky the value is 0.856, also from Kirk. The program mixes the two with $\mu = 0.6\,\mu_s + 0.4\times0.856$. The share of 0.6 for the sun is an assumption. The surface lets 95 % of the light through. {fig:light_depth} shows the light that is left.

@@fig light_depth
Share of the daylight that is left at each depth, from {eq:kirk}, with the sun 55° above the horizon. In clear water blue goes deepest. In turbid water green does.
@@

@@example
With a visibility of 20 m and the sun at 55°, the values of $K$ are 0.325, 0.078 and 0.050 per metre for red, green and blue. At 20 m depth 0.15 % of the red light is left, 21 % of the green and 37 % of the blue. At 150 m there is 0.06 % of the blue and nothing of the red. The pictures in {fig:photo_depths} were made with these numbers.
@@

**The net of light.** \index{caustics}Waves act like lenses. A crest bends the sunlight together, a trough spreads it. The program follows rays from the same waves that move the vehicles, and from the shorter waves of the wind [@elfouhaily1997], through the surface by the law of Snell with an index of 1.34. It counts how many rays reach each spot of the ground. It does this for depths of 0.4, 0.8, 1.6, 3.2, 6.4, 12.8 and 25.6 m and for 32 moments in time. Gazebo then mixes these pictures for the depth and the time that it needs.

@@fig photo_depths
The same robot at six moments in Gazebo. The visibility is 20 m and the sun stands 55° high. The robot and the ground go down together. The last picture looks into the lamps. Scenario: `media/scenarios/depth_20m.yaml`, with other depths.
@@

One simple wave shows the effect. Below a crest of the wave $a_w\cos kx$ with the sun overhead, the light is stronger by the factor

$$ {#eq:lens}
\frac{1}{1-f},\qquad f = d\,a_w k^2\left(1-\frac{1}{1.34}\right)
$$

The rays meet where $f = 1$. A test compares the pictures with this formula.

The water between the waves and the ground makes the net soft, because it scatters the light. A pattern with the wave number $k$ keeps this part of its contrast after a way $s$ in m [@hou2008, after Wells]:

$$ {#eq:wells}
C(k) = \exp\!\left[-b\,s\left(1-\frac{1-e^{-tks}}{tks}\right)\right],\qquad t = \frac{1-g}{\sqrt g}
$$

with $g = 0.924$, the mean cosine of the angle of scattering in sea water. This value goes back to the measurements of @petzold1972. The size of the sun in the sky, half a degree, makes the net a little softer, too. The mean light is the same with and without waves. Below 25 m the net fades out.

@@fig light_net
Light on a flat ground below waves of 0.25 m and a wind of 5 m/s, in units of the mean light. The first picture shows a square of 2.6 m, the others show squares of 12 m. The visibility is 20 m.
@@

For the sea of {fig:light_net} the light changes by 58 % of its mean at a depth of 0.8 m, by 17 % at 6.4 m and by 2 % at 25.6 m. These numbers are standard deviations.

@@in gazebo.py: ray_offset, caustics, _caustics, FORWARD

**From the object to the camera.** \index{haze}On the way to the camera the picture of an object loses strength, and the water adds its own light. Over a distance $s$ the brightness $L_0$ of the object becomes

$$ {#eq:haze}
L = L_0\,e^{-(a+0.75b)\,s} + G\left(1-e^{-(a+0.75b-Kd_z)\,s}\right)
$$

$G$ is the light of open water in the direction of the view, and $d_z$ is the upward part of this direction. The factor 0.75 is a choice. It means that a quarter of the scattered light still reaches the camera, because most of it turns only a little. The form of $G$ is a choice as well: it is bright toward the surface, brighter toward the sun and dark toward the ground.

**Lamps.** \index{lamps!light under water}In the dark the lamps of the vehicle take over. {sec:lamps} gives their strength. Their light falls with the square of the distance and with $e^{-(a+0.35b)r}$ on its way $r$ to the ground. The water in front of a lamp glows, since it throws a part of the light back. How much light turns by the angle $\theta$ follows from the formula of @henyey1941:

$$ {#eq:henyey}
p(\theta) = \frac{1-g^2}{4\pi\,(1+g^2-2g\cos\theta)^{3/2}}
$$

The program adds up this light along each line of sight with eight points for each lamp. The points lie at equal angles as seen from the lamp, a method of @kulla2012. With $g = 0.924$ about 60 % of the scattered light turns by less than 10°. This is why a lamp that shines into the camera makes such a bright disk ({fig:light_lamp}).

@@fig light_lamp
Left: strength of a lamp with 1500 lm for two beam angles, {eq:lamp}. Right: scattered light after {eq:henyey} with $g$ = 0.924.
@@

@@in gazebo_assets/under.glsl; gazebo_assets/common.glsl; gazebo_assets/seabed.frag.glsl; gazebo_assets/solid.frag.glsl

@@note
Some parts of the picture are chosen by eye and not measured. The camera sets its own exposure, up to 3000 times that in air, it corrects a part of the white balance, and it adds some contrast. The number and size of the particles in the water, the share of sunlight that still comes from the direction of the sun, and the sand and stones of the ground are choices, too. The shadows of the four nearest vehicles are soft ellipses. The lamps make no shadows. There are three colours and not a full spectrum. A detector that you train with these pictures needs a test with real ones.
@@
