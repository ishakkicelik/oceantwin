# Where the maps and the data come from

The program can invent a coast ({sec:seabed}). For real work this is not enough, so it brings three real places with measured depths, the usual sea of each month, and the tide of each hour. This chapter names all sources and says what is measured and what is assumed.

@@note
None of these maps is a chart. The depths are from 2007 to 2012, sand moves, and rocks between two points are missing. NOAA writes about its own models that they are not to be used for navigation. The same holds for everything in this program.
@@

## Depths and heights {#sec:dem}

\index{elevation model}\index{NOAA NCEI}The maps are parts of coastal elevation models of the National Centers for Environmental Information of NOAA [@ncei]. Such a model puts together many surveys of the seabed and of the land and gives one height for each point of a regular grid. The grid step is 1/3 of an arc-second, about 10 m from north to south.

{tab:map-sources} has the three models. The script `tools/make_maps.py` cuts the parts out of the models. It takes the values at the points of the model, so nothing is interpolated at this step. The heights are rounded to 0.1 m. The script then asks the server for some single points and compares them with the file. The deepest points in the table count from the water level of the ready scenarios.

@@table map-sources small
The three models and the parts that the program uses.

| | Golden Gate | Monterey Canyon | Maui |
|:--|:--|:--|:--|
| Model of NOAA | San Francisco Bay, California, 1/3 arc-second NAVD 88, 2010 | Monterey, California, 1/3 arc-second NAVD 88, 2012 | Lahaina, Hawaii, 1/3 arc-second MHW, 2007 |
| Middle of our part | 37.8199° N, 122.4599° W | 36.8000° N, 121.8300° W | 20.8700° N, 156.6999° W |
| Size, north by east | 8 x 12 km | 10 x 10 km | 10 x 10 km |
| Points in the program | 981 x 1473, every 8.2 m | 1210 x 1211, every 8.3 m | 1038 x 1039, every 9.6 m |
| Deepest point | 115 m | 432 m | 83 m |
| Zero of the heights | NAVD 88 | NAVD 88 | mean high water |
| Mean sea level above this zero | 0.969 m | 0.905 m | −0.238 m |
@@

A degree of longitude is shorter than a degree of latitude. When the program reads the file, it changes degrees into metres with the shape of the earth after WGS 84 and puts the heights on a grid with equal steps in both directions:

$$ {#eq:metres}
\begin{aligned}
N &= \frac{\pi}{180}\,\frac{a(1-e^2)}{w^3}\,(\varphi-\varphi_0),\qquad
E = \frac{\pi}{180}\,\frac{a\cos\varphi_0}{w}\,(\lambda-\lambda_0)\\
w &= \sqrt{1-e^2\sin^2\varphi_0}
\end{aligned}
$$

with the latitude $\varphi$ and the longitude $\lambda$ in degrees and the constants of {eq:geodetic}. At the Golden Gate one degree is 110 993 m to the north and 88 047 m to the east.

@@in world.py: Terrain.read, metres_per_degree

@@in tools/make_maps.py: MAPS, cut, check

## The zero of a map {#sec:datum}

\index{datum}\index{NAVD 88}\index{mean high water}A height needs a zero, and the zero is a common source of errors. The two Californian models count from NAVD 88, a fixed level of the land survey. The one of Hawaii counts from mean high water. The program works with the depth below the water of the scenario. So it needs the mean sea level above the zero of each map, and it adds the tide:

$$ {#eq:level}
z_{water} = z_0 + h(t)
$$

Here $z_0$ is the last line of {tab:map-sources}, the mean of the years 1983 to 2001 at the tide gauge, and $h(t)$ is the tide of {ch:tide} in m. The depth is $z_{water}$ minus the height in the map.

@@example
On 12 January 2027 at 01:30 UTC the tide at San Francisco is 0.63 m below the mean. The water stands at 0.969 − 0.633 = 0.336 m above the zero of the map. A point with −15.0 m in the map has a depth of 15.3 m at this time.
@@

## Waves, wind and temperature {#sec:climate}

\index{climate}\index{NDBC}The usual sea of each month comes from buoys of the National Data Buoy Center [@ndbc]. The program has twelve means for the significant wave height, the peak period, the direction of the waves, the wind and the water temperature.

@@table climate-sources small
The stations.

| Place | Waves and temperature | Wind | Years |
|:--|:--|:--|:--|
| Golden Gate | buoy 46237, San Francisco Bar, 15 km west of the bridge | buoy 46026, 33 km west of the bridge | 2016 to 2025 |
| Monterey | buoy 46236, Monterey Canyon Outer, 12 km west of the middle of the map | buoy 46092, MBARI M1 | waves 2007 to 2025, wind 2016 to 2025 |
| Maui | model SWAN of PacIOOS at 20.87° N, 156.73° W; temperature buoy 51213, Lanai | model WRF of PacIOOS, 1 km further east | models 2021 to 2025, temperature 2016 to 2025 |
@@

\index{PacIOOS}Off Lahaina there is no buoy with waves, so the project uses the models of the University of Hawaii [@pacioos]. In that place swell from the north and swell from the south meet. The mean of both directions would come from the land, so the direction there is the mean inside the quarter of the compass with the most energy.

@@fig place_climate
The usual sea at the three places. Data: NDBC and PacIOOS.
@@

{fig:place_climate} shows the means. In California the winter waves are twice as high as those of late summer. Behind the islands of Hawaii the height hardly changes. For a day between two months the program interpolates. The direction is that of the month, because between north and south there is no useful mean.

\index{wind!steadiness}A mean can hide much. The file also has a number for the steadiness of the wind: the length of the mean wind vector divided by the mean speed. It is 1 when the wind never turns. At the Golden Gate it is 0.81 in May and 0.02 in January, so a January wind has no usual direction at all. The direction in the file is then only a number to begin with.

@@in places.py: season, climate, at_place, places

@@in tools/make_places.py: buoy, model, main_direction, wind

## Tide and tidal current {#sec:tide-sources}

\index{NOAA CO-OPS}The harmonic constants come from @coops. {tab:tide-sources} has the stations.

@@table tide-sources small
Stations of the tide.

| Place | Tide gauge | Constituents | Station of the current | Depths of the current |
|:--|:--|--:|:--|:--|
| Golden Gate | 9414290, San Francisco | 33 | SFB1203, 0.46 nautical miles east of the bridge | 9.1 m and 21.1 m |
| Monterey | 9413450, Monterey | 31 | none, the tidal current is weak | |
| Maui | 1615680, Kahului | 29 | HAI1120, off Lahaina | 2.0 m and 9.0 m |
@@

{sec:tide-check} compares the result with the predictions of NOAA.

## Measured and assumed {#sec:assumed}

@@table assumed small
What you can rely on and what you cannot.

| Part | State |
|:--|:--|
| Depths and heights | measured, one point about every 10 m, surveys up to 2012 |
| Mean sea level and tide | measured at one gauge for each place, the same on the whole map |
| Tidal current | measured at one point, the same everywhere on the map |
| Waves and wind | monthly means of one point near or outside the edge of the map; a single day can be very different |
| Water depth where the waves come in | assumed: 30 m, 90 m, 40 m |
| Clarity of the water | assumed: 4 m, 8 m, 25 m |
| Look of the ground, sand or rock | assumed |
| Buildings | only the bridge at the Golden Gate |
@@

The equal current everywhere is the weakest point. In the real Golden Gate the flow is fast in the middle and slow or even backward near the shore. For such questions a flow model of the bay is needed.
