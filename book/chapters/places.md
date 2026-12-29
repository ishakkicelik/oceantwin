# The places

This chapter shows the maps that come with the program: three real places and three invented ones. All depth maps here were drawn from the same files that the simulation uses. The depths are those at the start of the ready scenarios.

## Golden Gate {#sec:golden-gate}

\index{Golden Gate}The Golden Gate is the only connection between San Francisco Bay and the Pacific. All the water of the tide must pass through an opening of about 1.6 km. The tidal current is strong, and the ground below the bridge reaches a depth of 100 m.

\index{bridge!Golden Gate}The bridge stands at its true place, with a main span of 1280 m, towers of 227 m and a free height of 67 m above the mean higher high water. {fig:place_sections} shows the ground below it.

@@fig place_sections
Left: the ground below the Golden Gate Bridge, seen from the west, with the towers and the lowest part of the deck. Right: a section from south to north through Monterey Canyon, 2 km west of the middle of the map. Heights are drawn larger than distances.
@@

{fig:map_golden_gate} shows the whole map. The scenario starts on 12 January 2027 at 01:30 UTC, in the evening of the day before in California. The ebb runs out with 1.1 m/s at a depth of 5 m, and the waves of January come in from the west with 2.2 m and 13.8 s. A container ship enters against this current ({fig:gazebo_golden_gate}).

@@fig map_golden_gate
Golden Gate with the bridge and the route of the container ship in the scenario `golden_gate`. White lines: 10, 20, 30, 50, 70, 90 and 110 m. Data: NOAA NCEI. Not for navigation.
@@

@@example
In a run of 240 s the container ship passes the towers with 55 m of free water at its side and leaves its route by at most 8.8 m. It sinks 0.12 m deeper because of its speed. Below the keel there are at least 52 m of water.
@@

@@fig gazebo_golden_gate
The scenario `golden_gate` in Gazebo. The shape of the hills comes from the map. The colour of the ground, the plants and the clouds are invented.
@@

## Monterey Canyon {#sec:monterey}

\index{Monterey Canyon}In front of the harbour of Moss Landing a canyon begins almost at the beach. Within 9 km it falls to more than 400 m ({fig:map_monterey_canyon}). This makes the place good for tests of underwater vehicles: within a few minutes a vehicle passes from flat ground at 60 m to a depth where its Doppler log no longer reaches the ground.

The ready scenario uses this. A REMUS 100 crosses the canyon at a depth of 40 m. Its Doppler log works up to 50 m above the ground, so it stops over the canyon. An Otter follows at the surface and gives the vehicle its position with a USBL. {fig:gazebo_monterey} shows both.

@@fig gazebo_monterey
The scenario `monterey_canyon` in Gazebo. Left: the Otter. Right: the REMUS 100 at a depth of 40 m. The picture is green because the project assumes a visibility of 8 m here.
@@

@@example
The run takes 900 s. Along the way of the REMUS 100 the ground lies between 55 m and 223 m deep. After 300 s it is more than 50 m below the vehicle, and from then on there is no measured speed over ground, only one position from the USBL every 2 s with an error of some metres. The navigation error is 1.5 m on average (rms) and 5.2 m at most. During the first 300 s it was about 0.2 m.
@@

@@fig map_monterey_canyon w=88
The head of Monterey Canyon. White lines: 20, 50, 100, 150, 200, 300 and 400 m. The two routes belong to the scenario `monterey_canyon`. Data: NOAA NCEI. Not for navigation.
@@

## Lahaina, Maui {#sec:maui}

\index{Maui}\index{Lahaina}The third place lies between the islands of Maui, Lanai and Molokai ({fig:map_maui}). The ground falls slowly to about 80 m. The project assumes clear water with a visibility of 25 m here.

A BlueROV2 surveys a small field at a depth of 9 m, where the ground lies at 13.6 m. Its camera looks down and its multibeam sonar measures the ground. An Otter maps a larger area at the surface ({fig:gazebo_maui}). In July the swell comes from the south with 0.7 m and a period of 14.5 s. Such a long swell still moves the water at the depth of the ROV.

@@fig map_maui w=84
The sea off Lahaina. White lines: every 10 m. Data: NOAA NCEI. Not for navigation.
@@

@@fig gazebo_maui
The scenario `maui` in Gazebo. Left: the Otter in front of the island. Right: the BlueROV2 at a depth of 9 m with its lamps on.
@@

@@example
In 240 s the ROV stays within 0.10 m of its path, and its navigation is wrong by less than 0.08 m. The Otter leaves its lanes by 0.36 m on average.
@@

## The invented harbour {#sec:harbor-map}

\index{harbour!invented}The scenario `harbor_passage` has a bay that does not exist. It is made for tests with traffic, structures and shelter. {fig:map_harbor} shows it from above, and {fig:photo_harbor} shows it in the viewer.

Two smaller scenes are also invented. In `narrow_channel` two ships meet in a channel with a depth of 11.5 m and a width of 150 m ({fig:photo_channel}). Here squat and bank effects are strong ({ch:shallow}). In `dock` the survey boat leaves a basin between two quays while waves run to and fro ({sec:reflection}).

@@fig photo_channel w=80
The scenario `narrow_channel` in Gazebo, with the container ship and the supply vessel.
@@

@@fig map_harbor w=94
The harbour of `harbor_passage` with the routes of the container ship (orange) and of the survey boat (pink). Dots are buoys, stars are lighthouses.
@@
