# Write your own scenario

## The file {#sec:file}

Write these lines in a text editor and save them in a new folder as `first.yaml`:

```yaml
name: first
duration: 150
seed: 1
ocean:
  seabed_depth: 15
  wind: {speed: 8, direction_from: 270, gust: natural}
  waves: {fetch: 5000}
  current: {speed: 0.3, direction_to: 90}
vehicles:
  - name: boat
    model: otter
    start: [0, 0, 0]
    navigation: sensors
    mission: {type: follow, speed: 1.2,
              points: [[60, 0, 0], [60, 40, 0], [0, 40, 0]]}
```

The lines below `ocean` and `vehicles` begin with two or more spaces. Do not use the tab key. A place is written as `[north, east, down]` in metres, so `[60, 40, 0]` is 60 m north and 40 m east of the start, at the surface. Directions are those of a compass: 0 is north, 90 is east.

Open the terminal in this folder and type:

```bash
oceantwin view first.yaml
```

@@fig guide_first w=56
The boat of `first.yaml` after one minute. The small chart shows the route.
@@

## Change something {#sec:change}

Change one line, save the file and run it again. These lines are used most:

@@table sea-lines small first
The sea in one line each. All of them stand below `ocean`.

| You want | Write |
|:--|:--|
| more wind | `wind: {speed: 12, direction_from: 270, gust: natural}` |
| waves that you choose | `waves: {hs: 1.0, tp: 5, direction_from: 240}` |
| waves made by the wind | `waves: {fetch: 20000}` |
| a stronger current | `current: {speed: 0.8, direction_to: 45}` |
| shallow water | `seabed_depth: 5` |
| muddy water in the picture | `visibility: 3` |
| foam and hits on the bow | `surface_effects: true` |
@@

`hs` is the significant wave height in metres. It is close to the height that a sailor would tell you. `tp` is the time between two crests in seconds. `fetch` is the length of open water in front of the boat in metres: more water and more wind give higher waves, and the program computes how high.

Wind and waves are named after the direction *from* which they come, and the current after the direction *to* which it flows. Weather reports do the same.

## Choose the first picture {#sec:view}

At the end of the file you can say where the camera stands when the page opens, and how high the sun is:

```yaml
view:
  focus: boat
  sun: 25
  clouds: 0.3
  camera: {distance: 12, height: 3, angle: 30}
```

`angle` goes around the vehicle: 0 is behind it, 90 on its port side, 180 in front of it. In the browser you can still turn the view with the mouse.

## The same sea again {#sec:seed}

`seed` is a number for everything that is random: the waves, the gusts and the noise of the sensors. With the same number you get exactly the same run. With another number you get another sea of the same strength:

```bash
oceantwin run first.yaml --seed 2
```

To try many seas at once, let the program do it:

```bash
oceantwin benchmark first.yaml --seeds 5
```

It prints a table with the mean and the largest distance from the route, the error of the navigation, and how many runs reached the end. Chapters {n:wind} and {n:waves} of the book explain the wind and the waves.
