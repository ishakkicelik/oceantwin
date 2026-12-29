# Draw your own harbour

## Start the editor {#sec:editor}

```bash
oceantwin edit my_harbor.yaml
```

The editor opens in the browser. A new file begins with open water.

@@fig guide_editor w=80
The editor. Left: things that you can place. Middle: the chart. Right: the picture and the values of the thing that you picked.
@@

## Draw in seven steps {#sec:draw}

1. **Coast.** Click *Coast* on the left, then click a few points on the chart from one side to the other. The Enter key ends the line. If land and water are on the wrong sides, change *Land* on the right.
2. **Breakwater.** Click *Breakwater*, click its corners and press Enter.
3. **Quay.** Click *Quay*, then its two ends.
4. **Crane, buoys, lighthouse.** Click the name, then the place. One click is enough. For a buoy choose *Port* or *Starboard* on the right.
5. **A boat.** Scroll down to *Vehicles*, click *Survey boat*, then click the start and the points of its route. Press Enter.
6. **Check.** The editor warns you when the route runs aground or goes through a wall. Drag the points until the warning is gone.
7. **Run.** Press *Run* at the top. The program computes the scene and shows it. Press *Save* to keep the drawing.

Drag things to move them. *Undo* takes back the last step.

@@fig guide_harbor w=62
The finished harbour in the viewer. The breakwater keeps the waves away from the quay.
@@

The file is ordinary text. To change a ready scenario, type for example `oceantwin edit harbor_passage`. The editor makes a copy and leaves the original as it is.

## A real place {#sec:real-place}

If you have a depth map of your harbour, the program can use it. It reads GeoTIFF (`.tif`) and ESRI grids (`.asc`). Put the file beside the scenario and write:

```yaml
world:
  terrain: {file: my_bay.tif, origin: [41.02, 29.01], size: 6000}
```

`origin` is the latitude and longitude of the point (0, 0), and `size` is the length of the side in metres. {Book:ownplace} explains where to get such maps for free, and it has a complete example.

Three real places are ready: `golden_gate`, `monterey_canyon` and `maui`. With a place and a date the program sets the usual waves, wind, tide and current:

```yaml
place: golden_gate
time: 2027-01-12 01:30
```
