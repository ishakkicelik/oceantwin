# Add vehicles and sensors

## Another vehicle {#sec:another}

`vehicles` is a list. Each vehicle begins with a dash and needs a `name` and a `model`. The names of the models come from `oceantwin list`. In `dive.yaml` an ROV starts at 5 m depth and goes down in two steps:

```yaml
vehicles:
  - name: rov
    model: bluerov2_heavy
    start: [0, 0, 5]
    mission: {type: follow, speed: 0.4,
              points: [[0, 6, 5, 0], [0, 6, 8, 0], [0, 0, 8, 0]]}
```

The third number is the depth. For an ROV a point can have a fourth number, the heading in degrees. This ROV looks north all the time and moves to the side.

@@table missions small first
What a vehicle can do. This line stands in the entry of the vehicle.

| Task | Write |
|:--|:--|
| stay where it is | `mission: {type: hold}` |
| follow points | `mission: {type: follow, speed: 1.5, points: [[60, 0, 0], [60, 40, 0]]}` |
| go to one point | `mission: {type: go_to, point: [30, 10, 0]}` |
| keep a heading | `mission: {type: heading, heading: 45, speed: 1.5}` |
| inspect a platform | see {sec:inspections} |
| search an area in lanes | `mission: {type: survey, corner: [0, 0], length: 100, width: 60, spacing: 20, depth: 0}` |
@@

For two vehicles write a second entry with a dash and another name.

@@table guide-models small first
The names of the most used models.

| Kind | Write `model:` |
|:--|:--|
| underwater robots with thrusters | `bluerov2`, `bluerov2_heavy`, `rexrov2`, `eelume` |
| AUVs with a propeller and fins | `remus100`, `lauv_marie`, `micro_auv` |
| boats without crew | `otter`, `survey_boat`, `survey_usv` |
| ships | `supply_vessel`, `northern_clipper`, `container_ship`, `artemis`, `nivalis` |
| floating wind turbines | `oc3_hywind`, `oc4_semi` |
| oil and gas platforms | `issc_tlp`, `drilling_semi` |
@@

{Book:vehicles} has the numbers of all vehicles. Platforms are explained in {sec:own-turbine}, and the icebreaker in {sec:icebreaker}.

## Your own vehicle {#sec:own-vehicle}

The file of every model is in the folder `oceantwin_core/oceantwin_core/config`. Copy the one that is most similar to yours into the folder of your scenario, for example `survey_boat.yaml`. Give it another name, change the numbers that are different, and write the name of the file:

```yaml
    model: my_boat.yaml
```

If you have a drawing of the hull as an STL file, the program measures it and prints the entries for you. `--draft` is the depth of the hull below the water in metres:

```bash
oceantwin hull my_ship.stl --draft 2.95
```

{Book:ownvehicle} explains all entries, and what a drawing cannot tell.

## Sensors {#sec:sensors}

Every vehicle has its usual sensors already: a boat has GPS, a compass and an inertial unit, an ROV also has a depth sensor and a DVL. More sensors go into the entry `sensors`. This AUV searches a wreck with a side-scan sonar. It also measures the water and watches its battery. The complete file is `survey.yaml`:

```yaml
world:
  structures:
    - {type: wreck, at: [70, 20], length: 30, beam: 7}
vehicles:
  - name: auv
    model: remus100
    start: [-20, 0, 12]
    navigation: sensors
    sensors: {sidescan: {}, ctd: {}, battery: {}}
    mission: {type: survey, corner: [0, 0], length: 160, width: 50,
              spacing: 50, depth: 12, speed: 1.6}
```

The empty braces `{}` mean: take the usual values. To change one, name it: `gnss: {noise: 2.0}` makes a poor GPS. Run the file and save the measurements:

```bash
oceantwin run survey.yaml --save survey
```

@@fig guide_sidescan w=72
The file `auv_sidescan.png` from the folder `survey`. The wreck throws a dark shadow, because no sound comes back from behind it.
@@

The folder also has `auv_ctd.csv` with temperature, salinity and the speed of sound, and `auv_battery.csv`.

@@table sensor-list small first
The sensors and their names in the file.

| Purpose | Names |
|:--|:--|
| position and motion | `gnss`, `imu`, `ahrs`, `pressure`, `dvl`, `usbl`, `lbl`, `magnetometer` |
| distance and pictures | `altimeter`, `sonar`, `multibeam`, `sidescan`, `imaging_sonar`, `lidar`, `radar`, `camera` |
| water and air | `ctd`, `adcp`, `hydrophone`, `anemometer` |
| other ships, energy | `ais`, `battery` |
@@

With `navigation: sensors` the vehicle steers by what it measures. Without this line it knows its true place. The pictures of a camera come from Gazebo, see {sec:gz}. All values of the sensors are explained in {book:sensors}.

@@note
The sonar pictures were not compared with a recording of a real sonar. Use them to test your software, not to judge a real device.
@@

## Break something {#sec:break}

A test is more useful when things go wrong. Add these lines to the ROV in `dive.yaml`. One thruster loses half of its thrust after 90 s:

```yaml
    navigation: sensors
    twin: true
    actuator_faults: [{actuator: 2, loss: 0.5, start: 90}]
```

With `twin: true` a digital twin runs beside the vehicle and tells you which actuator has failed. Here it names the right one, `thruster_3`, 13 s after the fault. (`actuator` counts from 0.) {Book:twin} explains how it works.

A sensor can fail, too. This line stops the DVL after 60 s, and the navigation error grows from 6 cm to 2.6 m:

```yaml
    sensor_faults: [{sensor: dvl, type: dropout, start: 60}]
```
