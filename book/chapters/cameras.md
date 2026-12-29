# Cameras and lamps

Gazebo makes the picture of a camera. The simulator only knows where each camera stands, how its lens works and what should be in the picture. {sec:light} explains the light in the water, and {ch:ros} shows how to get the pictures.

## The camera model {#sec:camera}

\index{camera}\index{pinhole camera}Every vehicle has one camera that looks ahead. The scenario can change it, add more or remove it. The name of an additional camera begins with `camera`:

```yaml
    sensors:
      camera: {width: 1280, height: 720, fov: 70, rate: 20, noise: 0.01}
      camera_down: {position: [0.12, 0, 0.16], tilt: 90}
```

@@table camera-entries small
Entries of a camera.

| Entry | Meaning | Default |
|:--|:--|:--|
| `width`, `height` | size of the picture in pixels | 960, 540 |
| `fov` | horizontal angle of view in degrees, 1 to 170 | 80 |
| `rate` | pictures per second | 15 |
| `position` | place in body axes in m: forward, starboard, down | at the bow |
| `pan`, `tilt` | direction of the view in degrees, positive to starboard and positive down | 0, 3 |
| `noise` | standard deviation of the brightness, where 1 is white | 0 |
@@

The model is the ideal pinhole camera. A point with the coordinates $(x_c, y_c, z_c)$ in the axes of the camera falls on the pixel

$$ {#eq:pinhole}
u = f\,\frac{x_c}{z_c} + \frac{W}{2},\qquad
v = f\,\frac{y_c}{z_c} + \frac{H}{2},\qquad
f = \frac{W}{2\tan(\alpha/2)}
$$

Here $W$ and $H$ are the width and the height of the picture in pixels, $\alpha$ is the angle of view, and $f$ is the focal length in pixels. The axes of the camera follow the custom of image processing: $x_c$ to the right, $y_c$ down and $z_c$ along the view. There is no distortion of the lens. A real camera has some, above all behind a flat window under water.

The columns of the matrix $\mat R_c$ are the axes of the camera in body axes, for the pan $a$ and the tilt $t$:

$$ {#eq:camera-axes}
\mat R_c = \begin{bmatrix}
-\sin a & -\cos a\sin t & \cos a\cos t\\
\cos a & -\sin a\sin t & \sin a\cos t\\
0 & \cos t & \sin t
\end{bmatrix}
$$

Together with the attitude $\mat R$ of the vehicle, a point $\vect p$ in north, east, down has the camera coordinates $\mat R_c^T\mat R^T(\vect p - \vect p_v) - \mat R_c^T\vect r_c$, where $\vect p_v$ is the place of the vehicle and $\vect r_c$ the place of the camera on it.

@@example
A picture with 1280 pixels and an angle of view of 75° has $f$ = 834 pixels. A buoy that rises 4.35 m above the water is then 71 pixels high at a distance of 51 m, and 26 pixels at 139 m.
@@

@@in camera.py: Camera, Camera.project, Camera.pose, Camera.matrix

## What should be in the picture {#sec:boxes}

\index{bounding box}Someone who trains a network to find buoys needs thousands of pictures in which all buoys are marked. In the simulator nobody has to draw these marks. For each vehicle, buoy and lighthouse the program takes the eight corners of a box around it, computes their pixels with {eq:pinhole}, and gives the smallest rectangle that holds them. It also gives the distance and the kind of the object.

An object is left out when it is behind the camera, outside of the picture, smaller than 3 pixels, or behind land or a structure. The last one is tested with a ray to its middle. Waves and haze can still hide an object that is in the list. {fig:camera_boxes} shows an example. Boxes of ships are a little larger than the ship you see, because the corners of the box stand out beyond the round hull.

The example `find_buoys.py` in the folder `examples` uses these boxes to count how many buoys a simple colour detector finds. {ch:ros} describes it.

@@fig camera_boxes
Boxes for the camera in the example `find_buoys.yaml` at the start of the run, with the distance of each buoy. The line is the horizon.
@@

@@in camera.py: Camera.boxes

## Lamps {#sec:lamps}

\index{lamps}\index{lumen}An ROV carries lamps, since below some ten metres the red light is gone, and below a hundred there is little light at all. The makers give the light of a lamp in lumens and the angle of its beam. The program needs the strength in every direction. It uses the form

$$ {#eq:lamp}
I(\theta) = I_0\cos^m\theta,\qquad
m = \frac{\ln 0.5}{\ln\cos(\beta/2)},\qquad
I_0 = \frac{(m+1)\,\Phi}{2\pi}
$$

where $I$ is the strength in candela at the angle $\theta$ from the axis, $\beta$ is the angle of the beam between the two directions with half of the strength, and $\Phi$ is the light in lumens. The last equation makes sure that the light in all directions together is $\Phi$.

\index{BlueROV2!lamps}The BlueROV2 Heavy has four lamps with 1500 lm and a beam of 135°. These are numbers of the maker. {eq:lamp} gives $m$ = 0.72 and $I_0$ = 411 cd for each of them. The entry `lamps` of a vehicle changes them or gives lamps to a vehicle without any:

```yaml
    lamps: {lumens: 3000}                                 # brighter
    lamps: {points: [[0.5, 0, 0.2]], beam: 60, tilt: 30}  # one, 30° down
    lamps: false                                          # off
```

A picture shows at most eight lamps, the nearest ones first.

@@in camera.py: lamps; gazebo.py: MOST_LAMPS
