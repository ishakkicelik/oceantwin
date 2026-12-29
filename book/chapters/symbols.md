# Symbols

These symbols have the same meaning in most chapters. Every chapter also explains the symbols of its own formulas at the place where they appear. Bold letters are vectors and matrices.

@@table symbols-place none long
**Place and motion**

| Symbol | Meaning | Unit |
|:--|:--|:--|
| $n,\ e,\ d$ | north, east and down in the map frame | m |
| $x,\ y,\ z$ | forward, starboard and down in the vehicle, or along, across and below the water surface | m |
| $\phi,\ \theta,\ \psi$ | roll, pitch and yaw (heading) | rad |
| $\mat R$ | rotation from the axes of the vehicle to north, east, down | |
| $u,\ v,\ w$ | speed forward, to starboard and down | m/s |
| $p,\ q,\ r$ | turn rate about these three axes | rad/s |
| $\vect\nu$ | the six velocities $[u, v, w, p, q, r]$ | m/s, rad/s |
| $\vect\nu_r$ | the same relative to the water | m/s, rad/s |
| $U$ | speed of the vehicle or of the wind | m/s |
| $t$ | time | s |
@@

@@table symbols-water none long
**Water, waves and wind**

| Symbol | Meaning | Unit |
|:--|:--|:--|
| $\rho,\ \rho_a$ | density of water and of air | kg/m³ |
| $g$ | gravity, 9.81 or as in the vehicle file | m/s² |
| $h$ | water depth | m |
| $H_s$ | significant wave height | m |
| $T_p$ | peak period of the spectrum | s |
| $a,\ k,\ L$ | amplitude, wave number and length of one wave | m, 1/m, m |
| $\omega$ | circular frequency of a wave | rad/s |
| $\beta$ | direction of a wave relative to north or to the ship | rad |
| $\zeta$ | height of the water surface | m |
| $S(\omega)$ | wave spectrum | m² s |
| $F$ | fetch, the open water in front of the wind | m |
| $U_{10}$ | mean wind speed at a height of 10 m | m/s |
| $V$ | visibility under water | m |
@@

@@table symbols-vehicle none long
**Vehicle**

| Symbol | Meaning | Unit |
|:--|:--|:--|
| $L,\ B,\ T$ | length, beam and draft | m |
| $\nabla$ | volume of water that the hull displaces | m³ |
| $m$ | mass | kg |
| $C_B,\ C_w$ | block coefficient and waterline coefficient | |
| $A_w$ | area of the waterline | m² |
| $\overline{GM}$ | metacentric height | m |
| $\mat M$ | mass matrix with added mass | kg, kg m, kg m² |
| $\mat C(\vect\nu)$ | Coriolis matrix | |
| $\vect d(\vect\nu_r)$ | damping | N, N m |
| $\vect\tau$ | forces and moments on the vehicle | N, N m |
| $D,\ n$ | diameter and speed of a propeller | m, 1/s |
| $J,\ K_T,\ K_Q$ | advance ratio, thrust coefficient and torque coefficient | |
| $GZ$ | righting arm | m |
| $\delta$ | angle of a rudder or a fin | rad |
| $F_h$ | depth Froude number, $U/\sqrt{gh}$ | |
@@

@@table symbols-control none long
**Control and estimation**

| Symbol | Meaning | Unit |
|:--|:--|:--|
| $\omega$ (control) | bandwidth of a controller | rad/s |
| $\psi_d,\ r_d,\ U_d$ | wanted heading, turn rate and speed | rad, rad/s, m/s |
| $\Delta$ | look-ahead distance | m |
| $\sigma$ | standard deviation | as the value |
| $\mat P,\ \mat Q$ | covariance of the estimate and of the disturbance in a Kalman filter | |
| $\vect b_a,\ \vect b_g$ | bias of the accelerometer and of the gyroscope | m/s², rad/s |
| $\ell_i$ | loss of actuator $i$, 0 healthy and 1 without effect | |
@@
