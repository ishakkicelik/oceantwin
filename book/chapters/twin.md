# The digital twin

\index{digital twin}A digital twin is a model that runs beside the real vehicle and gets the same commands. As long as both move alike, the vehicle is healthy and the model is right. When they begin to differ, something has changed: a thruster is weak, the current is stronger than expected, or the vehicle has picked up some weight. The twin of this program finds out which of these it is, and by how much.

In the simulator the "real" vehicle is a simulated one. The twin does not know this. It sees only the commands and the navigation data, and it has its own copy of the model without the fault. The same class can be fed with the data of a real vehicle through ROS 2 ({ch:ros}).

```yaml
vehicles:
  - name: rov
    model: bluerov2_heavy
    navigation: sensors
    twin: true
    reconfigure: true
    actuator_faults: [{actuator: 1, loss: 1.0, start: 60}]
```

The twin works for ROVs, for AUVs and for boats with two propellers. The ships do not have one.

## Finding the force that the model does not explain {#sec:observer}

\index{disturbance observer}The first step is an observer. It compares the measured velocity $\vect\nu$ with a velocity $\hat{\vect\nu}$ that the model computes, and builds up a force $\vect w$ until both agree:

$$ {#eq:observer}
\begin{aligned}
\dot{\hat{\vect\nu}} &= \mat M^{-1}\left(\vect F(\vect\nu, \vect v_c) + \vect w\right) + 2b\,\vect e,\qquad \vect e = \vect\nu-\hat{\vect\nu}\\
\dot{\vect w} &= b^2\,\mat M\,\vect e
\end{aligned}
$$

$\vect F$ is the force of the model of {ch:motion} with the commands that were sent and with the present estimate $\vect v_c$ of the current. $b$ is the bandwidth of the observer in rad/s. After a time of some $1/b$, $\vect w$ is the force and moment that the model cannot explain. It has six numbers.

The bandwidth is 0.3 rad/s for an ROV, 1.0 for an AUV and 0.5 for a boat. It must be slower than the waves. The controller works against each wave, and a fast observer would take this work for a weak thruster.

@@in twin.py: DigitalTwin, DigitalTwin.update

## From the force to the cause {#sec:diagnosis}

\index{fault!actuator}Six numbers are not enough to find ten causes at one moment. But the causes leave different traces when the vehicle moves around. A weak thruster is seen only while it works. A current pushes in the same direction over the ground when the vehicle turns, and extra weight always pulls down. So the second step collects the evidence over time.

The unknown causes are the numbers

$$ {#eq:twin-state}
\vect x = [\,\ell_1,\,\dots,\,\ell_n,\;\Delta v_N,\;\Delta v_E,\;\Delta W\,]^T
$$

with the loss $\ell_i$ of each actuator (0 is healthy, 1 is dead), the change of the current in m/s, and the extra weight in N. Each cause makes a known force when it has the size 1. These forces are the columns of a matrix:

$$ {#eq:twin-columns}
\mat H = \left[\;-\vect\tau_1\;\cdots\;-\vect\tau_n\quad \frac{\partial\vect F}{\partial v_N}\quad \frac{\partial\vect F}{\partial v_E}\quad \begin{matrix}\mat R^T\vect e_z\\ \vect 0\end{matrix}\;\right]
$$

$\vect\tau_i$ is the force and moment that the actuator $i$ makes now. The derivatives come from a small step of 0.02 m/s in the current. The observer delays $\vect w$, so $\mat H$ goes through the same second-order filter $b^2/(s+b)^2$ before the two are compared. For a boat the last column is zero, since nobody measures its draft.

\index{Kalman filter!in the twin}Then $\vect w \approx \mat H\vect x$, and a Kalman filter finds $\vect x$.

\index{twin!first estimate}**The first estimate of the current.** The drag grows with the square of the speed, so the two columns of the current are only correct close to the true current. A filter that starts from zero in a strong current can end at a wrong value. The twin therefore begins with a search. After $5/b$ seconds it puts 161 currents into the full model, from zero to 1.5 m/s in 16 directions, and keeps the one that leaves the smallest unexplained force. A few Newton steps refine it. In this sum small losses and some extra weight count as noise. For the BlueROV2 it takes about 25 s until the twin knows the current. All actuators should work during this time, because the twin can take a thruster that is already weak for a part of the current.

**The filter.** After the search the filter corrects the current and the weight. The losses follow from $7/b$ seconds on. Each loss starts with a variance of 0.003, which grows by $5\times10^{-4}$ per second, so the filter can follow a thruster that fails later. The current may change much more slowly. The noise of the six forces is not known in advance. The filter estimates it from its own errors over about 20 s. Neighbouring samples are alike because of the observer, so each sample counts less, with the factor $2/(b\,h)$ on the variance for the time step $h$. The current of the model moves toward the estimate, and this keeps $\vect w$ small.

@@in twin.py: DigitalTwin._search, DigitalTwin._regress, Diagnosis

## What counts as a fault {#sec:fault-rule}

A model is never exact. A battery that gets weak makes all thrusters weaker, and a wrong drag coefficient looks similar. The program calls an actuator faulty only when three things are true: its loss is more than 0.3 above the common loss of all actuators (their median, for vehicles with more than three of them), it is more than four times its own uncertainty, and both hold for 3 s.

With `reconfigure: true` the autopilot then uses the new knowledge. It divides the force among the thrusters with {eq:allocation} and gives the weak one less or nothing ({sec:t200}). An ROV with eight thrusters can lose one and still move in all six directions.

@@fig twin_failure
The scenario `rov_thruster_failure`. The second thruster stops at 60 s. Top: the estimated loss of all eight thrusters. Bottom: the estimated current.
@@

@@example
{fig:twin_failure} shows a run with seed 2. The thruster stops at 60 s, and the twin reports the right one at 67 s. Its loss is estimated as 0.94 at the end, the true value is 1. The other seven show a loss of 0.07 to 0.18, although they are healthy. This is a common part, and the median takes most of it away. Between 60 and 80 s the robot is up to 0.37 m off its path. After that, with seven thrusters, it stays within 0.12 m.
@@

The estimate of the current is not exact: 0.11 m/s to the north and 0.14 m/s to the east at the end of this run, while the mean current of the scenario is 0.10 and 0.17 m/s. The current also changes slowly in this scenario, so a part of the difference is real.

\index{DVL!lost}The twin compares forces, and the drag depends on the velocity through the water. So it needs a good velocity. When the DVL loses the ground, the navigation knows the velocity only poorly, and an error of 0.2 m/s can look like a weak propeller. The filter therefore gets the uncertainty $\sigma_v$ of the velocity from the navigation as soon as no sensor has measured it for 3 s. It adds the noise $\sigma_v^2\,\mat H_c\mat H_c^T$ to the six forces, where $\mat H_c$ are the two columns of the current, because a wrong velocity and a current have the same effect. This noise lasts long, about 30 s by our assumption, and it counts more by this factor. The twin then keeps the last current and does not blame an actuator for a force that a wrong velocity can explain. The price is a later answer: a thruster that really fails during this time is reported late or not at all.

The twin can only name causes that it knows. A healthy thruster that stands still gives no evidence, and a fault in it stays hidden until the controller uses it. The pull of a cable ({sec:tether}) is not in the list of causes, and a part of it appears as current.

## Looking ahead {#sec:forecast}

\index{forecast}The twin can also run ahead of time. The function `forecast` copies the model, the autopilot and the present state, sets the estimated current and the estimated losses, and continues the mission in fast motion. The result says where the vehicle will be, how far it leaves the path, when it arrives, and for an ROV how much energy the thrusters take. Nothing in the twin itself changes. In this way an operator can ask whether the robot will reach the end with a dead thruster before sending it on.

```python
from oceantwin_core.scenario import build_scenario, load_scenario

world, agents, _ = build_scenario(load_scenario('rov_thruster_failure'))
rov = agents['rov']
while rov.sim.t < 100:
    rov.step(agents)
ahead = rov.twin.forecast(rov.state, rov.pilot, horizon=150)
print(rov.twin.diagnosis.faulty)
print(ahead['finished'], ahead['finish_time'], ahead['energy_wh'])
```

At 100 s the program answers that the second thruster is faulty and that the mission will end in 102.7 s, so at 202.7 s. The simulated vehicle finished at 202.74 s, and the positions differed by 0.05 m (rms). The energy is another matter. The forecast says 0.34 Wh, and the run took 0.46 Wh. The forecast works in calm water without noise, while the thrusters of the vehicle also answer to the waves and to the noise of the navigation. Take the energy as a lower limit.

@@in twin.py: DigitalTwin.forecast, DigitalTwin.diagnosis, DigitalTwin.efficiency
