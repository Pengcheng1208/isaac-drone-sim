# Trajectory and Control Derivation for the 3D Cylindrical Helix Climb

This implementation generates a **three-dimensional cylindrical helix with constant radius that rotates about a vertical axis and climbs continuously**. Its horizontal projection is a circle, its height keeps increasing, and the radius does not grow with time. The trajectory is implemented by `HelixTrajectory` in `isaac_drone/c_flight_control/l1_trajectory/helix.py` (a subclass of `FlightTrajectory` sharing `takeoff` and `start_hover` with the straight-line path), and the matching config is `trajectory: {kind: helix, ...}` (the file name spiral_math is kept for historical reasons).

What is derived here is the control reference. The actual flight path will deviate from it because the real motion is also affected by the full rigid-body dynamics, control error, thrust saturation, ground contact and any enabled disturbances. The parameters and examples below are set for this task; they are not calibration results from the real ARL vehicle.

## 1. Five phases starting from the actual center of mass

`reset(initial_state)` records the actual center-of-mass position of the whole vehicle $p_0$, the actual heading and the simulation time $t_0$. Position always means the **center of mass of the whole vehicle**, not the origin of the USD root link. The current entry point places the body using the collision geometry bounds and an explicit ground clearance, and resets the velocity as configured. A ground-settling gate based on sustained contact or rest time is not implemented yet. If the linear or angular speed of the initial state exceeds the configured thresholds, trajectory initialization raises an error.

Let $T_d$ denote spin-up, $h$ the vertical climb, $T_o$ takeoff duration, $T_s$ start hover duration and $T_h$ helix duration. The path starts at $t_p=T_d+T_o+T_s$ relative to reset.

| Phase | Interval relative to reset | Reference |
|---|---|---|
| `spin_up` | $[0,T_d)$ | Hold position and heading at reset |
| `takeoff` | $[T_d,T_d+T_o)$ | Vertical ascent by $h$ to rest at the initial heading |
| `start_hover` | $[T_d+T_o,t_p)$ | Stationary, level reference with the same heading |
| `helix` | $[t_p,t_p+T_h)$ | Accelerate, cruise and brake along the 3D helix |
| `hold` | $[t_p+T_h,\infty)$ | Hold endpoint and final yaw |

`motion_duration_s` includes $T_o+T_s+T_h$. The pre-path release check uses measured position, speed, attitude and angular speed. An unsettled vehicle aborts the trial before entering the path. The final completion monitor only recognizes `hold`. The controller remains active after reaching the endpoint.

The spin-up duration `vehicle.launch.spin_up_s` only shifts the reference in time: the trajectory starts when spin-up ends, the reference stays at the start point during spin-up, and the control loop applies the rotor-speed startup envelope. Contact-settling detection and an automatic takeoff permission gate are not implemented yet. The trajectory module does not operate the motors, advance physics time, or modify the state.

## 2. Where the ninth-degree speed ramp comes from

Each speed ramp uses its own normalized time $u=(t-t_{\mathrm{start}})/T$. The ramp function is 0 for $u\le0$ and 1 for $u\ge1$, and inside the interval it is

$$
S(u)=126u^5-420u^6+540u^7-315u^8+70u^9.
$$

It satisfies ten endpoint conditions:

$$
S(0)=0,\quad S(1)=1,\qquad
S^{(k)}(0)=S^{(k)}(1)=0,\quad k=1,2,3,4.
$$

So position, velocity, acceleration, jerk (the derivative of acceleration) and snap (the derivative of jerk) all join continuously with a segment at rest. One way to construct it is to set

$$
S'(u)=C u^4(1-u)^4.
$$

The fourfold zeros at both ends make the first to fourth derivatives zero, and normalizing the integral gives

$$
1=\int_0^1 S'(u)\,du=C\frac{4!4!}{9!},\qquad C=630.
$$

Expanding and integrating gives the ninth-degree polynomial above. It is also the only polynomial of degree at most nine that satisfies these ten boundary conditions: if there were two solutions, their difference would have a zero of multiplicity at least five at both 0 and 1, so it would have to contain the factor $u^5(u-1)^5$, which contradicts the degree being at most 9.

**This is a ninth-degree Hermite interpolation that meets the given endpoint conditions; it is not optimized as a minimum-snap solution.** The derivation does not solve for a global minimum of any trajectory integral cost.

The first four derivatives of the progress function with respect to normalized time are

$$
\begin{aligned}
S' &=630u^4(1-u)^4,\\
S''&=2520u^3(1-u)^3(1-2u),\\
S'''&=2520u^2(1-u)^2(3-14u+14u^2),\\
S''''&=15120u(1-u)(1-2u)(1-7u+7u^2).
\end{aligned}
$$

The polynomial shapes the **speed** during each ramp. The normalized distance $s_0(t)=\sigma(t)$ is the integral of the speed divided by path length. In Sections 3–7, $s_k=d^k\sigma/dt^k$. Section 16 gives the piecewise formulas. The implementation uses $S(u)=1-S(1-u)$ near the end to reduce cancellation.

## 3. Vertical takeoff

The end point of the takeoff phase is

$$
p_o=p_0+h e_z,\qquad e_z=(0,0,1)^\mathsf T.
$$

The position and its derivatives are written with the progress function of this phase:

$$
p(t)=p_0+h s_0(t)e_z,\qquad p^{(k)}(t)=h s_k(t)e_z,\quad k=1,2,3,4.
$$

The horizontal position stays at $p_{0,xy}$ for the whole takeoff phase. The motion derivatives up to fourth order are zero at the start and at the end, and the final position is exactly the start point of the next phase.

## 4. Locating the cylinder axis automatically to remove the lateral jump

Let the radius be $R>0$, the initial phase angle $\theta_0$, the signed number of turns $N\ne0$, and the net climb of this phase $H>0$. A positive number of turns means counterclockwise when looking down from world +Z, a negative number means clockwise, and the number of turns may be a non-integer.

The horizontal position of the cylinder axis is computed from the actual start point:

$$
c_{xy}=p_{0,xy}-R
\begin{bmatrix}\cos\theta_0\\\sin\theta_0\end{bmatrix}.
$$

So $p_0$ is the start point on the circle, not the center, and there is no instant sideways jump of one radius. Let

$$
\Theta=2\pi N,\qquad
\theta(t)=\theta_0+\Theta s_0(t),
$$

then the three-dimensional trajectory is

$$
p(t)=
\begin{bmatrix}
c_x+R\cos\theta(t)\\
c_y+R\sin\theta(t)\\
p_{o,z}+H s_0(t)
\end{bmatrix}.
$$

The radius is constant, and

$$
\frac{dz}{d\theta}=\frac{H}{\Theta}
$$

is constant inside the phase, so the curve is a cylindrical helix with a fixed geometric pitch. Changing the time progress only changes the speed along the curve, not the geometric curve itself.

The end point is

$$
p_f=\begin{bmatrix}
c_x+R\cos(\theta_0+\Theta)\\
c_y+R\sin(\theta_0+\Theta)\\
p_{0,z}+h+H
\end{bmatrix}.
$$

If $N$ is an integer, the horizontal end position returns to the start point; if the number of turns is not an integer, the end point stops at the corresponding phase angle on the circle. The interface `endpoint_position_w` returns a copy of this position.

## 5. Full analytic expressions for velocity, acceleration, jerk and snap

Define the unit radial and unit tangential vectors, which change with the phase angle:

$$
e_r=(\cos\theta,\sin\theta,0)^\mathsf T,\qquad
e_t=(-\sin\theta,\cos\theta,0)^\mathsf T.
$$

Let $\theta_k=\Theta s_k$. Since $\dot e_r=\theta_1e_t$ and $\dot e_t=-\theta_1e_r$, differentiating repeatedly gives

$$
\begin{aligned}
v &= R\theta_1 e_t+Hs_1e_z,\\
a &= R(\theta_2e_t-\theta_1^2e_r)+Hs_2e_z,\\
j &= R\big[(\theta_3-\theta_1^3)e_t-3\theta_1\theta_2e_r\big]+Hs_3e_z,\\
s_{\mathrm{snap}} &= R\big[(\theta_4-6\theta_1^2\theta_2)e_t
 +(\theta_1^4-3\theta_2^2-4\theta_1\theta_3)e_r\big]+Hs_4e_z.
\end{aligned}
$$

These expressions include every chain-rule term from the trigonometric functions: not only the tangential acceleration, but also the centripetal acceleration and the higher-order coupling terms. The code writes them to `velocity_w`, `acceleration_w`, `jerk_w` and `snap_w`, and uses these analytic reference derivatives directly instead of finite differences of discrete positions.

At the start and end of the helix, $\theta_1\ldots\theta_4$ and $s_1\ldots s_4$ are all zero, so the derivatives up to fourth order all vanish. Joined with the takeoff and the final hold, the whole position reference is $C^4$; the fifth derivative can jump at the joins, so the whole reference is not necessarily $C^5$ continuous.

## 6. Cruise speed and peak tangential acceleration

Let $V$ be `cruise_speed_m_s` along the three-dimensional helix, $A$ be `max_tangential_acceleration_m_s2`, and $K=\max S'=315/128$. The geometric length is $L=\sqrt{(R\Theta)^2+H^2}$. Speed is $L\dot\sigma$, and the peak absolute tangential acceleration during a speed ramp of duration $T_r$ is $VK/T_r$. Since each ramp covers $VT_r/2$, we obtain

$$
T_r=KV/A,\qquad T_c=L/V-T_r,\qquad T_h=2T_r+T_c=L/V+T_r.
$$

If $L<KV^2/A$, the path is too short to reach the requested speed. The loader rejects that combination. Equality permits a single peak with zero cruise duration. During cruise the tangential acceleration vanishes while the normal acceleration remains $R(\Theta V/L)^2$. Total acceleration, thrust and tilt still require separate checks.

For the vertical ascent we use two equal ramps without a plateau. With height $h$ and independent vertical acceleration limit $A_z$ (`takeoff_acceleration_m_s2`), their common duration is $T_z=\sqrt{Kh/A_z}$ and their peak vertical speed is $h/T_z$. This gives $T_o=2T_z$. Changing the helix speed or tangential acceleration leaves takeoff unchanged.

## 7. Continuous yaw strategy

The initial yaw $\psi_0$ is taken from the projection of the body X axis of the actual attitude onto the world XY plane. If this projection degenerates to zero, trajectory initialization raises an error.

The vertical climb and start hover keep $\psi_0$. During the path's acceleration ramp, blend to its desired heading with the same ninth-degree function as the speed. Write $u$ for elapsed path time divided by ramp duration, clamped to $[0,1]$. Set $D=0$ in `fixed` mode and $D=\Theta$ in `tangent` mode. The initial alignment $\delta$ equals the configured yaw offset in fixed mode. For tangent mode it is the shortest signed rotation from $\psi_0$ to $\theta_0+\operatorname{sgn}(N)\pi/2+\psi_{\mathrm{offset}}$.

$$
\psi=\psi_0+\delta S(u)+D\sigma,\qquad
\dot\psi=\delta S'(u)/T_r+D\dot\sigma,\qquad
\ddot\psi=\delta S''(u)/T_r^2+D\ddot\sigma.
$$

Thus heading and angular rates start continuously from the common reference. After acceleration the fixed or tangent heading applies exactly. Yaw remains unwrapped through the final hold. For the preset helix, $\delta=0$ at the nominal initial yaw.

During acceleration, write $w=DV/L$ and $b=\delta/T_r$. The rate is $w S(u)+b S'(u)$. If $b\ne0$, the interior extremum solves $wu(1-u)+4b(1-2u)=0$. Compare its magnitude to $|w|$, the peak absolute rate over cruise and braking. If $b=0$, the peak is simply $|w|$. The feasibility check rejects excessive yaw rates.

## 8. Relation to the low-level motion control

Let the actual center-of-mass position and velocity be $p,v$, the reference values $p_d,v_d,a_d$, the true mass of the whole vehicle $m$, and the world gravity vector $g$. Without limiting, the position feedback produces the desired force

$$
F_d=m\big[a_d+K_p(p_d-p)+K_v(v_d-v)+K_i\eta-g\big].
$$

Here $K_p,K_v,K_i$ act per axis, and the integral state $\eta$ has an explicit upper limit and anti-windup feedback. The mass is taken from the model actually loaded, and it includes the rotor masses and the actual position of the center of mass.

The controller first applies the configured acceleration and tilt constraints. If nothing is limited and the reference provides jerk/snap, the derivatives of the desired force are split as

$$
\dot F_d=m j_d+\frac{dF_{\mathrm{feedback}}}{dt},\qquad
\ddot F_d=m s_d+\frac{d^2F_{\mathrm{feedback}}}{dt^2},
$$

where $F_{\mathrm{feedback}}=F_d-ma_d$. The reference part is computed analytically and the feedback part is differenced from the state history, so the derivative of the error feedback is included as well. When a constraint limits the command, the numerical derivative of the actual limited total desired force is used instead. On the first computation there is no feedback history yet and this part of the derivative is unknown, so it is initialized to zero; this does not mean that the derivative of the feedback term on a real drone is necessarily zero.

The desired attitude $R_d$ is built from the direction of the desired force and the yaw:

$$
b_{3d}=\frac{F_d}{\|F_d\|},\quad
b_{2d}=\frac{b_{3d}\times(\cos\psi_d,\sin\psi_d,0)^\mathsf T}
{\|b_{3d}\times(\cos\psi_d,\sin\psi_d,0)^\mathsf T\|},\quad
b_{1d}=b_{2d}\times b_{3d},\quad R_d=[b_{1d}\ b_{2d}\ b_{3d}].
$$

Zero thrust and degenerate directions are handled by separate branches in the control module. The yaw in this construction is an auxiliary horizontal heading. When the body tilts, it is not exactly the same as the yaw obtained from the actual attitude under the various Euler angle definitions.

Let the full inertia about the center of mass be $J$ and the actual body-frame angular velocity be $\Omega$:

$$
e_R=\frac12(R_d^\mathsf TR-R^\mathsf TR_d)^\vee,\qquad
e_\Omega=\Omega-R^\mathsf TR_d\Omega_d.
$$

The desired angular velocity and angular acceleration come from the first and second derivatives of the desired rotation matrix, and the control torque is

$$
M_d=-K_Re_R-K_\Omega e_\Omega
+\Omega\times(J\Omega)
+J\left(R^\mathsf TR_d\dot\Omega_d
-\Omega\times(R^\mathsf TR_d\Omega_d)\right).
$$

The attitude gains follow the **direct torque gain** meaning of the local Lee controller and are not multiplied by the inertia again; the full inertia appears in the gyroscopic term and in the angular-acceleration feedforward term. The total positive thrust command is

$$
f_d=\max(0,F_d^\mathsf TRe_3).
$$

The bounded allocator distributes the wrench to the four rotors. PhysX advances the rigid body using the resulting forces.

## 9. Usage example and interface

The preset uses a 2 s spin-up and a 1 m takeoff. The 1 m radius, five turns and 5 m climb give 31.811 m of helix. At 3 m/s and 3 m/s², takeoff takes 1.811 s, each helix ramp takes 2.461 s and cruise takes 8.143 s. After a 2 s start hover, the helix begins at 5.811 s. Cruise spans approximately 8.272 to 16.415 s. Endpoint hold begins at 18.876 s. The automatic run budget adds the 10 s hold window and two 5 ms steps.

```python
from isaac_drone.c_flight_control.l1_trajectory import build_trajectory

trajectory = build_trajectory(config["trajectory"])   # {kind: helix, ...}
trajectory.reset(actual_initial_state, start_time_s=spin_up_s)
schedule = trajectory.timing_report()
reference = trajectory.sample(current_simulation_time_s)
phase = trajectory.phase(current_simulation_time_s)
endpoint = trajectory.endpoint_position_w
```

`sample()` is a pure sampling interface that does not advance internal time: the same time returns the same reference, so records can be looked up again. `time_s` is absolute simulation time and cannot be earlier than the most recent reset; another reset sets a new actual start point and time origin. The parameters are parsed strictly by `HelixParams` (`TRAJECTORIES.parse`). The standalone math regression tests are in `tests/test_helix.py` and cover the analytic derivatives up to fourth order, endpoint continuity, both rotation directions, yaw continuity and peak speed. These tests do not replace actual flight validation in Isaac Sim.

## 10. Feasibility screening before takeoff

`validate_trajectory_feasibility()` takes the trajectory already reset from the actual initial state, the nominal mass, the full inertia about the center of mass, the nominal allocation matrix and the current per-rotor thrust limits, and rejects plans that clearly cannot be executed. It does not change the task parameters automatically, and the check does not assume ideal motors.

The check has three parts:

1. **Static hover condition.** The four thrust axes must be compatible with the body +Z convention of the current controller, and the collective thrust and the three attitude channels must be independent; within the actual per-rotor limits, it must be possible to allocate the force needed for hover with zero net torque. When the center of mass is offset, the hover thrusts of the rotors are not necessarily equal; a lower limit that is too high can also make hover infeasible.
2. **Analytic peak yaw rate.** Using the peak rates in Section 7, check whether the peak rate including heading alignment exceeds the control configuration. This check uses the analytic peak, covers all continuous time in both phases, and does not depend on finite sampling.
3. **Sampled nominal dynamics.** The stationary phase is checked at its boundaries and midpoint. Each moving speed-law piece includes its endpoints and midpoint with at least 33 samples. The interval count also covers at least 16 intervals per revolution on average. The check evaluates acceleration, required tilt and the nominal thrust and torque against the vehicle limits.

At each nominal check point the reference is assumed to be tracked exactly. This assumption is only used to compute the basic rigid-body force/torque that this reference needs:

$$
F=m(a_d-g),\qquad f=\|F\|,\qquad
M=J\dot\Omega_d+\Omega_d\times(J\Omega_d).
$$

$R_d,\Omega_d,\dot\Omega_d$ are computed from the analytic jerk/snap and the yaw derivatives; the allocator checks whether the target body-frame wrench $(0,0,f,M_x,M_y,M_z)$ can be realized within the given bounds. The attitude PD error terms are zero here only because that is **how a nominal trajectory point is defined**. The actual tracking error is not zero, and feedback control is still active in the real simulation.

The outputs keep exact analytic results and sample statistics apart: `exact_*yaw_rate_peak*` is the analytic peak of this time law, while `sampled_max_*` and the per-rotor thrust margins come only from the listed check points. The numerical residual tolerance is for floating-point solver error; it is not an extra dynamic margin added by hand.

**Passing the screening does not guarantee feasibility in continuous time, and it does not guarantee closed-loop stability or collision-free flight.** There can still be extrema between samples that were not sampled; the current screening does not verify motor rise/fall dynamics, command rates, battery transients, sensor noise, disturbances or the margin left for feedback correction. The report returns `continuous_time_certificate: false`, `closed_loop_guarantee: false` and `motor_dynamic_feasibility_checked: false`. The real motor limits still apply in the actuator model, and the tracking performance has to be judged later from the actual simulated trajectory and logs.

## 11. Where the geometric controller comes from and where it applies

The attitude error, the angular-velocity frame transformation and the geometric control structure with the full inertia follow Lee, Leok and McClamroch, [Geometric Tracking Control of a Quadrotor UAV on SE(3), CDC 2010](https://mathweb.ucsd.edu/~mleok/pdf/LeLeMc2010_quadrotor.pdf), and were checked against the local Isaac Lab Lee controller source. In the paper the third body axis points opposite to the thrust; this project takes body +Z as the positive thrust direction, so the translation and thrust formulas here are written in this project's convention, and the symbols in the paper need a coordinate conversion before they can be used.

The stability result of this continuous rigid-body control theory cannot be applied directly to this project. The local implementation has a discrete control period, finite motor thrust, tilt and command limiting, numerical feedback derivatives, contact and optional disturbances, and stability under these conditions needs to be verified separately. The endpoint smoothness of the ninth-degree trajectory, the nominal feedforward feasibility screening, the continuous control theory and the actual discrete simulation results are conclusions at different levels.

## 12. Allocating the body control target to the four rotors

Let $r_i$ be the position of the thrust application point of rotor $i$ in the root body frame, $c$ the position of the true center of mass of the whole vehicle in the same frame, and $a_i$ the unit thrust axis of that rotor. Let $f_i\ge0$ be its thrust magnitude, $\sigma_i\in\{-1,+1\}$ the sign of the reaction torque about that axis, and $k_{\tau i}$ the ratio of reaction torque to thrust, in m.

The contribution of this rotor about the center of mass of the whole vehicle is

$$
F_i=f_i a_i,\qquad
M_i=(r_i-c)\times(f_i a_i)+\sigma_i k_{\tau i}f_i a_i.
$$

So column $i$ of the allocation matrix is

$$
A_i=\begin{bmatrix}
a_i\\
(r_i-c)\times a_i+\sigma_i k_{\tau i}a_i
\end{bmatrix},\qquad
w=Af,\quad f=(f_1,f_2,f_3,f_4)^\mathsf T.
$$

All positions, axes and the center of mass here come from the actual loaded result, and $k_{\tau i}$ is read from the corresponding native actuator configuration. The four arm lengths use their actual values and do not have to be equal, and the arm length of the upstream reference matrix in the YAML is not used. $\sigma_i$ is the sign convention of the reaction torque; it is recorded separately from the rotor speed magnitude, and a minus sign by itself does not indicate the wiring direction of the real vehicle.

The controller uses $c_{nom}=c-\Delta c$, where $\Delta c$ is the configured body-frame CoM offset in metres. With unchanged reaction torque calibration the nominal matrix is

$$
A_{nom,i}= A_i+\begin{bmatrix}0_{3}\\\Delta c\times a_i\end{bmatrix}.
$$

When reaction torque mismatch is enabled, scale the reaction term by the inverse of its ratio before translating the moment reference. For parallel body +Z rotors, the CoM contribution to actual minus nominal torque is $(-\Delta c_y T,\Delta c_x T,0)$ at equal rotor thrusts between the two models, with $T=\sum_i f_i$. The physical matrix already accounts for this difference.

The allocator solves

$$
\min_{\underline f\le f\le\overline f}
\|W(A_{nom}f-w_d)\|_2^2+\lambda\|f-f_{\mathrm{prev}}\|_2^2.
$$

$W=\mathrm{diag}(\mathrm{weights})$ scales the force and torque residuals numerically, and $\lambda\ge0$ is a smoothing penalty relative to the previous valid thrust command. The weights are interpreted as residual multipliers, so the coefficients in the quadratic cost are the squares of the weights; mixing N and N·m in one cost requires an explicit choice of scale/priority. A nonzero regularization lets a small wrench residual remain in exchange for a smaller command change, so in that case the allocation is no longer strictly error-free.

Each of the four variables has three active states: at the lower bound, free, or at the upper bound. The program enumerates at most $3^4=81$ combinations, solves a least-squares problem for the free variables in each one, and keeps the solution that satisfies the bounds and has the lowest total cost. This is different from computing a pseudo-inverse first and then roughly clipping all motors. The actual and nominal allocation matrices, the per-rotor bounds, the allocation result and the unrealized residual are all kept in the log.

## 13. Units and conversion from thrust to rotor speed

Let $k_0$ be the midpoint of the configured interval, $r$ the common ratio and $\delta_i$ the independent fractional deviation of rotor $i$. Only the backend uses $k_{f i}=k_0 r(1+\delta_i)$. The speed command uses the fixed nominal calibration.

$$
f_i=k_{f i}n_i^2,\qquad
n_{i,\mathrm{cmd}}=\sqrt{\frac{f_{i,\mathrm{cmd}}}{k_0}}.
$$

Here $n_i$ is in **rps (revolutions per second)**, not rpm and not the body angular velocity. The conversions are

$$
\mathrm{rpm}_i=60n_i,\qquad \omega_{r,i}=2\pi n_i\quad[\mathrm{rad/s}].
$$

If the rotor angular speed is used instead and $f_i=k_{\omega i}\omega_{r,i}^2$ is written, the coefficient must be changed to

$$
k_{\omega i}=\frac{k_{f i}}{(2\pi)^2}.
$$

A coefficient in rps² cannot be put directly into a formula in rad²/s²; that would give a scale error of $(2\pi)^2$. The rotor quantities $n_i,\omega_{r,i}$ and the attitude angular velocity $\Omega$ of the whole vehicle must also be kept apart.

The physical lower and upper limits convert to

$$
n_{i,\min}=\sqrt{\frac{f_{i,\min}}{k_{f i}}},\qquad
n_{i,\max}=\sqrt{\frac{f_{i,\max}}{k_{f i}}}.
$$

The command-side bounds use the same formulas with $k_0$. For an equal thrust request each motor receives the same speed command. The plant applies the physical bounds independently. A zero command stops the rotor.

## 14. Direct rotor commands

Each speed command is limited once it passes through the startup envelope. The rotor immediately produces $f_i=k_{f,i} n_i^2$ within this physics interval. The nominal coefficient used for command conversion may differ from the actual coefficient in a model-mismatch experiment.

## 15. Startup envelope and the force actually applied by each rotor

The delay phase uses the same ninth-degree function to build the rotor-speed startup envelope before limiting:

$$
\widetilde n_{i,\mathrm{cmd}}(t)=S((t-t_0)/T_d)\,n_{i,\mathrm{allocated}}(t).
$$

First apply nominal constraints using $k_0$, then apply the physical constraints using $k_{f i}$. Each limiting operation follows the same rule.

$$
n_{i,\mathrm{target}}=
\begin{cases}
0,&\widetilde n_{i,\mathrm{cmd}}=0,\\
\operatorname{clip}(\widetilde n_{i,\mathrm{cmd}},n_{i,\min},n_{i,\max}),
&\widetilde n_{i,\mathrm{cmd}}>0.
\end{cases}
$$

$S$ itself is smooth at the end points, but when there is a positive operating lower limit, the first positive target may land directly on $n_{\min}$; so **the limited rotor-speed target is not necessarily still strictly $C^4$**. The controller's anti-windup logic sees the nominal thrust and wrench after the launch envelope. The plant immediately applies the physically limited rotor speed.

The backend applies each $f_{i,\mathrm{actual}}a_i$ and its reaction torque at the local thrust origin of that rotor body, and PhysX passes them to the whole vehicle through the fixed joints. The motor output always acts at the rotor application points; it is not applied as a resultant control force on the body root link. The root body only receives the separately configured external disturbances, converted correctly into torque about the center of mass.

In the log,

$$
w_{\mathrm{motor}}=A f_{\mathrm{actual}},\qquad
w_{\mathrm{diagnostic}}=w_{\mathrm{motor}}+w_{\mathrm{external}}
$$

are diagnostic values summed about the center of mass of the whole vehicle and **are not submitted to the root body again as a whole**. Doing so would apply the force already submitted through the four rotors a second time. The true net force also includes terms solved by the physics engine such as gravity, contact and native damping, and should be told apart from the net force/torque derived from motion in the log.

The implementation behind this section is `isaac_drone/d_simulation/vehicle/parameters.py`, `isaac_drone/d_simulation/isaaclab/backend.py`, `isaac_drone/c_flight_control/l4_allocation/allocator.py` and the local `IsaacLab/source/isaaclab_contrib/isaaclab_contrib/actuators/thruster.py`. The simulation uses instantaneous motors.

## 16. Integrating the ninth-degree speed ramps

Use $r=V/L$ and $T_a=T_d=T_r$ from Section 6. In this section $T_d$ denotes deceleration, separate from the launch delay in Section 1.

Let the cruise progress rate be $r$ [1/s], the acceleration segment duration $T_a$ and the deceleration segment duration $T_d$. The rate transition still uses $S(u)$ from Section 2:

$$
\dot\sigma(t)=
\begin{cases}
r\,S(t/T_a), & 0\le t<T_a,\\
r, & T_a\le t<T_a+T_c,\\
r\,\bigl(1-S(t'/T_d)\bigr), & t'=t-T_a-T_c\in[0,T_d].
\end{cases}
$$

Let $I(u)=\int_0^uS=21u^6-60u^7+67.5u^8-35u^9+7u^{10}$, with $I(1)=\tfrac12$ and the symmetry $I(u)=u-\tfrac12+I(1-u)$. Then $\sigma=rT_aI(u)$ in the acceleration segment and $\sigma=1-rT_dI(1-u')$ in the deceleration segment, and total progress equal to 1 gives

$$
T_c=\frac1r-\frac{T_a+T_d}{2}\ \ge 0 .
$$

The derivatives are $\ddot\sigma=rS'(u)/T_a$, $\dddot\sigma=rS''(u)/T_a^2$ and $\sigma^{(4)}=rS'''(u)/T_a^3$ (with a minus sign in the deceleration segment). The first to fourth derivatives of $S$ are zero at the end points, so $\dot\sigma$ is $C^4$ and the position reference is $C^5$, and the joins with takeoff and hover still satisfy $C^4$. The geometric derivatives use the formulas of Section 5, with $s_k$ replaced by the derivatives of $\sigma$.

The implementation lives in `isaac_drone/c_flight_control/l1_trajectory/timing.py`. Heading and vehicle parameters can affect the feasibility result but never select a new speed. With tangent heading, the yaw rate is constant in the cruise interval. With fixed heading, the thrust direction rotates in the body frame and individual rotor loads can differ considerably. Compare the per-rotor margins for the chosen heading before running a speed sweep.
