# Quadcopter Dynamics and Position Control

This design uses four rotor speeds to control inertial position and yaw. The derivation starts with the rotor geometry, builds the rigid-body equations, and uses them to design the body-rate, attitude, altitude, and horizontal position loops. Numerical gains, limits, and responses refer to one worked example. Section 6.2 gives a reproducible simulation check and identifies the outstanding hardware decisions.

## 1. Overview

A quadcopter moves horizontally by tilting its thrust vector. A horizontal position error therefore produces a velocity reference, then a roll or pitch reference. The attitude loop requests body rates, and the rate loop distributes the required torque across the rotors. In parallel, the altitude loop sets the collective thrust required at the measured tilt. Each rotor receives the sum of the common collective command and its own differential torque command.

| Loop | Measures | Commands | Law | Nominal poles (rad/s, limits inactive) |
|---|---|---|---|---|
| Position | $x, y, \dot x, \dot y$ | $\theta_{\mathrm{ref}}, \phi_{\mathrm{ref}}$ | P on position → P on velocity | $-0.113,\ -4.79$ |
| Attitude | $\eta,\dot\eta$ | $\omega_{\mathrm{ref}}$ | PD on Euler angles, mapped through $J$ | $-15 \pm 5j$ |
| Body rate | $\omega$ | $\Delta\gamma$ (4 motors) | Feedback linearization + P | $-5$ |
| Altitude | $z, \dot z$ | $a_z$ | PD (full-state feedback) | $-0.5 \pm 0.5j$ |
| Thrust | $\phi, \theta, a_z$ | common $\gamma_h$ | Gravity cancellation with tilt compensation | algebraic |

The motor input used throughout is $\gamma_i = \omega_{m,i}^2$, the square of rotor speed. Working in $\gamma$ makes thrust and torque linear in the inputs.

---

## 2. Conventions

| Symbol | Meaning | Units |
|---|---|---|
| $\xi=[x,y,z]^T$ | Inertial position, with $z$ up | m |
| $\eta=[\phi,\theta,\psi]^T$ | Roll, pitch, yaw in the ZYX convention | rad |
| $\omega=[\omega_x,\omega_y,\omega_z]^T$ | Angular velocity expressed in the body frame | rad/s |
| $\gamma_i=\omega_{m,i}^2$ | Squared speed of rotor $i$ | (rad/s)² |
| $m$, $g$ | Vehicle mass and gravitational acceleration magnitude | kg, m/s² |
| $L$ | Distance from the centre of mass to a rotor | m |
| $k$, $b$ | Thrust and yaw reaction torque per squared rotor speed | N/(rad/s)², N·m/(rad/s)² |
| $I_{xx},I_{yy},I_{zz}$ | Principal moments of inertia about the body axes | kg·m² |

### 2.1 Frames and rotor layout

<img src="data:image/webp;base64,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" alt="Top view of the four numbered rotors and their spin directions, and side view of positive pitch tilting thrust toward positive x" width="900" style="display: block; width: 100%; max-width: 900px; height: auto;" />

*Figure 1. Viewed from above, rotors 1 and 3 spin clockwise and rotors 2 and 4 spin counter-clockwise. The side view shows why positive pitch produces positive $x$ acceleration when yaw is zero.*

**Inertial frame.** Fixed to the ground, $z$ up, gravity along $-z$.

**Body frame.** Fixed to the vehicle at its centre of mass. The arms lie along $x_B$ and $y_B$; the rotor axes point along $z_B$, so thrust is always along $+z_B$. The right-handed intrinsic ZYX sequence applies yaw about inertial $z$, pitch about the yaw-rotated $y$ axis, and roll about the final body $x_B$ axis. Body rates are components along the instantaneous body axes (§3.1).

**Rotors.** A "+" layout, numbered counter-clockwise when viewed from above:

| Rotor | Location | Spin (from above) | Speeding it up produces |
|---|---|---|---|
| 1 | $+y_B$ arm | clockwise | $+$ roll torque, $+$ yaw torque |
| 2 | $-x_B$ arm | counter-clockwise | $+$ pitch torque, $-$ yaw torque |
| 3 | $-y_B$ arm | clockwise | $-$ roll torque, $+$ yaw torque |
| 4 | $+x_B$ arm | counter-clockwise | $-$ pitch torque, $-$ yaw torque |

The locations are not stated in [1]; they follow from the torque equations in 3.2 and the right-hand rule. Roll torque is $Lk(\gamma_1 - \gamma_3)$ about $x_B$, so rotors 1 and 3 must be on the $y_B$ arm with rotor 1 on the positive side. Pitch torque is $Lk(\gamma_2 - \gamma_4)$ about $y_B$, which puts rotor 2 on the $-x_B$ side. A rotor's drag reaction on the airframe is opposite to its spin, so the clockwise rotors (1 and 3) give positive yaw torque.

**Sign of the motion.** At zero yaw, positive pitch lowers the $+x_B$ arm and tilts thrust toward $+x$, so the vehicle accelerates along $+x$. Positive roll raises the $+y_B$ arm and tilts thrust toward $-y$, so the vehicle accelerates along $-y$. These are the signs used in the position loop (4.4).

### 2.2 Airframe parameters and hover operating point

The mass, dimensions, and inertias below are estimates from an earlier airframe design. The numerical example independently specifies the hover command and the yaw-torque to thrust ratio. The absolute motor coefficients depend on the mass assumed for that example.

| Quantity | Value | Role in the model |
|---|---:|---|
| Earlier mass $m$ | 2 kg | Sets the thrust needed to hover and climb. |
| Earlier arm length $L$ | 0.1524 m (6 in) | Distance from the centre of mass to a rotor. Opposite rotor centres are 0.3048 m apart in the "+" layout. |
| Earlier propeller diameter | 0.127 m (5 in) | Used in the earlier rotor disk-area calculation. The current thrust law uses $k$ directly. |
| Earlier roll and pitch inertia $I_{xx}, I_{yy}$ | 0.0078125 kg·m² each | Calculated as $0.25m(0.125\,\mathrm{m})^2$. The 0.125 m dimension belongs to the inertia estimate; $L$ sets the torque arm. |
| Earlier yaw inertia $I_{zz}$ | 0.015625 kg·m² | Calculated as $0.50m(0.125\,\mathrm{m})^2$. |
| Gravity $g$ | 9.81 m/s² | Value implied by the horizontal-loop coefficients in §4.4. |
| Level-hover command $\gamma_0$ | 24,525 (rad/s)² per rotor | Reported in §4.6. This corresponds to 156.6 rad/s, about 1,495 rpm. |
| Current rotor coefficient relationships | $k/m=g/(4\gamma_0)=1.00\times10^{-4}$ and $b/k=10^{-3}$ m | Hover identifies thrust coefficient per unit mass. The yaw allocator uses the documented drag-torque to thrust ratio. |

If the current vehicle mass is 2 kg, the two relationships imply $k=2.00\times10^{-4}$ N/(rad/s)² and $b=2.00\times10^{-7}$ N·m/(rad/s)². An independent mass or thrust measurement would establish the absolute scale.

---

## 3. Dynamics

The model follows Gibiansky, *Quadcopter Dynamics, Simulation, and Control* [1]: Newton's law for translation in the inertial frame and Euler's equations for rotation in the body frame.

### 3.1 Kinematics

**Body rates and Euler-angle rates.** The angular velocity vector is not the derivative of the Euler angles. For ZYX angles:

$$
\omega = J(\eta)\,\dot\eta, \qquad
J = \begin{bmatrix} 1 & 0 & -\sin\theta \\ 0 & \cos\phi & \cos\theta\sin\phi \\ 0 & -\sin\phi & \cos\theta\cos\phi \end{bmatrix}
$$

The plant integrates $\dot\eta=J^{-1}\omega$. This Euler chart is singular wherever $\cos\theta=0$, including $\theta=\pm90^\circ$.

**Rotation matrix.** $R = R_z(\psi)R_y(\theta)R_x(\phi)$ takes body-frame vectors to the inertial frame. Thrust acts along body $z$, so only the third column is needed:

$$
R\,\hat z_B = \begin{bmatrix} \cos\psi\sin\theta\cos\phi + \sin\psi\sin\phi \\ \sin\psi\sin\theta\cos\phi - \cos\psi\sin\phi \\ \cos\theta\cos\phi \end{bmatrix}
$$

### 3.2 Rotor forces and torques

Momentum theory gives rotor thrust proportional to speed squared, and blade drag gives a reaction torque proportional to speed squared [1]:

$$
T_i = k\gamma_i, \qquad \tau_{drag,i} = b\gamma_i
$$

Total thrust, in the body frame:

$$
T_B = \begin{bmatrix} 0 \\ 0 \\ T \end{bmatrix}, \qquad T = k(\gamma_1 + \gamma_2 + \gamma_3 + \gamma_4)
$$

Body torques — differential thrust across each arm for roll and pitch, net drag torque for yaw:

$$
\tau_B = \begin{bmatrix} \tau_\phi \\ \tau_\theta \\ \tau_\psi \end{bmatrix}
= \begin{bmatrix} Lk(\gamma_1 - \gamma_3) \\ Lk(\gamma_2 - \gamma_4) \\ b(\gamma_1 - \gamma_2 + \gamma_3 - \gamma_4) \end{bmatrix}
$$

### 3.3 Translational equations of motion

Newton's second law in the inertial frame, with gravity and rotated thrust:

$$
m\ddot\xi = \begin{bmatrix} 0 \\ 0 \\ -mg \end{bmatrix} + R\,T_B
$$

Written out:

$$
\begin{aligned}
\ddot x &= \frac{T}{m}(\cos\psi\sin\theta\cos\phi + \sin\psi\sin\phi),\\
\ddot y &= \frac{T}{m}(\sin\psi\sin\theta\cos\phi - \cos\psi\sin\phi),\\
\ddot z &= \frac{T}{m}\cos\theta\cos\phi - g .
\end{aligned}
$$

The paper's linear drag term $-k_d\dot\xi$ is not in the model.

### 3.4 Rotational equations of motion

Euler's equation in the body frame:

$$
I\dot\omega + \omega \times (I\omega) = \tau_B
$$

With a diagonal inertia matrix, $\omega \times (I\omega) = [(I_{zz}-I_{yy})\omega_y\omega_z,\ (I_{xx}-I_{zz})\omega_x\omega_z,\ (I_{yy}-I_{xx})\omega_x\omega_y]^T$, so

$$
\dot\omega = \begin{bmatrix} \tau_\phi / I_{xx} \\ \tau_\theta / I_{yy} \\ \tau_\psi / I_{zz} \end{bmatrix}
+ \begin{bmatrix} \dfrac{I_{yy}-I_{zz}}{I_{xx}}\,\omega_y\omega_z \\[2mm] \dfrac{I_{zz}-I_{xx}}{I_{yy}}\,\omega_x\omega_z \\[2mm] \dfrac{I_{xx}-I_{yy}}{I_{zz}}\,\omega_x\omega_y \end{bmatrix}
$$

> **Sign note.** The final equation printed in [1] has a **minus** sign in front of the second bracket, which does not follow from Euler's equation two lines above it. The signs above follow from expanding $-I^{-1}(\omega\times I\omega)$.

### 3.5 Control-affine form

The rotational dynamics are affine in the motor inputs, which is what makes feedback linearization possible:

$$
\dot\omega = f(\omega) + B_p\gamma, \qquad
B_p = \begin{bmatrix} Lk/I_{xx} & 0 & -Lk/I_{xx} & 0 \\ 0 & Lk/I_{yy} & 0 & -Lk/I_{yy} \\ b/I_{zz} & -b/I_{zz} & b/I_{zz} & -b/I_{zz} \end{bmatrix}
$$

where $f(\omega)$ is the gyroscopic bracket from 3.4. Every row of $B_p$ sums to zero: adding the same amount to all four rotors produces no torque.

---

## 4. Control law

The rate loop cancels modeled rotational coupling. The attitude-loop analysis includes the finite rate response. Only the reduced horizontal-position model assumes perfect tilt tracking. Section 4.5 checks that approximation against the full linearized cascade.

### 4.1 Body-rate loop — feedback linearization

In the familiar linear model $\dot x=Ax+Bu$, the input matrix tells us how a command changes the state derivative. For the drone, we can ask **what must the four rotors do so that the three body rates obey a linear state equation?** In §4.1, $x$ denotes the rate-state vector and $u$ the differential rotor input. Elsewhere $x$ can denote the inertial position coordinate. The virtual input $v$ is angular acceleration.

**Pendulum example.** Consider $\ddot\theta=-a\sin\theta-b_p\dot\theta+c\tau$, where $\tau$ is applied torque, $c>0$ converts torque to angular acceleration, and $b_p$ is damping. At a fixed target $\theta_d$, the equilibrium torque is $\tau_0=(a/c)\sin\theta_d$. Choose

$$
\tau=\tau_0+\frac{a(\sin\theta-\sin\theta_d)+v}{c}.
$$

The equilibrium term supports the pendulum at the target, and the feedback term cancels the change in gravitational torque as it moves. With $x_1=\theta-\theta_d$ and $x_2=\dot\theta$, substitution gives $\dot x_1=x_2$, $\dot x_2=-b_p x_2+v$. In matrix form,

$$
\dot x =
\underbrace{\begin{bmatrix}0&1\\0&-b_p\end{bmatrix}}_{A}x+
\underbrace{\begin{bmatrix}0\\1\end{bmatrix}}_{B}v .
$$

The sine term was cancelled at the measured angle, so this step uses no small-angle approximation. The linear damping term stays in $A$. The drone calculation follows the same logic with three coupled body rates.

**1. Identify the state and physical input.** Take $x=\omega=[\omega_x,\omega_y,\omega_z]^T$ and $u=\Delta\gamma$, the four differential squared rotor speeds. The altitude loop adds the same collective command to all four rotors. Since $B_p\mathbf{1}=0$, that common command drops out of the rate equation in §3.5. The resulting plant is

$$
\dot x=f(x)+B_p u .
$$

Here $f(x)$ is the angular acceleration from gyroscopic coupling, and $B_p$ maps the four motor increments to three angular accelerations.

**2. Choose the rotor commands that produce the desired derivative.** Let $v$ be the requested angular acceleration. The motors must supply $B_p u=v-f(x)$. Since $B_p$ has three independent rows, its right pseudoinverse gives the minimum-norm solution.

$$
u=B_p^+\big(v-f(x)\big), \qquad B_p^+=B_p^T(B_pB_p^T)^{-1}.
$$

This has the general feedback-linearizing form $u=\alpha(x)+\beta(x)v$, with $\alpha(x)=-B_p^+f(x)$ and $\beta(x)=B_p^+$. The state transformation is the identity because the body rates are already the desired coordinates. Using $B_pB_p^+=I_3$ gives

$$
\dot x=f(x)+B_pB_p^+\big(v-f(x)\big)=v
     =\underbrace{0_{3\times3}}_{A}x+\underbrace{I_3}_{B}v .
$$

Thus the plant seen from $v$ is three independent integrators. $B_p$ describes rotor effectiveness in the physical plant. $B=I_3$ describes the effect of the virtual acceleration command after cancellation. The minimum-norm motor increments also sum to zero, leaving collective thrust available for altitude control.

**3. Set the poles with ordinary state feedback.** With $K=K_\omega I_3$, choose $v=K(\omega_{\mathrm{ref}}-x)$. Substitution gives the familiar closed-loop matrix.

$$
\dot x=(A-BK)x+BK\omega_{\mathrm{ref}}
      =-K_\omega x+K_\omega\omega_{\mathrm{ref}}.
$$

For a constant reference, $e=\omega_{\mathrm{ref}}-x$ satisfies $\dot e=-K_\omega e$. With $K_\omega=5$ s⁻¹, each body-rate error decays with a 0.2 s time constant. This result applies to the three-state rotational rate subsystem. The attitude kinematics and translational dynamics remain in the surrounding cascade.

**Where the linear model applies.** The controller uses the plant’s inertia coefficients to compute $f(\omega)$. With matching parameters and inactive limits, $\dot\omega=v$ holds throughout the modeled rate dynamics. If §4.6 clips $v-f(\omega)$ before allocation, the achieved acceleration becomes $f(\omega)+\operatorname{sat}(v-f(\omega))$, provided the rotors can deliver the allocation. If an individual rotor also clips, the actual rotor commands determine both acceleration and collective thrust.

### 4.2 Attitude loop — PD on Euler angles

**Goal:** drive the Euler angles to $\eta_{\mathrm{ref}} = [\phi_{\mathrm{ref}}, \theta_{\mathrm{ref}}, 0]^T$ by commanding body rates.

Choose a desired Euler-angle rate with a PD law, then convert it to body rates with the kinematic matrix from 3.1. The proportional term acts on the angle error $e_\eta = \eta_{\mathrm{ref}} - \eta$; the derivative term acts on the measured Euler-angle rate $\dot\eta = J^{-1}\omega$, which the plant already computes:

$$
\dot\eta_{\mathrm{des}} = K_p e_\eta - K_d \dot\eta, \qquad \omega_{\mathrm{ref}} = J(\eta)\,\dot\eta_{\mathrm{des}}, \qquad K_p = 50,\ K_d = 5
$$

For wrapped yaw measurements use $e_\psi=\operatorname{atan2}(\sin(\psi_{\mathrm{ref}}-\psi),\cos(\psi_{\mathrm{ref}}-\psi))$ to select the shortest signed yaw error. Derivative feedback uses the measured rate. An attitude-reference step produces a finite proportional jump with no derivative impulse. For a constant reference the two are identical, since $\dot e_\eta = -\dot\eta$.

Multiplying by $J$ expresses the requested Euler rates as body rates. If the rate loop tracks that command exactly and $J$ is invertible, then $\dot\eta=J^{-1}\omega_{\mathrm{ref}}=\dot\eta_{\mathrm{des}}$. The pole calculation below includes the finite response time of the rate loop near hover.

**Closed loop.** Near hover $J \approx I$ and $\dot\eta \approx \omega$. Combining with the rate loop, for a constant reference:

$$
\ddot\eta = K_\omega\big(K_p e_\eta - K_d\dot\eta - \dot\eta\big)
\quad\Rightarrow\quad
s^2 + K_\omega(1 + K_d)\,s + K_\omega K_p = s^2 + 30s + 250
$$

Poles at $-15 \pm 5j$ rad/s: natural frequency 15.8 rad/s, damping ratio 0.95.

### 4.3 Thrust and altitude loop

**Goal:** make vertical acceleration a direct command, then use it to track an altitude reference.

#### Thrust — feedback linearization of the vertical axis

From 3.3, $\ddot z = (T/m)\cos\theta\cos\phi - g$. Solving for the thrust that gives a chosen vertical acceleration $a_z$:

$$
T = \frac{m(g + a_z)}{\cos\theta\cos\phi}
$$

Split equally over four rotors and added to each motor command:

$$
\gamma_h = \frac{m(g + a_z)}{4k\cos\theta\cos\phi}, \qquad \gamma_i = \gamma_h + \Delta\gamma_i
$$

For feasible, unclipped rotor commands, $\sum\Delta\gamma_i=0$ (§4.1), so $T=4k\gamma_h$ and $\ddot z$ equals the limited acceleration command. This is feedback linearization of the vertical axis, with $a_z$ as its virtual input.

#### Altitude loop — PD on altitude

With $\cos\theta\cos\phi>0$ and the requested thrust available at the rotors, the vertical axis follows the limited acceleration command, $\ddot z=a_z$. Full-state feedback on $(z, \dot z)$, which for this plant is PD control with the derivative taken on the measurement:

$$
a_z = k_p(z_{\mathrm{ref}} - z) - k_d\dot z, \qquad k_p = 0.5\ \text{s}^{-2},\ k_d = 1\ \text{s}^{-1},\ z_{\mathrm{ref}} = 20\ \text{m}
$$

For a constant reference, substituting into $\ddot z = a_z$:

$$
\ddot z + k_d\dot z + k_pz = k_pz_{\mathrm{ref}}
\quad\Rightarrow\quad
\frac{Z(s)}{Z_{\mathrm{ref}}(s)} = \frac{k_p}{s^2 + k_ds + k_p}
$$

Matching to the standard form $s^2 + 2\zeta\omega_ns + \omega_n^2$:

$$
\omega_n = \sqrt{k_p} = 0.707\ \text{rad/s}, \qquad \zeta = \frac{k_d}{2\sqrt{k_p}} = 0.707
$$

Poles at $-0.5 \pm 0.5j$ rad/s. Unity DC gain, so there is no steady-state error in the ideal model. Because the derivative acts on $\dot z$ and not on the error, a step in $z_{\mathrm{ref}}$ produces a finite proportional jump in commanded acceleration and no derivative impulse.

Predicted and simulated response for the 10 m to 20 m step:

| Metric | Ideal prediction | Original simulation (reported) |
|---|---|---|
| Overshoot | $e^{-\pi\zeta/\sqrt{1-\zeta^2}} = 4.3\%$ | 4.3% (peak 20.43 m at 6.2 s) |
| 2% settling time | $\approx 4/(\zeta\omega_n) = 8$ s | 8.8 s |
| Peak commanded $a_z$ | $k_p\,\Delta z = 5$ m/s² | 4.9 m/s² (at the $a_z$ limit, 4.6) |

The reported climb follows the ideal second-order shape while the horizontal loop commands roll and pitch. The independent check in §6.2 quantifies the response with all documented command limits active in the model.

#### Choosing $k_p$ and $k_d$

The two gains map one-to-one onto speed and damping, so choose those and compute the gains:

$$
k_p = \omega_n^2, \qquad k_d = 2\zeta\omega_n
$$

**Damping ratio.** At a fixed natural frequency, $\zeta=0.707$ gives about 4.3% step overshoot. Critical damping ($\zeta=1$) gives the fastest monotonic response in this second-order family. Anything in between is a reasonable choice, and below about 0.6 the response rings.

**Natural frequency.** The gains set the near-hover response while the commands remain within the limits in §4.6. For larger manoeuvres, the acceleration and rotor limits bound the achievable response. Motor dynamics and velocity-estimate noise also matter when selecting gains for an airframe.

- *Thrust authority.* From rest, a step of size $\Delta z$ commands $a_z = k_p\,\Delta z$ at the first instant. At level attitude, the ideal rotor range $0\le T\le T_{\mathrm{max}}$ gives $-g\le a_z\le T_{\mathrm{max}}/m-g$. Tilt and differential torque reduce available upward acceleration. So $k_p \lesssim a_{\mathrm{max}}/\Delta z_{\mathrm{max}}$, unless $a_z$ is saturated or the reference is rate-limited, in which case the gains only set small-signal behaviour.
- *Actuator bandwidth.* Motors take time to change speed. A thrust bandwidth five to ten times the altitude natural frequency is a preliminary tuning heuristic. Evaluate the chosen gains with measured actuator and estimator dynamics.
- *Sensor noise.* $k_d$ multiplies the vertical-velocity estimate, so its noise appears directly in the thrust command.

**LQR view.** Minimising $\int (q\,e_z^2 + a_z^2)\,dt$ for a double integrator gives $k_p = \sqrt{q}$ and $k_d = \sqrt{2k_p}$, which is $\zeta = 0.707$ for every $q$. The current gains satisfy $k_d = \sqrt{2k_p}$ exactly, so they are the LQR solution for $q = 0.25$. The weight $q$ only moves $\omega_n$; adding a velocity weight $q_v$ raises damping, $k_d = \sqrt{q_v + 2k_p}$.

The table uses the ideal, unsaturated step response. Settling time is the last crossing of the ±2% band, measured relative to step amplitude. Gains shown are rounded from the specified $\omega_n$ and $\zeta$.

| Design | $\omega_n$ (rad/s), $\zeta$ | $(k_p,k_d)$ | Overshoot | 2% settling | Initial $a_z$, 10 m step |
|---|---|---|---:|---:|---:|
| Current | 0.707, 0.707 | (0.5, 1.0) | 4.3% | 8.43 s | 5 m/s² |
| Critically damped | 0.707, 1.0 | (0.5, 1.41) | 0% | 8.25 s | 5 m/s² |
| Faster | 1.0, 0.707 | (1.0, 1.41) | 4.3% | 5.96 s | 10 m/s² |
| Gentler | 0.5, 0.707 | (0.25, 0.71) | 4.3% | 11.93 s | 2.5 m/s² |

**Integral action.** The PD loop tracks a constant height exactly in the nominal, disturbance-free model. A sustained vertical force bias generally shifts the equilibrium. If real thrust is $(1+\varepsilon)$ times the commanded value, the steady offset is $z-z_{\mathrm{ref}}=\varepsilon g/((1+\varepsilon)k_p)$. A 5% excess in thrust puts the vehicle about 0.93 m above the target at $k_p=0.5$. An optional bias-rejection extension adds an integral term, $a_z = k_p e_z + k_i\!\int e_z\,dt - k_d\dot z$, with characteristic polynomial $s^3 + k_ds^2 + k_ps+k_i$. For this ideal unsaturated third-order loop with positive $k_p,k_d$, stability requires $0<k_i<k_dk_p$. Integral action also requires a windup policy at acceleration and rotor limits.

### 4.4 Position loop — P on position, P on velocity

**Goal:** move to $(x_{\mathrm{ref}}, y_{\mathrm{ref}})$ by commanding tilt.

Substituting the tilt-compensated thrust for zero vertical acceleration ($a_z=0$) into 3.3 with $\psi = 0$ gives the exact relation between tilt and horizontal acceleration:

$$
\ddot x = g\tan\theta, \qquad \ddot y = -\frac{g\tan\phi}{\cos\theta}
$$

For small angles:

$$
\ddot x \approx g\,\theta, \qquad \ddot y \approx -g\,\phi
$$

Pitch accelerates the vehicle along $+x$; roll accelerates it along $-y$. Each axis is a double integrator driven by an angle. The controller is two nested P loops per axis — position error sets a velocity reference, velocity error sets the angle:

$$
\theta_{\mathrm{ref}} = K_v\big(K_x(x_{\mathrm{ref}} - x) - \dot x\big), \qquad
\phi_{\mathrm{ref}} = -K_v\big(K_y(y_{\mathrm{ref}} - y) - \dot y\big)
$$

with $K_x = K_y = 0.11\ \text{s}^{-1}$ and $K_v = 0.5$ rad/(m/s). The minus sign on $\phi_{\mathrm{ref}}$ comes from the sign of $\ddot y \approx -g\phi$. Yaw is held at $\psi_{\mathrm{ref}} = 0$, which is what keeps the $x$/pitch and $y$/roll pairing valid.

**Closed loop.** Treating the attitude loop as perfect ($\theta = \theta_{\mathrm{ref}}$):

$$
\ddot x = gK_v\big(K_x(x_{\mathrm{ref}} - x) - \dot x\big)
\quad\Rightarrow\quad
s^2 + gK_v\,s + gK_vK_x = s^2 + 4.905s + 0.540
$$

Poles at $-0.113$ and $-4.79$ rad/s. The slow pole dominates: the response is essentially first-order with an 8.9 s time constant and no overshoot.

Both angle references are saturated at $\pm0.4$ rad (§4.6). In the worked manoeuvre the pitch reference stays at its positive limit for about one second. Horizontal acceleration still varies as the attitude and collective thrust change. Peak horizontal speed is about 5.7 m/s. Section 6.2 gives explicit definitions for the timing comparisons.

**Coupling from the altitude loop.** When $a_z \ne 0$ the thrust is scaled by $(g + a_z)/g$, so the horizontal relation becomes $\ddot x = (g + a_z)\tan\theta$. The position-loop gain therefore rises during a climb (by up to 1.5× at the start of the 10 m step) and falls during a descent. The effect on the response here is small because the slow pole is set mostly by $K_x$. Scaling the small-angle commands by $g/(g+a_z)$ compensates this gain change to first order when sufficient thrust is available.

### 4.5 Time-scale separation check

| Subsystem | Near-hover quantity | Value |
|---|---|---:|
| Rate | Standalone pole magnitude and −3 dB bandwidth | 5 rad/s |
| Attitude | Natural frequency | 15.81 rad/s |
| Attitude | Reference-to-angle −3 dB bandwidth | 10.96 rad/s |
| Horizontal position | Reduced-model pole magnitudes | 0.113 and 4.79 s⁻¹ |
| Altitude | Natural frequency | 0.707 rad/s |

The attitude reference bandwidth exceeds the standalone rate-loop bandwidth. The joint analysis in §4.2 includes this interaction. The altitude loop acts directly on collective thrust.

With the derivative on the measured angle (§4.2), the near-hover tilt response is $\Theta/\Theta_{\mathrm{ref}}=250/(s^2+30s+250)$. Closing the horizontal position loop around that response gives $s^2(s^2+30s+250)+250gK_v(s+K_x)=0$. The poles are $-0.1125$, $-20.80$, and $-4.54\pm6.08j$ rad/s. The reduced position model therefore predicts the dominant settling rate well. Its single fast pole omits the oscillatory mode in the full cascade. This calculation assumes level hover and inactive limits.

### 4.6 Command limits

The example bounds commands at four points in the cascade. These numerical limits illustrate the design and would require calibration for a particular airframe.

| Limit | Value | Purpose |
| --- | --- | --- |
| Pitch and roll reference | $\pm 0.4$ rad | At zero yaw and $a_z=0$, a pure pitch or roll of 0.4 rad gives $g\tan(0.4)=4.15$ m/s² horizontally. The two reference limits apply independently. |
| Vertical acceleration $a_z$ | $-0.3g$ to $+0.5g$ | Bounds the requested vertical acceleration to −2.94 through +4.905 m/s². Available rotor margin also depends on tilt and torque demand. |
| Angular acceleration $v - f(\omega)$ | $\pm 40$ rad/s² roll and pitch, $\pm 0.25$ rad/s² yaw | Keeps the attitude loop's share of the rotor command bounded |
| Rotor command $\gamma_i$ | $0$ to $\gamma_{\mathrm{max}} = 2mg/(4k)$ | Physical clamp: no negative $\omega^2$, thrust-to-weight of 2 |

**Why the angular-acceleration limit is needed.** For an isolated axis let $\alpha_x,\alpha_y,\alpha_z$ denote the limited components of $v-f(\omega)$. The magnitudes of the differential increments on the affected motors are

$$
\begin{aligned}
d_{\mathrm{roll}} &= I_{xx}|\alpha_x|/(2Lk),\\
d_{\mathrm{pitch}} &= I_{yy}|\alpha_y|/(2Lk),\\
d_{\mathrm{yaw}} &= I_{zz}|\alpha_z|/(4b).
\end{aligned}
$$

The opposing signs and rotor order follow §3.2. Combined commands add algebraically before each rotor limit.

Yaw relies on rotor drag torque, and $b/k = 10^{-3}$ m, so yaw is about 150 times more expensive per rad/s² than roll or pitch. With the rotor clamp alone, a modest yaw-rate error drives the rotors to their stops in an alternating pattern, which removes roll, pitch and thrust authority at the same time; in simulation the vehicle tumbles within two seconds. Limiting the commanded acceleration ahead of the allocation gives each axis a fixed budget instead: about $\pm 5100$ per rotor for roll or pitch and $\pm 4900$ for yaw, against a hover value of 24 525.

**Reading the limits with the gains.** From rest, the pitch command first reaches its 0.4 rad limit at a position error of $0.4/(K_vK_x)=7.27$ m. The equivalent velocity-error threshold is $0.4/K_v=0.80$ m/s. A 50 m step requests 5.5 m/s, corresponding to 2.75 rad before limiting and 0.4 rad after. The angle limit bounds the command independently on each axis. If both angles track 0.4 rad, the total tilt from vertical is $\arccos(\cos^2 0.4)\approx32^\circ$. There is no separate horizontal speed limit in this cascade.

**Command order for implementation.** Let $\boldsymbol 1$ be the four-vector of ones. With the individual angle references already limited, the attitude and rate loops produce $v$. The altitude PD law produces $a_{z,\mathrm{raw}}$. Inside the valid tilt envelope (§6.1), apply the remaining limits in this order, using the measured $\phi,\theta$:

$$
\begin{aligned}
a_z &= \operatorname{clip}(a_{z,\mathrm{raw}},-0.3g,0.5g),\\
\alpha &= \operatorname{clip}_{\mathrm{axis}}\bigl(v-f(\omega)\bigr),\\
\gamma_h &= m(g+a_z)/(4k\cos\theta\cos\phi),\\
\gamma_{\mathrm{raw}} &= \gamma_h\boldsymbol 1+B_p^+\alpha,\\
\gamma_{\mathrm{cmd}} &= \operatorname{clip}(\gamma_{\mathrm{raw}},0,\gamma_{\mathrm{max}}).
\end{aligned}
$$

The angular limit uses the three axis bounds above. The final clip acts independently on the four components. Use $\gamma_{\mathrm{cmd}}$ in the ideal plant force and torque equations. On hardware, reconstructing thrust from this signal predicts achievable thrust under the calibrated model. Actual rotor response also depends on motor dynamics.

The 10 m climb from rest requests $k_p\Delta z=5.0$ m/s², just above the $+0.5g$ limit. While that limit is active, increasing $k_p$ cannot increase the initial vertical acceleration. The rotor ceiling is $2\gamma_0=49{,}050$ per rotor; an individual rotor can reach that ceiling even when collective thrust is below its maximum.

**Result.** For the standard manoeuvre (50 m in $x$, 20 m in $y$, 10 m climb) the rotor commands stay between 17 800 and 46 800, so the rotor clamp is never reached. Peak absolute roll is about 0.41 rad. Peak total thrust-vector tilt is about 0.55 rad ($31.6^\circ$), and peak absolute yaw is about 0.062 rad (§6.2).

### 4.7 Controller tuning parameters

| Loop | Gain in the current design | Interpretation |
|---|---:|---|
| Horizontal position | $K_x=K_y=0.11$ s⁻¹ | Each metre of position error requests 0.11 m/s on that axis. These gains largely set the approach time near the target. |
| Horizontal velocity | $K_v=0.5$ rad/(m/s) | Sets tilt per unit velocity error. A 0.2 m/s error requests 0.10 rad. Increasing this gain reaches the angle limit at a smaller velocity error. |
| Attitude | $K_p=50$ s⁻¹, $K_d=5$ (dimensionless) | With zero measured rate, a 0.01 rad angle error requests 0.50 rad/s in Euler coordinates. The derivative gain damps measured Euler rate. |
| Body rate | $K_\omega=5$ s⁻¹ | A 1 rad/s rate error requests 5 rad/s² before coupling compensation and limiting. The ideal unsaturated time constant is 0.20 s. |
| Altitude | $k_p=0.5$ s⁻², $k_d=1.0$ s⁻¹ | A 1 m height error from rest requests 0.5 m/s² upward. Each 1 m/s of upward velocity reduces that request by 1 m/s². |

For a near-hover tuning check, a 1 m horizontal step from rest initially requests $K_vK_x=0.055$ rad (3.15°), well inside the angle limit. For the larger move in §4.6, compare the raw and limited angle references, the requested and limited angular acceleration, and the four rotor commands. These signals show which limit governs each part of the response.

---

## 5. Interpreting the linear models

The same state-space notation describes three different parts of the design. Which input produces the linear dynamics depends on the physics of each axis.

| Subsystem | State and input | Linear dynamics and conditions |
|---|---|---|
| Body rates (§4.1) | $x=\omega$, $v$ is desired angular acceleration | $\dot x=0x+I_3v$ after cancellation of gyroscopic coupling, with matching parameters and feasible rotor commands. |
| Altitude (§4.3) | $x=[z,\dot z]^T$, $u=a_z$ | $\dot x=Ax+Bu$ with the double-integrator matrices below. The thrust law compensates gravity and measured tilt while the required thrust is available. |
| Horizontal position (§4.4) | $x=[p,\dot p]^T$ for $p=x_{\mathrm{inertial}}$ or $y_{\mathrm{inertial}}$, $u$ is horizontal acceleration | The same double integrator describes each axis. For level hover, zero yaw, and small tilts, $u_x\approx g\theta$ and $u_y\approx-g\phi$. Using commanded tilt in place of measured tilt also assumes fast attitude tracking. |

For one translational axis, $A=\begin{bmatrix}0&1\\0&0\end{bmatrix}$ and $B=\begin{bmatrix}0\\1\end{bmatrix}$. The first row expresses the position–velocity kinematics. The second says that acceleration changes velocity. For altitude, the gains in §4.3 select the poles directly. For horizontal motion, the thrust geometry and the attitude response determine how closely the vehicle delivers that acceleration.

## 6. Scope and limits of the design

The rigid-body equations allow finite roll and pitch. The simple horizontal position law and its pole estimates use a near-hover approximation with zero yaw. At a different heading, the desired inertial acceleration must be resolved along the yaw-rotated axes before commanding pitch and roll.

Exact cancellation assumes known motor coefficients and inertias, negligible actuator lag, and sufficient thrust and torque. An error in collective thrust can leave a steady altitude offset (§4.3). At large combined roll, pitch, and yaw commands, independent rotor clipping changes the delivered thrust and torque together. The example's small $b/k$ gives yaw the least angular acceleration authority (§4.6).

The original step responses are reported simulation results. Section 6.2 gives an independent calculation using the example gains and limits. They illustrate the transition from limited initial acceleration to near-hover settling.

### 6.1 Implementation notes for a flight controller

#### State estimates and coordinate conventions

**Define the controller interface.** The simulation feeds plant states directly into the loops. A portable controller takes position and yaw references, timestamped estimates of inertial position and velocity, attitude, and body angular rate. Its outputs are the four requested squared rotor speeds and their saturation status. Keep the estimator, controller, actuator driver, and simulated plant as distinct interfaces so the same controller can run against simulated or recorded measurements.

Body rate comes from a bias-corrected gyro expressed in body axes. Attitude comes from the attitude estimator. The navigation estimator supplies position and velocity using the available sensors. For example, GNSS can supply position and velocity, range-aided optical flow can constrain horizontal velocity, and a barometer can constrain altitude. The reported simulation uses ideal state feedback. Estimator delay, filtering, bias, and noise should be included when evaluating the hardware response.

**Use the gyro directly for attitude damping.** An early simulation differentiated angle error numerically, making the step transient solver-dependent. For the current scalar $K_d=5$, the measured-rate term in §4.2 simplifies exactly wherever the Euler map is invertible:

$$
\omega_{\mathrm{ref}}=J(\eta)\bigl(K_p e_\eta-K_d J^{-1}(\eta)\omega\bigr)
            =J(\eta)K_p e_\eta-K_d\omega .
$$

This removes an inverse from the **controller**. Euler-angle propagation still requires the correct kinematics (§3.1). With unequal Euler-axis derivative gains collected in a matrix $D$, the body-frame damping term is $-JDJ^{-1}\omega$ in general. The original diagnostic labelled “Inertial Angles” integrated body rates component by component. It gives incorrect Euler angles in combined-axis motion.

**Check the full rotation matrix.** The original simulation had an error in the second column of its body-to-inertial matrix $R$. A thrust-only test could still pass because $R[0,0,T]^T$ uses only the third column. Test all three body basis vectors at a known attitude. For example, at roll $+90^\circ$ with zero pitch and yaw, $R\hat x_B=\hat x$, $R\hat y_B=\hat z$, and $R\hat z_B=-\hat y$. Also check $R^TR=I$ and $\det R=+1$. These checks matter when the same rotation is used for sensor vectors or body-frame drag.

**Match axes, rotor geometry, and heading.** The $z$-up convention and “+” airframe in Figure 1 are valid choices. On a different platform, establish the inertial and body axis conventions, motor order, rotor positions, and spin directions. Derive each allocation column from its rotor's thrust, moment arm, and yaw reaction sign. A different arm layout can change the roll and pitch moment magnitudes as well as their signs.

The direct $x$/pitch and $y$/roll pairing in §4.4 assumes zero yaw. For a general measured heading $\psi$, let $a_x,a_y$ be the desired inertial horizontal accelerations. Rotate them into heading-aligned axes. Near level hover with $a_z=0$ the tilt commands are

$$
\theta_{\mathrm{ref}}\approx\frac{\cos\psi\,a_x+\sin\psi\,a_y}{g},\qquad
\phi_{\mathrm{ref}}\approx\frac{\sin\psi\,a_x-\cos\psi\,a_y}{g}.
$$

At $\psi=+90^\circ$, a positive inertial $x$ acceleration requires positive roll. This is a useful sign check when changing frames.

#### Actuator commands, calibration, and limits

**Map the rotor command to the actuator.** The model outputs $\gamma_i=\omega_{m,i}^2$. A speed-controlled drive can accept a speed target $\sqrt{\gamma_i}$ after unit conversion. A throttle-controlled ESC needs a calibrated relation between its command and rotor speed or thrust for the installed motor and propeller. Characterise the effect of supply voltage if it changes that relation. The coefficient relationships in §2.2 describe the worked example. Absolute $k$ and $b$ still require airframe-specific calibration.

| Computation | Parameter dependence | Effect of mismatch |
|---|---|---|
| Collective command $\gamma_h$ (§4.3) | $m(g+a_z)/(4k\cos\theta\cos\phi)$ | An error in $m/k$ changes collective thrust. Level hover with a measured rotor speed identifies that ratio. |
| Differential allocation $B_p^+$ (§3.5) | $Lk/I_{xx}$, $Lk/I_{yy}$, $b/I_{zz}$, rotor geometry and signs | The achieved angular acceleration differs from the request. The level-hover test alone cannot identify yaw effectiveness. |
| Coupling cancellation $f(\omega)$ (§3.4) | Inertia differences divided by the principal inertias | Residual coupling appears during combined-axis rotation, even when a single-axis test tracks well. |

**Guard the measured tilt before dividing.** The $\pm0.4$ rad limits act on angle references. If both measured angles stay within that range, the vertical thrust fraction $c=\cos\theta\cos\phi$ is at least $\cos^2(0.4)\approx0.848$. A disturbance or initial attitude can take $c$ outside that range. For positive requested vertical force, check feasibility before dividing: $m(g+a_z)\le T_{\mathrm{available}}c$, with $c>0$ and sufficient per-rotor torque margin. Bound the collective request and define the controller's response when the condition fails. At $c\le0$, increasing positive thrust cannot produce the requested upward component.

**Check what the rotors actually delivered.** In the original unlimited 50 m horizontal step, the pitch command reached 2.75 rad and some squared rotor speeds became negative. A signed square-root display could still produce a plotted speed for those values. Keep the raw $\gamma_i$ available for diagnosis, apply the limits in §4.6, and reconstruct thrust and torque from the final four commands using §3.2. With limits inactive, verify $\sum_i\Delta\gamma_i=0$ and $\dot\omega-v=0$ to numerical tolerance. With clipping active, the difference between requested and delivered thrust or torque shows which part of the response the actuators could supply.

#### Tracking, timing, and operating modes

**Separate disturbance rejection from nominal tracking.** The active cascade uses P and PD feedback. Its ideal step responses can reach zero steady-state error. A sustained unmodelled force or torque can require a persistent error to generate the balancing command. For example, with constant horizontal disturbance acceleration $d_x$, the near-hover equilibrium at zero velocity gives $x-x_{\mathrm{ref}}=d_x/(gK_vK_x)$ under the assumptions of §4.4. Thrust-scale error similarly produces the altitude offset derived in §4.3. If adding integral action, choose the loop corresponding to the observed bias and account for its command limits with anti-windup.

**Recheck the cascade at the implemented sample periods.** The derivation uses continuous time. Specify update periods for the rate, attitude, and position loops, then include sample-and-hold, estimator latency, and motor response in the closed-loop check. The attitude value $15.8$ rad/s in §4.5 is its natural frequency. From the actual transfer function $250/(s^2+30s+250)$, the attitude reference-to-angle $-3$ dB bandwidth is about **11 rad/s**. The standalone rate loop has a **5 rad/s** bandwidth. The ideal design therefore lacks the usual fast-inner-rate separation. Its poles establish stability for the stated continuous model. How much actuator lag or sampling delay it tolerates remains to be tested.

**Identify the operating mode and reference being tested.** The documented airborne position test starts at $(100,100,10)$ m and commands $(150,120,20)$ m with zero yaw. The original levelling-only PD comparison ignores position and the altitude target. Log the active reference, active controller, and estimated state together. The reported step exercises command saturation; it does not establish a shaped reference trajectory. Arming, ground contact, takeoff, and landing require separate logic outside this airborne tracking law.

### 6.2 Numerical cross-check and hardware handoff

An independent continuous-time integration used the §3 equations, the 2 kg example and corresponding coefficients in §2.2, the gains in §4, and the step in §6.1. Initial velocity, attitude, and body rate were zero. It applied angle and vertical-acceleration limits, limited $v-f(\omega)$ per axis, added collective thrust after differential allocation, and clipped individual rotors last. Halving the integrator's maximum step from 50 ms to 25 ms left the displayed results unchanged. These solver settings describe the numerical check only. They do not specify a controller update rate.

| Quantity | Original simulation (reported) | Independent calculation |
|---|---:|---:|
| Minimum / maximum rotor command, (rad/s)² | 17,800 / 46,800 | 17,801 / 46,797 |
| Peak altitude | 20.43 m | 20.432 m |
| Peak horizontal speed | about 5.7 m/s | 5.686 m/s |
| Peak absolute roll / total tilt from vertical | 0.41 rad reported as “tilt” | 0.415 / 0.552 rad |
| Altitude settling, 2% of 10 m step | 8.8 s | 8.44 s |
| Time to 63% of horizontal step | 10.3 s, axis unspecified | 9.46 s for $x=131.5$ m |
| Time within 1 m of target | 37 s, distance metric unspecified | 35.39 s in $x$, 36.00 s in planar distance |

Timing in the independent calculation starts when the reference changes. The original run logs and active configuration were unavailable for this comparison. Use the explicitly defined metrics for regression tests and retain the original timing figures as historical observations.

**Before a hardware port.** The equations and example above define a continuous-time simulation baseline. Hardware acceptance still requires measured airframe and actuator parameters, a motor/axis mapping, estimator timing and validity criteria, selected loop periods and delay margins, and specified behaviour for stale estimates, infeasible thrust, rotor saturation, and flight-mode transitions. Those choices determine the operating envelope in which the design can be evaluated.

## 7. References

1. A. Gibiansky, *Quadcopter Dynamics, Simulation, and Control*. Rigid-body dynamics and rotor force and torque relationships.
2. P. Wang et al., “Dynamics Modelling and Linear Control of Quadcopter,” 2016. Newton–Euler dynamics and cascaded attitude and rate control.
3. Y. Zamoum et al., “Control of the Lateral and Longitudinal Dynamics of UAV Quadcopter,” 2022. PD and backstepping approaches to quadcopter control.
4. *Feedback Linearization*, handwritten project notes, pp. 1–2. State feedback transformation and the pendulum example adapted in §4.1.
