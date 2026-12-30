# GY-521 IMU Orientation Estimation
## Quaternion complementary filter — theory, historical implementation, and bench notes

**Purpose:** Recover the 2025 IMU orientation experiment as a standalone engineering reference: how gyroscope and accelerometer measurements complement one another, how the quaternion filter was implemented, and how to interpret the original settings. This is documentation, not a newly validated implementation.

**Sources:** Stanford EE 267 lecture notes, the July 2025 ChatGPT discussion, the saved August 2025 Python script, and the December 29, 2026 photo of the actual GY-521 breakout. References are listed at the end.

## 1. Why fuse the two sensors?

An IMU measures angular velocity with a gyroscope and specific force with an accelerometer. Each has a different failure mode.

- The gyro responds quickly to rotation. Integrating angular velocity provides a smooth estimate of changes in orientation, but even a small rate bias accumulates into angular drift.
- The accelerometer provides an absolute *tilt* reference when it is stationary or moving without appreciable linear acceleration. It responds to specific force, so translational acceleration and vibration contaminate this reference.
- Rotation about the vertical axis does not change the direction of gravity. Consequently, an accelerometer cannot supply absolute yaw. A six-axis IMU can track relative yaw from gyros, but yaw drifts without an independent reference.

The complementary filter combines fast gyroscope information with slower gravity-based information. It is not a Kalman filter: its blending parameter is selected by the designer rather than computed from the covariance of a stochastic model.

## 2. Complementary filtering in one dimension

Let $\hat{\theta}_{k-1}$ be the previous fused angle, $\omega_k$ the bias-corrected angular rate in rad/s, $T_k$ the elapsed time in seconds, and $\theta_{\mathrm{acc},k}$ the accelerometer-derived angle.

The familiar first-order discrete filter is

$$
\hat{\theta}_k
= \alpha \left(\hat{\theta}_{k-1}+\omega_k T_k\right)
+(1-\alpha)\theta_{\mathrm{acc},k}.
$$

The first term predicts angle by integrating the rate; the second pulls that prediction toward the gravity-derived tilt. For a constant sampling interval, the corresponding discrete pole is $\alpha$.

For intuition, consider a first-order continuous-time filter with time constant $\tau$:

$$
\dot{\hat{\theta}} = \omega + \frac{\theta_{\mathrm{acc}}-\hat{\theta}}{\tau}.
$$

Writing $\theta_g$ for the integrated gyro angle, the two continuous-time transfer functions are

$$
H_{\mathrm{gyro}}(s)=\frac{\tau s}{1+\tau s},
\qquad
H_{\mathrm{acc}}(s)=\frac{1}{1+\tau s},
\qquad
H_{\mathrm{gyro}}+H_{\mathrm{acc}}=1.
$$

This is why separate raw-signal high-pass and low-pass filters are not mandatory: the blend already gives complementary frequency responses on the two *angle estimates*. Additional raw-measurement filtering is a different design choice.

The introductory 2D derivation is in Stanford EE 267 §3.3, Eq. 9. The important limitation is that independent scalar angle integrators do not generally capture rotations in 3D, since body-axis angular rates are not in general Euler-angle rates.

## 3. Coordinate conventions and quaternions

The Stanford notes use a VR coordinate convention with world up along $+Y$. The custom experiment instead used a Z-up world. In the July chat the device axes were described as:

| Axis | Meaning in this experiment |
|---|---|
| $+X$ | Right; pitch axis |
| $+Y$ | Forward; roll axis |
| $+Z$ | Up; yaw axis |

The explicit frame convention is more important than the names roll, pitch and yaw. Avoid applying a conventional aerospace Euler-angle conversion indiscriminately to these axes.

A unit quaternion is written scalar first:

$$
q = (q_w,q_x,q_y,q_z), \qquad \|q\|=1.
$$

In the original discussion and saved script, $q$ represents a body-to-world rotation. A three-vector $\mathbf{v}$ is represented as the pure quaternion $(0,\mathbf{v})$. Its coordinates in the rotated frame follow from the Hamilton product

$$
(0,\mathbf{v}_w)=q\otimes(0,\mathbf{v}_b)\otimes q^*.
$$

Here $q^*=(q_w,-q_x,-q_y,-q_z)$ is the conjugate; for a unit quaternion it also equals the inverse.

The quaternion is not equivalent to a list of Euler angles. Quaternion multiplication represents composition of rotations, which is order dependent; maintaining unit norm is essential for interpreting it as a physical rotation. The quaternion representation avoids the Euler-angle singularity in the orientation state, although converting the state to Euler angles can still expose an output singularity.

The Stanford notes introduce gyro prediction and gravity correction in §5; the old July discussion explored those operations and the meaning of the blend. The saved script's helper names are `q_mul`, `q_norm`, `q_conj`, `CFQuat.update` and `rp_from_quat`. Those helpers are the historical implementation of the quaternion operations and tilt readout, not a separate sensor-fusion method.

### 3.1 Hamilton multiplication, conjugation, and normalization

For two scalar-first quaternions $p=(p_w,p_x,p_y,p_z)$ and $q=(q_w,q_x,q_y,q_z)$, define the Hamilton product:

$$
p\otimes q=
\begin{bmatrix}
p_wq_w-p_xq_x-p_yq_y-p_zq_z\\
p_wq_x+p_xq_w+p_yq_z-p_zq_y\\
p_wq_y-p_xq_z+p_yq_w+p_zq_x\\
p_wq_z+p_xq_y-p_yq_x+p_zq_w
\end{bmatrix}.
$$

Equivalently, with vector parts $\mathbf p$ and $\mathbf q$,

$$
p\otimes q=
\left(p_wq_w-\mathbf p\cdot\mathbf q,\ 
p_w\mathbf q+q_w\mathbf p+\mathbf p\times\mathbf q\right).
$$

These are the operations implemented by `q_mul`. The other two helpers are

$$
q^*=(q_w,-q_x,-q_y,-q_z),
\qquad
N(q)=\frac{q}{\sqrt{q_w^2+q_x^2+q_y^2+q_z^2}}.
$$

For nonzero $q$, $q^{-1}=q^*/\|q\|^2$; for unit $q$, the inverse is exactly $q^*$. The original `q_norm` returns the identity quaternion if its input has zero norm. Normalization constrains numerical roundoff rather than supplying an independent orientation measurement.

### 3.2 Rotation matrix from a unit quaternion

Expanding $q\otimes(0,\mathbf v_b)\otimes q^*$ yields $\mathbf v_w=R_{wb}(q)\mathbf v_b$ where

$$
R_{wb}(q)=
\begin{bmatrix}
1-2(q_y^2+q_z^2) & 2(q_xq_y-q_wq_z) & 2(q_xq_z+q_wq_y)\\
2(q_xq_y+q_wq_z) & 1-2(q_x^2+q_z^2) & 2(q_yq_z-q_wq_x)\\
2(q_xq_z-q_wq_y) & 2(q_yq_z+q_wq_x) & 1-2(q_x^2+q_y^2)
\end{bmatrix}.
$$

The inverse rotation is $R_{bw}=R_{wb}^{T}$, equivalent to conjugation of the unit quaternion. The matrix is included here because it makes the Euler-angle readout derivation transparent.

## 4. Quaternion complementary-filter concept

The quaternion filter is the three-dimensional analogue of the scalar filter in §2. In broad terms:

1. Use the measured gyro to propagate the previous fused orientation over the sample interval.
2. Compare the acceleration-derived direction with the known vertical direction. The disagreement represents a tilt correction, not an absolute heading correction.
3. Apply a fraction of that correction and preserve the unit quaternion representation.
4. Carry the fused orientation forward to the next sample, rather than restarting from an accelerometer-only estimate.

In Stanford's notation the adjustment is described in §5.2–5.3 (particularly Eqs. 23–24). The historical discussion adapted that conceptual process to a Z-up convention. The accelerometer is a reference for the direction of gravity only; yaw does not become observable merely because the state is stored as a quaternion.

### 4.1 Quaternion axis-angle representation

For the orientation experiment, the active rotation of angle $\varphi$ about a unit vector $\mathbf n$ has quaternion

$$
Q(\varphi,\mathbf n)=
\left(\cos(\varphi/2),\ \mathbf n\sin(\varphi/2)\right).
$$

The half-angle is intrinsic to quaternion rotation: both the quaternion and its conjugate act on the vector. In the scalar-first representation this is a four-component quaternion, not an angle vector.

### 4.2 Gyroscope prediction

Let $\boldsymbol\omega_b=(\omega_x,\omega_y,\omega_z)^T$ denote the bias-corrected gyro reading in radians per second in the body frame. Define the gyro magnitude $\Omega=\|\boldsymbol\omega_b\|$ and interval $\Delta t$ in seconds. Under a constant angular-rate assumption during this interval, the change in orientation is represented by the axis-angle quaternion

$$
q_\Delta=
\begin{cases}
Q(\Omega\Delta t,\boldsymbol\omega_b/\Omega),&\Omega>0,\\
(1,0,0,0),&\Omega=0.
\end{cases}
$$

Expanding the first line gives $q_\Delta=(\cos(\Omega\Delta t/2),\,\boldsymbol\omega_b\sin(\Omega\Delta t/2)/\Omega)$.

In the saved script, the previous *fused* orientation is right-multiplied by the incremental body-frame rotation:

$$
q_g=N(q_{k-1}\otimes q_\Delta).
$$

This product order follows from the body-to-world convention in §3. The `CFQuat.update` function used a numerical threshold of $10^{-9}$ rad/s instead of exact zero when selecting the identity increment.

### 4.3 Gravity-based tilt correction

Let $\mathbf a_b=(a_x,a_y,a_z)^T$ be the measured acceleration vector, interpreted as specific force. The original correction uses its direction, not its magnitude:

$$
\hat{\mathbf a}_b=\frac{\mathbf a_b}{\|\mathbf a_b\|}.
$$

The assumed vertical reference is $\mathbf u=(0,0,1)^T$ in world coordinates. In the historical algorithm the normalized acceleration is rotated into the world frame using the gyro prediction; write $\mathbf v=R_{wb}(q_g)\hat{\mathbf a}_b$.

For unit $\mathbf v$ and $\mathbf u$, the misalignment angle and axis are described by

$$
\varphi=\cos^{-1}\big(\operatorname{clip}(\mathbf v\cdot\mathbf u,-1,1)\big),\qquad
\mathbf n_{\rm raw}=\mathbf v\times\mathbf u.
$$

For Z-up, expanding the cross product and dot product gives

$$
\mathbf n_{\rm raw}=(v_y,-v_x,0)^T,\qquad
\varphi=\cos^{-1}(\operatorname{clip}(v_z,-1,1)).
$$

The zero Z component of the correction axis expresses the tilt-only nature of the gravity measurement. When this axis is nonzero, the unit axis is $\mathbf n=\mathbf n_{\rm raw}/\|\mathbf n_{\rm raw}\|$.

As recorded in the original script, the complementary blend scales the angular correction by $(1-\alpha)$. Thus the mathematical expression for the historical correction quaternion and fused estimate is

$$
q_{tc}=Q((1-\alpha)\varphi,\mathbf n),
\qquad
q_k=N(q_{tc}\otimes q_g).
$$

The order here is left-multiplication because the correction is expressed in the world frame. Multiplication of rotation quaternions does not commute. This construction is the geometrical idea in Stanford EE 267 §5.2–5.3, with the vertical-axis convention changed to Z-up.

The historical implementation omitted the correction and retained $q_g$ when the measured vector magnitude was no greater than $10^{-6}$ (in whatever units the driver supplied), or the cross-product norm was no greater than $10^{-9}$. In the latter case parallel and antiparallel vectors are both degenerate. The antiparallel case is an unresolved limitation of the old script: a nonzero 180-degree correction is not represented by a unique axis.

The derivation assumes that the measured specific-force direction is representative of vertical. A significant linear acceleration violates that assumption. The quaternion formalism does not remove that observability limitation.

### 4.4 Quaternion to Euler angles: the original experimental convention

The original `rp_from_quat` readout obtains the body components of the world vertical,

$$
(0,\mathbf g_b)=q_k^*\otimes(0,0,0,1)\otimes q_k,
\qquad
\mathbf g_b=R_{wb}^T(q_k)(0,0,1)^T.
$$

To avoid confusing these components with gyro rates, write them here as $g_x^{(b)},g_y^{(b)},g_z^{(b)}$. Extraction of the third row of $R_{wb}$ yields

$$
g_x^{(b)}=2(q_xq_z-q_wq_y),\quad
g_y^{(b)}=2(q_yq_z+q_wq_x),\quad
g_z^{(b)}=1-2(q_x^2+q_y^2).
$$

Define the original experimental roll around Y as $\rho$ and pitch around X as $\theta$. Precisely the saved readout is

$$
\boxed{
\rho=\operatorname{atan2}(-g_x^{(b)},g_z^{(b)}),\qquad
\theta=\operatorname{atan2}\left(g_y^{(b)},\sqrt{(g_x^{(b)})^2+(g_z^{(b)})^2}\right)
}.
$$

Substitution yields the quaternion-only form:

$$
\begin{aligned}
\rho &= \operatorname{atan2}\big(2(q_wq_y-q_xq_z),\,1-2(q_x^2+q_y^2)\big),\\
\theta &= \operatorname{atan2}\left(2(q_yq_z+q_wq_x),\,
\sqrt{[2(q_xq_z-q_wq_y)]^2+[1-2(q_x^2+q_y^2)]^2}\right).
\end{aligned}
$$

These expressions follow from the active body-to-world rotation decomposition $R=R_z(\psi)R_x(\theta)R_y(\rho)$, where $R_z$, $R_x$, and $R_y$ are standard right-handed active rotations about the indicated coordinate axes. Under this convention, $R_{31}=-\cos\theta\sin\rho$, $R_{32}=\sin\theta$, and $R_{33}=\cos\theta\cos\rho$. For the principal branch away from the singularity, the third angle of this decomposition is

$$
\psi=\operatorname{atan2}(-R_{12},R_{22})
=\operatorname{atan2}\big(2(q_wq_z-q_xq_y),\,1-2(q_x^2+q_z^2)\big).
$$

This last expression is **not** a yaw calculation performed by `rp_from_quat` in the saved code. It is the mathematical completion of the same Euler decomposition. Its yaw interpretation is relative to the orientation reference; the six-axis sensors do not establish absolute heading. At $\cos\theta=0$, yaw and roll cannot be separated by this decomposition.

Angles are in radians. Degree conversion is $\theta_{\deg}=\theta(180/\pi)$ (likewise for the other angles).

### 4.5 Conventional ZYX Euler-angle conversion (for comparison)

A common convention defines roll $\phi$ about X, pitch $\vartheta$ about Y, and yaw $\psi$ about Z. In this case $R=R_z(\psi)R_y(\vartheta)R_x(\phi)$. For a unit quaternion in the same body-to-world convention:

$$
\begin{aligned}
\phi &= \operatorname{atan2}\big(2(q_wq_x+q_yq_z),\,1-2(q_x^2+q_y^2)\big),\\
\vartheta &= \arcsin\big(\operatorname{clip}(2(q_wq_y-q_zq_x),-1,1)\big),\\
\psi &= \operatorname{atan2}\big(2(q_wq_z+q_xq_y),\,1-2(q_y^2+q_z^2)\big).
\end{aligned}
$$

The ZYX formulas were used in the earlier July discussion. They should not be substituted for §4.4 when reproducing the saved custom-axis tilt display, because the definitions and rotation order differ. Both representations describe the same underlying orientation; they are different coordinates on the rotation group. Neither removes the Euler singularity at its middle angle of $\pm 90^\circ$.

## 5. Historical GY-521 / MPU6050 bench implementation

### 5.1 Source and provenance

The recovered file is:

`Tested_Python_Code/imu_att_plot.py`

It was last modified on August 11, 2025, and has an internal header of `imu_att_plot_custom_axes.py`. It uses MicroPython on a Raspberry Pi Pico and is a later version of the July 22 quaternion discussion.

A July 21, 2025 session initially thought the sensor might be an MPU9250. The observed I2C address was decimal 104 (hex `0x68`); the `WHO_AM_I` read also returned `0x68`. That history and the GY-521 board label support the MPU6050-family identification. The exact silicon revision has not been independently confirmed.

The saved script imports `init_mpu6050` and `get_mpu6050_data` from `mpu6050.py`. The driver itself was not found alongside the historical script, so its configured full-scale ranges and accelerometer units cannot be assumed from this document.

### 5.2 Wiring from the actual GY-521 photo

The supplied photograph shows the back of the PCB, with four leads soldered to the labeled pads. The **color-to-pad** mapping is visually confirmed, and the I2C pin assignments below are read directly from the historical script.

| Wire | GY-521 pad | Pico connection in the historical setup | Function |
|---|---|---|---|
| Red | VCC | 3V3(OUT), physical pin 36 (per historical wiring discussion) | Sensor power |
| Black | GND | GND, e.g. physical pin 38 | Common electrical reference |
| Yellow | SDA | GP0, physical pin 1 | I2C serial data |
| Blue | SCL | GP1, physical pin 2 | I2C serial clock |

I2C controller: `I2C(0)`; history specifies GP0 SDA, GP1 SCL and a 400 kHz bus. The other GY-521 pads (XDA, XCL, AD0, INT) are not wired in the supplied photograph. GP numbers are not physical header pin numbers. The picture confirms the sensor-side solder joints, not the Pico-side connection or live voltage. Use the 3.3 V logic/power arrangement from the historical setup rather than assuming any breakout accepts 5 V signals.

**Do not confuse this with the magnetometer wiring comment in the file.** That comment describes a separate MMC5983 on I2C1: blue SDA on GP2 and yellow SCL on GP3. The actual photo of the GY-521 shows the opposite SDA/SCL color assignment (yellow SDA and blue SCL).

### 5.3 Historical parameters (values from the saved file)

| Parameter | Saved value | Interpretation |
|---|---:|---|
| `CFQuat(alpha=...)` at instantiation | **0.5** | Actual gyro-retention / tilt blend used by the main script |
| `CFQuat.__init__` default alpha | 0.98 | Class default only; overridden by main |
| `use_accel_lpf` | False | Optional additional accelerometer low-pass was disabled |
| `beta_acc` | 0.2 | Optional raw-accel smoothing fraction, inactive in the saved configuration |
| `SAMPLES` | 1000 | Stationary gyro readings used for initial mean bias subtraction |
| Bias-calibration sleep | 2 ms/read | Sleep only; elapsed sampling time includes overhead |
| Loop sleep | 10 ms | Sleep only; actual sample interval is longer/variable |
| Gyro units passed to filter | rad/s | Driver values treated as deg/s, subtract measured bias, then convert |
| `dt` | Measured in seconds | Difference of successive MicroPython tick readings |

The **0.5** is not an estimate inferred from the conversation. It is the explicit value found in the saved main script. There is no archived quantitative tuning log establishing why 0.5 won, its measured bandwidth, or how well it performed. Treat it as the recovered experiment's setting, not as a universal recommended default.

The current class default and its instantiated value are both documented because the difference is easy to miss.

### 5.4 Distinguishing the later magnetometer experiment

The same August script also imports the MMC5983 driver and contains a separate magnetometer heading experiment and an exploratory Earth-rate averaging routine. These are not intrinsic parts of the six-axis GY-521 complementary filter. The MMC5983 is not built into a normal GY-521.

A few important historical caveats:

- The script's magnetometer heading output is computed in degrees but passed through another radians-to-degrees conversion when printed. Thus that output cannot be taken at face value.
- The `decl` parameter is unused by the active heading formula, and the two-axis magnetometer heading is not full three-dimensional tilt compensation.
- The optional stillness gate assumes acceleration in m/s²; the unavailable driver must be checked before claiming that condition was valid.
- The saved tilt correction is skipped when the cross-product norm is essentially zero, including the antiparallel case. This is fine to record as a limitation of the old bench code, rather than asserting it covers every initial orientation.
- The July conversation and August source are historical artifacts, not a fresh code audit or a record of a newly executed test.

## 6. Understanding and tuning the complementary-filter weight

The scalar model gives a useful intuition for the same idea in the quaternion filter. Here the convention is $\alpha$ close to one retains the gyro prediction; $1-\alpha$ is the fraction assigned to the accelerometer correction.

- Lower $\alpha$: the indicated tilt approaches the gravity reference faster, but becomes more responsive to accelerometer noise and non-gravitational acceleration.
- Higher $\alpha$: the indicated orientation relies more heavily on short-term gyro information and corrects drift more slowly.
- $\alpha=1$: gyro-only propagation.
- $\alpha=0$: full tilt correction (not full heading correction).

For a constant sampling interval $T$, the small-error decay represented by a discrete pole $\alpha$ has the equivalent time constant

$$
\tau = -\frac{T}{\ln \alpha},\quad 0<\alpha<1.
$$

The equivalent cutoff frequency is approximately $f_c=1/(2\pi\tau)$. Conversely, a desired exponential decay time constant can be expressed as $\alpha=\exp(-T/\tau)$. The backward-Euler form $\alpha=\tau/(\tau+T)$ is another common convention; it approximates the same idea for small $T/\tau$.

For illustration only, at an actual sampling interval of 10 ms:

| $\alpha$ | Equivalent time constant |
|---:|---:|
| 0.50 | 0.0144 s |
| 0.90 | 0.0949 s |
| 0.98 | 0.495 s |
| 0.99 | 0.995 s |

The historical loop's 10 ms sleep is **not proof of a 100 Hz sampling rate**; sensor reads, additional computation, serial printing and magnetometer access add time. These values illustrate the relationship, not a measured response of the original setup. The saved script uses a fixed blend weight per update; its correction interval consequently varies with the loop rate.

### 6.1 General approach to studying tuning

For a stand-alone handheld sensor experiment, characterize what each sensor says when the IMU is stationary and when moved gently. Observe the noisy accelerometer tilt versus the gyro's accumulated drift. The tuning problem is choosing a useful separation between the two types of error. A simple first-order time constant is a clearer way to express that trade-off than picking a seemingly arbitrary alpha.

The important distinctions are:

- **Rate bias** and **random noise** are different; averaging stationary gyro measurements estimates the former only under the calibration conditions.
- A gravity-derived angle is useful when translational accelerations are small, and no blending factor can turn arbitrary acceleration into a true tilt measurement.
- Extra filtering can smooth the readings, but it also adds lag. The saved extra accelerometer LPF was off.
- There is no single alpha that solves every motion profile, sensor installation, or sample rate.

No new tests or deployment were conducted while creating these notes.

## 7. References

1. Gordon Wetzstein, Stanford EE 267, [Course Notes: 3-DOF Orientation Tracking with IMUs](https://web.stanford.edu/class/ee267/notes/ee267_notes_imu.pdf). §3 for the scalar filter; §4 for gravity-based tilt; §5 for the quaternion treatment. These notes are a synthesis, not a reproduction of the lecture.
2. IMU orientation estimate — July 22, 2025 (private historical discussion), especially the initial question about Section 5, the coordinate-convention discussion and the later conversation about the complementary-filter blend.
3. MPU9250 Pico setup — July 21, 2025 (private historical discussion): I2C detection, ID result, and switch to the MPU6050 driver.
4. Local historical source, `Tested_Python_Code/imu_att_plot.py`, modified August 11, 2025. Source was inspected read-only on December 29, 2026.
5. GY-521 rear-board photograph, supplied December 29, 2026: sensor-side wire colors and silkscreen verified visually.
