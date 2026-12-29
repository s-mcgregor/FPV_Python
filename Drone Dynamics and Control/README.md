# Quadcopter Simulator (offline)

Open Simulator.html in a modern browser. No packages, server, serial port, firmware or hardware are used. Click **Gains & Parameters** to modify simulation length, step, initial position, position reference, physical parameters, gains and modeled limits; click **Run simulation** to rerun. **Scopes** shows all four requested measurements; **3D trajectory** is a rotatable orthographic projection with equal axis scales. Restore defaults resets all editable values.

## Source and model
Reference: Quadcopter_DynamicsAndControl_Derivation.md §§2.2, 3, 4.1–4.7, 6.2. The worked example is used as the baseline; no quadcopter Simulink file was found in the walked Desktop Project tree. Initial state and target come from the Dec 29 request (zero initial angles, body rates, and velocities; initial position 0,0,0; reference 100,100,20 m; duration 60 s). Yaw reference fixed to zero to retain the document's horizontal pairing.

State order: [x,y,z,vx,vy,vz,roll,pitch,yaw,p,q,r]. SI units, inertial z up, ZYX angles. model.js contains controller(state, parameters), plant(state, gamma, parameters), step(state, gamma, parameters, h) and simulate(parameters). The controller and plant are pure numerical functions; no hardware APIs. Gamma is squared modeled motor speed; plots display sqrt(gamma), rad/s. A fixed-step zero-order-held modeled controller command drives the nonlinear plant integrated by classical RK4. The 5 ms numerical step is a provisional simulation choice, NOT an approved hardware update rate. No model terrain or collisions, aerodynamic drag, motor dynamics, noise/estimator, latency, or calibration. Invalid tilt/Euler chart or nonfinite state stops the integration. The physical ceiling is independent of mass or k when edited: default 49,050 (rad/s)^2 derives from the worked 2 kg example.

## Verification
Run `node test.js` from this directory (Node.js installed on Scott's computer). The default 60 s run converged to (99.86906, 99.87003, 20.00000) m (error ~0.185 m), with 0 clipped-rotor steps in 12,000 integration steps. The final position changes less than 0.00001 m per axis when the step is halved. Hover test gives four 24,525 squared-speed commands and zero modeled derivative. This is verification of the ideal numerical example, not hardware validation.

No hardware connection or deployment is implemented.

