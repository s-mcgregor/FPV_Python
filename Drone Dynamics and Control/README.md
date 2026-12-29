# Quadcopter Simulator (offline)

Open Simulator.html in a modern browser. No packages, server, serial port, firmware or hardware are used. Click **Gains & Parameters** to modify simulation length, step, initial position, position reference, physical parameters, gains and modeled limits; click **Run simulation** to rerun. **Scopes** shows all four requested measurements; **3D trajectory** is a rotatable orthographic projection with equal axis scales. Restore defaults resets all editable values.

## Source and model
Reference: Quadcopter_DynamicsAndControl_Derivation.md §§2.2, 3, 4.1–4.7, 6.2. The worked example is used as the baseline; no quadcopter Simulink file was found in the walked Desktop Project tree. Initial state and target come from the Dec 29 request (zero initial angles, body rates, and velocities; initial position 0,0,0; reference 100,100,20 m; duration 60 s). Yaw reference fixed to zero to retain the document's horizontal pairing.

State order: [x,y,z,vx,vy,vz,roll,pitch,yaw,p,q,r]. SI units, inertial z up, ZYX angles. model.js contains controller(state, parameters), plant(state, gamma, parameters), step(state, gamma, parameters, h) and simulate(parameters). The controller and plant are pure numerical functions; no hardware APIs. Gamma is squared modeled motor speed; plots display sqrt(gamma), rad/s. A fixed-step zero-order-held modeled controller command drives the nonlinear plant integrated by classical RK4. The 5 ms numerical step is a provisional simulation choice, NOT an approved hardware update rate. No model terrain or collisions, aerodynamic drag, motor dynamics, noise/estimator, latency, or calibration. Invalid tilt/Euler chart or nonfinite state stops the integration. The physical ceiling is independent of mass or k when edited: default 49,050 (rad/s)^2 derives from the worked 2 kg example.

## Verification
Run `node test.js` from this directory (Node.js installed on Scott's computer). The default 60 s run converged to (99.86906, 99.87003, 20.00000) m (error ~0.185 m), with 0 clipped-rotor steps in 12,000 integration steps. The final position changes less than 0.00001 m per axis when the step is halved. Hover test gives four 24,525 squared-speed commands and zero modeled derivative. This is verification of the ideal numerical example, not hardware validation.

No hardware connection or deployment is implemented.



## Standalone numerical controller reference ports

- `controller.py`: dependency-free Python reference implementation with immutable Parameters and Result data classes.
- `controller.hpp`: portable header-only C++17 reference implementation in namespace `offline_quad`, with fixed-size state/output arrays and typed Parameters/Result structures.
- `controller_parity.js`, `test_controller_parity.py`, `test_controller_parity.cpp`: synthetic numerical parity harness against the existing JavaScript controller.

Both ports expose a pure `controller(state, parameters)` numerical function. They use the same state ordering, numerical defaults, SI units, modeled squared-speed and speed outputs, and three limiting flags as model.js. Reference coordinates are the xRef/yRef/zRef fields of Parameters; yaw reference is fixed to zero. The Python/C++ versions additionally validate standalone state length (Python; fixed size in C++), finite state/parameters, physical positivity and the controller's numerical parameter bounds; invalid inputs raise exceptions rather than returning a modeled output. The browser simulation and its original JavaScript equations are unchanged. These reference ports do not include a plant, estimation, a physical actuator interface or runtime loop, and are not validated for hardware use.

For local offline testing from this directory, use Node.js, Python 3, and a C++17 compiler (example with g++):

```sh
node test.js
node controller_parity.js | python -B test_controller_parity.py
g++ -std=c++17 -Wall -Wextra -Wpedantic test_controller_parity.cpp -o controller_parity_test
node controller_parity.js | ./controller_parity_test
```

On Windows, use the installed Python executable (or py -3) and name the C++ test executable controller_parity_test.exe. The parity harness uses nine synthetic cases (hover, default position target, signed single-axis targets, displaced moving state, wrapped yaw, modified mass/reference/limit, clipped modeled speeds, and invalid tilt), matching both array outputs within a 1e-8 absolute plus 1e-12 relative numerical tolerance and all three flags exactly. The standalone invalid-input checks are also exercised. Tested with Node 24.19.0, Python 3.13.15 and GNU g++ 9.2.0 (C++17) on Windows. Parity demonstrates sampled agreement with the JavaScript implementation, not physical validity or exhaustive input coverage.
