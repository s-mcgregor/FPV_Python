# IMU Orientation Viewer

## Standalone C++17 math (offline, host only)

- `cpp/imu_quaternion.hpp`: header-only `imu_viewer::IMUQuaternion`, ported from `quaternion.js`.
- `cpp/offline_example.cpp`: stdin/stdout example and numerical test entry point. No device or network access.
- `cpp/parity_test.js`: deterministic synthetic samples compared with the existing JavaScript implementation.

From this folder, with a working C++17 compiler and Node.js:

```powershell
g++ -std=c++17 -O2 -Wall -Wextra -pedantic cpp/offline_example.cpp -o cpp/offline_example.exe
node cpp/parity_test.js
'S 0 0 0 1 0 0 0 0.5' | .\cpp\offline_example.exe
```

On Linux/macOS use `-o cpp/offline_example`, then `node cpp/parity_test.js ./cpp/offline_example` (use an absolute executable path if needed). The parity script also defaults to that platform's executable name.

Input `S` is followed by timestamp in milliseconds, accelerometer XYZ in g, gyro XYZ in degrees/second, and alpha. `C` starts a 150-sample stationary bias estimate. Each update outputs: result-present flag, Y-roll/X-pitch/relative-Z-yaw in degrees (zero placeholders during calibration), quaternion w/x/y/z, bias XYZ in degrees/second, and calibration-active flag. First update has zero integration time. Negative time steps or gaps over 250 ms skip gyro integration and break yaw differencing, matching JS. Alpha is per sample, not a time constant; default is 0.50.

The quaternion maps body coordinates to a Z-up world. Roll and pitch use the original custom gravity-vector formulas, not a renamed conventional Euler sequence. Yaw is unwrapped quaternion Z heading relative to the first estimate. Gravity does not observe absolute yaw: bias and drift remain, and heading is ambiguous near singular orientations. Accelerometer correction assumes gravity dominates; this visualization math does not reject linear acceleration. The original antiparallel-gravity degeneracy is preserved for parity. Finite inputs, sensible timestamps and alpha in [0,1] are caller preconditions. Calibration acceptance checks match JS and cannot prove the sensor was stationary; rejected recalibration retains the previous bias. Construct a new instance to reset all state.

Parity checks cover 3,505 updates across stationary data, custom Y roll and X pitch, yaw wrapping, mixed motion, alpha endpoints, zero acceleration, time discontinuities, accepted bias and rejected recalibration. Absolute component tolerance is 0.00001 (degrees for angles; corresponding native units for quaternion/bias). This is a parity check, not validation against physical ground truth.

Independent Linux verification (reported by the requester): the exact existing `quaternion.js` and three `cpp/` files were copied to a separate host, compiled with g++ 14.2.0 using `-std=c++17 -Wall -Wextra -pedantic`, and tested with Node.js 24.24.0 via `node parity_test.js ./offline_example`. All seven scenarios and 3,505 synthetic updates passed. Maximum absolute numerical difference: `1.1942810473897225e-7`, below the `1e-5` tolerance. This verifies numerical parity on synthetic inputs; no hardware validation was performed as part of this test.

Windows local verification limitation: the installed MinGW compiler could not launch (`Illegal System DLL Relocation`), so no local C++ executable or numerical parity result was obtained. WSL inventory also returned access denied; no attempt was made to bypass it. JavaScript harness syntax was checked. GUI and Pico source were left unchanged; no hardware was accessed during the C++ work.

Double-click `index.html` to open the standalone demo in a modern browser. It works offline and needs no installation or server.

All values are synthetic. The board and angle plots follow scripted motion; there is no sensor fusion. The complementary-filter slider previews a proposed weighting only (historical default 0.50). Optional smoothing shows a trailing average of synthetic accelerometer samples without changing raw plots or orientation.

The three plots retain ten seconds of demo time at 50 samples per second: angles in degrees, acceleration in g, and angular rates in degrees per second. Empty space on startup fills during the first ten seconds. Pause and Stop freeze time and retain history; Resume or Start continues. Reset clears history, resets time and tuning, and restarts. Hidden tabs suspend demo time.

Relative yaw includes scripted drift and is not a compass heading. No serial, network, hardware, firmware, or actuator access is implemented.

Live quaternion viewer: open [live_imu_GUI.html](live_imu_GUI.html). Uses the supplied CFQuat gravity correction and custom Y-roll/X-pitch formulas. Z yaw is relative, unwrapped, and drifting; no compass or magnetometer. Estimate gyro bias while stationary (150 samples); rejected motion leaves previous bias unchanged. Raw plots remain uncorrected. No automatic RAM upload is performed. The agent's earlier hardware test stopped because COM3 access was denied. Scott subsequently confirmed that the live GUI worked with the sensor; no quantitative accuracy validation was performed.
