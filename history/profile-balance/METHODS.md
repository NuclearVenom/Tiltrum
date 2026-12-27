# Calibration and restart study

## Workflow

1. Generate independent designs and lock the controller and physical test inputs before scoring. [The file hashes](results/frozen.sha256) identify the code used by both models. The previous tests and results are in separate directories. The new draws used seeds 4682535 for 1,024 reduced-model designs and 8150349 for 48 Gazebo designs.
2. Balance each unloaded robot from a supported 3–5° release for 10 seconds at 200 Hz, on level ground with grip 0.82 and a full battery. The application supplies fused pitch, pitch rate, forward speed and distance, yaw rate and differential encoder angle. It receives two normalized motor requests. Body mass, torque ratings, true state, scenario, seed and disturbance timing never enter the control law.
3. Apply a calibration check using only IMU and encoder signals, fitted states and the controller warning. Save each accepted profile to a 16-byte file. No profile is returned after a stop or a failed check. For the normal workflow a rejection prevents all seven loaded starts. These count as unsuccessful opportunities in the end-to-end column. The separate cold-start experiment runs on every design.
4. Exit calibration. The test runner launches deployment as a separate process. Every rollout constructs a new sensor estimator, simulator and controller, including new lag, backlash, slip, trim, yaw and load histories. The only learned data loaded are the four saved floats. The profile seeds the pitch-fit ratios and centers the yaw regression. No previous sample buffers or parameter confidence accumulators survive. The file selection by design index takes place in the host wrapper.
5. Compare starts from factory defaults with three policies that import each robot's own profile. Repeat each deployment mode on identical initial draws. Each scenario is independent, so no policy can learn across tests.
6. In a separate same-configuration restart, retain the calibration mass, orientation of the IMU, motor characteristics, battery and floor, reverse the initial lean and randomize sensor noise and initial gear engagement. This avoids an exact replay of the calibration trajectory. After seeing first-pass rejections, we also evaluated a single retry with this release for every rejected robot. That secondary comparison does not replace the first-attempt score. Each retry uses the same seven deployment draws as originally assigned. Neither controller coefficients nor export criteria changed.

## What is exported

[Balance.h](src/Balance.h) and [Calibrate.h](src/Calibrate.h) are Arduino-compatible C++11 headers with no heap allocation. The four estimates are an effective pitch length in meters, effective pitch acceleration response and yaw response per unit drive, and dimensionless left-right mismatch. These are feedback model coefficients. They are affected by slip, gear clearance, noise and drive lag. They do not uniquely identify the height of the center of mass, motor torque or physical cargo location.

The stored format is four little-endian IEEE 754 binary32 values in the order above. The experiment checks their length, range and byte-for-byte round trip. [The exporter](export.py) converts the record to decimal C++ constants. [The test header](RobotProfile.h) belongs to Gazebo design 0 only. The physical application still needs a calibrated IMU, wheel radius and track, sign conventions, encoder scaling, driver mapping and a safe timer. No board-specific EEPROM, upload utility or real sensor drivers are included. A production profile should have hardware identity, version and integrity checks.

All deployment modes retain closed-loop pitch and yaw, filtered load offset tracking, motor saturation and gearbox prediction, recovery, slip protection and steering limits. Only the online fit changes.

| Mode | Length | Pitch response | Yaw gain and mismatch |
|---|---|---|---|
| Cold | Learn from defaults | Learn from defaults | Learn from defaults |
| Fixed | Saved | Saved | Saved |
| Hybrid | Saved | Update from saved value | Saved |
| Adaptive | Update from saved value | Update from saved value | Update from saved values |

The export check requires 2,000 samples with absolute sensed pitch below 0.52 rad and encoder displacement below 0.75 m. The last two seconds allow no sustained-recovery alarm and RMS values no greater than 0.05 rad of sensed lean, 0.12 rad/s of pitch rate, 0.10 m/s of encoder speed and 0.12 m of encoder displacement. The fit needs at least two accepted pitch-response updates. Estimates at 8 and 10 seconds must differ by no more than 25% of the final value for length, pitch response and yaw gain, and 0.04 for mismatch. These heuristic checks are distinct from task success. A quiet estimate can also be poorly identified. The yaw fit needs motion to update. Five accepted first-attempt reduced-model designs had zero yaw updates and retained nominal yaw priors. [The calibration diagnostics](results/calibrations.csv) include fit counts and failures.

## Physical assumptions

The same nominal design ranges apply in both populations. Body mass is log-uniform over 0.40–14 kg and bare center height over 0.07–0.62 m. Wheel radii are 32–115 mm. Each design has fixed bare mass, dimensions, backlash of 0.35–2°, output-referred rotor inertia, drag, encoder location and quantization, sensor scales, motor lag and imbalance. Half have the stronger motor on the left. Both sides vary from nominal by opposite factors of 2–12%. The variables and units can be reconstructed from [population.py](population.py) and the [input tables](inputs). The simulations assume correct mounting and a functioning hardware adapter.

The seven deployments test empty, low load, high load, fixed off-center load, sliding load, push and combined stress. Voltage varies from 0.82 to 0.99 of nominal, with additional load-dependent sag. Grip is 0.48–0.95, the floor has a patch boundary and inclination up to ±1.5°, and the initial angle is 1–7°. Payloads are 40–80% of bare body mass. Sliding starts at 3 s and takes 0.48 s. The 0.10 s push also begins at 3 s. Combined stress adds lower friction of 0.32–0.55, 68% available torque, 83% free speed, 25% extra lag and 10 ms of additional delay. Nominal command delay is 5–15 ms, including one control tick for sensing and computation. The integration step is 1 ms and the feedback period 5 ms.

**Reduced model.** [Physics.h](fast/Physics.h) integrates a nonlinear inverted pendulum with forward travel, pitch, yaw, separate motor and wheel speeds, and fore-aft cargo acceleration. Wheel contact and gear clearance share a coupled impulse solve. The floor uses sticking and sliding limits. Vertical reaction is divided equally, lateral drift and roll are omitted and yaw dynamics are approximate. The model is useful for paired comparisons. Absolute percentages are sensitive to the assumed population and dynamics. In a numerical check the first 64 designs were rerun with 0.5 ms steps and the original saved profiles. Among the 413 eligible comparisons, adaptive gained one pass and lost four, hybrid gained one and lost three, fixed gained one and lost zero. This checks sensitivity only.

**ROS 2 and Gazebo.** [The 3D runner](gazebo/main.cpp) uses headless Gazebo Harmonic with DART physics, two independent drives, clearance joints, a force-driven sliding mass, rigid spherical tire contacts and roll. A simulated robot and controller use timestamp-checked intra-process ROS 2 Jazzy topics. Tests use independent lanes. Each primary changed-condition batch has all seven scenarios for one robot at the same lane positions across modes. The same-configuration and retry groups pack different robots into lanes, so small numeric differences from contact ordering are possible. The test does not measure serial transport, network scheduling, tire deformation, chassis collisions after a fall, heating or electrical interference. The two populations are independent draws. They cannot support paired comparisons across engines.

## Scoring and comparison

Each trial lasts 10 seconds. A stop occurs if absolute true pitch error relative to equilibrium or absolute roll exceeds 35°, or displacement exceeds 3 m. At most 0.75 m of peak displacement is allowed for a pass. Final-second RMS limits are 2° for pitch error, 0.06 m/s for speed and 0.10 m for displacement. Heading within 10° is reported separately. All seven scenarios have equal weight. An accepted first-attempt design contributes seven trials to each conditional score. A rejected design contributes zero successes out of seven to each end-to-end score.

The cold paired row uses only approved designs to isolate transfer effects. Cold all covers all designs, including those for which no profile was produced. It is an independent baseline, not an instruction to start a physical robot after an unsafe calibration. The 95% percentile intervals use 4,000 paired bootstrap draws of whole designs, retaining all scenarios. They quantify sampling variability within the model. No multiple-comparison correction is applied. Trial wins and losses appear in [comparisons.csv](results/comparisons.csv) and [switches.csv](results/switches.csv).

The normal closed-loop tests use fixed, explicit command delay. A separate reduced-model run holds both previous motor commands on every 20th update while the estimator still advances. This represents a missed output write, not a complete sensor or CPU stall. A different check adds a constant extra workload to instruction counts from the AVR replay. That timing calculation does not change simulated physics.

## Arduino checks

Separate ATmega328P executables run in avr8js at a modeled 16 MHz. [The probes](avr/probe.cpp) replay four calibration traces, including two refusals, and fourteen deployment traces per mode covering the first two Gazebo designs and all scenarios. Each replay resets the emulator. The calibration build checks profile bytes and status. The deployment builds inject only the profile and recorded sensor vectors, then compare both outputs with Gazebo. This is an open-loop numerical and timing replay alongside desktop closed-loop simulations. Observed timing and maximum stack are sample measurements. Sensor I/O, interrupts, fusion, motor drivers and application code require their own measurements. Memory figures in the report come from separate Arduino core builds using a dummy sensor adapter. Static RAM excludes the stack. **Never flash the emulator probes.** They contain BREAK instructions.

## Reproduction

Use Python 3 with NumPy. The archive already contains all inputs, results, profiles and compact emulator samples. The following commands rerun the audit, report and example export from the project root.

```sh
sha256sum -c results/frozen.sha256
python3 analysis.py
python3 report.py
python3 export.py gazebo 0
mkdir -p build
g++ -std=c++17 -O2 tests/checks.cpp -o build/checks
build/checks
```

To rerun both physics experiments in a fresh subdirectory, use `bash replay.sh` with Docker, a C++17 compiler and OpenMP. The script reuses the ROS/Gazebo Docker image if available or builds it from the Dockerfile. Floating-point trajectories can vary across versions. The script keeps original AVR timing tables until those tests are run separately. Full runs are CPU intensive.

To remeasure AVR cycles, install avr-gcc 7.3.0 with avr-libc and use Node.js with avr8js 0.21.1. Reuse the included replay traces or regenerate them in a fresh physics run. For the core size test, supply the extracted Arduino AVR Boards 1.8.8 directory.

```sh
npm install --prefix avr --no-save avr8js@0.21.1
bash avr/run.sh cal fixed hybrid adaptive
bash avr/uno.sh /path/to/arduino-avr-1.8.8
python3 report.py
```

Within each group the integer quotient of row ID divided by seven is the design index. The remainder identifies the scenario. Mode codes are 0 for cold, 1 for fixed, 2 for hybrid, 3 for adaptive and 4 for calibration. The angle columns ending in `_deg` are degrees. All input angles are radians. The `fast_late` and `fast_fine` groups are sensitivity checks. The `two_attempts` group retains first-pass profiles and adds only successful retries.
