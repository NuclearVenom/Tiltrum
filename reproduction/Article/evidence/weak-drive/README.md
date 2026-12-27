# Guarded single-parameter calibration for weak drives

Read safety.pdf or open safety.html offline. The importable Tiltrum library has a separate README. The firmware is experimental. Support the chassis on a fixture with an independent motor cutoff and current limit. The examples operate only on recorded measurements.

## Behavior

The new single-value procedure starts from the previous controller. The core change in src/Calibrate.h is a one-time switch when both of the following hold during the initial fit.

- Absolute forward travel from the release origin exceeds 0.120 m.
- The effective pitch length estimate exceeds 0.28 m.

The controller uses only fused IMU and encoder signals. These thresholds are a proxy for a body with a slow pitch response that travels too far before settling. They can trigger for other reasons, including slip. No mass, torque or simulated state is supplied. Entering the recovery mode preserves estimator history and cancels remaining probes. The fixed pitch feedback model setting changes from 120 to 8 through PitchCore::fallback() in src/Balance.h. This increases pitch damping, reduces the relative position term and changes the predictor. The setting is a design choice, not an identified physical constant. These values do not persist across reset.

Either absolute fused pitch at least 0.19 rad or odometry magnitude at least 0.45 m fails the guarded fit. On any such tick the firmware sends zero commands, latches the failure and refuses to publish. The low-level fit also rejects nonfinite signals. The wrapper in src/Single.h handles adapter and timing faults via the healthy input, waits between stages and blocks rearming after a fault. The two supported validation stages retain the previous Release rules. In the motor adapter, disable power independently and clear queued commands. During a simulation we preserve normal drive latency and continue the physics after failure, so that a fall after a cutoff counts. No instantaneous mechanical support is assumed.

A successful candidate encodes only effective pitch length in one 32-bit float. SingleDrive loads this and nominal coefficients 44, 62, 0 and learns drive response in RAM. The four-value reference also exports response, yaw response and signed mismatch. Both deploy the same Lite runtime. The switch is not a second learned scalar. Firmware can inspect recoveryUsed() separately to flag a need for controlled load tests. It is not contained in the profile.

## Scope

See population.py for all distributions. Bare body mass spans 0.4–14 kg, nominal center height 70–620 mm, wheel radius 32–115 mm, gear clearance 0.35–2°, drive lag 8–22 ms and nominal command delay 5–15 ms. Gains vary by opposing deviations of 2–12%. Both engines include a motor torque-speed envelope, voltage sag, deadband, friction, backlash, encoder quantization, slip, inclination, noise, bias and a grip boundary. The reduced nonlinear model uses an impulse solver with equal wheel loads and approximate yaw. Gazebo Harmonic uses a DART rigid body system with independent joints, spherical tires, a sliding cargo joint and ROS 2 Jazzy in-process messages. Contact order and version changes may affect 3D repetitions. Neither simulator captures all real compliance, temperature, sensor failure or scheduling effects.

Each calibration is unloaded on level ground with a supported 3–5 degree release. The fit lasts 10 s. The same candidate bytes are then read into two fresh Lite instances for supported 6 s releases at +3.5 and −3.5 degrees. The gate uses sensed signals, settling and warnings. Use the qualification CSV to determine acceptance. The simulator success flag in the front and back files measures a separate physical outcome. On success the candidate is published without changes. The original configuration restart uses the opposite lean from calibration, with new noise and initial gear position. Each of the seven deployment conditions is a separate reset. Loads range from 40 to 80% of bare body mass with a high or low position, offset or moving load. The combined case adds a push, poor grip, 68% torque, 83% free speed, 25% more lag and 10 ms extra delay.


## Experiment map

See PLAN.md and results/frozen.sha256 for the choices and source fixed before evaluation. The previous single-value procedure is called legacy in the tables, the guarded procedure is single and the four-field reference is four. The in-range weak panels change the distribution of the ratio of total nominal motor torque to wheel radius times bare-body weight. A ratio of 0.36 corresponds to a nominal wheel force of 36% of bare-body weight.

| Panel | Designs | Purpose |
|---|---:|---|
| dev, weakdev | 192 each | Development only, standard and weak |
| reduced, gazebo | 1,024 and 48 | Regression on the previous study, archived comparators |
| fresh | 1,024 | New reduced-model chassis, standard range |
| weak, gzweak | 512 and 48 | New reduced and Gazebo chassis, weak range 0.36–0.52 |
| fault, gzfault | 128 and 16 | New underpowered chassis, 0.05–0.20, initial fits only |

The original single and four results from the previous comparison are reused only for reduced and gazebo. Those data have no software event records. The original reduced fit outcome file was reproduced as an additional regression check after mapping the method code. All three procedures were simulated on every new panel. Controllers share chassis, disturbances, initial gear position and measurement seeds within a panel. The two simulators draw different sets. Every scheduled start without an approved profile earns zero credit. The controller receives no information about which condition is under test.

Development screens in fast/pilot.cpp, refine.cpp and geometry.cpp vary the recovery model setting, motion criteria and length gate. They use the legacy fit with a switch and let diagnostics continue with feedback after a hard limit, marking the fit unusable. The final implementation cuts commands immediately. Lower hard-limit counts followed by higher candidate counts determined the final choice from the geometry screen. The development tables contain duplicate controls in some rows because thresholds can disable a criterion. The post hoc repeats in repeat.py hold weak Gazebo design 11 and the initial tilt fixed and change sensor randomness and initial gear position. These runs and the repeats for exact traces are diagnostic only. They do not increase the number of independent designs.

## Known limitation

The weak-drive Gazebo panel included one newly introduced stop (design 11). Its 28 matched repeats produced 8 stops with guarded fitting, 2 with the previous single-value procedure and 4 with four values. The controller was kept frozen for this comparison. The guard is experimental. Do not extrapolate the aggregate rate to this or any other individual robot. A stop on a tilted, unsupported chassis can mean a fall. The separate overload panels show that an earlier zero request cannot guarantee recovery.

## Reading the results

- summary.csv gives the primary counts per panel and procedure. A physical stop, software cutoff, rejected fit and rejected release are distinct events. A missed start is not counted as a fall. The qualified_pct column is the changed-condition pass rate among approved designs. The restart count is separate. The two overload groups have empty deployment fields.
- by_design.csv records each switch, cutoff, lead time, physical stop, peak excursion, eligibility and post-reset result. The early_crossings column in summary.csv measures a common sensed 0.19 rad or 0.45 m bound even in comparator runs without a cutoff. A blank value means that the measurement was unavailable. The old_limit_s field in by_design.csv records the original 0.52 rad or 0.75 m boundary where measured. The clock starts at zero. Event time is the sample index times 5 ms.
- paired.csv reports guarded minus comparator differences with 10,000 paired design bootstrap resamples. The 95% percentile intervals are descriptive, with no multiplicity or equivalence correction. With zero observed events on both sides the nonparametric interval can degenerate. Zero observed stops cannot establish universal safety.
- cohorts.csv, conditions.csv and safety_events.csv give exploratory checks on qualification overlap, changes in payload and previous failures. trace.csv contains the two trajectories illustrated in the report. The repeat files contain additional sensitivity results for design 11, excluded from scheduled outcomes.
- accounting.csv lists trajectory counts by source and stage. These counts exclude development, unit tests and additional diagnostic reproductions. Trials sharing a design are correlated. Raw files use design = id divided by seven with integer truncation. The remainder is the condition index. Qualification uses both release records. The raw deployment and restart files include counterfactual tests of rejected candidates. Always join on approved=1 before counting these results. Mode IDs 8 and 9 are original and guarded fit, 10 reloads one value, 4 fits four values and 6 reloads four. Archived original fits use 9. In Gazebo files only the physical and motor-output fields are meaningful, internal estimator fields are placeholders.
- Each profiles tarball contains raw candidate files, release statistics, diagnostic records, first-crossing logs and immutable approved bytes for the rerun methods. Never drive real hardware with a simulated profile. hardware.csv, AVR JSON files and serial.txt give flash, RAM and emulator checks.

## Reproduction

Use a clean extracted copy. A replay replaces local result files. Dependencies include Python 3, NumPy, a C++17 compiler with OpenMP, Docker and the included ROS 2 Jazzy and Gazebo Harmonic environment. The desktop version used NumPy 2.3.5. The generated input digests depend on the exact generator versions. The packaged inputs can be used directly.

    sha256sum -c SHA256SUMS
    mkdir -p build
    python3 analyze.py
    python3 postcheck.py
    bash tests/test.sh reduced fresh weak

For full simulation, use a suitable existing ROS 2 and Gazebo container or build one with the Dockerfile. The container uses a temporary working folder. To skip input regeneration use reduced.sh and gz.sh directly, followed by the analysis commands. screen.sh repeats the development grid if desired.

    docker build -t tw-balance:jazzy-harmonic .
    docker run -d --name tw-weak-guard tw-balance:jazzy-harmonic sleep infinity
    export GZ_CONTAINER=tw-weak-guard
    export OMP_NUM_THREADS=4
    bash replay.sh
    bash repeat.sh

For Uno sizing and instruction replay put Arduino avr-gcc 7.3 and binutils on PATH. Use an extracted Arduino AVR Boards 1.8.8 tree. The AVR probes include BREAK instructions for the emulator. They must never be flashed. Only the library examples are serial bench sketches. The serial test uses avr8js UART and timer emulation and the separately linked Arduino core. Controller-only instruction counts are measured without drivers or interrupts.

    bash avr/uno.sh /path/to/arduino-avr-1.8.8
    npm install --prefix build/deps --no-save avr8js@0.21.1
    export NODE_PATH="$PWD/build/deps/node_modules"
    bash avr/replay.sh
    bash avr/serial.sh

With Python Playwright and Chromium on PATH, run bash release.sh to regenerate the tables, report and ZIPs in the parent directory. The report describes the supplied experimental run. If any simulator or toolchain result differs, revise the interpretation and tables before reuse.
