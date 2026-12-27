# Two-wheel commissioning study

## Design and data

The primary sample is 1,024 new reduced-model chassis generated with seed 73912053. Two earlier samples allow comparison with the previous experiment, 1,024 reduced designs with seed 4682535 and 48 three-dimensional designs with seed 8150349. The larger sample uses the same family of physics and distributions as development. The new draw tests transfer within that family. It does not establish results for every robot or surface. The 3D population comes from the previous study and has no one-to-one correspondence to the reduced population.

A separate 256-design development sample guided the choice to probe only when identification lacked enough updates. Controller parameters and acceptance criteria were held fixed during scoring. After scoring, an extreme-input test identified a potential overflow in the Lite forecast product. The released code bounds the difference before that product once the final forecast is already saturated. This change required no new fit or threshold. All 33,650 affected trials were rerun including the two-direction checks, 3D trials and sensitivity tests. All 18 CSV files and all associated Lite profile and validation files matched byte for byte. The [frozen header](reference/frozen/Lite.h) is for comparing versions only. Use [the corrected header](src/Lite.h).

The study counts 111,938 simulated trajectories, of which 1,024 are in headless ROS 2 and Gazebo. This includes baseline, calibration, qualification, diagnostic, restart, scenario, missed-write and step-size runs. The totals exclude exact reruns, the development sample, the follow-up on design 32, and instruction replays. The unit of generalization is a robot design. Outcomes on the same chassis are correlated. The independent trial counts and their groupings appear in [audit.json](results/audit.json).

## Commissioning

1. A supported, unloaded robot is released near upright, 3–5° from vertical. The battery is full, the surface level and the grip parameter 0.82. Each sample contains fused pitch, pitch rate, estimated forward speed and distance, gyro yaw rate and encoder-derived yaw angle. The controller has no access to the simulator state, disturbance times, actuator constants, true equilibrium or test labels.
2. For ten seconds at 200 Hz, [Calibration](src/Calibrate.h) uses the adaptive controller. On 30 ms blocks it estimates an effective pitch length and pitch response from filtered encoder, motor and gyro histories. A delayed regression on common and differential drive estimates yaw response and relative left/right motor mismatch. These are control coefficients. There is no unique reconstruction of mass, center of gravity or motor torque.
3. Between 1.5 and 5.5 s, up to eight alternating opportunities occur every half second. The controller requests opposite 30 ms lobes of up to 0.13 common or 0.028 differential effort, prior to allocation. It requests a drive probe only below 12 useful pitch updates and a steering probe only below 16 yaw updates. The probe is canceled for unsafe state, pitch at least 0.045 rad, rate or yaw rate at least 0.45 rad/s, speed at least 0.16 m/s, travel at least 0.16 m, slip indicator at least 0.1 or recovery margin at most 0.45. The estimator uses the actual issued drive. After 5.5 s a separate settling rule softens sustained near-rest oscillation. The passive and settling-only comparisons respectively omit both features or only the excitation.
4. A candidate requires exactly 2,000 samples, plausible parameter ranges, no observed absolute pitch at or above 0.52 rad or travel at or above 0.75 m, and at least two accepted pitch updates. The final two seconds require no controller warning and RMS limits of 0.05 rad, 0.12 rad/s, 0.10 m/s and 0.12 m. Estimates must stay within 25% of their final values over that interval, with an absolute 0.04 limit for mismatch. Passing does not prove that each coefficient is fully identified.
5. [Qualification](src/Qualify.h) tests fresh controllers with the same 16 bytes and mode. For each direction the operator or fixture supplies a supported ±3.5° release. The sensed pitch must start in the correct direction, roughly 2–5.5° from vertical. All 1,200 samples must satisfy the pose, motion and speed checks. The final second requires no controller warning and RMS values below 0.035 rad, 0.12 rad/s, 0.08 m/s and 0.10 m. The test uses sensor data, so the separate simulator success flag in the front/back files cannot substitute for this decision. Both signs are mandatory. Repeating the first sign cannot substitute for the second.
6. The host serializes the profile as four little-endian IEEE binary32 values. Filter state, trim, motion, warning, identification confidence and prior samples are discarded. [The runner](run.py) creates a fresh instance for each reload. The original-configuration restart reverses the calibration lean and draws new noise and gear positions. The seven changed conditions also change initial angle, surface and battery. Deployment lasts ten seconds each, independently. The supervisor in [Commission.h](src/Commission.h) additionally disarms at phase transitions, including after the final sample. A simulation job ends at that boundary.

## Physics and performance

[population.py](population.py) and the tables in inputs specify the draws. Bare body mass ranges from 0.4 to 14 kg, nominal center height from 0.07 to 0.62 m and wheel radius from 32 to 115 mm. Gear play spans 0.35–2°, encoder resolution 600–2,048 counts per revolution, drive lag 8–22 ms and nominal command delay 5–15 ms. The models include drivetrain friction, wheel slip, motor speed limits, changing battery voltage, voltage sag, rotor inertia, sensor bias and noise, quantization and 2–12% opposing motor gain deviations.

Seven deployments test an empty body, low load, high load, fixed off-center load, sliding load, a push and combined stress. Load mass ranges from 40 to 80% of the body mass when present. The sliding move lasts 0.48 s and the push lasts 0.10 s, starting at 3 s. Initial lean is 1–7°. Battery voltage is 82–99% of nominal before sag, inclination reaches ±1.5° and floor grip varies from 0.48 to 0.95 with a patch boundary. Combined stress uses grip 0.32–0.55, 68% torque, 83% free speed, 25% extra lag and 10 ms extra delay.

- [Reduced model](fast/Physics.h) uses a nonlinear inverted pendulum, an approximate yaw axis and separate motors and wheels. A coupled impulse solver handles sticking, sliding and gear clearance. Wheel normal loads are divided equally. This model omits roll and lateral drift.
- [Gazebo Harmonic](gazebo/main.cpp) uses DART with independent drive joints, gearbox clearance, spherical tire contact, a sliding mass and full body orientation. [ROS 2 Jazzy](gazebo/ros.cpp) transports timestamped measurements and commands in process. Independent lanes use the same nominal scenario order. Small differences from contact ordering are possible. The models assume functional sensors, correct axes and a working adapter. Neither covers the full electrical, thermal, tire-deformation or scheduling behavior of hardware.

A stop occurs if true pitch error relative to equilibrium or roll exceeds 35°, or displacement exceeds 3 m. A successful run must stay within 0.75 m and meet final-second RMS limits of 2° pitch error, 0.06 m/s speed and 0.10 m displacement. Yaw is measured separately. Because the 3D Lite telemetry uses placeholders for unavailable estimator internals, unused columns such as the floating-point load estimates must not be interpreted as Lite measurements.

Each deployment table includes a diagnostic rollout of every fitted candidate, including the rejected ones. Join to the corresponding qualification table and require approved=1 for the primary score. One denominator counts seven starts for each approved design. The other counts all seven scheduled starts for every design, giving zero successes to each failed calibration or release. These missing starts do not represent actual falls. Bootstraps are paired by whole design with 4,000 resamples, percentile intervals and no adjustment for multiple comparisons. Comparisons across different simulation engines are descriptive.

For the reduced model a separate timing test held the previous actuator requests every twentieth write, leaving estimator updates in place. The new approved sample passed 6,305/6,713 versus 6,317 with normal writes. A separate 0.5 ms physics integration test on the first 64 new designs passed 397/427 approved starts versus 398/427 with the standard 1 ms step. The policy and profile stayed the same.

## Files and reproduction

The group tags are new, fast and gazebo. Each id divided by seven with integer division gives the design index. The remainder gives the scenario, from zero through six. Modes 0, 1, 2, 3 and 6 mean cold adaptive, fixed reload, hybrid reload, fully adaptive reload and Lite reload. Modes 4, 5 and 7 mean active, passive and settling-only calibration. Mode 8 replays the previous adaptive workflow on the new designs. The earlier panels use [archived baselines](reference) with an independent check of their passive calibration acceptance sets.

- [summary.csv](results/summary.csv) contains both denominators, restarts and results for withheld candidates. [scenarios.csv](results/scenarios.csv), [comparisons.csv](results/comparisons.csv) and [fits.csv](results/fits.csv) give the breakdowns.
- The profiles folder contains fitted candidates, release evidence and separate approved files for each policy. A .diag record contains status, ticks, pitch and yaw update counts, the four estimates, four RMS measures and drive and turn pulse counts. A .release record contains ticks, direction, fault and sums of squares for pitch, angular rate, speed and travel.
- [export.py](export.py) generates C++ constants only for an approved profile with matching candidate bytes. An example command appears below. Its output is simulated data.
- The AVR tests use the 16 MHz ATmega328P, avr-gcc 7.3.0 and avr8js 0.21.1. The deployment probes replay 14 traces for the first two Gazebo robots, seven conditions each. The calibration replay takes the first 13 complete calibration traces. The combined replay also tests their validation sequences from the two signed releases. All 57,200 combined updates use the recorded samples with zero command expected at the three supervised stage boundaries. All 13 exports matched exactly. The emulator is an open-loop numerical and cycle replay. Static sizes come from separate Arduino AVR Boards 1.8.8 builds with link-time optimization. Stack is additional. Sensor drivers, interrupts, serial logging, fusion and real scheduling have not been timed. Never flash the BREAK probes.

Run these in the extracted folder with Python 3.12, NumPy, Bash and a C++17 compiler.

```sh
sha256sum -c results/core.sha256
sha256sum -c results/before_guard_runs.sha256
python3 export.py gazebo 0
bash tests/run.sh
python3 analysis.py
python3 report.py
```

To rerun the physics in an isolated subdirectory, use `bash replay.sh` with OpenMP and Docker. It builds the ROS 2 and Gazebo image if missing. Alternatively set GZ_CONTAINER to the name of a running container with the same environment. The script uses a new temporary folder inside that container. Leave several gigabytes of free space for the ROS image, especially on a Docker VFS filesystem. Results can vary across simulator and compiler versions. The script retains recorded AVR timing data until that separate replay is run.

To rerun the instruction and size tests, put the AVR toolchain on PATH. Supply the platform folder containing cores/arduino and variants/standard.

```sh
npm install --prefix avr --no-save avr8js@0.21.1
bash avr/run.sh cal adaptive compact lite native commission
bash avr/uno.sh /path/to/arduino-avr-1.8.8
python3 report.py
```

Lite uses -O2 for the fast build. The compact build uses -Os. The combined commissioning build uses -Os -flto -fno-inline -fno-ipa-cp -mcall-prologues -mrelax. These flags trade cycle cost for flash space. The code assumes an arithmetic signed right shift, two's complement and IEEE binary32. Recheck timing, size and input conversion on your own target.

## Follow-up on the Gazebo restart failure

Design 32 passed validation from both sides. At restart it had 0.799 kg body mass, 444 mm center height, 68.3 mm wheel radius, about 1.08° gear play and a 10 ms delay. The Lite controller first warned at 1.51 s, then crossed 35° of pitch error at 1.725 s. Its initial lean was about −3.25°.

[diagnose.py](diagnose.py) tested this selected design with the original fitted profile and initial lean at five initial gear positions crossed with seven noise seeds. One of the 35 pairs is the original failing combination. The same pairs were used for all four controller variants. Lite, floating-point hybrid and fixed control failed at the same nine combinations. Fully adaptive control passed 35/35. Lite passed 3/7 at the original initial gear position, 7/7 at −0.95, 7/7 at −0.45, 3/7 at 0 and 6/7 at +0.95. Gear position is normalized within the backlash gap. [Raw diagnostic results](results/robot32.csv) are separate from the primary comparisons. This selected case suggests sensitivity to which coefficients keep adapting. It does not isolate an individual parameter or estimate the population failure rate.
