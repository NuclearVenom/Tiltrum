# Tiltrum 0.5.0 • Driving while balancing

Read [the four-page report](locomotion.pdf) or open [the offline HTML explorer](locomotion.html) in a browser. On page 3, change simulator, route or load to inspect 120 recorded paths. The example is always design 0 in its own test panel. [Tiltrum/README.md](Tiltrum/README.md) describes commissioning, the runtime interface and the bench protocol.

## Main result

A one-float stationary calibration supported short, low-speed maneuvers on previously unseen designs. Tracking, successful stopping and obstacle traversal remain distinct constraints. The test provides no assurance of safe operation on an individual robot.

| Endpoint | Reduced model | ROS 2 Jazzy and Gazebo Harmonic |
|---|---:|---:|
| Designs with a candidate fit | 307 / 320 | 20 / 20 |
| Designs with both release checks passed | 295 / 320 | 20 / 20 |
| Primary starts completed without a stop | 17,337 / 17,700 (97.95%) | 1,140 / 1,200 (95.00%) |
| All motion criteria passed | 15,535 / 17,700 (87.77%) | 980 / 1,200 (81.67%) |
| Conditional 95% design bootstrap interval | 86.72–88.79% | 74.92–87.42% |
| Full passes per assigned start, including inability to calibrate | 15,535 / 19,200 (80.91%) | 980 / 1,200 (81.67%) |
| Designs passing all 60 primary starts | 10 / 320 | 0 / 20 |

The 25 reduced-model designs without a qualified profile have 1,500 unrun assignments. The unconditional calculation scores those assignments as failures. The fit logs contain general simulation outcomes, while the presence of a ready length candidate and both release checks determine qualification. No robot gets a replacement draw.

There were 363 distinct early stops in the reduced panel. Software faults occurred in 359 starts and the physical evaluation bound was crossed in seven, with three overlapping. Gazebo had 59 software stops and one physical stop. These are start-level events. The simulation ends at a stop and cannot say whether an actual chassis would fall afterward. Completed trials missed one or more motion goals 1,802 and 160 times, respectively. Misses can reflect travel, delay, precision or settling.

The two held-out panels use different designs. Percentages describe performance in each panel. They cannot separate simulator effects from sampling variation. The 95% intervals use 10,000 percentile bootstrap resamples of chassis, preserving their repeated routes and loads. They describe only sampling variation under the draw model. They exclude simulator error, selection of the design family and future hardware variation. With 20 Gazebo designs the uncertainty is considerable. No moving baseline or ablation tested whether adaptation alone caused an improvement.

## Controller and deployment

- Commission the unloaded robot using the existing guarded length fit for 10 s and independent +3.5° and −3.5° validation releases of 6 s each. Each new deployment uses only its own approved four-byte effective pitch length. The motor response, observers and steering state restart. No true mass, load location, vehicle identifier, simulator pose, slope or route identifier is available to the feedback law.
- `src/Motion.h` runs at 200 Hz. The reference ramps toward requested forward speed and yaw rate. Integrated travel and heading errors are bounded before quantization. Acceleration assistance adds a limited pitch correction during transients. `src/Lite.h` predicts drive saturation and backlash, preserves the common balance demand and assigns the remaining output range to differential effort.
- The steering estimator uses eight-sample windows of measured yaw-rate change and filtered left/right command difference. It updates under excitation with consistent signs and limited slip. A bounded steering integral corrects sustained error. The supervisor uses predicted reserve, estimated slip, pitch, previous effort and warning state to limit acceleration and steering, or hold a zero target. This is an empirical governor. It has no obstacle sensor, advance knowledge of a step or formal stopping guarantee.
- Call `begin` while supported with a valid, verified length. Refresh `request(v,w)` only on new information. A dropped command expires after 30 control intervals. `brake()` ramps to zero while balance remains active. Passing false for sensor health or exceeding an absolute plausibility limit latches a fault and returns zero. A command timeout cannot detect a stalled CPU. An independent hardware watchdog, power cutoff, rated catch fixture, current limits and fresh measurements are essential. Follow the full library guide before any bench work.
- The experiment intentionally tested every payload on every qualified chassis to measure performance outside earlier stationary recommendations. It did not run the optional loaded proof or supply a center-of-mass estimate to the motion governor. A secondary summary groups payloads by the previous mass limit alone. It is not a validation of a combined safety system. For physical testing, keep mass limits, loaded verification and trajectory-specific checks as separate prerequisites.

## Experiment design

| Group | Seed | Draws | Lower-torque stratum | Purpose |
|---|---:|---:|---:|---|
| dev | 10519311 | 96 | 32 | Reduced development only |
| test | 88120645 | 320 | 96 | Reduced holdout |
| gztest | 17394570 | 20 | 6 | Gazebo holdout |

The development set had 88 qualified designs. Its 5,280 motion starts are excluded from all test figures. The independent draws were checked on mass, bare height, radius of gyration, wheel radius and wheel mass. No chassis matched across these panels or the earlier capacity and loaded-stability panels checked in this workspace. See `results/independence.txt`. The study includes the frozen source and input manifests. The stress runs were added separately after the primary protocol, with unchanged firmware.

Both engines advance five 1 ms physics steps per 5 ms command. Bare body mass spans 0.4–14 kg, bare height above axle 0.07–0.62 m, radius of gyration 0.35–1.15 times height and wheel radius 32–115 mm. Combined wheel mass is 13–32% of body mass. Total nominal torque divided by body weight times wheel radius spans 0.36–1.30 in the standard distribution and 0.36–0.52 in the weak stratum. They overlap. Per-side torque factors are 1 ± a with opposing signs, where |a| ranges from 2% to 12%. Other draws include drivetrain lag of 8–22 ms, motor saturation and voltage sag, 0.35–2° gear clearance, encoder quantization and scale error, motor-side or wheel-side encoders, inertial sensor noise and bias, 5–15 ms delay, floor friction parameters, surface transitions and rolling loss. The initial lean magnitude is 1–4°. See population.py, panels.py and the input CSVs for all draws.

Gazebo Sim 8.16.0 ran headless with the default DART physics engine. Independent shafts, constrained clearance joints, spherical wheel contacts, a composite body or driven sliding joint and generated floor geometry evolve in 3D. The controller exchanges synchronous in-process ROS 2 messages. There is no simulated network jitter. The reduced model uses nonlinear pitch, translation and approximate yaw with an impulse solver for drive clearance and tire slip. It follows a local wheel-center tangent over obstacles without roll, flight or collision impact. Floor coefficients are implemented differently. Compact loads and idealized rigid contacts do not model wide, deforming tires or liquid cargo.

### Five paired payload configurations

Empty mass includes both wheels. Each robot gets an empty condition, matched low and high centered masses uniformly drawn from 20–55% of empty mass at 0.65 and 1.75 times bare height, then matched fixed-offset and sliding masses of 15–35% at 1.15 times bare height. Their final fore/aft offset is ±12–25% of bare height. The slide begins centered at 3 s and follows a smooth 0.48 s transition. The fixed-offset case starts displaced. Each route holds its initial lean, nominal battery, friction patch, backlash draw and noise seed across loads.

### Twelve primary tasks

Each fresh start has 2 s to settle before the motion request. Trials last 10 s, except the 12 s circle and 16 s figure eight. The reference integrates requested velocity and yaw rate without the controller's safety adjustments. All positions and angles for scoring come from simulator truth after each step.

| ID | Task | Request or terrain |
|---:|---|---|
| 0, 1 | Forward, reverse | ±1 m at up to 0.25 m/s |
| 2 | Controlled brake | Ramp to 0.40 m/s, request zero at 5 s |
| 3, 4 | Pivots | +90° and −180° in place |
| 5 | Moving turn | 1.04 m with a −90° bend |
| 6 | Circle | 1.44 m, one full turn |
| 7 | Figure eight | 2.16 m, two opposite full turns |
| 8, 9 | Uphill, downhill | 1 m on matched 1.5–4° grades |
| 10 | Rounded bump | 1 m over a cylinder cap at 0.58 m, height 6% of wheel radius |
| 11 | Square sill | 1 m over a 0.15 m long box starting at 0.52 m, height 9% of wheel radius |

### Scoring

Completion requires the full duration without a controller fault or a physical evaluation stop. The latter occurs above 35° pitch error from instantaneous equilibrium, 35° roll or 3 m radial displacement. Software cutoffs are documented in the library guide.

A full pass requires completion plus at least 70% signed progress on travel tasks. The two pivots require at least 78° and 168° of rotation respectively. The figure eight must reach 330° of unwrapped heading. Obstacle tests require an x position beyond 0.84 m and peak axle rise in the obstacle zone of at least 2.5% or 4% of wheel radius. This is a crossing proxy. Some runs crossed and subsequently stopped. Braking requires at least 0.26 m/s at the trigger, no more than 0.34 m peak forward overrun from the trigger position, and a 250 ms interval below 0.06 m/s starting within 1.8 s. The brake time reflects the start of that interval. Code 99 means it was never detected.

Final distance and absolute unwrapped heading errors must be ≤0.20 m and ≤12°. RMS errors after the initial two seconds must be ≤0.18 m, 16°, 0.15 m/s and 0.55 rad/s for path, heading, forward speed and yaw rate. Over the final second, RMS equilibrium pitch error must be ≤2.5°, planar speed ≤0.075 m/s and yaw rate ≤0.22 rad/s. These are study thresholds, not rated safe limits. The score is a conjunction. See Mission.h for the exact reference and conditions and assess.py for an independent check from exported metrics.

### Additional stress runs

These add 4,425 reduced and 300 Gazebo starts, using the same robots, loads and matched route conditions. They do not enter the 12-task rates. The reversal replaces task 0 with two opposite 0.48 m trapezoids at 0.24 m/s. It requires at least 0.336 m outbound and 0.336 m back from maximum excursion. Lost command replaces task 2's brake with silence at the same instant and checks the timeout status. The same braking criteria apply from the loss instant. Push in bend repeats task 5 with a 100 ms longitudinal force starting at 3 s, signed by design parity and with impulse magnitude equal to loaded mass times 0.18 m/s. The external push and sliding load can coincide. See stress.py for the separate test harness.

## Files and reproducibility

The study ZIP contains source, full panel inputs, profiles, all per-start metrics, extracted example time histories, AVR replay fixtures, logs, reports and checksums. It omits compiled binaries, temporary SDF batches and full-rate histories for every start. Work in a fresh copy. Reruns replace results, and calibration expects empty scratch folders.

- `inputs/{group}_motion.csv` identifies every assignment by `id = 60 * design + 12 * load + task`. Load order is Empty, Low, High, Offset and Sliding. Link the same ID in `results/{group}_motion.csv` for the outcome. The stress CSVs reuse IDs with a different command or push for tasks 0, 2 and 5. Reconstruct their inputs under build/stress with `python3 stress.py`.
- `results/summary.csv`, `breakdowns.csv`, `paired.csv`, `designs.csv`, `braking.csv`, `stress.csv` and `errors.csv` give the aggregate results. `criteria.csv` counts overlapping missed targets among completed trials. The mass tier uses the previous limit with empty grams rounded down and load grams rounded up. The timing and distance quantiles are for completed trials. Dwell-time quantiles omit the 99 sentinel.
- `guard_pct` is the fraction of ticks with reduced demand or steering clipping expressed as a percentage. `yaw_scale` is the final steering gain multiplier. An endpoint different from 1 records an adaptation. It does not measure the benefit of adaptation. `min_margin` is the lowest internal reserve estimate. `physical_stop` and `fault` can coincide. Headings in poses and raw final/goal headings are radians. Peak, terminal and RMS angle errors in score CSVs are degrees. Rates use rad/s. Positions, speeds and time use m, m/s and s.
- Each profile archive includes the approved binaries at `profiles/{group}/single/approved/{design}.bin`. Their four bytes are little-endian IEEE binary32 metres. These values belong only to synthetic robots. Keep your own commissioning and deployment separate.

### Check the existing evidence

Use a Linux environment with Python 3, NumPy and pandas. This study used NumPy 2.3.5 and pandas 2.2.3. The optional report builder also uses Jinja2, Playwright for Python and a local Chromium binary. The existing HTML and PDF are self-contained.

```bash
sha256sum -c --quiet SHA256SUMS
python3 assess.py
python3 stress_summary.py
bash tests/check.sh
python3 report.py    # optional
```

### Re-run the simulators

Use Bash, C++17 with OpenMP, Docker and the Python environment above. Use a fresh extraction without a build directory. The shipped input files are sufficient. To regenerate them first, use `python3 panels.py dev test gztest` and check the panel manifest. Start with the reduced runs, then the ROS container. The container name below refers to a new instance for this study. The runner uses synchronous headless simulation and does not need a desktop.

```bash
sha256sum -c --quiet results/panels.sha256 results/frozen.sha256
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
bash calibrate.sh dev test
bash move.sh
bash traces.sh
bash stress.sh fast

docker build -t tw-motion:jazzy-harmonic .
export GZ_CONTAINER=tw-motion-replication
docker run -d --name "$GZ_CONTAINER" --shm-size=256m tw-motion:jazzy-harmonic sleep infinity
bash gzstart.sh
bash gzmove.sh
bash stress.sh gz
python3 assess.py
python3 stress_summary.py
bash gzfinish.sh
docker stop "$GZ_CONTAINER"
docker rm "$GZ_CONTAINER"
```

The Dockerfile uses the current Jazzy packages, so exact package versions can change. See results/ros.txt. Contacts, library versions, thread scheduling and compiler floating-point behavior can change marginal results. The re-analysis of the supplied data is distinct from rerunning the physics. The optional trace script replays the first reduced design and checks that additional recording leaves all 60 original metric rows unchanged.

### Arduino and timing

Use Arduino AVR Boards 1.8.8, avr-g++ 7.3, a 16 MHz ATmega328P target, Node.js and avr8js 0.21.1. Put the AVR binaries on PATH and use a folder containing cores/arduino and variants/standard for the board package. Installing the separate library ZIP via the Arduino IDE is sufficient for building its examples. For the complete simulation-side checks run the following from the study root.

```bash
npm install --no-save avr8js@0.21.1
bash avr/uno.sh /path/to/arduino-avr-boards
bash avr/verify.sh
```

The separate Motion replay sketch uses 16,916 bytes of flash and 193 bytes of static RAM. The application link harness in avr/motion_link.cpp includes the Arduino core, a mass check, external approval flags and placeholders. It uses 21,644 of 32,256 application flash bytes and 253 of 2,048 SRAM bytes before stack or other code. Commissioning is a different sketch and uses 31,614 flash bytes. Do not combine all sketches into one Uno image.

The instruction-level timing probe runs six recorded starts from reduced test design 0, covering braking, a figure eight, a sill, a loaded circle, a sliding pivot and an uphill run. It counts command handling and feedback computation without serial I/O, interrupts, sensing or motor drivers. The motion object occupied 183 bytes. Observed stack depth reached 302 bytes in this probe. Median, 99th-percentile and maximum times were 1.262, 1.446 and 1.586 ms respectively. All 27,200 motor outputs matched the host. This is an observed execution sample, not a worst-case bound. A separate UART replay exercised 2,000 ticks of the compiled sketch and stale commands, NaN input, latched failure and disarm. The host guard tests cover limits, combined requests and continuous encoder yaw beyond a full turn. No hardware was connected.
