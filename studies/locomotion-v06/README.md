# Tiltrum 0.6.0 • Paired locomotion study

The archive contains the revised control library, the preceding MotionDrive implementation, both simulation runners, the frozen protocol and parameter seeds, per-start metrics for both versions, the profile archives, active guard tests and the AVR probe. The report and stand-alone Arduino library are also available separately. The study tests short, low-speed motion of two-wheeled inverted pendulums. There were no physical tests.

## Reading the results

- **results/summary.csv** counts chassis before and after qualification. The denominator for regular comparisons is all qualified starts, including early stops. The assigned-start rate also counts every unavailable trial from rejected designs as unsuccessful.
- **results/paired.csv** stores matched comparisons. In primary and stress rows A is 0.5.0 and B is 0.6.0. In preview rows A is 0.6.0 with no cue and B is 0.6.0 with a map cue. The ablation row compares 0.6.0 with its extra residual correction disabled (A) and enabled (B). These supplementary experiments do not enter the primary rates. A gain is a former failure that passed and a loss is the reverse.
- **results/matrix.csv** covers all 60 combinations of load and task. **results/designs.csv** compares the number of successes per approved chassis. **results/criteria.csv** counts overlapping violations among completed trials. **results/independence.txt** records the prior-panel checks against the existing project archives.
- For the remaining CSVs, **test** denotes the reduced model and **gztest** denotes ROS 2 with Gazebo. The raw tables use old_motion and new_motion for the main arms, old_stress and new_stress for the secondary commands, mapped for a known sill at the primary location, varied and varied_mapped for the position sensitivity test, and without for the sliding-load ablation.
- The ID is 60 × design + 12 × load + maneuver. Load indices 0–4 are empty, low centered, high centered, fixed offset and sliding. The 12 task indices are listed below. Link each row to the generated input with the same ID. The signed coordinate in results/*_edges.csv is the front of the obstacle. The supplied waypoint is the front plus the signed map error. Only the three preview files change the input geometry or add a cue. The stress and ablation files use subsets of task IDs.
- All linear units are SI. Heading, final pose yaw and reference pose yaw are radians. Heading errors, turn excursion and pitch and roll errors reported in score columns are degrees. guard_pct is the percentage of ticks marked limited. The physical stop flag and the controller fault can overlap. A triggered limit ends a trial. It cannot determine whether the physical robot would have fallen afterwards.

## What changed

The stored profile remains the effective pitch length, one binary32 value. Each release resets the drive and steering estimators. Original.h is the exact version 0.5.0 MotionDrive header. The only change in the shared Lite.h is an accessor for an existing residual. The same six inputs drive both controllers at 200 Hz. The controller receives fused pitch, pitch rate, wheel travel speed, signed distance, yaw rate and unwrapped differential encoder angle. Primary trials never reveal the payload, route, obstacle coordinates, floor, chassis parameters or ground-truth state to either version.

1. **Braking.** Calibrated length sets the initial slope cap and taper rate. The controller reduces the retained distance target during a stop and selects a minimum change on entry to prevent a lingering reference. Braking leaves the pitch loop active. No speed target proves a stopping distance. The validity timeout is unchanged at 30 ticks. Unlike a hardware watchdog it cannot detect a stalled loop.
2. **Payload compensation.** The existing drive observer compares velocity change plus calibrated length times pitch-rate change against the estimated tilt contribution. A filtered difference between its early tilt estimate and slow equilibrium trim now adds at most 0.04 rad of correction. It responds to external loading and can also respond to sensor bias or grade. It does not identify the cargo geometry. The separately reported exploratory ablation changes one statement, disabling that additional correction on all sliding-load cases. This isolates the term within 0.6.0.
3. **Sill response.** A rapid loss of encoder speed and simultaneous rise in pitch rate can apply 0.027 rad of bounded assistance for at most 35 ms with a 400 ms refractory interval. A separate planSill function accepts an externally approved encoder coordinate. Its bounded approach adjustment can increase speed. The experiment models a preplanned estimate with error, without a perception system. It does not test false positives, collision avoidance, stair climbing, arbitrary step heights or autonomous mapping.

A prior position calibration or mass recommendation cannot establish safe motion. Use the independent loaded-stability check for actual deployments. For diagnosis the study deliberately tested all five loads on all qualified designs, even beyond prior stationary recommendations. The firmware never uses true mass or true center of mass for motion control. The full Arduino interface and conditions for cancelling the optional cue are in Tiltrum/README.md.

## Methods

The development panel used 96 previously generated reduced-model designs. It was separate from this study's fresh test panels. Heuristic development included comparing braking ramps, residual smoothing, filtering, contact-response thresholds and mapped approach strength. The original scoring code was preserved. The revised controller was frozen before running its held-out comparisons. The treated designs were unseen within the same synthetic family. No claims about entirely new vehicle families follow from these random samples. No new calibration values were fitted using any travel outcome.

Two test panels with different seeds were drawn once. The reduced test used 320 designs, including 96 from the lower-torque stratum. Gazebo used 20, including six from that stratum. The nominal torque / (bare-body weight × radius) ranges were 0.36–1.30 for standard and 0.36–0.52 for lower-torque draws, so the ranges overlap. The unloaded fit lasts 10 s with two signed 6 s validation releases at ±3.5°. Failed fits do not publish candidates. A qualified robot supplies one identical profile for all its trials in both controller arms, within its own simulator. There is no pairing across simulators.

Body mass, height above the axle and wheel radius range over 0.4–14 kg, 0.07–0.62 m and 32–115 mm respectively. The model includes opposing motor mismatch of 2–12%, voltage loss and sag, motor lag, saturation, drive clearance of 0.35–2°, drag, delayed feedback of 5–15 ms, encoder quantization and scale errors, sensor bias and noise, traction variation, floor transitions and rolling resistance. Both simulators advance five 1 ms physics steps per command. The reduced model uses coupled wheel friction and drive-clearance impulses and an approximate wheel-center tangent at obstacles, without collision impact or dynamic roll. Gazebo Sim 8.16.0 uses the default DART physics engine, independent shafts and clearance joints, spherical wheel contacts, rigid floor and obstacle geometry, a composite body or driven payload rail, and a synchronous in-process ROS 2 Jazzy controller. Both simplify tire deformation, cargo dynamics and sensors. Speed and disturbance timing are scripted. The tests do not simulate arbitrary network jitter, embedded scheduling failures or continuous travel.

Low and high centered cases share a payload equal to 20–55% of empty mass at 0.65 and 1.75 times bare-body height. The fixed-offset and sliding cases use identical loads of 15–35% at 1.15 times bare height and a signed final displacement of 12–25% of that height. The slide starts centered and moves from 3.00 to 3.48 s. Empty mass includes both wheels. The design, initial tilt, sensor seed, nominal voltage, grip and backlash draw are paired within task across payloads.

### Commands and scoring

Each start has 2 s to settle before a motion request. Runs last 10 s except for the 12 s circle and 16 s figure eight. Mission.h integrates the unmodified command and evaluates world motion independently of adjustments by the controller.

| ID | Request |
|---:|---|
| 0, 1 | 1 m forward and in reverse at up to 0.25 m/s |
| 2 | Ramp to 0.40 m/s, issue a brake at 5 s |
| 3, 4 | Pivots through +90° and −180° |
| 5 | 1.04 m with a moving −90° bend |
| 6, 7 | 1.44 m circle and 2.16 m figure eight with opposite full turns |
| 8, 9 | 1 m uphill and downhill on 1.5–4° grades |
| 10 | Cylinder cap at 0.58 m, height 6% of wheel radius |
| 11 | Square sill at 0.52 m, 0.15 m long, height 9% of wheel radius |

A full pass requires the complete duration without a controller fault, pitch error or roll beyond 35°, or movement beyond 3 m radius. The firmware also rejects unhealthy and out-of-range sensor readings. The software pitch bound is 0.52 rad. A completed trial must achieve at least 70% signed travel or a pivot excursion of 78° or 168°. The figure eight must reach 330° in accumulated heading. Crossing requires travel beyond 0.84 m and sufficient axle rise inside the obstacle window, 2.5% or 4% of wheel radius respectively. Crossing alone can precede a fall or a tracking failure.

The brake must start at ≥0.26 m/s, overrun by ≤0.34 m and reach a 250 ms interval below 0.06 m/s beginning within 1.8 s. The time column reports the beginning of that interval. A value of 99 indicates it never occurred. The peak forward excursion is measured relative to the trigger position. The endpoint error is measured relative to the requested final position and can be much smaller after a rebound.

All routes also require final position and unwrapped heading errors ≤0.20 m and 12°. After initial settling, RMS errors must be ≤0.18 m, 16°, 0.15 m/s and 0.55 rad/s for position, heading, speed and yaw rate. Final-second RMS equilibrium pitch error, planar speed and yaw rate must be ≤2.5°, 0.075 m/s and 0.22 rad/s.

The supplemental reversal replaces the first task with opposite 0.48 m segments and requires at least 0.336 m travel each way. Lost command replaces the brake request with silence, retaining the trigger time and the same stopping requirements. A separate moving turn adds a signed 100 ms push at 3 s, with impulse equal to loaded mass times 0.18 m/s. Preview tests keep the square sill shape and scoring fixed, first at 0.52 m and then at a location sampled uniformly from 0.46 to 0.635 m. A uniform map error of ±40 mm is added on top of encoder errors.

### Statistics

compare.py recomputes all primary, supplementary and ablation pass flags from the exported metrics. It checks assignment order, qualification and drive bounds. Continuous comparisons use both-completed pairs, further restricted to runs reaching dwell on both sides for braking time. Pass and early-stop counts retain all qualified starts. The bootstrap draws whole robot designs with replacement 10,000 times, computes the paired pass-rate change per draw and reports percentile intervals. No trial-level independence is assumed. Subgroups overlap. Confidence intervals are descriptive, without adjustment for multiple comparisons. The sample captures only chassis variation under these distributions. A transfer to hardware requires separate experiments.

## Reproduction

This archive is self-contained for analysis. It includes source, seeds, raw trial metrics and the approved profile archives. The full inputs and AVR fixtures are regenerated from the specified seeds. Compiled binaries, full-time sensor histories, Docker images, pose examples and intermediate SDFs are omitted. Unpack the study in a writable directory. Work in a fresh extraction for each full rerun. SHA256SUMS covers the archived evidence. Simulation commands will replace outputs.

### Validate and re-analyze

Use Bash, g++ with C++17 and OpenMP, Python 3 with NumPy 2.3.5 and pandas 2.2.3. The optional view.py report builder needs Jinja2, Playwright for Python and Chromium on PATH. Use the included CSVs directly to avoid those optional dependencies.

```bash
bash verify.sh
python3 view.py
```

verify.sh regenerates inputs and the supplemental harnesses, checks them against stored hashes, checks the approved profiles, recomputes all endpoint flags and summaries, runs the host guard tests and verifies the archive checksums again. independent.py records a separate comparison with older study ZIPs that were available in the original workspace. Those historical archives are not required for the checks above.

### Full simulator run

Start in a fresh extraction with Docker available. Calibration creates the profile folders and must start with an empty build/cache. The special old and new labels are version selectors. Run these sequentially, reusing the same Gazebo container and directories for both arms. The controller version and mission/input hashes are recorded. The container holds only temporary simulator artifacts. Keep the disposable study container separate from production ROS applications. Docker package versions, compilers and contact numerics can affect exact reproduction.

```bash
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
python3 panels.py test gztest
sha256sum -c --quiet results/panels.sha256 results/frozen.sha256
bash reduced.sh old
bash reduced.sh new
bash edge_runs.sh fast
bash without_load.sh fast

docker build -t tw-revision:jazzy-harmonic .
export GZ_CONTAINER=tw-revision-lab
docker run -d --name "$GZ_CONTAINER" --shm-size=256m tw-revision:jazzy-harmonic sleep infinity
bash gaz.sh old
bash gaz.sh new
bash edge_runs.sh gz
bash without_load.sh gz
python3 audit.py
python3 compare.py
bash reset_container.sh
docker stop "$GZ_CONTAINER"
docker rm "$GZ_CONTAINER"
```

### Arduino validation

Use Arduino AVR Boards 1.8.8, avr-g++ 7.3 on PATH, Node.js and avr8js 0.21.1. The board folder must contain cores/arduino and variants/standard. Run the commands below from the extracted study root. The separately installable ZIP contains the same public headers and bench examples.

```bash
mkdir -p build/cache
tar -xzf dev_profiles.tar.gz -C build/cache
python3 panels.py dev
bash fixtures.sh
npm install --no-save avr8js@0.21.1
bash avr/uno.sh /path/to/arduino-avr-boards
bash avr/verify.sh
```

The deployment link harness includes a mass gate, map option and placeholder inputs. Its 24,008 bytes of flash and 296 bytes of static RAM include the Arduino core, but exclude application code and added drivers. The 221-byte object is included in static RAM. The commissioning and motion applications must be built separately. The AVR probe replays seven records from development design 0 covering a brake, figure eight, square sill with and without a cue, loaded circle, pivot and uphill run. It tests controller instructions only. Observed timing and stack in results/avr_motion.json are sample measurements, not worst-case bounds. The separate serial-sketch replay tests UART communication, freshness, NaN rejection, fault latching and disarm. The serial bench is unsuitable for real-time motor control.

Before driving, implement and measure real sensors, interlocks, voltage and current limits, independent power shutdown and a hardware watchdog. Use a rated catch fixture. Do not transfer synthetic profiles into a real robot. A zero command cannot keep an unpowered inverted pendulum upright.

## Safety findings and isolated regression

The improved aggregate success rate does not imply fewer unsafe cases on every chassis. In Gazebo, primary early stops increased from 67 to 72 and the count of physical evaluation limit violations increased from zero to two. All five net additional stops can be accounted for by the six extra unannounced square-sill stops and one fewer stop elsewhere. On the 52 new unannounced sill stops, at least one wheel reached full command in 48 trials. That observation does not establish the mechanism of each failure. The reduced model improved on the sill, but early stops outside that route increased from 14 to 27. Physical evaluation bounds were crossed on four starts versus two previously, including overlaps with sensed faults. Keep these separate from tracking failures.

One particularly fragile design deserves attention. Reduced design 138 had a bare height of 0.596 m and a high-mounted mass of 1.54 kg on a 2.93 kg empty chassis. All 12 high-load attempts on that robot stopped early under 0.6.0. The old controller completed them but passed none. After the main evaluation, diagnose.sh reran this design with the extra tilt correction disabled, the wheel slowdown pulse disabled, or both disabled. Removing the tilt correction eliminated the 12 stops. Removing only the pulse left all 12. No tested variant passed these high-load tasks. These are diagnostic interventions on a known failure. They are excluded from all held-out scores. The previous stationary mass recommendation alone would not have screened this load out. The optional loaded proof was not run in this locomotion experiment. This finding argues against adopting 0.6.0 as an unattended controller.

Run bash diagnose.sh after the reduced steps to regenerate the additional rows in results/case138* and results/high_case.csv. The host guard suite is included in verify.sh. An optional bash tests/sampled.sh after the reduced runs compiles with the undefined-behavior sanitizer, reruns one payload per design across all 12 tasks and compares the metrics byte for byte.

## Interpreting the isolated sliding-load test

With all other 0.6.0 changes held fixed, enabling the extra tilt correction raised passes from 2,657 to 2,875 of 3,516 in the reduced model. The gain was 6.20 percentage points with a 95% interval of +5.26 to +7.17 points from resampling whole chassis. In Gazebo, the count rose from 158 to 165 of 228. That gain of 3.07 points has a wider interval of −0.88 to +7.02 points. It includes zero. The Gazebo data alone leave the independent benefit of this correction uncertain. These exploratory results describe the sliding load only.
