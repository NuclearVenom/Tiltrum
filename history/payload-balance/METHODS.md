# Methods and reproduction

## Simulation panels

This study compares the previous adaptive yaw controller with two updates. The first adds an observer for changes in the required balance angle and schedules pitch recovery according to effective drive authority. The second keeps those changes, adds a progressive startup limit and moderates the use of encoders and drive commands when the gyro and differential wheel travel disagree.

| Panel | Cases per controller | Source and role |
|---|---:|---|
| First test | 700 | 100 fresh designs with seven scenarios each. The payload and recovery code was frozen before evaluating it. |
| Prior designs | 700 | The 100 designs used as the fresh panel of the previous yaw study, now reused for a regression check. |
| Component tests | 200 | Sliding cargo and combined stress from the first test. Each component was enabled separately. |
| Confirmation | 700 | A second independent draw of 100 designs. Compares the previous controller with the complete version including traction protection. |
| Planar | 10,752 | 1,536 independent designs with equal motors and varied timing of the cargo movement. This tests the pitch changes in a separate model. |

The first test and confirmation use different designs. Compare each version against its paired baseline. Differences across panels also reflect the robot draw. A controller instance is reset between scenarios. The old design regression uses the archived 700 adaptive yaw rows in [reference/unseen.csv](reference/unseen.csv). Those cases used alternating lanes in a previous eight-lane batch. Layout and floating-point contact sensitivity can affect close outcomes. In both fresh Gazebo comparisons the two versions used identical seven-lane layouts. The component tests packed four moving-load cases with two versions each into eight lanes. Small differences relative to the seven-lane runs should be treated cautiously.

The experiment ran 3,900 scored Gazebo trials, including 700 baseline and 700 updated runs on the first panel, 700 updated runs on the prior panel, 400 single-component runs and two sets of 700 on the confirmation panel. Diagnostic runs, AVR replays and exploratory candidate tests do not count in those denominators.

### Development and freeze points

The first controller was selected on separate planar development draws of 720 and 560 designs with seven scenarios each, seeds 1962303 and 9921812. Candidate comparisons used the earlier pitch model and a mix of ordinary and difficult trials. Gains were searched with randomized populations and checked across all scenarios. More aggressive responses to sustained high effort increased failures. The retained coefficients are in the header. Core [unit tests](results/tests.txt) also check the offset sign, tracking after a reversal, reset, mirror symmetry and allocation bounds.

The first fresh panel (seed 39087123) was generated without examining its test outcomes during gain selection. The previous policy ran in a separate binary while the first version was being developed. The controller file was hashed before scoring. Afterward, inspection of early failures showed some severe wheel slip. This motivated a second version. Short runs on selected slipping cases and startup sweeps on development data informed its startup and slip limits. Those short runs are exploratory. The first panel therefore cannot serve as an independent evaluation of the traction change. The confirmation panel uses seed 83907281. The motor imbalance seed is the design seed plus one in each panel. Neither version receives the seed or the scenario identifier. [Payload header digest](results/controller.sha256) and [traction header digest](results/traction.sha256) identify the evaluated code.

The supplementary planar study uses seed 6027839 and timing seed 6027840. The existing planar drivetrain accounts for contact, drag, gear clearance, motor lag, reflected inertia and quantization. It runs at 1 ms with pitch commands every 5 ms. It uses the same pitch code as the first version. The cargo motion start is uniform from 2 to 5 seconds, and the duration is uniform from 0.30 to 0.90 seconds. A scheduled shove still occurs at 3 s where applicable. Each controller receives identical draws. The model omits lateral motion, yaw and left-right mismatch. Its results are reported separately.

## How the controller works

Both standalone headers include the prior adaptive pitch and yaw logic. Use one header in a firmware project. The two files share type names. They contain no dynamic allocation, ROS dependencies or platform I/O. Inputs at 200 Hz are fused pitch, pitch rate, estimated forward speed, encoder travel, body-Z gyro rate and differential encoder angle. The last input is right travel minus left travel divided by the wheel track. Positive pitch leans forward. Positive drive moves forward. All quantities use radians, seconds and meters. Begin supported near vertical with both wheel origins zeroed and a calibrated IMU.

### Payload motion

For rolling near upright, a change in wheel speed plus the estimated effective length times a change in pitch rate approximately cancels the response to motor torque. Over a 30 ms block the residual can be expressed in radians of additional balance offset. The model uses

    measured offset = 4.75 × (change in speed + estimated length × change in pitch rate) − pitch

The factor 4.75 approximates the reciprocal of effective gravity integrated over that interval. Actual geometry is unknown. The effective length and motor response are learned continuously by the existing controller. Wheel speed comes from the 30 ms encoder difference and pitch rate is averaged over a matched window. Innovations are clipped before a two-stage low-pass observer updates the estimated offset. The rate estimate is the filtered angle change divided by 0.03 s. Both quantities feed a bounded pitch correction. A slower term adjusts the integral trim to reduce persistent error.

This is an estimate of the fore-aft **balance effect** of payload motion. The same measurements can be influenced by grade, IMU bias, wheel slip or a push. They cannot uniquely identify cargo mass, exact rail position, or an external force. The observer is deliberately slow enough to attenuate gear impacts, which delays the response to fast shifts. The simulator knows the physical reference only for scoring.

### Weak motors and torque priority

The product of estimated pitch response and effective length is a proxy for acceleration authority. A filtered weight increases as the product falls below about 10.4 m/s² per unit drive. The recovery controller increases emphasis on body lean and reduces position and velocity tracking in proportion to that weight and the existing recovery pressure. It applies a bounded correction before the backlash and motor-saturation predictor. The controller never receives the actual rated torque or the evaluation bin.

The yaw controller still estimates separate effective yaw responses, integrates body-Z rate with bounded encoder correction and limits steering to the unused drive range. Left and right requests are u − d and u + d with |d| ≤ 1 − |u|. This preserves the average common command at the allocator. The upper-level traction limit may reduce u first. Real wheel torque can differ because of friction, voltage, quantization, motor mismatch and the torque-speed envelope.

### Extra traction protection

The confirmation version watches changes in encoder yaw relative to integrated gyro yaw. A rapid disagreement can indicate unequal wheel slip. It reduces the contribution of an implausible encoder speed in the direction of the previous drive, attenuates steering and reduces the drive ceiling temporarily. The pitch observer is given the capped command. The initial normalized common-drive limit is 0.20. It normally rises by 0.045 per 5 ms, with a larger increment if the body continues tipping. This is a heuristic. Shared slip of both wheels can be hard to detect. An overly cautious start can delay a catch on weak motors. The confirmation comparison measures the whole system including these changes. It does not isolate the incremental contribution of each traction feature.

## Gazebo and scoring

ROS 2 Jazzy and Gazebo Harmonic run in a headless C++ server with DART physics. A simulated robot node and controller node exchange timestamped sensor and output vectors via intra-process rclcpp topics. Commands are synchronized with simulated time. Each episode lasts 10 seconds with a 1 ms physics step and 200 Hz feedback. No real DDS network delay, serial link, embedded operating schedule or I/O jitter is measured.

The 3D model uses separate revolute drives, reflected rotor inertia and limited backlash joints for each wheel. Contact uses spherical tire profiles with wheel-like inertias. Sampling includes a floor incline, adjacent friction strips, rolling resistance, encoder quantization and scale, encoder mounting side, IMU noise and bias, motor lag, 0–20 ms delay, speed-dependent voltage limits, voltage sag, drive dead band, dry and viscous friction, and 8-bit command magnitudes. The wheel track is twice the larger of 85 mm and 1.55 radii. The motor ratings use factors 1+b and 1−b, with |b| from 0.02 to 0.12 and the stronger side evenly split across designs. The generated design distribution, including the masses, dimensions and scenario changes, is in [fresh.py](fresh.py).

The seven scenarios are empty, low load, high load, fixed off-center, sliding cargo, push and combined stress. A force-driven prismatic joint moves cargo in the fore-aft direction between 3.00 and 3.48 s. The 0.10 s shove starts at 3 s. The combined case also reduces grip, torque and free speed while increasing delay and lag. A static balance reference uses actual mass distribution, slide position and floor grade. Body-ground impacts, tire deformation, chassis flex, changing lateral loads, thermal drift and real sensor misalignment are outside the model. Only wheels have ground contact surfaces.

A trial stops above 35° of true pitch balance error or roll, or above 3 m of planar travel. A balance pass requires completion, peak travel ≤0.75 m and final-second RMS pitch error ≤2°, speed ≤0.06 m/s and travel ≤0.10 m. The heading check separately requires peak absolute yaw ≤10°. No warnings, low-drive cases or failed starts were filtered from these scores. The weak-drive subgroup uses the same cutoff as the earlier study, combined rated torque divided by wheel radius, gravity and loaded body mass excluding wheels ≤0.25. It is a descriptive grouping. It does not prove infeasibility.

The observer comparison uses paired moving-load runs that both controllers completed. It compares the previous integral trim and the new observer against the true balance offset. The direction check compares the signed change from the last sample before 3 s. Checkpoints at 3.50 and 4.50 s use the last control update before each time. The last-update comparison uses the 4.50 s reference after the slide has settled. Late RMS uses per-step truth from 4.5 s onward. Early stops have no reliable reference over that whole interval and still count in the pass-rate denominator.

Intervals in [paired.csv](results/paired.csv) and [subsets.csv](results/subsets.csv) are 95% percentile intervals over 4,000 paired bootstrap resamples of robot designs. Scenarios and controllers remain together. An interval containing zero gives inconclusive evidence of a change. The intervals address design sampling and omit model uncertainty. No adjustment was made for multiple exploratory outcomes.

## Reproduction

The included Dockerfile installs the ROS and Gazebo build dependencies. See [package versions](results/packages.tsv) for the container used. Repository packages may change. Run these commands from the extracted project directory. A clean extraction avoids mixing earlier work directories with changed options.

```sh
docker image inspect tw-balance:jazzy-harmonic >/dev/null 2>&1 || docker build -t tw-balance:jazzy-harmonic .
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run.sh all
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run.sh check
python3 validation/study.py
python3 analysis.py
python3 report.py
```

The first command reuses the local image where available. Rootful Docker may require matching host permissions on the project directory. Full reruns are CPU intensive. A smaller check is available with `bash run.sh smoke` in the same container. The check command validates timing, a single robot against a multi-lane run, upright and mirrored unpowered starts, motor signs, actual cargo motion, joint limits, baseline parity and the common drive. New results replace the corresponding CSVs. The standalone analysis and report scripts can also run immediately against the included files using only Python 3. The separate planar run needs NumPy, g++ and OpenMP. Gazebo inputs are already included. To regenerate the two new populations use `python3 fresh.py` with NumPy.

Use an AVR GCC toolchain, avr-libc and Node.js for the following instruction-level checks.

```sh
npm install --prefix avr --no-save avr8js@0.21.1
sh avr/avr_check.sh
sh avr/avr_check.sh traction
```

A second compile check uses Arduino AVR Boards 1.8.8, a timer-driven loop, the complete adapter, volatile stand-ins for sensor values and no motor I/O. With the AVR toolchain on PATH, use the following commands for the [Uno size test](results/uno_fit.txt).

```sh
curl -fLSs https://downloads.arduino.cc/cores/staging/avr-1.8.8.tar.bz2 -o avr-1.8.8.tar.bz2
echo 'a234c2a43dcd01ce54be665806f183b8e6ec4e966d2e3e0c3358b63023d6390c  avr-1.8.8.tar.bz2' | sha256sum -c -
mkdir -p build/arduino-avr
tar -xf avr-1.8.8.tar.bz2 --strip-components=1 -C build/arduino-avr
bash avr/uno_fit.sh build/arduino-avr
```

The probe contains BREAK instructions for the emulator. Never flash it to a robot. A clean simulated ATmega328P replays each of 21 recorded trials per version. The emulator compares both wheel outputs, motor mismatch, offset, rate, weak-drive weight, assist, warning, reserve and intervention. The CPU timing excludes hardware I/O, interrupts, external fusion and driver work. Flash is text plus initialized data. Static RAM includes the controller and equals initialized data plus BSS. The maximum measured stack is additional. These samples give no worst-case timing guarantee.

### Data guide

The active column is 2 for the original yaw controller, 4 for payload plus weak-drive recovery, 5 for payload only, 6 for weak-drive recovery only and 7 for the full controller with traction protection. Join by id within the appropriate panel. IDs restart for each population. A design number is the integer quotient of id divided by 7. Distances are meters and times are seconds. Gazebo outcome columns true3, est3, true35, est35, true45, est45, final_offset, late_rmse and tail_rmse are degrees. Peak_rate is degrees/s. Sensor trace angles are radians. The angle error is positive for excess forward lean. Trial max_x includes sideways travel. Field spin_s measures time with average wheel-to-axle slip above 0.10 m/s. Field voltage_s counts time at the voltage limit. Field common_error measures allocation accuracy after any traction cap.

Use [results/summary.csv](results/summary.csv) for the overall outcomes, [by_scenario.csv](results/by_scenario.csv) for individual loads, [drive_ratio.csv](results/drive_ratio.csv) for torque groups [failure_counts.csv](results/failure_counts.csv) for stop reasons and [failures.csv](results/failures.csv) for runs where either controller failed. Stops through 3.00 s precede the first forced step of the scheduled slide or shove in Gazebo. Raw CSVs use the same names as the commands in [run.sh](run.sh). The planar files contain the sampled inputs and both pitch outcomes. Gzip files contain example Gazebo traces.
