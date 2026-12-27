# Running and interpreting the yaw benchmark

The controller is in [src/TwoWheelYaw.h](src/TwoWheelYaw.h). It includes the original pitch controller verbatim, with the steering controller appended. Only that header needs to transfer to firmware. The supplied [example](example.cpp) shows the required signal units and signs. Motor drivers, watchdogs, sensor fusion and interlocks depend on the hardware.

## Run the benchmark

The experiment used an Ubuntu 24.04 container with ROS 2 Jazzy, Gazebo Harmonic 8.16.0 and the DART solver. The [package inventory](results/packages.tsv) records the base environment. In a clean extraction with Docker available, run these commands from the directory with the Dockerfile. Rebuilding from the repository can pick up newer package revisions.

```sh
docker image inspect tw-balance:jazzy-harmonic >/dev/null 2>&1 || docker build -t tw-balance:jazzy-harmonic .
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run.sh check
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run.sh all
python3 analysis.py
python3 report.py
```

The two Python scripts use the standard library. On a rootful Docker host, adjust the bind mount permissions or container user if necessary. With Jazzy and the listed build dependencies installed locally, the run.sh commands also work directly. All panels use 4 workers. Each worker runs a Gazebo server headlessly and isolates copies of the robot on parallel tracks. A worker needs no graphical display, external models or GPU.

- `bash run.sh check` runs C++ unit tests, a validated SDF, unpowered and mirrored starts, single-lane repeatability, contact and cargo checks and a six-trial repeat of the original controller. It saves the [log](results/checks.txt), [unit results](results/tests.txt), [paired example traces](results/traces.csv.gz) and 12 replay files for AVR.
- `bash run.sh smoke` runs seven asymmetric scenarios with per-cycle traces for the first design.
- `bash run.sh all` runs 2,700 scored simulations. This regenerates the four new CSVs, overwriting those files. The two historical reference files are read only by analysis. Running all takes several minutes on four CPUs.
- `bash run.sh trial --n 2 --policies 123 --scenarios 056 --asym -.08 --size 6 --trace` compares all modes with a stronger right motor. Give each different experiment a unique name. Use --resume only with identical inputs, layout, compiler and binary.
- To repeat the two full historical baselines locally, run `bash run.sh rerun_old --policies 1 --scenarios 056 --asym .05 --size 6` and `bash run.sh rerun_equal --policies 1`. Their outputs are in results. Changing lane layout, solver version or floating-point code can alter individual nonlinear contact trajectories.
- [fresh.csv](fresh.csv) is included. To reproduce the draw independently, [fresh.py](fresh.py) needs NumPy. It uses one seed for robot and sensor parameters and a separate seed for motor differences.

## Uno check

On a host with Node.js, avr-g++ and avr-libc, run the commands below after extracting the supplied traces or regenerating them with the check command. The measured environment used Arduino AVR GCC 7.3.0 with -Os, an ATmega328P target and avr8js 0.21.1. Other versions can give different sizes and cycle counts.

```sh
npm install --prefix avr --no-save avr8js@0.21.1
sh avr/avr_check.sh
```

[The probe](avr/avr_probe.cpp) is exclusively for an instruction simulator. It uses a BREAK instruction to delimit calls. Never flash it to hardware. Each [replay](avr/results) starts with a clean CPU. Inputs are six sensor values from Gazebo at 200 Hz. The emulator executes the AVR binary and compares both commands, estimated mismatch, pitch reserve, warning and intervention with the C++ simulation. Four independent fresh designs supply empty, push and combined-stress runs, including early stops. These are deterministic replays of recorded inputs. The AVR does not advance the 3D physics. Timing includes function calls and probe memory operations. It excludes motor output, interrupts, acquisition, bus delays, preprocessing, Arduino runtime and watchdogs. The maximum is a measurement over the sample, with no worst-case guarantee.

Flash use is text plus initialized data. Static RAM is initialized data plus BSS. The controller object is already included in static RAM. The stack measurement is the maximum observed drop in the simulator stack pointer. Real firmware must be checked with the intended drivers, interrupts and support code.

## Controller and signals

The two ROS 2 nodes exchange timestamped vectors at 5 ms intervals through intra-process rclcpp topics. The Gazebo server waits for a matching command before applying forces. The feedback packet provides fused pitch, pitch rate, encoder-derived speed and displacement, body-Z gyro and differential encoder angle. A mode tag selects the controller. Physical parameters, motor asymmetry, world yaw, true attitude error, payload, grip, case ID and future disturbances are unavailable to the control law. The 200 Hz simulated loop has no serial transport, OS jitter or DDS network model.

- Mode 1 runs the previous recovery controller and duplicates its request on both wheels.
- Mode 2 adds adaptive heading control, including the online motor fit and pitch-priority allocation.
- Mode 3 uses the same fusion, gating and allocation with a fixed heading controller. Mismatch stays zero and the feedback scale remains 1/70. Mode 2 versus 3 tests the combined effect of imbalance compensation and gain scheduling. It cannot separate their individual contributions.

The encoder angle is the difference between right and left quantized wheel travels divided by the track width. The same sensed shaft choice, quantization and radius error used for longitudinal odometry apply here. Both wheels start at zero. A separate deterministic noise stream adds uniform constant bias within ±0.16°/s and independent noise with standard deviation 0.32°/s plus the existing extra-noise setting. The body-Z gyro approximates heading rate near upright. Its integral receives a bounded encoder correction at each step. A filtered rate above 0.026 rad/s or an estimated heading departure above 0.009 rad activates the controller until reset. Small dead bands limit noise-driven steering. This holds relative starting heading, without a compass, navigation target or absolute position reference.

Let u be the common command and d half the right-minus-left command. The effective yaw acceleration model is

    yaw acceleration ≈ gR × right − gL × left = G × d − B × u
    G = gL + gR                 B = gL − gR
    b = B/G                     gL,R = G(1 ± b)/2

The fit uses the **previous allocated commands** filtered for approximately 23 ms of drivetrain delay. It compares consecutive blocks of six gyro samples. The startup block is half length and used to initialize the filter. Every 30 ms, offset from pitch identification, it updates a two-parameter least-squares fit with forgetting factor 0.99 per accepted block. A ridge prior favors G = 62 rad/s² and b = 0. The gain range is 30–240 and mismatch is clipped to ±0.20. The estimator skips weak motion, very high common effort and large encoder/gyro disagreement. It bounds acceleration residuals. Without sufficient independent differential excitation, the gain scale remains influenced by the prior. Motor slip, mechanical drag, drive lag and backlash can bias both coefficients. The estimate describes their combined effect on yaw. It cannot isolate rated torque, motor constants or a unique mechanical fault.

A PD correction uses estimated heading and filtered rate, scaled by the estimated response. The controller adds b × u to cancel the estimated unequal yaw response. Positive b indicates a stronger left motor. The allocator bounds d to ±(1 − |u|) before sending left = u − d and right = u + d. When |u| = 1, steering goes to zero. This preserves the average normalized request up to floating-point rounding. Actual delivered torque can differ after quantization, motor mismatch, speed limits, dead zones, delay and slip.

## Physical scope

The DART rigid-body simulation uses 1 ms integration and a 10 s horizon. Each robot is a free 3D body with two tires, a rotor and a backlash joint per side. Assumed half-track is max(0.085 m, 1.55 wheel radii). Tire collisions use spheres with wheel-like inertias. Static cargo changes the composite center of mass and inertia. Moving cargo uses a force-driven fore-aft slide over 0.48 s starting at 3 s. Some cases have a 0.10 s external push at 3 s. The combined-stress condition also lowers grip, available motor torque and free speed, and increases lag and delay.

Inclined floor strips use a friction change at a sampled boundary. Each strip uses a single Coulomb coefficient based on the midpoint of static and kinetic values. The model includes rolling resistance, rotor inertia, joint clearance, motor lag, speed-dependent voltage limits, sag, viscous and dry friction, command dead zone, 8-bit magnitude quantization and 0–20 ms delay. The virtual IMU and encoders include bias, acceleration effects, noise and quantization. Other asymmetries such as independently changing wheel radii, backlash or driver dead zones were not independently sampled. No deformable tires, lateral cargo movement, body-floor crash model, flexible chassis, thermal drift or physical hardware are represented. Joint constraints can overshoot their nominal stops numerically.

## Populations and scoring

- Development used old design numbers 1200–1231. The controller was frozen before the comparison runs. Its [SHA-256](results/controller.sha256) was checked at the start and end. The original pitch algorithm was held fixed.
- The mismatch panel repeats the original 100 designs numbered 0–99 in empty, push and combined stress. Left motor ratings are 105% and right ratings 95% of nominal. The difference is 10 percentage points of nominal, or a normalized mismatch of +0.05. The nominal panel uses the same designs and all seven scenarios with equal motors. The prior CSVs in reference came from the previous 1 ms Gazebo run. The first six unequal cases were also run again as a parity check.
- The fresh panel uses 100 new draws from the prior distribution, with seven scenarios each. Motor strength factors are 1+b and 1−b. Magnitudes are uniform draws from 0.02 to 0.12, with 50 designs stronger on each side. The same b applies across a design's seven trials. Both policies were run from scratch on the same cases. This tests generalization within a modeled distribution. It does not cover every physically feasible robot.
- All cases count. Every trial resets the observer and controller. A stop occurs above 35° of true pitch balance error, 35° of roll or 3 m of travel. The pitch reference accounts for cargo and grade. A balance pass requires completion, peak planar displacement ≤0.75 m, and final-second RMS pitch error ≤2°, planar speed ≤0.06 m/s and planar displacement ≤0.10 m. The additional joint criterion also requires peak absolute heading deviation ≤10°. This 10° threshold was selected as a diagnostic. It does not replace the old score. Peak yaw uses wrapped world orientation through the last simulated sample, including early stops.
- Intervals in [paired.csv](results/paired.csv) are 95% percentile intervals for the difference in pass rates from 5,000 resamples of 100 whole designs, retaining all scenarios and both policies. They describe sampling uncertainty in this model. They do not include errors in the physics model.

## Data guide

Join trial rows to [cases.csv](cases.csv) for old designs or fresh.csv for new ones using id. IDs restart between files. Integer division by 7 yields design number. Remainders from 0 to 6 are empty, low load, high load, off-center, sliding load, push and combined stress. Column active gives mode. Distances are meters and times seconds. Angular trial metrics with a deg suffix use degrees. Trace angles and rates use radians and rad/s.

The field max_x includes lateral travel. The three tail fields measure the final second. The variable yaw_deg is maximum absolute world yaw. The side_m column is peak absolute lateral travel. The fields hat2, hat5 and bhat store estimated b at 2 s, 5 s and the last update. A missing checkpoint indicates early termination. A zero estimate can reflect insufficient excitation. The end-of-trial mismatch statistic includes all runs, even short ones. The fields gL and gR are positive response magnitudes in rad/s² per normalized command. The field limited counts allocation clips. The field common_error records the worst absolute difference between the mean left/right command and the requested pitch drive. The columns spin_s and voltage_s are plant diagnostics for average tire slip over 0.10 m/s and voltage clipping. The gap_fraction column is peak backlash displacement divided by the nominal half-gap. A negative first_alarm means no warning.

[heading.csv](results/heading.csv) uses the median of individual paired yaw reductions and the same design-level resampling method. The difference between the two group medians can differ from the median paired reduction. [sensitivity.csv](results/sensitivity.csv) uses the previous study's drive ratio, defined as combined rated torque divided by wheel radius, gravity and loaded body mass excluding wheels. Bin lower endpoints are exclusive. This is a descriptive grouping, with no exclusions from the headline score. Low drive ratio and challenging payload conditions can co-occur.

In identification.csv the right_sign count means the sign agrees with the injected asymmetry, regardless of which side is stronger. A wrong_sign row count denotes a nonzero estimate with the opposite sign. The zero_estimate count includes trials with no update. Sign counts are undefined for exactly matched motors. Entries at 2 s and 5 s cover only trials still running at those checkpoints.
