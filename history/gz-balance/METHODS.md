# Running the two-wheel benchmark

This project runs Gazebo Harmonic headlessly inside a C++ program that instantiates a Gazebo Sim server and loads the Gazebo Physics system. Two ROS 2 Jazzy nodes exchange sensor samples and motor commands. Only the original controller header belongs on a microcontroller.

## Start here

Run the following from the directory containing the Dockerfile. The Cloud workspace has a local image tagged `tw-balance:jazzy-harmonic`. Other machines can build the image from the supplied Dockerfile. A rebuild downloads the current compatible Jazzy packages. The [installed versions](results/packages.tsv) describe the run reported here.

```sh
docker image inspect tw-balance:jazzy-harmonic >/dev/null 2>&1 || docker build -t tw-balance:jazzy-harmonic .
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run.sh check
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run.sh smoke
```

The check command compiles the project and runs instrumented checks. Smoke runs the seven scenarios of design 0. To reproduce every scored panel run the following in a fresh copy. It takes substantial CPU time. The script writes new CSV files under results and saves intermediate SDF, parameter and output files under work.

```sh
docker run --rm -v "$PWD:/sim" -w /sim tw-balance:jazzy-harmonic bash run.sh all
```

In an existing Jazzy environment with the dependencies from the Dockerfile installed, use `bash run.sh check` or `bash run.sh all` directly. A volume mounted from a rootful Docker host may require matching the image user to the host user for writable output. The original environment used rootless Docker. Gazebo does not need a display, GPU, remote models or Gazebo Fuel access for these runs.

### Other experiments

The first positional argument after run.sh names the output panel. The following example compares the two feedback policies on four designs with 1 ms physics integration, then records detailed traces of a motor mismatch.

```sh
bash run.sh paired --n 4 --policies 10 --sub 5 --workers 2
bash run.sh yawtest --n 1 --scenarios 056 --sub 5 --asym .05 --trace --workers 1
```

Each experiment takes a contiguous design range starting at --start, default 0. Use --n for the count. Each digit in --scenarios selects a case in the order empty, low payload, high payload, off-center payload, moving payload, push, combined stress. The controller period is always 5 ms. The --sub argument divides that period into physics steps. Policy 1 enables the recovery correction. Policy 0 uses the same predictor and reserve estimator with intervention disabled. The --asym setting scales the left and right torque ratings by 1 + asym and 1 − asym. Drive commands remain identical. Traces can become large, so use --trace on small panels.

Use --resume only to continue an interrupted run with identical parameters, code, case data and batch size. Choose a new output name for a different run. Per-batch CSVs are atomically renamed on completion. Each worker has a Gazebo Transport partition and a ROS domain. The standard batch puts seven independent robots on separate tracks spaced 10 m apart. Each new world resets the controllers, sensor noise state, mechanics, timers and odometry.

The sample [SDF](example.sdf) and [matching manifest](example.dat) can also be run from the project directory after building and sourcing the ROS setup file. The command below runs five physics steps per control sample for ten seconds and turns on tracing.

```sh
source /opt/ros/jazzy/setup.bash
build/balance 5 10 1 example
```

The SDF contains physics geometry. Running `gz sim` on it alone omits the custom feedback system, which the executable adds at runtime.

## ROS and Gazebo

[main.cpp](src/main.cpp) implements a Gazebo Sim system with a PreUpdate callback. It enables joint sensing, reads actual dynamics, simulates the sensors and applies motor, slide and disturbance forces. The simulator advances an additional sample boundary to read the last scored physics state. That extra step does not enter the scores.

[ros.cpp](src/ros.cpp) uses a single-threaded rclcpp executor. The simulated_robot node publishes measurements and subscribes to motor. The uno_feedback node subscribes to measurements and publishes motor. Both messages are Float64MultiArray. One batch packet carries a simulation timestamp followed by the same number of entries per lane.

| Topic | Values for each lane |
|---|---|
| measurements | Fused pitch in radians, angular velocity in rad/s, wheel-based speed in m/s, displacement in m, policy selector |
| motor | Normalized signed torque, normalized reserve, warning flag, intervention weight |

No plant parameters go to the controller. The fifth measurement entry selects the algorithm and never enters the controller update. The exact [Uno header](src/TwoWheelRecovery.h) converts sensor inputs to its original single-precision interface. The simulator verifies the returned timestamp and packet length before advancing. Each active lane receives exactly one controller update per 5 ms of simulated time. Lanes that have crossed the stop boundary send padding until the rest of the batch finishes. They cannot earn a pass after termination.

The two nodes use ROS 2 intra-process transport. A separate check verified the standard ros_gz_bridge mapping from Gazebo's clock into ROS. The clock bridge was passive. The measurement and motor topics use the C++ integration directly. This tests a synchronized controller in simulation time. It does not measure wireless or DDS network latency, real-time scheduling, serial transport, Uno runtime or deadline misses. See [live ROS graph and motor sample](results/ros_graph.txt) and [bridged clock sample](results/clock_bridge.txt).

## Physics assumptions

[worlds.py](worlds.py) builds each 3D model from the previous [case file](cases.csv). Gazebo's DART backend solves rigid-body dynamics, contacts, joints and limits. The prior planar dynamics code is never used to advance Gazebo. The old [outcomes](planar.csv) supply only a reference for scoring.

- Coordinates use x forward, y across the axle and z up. The free body starts at rest at the original lean angle with both wheels tangent to the tilted floor. Pitch inertia comes from the sampled body mass and radius of gyration. Fixed cargo contributes to the composite center of mass, inertial moments and inertia product. The prior planar case file does not specify width. The axle half-width is the larger of 8.5 cm and 1.55 wheel radii. The assumed transverse inertia uses this width.
- The tires have separate revolute joints, round contact profiles represented by spheres, and wheel-like inertias. The drive includes an output-referred rotor on each side. Each rotor carries 2% of one wheel's mass, split from that wheel. A second, limited rotary joint transmits torque across the sampled backlash clearance. Its asymmetric travel about the initial reference encodes the starting gap position. The joint constraint solver can overshoot the nominal mechanical stops. The output includes the peak fraction of half-gap travel, where one corresponds to a flank.
- Motor torque uses the sampled torque constant in normalized units, no-load speed, supply headroom, voltage sag, lag, viscous and dry drag, command dead zone and 8-bit command magnitude. A time-indexed command queue models the specified 0–20 ms of extra delay. The yaw test varies the motor ratings, with no differential steering feedback. Rolling resistance is a regularized opposing wheel torque. External pushes are applied for 0.10 s from 3.00 s at the sampled body height, along the grade.
- The floor comprises adjacent inclined strips with a change of friction at the supplied boundary. Each strip uses a single Coulomb coefficient halfway between the original static and kinetic values. Gazebo and the planar model have different sliding and rolling contact laws. The wheel materials have higher friction than the strips. The world has no lateral obstacles, body-ground impact model, flexible structure or deformable tire. Only the wheels have collision surfaces. This is a balance test through the cutoff, not a crash simulation.
- Moving cargo uses a dynamic prismatic joint. A bounded force servo with acceleration feedforward tracks the same quintic shift from 3.00 to 3.48 s. The solver transmits its reaction to the body. The scorer uses actual joint position. Very large disturbances can cause tracking errors. Full motion of moving or off-center cargo is in the fore-aft direction.
- The IMU and encoders are mathematical sensor models computed from Gazebo state. The original noise generator, bias, complementary filter, encoder quantization, scale error and speed differencing are retained. The virtual IMU includes axle acceleration, and the encoder average uses both joints on wheel-side encoders or drive positions alone on motor-side encoders. No real hardware was tested.

## Scoring and data

The main recovery panel contains all 1,536 previously unseen designs from the last planar evaluation. They are reused for cross-simulator comparison. No controller retuning, dropping cases, training in Gazebo or selecting by previous outcome took place. Repeated panels on those designs are sensitivity tests. Each experiment starts with a fresh controller.

Each 10 s trial ends at 35° of true pitch balance error, 35° of roll or 3 m of displacement. The pitch reference includes cargo offset and floor grade. Passing requires peak displacement at most 0.75 m and final-second RMS pitch error, speed and displacement at most 2°, 0.06 m/s and 0.10 m. Displacement and speed include sideways motion. The planar comparison only has forward motion. Yaw is recorded separately. A robot can rotate substantially while satisfying the balance criteria. Absolute orientation tracking requires its own controller.

- [population.csv](results/population.csv) contains the full panel. [main.csv](results/main.csv) is the first 100 designs with 1 ms integration. [monitor.csv](results/monitor.csv) compares the previous predictive policy on the same first 100 designs at the full panel's step size. [asymmetric.csv](results/asymmetric.csv) tests unequal motors using 1 ms integration on the first 100 empty, push and combined-stress cases.
- Join by id to cases.csv. Design is the integer quotient of id divided by 7. Distances are meters, velocities m/s and times seconds. Angular output columns ending in deg use degrees. The column max_x is the maximum magnitude of axle displacement including lateral travel. Unfinished trials have blank or NaN terminal RMS metrics. A negative first_alarm indicates no warning. lead_s measures the uninterrupted warning at the end of a trial. For falls this gives the final warning lead, even when there were earlier false alarms.
- The column gap_fraction is peak absolute clearance displacement divided by the nominal half-gap. The column spin_s counts physics time with an estimated average tire-to-axle speed mismatch above 0.10 m/s. This is a diagnostic proxy. It does not use the planar simulator's slip event definition. voltage_s counts time with either motor voltage limited.
- [analysis.py](analysis.py) independently checks every score and compares matching trials. Sampling intervals use 4,000 paired bootstrap draws of whole designs with all their associated scenarios. Uncertainty in the physics and sensor models is outside those intervals.

### Verifying the setup

[checks.py](checks.py) exercises the same ROS nodes and Gazebo server with synthetic cases and design 0. The unpowered body was checked for first-second static drift. The exact upright position is unstable, and in the 10 s diagnostic it eventually departed from equilibrium and crossed the cutoff after 8.33 s. Opposite 0.03 rad unpowered starts both crossed the cutoff at 0.525 s. The comparison between a single lane and a seven-lane run verified that the first robot followed the same position trace. The tests also check contact height, motor direction, angular clearance, sample period, slide target and nonzero yaw with motor mismatch. The [test log](results/checks.txt) and [sensor and command traces](results/traces.csv) are included. The optional figure script uses NumPy and Matplotlib.

[clearance.py](clearance.py) selects full-panel cases where a gear joint exceeded the nominal half-clearance by more than 10%. It repeats these cases at 1 ms and reports the maximum physical angle beyond the stop. This targeted check diagnoses discretization error. The original full-panel outcomes are kept unchanged. The 700-case comparison between step sizes was selected independently of results.

[Drive ratio](results/drive_ratio.csv) groups the original cases by combined rated torque divided by the product of wheel radius, gravity and loaded body mass, excluding wheels. No controller receives this value. Intervals have an exclusive lower endpoint and inclusive upper endpoint. The [per-condition table](results/by_condition.csv) and [matched changes](results/matched.csv) can be used to compare policies without counting repeats as new designs.
