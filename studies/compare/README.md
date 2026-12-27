# Can one learned value replace four?

This package implements and tests single-value and four-value commissioning, cascaded PID, integral-augmented LQR and an RLS-based self-tuning controller. Start with comparison.pdf or the matching offline comparison.html. The tables in results/ supply exact counts and denominators. PLAN.md records the analysis choices before the test populations were generated.

## What changed

The earlier four-field procedure remains available in src/Commission.h. The new implementation in src/Single.h fits one value and publishes exactly four bytes. It uses a separate calibration policy in src/Balance.h, a supervised fitting routine in src/Calibrate.h and the unchanged integer Lite controller in src/Lite.h. In a full restart only a single little-endian binary32 representing effective pitch length is read. This value has units of metres but is a control coefficient, not an independently measured center of mass.

The single estimator uses six 5 ms samples per block. It compares the change in averaged gyro pitch rate with 0.205 times the offset-corrected pitch less the change in estimated wheel velocity. It accepts sign-consistent observations subject to the original motion gates and fits a scalar weighted slope with fading factor 0.96. It counts length updates directly. An accepted fit requires at least two. There is no estimation of drive response, yaw gain or signed motor mismatch during this fit. Only common-drive probes can be requested. Host checks enforce these invariants. Trim, filters and the payload disturbance observer remain active.

Development selected a constant pitch-drive setting of 120 for fitting, with early near-rest oscillation suppression. The 16 × 2 search maximized candidate count among 192 development robots. The first maximum was used. This constant is shared by every chassis. It is independent of the default runtime response. After a reset, tw::SingleDrive supplies the learned length and constants 44, 62 and 0 to Lite. Lite continues estimating drive response in RAM on eligible 30 ms blocks. The yaw gain and signed mismatch remain fixed. The four-parameter version instead imports its individual initial drive, yaw and mismatch values along with length. Both run the same feedback loop. A one-value export is distinct from freezing all learning during use.

## Controllers and tuning

Each controller sees fused pitch, pitch rate, encoder-derived speed and position, gyro yaw rate and encoder-derived yaw. Controllers receive no ground-truth mass, actuator parameters, test condition or disturbance time. All issue left and right normalized requests with common effort prioritized. The three reference controllers use common startup, yaw stabilization, slip limiting and position-integral anti-windup routines. They can start directly from nominal settings. They are original comparison implementations, not reproductions of a particular publication.

- PID uses a position PID outer loop and pitch PD inner loop. The loop uses measured speed and pitch rate, and limits the position-loop contribution to 0.30 rad of equivalent lean. The stored gains include the inner pitch gain.
- LQR is a discrete-time integral-augmented linear quadratic regulator. The continuous nominal state contains position, speed, pitch, pitch rate, integrated position and a lagged common command. With tilt theta and lagged command u, nominal translation acceleration is −a theta + b u. Pitch acceleration is ((9.81 + a) theta − b u) / L. A zero-order hold at 5 ms gives the discrete system. The search varied five square-root state weights and four nominal plant parameters. The actuator weight is 0.00001 and the input penalty is one. SciPy solves the Riccati equation offline. Only feedback coefficients and the lag factor run on the MCU. The position integral is bounded for actuator saturation.
- The RLS self-tuner starts from tuned PID coefficients and uses a symmetric two-parameter recursive least-squares estimator, with forgetting, excitation gating, bounded residuals and projection. In each 30 ms block it regresses change in mean pitch rate on integrated pitch and lagged command. The regressors use nominal normalization factors 80 and −44. It schedules proportional and damping gains from the two estimated coefficients with smoothing, bounds and tuned sensitivity. It restarts learning from nominal estimates for every rollout. It is a reduced-order adaptive controller with no offline matrix solve on the robot.

The references had identical development workloads. Each started with 96 candidates on eight designs, then 44 on 16, 21 on 36, and four on all 192. After observing substantial early-to-full-panel variation we added an equal refinement pass before freezing any reference. It compared 30 candidates on development designs 36–67, then four additional finalists on all development robots. The final selection used the best full-panel objective among eight alternatives per reference. The objective was pass fraction plus 0.025 times completion fraction plus 0.005 times the fraction passing with peak absolute yaw at most 10 degrees. All seven conditions were used. The earlier balancing architecture had historical tuning beyond this search. Equal budgets apply to the three new reference searches, not the whole research history.

The study used new random seeds within the same model family, with no coefficient updates to the source after the freeze. The 192 development, 1,024 reduced test and 48 Gazebo test chassis have distinct combinations of geometry and drive constants. The 3D panel is a separate sensitivity sample. It does not pair with the reduced panel by design ID.

## Simulation and scoring

See population.py for all distributions. Bare body mass spans 0.4–14 kg, nominal center height 70–620 mm, wheel radius 32–115 mm, gear clearance 0.35–2°, drive lag 8–22 ms and nominal command delay 5–15 ms. Gains vary by opposing deviations of 2–12%. Both engines include a motor torque-speed envelope, voltage sag, deadband, friction, backlash, encoder quantization, slip, inclination, noise, bias and a grip boundary. The reduced nonlinear model uses an impulse solver with equal wheel loads and approximate yaw. Gazebo Harmonic uses a DART rigid body system with independent joints, spherical tires, a sliding cargo joint and ROS 2 Jazzy in-process messages. Contact order and version changes may affect 3D repetitions. Neither simulator captures all real compliance, temperature, sensor failure or scheduling effects.

Each calibration is unloaded on level ground with a supported 3–5 degree release. The fit lasts 10 s. The same candidate bytes are then read into two fresh Lite instances for supported 6 s releases at +3.5 and −3.5 degrees. The gate uses sensed signals, settling and warnings. Use the qualification CSV to determine acceptance. The simulator success flag in the front and back files measures a separate physical outcome. On success the candidate is published without changes. The original configuration restart uses the opposite lean from calibration, with new noise and initial gear position. Each of the seven deployment conditions is a separate reset. Loads range from 40 to 80% of bare body mass with a high or low position, offset or moving load. The combined case adds a push, poor grip, 68% torque, 83% free speed, 25% more lag and 10 ms extra delay.

The physics step is 1 ms and the feedback period 5 ms. A physical stop occurs beyond 35° pitch error relative to equilibrium, 35° roll in 3D, or 3 m displacement. Ten-second success also requires peak displacement no more than 0.75 m and final-second RMS at most 2° pitch error, 0.06 m/s speed and 0.10 m displacement. A run can complete and fail these limits. Yaw is scored separately. Profiles are reloaded in new software instances, with no physical reflash. Supervised disarming in firmware can occur earlier than the simulated stop rule.

## How to read the data

- results/{panel}_summary.csv gives all scheduled, method-specific eligible and jointly approved counts. The primary measure assigns zero credit for every unapproved start. Those zeros are not recorded falls. The joint cohort consists of designs approved by both fitted controllers, including when scoring the references.
- results/{panel}_differences.csv gives single minus each comparator in percentage points, 10,000 paired percentile bootstrap replicates with seed 895106. The design is the sampling unit. All seven conditions stay together. The both_fit_diagnostic group includes rejected profiles and is not a deployment recommendation. No multiplicity correction or noninferiority claim was made.
- results/{panel}_scenarios.csv and *_designs.csv support condition and chassis comparisons. *_fit_summary.csv and *_diagnostics.csv show calibration losses and physical characteristics. The nominal force ratio is rated combined torque divided by wheel radius and bare-body weight. The stop analysis is exploratory.
- Per-run deployment files include simulated counterfactuals for rejected candidates. Filter by the corresponding *_qualification.csv for the reported workflow. Design equals integer ID divided by seven. The remainder indexes the conditions in distribution.py. The mode numbers are 4 for four-field fit, 9 for length fit, 6 for four-field reload, 10 for length reload, and 11, 12, 13 for PID, LQR and RLS. Unavailable estimator-internal telemetry in the Gazebo CSV is zero-filled. Use the physical outcomes and actual motor fields only.
- The two *_profiles.tar.gz archives contain per-stage diagnostics, release records and binary profiles. Only the approved/ subdirectories hold publishable simulation profiles. Do not use a simulated profile to drive physical hardware.
- results/hardware.csv, avr_*.json, uno.txt and examples.txt document separate linked builds, emulator probes and serial bench builds. The 16 MHz AVR replay uses identical sensor sequences for each runtime controller, from the first two development robots passing the replay requirements. The trajectories follow the single-value runtime. Replaying the same inputs measures execution, not closed-loop control success. Normal firmware scheduling, actual sensor/driver libraries and application workload are excluded. Stack observed by a separate probe is not a worst-case stack bound.

## Reproduce

Use a clean copy, since analysis rewrites derived tables. The study used Python 3.12, NumPy 2.3.5, SciPy 1.17, GNU C++ 14.2, OpenMP, Bash and Docker. The raw data, outcomes and profiles are already included. For a data-only audit use the commands below.

    sha256sum -c results/frozen.sha256
    sha256sum -c results/inputs.sha256
    python3 analyze.py
    python3 extra.py
    bash tests/test.sh

The session check runs both supervised firmware paths in the reduced simulator on every held-out design, verifies decisions and published bytes and tests fail-closed behavior. The optional regression takes the earlier active-balance directory as a separate argument.

    bash build.sh
    bash tests/regress.sh /path/to/active-balance

To repeat tuning in a separate clean copy, run the following before comparing against the supplied frozen hashes. Keep compiler and library versions fixed for byte-level reproducibility.

    python3 generate.py dev
    bash build.sh
    OPENBLAS_NUM_THREADS=1 python3 tune.py
    g++ -O3 -std=c++17 -ffp-contract=off -fopenmp fast/fit_tune.cpp -o build/fit_tune
    OMP_NUM_THREADS=4 build/fit_tune
    python3 validate_tuning.py
    sha256sum -c results/frozen.sha256

For the full physical replay use the included Dockerfile and a running container. Skip the first two commands if an appropriate Jazzy/Harmonic container already exists and supply its name instead. The launcher uses temporary working directories and passes the study files over standard input.

    docker build -t tw-balance:jazzy-harmonic .
    docker run -d --name tw-comparison tw-balance:jazzy-harmonic sleep infinity
    GZ_CONTAINER=tw-comparison bash replay.sh

For the embedded checks, put avr-g++ 7.3, binutils and avr-libc on PATH. Provide the Arduino AVR Boards 1.8.8 directory containing cores/arduino. The probes use a BREAK instruction for simulation. Never flash them to hardware.

    bash avr/uno.sh /path/to/arduino-avr-1.8.8
    npm install --prefix build/deps --no-save avr8js@0.21.1
    NODE_PATH="$PWD/build/deps/node_modules" bash avr/replay.sh
    python3 extra.py
    python3 report.py

The report builder uses Python Playwright and Chromium on PATH. The library under Tiltrum/ is also available as a separate Arduino ZIP. Its serial examples exchange recorded sensor data and demonstrate handing off a four-byte profile. They have no motor outputs. Physical deployment requires the hardware adapter and safety measures described in its README.
