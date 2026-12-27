# Loaded stability and payload center of mass • Tiltrum 0.4.0

Read **loaded.pdf** or open **loaded.html** locally for the four-page report. In HTML, hover over a position point for its simulated robot, layout and coordinates. The separate library ZIP can be installed with Add .ZIP Library in the Arduino IDE. **Tiltrum/README.md** contains the full interface, motion sequence, units and binary protocol. The Loaded sketch consumes recorded sensor data for bench replay only.

## Interpretation

The full decision rule admitted 4,574 of 11,536 independent deployment starts in the reduced simulator and 132 of 360 in ROS 2 Jazzy with Gazebo Harmonic. Of those, 4,568 and 130 passed respectively. Each simulator had two admitted emergency stops. No physical hardware was tested. The geometric rule excluded three stops in the reduced simulator, but in Gazebo it excluded only successful starts after the loaded checks. The position estimate is useful as a diagnostic. There is insufficient evidence for a rated working load or a general safety guarantee.

The earlier mass limit is retained. Accuracy is conditional on a mass-eligible payload and two completed, consistent loaded releases. Every additional filter can reduce the raw stop count simply by refusing trials. Read acceptance, lost successes, failure counts and design-level outcomes together. Changes in samples and distributions mean comparisons belong within this experiment.

## What the estimator knows

The adapter supplies fused pitch, pitch rate, forward wheel speed and odometry, yaw rate and encoder yaw at 200 Hz. The application supplies its six-byte profile, measured empty mass, proposed load mass, wheel radius and class, and verifies conditions separately. The estimator never sees true height, offset, inertia, motor strength or simulator states. The class determines the previous capacity limit and final offset check. The network receives no class label.

The observer combines forward and backward releases. For each pair, it records half the signed difference in pitch displacement, an integrated gravity term and wheel travel at 100, 180 and 280 ms. It compares these quantities between empty and loaded states. The 22 normalized features include the fitted pitch length, load ratio, wheel radius relative to length and response differences. Measure.h defines each term. A 22 → 24 → 12 → 2 regression network with rectified hidden layers predicts payload height z and empty first moment per unit empty mass b, in units of fitted length. The Arduino evaluates the weights directly from flash with checks on the physical outputs.

For a nearly vertical body on level ground the horizontal first moment of the combined system should approach zero. With q equal to payload divided by empty mass and angles in radians, the small-angle estimate is

    x = (empty settled pitch − loaded settled pitch) × (b / q + z)

Averaging the final second of opposite releases reduces noise and compensates for common trim. A non-level reference, altered IMU bias, unmodeled inertia or a load still moving can bias the estimate. The moving case uses the commanded final slide endpoint as its reference. Gazebo uses a force-driven rail with finite tracking error. No sideways coordinate or real-time position during the slide is claimed. The data do not prove global physical identifiability.

## What the verifier checks

The firmware applies the previous mass limit and rejects out-of-range inputs. Each fresh release starts near ±3.5°. It stops on wrong direction, unhealthy samples, excessive travel or motion. Loaded checks use 10 s each. The last second must have RMS position below 90 mm, speed below 57 mm/s, pitch rate below 0.12 rad/s, pitch scatter below 0.012 rad, small mean drift and no active warning. Each release may have at most 40 ticks above 80% common effort. The two mean angles must agree within 0.012 rad. These are empirical limits. See src/Loaded.h for exact strict comparisons.

The last rule limits q z / b to 1.20, reduced to 0.90 if either loaded check used more than 80% common effort on at least four samples. It also limits the settled pitch change to 0.014 rad for declared centered loads or 0.10 rad otherwise. This empirical screen is deliberately conservative. The test cannot predict changes in grip or battery condition. Use independent protection and a catch fixture.

## Experiment

PLAN.md records the design and the change made after seeing that six seconds was too short for many sliding loads to settle in development. The extra loaded trials used identical initial conditions and a ten-second horizon. The original six-second results in the pilot directory and the short-run logs are historical diagnostics. The final tables use ten seconds only for loaded checks and deployments. Empty checks are six seconds. Evaluation physics ran independently, including rejected loads. The firmware was frozen before scoring the held-out results. This is an exploratory simulation study.

| Panel | Seed | Assigned | Qualified | Purpose |
|---|---:|---:|---:|---|
| dev | 71342985 | 2,048 | 1,928 | Reduced training and development |
| test | 91677243 | 1,536 | 1,442 | Reduced holdout |
| gztest | 31399276 | 48 | 45 | Gazebo holdout |

Design IDs divisible by four were reserved for development validation. 5,177 complete development load pairs trained the regression, with 1,748 additional pairs for development validation. IDs are local to each panel. The auditor checks disjoint physical designs. No split assigns loads on the same robot to both training and testing. The standard nominal force ranges from 0.36 to 1.30 times bare body weight and the weak stratum from 0.36 to 0.52. The two ranges overlap.

Each qualified design carries two mass-matched pairs sampled continuously from 15–80% of empty mass. Centered heights are 0.45–0.95 and 1.55–2.15 times bare body center height. Fixed offset and moving heights vary from 0.55 to 1.85 times that height. Signed offsets are 0.10–0.30 times that height. The slide starts at 3 s and lasts 0.48 s. The two later 10 s starts vary lean from 1–7° in opposite directions, traction, rolling resistance, voltage, slope, initial lash and noise. No arbitrary pushes, loose loads or long-term thermal tests are included.

The nonlinear reduced engine uses an impulse solver and approximate yaw. Gazebo Sim 8.16.0 uses headless DART, independent wheel joints, spherical tires, mechanical backlash and a synchronous in-process ROS 2 controller. Common idealizations include compact payloads and shared sensor models. Both run 1 ms physics with five steps per control tick. Details are in fast/Physics.h, gazebo/, population.py and worlds.py.

### What was replayed

Controllers ran during physics. Their measured inputs and wheel commands were captured independently of the extra observer. The same C++ LoadedCheck used in the library consumes the sensor stream in order. It cannot read the simulator outcomes. replay.cpp verifies wheel commands up to each phase transition or abort. A zero command at the final transition cannot affect already measured samples. A failed check is sticky and the application must disarm. The simulated continuation past any rejection is a counterfactual. A physical catch or the dynamics of motor cutoff were not simulated. For each chassis the empty pair from capacity calibration is reused. Repeated samples and trials on the same robot are correlated.

### Data map

- inputs/ holds the SI physical draws. The first four columns are identifiers. The underlying units are meters, seconds, kilograms, radians and SI derivatives. An ID is 32 times design plus a stage-specific offset. plus and minus are loaded checks. driveA and driveB are independent later trials. Slot 0, 1, 2 or 3 selects low, high, offset or sliding.
- results/ contains raw phase outcomes, fitted capacities, all decisions, development features, timing and validation logs. Each profiles archive preserves the fitted lengths and qualification evidence. Rebuild the simulations to regenerate full sensor streams. Six compressed example streams are supplied under tests/replays for Uno replay without resimulation.
- cases.csv pairs decisions and hidden outcomes. up and forward are meters. Zero outputs on estimated=0 are invalid. Errors are in millimeters. nplus and nminus count samples consumed before completion or rejection. proof means both measurement phases passed. allow includes the geometry rule. stop_n and pass_n count the two independent starts.
- outcomes.csv compares all starts, prior mass eligibility, measurement checks and full screening. The 95% percentile intervals resample whole designs with replacement 10,000 times. With few stops, a zero lower endpoint is uninformative. errors.csv, proofs.csv, reasons.csv, pairs.csv and counts.csv report position errors, proof hazards, rejection reasons, matched heights and accounting. Panel-level accuracy excludes refused or incomplete measurements. Report text describes this frozen run.
- The original gz.log and fast.log include the initial 6 s measurements. long_gz.log and long_fast.log record the final extended checks. The combined runner now runs the extended protocol directly. Plots, inputs, source and checksums are included.

## Reproduction

Use a fresh extracted study copy. From the study root, verify the archive before regenerating files. With Python 3.12, pandas 2.2.3, NumPy 2.3.5, Python Playwright and Chromium on PATH, the following rebuilds the analyses and report from recorded outcomes.

```sh
sha256sum -c --quiet SHA256SUMS
python3 assess.py
python3 report.py
```

For full dynamics use Linux, g++ with C++17 and OpenMP, Docker, Bash and scikit-learn 1.8.0. Reserve several GB of scratch space. The raw histories are transient. The build/cache folder must be fresh. Gazebo and ROS versions may affect contact numerics. Use the supplied frozen CSVs to skip regenerating the initial draws. The Dockerfile uses ROS Jazzy packages.

```sh
set -e
mkdir -p build inputs results
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4
python3 panels.py dev test gztest
sha256sum -c --quiet results/inputs.sha256
bash fast.sh dev test
docker build -t tw-balance:jazzy-harmonic .
export GZ_CONTAINER=tw-loaded-experiment
docker run -d --name "$GZ_CONTAINER" --shm-size=256m tw-balance:jazzy-harmonic sleep infinity
bash gz.sh
docker stop "$GZ_CONTAINER"
docker rm "$GZ_CONTAINER"
bash verify.sh train
python3 report.py
```

Use bash verify.sh without train to keep network weights frozen. The training variant checks the fitted bytes against results/frozen.sha256. Numerical library differences can change training. Revalidate any changed weights and copy the new MomentModel.inc to Tiltrum/src before building the library if developing a different model.

For the Uno builds, use Arduino AVR Boards 1.8.8, the packaged avr-g++ 7.3 compiler on PATH, Node.js and npm. The included examples have no hardware motor pins. The timing harness measures the observer and controller with recorded signals and timed phase changes. It does not include actual peripherals or application code. A separate UART test uses the linked Arduino core and checks a full 6,400-sample run and error cases.

```sh
bash avr/uno.sh /path/to/arduino-avr-1.8.8
npm install --prefix build/deps --no-save avr8js@0.21.1
export NODE_PATH="$PWD/build/deps/node_modules"
bash avr/verify.sh
```

Run python3 package.py to regenerate the study and Arduino ZIPs in the parent directory. The study checksum manifest covers all delivered study files.
