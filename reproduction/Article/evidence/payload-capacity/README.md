# Payload capacity after calibration · Tiltrum 0.3.0

Open **capacity.pdf** for results, **calculator.html** for offline use and **Tiltrum/README.md** for the Arduino API, stored format and serial protocol. The library and complete experiment are packaged separately. The calculator runs locally in a browser and accepts the six-byte export or the seven-byte reply with a Done status. Its example uses simulated design 0 and an illustrative empty weight and must never be flashed to a robot.

Use the limits only to plan incremental, supervised testing in a catch fixture. Some simulated robots crossed emergency thresholds even when the estimator accepted their loads. No real robot was tested. Require independent shutdown, adequate clearance, a verified floor, battery and actuator state, and separate checks of structural, current and thermal limits. A guessed or unknown input is a reason to decline the load.

## What changed

1. Retain the existing guarded unloaded fit of effective pitch length. A new check can also start with a previously qualified four-byte profile for the same unchanged chassis.
2. Use tw::CapacityCheck in a separate programming stage to run both six-second, unloaded releases at +3.5° and −3.5°. Supply the six measured signals at 200 Hz through a hardware-specific adapter. These two checks can replace the same two qualification releases in the original procedure. The old profile alone lacks the measurements needed to estimate capacity. The example sketches use blocking serial replay for bench tests and cannot drive motors.
3. While disarmed after both checks, publish the length and tw::LoadLimits. A 16-tree integer model produces two payload percentages relative to the complete empty mass, including wheels and battery. One covers fixed centered cargo. The other covers the modeled offset or moving cargo. Zero means no positive load was recommended. The percentages are screening estimates with a ceiling of 80%.
4. Save the original four bytes and two percentage bytes together with separate version, robot identity and integrity data. Use the original length for balance feedback. The application calls allows() before release with verified conditions, cargo class, measured empty mass and an upper bound on payload mass. An empty mass in grams must be supplied externally. Motion alone does not determine the mass scale. Round the proposed load up and the empty mass down when converting to whole grams.

## Design and files

PLAN.md records the evaluation design. The study uses independent chassis samples in each simulator. Results are paired by simulated start within each simulator. The graph of control dependencies is simple. The fit and qualification determine the length, the estimator uses unloaded measurements, and the preflight decision screens requests. The balance law is identical in all comparisons. The experiments include every declined trajectory on qualified designs in simulation so the consequences of screening can be audited.

| Panel | Seed | Draws | Weak subset | Use |
|---|---:|---:|---:|---|
| learn | 6558901 | 2,048 | 896 | Development on the reduced simulator |
| test | 7645202 | 1,536 | 512 | Held-out reduced evaluation |
| gztest | 4823754 | 48 | 24 | Held-out Gazebo evaluation |

The guarded fit and two releases qualified 1,938 development designs. The forest was trained on 1,448 and selected on the other 490 by design ID. Its 16 features come from src/Evidence.h. learn.py builds cumulative targets for any failure and any physical stop through each mass step, with weights 0.30 and 0.70. The quantized scores determine a consecutive prefix of accepted mass steps per class. They are not calibrated probabilities. The shifting recommendation is also bounded by the centered recommendation. The selected tables live in src/LoadModel.inc. No training is run on the Uno.

Both engines include a torque-speed envelope, sag, drive mismatch, friction, backlash, delay, encoder quantization, slip, slope, noise, sensor bias and a traction transition. The reduced solver uses impulse-based contact with equal wheel loads and approximate yaw. Gazebo Harmonic uses DART with independent joints, spherical tires, sliding cargo and ROS 2 Jazzy in-process messages. See population.py, panels.py, fast/Physics.h, worlds.py and gazebo/ for implementation details. The engines share assumptions and controller code. Neither validates real suspension compliance, thermal failure, actuator degradation or full firmware scheduling.

- inputs/ contains complete initial conditions. results/ contains per-trajectory outcomes, qualification features, predictions and the summary tables. Each profiles archive holds the fitted binary lengths and release evidence for one panel. The two additional bytes are given by the centered and shifting columns in each capacity CSV.
- results/decisions.csv records the requested load, decision and outcome. results/designs.csv records grid limits and observed prefixes per design. The grid is coarse and finite. A pass at 80% establishes no limit above that value. A pass at one level cannot guarantee success at smaller, untested levels.
- results/admission.csv compares accepting everything, a constant 40% ceiling and predicted ceilings. results/accuracy.csv evaluates the predictions by chassis. results/conditions.csv separates normal requests from combined degradation. The latter requires external exclusion. The estimator cannot sense these conditions automatically.
- repeat.py is a supplementary, post hoc robustness check. It draws four new conditions at each nonzero predicted limit using seeds 417281 and 802620. It reuses chassis, changes starting conditions and does not change the model. See results/repeat_summary.csv and results/repeat_designs.csv.
- residual.py aggregates starts across classes by unique chassis and evaluates an exploratory 20 percentage point reduction in each estimate. This additional analysis uses the original trajectories. It does not modify the firmware. See results/residual.csv.
- results/frozen.sha256 and results/inputs.sha256 cover the original evaluation code and inputs. results/extra.sha256 covers the supplementary inputs. SHA256SUMS covers the complete distributed study.

## Verify and regenerate

Use a clean extracted copy for each rerun. From the archive root, with GNU tools, g++ supporting C++17, Python 3, NumPy, Python Playwright and Chromium on PATH, regenerate the analysis from the archived raw data. Check the distributed checksums before regenerating outputs.

```sh
sha256sum -c --quiet SHA256SUMS
python3 assess.py
python3 repeat_analysis.py
python3 residual.py
python3 report.py
python3 tests/calculator.py
```

To repeat the physics experiments, use Linux, Bash, OpenMP, Docker, NumPy 2.3.5 and scikit-learn 1.8.0. Training and generating the initial conditions can be skipped when using the frozen inputs and tables supplied here. These commands overwrite working results. Version and solver differences can change contact trajectories. The image uses the ROS Jazzy base and Ubuntu package repositories.

```sh
set -e
mkdir -p inputs results build
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
python3 panels.py learn
bash fast.sh learn
python3 learn.py
python3 panels.py test gztest
sha256sum -c --quiet results/frozen.sha256
sha256sum -c --quiet results/inputs.sha256
bash fast.sh test
docker build -t tw-balance:jazzy-harmonic .
export GZ_CONTAINER=tw-capacity
docker run -d --name "$GZ_CONTAINER" tw-balance:jazzy-harmonic sleep infinity
bash gz.sh
bash repeat.sh
docker rm -f "$GZ_CONTAINER"
python3 assess.py
python3 repeat_analysis.py
python3 residual.py
python3 report.py
```

For the Uno tests, use Arduino AVR Boards 1.8.8, avr-g++ 7.3, Node.js and npm. Provide an extracted boards directory and put the AVR compiler tools on PATH. The test executable exercises the estimator with recorded sensor input. Emulator timings exclude real peripherals, application scheduling and sensor processing.

```sh
bash avr/uno.sh /path/to/arduino-avr-1.8.8
npm install --prefix build/deps --no-save avr8js@0.21.1
export NODE_PATH="$PWD/build/deps/node_modules"
bash tests/verify.sh
bash avr/serial.sh
```

The installable library is a copy of the firmware subset. If retraining changes the forest, copy src/LoadModel.inc into Tiltrum/src before rebuilding the examples. Re-run all checks after any change. Run python3 package.py from the study directory to produce both ZIPs in its parent.
