# Balancing unfamiliar two-wheel robots

## Finding

For a new chassis, start with the **retuned guard** in `guarded_balance.hpp`. It uses the same five starting gains on every robot, compensates for persistent position error, and reduces its gain during rapid reversals of the motor command. The controller needs a pitch estimate, gyro rate, forward speed and displacement. It does not need the body mass, center of mass, payload, inertia or torque limit as numerical inputs. The estimator still needs calibrated encoders and wheel radius. The drive must accept a normalized torque command.

The final comparison had 40,320 runs. All nine configurations used the same 4,480 cases. A second pass at twice the physics rate checked numerical sensitivity. The results are evidence about these simulations only.

| Controller configuration | Eight familiar chassis, 3,584 trials | 128 new designs, 896 trials | New designs passing all 7 conditions |
|---|---:|---:|---:|
| Retuned guard | 93.4% | **83.6%** | 70 |
| Radius schedule | **98.1%** | 80.4% | 65 |
| Guarded integral | 84.0% | 73.5% | 52 |
| Observer + RLS | 76.2% | 71.2% | 22 |
| Integral trim | 75.7% | 63.4% | 41 |
| Offset observer | 67.1% | 59.7% | 12 |
| Nominal LQR | 46.7% | 40.0% | 0 |
| Fixed feedback | 45.8% | 38.8% | 0 |
| Tilt PD | 0.6% | 0.6% | 0 |

![Pass rates and intervals](results/final/controller_comparison.png)

The same starting gains passed 749 of 896 trials on new designs. Of the 147 failures, 53 exceeded the pitch threshold and 94 missed at least one recovery criterion. The hardest condition combined reduced motor authority, low grip, delay, a moving mass and a push. Only 80 of 128 trials passed. The high centered load alone passed 122 of 128. Treating a pass as universal would hide substantial failures.

Wheel radius was useful for selecting gains in the original eight designs, where bigger robots often had larger wheels. In the new designs, radius and body height were sampled independently. The radius schedule lost 38 cases the retuned guard passed, while gaining nine. A paired bootstrap that resampled entire new designs 10,000 times put the retuned guard's advantage at 0.7 to 6.1 percentage points (95% percentile interval). The retuned guard's own interval was 79.4% to 87.7%. These intervals describe sampling under this generator. They exclude modeling errors and cannot predict reliability for a particular real robot.

![Illustrative trial with a moving mass](results/final/load_shift.png)

Trial 3686 was chosen to show how both controllers can stay upright while only one comes to rest. Its body center of mass was 42 cm above the axle, with 46 mm radius wheels. Both body motion and encoder readings are available in the two trace CSVs.

## Scoring

Each trial lasts 10 seconds at 200 control updates per second. A run ends early when absolute balance error exceeds 35 degrees or the axle moves over 3 m from its start. A completed run passes only if every condition below holds.

- Peak absolute axle displacement is at most 75 cm.
- During the final second, root mean square (RMS) balance error is at most 2 degrees.
- In that second, RMS forward speed is at most 6 cm/s and RMS position error is at most 10 cm.

Balance error is measured from the angle that places the combined center of mass over the axle. A robot with an offset payload can balance at a nonzero body angle. The evaluator sees the true mass distribution. The controllers never see it. Position and speed for scoring use the simulated ground motion, so wheel slip can spoil the result even with perfect encoder regulation. Tilt PD is a deliberately limited baseline that lacks wheel feedback. Its score includes position and velocity errors.

## Robots and disturbances

The eight reference bodies range from 0.45 to 13 kg empty, with center of mass heights from 8 to 59 cm above the axle. Each gets 64 independent variants per condition. Earlier experiments on these families influenced controller design, so the final trials use new random draws but familiar families. The second panel uses 128 additional designs generated after fixing the controllers. Each sees all seven conditions once, with independent construction and sensor variation. It is the more useful generalization test.

The 128 designs use nominal mass 0.4–14 kg and height 0.07–0.62 m, sampled log-uniformly. Other nominal ranges are wheel radius 32–115 mm, total wheel mass 13–32% of body mass, body radius of gyration 35–115% of height, combined torque limit 0.36–1.30 times body weight times radius, motor lag 8–22 ms and unloaded wheel speed 1.7–3.9 m/s. Some combinations are intentionally difficult. No feasibility filter removes them.

Every trial starts from rest with random signed pitch of 1–7 degrees. Construction variation is ±7% body mass, ±10% height and radius of gyration, ±12% torque and ±18% lag. Friction coefficient is 0.55–0.95 and command delay 0–10 ms in 5 ms increments unless specified. Load percentages and heights use the nominal empty body.

| Condition | Disturbance |
|---|---|
| Empty | Startup without cargo |
| Low load | Centered point mass of 40–80% of body mass at 0.55 times body height |
| High load | Same mass range at 1.85 times body height |
| Off-center | Same mass range at 1.18 times body height with signed horizontal offset of 14–30% of height |
| Sliding load | Same geometry, moving from center to the offset over 0.48 s starting at 3 s |
| Push | Empty robot, 0.10 s push at body COM height starting at 3 s. Impulse divided by total mass is 0.14–0.42 m/s |
| Combined stress | Sliding load and simultaneous push, torque reduced by 32%, no-load speed reduced by 17%, lag increased by 25%, grip 0.32–0.55 and delay 10–20 ms |

## Model and assumptions

Two identical side-by-side wheels receive equal torque. The planar model tracks axle position x, forward body tilt θ and wheel rotation expressed as rolling distance y. Both wheels are combined. Positive pitch leans forward. Total translating mass M includes the wheels. Wheel rotational inertia divided by radius squared is W, modeled as 0.6 times total wheel mass. Body mass is m, COM height h, pitch radius of gyration k, wheel radius r. The prescribed payload of mass p is at body-frame height l and offset d. For a moving load d follows a quintic smooth step. Dots indicate time derivatives.

    H = m h + p l
    a = H sin θ + p d cos θ
    b = H cos θ − p d sin θ
    J = m(h² + k²) + p(l² + d²)

    M ẍ + b θ̈ = F + P − 0.22 M ẋ + a θ̇² + p(2 sin θ ḋ θ̇ − cos θ d̈)
    b ẍ + J θ̈ = g a − τ + P h cos θ − p(2 d ḋ θ̇ + l d̈)
    W ÿ = τ/r − F

P denotes the horizontal push. Motor torque τ acts on the wheels with opposite reaction on the body. The solver chooses the contact force F required to match wheel and ground speeds after a step, then clips it to ±μMg. This approximates dry friction with constant normal load. A current-controlled motor model clips torque against a speed-dependent voltage limit and applies first-order lag. Accelerations update velocity with a constant-acceleration step for position. Control uses 5 ms periods with 1 ms physics steps. The numerical check uses 0.5 ms steps.

An axle IMU model includes horizontal acceleration in apparent gravity. The 1.5 s complementary filter integrates noisy gyro readings and corrects them with the apparent angle. Noise standard deviations are 0.32 degrees/s and 0.9 degrees, with per-run biases up to ±0.16 degrees/s and ±0.23 degrees. The estimate starts from a stationary, noisy attitude reading. The quantized wheel encoder is relative to the body. Odometry adds the change in measured body angle to relative wheel rotation and estimates speed over 30 ms.

Missing effects include lateral tip-over, yaw, uneven ground, flexible loads, backlash, thermal limits, battery dynamics, IMU vibration, real processing jitter and operator safety. Startup assumes a stationary pose near upright. The 35-degree cutoff is a simulation convention. No stability proof, hardware trial or MCU timing measurement was performed.

## Controller design

The basic command is the sum of pitch, pitch rate, speed and position feedback, optionally with integral action. Commands are fractions of available combined torque. Two feedback gains suffice for the tilt-only PD baseline. Nominal LQR is a discrete linear quadratic regulator synthesized for a 2.5 kg unloaded body. The fixed four-gain variant was optimized across varied bodies. Integral trim adds accumulated position error with a clamp and conditional anti-windup.

The offset observer uses a filtered momentum approximation to estimate a gravity bias. Its RLS variant uses regularized scalar recursive least squares to estimate an angular response multiplier from 50 ms windows, then adjusts the gain within limits. It does not identify a full physical model.

All three guarded controllers use this rule. Detect successive positive and negative commands above 28% in magnitude. After three successive reversals spaced no more than 110 ms apart, multiply all feedback by 0.74, bounded below by 0.15 of the starting gains. After 700 ms without such a direction change, recover toward the starting gain with a 14 s time constant. This heuristic can mistake a disturbance for oscillation.

- Guarded integral reuses the first integral gains.
- Retuned guard uses one set of gains optimized with the reversal rule enabled over a broader design range.
- Radius schedule linearly blends those two gain sets between 38 and 70 mm wheel radius and clamps outside that interval. It uses the same reversal rule.

The first search used 96 generated training cases. The second used 152 new training cases with more tall and low-torque robots. Both used differential evolution on log gains and a continuous loss for motion, saturation, input changes, final errors and early stops. Earlier exploratory trials on six, then eight, chassis informed revisions. Expanding the gain reduction range helped the mini only slightly while increasing falls elsewhere. The final panel used a fresh seed with all choices fixed. The comparison ranks these implementations with their particular tuning budgets. It cannot establish a general ranking of controller families.

## Lightweight prototype

The C++11 header contains both leading control laws. Default construction selects the retuned guard. Passing wheel radius in meters selects the radius schedule. The update function expects pitch in radians, pitch rate in radians per second, speed in m/s and displacement in meters every 5 ms. Reset by constructing a new object. The header takes processed measurements and outputs a torque fraction. It has no sensor drivers, current loop, calibration, shutdown handling or hardware interfaces.

The controller object used 36 bytes on the test host with 32-bit floats. This excludes stack, program storage, filters, buffers and drivers. The default algorithm was tested separately with float32 controller arithmetic and a double-precision plant. It passed 749/896 new-design trials and 3,344/3,584 familiar trials. Six and eight respective pass flags changed relative to double precision. Radius scheduling already used the float32 header in the main tests. Halving the physics step changed 5 of 896 new-design flags for the double-precision retuned guard and 4 of 896 for the radius schedule.

**Before hardware use**, characterize torque response and delay, verify sensor signs and wheel scale, measure worst-case timing and provide independent limits, a cutoff and a supported test fixture. Direct PWM generally does not realize the commanded torque. A useful next experiment would compare measured motor response against the simulated range and test the controller on a secured chassis.

## Reproduction

Use Linux with g++ supporting C++17 and OpenMP, plus Python 3.12 and the packages in `requirements.txt`. Run from this folder. The Python driver compiles the headless simulation library. No renderer or online data is required.

```sh
python3 -m pip install -r requirements.txt
g++ -std=c++17 -O2 -fopenmp model_checks.cpp -o model_checks
./model_checks
python3 final_test.py
python3 verify.py
python3 figures.py
python3 replay.py 3686 --method "Retuned guard"
```

- `results/final/` contains the primary study. Join `test_cases.csv` with `outcomes.csv` or `half_step.csv` on id. Within the new-design group, rep is the design index in `chassis.csv`. For named bodies it is a trial index.
- `breakdown.csv` gives counts by chassis group, condition and method. `named.csv` and `novel.csv` keep the two populations separate. `convergence.csv` records sensitivity to time step. `design_uncertainty.csv` reports the bootstrap. Replays show measurements before each update.
- `bench.py` and `extend.py` rerun the earlier studies using saved settings. Their data are under `results/` and `results/followup/`. The optional `--tune` flag refits and overwrites the corresponding gain file. Use a copy for experiments. The single-precision header stores the original endpoint coefficients explicitly.
- `model_checks.cpp` checks equilibrium, independent no-slip acceleration, instability under gravity, traction limits, moving-load momentum, mirror symmetry and controller bounds. These checks establish consistency with the chosen equations.
- For a custom trial, use the column order in `bench.PARAMS`. All units are SI except that delay counts 5 ms periods, counts denotes encoder counts per revolution and seed is a nonzero 32-bit integer. Tilt and bias inputs are radians or radians/s. The outcome angle columns use degrees. Terminal metrics are blank for terminated runs. Saturation time measures requests above 99% of maximum. Travel denotes maximum absolute displacement from the origin.
