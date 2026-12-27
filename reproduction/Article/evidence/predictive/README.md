# Predicting motor saturation and gear reversals on an Arduino Uno

## What changed

The controller now predicts the next **21.7 ms** of motion every 5 ms. It uses the angular response and effective pendulum length learned during balancing. It forecasts the torque available at the projected wheel speed, how much farther the body will rotate under braking, and how much gear travel remains before a reversal can transmit torque.

**Both predictors together passed 6,865 of 7,168 new trials (95.77%).** The previous online identification controller passed 6,802 (94.89%). The improvement was 0.88 percentage points. Of 1,024 new designs, 797 passed all seven tests, up from 747. On the earlier 512-design comparison the same change raised the score from 95.51% to 96.04%.

![Pass rates by disturbance](results/comparison.png)

### Which configuration to use

The single [Uno header](TwoWheelPredictive.h) provides two configurations. Both continuously learn the response of the robot.

- **TwoWheelPredictive** includes both corrections. I would test this first on a gearbox with noticeable play.
- **TwoWheelSaturationOnly** is the simpler starting point for a tight transmission or a direct drive. It was slightly faster in emulation.

| Test on the same 1,024 new designs | Original adaptive | Saturation only | Both predictors |
|---|---:|---:|---:|
| Standard gear play, 0.35° to 2° | 94.89% | 95.81% | 95.77% |
| Zero gear play | 96.08% | 96.22% | 95.84% |
| Doubled gear play, 0.7° to 4° | 90.08% | 92.62% | 92.90% |

The saturation-only version passed 6,868 / 7,168 trials. The full controller passed 29 cases that saturation-only missed and lost 32 that saturation-only passed. The 95% paired interval for the difference was −0.25 to +0.18 percentage points. With doubled gear play the difference favored the full version by 0.28 points, with an interval of −0.15 to +0.71. The incremental benefit of gear compensation remains uncertain. With zero clearance, enabling it cost 0.38 points. Backlash compensation alone passed 6,835 trials (95.35%).

The full controller gained 115 cases and lost 52 against the original. Its 95% paired improvement interval was +0.52 to +1.26 points. The full score interval was 95.20–96.32%. The bootstrap resampled whole designs with their seven related trials, 10,000 times. These are sampling intervals under the simulated design distribution. They exclude physical modeling errors.

### Failure limits and motor sizing

There were 303 failures with both predictors. Of these, 223 exceeded the pitch cutoff and 80 completed without meeting all the recovery criteria. Combined stress accounted for 188 failures. Standalone pushes and fixed off-center loads were slightly worse than with the old controller. Median peak axle displacement rose from 15.7 to 16.2 cm.

Use the drive ratio below to put the results in context.

    drive ratio = combined rated torque / (wheel radius × 9.81 × loaded body mass)

Loaded body mass includes cargo and excludes the wheels. Torque is the combined scenario rating before instantaneous speed, voltage and mechanical losses. This number is used only for analysis. The controller never receives it.

| Drive ratio | Full controller | Pass rate |
|---|---:|---:|
| Up to 0.25 | 324 / 477 | 67.92% |
| Over 0.25 through 0.35 | 874 / 947 | 92.29% |
| Over 0.35 through 0.50 | 1,657 / 1,699 | 97.53% |
| Over 0.50 through 0.75 | 2,371 / 2,390 | 99.21% |
| Over 0.75 | 1,639 / 1,655 | 99.03% |

The subset with a ratio of at least 0.50 passed **4,010 / 4,045 (99.13%)**. These cases also differ in payload and test severity. Use this observation as a sizing clue. Motor choice still needs a test on the actual drivetrain. A paired rerun increasing only the rated torque by 30% raised the full controller's overall result to 97.11%. This is an idealized change since a real motor swap can change mass, inertia and gearing too.

### How the physics behaved

- Mean time at the modeled motor voltage limit fell from 164 ms to 104 ms per trial. The share of total simulated time at the limit fell from 1.69% to 1.07%. Voltage clipping is measured inside the motor model after quantization and the dead zone.
- Mean time requesting more than 99% of normalized torque fell from 163 ms to 56 ms. This is a different measurement from actual voltage limiting.
- Average transitions from free gear travel to tooth contact fell from 71.3 to 61.2 per trial. Saturation-only recorded 59.6. The reduction relative to the original comes mostly from the saturation predictor.
- The backlash estimator chose the correct side of the gap on 88.1% of sampled near-flank readings. This checks every 23rd trial at control cadence when actual travel reached at least 95% of the simulated half-gap. The continuous position discrepancy averaged 0.29 half-gaps across all sampled readings.
- In the 35% drive reduction test at 2.5 s, both predictors passed 92.41%, up from 91.21%. This change scales the applied motor command before the dead zone.
- Extending the first 256 designs to one minute gave 1,722 / 1,792 (96.09%) with both predictors versus 1,705 / 1,792 (95.15%) with the original. The last second is scored at the new endpoint and travel limits apply throughout.

![Illustrative reversal and braking trace](results/recovery.png)

Case 237 was selected to show a successful recovery where the original and saturation-only controllers exceeded the pitch threshold. The two predictors kept the balance error below 9.3°. The complete trace extends to 10 seconds. See [original](results/case237_11.csv), [saturation only](results/case237_17.csv) and [full](results/case237_16.csv). This illustration is one of the 29 gains relative to saturation-only.

## How to use the standalone C++11 header

Copy [TwoWheelPredictive.h](TwoWheelPredictive.h) into the Arduino sketch directory. The controller accepts processed measurements and returns a signed fraction of available torque. Use one persistent instance. Positive pitch means a forward lean and positive drive must rotate the wheels forward. Call update every 5 ms with a fixed cadence.

```cpp
#include "TwoWheelPredictive.h"
TwoWheelPredictive balance;

float controlTick(float pitchRad, float gyroRadPerSec,
                  float speedMetersPerSec, float displacementMeters) {
    return balance.update(pitchRad, gyroRadPerSec,
                          speedMetersPerSec, displacementMeters);
}
```

Use TwoWheelSaturationOnly in place of TwoWheelPredictive for the alternate build. Call reset() while supported and stationary at the start of an independent run. Set the displacement origin at the same time. The controller does not implement a sensor driver, encoder interrupts, current control, arming, fall detection or an emergency stop. Raw PWM will generally have a different response from normalized torque. The included example.cpp is a host-side API check. The AVR probe is an emulator harness with BREAK instructions and must not be flashed as robot firmware.

### Uno timing and memory

The Arduino AVR GCC 7.3 toolchain compiled the bundled header for an ATmega328P at 16 MHz with size optimization. An AVR8js 0.21.1 instruction emulator replayed 24,000 samples per version from 12 simulated trajectories. All returned commands matched the desktop simulation at the saved precision.

| Observed measurement | Both predictors | Saturation only |
|---|---:|---:|
| Controller object | 114 bytes | 114 bytes |
| Probe static SRAM, including I/O | 134 bytes | 134 bytes |
| Observed stack high-water mark | 76 bytes | 75 bytes |
| Flash, including initialized data | 7,370 bytes | 6,796 bytes |
| Median time | 1.439 ms | 1.307 ms |
| 99th percentile | 1.856 ms | 1.718 ms |
| Slowest observed | 1.955 ms | 1.792 ms |
| Fraction of 5 ms at slowest observed update | 39.1% | 35.8% |

The probe leaves about 3.05 ms at the slowest observed full-controller tick. Real IMU access, sensor fusion, encoder servicing, motor outputs, serial activity, the Arduino runtime and interrupt overhead must share that time. No physical Uno or robot was connected. Other inputs and interrupts could take longer. Verify direction, timing, current limits and travel with the robot supported and provide an independent cutoff before free balancing.

## Prediction method

The previous controller estimates effective length L and normalized angular response B from changes in gyro rate, encoder speed and filtered motor commands every 30 ms. It retains position trim, anti-windup and automatic reduction of feedback gains during rapid reversals. Four additional quantities expose the unsaturated request, pitch gain K, damping time T and the tracking contribution.

The new predictor uses a single scalar command over a 21.735 ms horizon H, recalculated at 200 Hz. It uses an approximate actuator model and an analytical correction. No iterative trajectory optimizer runs on the Uno.

1. Low-pass filter the inferred external acceleration in drive units, using the change in gyro rate divided by B and the filtered recent drive. Denote this estimate by F and the lagged drive by U.
2. Predict forward speed as v + H·L·B·U and pitch rate as ω + H·B·(F − U). Approximate the positive and negative torque limits using a linear torque-speed envelope. Clip the magnitudes to 0.24–1.0. These are estimated soft limits. A hard final clamp enforces ±1.
3. Estimate the signed pitch excursion needed to arrest rotation using ω_pred·|ω_pred| divided by twice the estimated available angular deceleration. Bound this term to ±0.15 rad. Combine it with projected tilt, tracking demand and a disturbance correction for weak responses.
4. Integrate a damped virtual rotor speed in half-gap units, stop at either gear flank and forecast the remaining clearance toward the next demanded direction. This surrogate uses only the history of motor commands. It has no direct observation of the actual gap. Estimated free travel reduces the expected response to a new command.
5. Let q be the fraction of the new command expected to act over the horizon and C = K·H·(T + H/2)·B. The linearized future command relation is u = adjusted demand − C·q·(u − U). Solve it once as u = (adjusted demand + C·q·U)/(1 + C·q). Blend toward that forecast as saturation risk rises. Advance take-up on reversal, taper the drive while closing the gap and apply the torque-speed limit.

The numerical coefficients are tuned approximations. There is no proof of feasibility or stability for arbitrary bodies. The implementation is in [predictive.hpp](predictive.hpp) and [identify.hpp](identify.hpp), combined by [single_header.py](single_header.py) for the standalone header.

## Simulation protocol

Controller gains were selected on development seeds before drawing 1,024 new nominal designs with seed 347851960. The earlier 512 designs were used for diagnostics and replication only. All methods start from rest with the same initial estimates, construction variations, noise streams and disturbances per case. No cases were excluded. The archived 132,608 outcome rows include matched controllers, repeat time steps, stress tests and replications. Only 1,024 designs are new.

The model is planar with two identical driven wheels. It retains nonlinear gravity and moving payload reaction, a current-controlled motor approximation with rotor inertia, voltage sag, lag, command quantization, friction, dead zone and a speed limit. Each gear can travel freely across its gap and engages by a unilateral inelastic impulse. The gear and tire contact constraints are solved together. Ground contact includes static and kinetic friction, rolling resistance, a patch of changed grip and grade. An axle IMU experiences acceleration, bias and noise. A complementary filter and quantized encoders give the controller pitch, angular rate, speed and displacement. Encoders can be on the motor or wheel side.

- Nominal body mass spans 0.4–14 kg, center-of-mass height 7–62 cm, wheel radius 32–115 mm and no-load speed 1.7–3.9 m/s. Wheel radius and height are sampled independently. Normal backlash is 0.35–2°, floor grade ±1.5°, nominal motor lag 8–22 ms and random starting tilt ±1–7°. The generator also varies construction, actuator and sensor parameters.
- Low and high loads are 40–80% of nominal empty body mass at 0.55 or 1.85 times the nominal center-of-mass height. An off-center load sits at 1.18 times that height with a horizontal displacement of 0.14–0.30 times the height. Sliding loads reach that offset in 0.48 s starting at 3 s. A push lasts 0.10 s from 3 s and its impulse divided by total mass is 0.14–0.42 m/s.
- Combined stress applies both moving load and push. It reduces torque by 32%, reduces no-load speed by 17%, adds 25% motor lag and raises command delay from 0–10 to 10–20 ms. The coefficient of static friction drops from 0.55–0.95 to 0.32–0.55 before patch effects.
- A 10 s trial ends early beyond 35° of true balance error or 3 m displacement. Passing requires peak displacement at most 75 cm and last-second RMS balance error, speed and displacement within 2°, 6 cm/s and 10 cm. The scorer accounts for load offset and slope. Only the simulator sees the true geometry.
- With all 1,024 designs, halving the 1 ms physics step yielded 95.80% and changed 60 individual outcomes. In the first 256 designs, 0.25 and 0.125 ms gave 95.59% and 95.42%. Slip time and individual contact impulses are resolution sensitive. Approach energy is a diagnostic proxy for an inelastic contact. These runs cannot establish gearbox durability.

The parameter ranges are engineering assumptions carried over from the earlier study. No particular build was measured. Missing effects include yaw, lateral tipping, independent motor mismatch, dynamic changes in normal load, structural flexibility, tooth elasticity, uneven terrain, motor heating and software timing jitter.

## Reproduce the results

Use Linux, Python 3.12, g++ with OpenMP and the pinned requirements. Run from this directory. The simulation can be rerun without an AVR installation. The timing commands require the AVR GCC toolchain on PATH and Node.js. Existing timing records are included.

```sh
python3 -m pip install -r requirements.txt
sh run.sh
npm install --ignore-scripts --no-audit --no-fund avr8js@0.21.1
sh avr_check.sh > results/avr.txt
sh avr_check.sh sat > results/avr_sat.txt
python3 validate.py
```

[Summary](results/summary.csv) covers every panel. [Paired intervals](results/paired.csv) show differences as full minus comparator. [Case parameters](results/cases.csv) join to [main outcomes](results/main.csv) by id. [By condition](results/by_condition.csv) and [by drive ratio](results/by_drive.csv) give counts. The replication panel uses previous_cases.csv. Results with changed physical conditions retain the same id. Scripts in [compare.py](compare.py) and [backlash_check.py](backlash_check.py) define each change. Times are in seconds and lengths in meters. Angle inputs are in radians. Output columns ending in deg use degrees. Delay counts 5 ms ticks. Terminal RMS values are blank for terminated runs.
