# Estimating whether a two-wheel robot can recover

**The new controller passed 10,363 of 10,752 trials (96.38%) on 1,536 fresh simulated robot designs.** The previous predictive controller passed 10,334 (96.11%) on exactly the same cases. The clearest benefit was the ability to warn of a fall. The improvement in balance was small and varied with the physics time step.

## What passed

Every design faced all seven scenarios. The controller started each trial near upright with the same initial parameter estimates. No trials were excluded for weak motors, low reserves or warnings.

| Test | Previous passes | Recovery passes | Recovery rate |
|---|---:|---:|---:|
| Empty | 1,532 | 1,533 | 99.80% |
| Low payload | 1,533 | 1,533 | 99.80% |
| High payload | 1,530 | 1,531 | 99.67% |
| Off-center payload | 1,484 | 1,486 | 96.74% |
| Moving payload | 1,470 | 1,483 | 96.55% |
| Push | 1,507 | 1,511 | 98.37% |
| Combined stress | 1,278 | 1,286 | 83.72% |
| **Total** | **10,334** | **10,363** | **96.38%** |

- A pass required staying within 75 cm of the start over 10 seconds. In the final second the RMS limits were 2° of true balance error, 6 cm/s of speed and 10 cm of displacement. The simulation stopped beyond 35° of true balance error or 3 m of travel. A “fall” means crossing the 35° cutoff. The scorer accounts for moving loads and grade.
- **1,222 of 1,536 designs (79.56%) passed all seven tests**, up from 1,205. The controller stayed upright for 10,456 trials (97.25%). Of 389 failures, 296 crossed the pitch cutoff and 93 completed but missed a travel or settling requirement. Combined stress accounted for 250 failures.
- Matched comparisons show 67 newly passing cases and 38 newly failing cases. Eighteen falls were prevented and 11 were introduced. The sets of changed pass outcomes and changed falls overlap. Median peak displacement increased from 16.06 to 16.16 cm.
- A paired bootstrap resampling whole designs 10,000 times gave a 95% interval of 95.98–96.77% for the recovery pass rate and +0.08 to +0.46 percentage points for the improvement over the previous predictor. The saturation-only version passed 10,347 cases (96.23%). The paired interval against it was −0.03 to +0.33 points. Sampling uncertainty excludes simulator error.
- With a 0.5 ms physics step instead of 1 ms, 79 recovery outcomes changed. The paired improvement shrank to +0.09 points, with a 95% interval of −0.07 to +0.27. The advantage cannot be assumed to survive every change of model or hardware.

![Two contrasting examples with pitch and estimated reserve](results/traces.png)

These are the first trial IDs where a previous fall became a pass and a previous pass became a fall. Shading covers the moving load. Lines stop at the last sensor sample before termination. The warning is advisory. The controller begins changing its feedback continuously before the alarm threshold is reached.

## How useful is the estimate?

The **monitor-only** test runs the estimator while leaving the previous commands unchanged. This avoids crediting an intervention for the quality of its own warning. In this comparison the estimator warned in all 303 trials that subsequently fell. The final uninterrupted warning started a median **335 ms** before the cutoff, with a 10th to 90th percentile range of 140–578 ms. The shortest lead was 60 ms. A simple 15° threshold on the measured body pitch had a median final lead of 145 ms.

A warning was active at least once **100–500 ms before 293 of those 303 falls**. In the other 10 falls the warning came late. There were warnings in 79 of 10,449 non-falling trials (0.76%), including 62 full passes. Of 382 trials with a warning, 303 fell (79.3%). These counts use one vote per trial. With active recovery, all 296 falls had warnings, 286 had a warning in the 100–500 ms window and 80 of 10,456 non-falling trials also had warnings. Treat the warning as evidence of low reserve. Cutting torque at the warning could turn a recoverable situation into a fall.

![Fall frequency one second after a reserve measurement](results/reserve.png)

For this diagnostic, the estimator was sampled once at 3.50 s, after the push and load shift ended. Of 1,536 combined-stress trials, 1,479 were still running under the previous policy. Among those with zero or negative reserve, 108 of 125 fell within one second. Above 0.5 reserve, 3 of 1,142 fell in that interval. The 57 earlier terminations remain in the main score. The [checkpoint data](results/checkpoint.csv) include both policies. This diagnostic was computed after the main run. The numbers describe these simulated conditions and do not calibrate a probability for any particular real robot.

## What the controller computes

Every 5 ms the [standalone C++11 controller](TwoWheelRecovery.h) uses fused pitch, gyro rate, encoder speed and displacement. No future disturbance times, body dimensions, motor ratings, floor characteristics or true loaded balance angles enter the feedback. Encoder conversion requires a known wheel radius and encoder scale. At startup the body should be supported close to upright and at rest.

1. [Online identification](identify.hpp) updates angular response B and effective length L from gated, fading least-squares fits on 30 ms windows. B represents pitch acceleration in rad/s² per unit drive. L approximates how wheel velocity changes as the body rotates. Both are effective parameters with bounded starting values. Very little motion or prolonged saturation can prevent accurate identification.
2. The [drive predictor](predictive.hpp) estimates lagged drive U, free pitch acceleration in drive units F and which side of the gear clearance is engaged. It also forecasts speed-dependent torque limits, braking excursion and gear take-up over 21.7 ms.
3. [Recovery](recover.hpp) estimates a separate reserve for the unstable pitch motion, projecting through 19–31 ms of actuation and reversal delay. A mismatch between measured wheel speed change and the gyro-based rolling prediction reduces estimated authority by up to 48%. This proxy can also respond to a shove or encoder error. It cannot uniquely identify friction or slip.
4. Low reserve or a sudden change of speed raises a filtered intervention weight. Feedback then changes the relative contributions of lean, angular rate, short-term velocity change, position, inferred load and predicted torque demand. The existing drive predictor applies saturation and backlash compensation to that request. The final signed drive is limited to ±1. The estimator continues learning from the command actually requested.
5. Sixteen consecutive negative estimates set the warning. Positive reserve above 0.15 clears it. This hysteresis prevents rapid toggling. The controller keeps trying to balance even when the warning is active.

### Reserve calculation

In a local linear approximation with pitch error e and angular rate ω, the robot obeys e″ ≈ a·e − B·u. Let λ = √a. The quantity λ·e + ω grows exponentially without correction. The drive needed to prevent further growth is (a·e + λ·ω)/B. The implementation replaces pure gravity acceleration with a blend of predicted gravity and measured motion, then advances the estimate by a short horizon H.

    a = 22 / L
    e = pitch + trim + 0.045 · wheel_speed
    d = 0.6 · a · e + 0.4 · B · F
    Δω = H · (d − B · U)
    needed = [d + a · H · (ω + Δω/2) + √a · (ω + Δω)] / B
    reserve = directional_drive_available − |needed|

Available drive is a clipped linear function of projected wheel speed in the required direction, reduced by the rolling mismatch. The constants are approximations, including the acceleration scale of 22 m/s² and the velocity correction for pitch-filter lag. A positive reserve estimates headroom in normalized drive units. The estimate is local and model-dependent. It cannot certify the existence of a recovery trajectory or account for every future change in load, grip or battery voltage.

## Arduino Uno integration

Use one object per robot. Call update at a fixed 200 Hz and feed it finite, synchronized measurements. Positive pitch tips forward. Positive commanded torque must drive the axle forward. The sensor fusion, encoder conversion, driver current loop and independent safety interlocks belong in the surrounding firmware.

```cpp
#include "TwoWheelRecovery.h"
TwoWheelRecovery balance;

// Once per 5 ms, after acquiring the sensor sample
float tick(float pitchRad, float gyroRadPerSec, float speedMps, float positionM) {
    float request = balance.update(pitchRad, gyroRadPerSec, speedMps, positionM);
    // Read balance.margin(), balance.warning() and balance.intervention() here.
    return request;
}
```

Use `TwoWheelMonitor` to record reserve while retaining the previous predictor's drive commands. Reset the object only with the robot stationary and supported. The signed request represents a fraction of current-limited torque. Direct PWM control needs a characterized driver mapping. [example.cpp](example.cpp) checks the API on a host computer.

| Measurement | 16 MHz ATmega328P |
|---|---:|
| Controller state | 140 bytes |
| Probe static SRAM, including I/O | 169 bytes |
| Observed stack high-water mark | 156 bytes |
| Flash, including initialized data | 9,932 bytes |
| Median controller update | 2.182 ms |
| 99th percentile | 2.694 ms |
| Slowest observed update | 2.772 ms |
| Time left in a 5 ms period at that update | 2.228 ms |

AVR GCC 7.3 compiled the header with size optimization. AVR8js 0.21.1 replayed 28,066 ticks across 18 simulated trajectories, including 648 warning ticks. Commands, margins, warning states and intervention weights matched the host at saved precision. The [emulation record](results/avr.txt) covers the controller and probe only. The earlier predictor used 114 bytes of state and peaked at 1.955 ms in a different replay. The observed maximum is not a worst-case bound.

No physical robot or Uno was connected. The remaining time must cover sensor reads, filtering, encoder interrupts, actuator updates and firmware overhead. Measure total latency under load. Start with wheels clear and a supported chassis to confirm signs, current limits and cutoff behavior. Use a tethered rig and independent travel and tilt protection before free balancing. The emulator probe has no device drivers and should never be flashed to the robot.

## Timing, hardware and stress tests

| Paired change | Trials per policy | Previous | Recovery |
|---|---:|---:|---:|
| Main test | 10,752 | 96.11% | 96.38% |
| Earlier 1,024 designs | 7,168 | 95.77% | 95.88% |
| Physics step of 0.5 ms | 10,752 | 96.11% | 96.21% |
| Physics step of 0.25 ms | 1,792 | 96.82% | 96.76% |
| Run for 60 s | 1,792 | 96.99% | 97.27% |
| Reduce command by 35% after 2.5 s | 3,584 | 93.53% | 93.89% |
| Double backlash | 3,584 | 93.39% | 93.30% |
| Reduce floor grip by 40% | 3,584 | 94.00% | 94.20% |
| Increase rated torque by 30% | 3,584 | 97.18% | 97.18% |
| Add one 5 ms command delay | 10,752 | 95.35% | 95.38% |
| Raise minimum drive ratio to 0.50 | 10,752 | 98.31% | 98.34% |

The subsets are the first 256 or 512 fresh designs, with all seven scenarios retained. For comparison, their original recovery pass rates were 96.76% and 96.71%, respectively. The one-minute test uses the new final second for scoring and applies travel limits throughout. The last two rows are exploratory follow-ups to the locked test. The extra delay matters because the primary model allows some commands with zero additional sample delay, while the physical processor will always take time.

### Motor sizing

    drive ratio = combined rated torque / (wheel radius × 9.81 × loaded body mass)

Loaded body mass includes cargo and excludes wheels. The rating includes the scenario's derating and precedes instantaneous speed, voltage and friction losses. This is an analysis variable only. The controller never receives it.

In the unchanged main panel, the 6,035 trials at or above 0.50 passed 5,981 times (99.11%). That subset includes fewer difficult cases. In the 703 trials at or below 0.25, only 505 passed (71.83%). See the [drive ratio breakdown](results/by_drive.csv).

The separate sizing experiment used **all 10,752 cases**. For each chassis, one torque multiplier across all loads raised its lowest tested ratio to at least 0.50. This increased the rating on 1,325 of 1,536 designs, with a median multiplier of 1.41 across all designs and a maximum of 3.86. The recovery controller stayed upright in 10,726 cases (99.76%) and passed 10,573 (98.34%). The stronger drive also increased mean slip time from 15 to 27 ms per trial. Holding motor mass, no-load speed, supply and inertia fixed makes this an idealized sensitivity test. A real motor or gearbox change would alter other properties.

## Simulation and limits

The headless C++ simulator represents the two coaxial wheels as a symmetric planar system. It includes nonlinear gravity, moving cargo inertia and reaction forces, rotor inertia, command lag and quantization, voltage sag, speed-limited current control, motor drag and dead zone. An impulse solver resolves gear contact and tire traction together. The floor model includes static and kinetic friction, rolling drag, grade and a patch of changed grip. An axle-mounted IMU sees acceleration, bias and noise. A complementary filter and quantized motor-side or wheel-side encoders supply the measurements.

- The generator draws nominal body masses from 0.4–14 kg and center-of-mass heights from 7–62 cm, both log-uniformly. Wheel radii are 32–115 mm, no-load speeds 1.7–3.9 m/s, nominal motor lags 8–22 ms and gear play 0.35–2°. Grade is within ±1.5°. Starting tilt is 1–7° in either direction. Dimensions and drive strengths have additional trial-level variation.
- Cargo is 40–80% of nominal empty body mass at 0.55 or 1.85 times the nominal center-of-mass height. Off-center and moving loads sit at 1.18 times that height, with a horizontal offset of 0.14–0.30 times the height. The moving load shifts over 0.48 s starting at 3 s. A horizontal push starts at 3 s for 0.10 s with impulse divided by total mass of 0.14–0.42 m/s.
- Combined stress applies both disturbances. It reduces rated torque by 32% and no-load speed by 17%, increases motor lag by 25%, changes command delay from 0–10 to 10–20 ms and lowers static friction from 0.55–0.95 to 0.32–0.55 before patch effects.
- Different reserve rules, control gains and warning persistence were compared on development draws. The final feedback coefficients were selected for fewer falls on two development panels with mixed results for full passes. [Development search](tune6.py) uses a deliberately difficult sample, separate from the test. The [locked coefficients](final.txt) are embedded in the header. Fresh designs use seed 1827946501. Each policy sees the same cases, sensor noise streams and resets. The old 1,024 designs are used only for replication and earlier diagnostic work.
- The 146,944 archived outcome rows include matched methods and changed conditions on the same robots. Only 1,536 nominal designs are new. They were sampled from the modeled family. The result cannot establish universal stability, ability to stand up from the floor or safety under new kinds of faults. There is no measurement of physical irrecoverability. A warning can be followed by successful recovery.
- The simulation omits yaw, lateral tipping, separate left and right motor behavior, dynamic normal loads, flexible structures, uneven ground, heating, timing jitter and unmodeled sensor faults. The parameter distributions are engineering assumptions. No particular hardware was calibrated. Individual slip or contact statistics depend on integration step size.

## Reproduce and inspect

Use Linux, Python 3.12, g++ with OpenMP and the pinned dependencies. From the extracted directory run the following. The AVR steps require AVR GCC on PATH and Node.js. No physical board is required for the replay.

```sh
python3 -m pip install -r requirements.txt
sh run.sh
npm install --ignore-scripts --no-audit --no-fund avr8js@0.21.1
sh avr_check.sh > results/avr.txt
```

The replay reads the scenario traces generated by [timings.py](timings.py). [checks.cpp](checks.cpp) tests the mechanics, symmetry, alarm behavior and the monitor-only commands. [Validation](results/validation.txt) checks the scoring and replays every 17th main case against the previous predictor. [Comparison settings](compare.py) and [sensitivity tests](sensitivity.py) give the precise reruns. The optional development search is separate and does not change the locked header.

- [Main outcomes](results/main.csv) join to [physical parameters](results/cases.csv) by id. Other panels retain those IDs except the replication which uses [earlier cases](previous_cases.csv).
- [Summary](results/summary.csv), [paired confidence intervals](results/paired.csv), [warning counts](results/warnings.csv) and [checkpoint counts](results/reserve_bins.csv) contain the aggregate results.
- Times are seconds, lengths meters and angles radians unless marked in degrees. Delay counts 5 ms samples. Blank terminal scores indicate an early stop. Alarm times of −1 indicate no event. The columns first_early and last_early track instantaneous reserve below 0.25. The column pressure_s integrates the intervention weight over time. The column prior_warning checks for an active warning 100–500 ms before the trial ends. For a fall, alarm_lead is the duration of the final continuous warning. Uninstrumented comparisons have blank diagnostic columns.
