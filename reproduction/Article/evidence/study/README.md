# Balancing unfamiliar two-wheel robots with online identification

## Outcome

**The controller passed 3,423 of 3,584 tests on 512 previously unseen simulated designs (95.5%).** It started every trial from the same estimates. The identical controller with those estimates held fixed passed 2,795 tests (78.0%). The previous controller with one starting gain set passed 2,705 (75.5%) on this harder model.

**390 of 512 designs passed every condition.** Another 90 passed six, 27 passed five, three passed four and two passed three. The trial score and whole-design coverage answer different questions. Of 161 failures, 112 exceeded the 35° balance threshold and 49 missed a travel or settling criterion. A combined disturbance accounted for 101 failures. No unfavorable designs were removed.

![Comparison of identification against identical feedback with fixed estimates](results/comparison.png)

| Unseen test | Online identification | Estimates held fixed | Online pass rate |
|---|---:|---:|---:|
| Empty | 510 / 512 | 413 / 512 | 99.6% |
| Low centered load | 510 / 512 | 451 / 512 | 99.6% |
| High centered load | 507 / 512 | 396 / 512 | 99.0% |
| Off-center load | 494 / 512 | 425 / 512 | 96.5% |
| Sliding load | 485 / 512 | 411 / 512 | 94.7% |
| Push | 506 / 512 | 405 / 512 | 98.8% |
| Combined stress | 411 / 512 | 294 / 512 | 80.3% |

A paired bootstrap of 10,000 draws resampled whole designs so the seven cases within a design stayed together. The 95% percentile interval was 94.7–96.3% for the online controller and +15.0 to +20.1 percentage points for the difference from fixed estimates. The comparison holds the feedback structure and settings constant. A separately optimized fixed controller might perform differently. Statistical intervals cover the simulated population only.

## Does it keep learning after startup?

Both controllers learned until 2.5 s. The simulator then reduced the applied normalized command by 35% after the command delay, before the motor dead zone and torque limits. One controller continued identifying the plant and the other froze both response estimates. With all other logic unchanged, continuous identification passed **3,286 / 3,584 (91.7%)** versus **3,211 / 3,584 (89.6%)**. Continuing to learn recovered 95 trials and lost 20. This tests an abrupt drive change. The exact delivered torque also depends on speed and the motor model.

![Trial 96, with drive reduction followed by a push](results/drive_change.png)

Trial 96 illustrates one recovery. The push excites the system and the controller revises the effective response estimate. Both runs remain upright, but only one has settled by the end. This example was chosen to illustrate the mechanism.

- Extending all trials to 60 seconds produced 3,433 passes (95.8%). Thirty early failures met the criteria by the later endpoint, while 20 early passes missed the longer test. The final second is scored at the new endpoint. Peak travel and fall limits apply throughout.
- On the eight familiar chassis with new physical variations, the controller passed 3,472 / 3,584 (96.9%). It lost to the previous controller on the long boom and tall mast subsets.
- Replaying the original lightweight model and original 128-design test gave 860 / 896 (96.0%), up from 749 / 896 (83.6%). The original test influenced earlier development. The 512-design result is the primary estimate.
- On the separate catalog-based example, it passed 444 / 448 (99.1%). That example represents one hypothetical chassis.

## What limited recovery?

A useful diagnostic is the combined rated torque of both wheels divided by wheel radius and then divided by the loaded body's weight.

    ratio = torque / (radius × 9.81 × (body mass + payload mass))

The ratio excludes wheel mass and uses the scenario torque rating before instantaneous voltage, speed, backlash and friction losses. It is available to the evaluator only. A larger number means the wheels can produce more nominal forward force per unit of load.

| Ratio | Passed | Rate |
|---|---:|---:|
| At most 0.25 | 145 / 217 | 66.8% |
| Above 0.25 through 0.35 | 425 / 460 | 92.4% |
| Above 0.35 through 0.50 | 853 / 882 | 96.7% |
| Above 0.50 through 0.75 | 1,138 / 1,152 | 98.8% |
| Above 0.75 | 862 / 873 | 98.7% |

The top two groups together passed 2,000 / 2,025. These groups also differ in load and stress conditions. The association is a hardware sizing clue. It does not establish a universal torque threshold. In paired checks changing a single parameter on all 3,584 cases, 30% more rated torque gave 96.3%, zero command delay gave 97.0%, zero gear play gave 96.4% and uniform static friction coefficient 1.0 gave 95.7%. Removing rolling resistance reduced performance to 91.9%. These effects interact and cannot be added.

## What runs on the microcontroller?

[identify.hpp](identify.hpp) is a standalone C++11 controller. Construct an Adaptive object for each startup from a supported, stationary pose. Call its update function once every 5 ms. The four inputs are filtered pitch in radians, gyro rate in radians/s, forward speed in m/s and signed displacement from the starting point in meters. Positive pitch means leaning forward. The result is a signed fraction of available wheel torque. Positive means drive forward.

The controller needs no mass, height, inertia or motor rating as numeric inputs. The sensor pipeline needs calibrated wheel distance, encoder scale, IMU mounting and timestamps. The actuator interface needs a calibrated torque command. Applying the result directly as PWM can produce a different response.

Every six samples (30 ms), the controller fits two local relationships using the last velocity reading, a six-sample mean of gyro rate and the history of its own commands. It uses approximate matching of measurement windows and a first-order filter for actuator lag.

    L × Δω ≈ 0.205 × (pitch + trim) − Δv
    B × integrated filtered command ≈ −Δω

L is an effective length connecting wheel speed change to angular rate change. B estimates angular acceleration per unit drive. Fading, regularized scalar least-squares sums reduce sensitivity to individual observations. Gates reject tiny changes, implausible spikes and samples with incompatible signs. Bounds limit both estimates. There is no injected calibration motion. The controller has little information while perfectly still. In 34 runs it made no accepted B update. The median was 28 accepted B updates per trial.

Pitch feedback depends on B. Damping depends on both L and B. The controller limits how strongly velocity and displacement corrections can compete with pitch stabilization, integrates position error with anti-windup, and temporarily reduces gain after rapid large command reversals. No matrix inverse, heap allocation or neural network runs on the MCU.

For independent diagnostics, the simulator computes the linearized, engaged, centered, nonslipping response of the design. Correlations of final estimates with this reference were 0.87 for L and 0.74 for B. Median absolute relative discrepancies were 20.4% and 22.6%. The estimates include changing motor and load effects, so they should not be treated as calibrated physical measurements. They cannot separately recover mass, inertia or center-of-mass height.

### Arduino Uno target

The controller was cross-compiled for an ATmega328P with AVR GCC 7.3, C++11 and size optimization. An AVR8js instruction-set emulator replayed 24,000 inputs across 12 simulated sensor traces. All output commands agreed with the desktop controller at the recorded precision.

| Item | Observed value |
|---|---:|
| Controller object | 74 bytes |
| Probe flash including initialization data | 4,424 bytes |
| Probe static SRAM including I/O variables | 94 bytes |
| Observed stack high-water mark | 58 bytes |
| Median update at 16 MHz | 0.562 ms |
| 99th percentile update | 0.963 ms |
| Slowest observed update | 1.010 ms, 20.2% of 5 ms |

The timings include harness input and output access. They exclude actual sensor transactions, filtering, interrupt load, communications, motor control and Arduino runtime code. A different input or an interrupt could take longer. No physical MCU or robot was tested. The probe uses emulator breakpoints and must not be flashed as robot firmware.

## Physical model and parameter sources

The headless C++ solver models two identical side-by-side wheels receiving equal torque, with motion restricted to forward travel and pitch. The pendulum and moving point mass use nonlinear trigonometry. The equations include the rotating inertia of the wheels, opposite torque on the chassis and reaction forces from prescribed payload motion. The two contact constraints are solved together at every physics step.

- The motor-side rotor has independent speed and output-referred inertia. During reversal it moves across a free gap until a gear flank engages. A unilateral impulse enforces the limit, modeling an inelastic impact. The encoder can be on either side of the gap. Output backlash spans 0.35–2.0°, with random initial position in the gap. A [Maxon GP 32 A gearhead](https://www.maxongroup.com/maxon/view/product/gear/planetary/gp32/166158) lists 0.8° average no-load backlash. The sweep deliberately spans values around that example.
- The contact solver attempts rolling without slip. Static traction is capped by μ times the nominal normal force. Sliding uses 72–94% of the static coefficient. The static coefficient is 0.55–0.95 normally and 0.32–0.55 in combined stress. At a forward position 4–36 cm from the start, surface grip can drop to 62–100% of its original value. Slopes range from −1.5° to +1.5°. Rolling resistance is regularized near rest with a coefficient of 0.006–0.025. For scale, [OpenStax table 6.1](https://openstax.org/books/university-physics-volume-1/pages/6-2-friction) gives different rubber friction values on dry and wet concrete. The sweep covers generic surfaces.
- The two motors share a normalized torque request with 255 positive levels, a dead zone, speed-dependent voltage headroom, first-order lag, gearbox drag, battery voltage variation and load-dependent sag. A separate reference design uses two [Pololu 30:1 37D gearmotors](https://www.pololu.com/product/4752) as an anchor. The model uses 330 rpm, 14 kg·cm extrapolated stall torque per motor and 1,920 counts per output revolution, with a hypothetical 65 mm wheel radius, 2.6 kg body and 0.8° gear play. Stall torque is a peak rating. Continuous operation requires a lower limit. The gear play assumption comes from a different gearbox.
- The IMU is at the axle. The accelerometer sees translational acceleration, and the gyro and accelerometer have noise and trial-specific biases. A 1.5 s complementary filter provides pitch. Encoders have 600–2,048 counts per output revolution, ±1.4% scale error, and a 30 ms speed window. Three quarters of designs use motor-side encoders in expectation.
- Unseen empty bodies span nominal 0.4–14 kg and 0.07–0.62 m center-of-mass height above the axle. Mass and height are log-uniform. Wheel radius is sampled independently over 32–115 mm. Nominal body radius of gyration ranges from 35–115% of center-of-mass height. Wheels weigh 13–32% of body mass. Output-referred rotor inertia divided by wheel radius squared ranges from 2.5–28% of total nominal unloaded mass. The generator adds construction variation to each condition.
- Nominal combined torque spans 0.36–1.30 times unloaded body weight times wheel radius. Unloaded speeds span 1.7–3.9 m/s, nominal motor lag 8–22 ms and control delay 0–10 ms. Initial body pitch is randomly signed at 1–7°. The applied load is 40–80% of nominal body mass. Its height is 0.55, 1.85 or 1.18 times nominal empty center-of-mass height for low, high and offset conditions. The offset magnitude is 14–30% of that height.
- A sliding load moves smoothly over 0.48 s beginning at 3 s. A push lasts 0.10 s at 3 s, with impulse divided by total mass of 0.14–0.42 m/s. Combined stress applies both, reduces torque by 32%, drops no-load speed by 17%, increases motor lag by 25%, sets delay to 10–20 ms and lowers grip.

These are engineering assumptions informed by component examples. No particular drivetrain, battery, tire or floor was measured. There is no lateral tipping, yaw, independently differing motor response, vertical terrain, dynamic normal-force transfer, tooth elasticity, structural flex, motor heating or time-varying software jitter. Several hard impacts can occur within one sample. Treat instantaneous contact forces and slip durations cautiously. For physical use, measure current-to-torque response, backlash, friction and latency first, then validate in a support fixture with an independent cutoff.

## Scoring and checks

A trial runs for 10 seconds unless the absolute pitch error exceeds 35° or axle displacement exceeds 3 m. A pass requires completion, peak absolute displacement at most 0.75 m and final-second RMS limits of 2° balance error, 0.06 m/s speed and 0.10 m position error. The true balance angle accounts for payload offset and the static slope torque. Ground travel, actual speed and true mass distribution are used for scoring only.

The main simulation uses 1 ms physics steps and 5 ms control steps. Unseen pass rates at 1, 0.5, 0.25 and 0.125 ms were 95.51%, 95.34%, 95.26% and 95.17%. Respectively 48, 43 and 39 individual classifications changed between successive step sizes. Mean time with friction saturation increased from 27 ms to 70 ms across these resolutions. The pass rate is much more stable than this short contact statistic. Seven consistency checks cover static balance, engaged inertia, free instability, traction limits, free gear travel and reversal, moving-load momentum and mirror symmetry.

The final experiment locked settings before drawing seed 78294451 for 512 new nominal designs. Each design saw seven conditions with construction variation. Controllers received the same trial parameters and noise streams and reset before each run. Earlier development used distinct seeds, differential evolution with short simulations, and comparisons on separate development batches. The full archive contains 88,704 recorded simulations including comparisons, repeats and sensitivity studies. Many runs share the same design.

## Files and reproduction

- [identify.hpp](identify.hpp) contains the embedded controller. [example.cpp](example.cpp) is a host compile check. [avr_probe.cpp](avr_probe.cpp) is an emulator harness.
- [simulator.cpp](simulator.cpp) and [drivetrain.inc](drivetrain.inc) contain dynamics, sensing and comparison controllers. [bench.py](bench.py) and [cases.py](cases.py) generate the trials. [evaluate.py](evaluate.py) runs locked comparisons. The original case parameters are in [legacy.csv](legacy.csv).
- [Summary](results/summary.csv), [breakdown by condition](results/by_condition.csv), [raw main outcomes](results/unseen.csv) and [case inputs](results/unseen_cases.csv) use id as the case key within each panel. Match the controller and model columns when comparing variants. L and B diagnostics apply to the online controller. The updates field counts accepted B samples. All physical inputs are SI, including backlash and slope in radians. Delay is measured in 5 ms intervals.
- [endurance.py](endurance.py), [convergence.py](convergence.py) and [validate.py](validate.py) run the extra tests and check the results. [replay.py](replay.py) and [figures.py](figures.py) generate traces and figures. The optional optimization scripts and logs are development records. Run the locked comparison to reproduce reported performance. Re-fitting can produce different settings and does not automatically change the deployed constants.

From the study folder on Linux with g++, OpenMP and Python 3.12, run the following commands. They regenerate the output files.

```sh
python3 -m pip install -r requirements.txt
sh run.sh
```

With the Arduino AVR GCC toolchain on PATH and Node.js installed, the optional timing replay uses these commands.

```sh
npm install --ignore-scripts --no-audit --no-fund avr8js@0.21.1
sh avr_check.sh
```

Existing hardware emulation measurements are in [results/avr.txt](results/avr.txt). The source toolchain is available from the [Arduino tool index](https://downloads.arduino.cc/packages/package_index.json).
