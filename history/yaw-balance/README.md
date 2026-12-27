# Two-wheel balancing with unequal motors

**The adaptive controller passed 667 of 700 trials (95.29%) on 100 newly sampled designs.** All 667 passes stayed within 10° of the starting heading. On those same trials the previous controller passed 599 balance tests, of which 188 also stayed within 10°. Across all seven scenarios, 81 designs passed every balance test with the new controller, up from 44.

[Explore the offline report](balance-report.html) · [Use the Arduino header](src/TwoWheelYaw.h) · [Read the test procedure](METHODS.md)

## New designs

Each simulated design had an unknown motor imbalance from 2% to 12% of nominal per side. Half the designs had a stronger left motor and half a stronger right motor. The controller learned from normal balancing motion. It started fresh in each scenario. The distribution is limited to the robot, actuator and environment models described in the methods.

| Measure | Original | Adaptive |
|---|---:|---:|
| Balance pass | 599/700 (85.57%) | 667/700 (95.29%) |
| Balance and heading within 10° | 188/700 (26.86%) | 667/700 (95.29%) |
| Early stops | 27 | 24 |
| Remained up, missed travel or settling limit | 74 | 9 |
| Median peak yaw | 24.29° | 0.54° |
| 95th percentile peak yaw | 104.35° | 4.13° |
| Median peak sideways travel | 35.6 mm | 0.90 mm |

The gain was **9.71 percentage points** with a 95% paired bootstrap interval of 7.425 to 12.143 points, resampling entire designs. Sixty-nine trials changed from a fail to a pass. One went the other way. In that sliding-load case (ID 88), yaw fell from 39.91° to 0.57°, but final-second RMS speed rose to 0.0614 m/s, just over the 0.060 m/s cutoff. The change in completion rate alone was small, with a 95% interval from −0.14 to +1.00 percentage points. The evidence for improved heading and settling is much stronger than the evidence for fewer falls.

| Scenario, 100 runs each | Original balance passes | Adaptive balance passes |
|---|---:|---:|
| Empty | 97 | 99 |
| Low load | 99 | 99 |
| High load | 95 | 96 |
| Off-center load | 87 | 95 |
| Sliding load | 71 | 92 |
| Push | 86 | 97 |
| Combined stress | 64 | 89 |

**Remaining failures.** There were 22 pitch stops, two roll stops and nine travel or settling misses. Sliding load and combined stress accounted for 19 of 33 failures. In the lowest drive-ratio bin, 14 of 56 trials failed. These observations support testing pitch recovery under moving loads and weak drive next. They do not establish a physical feasibility boundary. No trials were screened out.

**Motor identification.** At the final controller update the estimated stronger side was correct in 679 trials (97.0%), wrong in six and undecided at zero in 15. Median absolute error in normalized mismatch was 1.43 percentage points. The 95th percentile was 4.83 points. The estimator remained active throughout the run when motion provided usable information. Convergence was not monotonic.

**Torque allocation.** In 1,364,067 updates on the new designs, the allocator limited differential effort 11,672 times. The largest deviation of the mean request from the original pitch command was 1.49 × 10⁻⁸. Command bounds and pitch preservation were checked on every tick in Gazebo and on a separate grid of 1,002,501 input pairs.

## What made a difference

The original mismatch experiment used a left motor at 105% and a right motor at 95% of nominal. We compared three controllers on exactly the same 100 designs and three scenarios.

| Controller | Balance pass | Balance and yaw within 10° | Early stops | Median peak yaw | 95th percentile |
|---|---:|---:|---:|---:|---:|
| Previous pitch controller | 260/300 | 94/300 | 12 | 20.245° | 67.67° |
| Fixed yaw feedback with torque allocation | 285/300 | 284/300 | 13 | 0.688° | 3.72° |
| Adaptive yaw feedback with torque allocation | 285/300 | 284/300 | 12 | 0.466° | 2.98° |

Most of the improvement came from closing the yaw loop and allocating drive separately. The adaptive version improved 27 former balance failures and lost two former passes. The net gain was 8.33 percentage points, with a 95% paired bootstrap interval of 5.33 to 11.33 points. Both the original and adaptive versions stopped early 12 times. The main difference was better settling and position control among the robots that stayed up.

Against fixed yaw feedback, adaptation gained two passes and lost two. It reduced peak yaw on 229 trials, increased it on 57 and tied on 14 within 0.000001°. The median paired reduction was 0.148° with a 95% interval of 0.110° to 0.193°. This comparison combines online mismatch compensation and feedback gain adjustment. It leaves their individual contributions unresolved.

In the equal-motor regression the new controller sent equal commands for every update across all 700 trials. Both versions passed 682/700 (97.43%) with 13 early stops. Every pass and failure matched the earlier run. The matching is partly a consequence of the ideal left-right symmetry of this simulated robot and these floors.

## What to put on the controller

Use [TwoWheelYaw.h](src/TwoWheelYaw.h) on its own. It includes the existing pitch controller. The [integration example](example.cpp) computes odometry and relative encoder yaw before calling the combined update. Start supported near upright, zero both encoders and calibrate the IMU. The heading target is the orientation at reset. The interface accepts SI units at exactly 200 Hz.

```cpp
TwoWheelYaw controller;  // keep this instance between calls

// Inside the 5 ms control loop
auto drive = controller.update(pitch, gyroY, speed, position, gyroZ, encoderYaw);
// drive.left and drive.right are signed normalized torque requests.
// controller.leftGain(), controller.rightGain() and controller.mismatch()
// expose the effective estimates. controller.balance.warning() is advisory.
```

The two yaw gains estimate how the complete drivetrain responds to each wheel command. They depend on inertia, wheel traction and mechanical losses. Their absolute scale can remain close to the prior when a robot experiences little yaw excitation. No deliberate identification wobble is injected. Use the imbalance estimate as a control signal. Measuring a motor's physical torque constant requires calibration.

The pitch controller receives the same four inputs as before. Steering uses the gyro's body-Z rate and both quantized wheel positions. If the common pitch demand is u, differential effort is limited to ±(1 − |u|). At full pitch demand neither wheel is allowed to sacrifice drive for steering. The allocator preserves the command average. Quantization, unequal motors, speed limits and slip still affect the physical torque.

## Arduino Uno feasibility

The [ATmega328P replay](results/avr.txt) used a 16 MHz clock and 12 traces. The AVR program reproduced both simulated motor requests, the mismatch estimate, reserve, warning and intervention exactly over 22,083 updates. The median update used 39,835 cycles (2.49 ms). The slowest used 48,913 cycles (3.06 ms), leaving 1.94 ms of the 5 ms cycle in that sample. The observed maximum is not a guaranteed execution bound.

| Item | Measurement |
|---|---:|
| Probe flash including initialized data | 13,184 bytes |
| Controller object | 223 bytes |
| Total probe static RAM, including controller | 269 bytes |
| Maximum observed stack use | 164 bytes |

This is a controller-only feasibility result. Sensor acquisition, external filtering, interrupts, bus transfers and motor drivers need a measured timing budget. No physical robot or Uno was tested. The source includes no driver mapping, independent shutdown or watchdog. Test with wheels restrained, current limits and an independent cutoff before attempting free balance.

## Reproduce and inspect

- [Interactive report](balance-report.html) works offline. Filter by scenario, compare yaw distributions and scrub through the six original paired recordings.
- [Methods and commands](METHODS.md) document the physics, noise, development and test sets, policies, scoring, AVR check and known limits.
- [Results by scenario](results/by_scenario.csv), [paired changes](results/paired.csv), [paired yaw changes](results/heading.csv), [identification](results/identification.csv), [drive ratio and mismatch groups](results/sensitivity.csv) and [all adaptive misses](results/misses.csv) support independent review.
- [New design parameters](fresh.csv) and [paired raw outcomes](results/unseen.csv) contain the fresh test. The old-design comparisons use [cases.csv](cases.csv), the reference directory and the other CSVs in results.
