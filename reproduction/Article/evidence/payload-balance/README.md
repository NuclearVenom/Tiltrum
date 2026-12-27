# Balancing under moving loads on two wheels

**The full controller passed 666 of 700 trials (95.14%) on 100 unseen designs in ROS 2 and Gazebo.** The previous adaptive yaw controller passed 660 (94.29%) on the same trials. The new controller gained 12 passes and lost six. The change of +0.86 percentage points has a 95% paired interval from −0.29 to +2.14. This leaves the overall gain uncertain.

[Explore the offline report](payload-report.html) · [Full controller](src/TwoWheelLoad.h) · [Integration example](example.cpp) · [Test procedure](METHODS.md)

**Recommendation.** Keep the previous controller as a fallback and treat the new one as an experimental candidate. The new observer tracks changes in the required lean more accurately after cargo moves. Weak-drive success stayed flat in both fresh Gazebo tests, and the first version lost ground on earlier designs. No physical robot has been tested here.

## Independent confirmation

Every trial began with fresh controller state. A pass required a full 10 seconds, no more than 75 cm of travel and final-second RMS limits of 2° of pitch error, 6 cm/s of speed and 10 cm of displacement. All 666 passes also stayed within 10° of the initial heading. **76 of the 100 designs passed all seven tests**, up from 75. Performance across all loads on a particular robot is a harder target than passing a randomly drawn trial.

| Scenario | Previous passes | Full passes | Early stops with full controller |
|---|---:|---:|---:|
| Empty | 98/100 | 98/100 | 1 |
| Low load | 99/100 | 99/100 | 1 |
| High load | 98/100 | 99/100 | 1 |
| Fixed off-center | 97/100 | 95/100 | 5 |
| Sliding cargo | 92/100 | 95/100 | 4 |
| Push | 93/100 | 97/100 | 3 |
| Combined stress | 83/100 | 83/100 | 14 |
| **Total** | **660/700** | **666/700** | **29** |

Of 34 misses, 29 crossed the 35° pitch-error stop and five finished outside the settling limits. Previously, 26 stopped for pitch, four for roll and ten missed the settling or travel limits. The net gain of six passes included only one fewer early stop. Sixteen of the new controller's stops came by 3 seconds. Half of all 34 misses occurred in combined stress, which includes a push, cargo shift, reduced grip, weaker motors and higher drive delay.

### Weak motors

The full version passed **43/55 (78.18%)** in the weak-drive subgroup, unchanged from the previous controller. One previously failing case passed and one previous pass failed. Early pitch stops fell from 12 to 11. The 95% interval for the change in pass rate spans −5.45 to +5.26 points. This subgroup covers 31 designs. It includes cases where combined rated torque divided by the product of wheel radius and loaded body weight is at most 0.25. That threshold defines a test category. It does not establish a physical limit for recovery.

Two examples illustrate the tradeoff. In combined stress case 188, the previous controller hit the pitch stop and the new one passed with a peak error of 9.85°. In case 657, the new controller stayed up but exceeded both final speed and pitch limits. See [the paired failures](results/failures.csv).

### Payload motion

The new estimator learns how much the load changes the required balance angle. The previous value comes from the existing integral trim. The slide began at 3 s and ended at 3.48 s. Of 200 moving-load trials, 180 ran the full duration with both controllers. The accuracy figures below refer only to those 180 pairs. The pass rates include all 200.

| Measure | Previous | Full |
|---|---:|---:|
| Median absolute offset error at 3.50 s | 4.26° | 3.93° |
| Correct shift direction at 3.50 s | 91/180 | 121/180 |
| Median absolute offset error at 4.50 s | 3.08° | 1.08° |
| Correct shift direction at 4.50 s | 166/180 | 178/180 |
| Median RMS offset error from 4.5 to 10 s | 1.06° | 0.49° |
| Median absolute offset error at last update | 0.22° | 0.21° |
| Balance passes with moving loads | 175/200 | 178/200 |

The clearest benefit was during the second after the slide ended. The observer was often still catching up just after the slide. By the end of the trial both controllers had similar estimates. The first fresh panel showed a similar pattern, with median absolute error at 4.50 s falling from 3.13° to 0.99° in its 175 paired completions.

## What changed across tests

Each comparison kept the same sampled robots and disturbances on both sides. The confirmation used a separate set of 100 designs after the first result motivated a startup ramp and slip protection. Differences between sets also reflect differences in robot difficulty. Both fresh tests count all failed starts, weak drives and warnings.

| Experiment | Previous | Updated | Change in percentage points with 95% paired interval |
|---|---:|---:|---:|
| Confirmation with traction protection | 660/700 | 666/700 | +0.86 [−0.29, +2.14] |
| First test with payload and recovery | 638/700 | 637/700 | −0.14 [−1.14, +0.86] |
| Earlier designs with payload and recovery | 667/700 | 660/700 | −1.00 [−2.00, −0.14] |
| Separate planar model with variable timing | 10,206/10,752 | 10,244/10,752 | +0.35 [+0.12, +0.59] |

The first version gained five passes and lost six on the first test. It passed 43 of 65 weak-drive cases, the same as the previous controller. Early stops in that subset declined from 21 to 20. Across all 700 trials it stopped early 47 times, including 30 stops by 3 seconds. Cargo motion and the scheduled push begin at 3 seconds. Those early failures limit how much faster tracking after the shift can help. On the older designs, the first version gained two passes and lost nine. The two controllers in that check used different Gazebo lane layouts, a source of possible contact variation.

The separate planar test varied cargo timing and duration while keeping the motors symmetric. The update passed 2,662 of 3,072 moving-load cases, up from 2,614. Weak-drive passes increased from 429 to 437 out of 632. The interval for that subgroup spans zero. Both versions stopped early in 265 of 10,752 cases. The planar improvement concerns settling and travel more than the total number of falls. That model cannot reproduce yaw or unequal wheel slip, so the results stay separate from Gazebo.

### Component tests on the first 100 designs

| Configuration | Sliding load | Combined stress | Total pass | Early stops |
|---|---:|---:|---:|---:|
| Previous | 95/100 | 73/100 | 168/200 | 24 |
| Payload compensation alone | 91/100 | 77/100 | 168/200 | 25 |
| Weak-drive recovery alone | 95/100 | 75/100 | 170/200 | 21 |
| Both changes | 93/100 | 72/100 | 165/200 | 24 |

Weak-drive recovery alone produced the most passes here. The estimated improvement of 1.0 percentage point has a paired 95% interval from −1.5 to +3.5. These small differences are inconclusive. The individual component runs used a different lane layout. For these tests use `TwoWheelPayload` and call `robot.balance.setMode(flags)` immediately after each reset. Use 0 for the previous feedback, 1 for compensation, 2 for recovery and 3 for both. The default is 3. The additional startup and traction logic in `TwoWheelLoad` is always active.

## What the controller learns

The estimate tracks the fore-aft shift in the balance angle and its rate from pitch, gyro and wheel motion. The same signals respond to slope, slipping tires and external force, so the estimate cannot uniquely recover payload mass or exact position. The controller also learns an effective drive response. When that response is weak, it gives more effort to pitch recovery and temporarily reduces how hard it tries to return to its starting point.

The full version adds a progressive startup limit and looks for rapid changes in the disagreement between differential encoder travel and the yaw gyro. It can miss slip shared by both wheels. It keeps the earlier left and right motor identification, yaw stabilization, motor saturation and gearbox predictions, recoverability warning and pitch priority when dividing torque between wheels. See [the equations and limits](METHODS.md).

## Arduino Uno

| Test | Flash | Static RAM | Controller state | Slowest update observed |
|---|---:|---:|---:|---:|
| [Payload and recovery probe](results/avr.txt) | 14,906 B | 305 B | 244 B | 3.51 ms |
| [Full probe with traction protection](results/avr_traction.txt) | 15,716 B | 317 B | 256 B | 3.61 ms |
| [Arduino core and full adapter](results/uno_fit.txt) | 19,114 B | 327 B | 256 B | Untimed |

Static RAM includes the controller. The observed probe stack adds 172 bytes. The full Arduino adapter uses 286 bytes including controller state and odometry history. Its build used the Arduino AVR Boards 1.8.8 core, a timer and stand-in sensor values. Neither build includes drivers for a particular robot.

The ATmega328P instruction emulator replayed 40,220 updates for the first version and 37,750 for the full version. Each replay matched all recorded outputs with zero missed 5 ms deadlines at 16 MHz. The slowest observed update for the full version left 1.39 ms for everything else. This is a sampled timing result. The physical system still needs timing checks with the actual IMU, fusion, encoders, interrupts and motor drivers.

## Using the code

Include exactly one controller header. The [integration example](example.cpp) uses the [full version](src/TwoWheelLoad.h). The [pitch changes alone](src/TwoWheelPayload.h) and the [previous yaw controller](src/TwoWheelYaw.h) are separate alternatives. Do not include the headers together because they share internal type names.

```cpp
#include "src/TwoWheelLoad.h"
TwoWheelLoad robot;  // persist between updates

// At a supported near-vertical start, calibrate the IMU and zero the encoders.
// Call robot.reset() once. Each 5 ms, call the following inside the control loop.
// auto drive = robot.update(pitch, pitchRate, speed, distance, yawRate, encoderYaw);
// float balanceOffset = robot.balance.payloadTilt();  // radians
// float offsetRate = robot.balance.payloadRate();     // radians per second
// float weak = robot.balance.weakDrive();             // 0 to 1
```

Use SI units, positive pitch forward, positive yaw counterclockwise and positive wheel motion forward. Each motor request is a normalized torque in the range −1 to +1. The example converts encoder angles to distance, speed and heading. Provide wheel radius, wheel track and a fused pitch estimate. The controller assumes a stationary heading target relative to reset.

**For physical testing**, validate encoder signs and the driver mapping with the wheels lifted. Use a restraining rig, independent fall cutoff, current limit, watchdog and emergency stop. Reject invalid input upstream. The recoverability warning is advisory. The emulator probe contains break instructions and must never be flashed.

## Reproducing the study

The [methods](METHODS.md) include build commands for ROS 2 Jazzy and Gazebo Harmonic, the independent planar check, AVR tests and scoring. The [interactive report](payload-report.html) runs offline. It includes scenario filters, weak-drive comparisons, balance-offset errors and recorded traces. Raw results, [paired intervals](results/paired.csv), [failure reasons](results/failure_counts.csv), [individual failures](results/failures.csv) and [verification output](results/verification.txt) are included.
