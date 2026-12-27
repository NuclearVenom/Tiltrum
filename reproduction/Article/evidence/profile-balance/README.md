# Reusing a two-wheel robot's calibration

**The learned profile survived a complete controller restart.** In the reduced model, adaptive reload passed 902 of 903 restarts with the original battery, floor and payload. In ROS 2 and Gazebo it passed all 43. Those counts include only robots that qualified for export. The first attempt produced profiles for 903 of 1,024 designs in the reduced model and 43 of 48 independent designs in Gazebo.

[Open the offline report](restart-report.html) · [Inspect a generated profile](RobotProfile.h) · [Read the methods](METHODS.md)

The main constraint is how often a robot qualifies for a profile. Once exported, the four saved numbers are useful as starting values. Freezing them costs some robustness, particularly as the physical conditions change. No saved-profile mode showed a clear advantage over the original controller learning from scratch.

## One calibration followed by seven changed conditions

The calibration process exited after exporting its 16-byte record. New deployment processes loaded a separate file per design. The three policies received the same initial states and disturbances as the cold start. A pass required the robot to stay upright for ten seconds, limit travel to 75 cm and meet final speed, position and pitch bounds. There were 60,472 reduced-model and 1,504 Gazebo rollouts including calibration, retries and sensitivity checks. These were repeated experiments on 1,072 designs.

| Mode | Original conditions, reduced | Changed conditions, reduced | Original conditions, Gazebo | Changed conditions, Gazebo |
|---|---:|---:|---:|---:|
| Cold start, same approved designs | 903/903 | 5,955/6,321 (94.21%) | 43/43 | 280/301 (93.02%) |
| Fixed reload | 901/903 | 5,856/6,321 (92.64%) | 41/43 | 277/301 (92.03%) |
| Hybrid reload | 902/903 | 5,949/6,321 (94.11%) | 41/43 | 277/301 (92.03%) |
| Adaptive reload | 902/903 | 5,953/6,321 (94.18%) | 43/43 | 281/301 (93.36%) |

The original-conditions check used the opposite initial lean and fresh noise and gearbox position. The other seven tests varied voltage, friction, load, grade, disturbances and start angle. Each counted once. On the first-attempt adaptive profiles, 617 of 903 designs in the reduced model and 29 of 43 in Gazebo passed every changed condition. Combined stress was hardest at 643/903 and 34/43 respectively. The two models used separate populations.

Against cold starts on approved designs, adaptive gained 32 passes and lost 34 in the larger panel. The estimated change was −0.03 percentage points, with a 95% paired interval from −0.28 to +0.22. In Gazebo it gained seven and lost six, a change of +0.33 points with an interval from −1.99 to +2.99. Fixed reload was 1.57 points below cold starts in the larger test, with an interval from −2.04 to −1.11 points. The smaller Gazebo test leaves more uncertainty.

## Including calibration failures

A rejected calibration prevents deployment. Each rejection therefore counts as seven unavailable opportunities in the end-to-end rate. The table also includes an independent cold-start comparison across all designs, with no profile requirement.

| Workflow | Reduced model | Gazebo |
|---|---:|---:|
| Cold start on every design | 6,754/7,168 (94.22%) | 307/336 (91.37%) |
| One attempt, fixed | 5,856/7,168 (81.70%) | 277/336 (82.44%) |
| One attempt, hybrid | 5,949/7,168 (82.99%) | 277/336 (82.44%) |
| One attempt, adaptive | 5,953/7,168 (83.05%) | 281/336 (83.63%) |
| Up to two attempts, adaptive | 6,207/7,168 (86.59%) | 281/336 (83.63%) |

Of 121 rejections in the reduced model, 101 exceeded the pitch-rate settling check, 14 showed excessive estimate drift and six lacked excitation. During calibration itself, 1,021 of 1,024 passed the simulator's separate balance test. In Gazebo, one stopped early, three missed the settling check and one lacked excitation. A second attempt recovered 38/121 in the reduced model and 0/5 in Gazebo.

**Engineering recommendation.** Retain online adaptation after restart. Verify both initial lean directions before treating a profile as trustworthy. Gazebo designs 32 and 33 qualified in one direction and stopped for pitch after reversing the initial lean in fixed and hybrid mode. Adaptive handled both. Investigate pitch-rate oscillation and gyro bandwidth before relaxing the export threshold. A calm average position can coexist with rapid motion. A physical system should remain disarmed after a failed check.

The measurements support a simulation prototype. They do not show that a saved profile alone can replace the feedback algorithm. The application must keep running the feedback loop and observe real-time deadlines.

## Arduino Uno

At 200 Hz a 16 MHz ATmega328P has 5 ms per control cycle. Flash and static RAM below come from [Arduino AVR core builds](results/uno.txt) including a timer and a stand-in sensor adapter. Timing comes from independent instruction-level controller probes.

| Build | Flash | Static RAM | Median control | Slowest observed | Over 5 ms with 1.5 ms additional work |
|---|---:|---:|---:|---:|---:|
| Calibration | 17,772 B | 405 B | 2.845 ms | 3.653 ms | 76 / 8,000 |
| Fixed | 13,672 B | 337 B | 2.695 ms | 3.063 ms | 0 / 28,000 |
| Hybrid | 14,346 B | 337 B | 2.711 ms | 3.338 ms | 0 / 28,000 |
| Adaptive | 16,846 B | 337 B | 2.808 ms | 3.591 ms | 312 / 28,000 |

All 92,000 sampled updates matched both motor outputs from the desktop simulation. Four calibration replays also reproduced two accepted profiles byte-for-byte and two rejection decisions. A constant 1 ms of other work fit all sampled updates. At 2 ms the three deployment modes exceeded their budgets on 1,144, 3,624 and 6,164 samples respectively. Static RAM excludes the stack. The emulator observed at most 359 additional bytes of stack at deployment startup and 171 during deployment updates.

In a separate closed-loop stress run the motor driver held the previous command every 20th update. On the 6,321 eligible reduced-model trials, hybrid passed 5,934 instead of 5,949, and adaptive passed 5,945 instead of 5,953. The workload slider in the report adds reserved time to measured controller cost. It does not emulate an actual user's code. Neither experiment guarantees hardware timing.

## Inspect a saved profile

```sh
python3 export.py gazebo 0
```

The generated [RobotProfile.h](RobotProfile.h) contains four fitted numbers for one simulated design. To try the interface in a C++ test, include the header and load the constants once at a supported start.

```cpp
#include "RobotProfile.h"
tw::Controller<tw::Hybrid> control;

bool loadAtStart() {
    return control.begin(robotProfile);
}
```

A builder still needs their own sensor and motor adapter. The controller expects a call to `update(pitch, pitchRate, speed, distance, yawRate, encoderYaw)` every 5 ms. Inputs use radians, meters and seconds. The returned left and right values are normalized torque requests. This version balances at a stationary target. It has no driving interface, hardware interlocks, device-specific upload protocol or EEPROM driver.

**Do not use a simulated profile on a physical robot.** A real installation must verify sensor and motor signs, validate calibration and profile identity, use a support rig, and provide independent current limiting, watchdog, fall cutoff and emergency stop. Reject a failed calibration or invalid load before enabling motors. The emulator probes must never be flashed.

[Methods and reproduction](METHODS.md) · [Controller](src/Balance.h) · [Calibration](src/Calibrate.h) · [Full score table](results/summary.csv) · [Paired comparisons](results/comparisons.csv) · [Calibration decisions](results/calibrations.csv)
