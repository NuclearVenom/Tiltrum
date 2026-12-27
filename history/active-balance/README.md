# Calibrate once, test twice, then reflash

[Interactive results](active-report.html) · [Experiment design and rerun commands](METHODS.md) · [Example profile](RobotProfile.h) · [Supervised commissioning](src/Commission.h) · [Uno controller](src/Lite.h)

This is a simulation-tested C++11 prototype for a two-wheel, side-by-side balancing robot. Its calibration program estimates four control parameters, checks the same candidate from opposite supported starts and releases a 16-byte profile. A separate application loads that profile into a lighter 200 Hz controller. The simulation stops each stage, clears all dynamic state and restarts with fresh sensor noise and initial gear engagement.

**The strongest result is repeatable startup in unchanged conditions.** Every approved robot in the new reduced-model sample passed its separate restart, 959 out of 959. The two other samples each had one restart failure. A profile cannot guarantee recovery after the load, terrain or motor capability changes.

## Results for the lightweight controller

| Simulation sample | Candidates | Approved | Restarts after approval | Changed conditions after approval | All planned starts | Previous workflow, all starts |
|---|---:|---:|---:|---:|---:|---:|
| 1,024 new designs | 969 | 959 | 959/959 | 6,317/6,713 (94.10%) | 88.13% | 86.12% |
| 1,024 earlier designs | 959 | 948 | 947/948 | 6,242/6,636 (94.06%) | 87.08% | 83.05% |
| 48 earlier ROS 2 / Gazebo designs | 44 | 43 | 42/43 | 282/301 (93.69%) | 83.93% | 83.63% |

Each robot has seven equally weighted deployment conditions. The two rightmost columns count every design, including those that never earned a profile. The new workflow gained 144 successes across 7,168 planned starts in the unseen sample. The difference is +2.01 percentage points with a 95% interval of +0.63 to +3.43, resampling whole robots. The Gazebo difference was one start out of 336, too small to draw a reliable conclusion. The two simulation models used independent designs.

On the unseen sample, 655 of 1,024 robots earned a profile and passed all seven tests. After approval, success was 97.58% across the first six conditions and 73.20% when moving cargo, a push, low traction, weak motors and extra delay were combined. Of 396 missed tests after approval, 297 hit a stop limit. The other 99 completed but missed a travel or settling threshold.

The earlier adaptive controller starting from scratch passed 6,759/7,168 (94.29%) on this same new sample. It costs more processor time and has no export requirement. On the same 959 approved designs, Lite gained 69 passes and lost 80 against cold starts. The measured difference of −0.16 points has a 95% interval of −0.57 to +0.22. There is no clear evidence that importing the profile by itself improves balance. The demonstrated benefits are a restartable parameter set and much lower computing cost.

## What changed

1. **Active identification.** Guarded forward and differential pulses help the estimator when normal balancing provides little information. Near rest a separate settling control backs off stiffness if the robot keeps oscillating. On new designs, the original fit produced 936 candidates. Settling alone reached 964. Adding targeted probes reached 969, gaining 12 and losing 7 relative to settling alone.
2. **Two supervised releases.** Each candidate must pass 6 seconds starting near +3.5° and another 6 seconds near −3.5°, with the actual deployment policy. Only then can the profile be exported. In the unseen sample the checks excluded 10 candidates. In a separate diagnostic, eight of those ten still passed a fresh original-configuration restart, and 65 of their 70 changed-condition trials passed. The check is conservative and does not predict every failure.
3. **Lower runtime cost.** Lite uses fixed-point arithmetic, cached gains, a simplified forecast and a reciprocal lookup table. It keeps adapting drive response, while effective pitch length, yaw gain and motor mismatch stay at their learned values. Yaw feedback, torque allocation, slip handling, backlash compensation, moving-load estimation and recovery logic remain active. On 955 new designs that both Lite and fully adaptive reload approved, Lite was 0.15 percentage points lower, with a paired 95% interval of −0.48 to +0.18.

## A restart that failed after validation

Gazebo design 32 passed both supervised releases, then exceeded the 35° pitch limit 1.725 seconds into a separate restart. In a [follow-up on that robot](results/robot32.csv), five initial gearbox positions and seven sensor noise seeds gave 35 paired starts. Lite, the floating-point hybrid and the frozen controller failed the same nine starts. The fully adaptive controller passed all 35. This points to the value of keeping more parameters adaptive on some designs. It does not identify a single cause. The follow-up includes the original failure and is excluded from the main rates.

## Uno budget

ATmega328P instruction replay at 16 MHz used recorded Gazebo inputs. Measurements below are for the controller code. Static memory and flash come from separate Arduino AVR Boards 1.8.8 builds with stand-in inputs. Peak times are the largest recorded samples.

| Build | Median | Peak | Flash | Static RAM |
|---|---:|---:|---:|---:|
| Combined commissioning, special size flags | 1.303 ms | 4.386 ms | 30,298 B | 738 B |
| Calibration alone | 2.908 ms | 3.733 ms | 18,898 B | 429 B |
| Fully adaptive deployment | 2.871 ms | 3.661 ms | 17,424 B | 343 B |
| Lite with float inputs, -Os | 0.840 ms | 1.121 ms | 16,748 B | 197 B |
| Lite with float inputs, -O2 | 0.766 ms | 0.956 ms | 18,102 B | 197 B |
| Lite with preconverted Q13 inputs, -O2 | 0.648 ms | 0.832 ms | Adapter dependent | Adapter dependent |

The 126-byte Lite controller object is included in the stand-in deployment build. Its peak observed stack use was 90 bytes in the fast update probe and 358 bytes at startup. A 5 ms cycle leaves about 4.04 ms after the slowest observed optimized update. Interrupts, sensor reads and fusion, application tasks and motor output must all fit that budget. The usual size-optimized compile went over 1 ms in 1,028 of 28,000 updates. The runtime target requires an appropriate compiler configuration.

The combined commissioning build is much tighter. It leaves 1,958 bytes of the Uno's 32,256-byte application flash and just 0.614 ms of a 5 ms cycle at the measured peak. Its probe used up to 748 stack bytes. Standard optimization alone exceeded Uno application flash in a link trial. If the hardware adapter cannot fit, use separate fit and validation builds or a larger board. A full sensor and motor stack has yet to be verified on hardware.

## Using the prototype

- Supply fused pitch and pitch rate in radians and rad/s, forward velocity in m/s, displacement in m, yaw rate in rad/s and differential encoder heading in radians. Rezero the estimator and encoders before every supported release. Positive drive moves the wheels forward. The hardware adapter must know wheel size, encoder scale, track, sensor mounting and motor polarity. The learned coefficients do not replace this setup.
- Construct a fresh [tw::Commission](src/Commission.h) while disabled. A person or fixture must support the chassis between stages. Arm Fit once, feed one valid sample to tick every 5 ms, and disable the driver immediately when running() becomes false. For WaitFront and WaitBack, prepare the specified supported lean, reset the sensor origin and arm Front or Back. A fault aborts the session. Only publish() after Done returns a usable profile. There is no automatic physical tilting.
- For a simulated example, run `python3 export.py gazebo 0` to generate [RobotProfile.h](RobotProfile.h). The exporter checks both direction results and byte identity. Never transfer this example to a different robot. The simulation host files in the active folder are intermediate candidates.
- In the application, include `src/Lite.h`, construct `tw::Lite controller`, check `controller.begin(robotProfile)` while disarmed, then call `controller.update(pitch, pitchRate, speed, distance, gyroZ, encoderYaw)` at 200 Hz. The outputs are normalized left and right efforts in [−1, 1]. The native step interface takes signed Q13 inputs and returns Q13 commands with 8,192 representing full drive. Inputs must be finite and within the operating range. The numeric representation clips near ±4 SI units. Monitor safety independently before conversion.
- Keep the hardware disabled on invalid profiles, bad samples, missed deadlines, excessive tilt or travel, or lost supervision. Provide mechanical restraints, an emergency stop, current limits and a watchdog. Profile range checking alone cannot detect corruption or a profile from the wrong robot. Bind stored profiles to the physical assembly and firmware version, check storage integrity, and repeat commissioning after hardware changes.

The repository provides controller and validation libraries, simulation runners, a simulation profile exporter, and instrumented test programs. It lacks board-specific IMU, encoder and motor drivers, persistence and a user interface for a physical rig. The AVR probe programs use BREAK instructions and must never be flashed to a robot.
