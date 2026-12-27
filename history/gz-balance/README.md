# ROS 2 and Gazebo results for the two-wheel controller

**The unchanged controller passed 10,345 of 10,752 Gazebo trials (96.21%).** The earlier planar simulator passed 10,363 (96.38%). The headline rates are close. A separate test of unequal motor ratings revealed a steering problem that the planar simulator could not expose.

## Reproduction of the earlier benchmark

ROS 2 Jazzy and Gazebo Harmonic 8.16 ran headlessly in Ubuntu 24.04 under Docker. The 1,536 nominal designs and their seven scenarios came directly from the earlier study. The [controller](src/TwoWheelRecovery.h) and [case parameters](cases.csv) are byte-for-byte copies. All 10,752 cases counted, including warnings, weak motors and early terminations. This is a cross-simulator rerun on previously held-out designs. No new designs were drawn or used to fit the controller.

| Measure | Original planar | Gazebo |
|---|---:|---:|
| Full passes | 10,363 | 10,345 |
| Stayed upright | 10,456 | 10,485 |
| Crossed the 35° cutoff | 296 | 267 |
| Stayed upright but missed travel or settling limits | 93 | 140 |
| Designs passing all seven scenarios | 1,222 | 1,219 |

Gazebo matched the original pass/fail classification in **98.72%** of cases. It passed 60 that failed in the planar model and failed 78 that passed there. The difference was −0.17 percentage points. The paired 95% bootstrap interval was −0.40 to +0.07 points. This describes sampling variation across designs. It cannot quantify all physical modeling errors.

| Scenario | Planar passes | Gazebo passes | Gazebo rate | Gazebo falls |
|---|---:|---:|---:|---:|
| Empty | 1,533 | 1,530 | 99.61% | 0 |
| Low load | 1,533 | 1,530 | 99.61% | 1 |
| High load | 1,531 | 1,527 | 99.41% | 3 |
| Off-center load | 1,486 | 1,490 | 97.01% | 39 |
| Moving load | 1,483 | 1,471 | 95.77% | 25 |
| Push | 1,511 | 1,499 | 97.59% | 0 |
| Combined stress | 1,286 | 1,298 | 84.51% | 199 |

Each row contains 1,536 trials. Combined stress paired a push with a moving load, 32% less torque, 17% lower no-load speed, 25% greater motor lag, 10–20 ms of command delay and lower floor friction. It accounted for 199 of 267 falls. Among the 140 trials that finished upright but failed the full test, 125 missed the final speed limit. Some missed several limits.

The controller ran every 5 ms, with 21,129,358 scored updates across the main panel. Each trial ran for up to 10 seconds. A pass required peak displacement within 75 cm and final-second RMS values within 2° of loaded balance, 6 cm/s of speed and 10 cm of displacement. Travel and speed include lateral movement in Gazebo. The robot could turn while passing.

## Unequal motors exposed drift

The main runs used matching left and right drives, so their movement was almost perfectly planar despite the 3D model. In a separate test the left torque rating was increased by 5% and the right reduced by 5%, keeping total rating fixed. The same 100 designs ran the empty, push and combined-stress cases at 1 ms integration with and without this change.

| Test | Equal motors | Unequal motors | Median peak heading change with unequal motors |
|---|---:|---:|---:|
| Empty | 100 / 100 | 100 / 100 | 5.5° |
| Push | 99 / 100 | 94 / 100 | 24.4° |
| Combined stress | 88 / 100 | 66 / 100 | 31.7° |
| All three | 287 / 300 | 260 / 300 | 20.2° |

The pass rate fell from **95.67% to 86.67%**. The paired interval for this change was −12 to −6 percentage points. Falls increased from 10 to 12, while finished trials that missed the limits increased from 3 to 28. Of the 28, 23 exceeded the 10 cm final-position criterion. There were 166 passing trials with more than 10° of heading change.

![Two trials with similar pitch recovery and different heading and drift](results/drift.png)

The controller sends one common torque request to the two wheels. It has no independent heading correction. A useful next experiment would add differential wheel feedback from both encoders and a yaw-rate gyro, limiting its torque contribution when the pitch controller needs the available motor authority. No such correction was used in these results.

## What the recovery estimator contributed

In the main Gazebo panel, the estimator signaled before every one of the 267 simulated falls. The final continuous warning started a median **325 ms** before termination. Of those falls, 256 had at least 100 ms of continuous warning. The shortest lead was 60 ms. Warnings also occurred in 56 of 10,485 runs that stayed upright (0.53%). Of all 323 trials with a warning, 82.66% fell. These are trial-level results with active feedback. A warning does not establish that recovery is impossible.

In a separate comparison on the first 100 designs at 2.5 ms, monitoring without intervention passed 682 / 700 and active correction passed 684 / 700. Active correction gained five passes and lost three. The paired interval for the difference was −0.43 to +1.14 percentage points. This test does not establish a reliable improvement in overall success from intervention.

## Numerical checks and limits

- The full panel used 2.5 ms physics steps. On the first 700 cases, reducing the step to 1 ms changed two passes to failures. The 1 ms run passed 682 / 700, exactly the planar count on this subset, though the simulators disagreed on eight individual outcomes.
- The solver exceeded the nominal gear stop by more than 10% of half the gap in 47 of the 10,752 trials. Repeating those cases at 1 ms reduced the largest excess from 0.148° to 0.009°. One label changed, a failure becoming a pass in case 3919. The original score includes that failure.
- A clean container build reproduced the diagnostic traces. Zero-drive, mirrored tilt, independent lanes, slide motion, contact height and yaw checks are in the [test log](results/checks.txt). The [live ROS graph](results/ros_graph.txt) and [clock bridge output](results/clock_bridge.txt) record the setup.
- The main model has physical joints, round tire contact, motor and sensor approximations and two inclined floor strips with different grip. It uses a single effective friction coefficient on each strip. The dynamics stop being scored at the cutoff. It does not simulate a chassis crash. Wheel spacing and transverse inertia were assumed because the earlier model had no width.
- No real robot or Uno was connected. ROS control was synchronized to simulated time. These runs cannot establish real-world success rates, processor deadlines or network behavior. The Uno code was unchanged, so the earlier timing measurement still applies only to that emulated workload.

## Files and reruns

The [setup and model notes](METHODS.md) explain the build, ROS topics, physics, scoring and rerun commands. In this Cloud workspace the image is `tw-balance:jazzy-harmonic` and the prepared container is `tw-balance-lab`. A quick rerun in the existing container uses the following command.

```sh
docker exec -w /sim tw-balance-lab bash run.sh smoke
```

The [summary](results/summary.csv), [matched comparisons](results/matched.csv), [individual Gazebo outcomes](results/population.csv), [cross-simulator disagreements](results/disagreements.csv), [motor mismatch results](results/mismatch.csv) and [clearance checks](results/clearance_log.txt) are included. The ZIP contains source, the Docker build recipe, input parameters, traces and results. The installed Docker image remains in the workspace Docker engine.
