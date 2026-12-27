# Tiltrum development history

The Git history imports retained project snapshots in development order. Commit times reflect the import. Each numbered tag contains the original controller source and examples for that version. Packaging and documentation accompany the final tag.

## Arduino releases

- **[0.6.0](releases/Tiltrum-0.6.0.zip)** — Improve braking and compensate for moving loads. [Study](studies/locomotion-v06/README.md)
- **[0.5.0](releases/Tiltrum-0.5.0.zip)** — Add velocity commands and adaptive steering. [Study](studies/locomotion/README.md)
- **[0.4.0](releases/Tiltrum-0.4.0.zip)** — Check loaded stability and estimate mass distribution. [Study](studies/loaded-stability/README.md)
- **[0.3.0](releases/Tiltrum-0.3.0.zip)** — Estimate payload limits after calibration. [Study](studies/payload-capacity/README.md)
- **[0.2.0](releases/Tiltrum-0.2.0.zip)** — Guard commissioning on weak drives. [Study](studies/weak-drive/README.md)
- **[0.1.0](releases/Tiltrum-0.1.0.zip)** — Compare single-value calibration with four alternatives. [Study](studies/compare/README.md)

## Pre-release experiments

The earliest nine folders contain the original bundled experiments and browsable sources. Run their scripts from a clean extraction. Development studies used different criteria and sometimes reused designs.

- [Model two-wheel balance and evaluate fixed control](history/balance/README.md) · [Study ZIP](history/balance/two-wheel-balance.zip)
- [Identify pitch response during balancing](history/study/README.md) · [Study ZIP](history/study/adaptive-two-wheel-study.zip)
- [Predict saturation and gearbox reversals](history/predictive/README.md) · [Study ZIP](history/predictive/predictive-balance-uno.zip)
- [Estimate recovery limits before commanding torque](history/recovery/README.md) · [Study ZIP](history/recovery/two-wheel-recovery-uno.zip)
- [Cross-check the controller with ROS 2 and Gazebo](history/gz-balance/README.md) · [Study ZIP](history/gz-balance/ros2-gazebo-balance.zip)
- [Adapt yaw feedback to unequal wheel drives](history/yaw-balance/README.md) · [Study ZIP](history/yaw-balance/two-wheel-yaw-uno.zip)
- [Compensate for payload motion and limited drive authority](history/payload-balance/README.md) · [Study ZIP](history/payload-balance/two-wheel-payload-uno.zip)
- [Save calibration profiles and replay cold starts](history/profile-balance/README.md) · [Study ZIP](history/profile-balance/two-wheel-calibration-study.zip)
- [Qualify profiles with two supervised releases](history/active-balance/README.md) · [Study ZIP](history/active-balance/two-wheel-active-uno.zip)
- [Compare retained calibration fields on matched restarts](history/balance-review/README.md)
