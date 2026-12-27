# Study index

Use these links to inspect code, protocols and results. Each complete study contains a working directory with its own dependencies and relative paths. Extract it before running its scripts. The runner subdirectories are convenient source views. The frozen archive is authoritative.

| Library | Question | Protocol | Full study | Report |
|---|---|---|---|---|
| [0.1.0](compare/README.md) | Compare single-value calibration with four alternatives | [Plan](compare/PLAN.md) | [Archive](../reproduction/Replays/two-wheel-comparison.zip) | [PDF](compare/comparison.pdf) |
| [0.2.0](weak-drive/README.md) | Guard commissioning on weak drives | [Plan](weak-drive/PLAN.md) | [Archive](../reproduction/Replays/weak-drive-study.tar.xz) | [PDF](weak-drive/safety.pdf) |
| [0.3.0](payload-capacity/README.md) | Estimate payload limits after calibration | [Plan](payload-capacity/PLAN.md) | [Archive](payload-capacity/payload-capacity-study.zip) | [PDF](payload-capacity/capacity.pdf) |
| [0.4.0](loaded-stability/README.md) | Check loaded stability and estimate mass distribution | [Plan](loaded-stability/PLAN.md) | [Archive](loaded-stability/loaded-stability-study.zip) | [PDF](loaded-stability/loaded.pdf) |
| [0.5.0](locomotion/README.md) | Add velocity commands and adaptive steering | [Plan](locomotion/PLAN.md) | [Archive](locomotion/locomotion-study.zip) | [PDF](locomotion/locomotion.pdf) |
| [0.6.0](locomotion-v06/README.md) | Improve braking and compensate for moving loads | [Plan](locomotion-v06/PLAN.md) | [Archive](../reproduction/Replays/mobility-study.tar.xz) | [PDF](locomotion-v06/comparison.pdf) |

## Reading the data

The [main reproduction directory](../reproduction) contains the combined contents of the four journal supplements. Use the individual study archives for simulator reruns. The [per-trial tables](../reproduction/Article/data) and [comparisons](../results) are available directly.

The different populations, thresholds and simulated tasks make the study scores unsuitable for pooling. In particular, the payload studies concern admission to further testing. In the loaded study the controller admitted 4,574 of 11,536 reduced-model starts and 132 of 360 Gazebo starts. Of those admitted, 4,568 and 130 passed. Each simulator had two admitted emergency stops.

For earlier prototypes, see the [development history](../CHANGELOG.md).
