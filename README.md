# Tiltrum

**A Lightweight Adaptive Balancing Framework for Two-Wheeled Robots with Single-Parameter Calibration**

*Simulation-based evaluation of restart performance, locomotion and braking under varying payloads*

[Arduino library 0.6.0](releases/Tiltrum-0.6.0.zip) · [Integration guide](docs/Arduino.md) · [Results by maneuver](studies/locomotion-v06/OUTCOMES.md) · [Reproduce the analyses](reproduction/README.md) · [Citation](CITATION.cff)

Tiltrum is a C++11 controller for an upright body on two independently driven, side-by-side wheels. It separates the program that calibrates a robot from the application that runs after a firmware change. One four-byte floating-point value carries the learned pitch response between them. The application still needs sensor calibration, wheel geometry, motor drivers, timing and safety logic.

**Research software.** All reported robot measurements come from simulation. The Uno measurements come from cross-compilation and AVR instruction replay. A real robot can fall even after qualifying. The examples consume recorded measurements and cannot drive motors. Use a catch fixture, current limiting, independent motor cutoff and a watchdog for any physical development. The controller requires a supported, nearly upright start.

## Getting started

For Arduino IDE, download [the library ZIP](releases/Tiltrum-0.6.0.zip), select **Sketch → Include Library → Add .ZIP Library**, then open an example under **File → Examples → Tiltrum**. The full research archive is much larger than the library. The serial examples target a classic 16 MHz ATmega328P Uno.

For a quick check on Linux with Git and a C++11 compiler, use the commands below. From an extracted archive, start with the last command inside the project directory.

```sh
git clone https://github.com/NuclearVenom/Tiltrum.git
cd Tiltrum
bash tests/run.sh
```

The [host check](tests/host.cpp) exercises invalid calibration, command expiry, braking, sensor failure and disarm with synthetic inputs. It requires no Arduino or ROS installation.

## From calibration to motion

| Stage | Inputs and behavior | Source |
|---|---|---|
| Fit | Run 2,000 samples at 200 Hz on the unloaded robot. Bounded probes provide excitation while pitch feedback stays active. Reject unsafe, unsettled or drifting fits. | [Calibrate.h](src/Calibrate.h) |
| Qualify | Use a fresh controller for each of two supported releases near +3.5° and −3.5°. Each lasts 1,200 ticks. Both must pass the settling and excursion checks. | [Single.h](src/Single.h), [Qualify.h](src/Qualify.h) |
| Save and restart | Publish a validated `tw::Length` in metres. Store identity, version and integrity checks separately. After reflashing, restore the same profile for the same chassis. | [Commission example](examples/Commission/Commission.ino) |
| Balance | Estimate effective drive response during operation, forecast pitch motion and limit the control request. Allocate common wheel effort to pitch before using the remaining differential effort for steering. | [Lite.h](src/Lite.h), [Balance.h](src/Balance.h) |
| Move | Track velocity and yaw rate with bounded reference ramps. Adjust for braking, drive reserve, wheel slip and slow changes in equilibrium tilt. | [Motion.h](src/Motion.h), [Motion example](examples/Motion/Motion.ino) |

### What the coefficient represents

The estimate is an **effective pitch length**. Inertia, traction, delay and actuator dynamics influence it. Measuring the vertical center of mass alone cannot identify all of those effects.

The fit in [Balance.h](src/Balance.h) uses six-tick blocks. Let Δω be the change in mean pitch rate, Δv the change in wheel velocity and θ the pitch including trim. The implementation forms a velocity residual y and updates two fading sums on accepted observations.

```text
y      = 0.205 × θ − Δv
weight = 1 / (0.04 + Δω²)
A      = 0.96 × A + weight × Δω²
B      = 0.96 × B + weight × Δω × y
length = clamp(B / A, 0.052, 1.32) metres
```

The initial values are A = 0.016 and B = 0.0048. Samples must satisfy the excitation, velocity and sign gates. When travel exceeds 0.12 m and estimated length exceeds 0.28 m, the guarded fit can suppress further probes and change the feedback setting. Separate pitch and travel cutoffs can abort the fit. These empirical limits depend on the studied robot family.

The runtime controller initializes the remaining estimates from defaults. It uses a mixture of fixed-point and floating-point operations, including Q13 sensor and effort values, and a short pitch forecast. A slowdown with increasing pitch rate can trigger up to 35 ms of assistance at a sill. The optional mapped approach requires a separately verified course. Load compensation reacts to a tilt residual, which can also respond to grade or sensor bias.

### Application interface

The calling firmware supplies fresh, signed measurements every 5 ms. The following illustrates the order of operations. The application must supply the verified profile, measurements, command freshness and external interlocks.

```cpp
#include <Tiltrum.h>

tw::MotionDrive motion;

bool startSession(tw::Length verifiedProfile) {
    return motion.begin(verifiedProfile);
}

// Invoke only when a new command arrives. A stale command must expire.
bool onCommand(float metresPerSecond, float radiansPerSecond) {
    return motion.request(metresPerSecond, radiansPerSecond);
}

tw::MotionDrive::Output update(float pitch, float pitchRate, float speed,
                               float distance, float yawRate, float encoderYaw,
                               bool sensorsHealthy) {
    return motion.tick(pitch, pitchRate, speed, distance,
                       yawRate, encoderYaw, sensorsHealthy);
}
```

Angles are radians, distances metres and rates per second. Encoder yaw is unwrapped. The controller returns normalized left and right requests. Validate timestamps, axis signs, interlocks and output polarity independently. Use `motion.brake()` for a controlled stop. After 30 ticks without a refreshed command, the controller requests braking while continuing balance. A zero speed reference does not imply the chassis has stopped. Use independent power isolation on faults.

Optional [capacity](src/Capacity.h) and [loaded stability](src/Loaded.h) checks need extra inputs and storage. They support supervised testing. A predicted capacity cannot establish safe travel.

## Results

### Calibration and restart

In a retrospective replay of 969 designs, restoring length alone yielded **6,378 of 6,783** successful starts against **5,907** for nominal initialization. The paired difference was +6.94 percentage points, with a 95% interval from +5.91 to +8.01. Substituting simulated body height yielded 6,383 passes. [Retrospective comparisons](reproduction/Article/field_contrasts.csv)

A separate initial comparison assigned seven scenarios to each design. If a procedure withheld a profile, the seven scheduled starts earned zero credit. These are scheduled success rates. The denominator includes rejected designs.

| Procedure | Reduced model, 1,024 designs | Gazebo, 48 designs |
|---|---:|---:|
| One fitted coefficient | 6,155 / 7,168 (85.87%) | 291 / 336 (86.61%) |
| Four fitted coefficients | 6,225 / 7,168 (86.84%) | 302 / 336 (89.88%) |
| Cascaded PID | 3,878 / 7,168 (54.10%) | 172 / 336 (51.19%) |
| Integral LQR | 3,724 / 7,168 (51.95%) | 188 / 336 (55.95%) |
| RLS self-tuner | 5,362 / 7,168 (74.80%) | 247 / 336 (73.51%) |

Differences in qualification accounted for 69 of the 70 fewer reduced-model passes with one coefficient. On the 886 designs approved by both procedures the counts were 5,874 and 5,875. This comparison does not establish equivalence. In a later test on 1,024 new designs, the guarded one-value fit reached 88.36% versus 85.81% for the initial procedure and 87.30% for four values.

[All five procedures](results/Stationary-five-controllers.csv) · [Qualification breakdown](reproduction/Article/qualification_decomposition.csv) · [Guarded fit](results/Guarded-fit-summary.csv)

### Locomotion on the same saved profile

Each qualified design faced 12 maneuvers with five load layouts. Those layouts were empty, low centered, high centered, fixed offset and sliding. The two versions received identical profiles and matched starting conditions within each engine. There were **18,720 paired starts**, or 37,440 individual primary runs. The engines used different designs.

| Engine | Qualified | 0.5.0 passes | 0.6.0 passes | Paired change, 95% interval |
|---|---:|---:|---:|---:|
| Reduced | 293 / 320 | 15,281 / 17,580 (86.92%) | 16,043 / 17,580 (91.26%) | +4.33 points [3.77, 4.89] |
| Gazebo | 19 / 20 | 941 / 1,140 (82.54%) | 990 / 1,140 (86.84%) | +4.30 points [3.16, 5.53] |

Counting every assigned motion slot, including those that never qualified, gives **83.56%** and **82.50%** for 0.6.0. A pass required task completion, tracking and settling within the frozen criteria. A design can appear in 60 pairs. The [analysis](reproduction/Article/reanalyse.py) accounts for clustering by robot.

![Paired changes by task. Gazebo gains concentrate in braking, and the two engines disagree about sharp steps.](reproduction/Article/effects.png)

- **Braking.** Gazebo passes rose from 35 to 74 of 95. Braking accounted for 39 of 49 net gains. Among 94 pairs reaching sustained low speed under both versions, the median paired improvement was 0.205 s. The result depends on the original 1.8 s deadline. Outside braking the change was +0.96 points with a 95% interval of −0.38 to +2.20.
- **Unexpected steps.** Reduced-model passes rose from 939 to 1,071 of 1,465. Gazebo passes fell from 42 to 40 of 95. Mapped approaches are a separate experiment.
- **Moving loads.** Sliding-load passes rose from 2,588 to 2,875 of 3,516 in the reduced model and from 154 to 165 of 228 in Gazebo.
- **Failures.** Early stops fell from 344 to 296 in the reduced model and rose from 67 to 72 in Gazebo. One tall design stopped early in all 12 high-load tests with 0.6.0. Only 47 reduced designs and one Gazebo design passed all 60 starts.

[All maneuvers and loads](results/Motion-by-task-and-load.csv) · [All 60 combinations](studies/locomotion-v06/results/matrix.csv) · [Braking sensitivity](reproduction/Article/deadline_sensitivity.csv) · [Failure analysis](studies/locomotion-v06/results/high_case.csv)

### Models and limits

The motion study sampled body masses from 0.4 to 14 kg, body heights above the axle from 0.07 to 0.62 m and wheel radii from 32 to 115 mm. Models include motor mismatch, lag, voltage sag, saturation, gearbox clearance, friction, encoder errors, noise and feedback delay. Both advance five 1 ms physics steps per control cycle. The reduced model approximates obstacle contact. ROS 2 Jazzy with Gazebo Harmonic uses DART dynamics and explicit geometry. Neither captures every tire, load or embedded timing effect. The holdout designs came from the same synthetic family used in development.

The 16 MHz Uno motion link test with placeholder I/O used **24,008 bytes flash** and **296 bytes static RAM**. The separate AVR controller replay measured 344 bytes of observed peak stack and a longest observed tick of 1.856 ms across 15,600 samples. These are observed values. Actual sensor drivers, application logic, interrupts and motor interfaces consume further resources. Build commissioning and deployment separately. [AVR replay](studies/locomotion-v06/results/avr_motion.json) · [Link sizes](studies/locomotion-v06/results/motion_link.txt)

## Reproduce the analysis

Use Linux, Python 3.12, a C++ compiler with OpenMP and the undefined behavior sanitizer, Bash, GNU utilities, tar, XZ and unzip.

```sh
python3 -m venv .venv
. .venv/bin/activate
python3 -m pip install -r reproduction/requirements.txt
bash reproduction/verify.sh
# Optional longer check of the historical calibration substitutions
bash reproduction/verify.sh --fields
```

The default check validates hashes, reconstructs outcome tables and paired comparisons, checks 55,224 motion rows including supplementary tests, and regenerates plots in a temporary directory. It uses stored simulator outputs. To rerun the physics, extract the desired study in a writable directory and follow its own instructions. The [reproduction guide](reproduction/README.md) maps article sections to evidence. In this checkout the four supplementary archives have already been combined under `reproduction/`.

| Resource | Contents |
|---|---|
| [Source](src) and [sketches](examples) | The current library and five recorded-data examples |
| [Releases](releases) and [history](CHANGELOG.md) | Six Arduino ZIPs and the development sequence |
| [Study index](studies/README.md) | Protocols, simulator bundles and result files by version |
| [Trial data](reproduction/Article/data) | Frozen per-start rows, design records and retrospective outputs |
| [Replay archives](reproduction/Replays) | Simulator sources, calibration inputs, controllers and replay scripts |
| [Development history](history) | Earlier code and study archives. Historical panels can overlap with later experiments. Keep their denominators separate. |

## Research, citation and reuse

**Ranasurya Ghosh** · Independent Researcher, Kolkata, West Bengal, India · [ORCID 0009-0002-3733-9545](https://orcid.org/0009-0002-3733-9545)

**Associated manuscript**  
Tiltrum: A Lightweight Adaptive Balancing Framework for Two-Wheeled Robots with Single-Parameter Calibration  
*Simulation-based evaluation of restart performance, locomotion and braking under varying payloads*

For reuse, cite the software version in [CITATION.cff](CITATION.cff) and the particular study. The manuscript title identifies the research and implies no journal acceptance. The author used OpenAI ChatGPT and Codex for assistance with implementation, simulation workflows, analysis, literature searches and writing.

The [MIT license](LICENSE) covers the original project software, documentation and author-generated simulation outputs distributed here. Retain attribution. Third-party tools, bibliographic records and cited works retain their own terms. See [contributing](CONTRIBUTING.md) and the [code of conduct](CODE_OF_CONDUCT.md).
