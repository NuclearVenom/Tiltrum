# Tiltrum: A Lightweight Adaptive Balancing Framework for Two-Wheeled Robots with Single-Parameter Calibration

## Simulation-based evaluation of restart performance, locomotion and braking under varying payloads

**Ranasurya Ghosh** · Independent Researcher, Kolkata, West Bengal, India

The article evaluates saved state at restart and two versions of a motion controller. The programs here analyze archived simulations. No hardware measurements or safety certification are implied. Do not run the experimental firmware on an unsupported robot.

## Reproduction

Extract all 4 ZIP files into the same empty directory. Each archive contributes different files to the shared Tiltrum folder. The input files are S1-Analysis.zip, S2-Commissioning.zip, S3-Motion.zip, S4-Guarded-fit.zip. If the publisher renames the ZIP files the extraction procedure remains the same. The reference environment was Linux with Python 3.12, the packages in requirements.txt, GNU core utilities, tar with XZ support, unzip, Bash and g++ with OpenMP and the undefined behavior sanitizer. The full check works in a temporary directory and requires no account, ROS installation or connection to a robot. Use a virtual environment if desired.

```sh
cd Tiltrum
python3 -m venv .venv
. .venv/bin/activate
python3 -m pip install -r requirements.txt
bash verify.sh
```

The default check validates the digests, recomputes stationary summaries and guarded-fit results, checks motion assignments and pass criteria, and regenerates the contrasts and charts. It compares numeric CSV files with their archived copies. Exact byte comparison is intended for the reference versions. Inspect any differences before attributing them to a scientific change. A second option also recompiles and replays the historical field replacements, which takes several minutes.

```sh
bash verify.sh --fields
```

For a quick analysis without the compiler or nested archives, run these commands in a working copy. They overwrite the local derived tables and images. The revision uses the frozen simulated outcomes. Neither the quick analysis nor the default check re-runs Gazebo dynamics.

```sh
cd Article
python3 reanalyse.py
python3 plots.py
```

## Guide to the article

| Location | Data and code |
| --- | --- |
| Sections 2–4 and Tables 1–2 | Article/cited.bib, citation_map.csv, evidence/balance-review/evidence.csv and the PLAN.md files. The citation map records available evidence level. Records without a prior review number were added during revision. |
| Section 5.1 | Article/data contains historical deployment records. personal means all four fitted values. nominal uses defaults. pooled takes component medians from 959 other fits. height_only uses simulator truth. length_only retains one learned field. field_contrasts.csv contains the paired results. Replays/field-inputs.tar.gz, profile_test.py and fields.py reproduce the field substitutions. |
| Tables 3–4 | Article/evidence/compare and qualification_decomposition.csv. Replays/two-wheel-comparison.zip contains all controller outcomes, the source and the two original stationary panels. Excluded candidates may have diagnostic runs. Only approved designs earn deployment credit. |
| Sections 6.1–6.3 and Tables 5–6 | Replays/mobility-study.tar.xz contains the complete motion study with both controllers, input generators, per-run data, protocols and simulator runners. Article/check.py checks 55,224 outcome rows including secondary tests, of which 37,440 belong to the main comparison. Figure 1 uses the original paired.csv. |
| Tables 7–8 and Figures 2–3 | Article/braking.csv, brake_contrasts.csv, deadline_sensitivity.csv and evidence/locomotion-v06/paired.csv. In the latter, preview trials compare 0.6.0 without and with a cue. The primary arms are 0.5.0 and 0.6.0. The metric brake_time uses 99 for missing dwell. |
| Sections 6.5–6.7 | cluster_sensitivity.csv and design_effects.csv give the additional stratified contrasts and influence checks. sensitivity.csv is an earlier unstratified check. The revised intervals for exclusions and early stops use the stratified analysis. The motion archive includes case 138 and the lost-command study. |
| Section 7 and Table 9 | Article/evidence/compare/hardware.csv, evidence/weak-drive and evidence/locomotion-v06/avr_motion.json. Replays/weak-drive-study.tar.xz supplies the full guarded study. Its fresh panel differs from the original reduced panel. Legacy denotes the earlier single-coefficient fit, single denotes its guarded successor, and four denotes the four-field fit. Replays/Tiltrum-0.6.0.zip is the firmware library. |

## Units and interpretation

One stationary design has seven scenarios. Each qualified motion design has five load layouts and twelve tasks, giving 60 starts per arm. Motion identifiers encode 60 times the design index plus 12 times the load index plus the task index, all zero-based. The test and gztest labels refer to the reduced and Gazebo samples. The two simulators used different chassis draws. The motion controller comparison holds the record fixed for each robot.

The primary paired intervals are retained from the archived experiments. Article/reanalyse.py uses seed 614275 for additional analyses, including whole-design resampling within nominal torque strata for motion. No new holdout was sampled for these checks. The 1.8-second scoring rule is the original rule. The other deadlines and omission of the requirement are exploratory. Results in development archives may use different criteria and share inputs with later stages. Never add their denominators to the test panels.

## Provenance and reuse

SHA256SUMS at the root checks file contents against this distribution's local manifest. Replays/SHA256SUMS covers the unchanged frozen release files. The nested CHECKSUMS and Article/experiments.sha256 describe paths in the original project tree. They are provenance indexes for the larger workspace. The package contains the main studies, the guarded study, retrospective material and selected records for earlier development stages. It does not include every historical archive.

For a new physics run, follow the README in the extracted study of interest and use a writable copy. The archives give their own ROS 2 Jazzy, Gazebo Harmonic, toolchain and AVR replay requirements. Real-time behavior and wheel contact can vary by platform. The motion tests used no physical robot.

OpenAI Codex assisted with the code, experiments, review and writing. Matplotlib plotted the numeric exports, with alternative text in Article/alt-text.json. The study archives retain their original documentation and licensing information.
