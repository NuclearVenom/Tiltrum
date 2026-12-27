# Two-wheel balancing after a controller reset

The literature review and novelty assessment are in review.pdf and review.html. The HTML is standalone. The PDF has clickable reference numbers and linked article titles. The dated review covers the active-balance controller in the included two-wheel-active-uno.zip archive. No controller or acceptance thresholds were changed.

## Key question

How much robot-specific information has to survive the reset, and what should keep adapting? The most useful follow-up is a fresh comparison of full, one-value, approximate-height and tuned generic initializations, crossed with the choice of runtime estimator. Keep the current analysis exploratory. Ten selected initialization variants used an existing simulated cohort. They were chosen in stages as the results became available.

## Literature materials

- evidence.csv contains the 60 annotated sources, their review numbers, keys, authors, title, venue, evidence level, relevance and links. The Full label means relevant passages in a full text were checked. Abstract, Record and Docs distinguish an indexed summary, bibliographic metadata and official documentation. Absence from a summary cannot establish that a feature is missing.
- balance.bib contains the 60 bibliographic records. related-work.tex is an editable journal section with a short contribution and optional results paragraph. manuscript.tex is its compilation wrapper. manuscript.pdf is the compiled section, with references numbered in citation order. Match to the review via BibTeX keys or DOI, as numbering differs. This section needs full-text verification of the closest work before submission.
- search-log.csv lists database queries, retrieval status, counts and successful request URLs. O101 through O112 are OpenAlex citation queries. O113 and C21 to C24 were added after the length comparison. The final OpenAlex quota prevented further extension. The file also records the ten unsuccessful Semantic Scholar requests and planned searches left unexecuted. Only 133 successful queries count toward the 4,217 returned items. Some queries have no hits.
- candidate-index.csv maps deduplicated records to queries. O06.12 means the 13th entry returned by query O06, using zero-based ranks. The export contains metadata and links. Rankings change over time. Official documentation was checked directly. The index is a retrieval log, not a claim that 2,264 papers underwent full review.
- Bibliographic checks used Crossref metadata for 55 DOI records and separate source records for the arXiv version, Zenodo project, Chalmers thesis and two manuals. Title case, author names and ordering were normalized where needed. Reference 32 uses Kai-Yew Lum, consistent with the citation in review source 1, in place of the anomalous Crossref spelling “Lurrr”. Reference 55 uses the CCECE-98 event year because Crossref lacks an issued date and the index gives 2002. Verify both with publisher originals during final copy editing. Reference 18 follows the manuscript author line. The manuals have an access date. Technical project and preprint records do not carry the same weight as peer-reviewed experiments.
- No conclusion about patentability, code licensing, or global priority is intended. The search was selective and capped. It did not exhaust subscriber indexes, conference supplements, code or patent repositories. The two closest self-tuning references 13 and 15 were assessed from indexed abstracts.

Compile the optional manuscript section from this folder with TeX Live, natbib and Latin Modern.

    pdflatex manuscript.tex
    bibtex manuscript
    pdflatex manuscript.tex
    pdflatex manuscript.tex

## Reproducing the experimental audit

Extract two-wheel-active-uno.zip in this folder to produce active-balance/. That archive is a byte-for-byte copy of the prior study. Its SHA-256 is f1d592f6a5296a63cabbfbb4c4969f7856942f71db95dd7975c1c47eeba421d7. The original archive contains the simulations, inputs, header files, AVR probes, test traces, results and methodology. It is supplied to avoid any dependency on private workspace paths. Files from that archive need no changes.

The review used Python 3.12.14, NumPy 2.3.5, SciPy 1.17.0, GNU C++ 14.2 with OpenMP, avr-g++ 7.3, avr-libc, Node 24.22.3 and avr8js 0.21.1. Reanalysis and the additional reduced simulations need only Python with those scientific packages and g++ with OpenMP. ROS and Gazebo are only needed to rerun the original 3D physics. Neither was used to generate the new profile replacements.

    unzip -q two-wheel-active-uno.zip
    (cd active-balance && sha256sum -c results/core.sha256)
    python3 audit.py active-balance
    python3 profile_test.py active-balance reproduced
    python3 fields.py active-balance reproduced
    diff -u fields.csv reproduced/fields.csv
    diff -u profile-test.json reproduced/profile-test.json

The first program rewrites reanalysis.json and common-cohort.csv beside itself. The second compiles the unchanged simulator, verifies the personal runs, and tests two generic initializations. Its byte checks may depend on the compiler. The third uses the same executable and adds seven replacements. The full run is 10 variants × 969 fitted designs × 8 trials = 77,520 trajectories. The 7,752 personal runs replicate existing data. The 69,768 other runs are new contrasts on those same robots. The initial three variants were followed by five field replacements, then the fitted-length and true-height-only alternatives. No new held-out design sample was drawn.

- profile-test.json and profile-scores.csv cover the three starting profiles. The nominal profile uses the values of the four initial fields in Balance.h. It is loaded via Lite.begin and differs from the previous fully adaptive controller that started without an imported file. The pooled profile uses four component-wise medians from the earlier 959 fitted designs.
- fields.csv contains all ten variants. Each difference is complete personal profile minus the row variant in percentage points. The joint outcome requires both the original success flag and peak absolute yaw no greater than 10 degrees. Records in paired-runs/ are the original trial outputs for the ten variants, including failures.
- A no_ prefix means that one fitted field was replaced by its nominal constant. pitch_only retains fitted length and response. length_only retains the fitted length. height_only uses the simulator's unloaded bare-body center height in the length field and nominal values elsewhere. This privileged diagnostic is unavailable to an ordinary controller unless the geometry is independently supplied. Every variant loads four scalars and runs the same ordinary Lite code. Changing fields does not demonstrate a working alternative calibration procedure or a physically smaller binary.
- A deploy ID divided by seven with integer division identifies the chassis. The remainder indicates empty, low payload position, high payload position, off-center, sliding, push or combined stress. The restart files have one row per design. Compare the deploy files with identical IDs.
- common-cohort.csv and reanalysis.json cover archived fixed, hybrid, adaptive and Lite policies. The JSON arrays of paired changes give point estimate, 2.5th and 97.5th percentiles in percentage points. Gate counts are diagnostic when not using the approved group. The group labeled float denotes fully adaptive floating-point reload. The estimate of mismatch is compared with the imposed per-side signed gain parameter, not with measured motor torque.
- The common-cohort comparisons are conditional on a successful active fit before mode-specific screening. They include unapproved profiles for diagnosis. Full workflow scores instead use the original results/summary.csv file. The paired intervals resample whole robots with 5,000 replicates and seed 953271. The existing archive used 4,000 bootstrap replicates for the original comparisons. No multiplicity correction was applied. None of the new tests establishes noninferiority or physical safety.

## Matched AVR instruction replay

Ensure the AVR compiler, avr-libc and binutils are on PATH. Use a fresh directory for the final argument. The archived probe is a simulator instrument and must never be flashed to a robot.

    npm install --prefix replay-deps --no-save avr8js@0.21.1
    NODE_PATH="$PWD/replay-deps/node_modules" python3 matched_timing.py active-balance replay
    diff -ru timing replay/results

The script adjusts the settling mode in a copy of the timing harness for Fixed and Hybrid to match deployment. Each policy uses the same fourteen prerecorded Lite sensor streams and its own host reference. Each timing JSON records 28,000 samples. The four probe sizes refer to the matching instrumented builds. Use the study's separate Arduino core link results for firmware sizing. Real interrupts, sensor fusion, code for user tasks, the sensor and motor drivers, power faults and board timing remain untested. The matched replay verifies arithmetic outputs on the supplied input sequence, not closed-loop performance in hardware.
