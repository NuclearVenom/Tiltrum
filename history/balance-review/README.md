# Restart analysis before release 0.1.0

This folder preserves the historical comparison scripts and their recorded outputs. For the original inputs extract [the active calibration study](../active-balance/two-wheel-active-uno.zip) in a separate working directory. Use the [packaged reproduction check](../../reproduction/README.md) to replay the results reported in the associated manuscript. The source map and bibliography are in [article evidence](../../reproduction/Article/evidence/balance-review).

## Key question

How much robot-specific information has to survive the reset, and what should keep adapting? The most useful follow-up is a fresh comparison of full, one-value, approximate-height and tuned generic initializations, crossed with the choice of runtime estimator. Keep the current analysis exploratory. Ten selected initialization variants used an existing simulated cohort. They were chosen in stages as the results became available.

## Matched AVR instruction replay

Ensure the AVR compiler, avr-libc and binutils are on PATH. Use a fresh directory for the final argument. The archived probe is a simulator instrument and must never be flashed to a robot.

    npm install --prefix replay-deps --no-save avr8js@0.21.1
    NODE_PATH="$PWD/replay-deps/node_modules" python3 matched_timing.py active-balance replay
    diff -ru timing replay/results

The script adjusts the settling mode in a copy of the timing harness for Fixed and Hybrid to match deployment. Each policy uses the same fourteen prerecorded Lite sensor streams and its own host reference. Each timing JSON records 28,000 samples. The four probe sizes refer to the matching instrumented builds. Use the study's separate Arduino core link results for firmware sizing. Real interrupts, sensor fusion, code for user tasks, the sensor and motor drivers, power faults and board timing remain untested. The matched replay verifies arithmetic outputs on the supplied input sequence, not closed-loop performance in hardware.
