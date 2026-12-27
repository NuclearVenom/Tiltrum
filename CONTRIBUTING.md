# Contributing to Tiltrum

Start with the [code of conduct](CODE_OF_CONDUCT.md) and the [Arduino guide](docs/Arduino.md). Contributions to the control code, analysis, documentation and reproducibility tools are welcome.

## Report a problem

Use a [GitHub issue](https://github.com/NuclearVenom/Tiltrum/issues) for ordinary defects. Include the tag or commit, toolchain, simulation engine, input file or seed, trial ID, expected behavior and observed outcome. Attach the shortest reproducible example. Remove credentials, personal details and private telemetry. For sensitive safety or conduct concerns, follow the private reporting process in the code of conduct.

## Propose a change

1. Fork the repository and branch from main. Keep one purpose per pull request.
2. For controller work, edit the current headers under src and add a deterministic host regression test. Document sample period, units, signs, saturation, watchdog and fault behavior. Keep the serial examples disconnected from motor outputs.
3. Run `bash tests/run.sh`. For changes affecting published comparisons, also follow the [reproduction guide](reproduction/README.md) and run `bash reproduction/verify.sh`. Run the relevant simulator tests for new control behavior. Record dependencies, seeds, rejected designs, early stops, resource costs and regressions. Explain which checks you could not run.
4. Reproduce the existing baseline before making comparisons. Keep the original releases, trial records, checksums and evaluation rules unchanged. Put new experiments in a new directory with a dated protocol, explicit controller versions and separate development and evaluation designs. Once a cohort has informed tuning, describe it as development data.
5. In the pull request, explain the problem, change, validation and limitations. Include before-and-after results for the same paired starts where applicable. Disclose material use of AI tools and identify any third-party code.

Submitting a contribution means you have the right to share it under the project's [MIT license](LICENSE). Retain attribution and third-party notices. Never publish a manuscript under review, private correspondence or data without permission.

A simulation pass does not establish safe operation. Physical tests require an independent motor cutoff, a supported fixture, current limits, controlled access and an operator able to abort the test.
