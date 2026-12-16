# Development

Use an isolated Python environment. Install the package and test dependencies, then run:

```sh
python -m pip install ".[vt,test]"
python -m unittest discover -s tests -v
```

The `test` extra installs Hypothesis and z3. Without them the property-based tests
and invariant proofs are skipped. `python validation/invariants/run_all.py` runs
the z3 proofs and exhaustive checks on their own; see
[validation/invariants](validation/invariants/README.md).

Keep changes to control behavior separate from refactoring. Preserve the order
of floating-point accumulation, signal transitions, route events and diagnostic
semantics. Add focused tests for new behavior and comments for non-obvious
assumptions, not every line. For release builds, verify complete closed-loop records and report the configuration and environment of any performance measurements.
Do not commit restricted network data, local paths or large experiment outputs.

## Distribution

Stable releases are distributed via [PyPI](https://pypi.org/project/sumo-mp/), [GitHub Releases](https://github.com/TANCP1995/SUMO-MP/releases) and [Zenodo](https://doi.org/10.5281/zenodo.24838006). SUMO is installed independently. Build and validate the wheel and source distribution before publishing, and verify installation from PyPI in an isolated environment. Do not overwrite or rebuild an already published version for redistribution. Keep credentials out of the repository.

For documentation-only changes, review the diff and check links and installation commands; large simulation regressions are not required. Run focused tests for implementation changes and representative closed-loop validation when control behavior is affected.

## Automated PyPI publishing

The `publish.yml` workflow runs when a stable GitHub Release is published. It downloads the two locally built and validated distribution files attached to the release, checks the tag against both package versions, checks the distribution metadata, and uploads the original files to PyPI via Trusted Publishing. It does not rebuild the distributions. The `tests.yml` workflow runs unit tests and package installation checks without installing the SUMO executable.

One-time setup: configure the existing PyPI project with GitHub owner `TANCP1995`, repository `SUMO-MP`, workflow `publish.yml` and environment `pypi`. Restrict the GitHub environment to version tags (`v*`). No API token or repository secret is required.

For each new stable version, complete local validation, update version and citation metadata, commit and tag the release, and build the distributions from that release source. Create a draft GitHub Release and attach `sumo_mp-X.Y.Z-py3-none-any.whl` and `sumo_mp-X.Y.Z.tar.gz` before publishing. Check the workflow result and verify the installed PyPI version. Never replace a published tag or redistribute rebuilt files under an existing version. If publishing fails, inspect the workflow and PyPI before retrying; an already uploaded file cannot be overwritten.
