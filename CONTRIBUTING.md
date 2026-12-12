# Development

Use an isolated Python environment. Install the package and test dependencies, then run:

```sh
python -m pip install ".[vt]"
python -m unittest discover -s tests -v
```

Keep changes to control behavior separate from refactoring. Preserve the order
of floating-point accumulation, signal transitions, route events and diagnostic
semantics. Add focused tests for new behavior and comments for non-obvious
assumptions, not every line. For release builds, verify complete closed-loop records and report the configuration and environment of any performance measurements.
Do not commit restricted network data, local paths or large experiment outputs.

## Distribution

Stable releases are distributed via [PyPI](https://pypi.org/project/sumo-mp/), [GitHub Releases](https://github.com/TANCP1995/SUMO-MP/releases) and [Zenodo](https://doi.org/10.5281/zenodo.24838006). SUMO is installed independently. Build and validate the wheel and source distribution before publishing, and verify installation from PyPI in an isolated environment. Do not overwrite or rebuild an already published version for redistribution. Keep credentials out of the repository.

For documentation-only changes, review the diff and check links and installation commands; large simulation regressions are not required. Run focused tests for implementation changes and representative closed-loop validation when control behavior is affected.
