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

## Continuous integration

`.github/workflows/tests.yml` runs the unit tests on Linux and Windows with
Python 3.10, 3.12 and 3.13, a short closed-loop run with SUMO installed from
PyPI (`eclipse-sumo`), and a build of the wheel and source distribution with
`twine check`.

## Releases

Releases are published to PyPI by `.github/workflows/publish.yml` when a GitHub
release is published. It uses PyPI trusted publishing, so no API token is stored.

One-time setup by a maintainer:

1. On PyPI, add a trusted publisher: *Your account → Publishing → Add a new
   pending publisher*, project `sumo-mp`, owner `TANCP1995`, repository
   `SUMO-MP`, workflow `publish.yml`, environment `pypi`.
2. On GitHub, create the environment `pypi` (*Settings → Environments*);
   optionally require a reviewer.

For each release:

1. Update `version` in `pyproject.toml`, `__version__` in `sumo_mp/__init__.py`,
   `CHANGELOG.md` and the citation metadata.
2. Create a GitHub release with tag `v<version>`. The workflow checks that the
   tag matches the package version, builds, and uploads to PyPI.
