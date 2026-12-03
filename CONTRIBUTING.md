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
