# SUMO-MP

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24838006.svg)](https://doi.org/10.5281/zenodo.24838006)

Max-Pressure traffic signal control for existing Eclipse SUMO simulations.
SUMO-MP is a separate Python package; it does not modify SUMO itself.

[English user guide](docs/en/README.md) | [中文用户指南](docs/zh/README.md)

## Overview

- Q-MP, PW-MP and CV-MP with fixed or variable decision intervals (VT-MP).
- Automatic construction of logical links and movements from SUMO networks.
- Configurable and independent upstream/downstream pressure observation lengths.
- Full or partial vehicle observation, vehicle weighting and configurable service rates.
- Selected traffic lights and optional control windows with soft handovers.
- TraCI and libsumo interfaces, decision logs and topology diagnostics.

## Installation

Use Python 3.10 or later and install SUMO separately. Install the supplied wheel:

```sh
python -m pip install "sumo_mp-1.0.3-py3-none-any.whl[traci,vt]"
python -m sumo_mp --version
```

Alternatively, from the source directory:

```sh
python -m pip install ".[traci,vt]"
```

The wheel does not contain the SUMO executable. SciPy is required for VT-MP.

## Usage

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --interval 15
sumo-mp scenario.sumocfg --pressure cv-mp --timescale variable
sumo-mp scenario.sumocfg --control-start 900 --control-end 4500
sumo-mp-topology scenario.sumocfg --output topology.json
```

`scenario.sumocfg` denotes your existing SUMO configuration. Use `--binary`
if SUMO is not on PATH and `--gui` for visualization with TraCI.

## Documentation

- [User guide (English)](docs/en/README.md) | [用户指南（中文）](docs/zh/README.md)
- [Command-line reference](docs/cli-reference.txt) (`sumo-mp --help`)
- [Service model details](docs/en/service-model.md) | [服务率模型（中文）](docs/zh/service-model.md)
- [Python and JSON examples](examples/README.md)
- [Software validation](validation/README.md)
- [Changes](CHANGELOG.md) | [Contributing](CONTRIBUTING.md)

## Citation

Zenodo software archive (all versions): [10.5281/zenodo.24838006](https://doi.org/10.5281/zenodo.24838006).

For reproducible research using v1.0.2, cite the version-specific DOI: [10.5281/zenodo.24838007](https://doi.org/10.5281/zenodo.24838007).

See [CITATION.cff](CITATION.cff) for software citation metadata and the user guide
for references to the control methods. SUMO-MP is not an official SUMO component.

## License and attribution

Distributed under the [Eclipse Public License 2.0](LICENSE). See [AUTHORS.md](AUTHORS.md) for authorship and [CITATION.cff](CITATION.cff) for citation metadata.
