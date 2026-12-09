# SUMO-MP

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24838006.svg)](https://doi.org/10.5281/zenodo.24838006)

Max-Pressure traffic signal control for existing Eclipse SUMO simulations.
SUMO-MP is a separate Python package; it does not modify SUMO itself.

[English user guide](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/en/README.md) | [中文用户指南](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/zh/README.md)

## Overview

- Q-MP, PW-MP and CV-MP with fixed or variable decision intervals (VT-MP).
- Automatic construction of logical links and movements from SUMO networks.
- Configurable and independent upstream/downstream pressure observation lengths.
- Full or partial vehicle observation, generalized vehicle weighting and configurable service rates.
- Passenger-weighted OCC/eOCC-style pressure and Transit-MP configurations, including optional upstream transit eligibility and distance gating.
- Link- or movement-based turning estimates, including candidate-phase discharge screening.
- Selected traffic lights and optional control windows with soft handovers.
- TraCI and libsumo interfaces, decision logs and topology diagnostics.

## Installation

Use Python 3.10 or later. Install from PyPI together with SUMO itself
([eclipse-sumo](https://pypi.org/project/eclipse-sumo/)), or with the TraCI
client only if SUMO is already installed:

```sh
python -m pip install "sumo-mp[sumo,vt]"     # SUMO-MP, SUMO and TraCI
python -m pip install "sumo-mp[traci,vt]"    # SUMO-MP and TraCI; SUMO installed separately
sumo-mp --version
```

Keep the TraCI version close to your SUMO version. SciPy (`vt`) is required for
VT-MP; `libsumo` is an optional faster backend. To install the development
version from GitHub, or a wheel attached to a
[release](https://github.com/TANCP1995/SUMO-MP/releases):

```sh
python -m pip install "sumo-mp[traci,vt] @ git+https://github.com/TANCP1995/SUMO-MP.git"
python -m pip install "sumo_mp-<version>-py3-none-any.whl[traci,vt]"
```

## Try it without a scenario

The [examples](https://github.com/TANCP1995/SUMO-MP/blob/main/examples/README.md) generate a signalized single intersection,
corridor or grid with low, medium or high demand, so you can try SUMO-MP
before applying it to your own network:

```sh
python examples/scenarios.py corridor --demand medium --output corridor_results
sumo-mp corridor_results/corridor.sumocfg --pressure cv-mp
```

For the v1.0.6 transit additions, see the [vehicle weighting](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/passenger_weights_phase2.md) and [transit eligibility](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/transit_eligibility_phase1.md) guides. The default control behavior is unchanged; the new eligibility policy is opt-in. OCC/eOCC examples use SUMO-MP's existing length normalization and nonnegative pressure, not an exact reproduction of all original paper settings.

## Usage

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --interval 15
sumo-mp scenario.sumocfg --pressure cv-mp --timescale variable
sumo-mp scenario.sumocfg --pressure cv-mp --turning-model movement --turning-mode discharge
sumo-mp scenario.sumocfg --pressure q --length-weighted --vehicle-weighting passengers --vehicle-weight-scope upstream-mean --no-transit-stop-aware
sumo-mp scenario.sumocfg --pressure cv-mp --vehicle-weighting passengers --vehicle-weight-scope upstream --transit-eligibility after-stop
sumo-mp scenario.sumocfg --control-start 900 --control-end 4500
sumo-mp-topology scenario.sumocfg --output topology.json
```

`scenario.sumocfg` denotes your existing SUMO configuration. Use `--binary`
if SUMO is not on PATH and `--gui` for visualization with TraCI.

## Documentation

- [User guide (English)](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/en/README.md) | [用户指南（中文）](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/zh/README.md)
- [Command-line reference](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/cli-reference.txt) (`sumo-mp --help`)
- [Service model details](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/en/service-model.md) | [服务率模型（中文）](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/zh/service-model.md)
- [Vehicle weighting](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/passenger_weights_phase2.md) | [Transit eligibility](https://github.com/TANCP1995/SUMO-MP/blob/main/docs/transit_eligibility_phase1.md)
- [Python and JSON examples](https://github.com/TANCP1995/SUMO-MP/blob/main/examples/README.md)
- [Software validation](https://github.com/TANCP1995/SUMO-MP/blob/main/validation/README.md)
- [Changes](https://github.com/TANCP1995/SUMO-MP/blob/main/CHANGELOG.md) | [Contributing](https://github.com/TANCP1995/SUMO-MP/blob/main/CONTRIBUTING.md)

## Citation

If you use SUMO-MP in your research, please cite the software version and the relevant methodological papers.

### Software Citation

Tan, C. (2026). SUMO-MP: A modular framework for max-pressure traffic signal control in SUMO (v1.0.6). Zenodo. [DOI: 10.5281/zenodo.25003889](https://doi.org/10.5281/zenodo.25003889).

Concept DOI (all versions): [10.5281/zenodo.24838006](https://doi.org/10.5281/zenodo.24838006).

### Implemented Methods

SUMO-MP incorporates control methods and methodological components developed in the following studies.

- **CV-MP:** Tan, C., Sun, D., Liu, H., Rinaldi, M., & van Lint, H. (2026). CV-MP: Max-pressure control in heterogeneously distributed and partially connected vehicle environments. *Transportation Research Part B: Methodological*, 204, 103387. [DOI](https://doi.org/10.1016/j.trb.2025.103387)
- **VT-MP:** Tan, C. (2026). Decision timescales in max-pressure traffic signal control: Theory, methodology, and validation. *arXiv preprint arXiv:2610.32280*. [arXiv](https://arxiv.org/abs/2610.32280)
- **Transit-MP:** Tan, C., Liu, H., Sun, D., Rinaldi, M., & van Lint, H. (2027). Transit-MP: Transit-prioritized max-pressure control in sparse connected vehicle environments. *Transportation Research Part B: Methodological*, 215, 103622. [DOI](https://doi.org/10.1016/j.trb.2026.103622)
- **Priority-MP:** Tan, C., Laskaris, G., Sun, D., Abohariri, R., Rinaldi, M., & van Lint, H. (2026). Dwelling and speed advisory enhanced max-pressure control with transit signal priority. *IEEE Transactions on Intelligent Transportation Systems*, 27(9), 11695–11708. [DOI](https://doi.org/10.1109/TITS.2026.3695849)

The implemented components focus on traffic signal control; the software does not necessarily reproduce every auxiliary function of the original studies, such as transit driver speed advisory.

### Related Research

The following studies cover further methodological developments, applications, and theoretical foundations of max-pressure traffic signal control.

- **Private-MP / DF-MP:** Tan, C., Rinaldi, M., Zeng, Y., Wang, M., Tang, K., & van Lint, H. (2026). Private-MP: Privacy-preserving max-pressure control based on heterogeneous data fusion. *Transportation Research Part C: Emerging Technologies*, 191, 105848. [DOI](https://doi.org/10.1016/j.trc.2026.105848)
- **Regret-MP:** Tan, C., Hu, Q., & Wang, M. (2026). Regret-based max-pressure traffic signal control under uncertain traffic states. *arXiv preprint arXiv:2610.32290*. [arXiv](https://arxiv.org/abs/2610.32290)
- **Composite MP:** Zhu, J., & Tan, C. (2026). Stability-preserving reinforcement learning for heterogeneity-aware composite max-pressure traffic signal control. *arXiv preprint arXiv:2610.31037*. [arXiv](https://arxiv.org/abs/2610.31037)
- **Eco-MP:** Wang, H., Li, S., Tan, C., Liu, H., Tang, K., & Hu, J. (2026). Eco-MP: Ecological max-pressure traffic signal control with ecological driving. *arXiv preprint arXiv:2611.06155*. [arXiv](https://arxiv.org/abs/2611.06155)
- **MP Review:** Al Asif, A., Tan, C., Gayah, V. V., & Liu, H. (2026). A review of max-pressure traffic signal control algorithms: State of the art and research opportunities. *arXiv preprint arXiv:2611.04029*. [arXiv](https://arxiv.org/abs/2611.04029)
- **CV-MMP:** Tan, C., Rinaldi, M., & van Lint, H. (2025). CV-MMP: Max-pressure control for multi-modal traffic in partially connected vehicle environments. Conference paper. [Full text](https://resolver.tudelft.nl/uuid:8cb0be01-ffd1-4d0a-b551-f43e9d15f5f7)
- **Private-MP (Conference):** Tan, C., Rinaldi, M., Zeng, Y., Wang, M., & van Lint, H. (2025). Private-MP: Privacy-preserving max-pressure control based on mobile edge computing. *2025 9th International Conference on Models and Technologies for Intelligent Transportation Systems (MT-ITS)*. [DOI](https://doi.org/10.1109/MT-ITS68460.2025.11223553)

See [CITATION.cff](https://github.com/TANCP1995/SUMO-MP/blob/main/CITATION.cff) for machine-readable software citation metadata. SUMO-MP is not an official SUMO component.

## License and attribution

Distributed under the [Eclipse Public License 2.0](https://github.com/TANCP1995/SUMO-MP/blob/main/LICENSE). See [AUTHORS.md](https://github.com/TANCP1995/SUMO-MP/blob/main/AUTHORS.md) for authorship and [CITATION.cff](https://github.com/TANCP1995/SUMO-MP/blob/main/CITATION.cff) for citation metadata.
