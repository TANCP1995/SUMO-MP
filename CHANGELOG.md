# Changelog

## [Unreleased]

- Add release-triggered PyPI Trusted Publishing using validated release assets, and lightweight cross-platform CI.
- Document PyPI installation, version pinning, optional dependencies and release distribution; add package metadata links.
- Add `--backend libtraci`, SUMO's C++ TraCI client from `$SUMO_HOME/tools`: a separate SUMO process like traci (GUI supported) with faster protocol parsing and identical decisions.
- Between decision epochs, reuse the visit of a vehicle whose edge, route, route index and type are unchanged, and read the vehicle class only when a step uses it. Decisions and signal events are unchanged.
- Remove the unused `permissions.score_phase`.

## [1.0.8]

- Optimize subset observation using tiered TraCI vehicle subscriptions. Unobserved vehicles subscribe only to TypeID; observed vehicles subscribe to the required traffic state. Reuse current-step type labels and query missing labels directly.
- Handle dynamic type changes, subscription downgrades and direct-reader fallback without changing the observation sample or pressure formulation. Subscription ownership and step/observation ordering requirements remain unchanged.
- In the tested partial-observation cases, reduce direct TypeID queries by about 99.7% and achieve 2.55–3.32x overall runtime speedups. See [validation](validation/README.md) for measured cases and scope.
- Preserve exact control and trip results in the tested configurations; no new API or dependency requirements.

## [1.0.7]

- Check the configuration file, SUMO executable, display and optional Python packages before SUMO starts; report setup and configuration errors in one line with a hint (`--traceback` for the full traceback). Exit status 2 for setup/configuration errors, 1 for failures during the run.
- Find SUMO in `$SUMO_HOME/bin` when it is not on PATH, including Windows executable paths.
- Pass arguments after a standalone `--` to SUMO, for example `-- --tripinfo-output trips.xml`; with `--config` they are appended to `run.sumo_args`.
- Print a one-line run summary (controlled signals, decisions, phase changes, simulated time, wall time) and warn when no decision was made; `--quiet` suppresses it. `MPController.summary()` returns the same counts.
- Name unknown `--tls` IDs and list the available ones; suggest `--control-start` when a native program does not start in an approved green.
- `examples/external_traci.py` uses batched subscriptions; the performance notes compare readers and backends.
- Add the generated [Python API reference](docs/en/api.md) (`docs/api_reference.py`) covering every `MPController` parameter, method and extension context; describe the discharge-feedback options in `--help`.
- Signal diagnostics list served movements in sorted order, so `signals.jsonl` is identical across runs; previously the order depended on Python's hash seed.
- Transit eligibility fixes (#5):
  - callbacks accept binary Python and NumPy real scalars and reject arrays, complex values and other invalid returns;
  - an explicit `transit_distance_factor` or `transit_departure_lead_time` opts into the policy even when it equals 1.0 or 0.0, as documented; omitted options keep the original path;
  - `TransitPolicy(max_distance=...)` implies fixed distance mode;
  - a warning names transit options that have no effect in the chosen mode.
- Preserve existing valid configurations and control behavior; verify exact regression parity for the tested configurations.
- Thanks to [@Tarard](https://github.com/Tarard) for PR #3 and Issue #5.

## [1.0.6]

- Extend the existing vehicle weight model with fixed and minimum occupancy by vehicle class or exact type, configurable unknown occupancy, and retained measured/fallback occupancy semantics.
- Add `upstream-mean`, applying the same eligible upstream mean to both states of each target movement without changing shared raw downstream states.
- Add opt-in upstream transit eligibility with decision-horizon or fixed distance limits, optional departure lead time, and Python beta callbacks.
- Preserve full logical-link travel times, physical vehicle accounting and the previous default control path.
- Provide native OCC/eOCC-style and Transit-MP examples in the unified controller; no new length normalization or mTransit fallback.
- Verify legacy parity, new weighting, transit eligibility, partial observation, variable intervals, and phase-dependent receiving states on four SUMO networks.

## [1.0.5]

- Add optional link and movement turning structures with historical and instantaneous estimates.
- Add candidate-phase discharge turning based on lane service budgets, positions and historical completion of unknown intentions.
- Preserve the v1.0.4 default link-historical behavior and existing physical storage/load semantics.
- Add turning diagnostics, focused unit tests and independent arithmetic and closed-loop validation.

## [1.0.4]

- Add optional inheritance of phase-specific yellow and red clearance durations from native SUMO signal programs.
- Introduce departure-based clearance as the default transition policy, preserving compatible overlapping green indications during clearance.
- Support continuous G/g priority transitions without artificial yellow or red interruptions.
- Retain the previous intersection-wide clearance policy as an explicit configuration option.
- Estimate VT-MP equivalent switching loss from a rolling history of completed phase switches when using inherited clearance durations.
- Adapt phase scoring, storage correction and interval feasibility to the actual clearance requirements.
- Validate signal execution, heterogeneous clearance durations, overlapping phases and legacy compatibility in closed-loop SUMO experiments.

## [1.0.3]

- Add configurable effective observation lengths for upstream and downstream pressure states.
- Support independent observation regions for Q-MP, PW-MP, CV-MP and VT-MP.
- Track vehicle entry times into virtual observation regions and compute segment-specific free-flow travel times.
- Preserve full-link topology, physical storage, service models and load estimation.
- Preserve original control behavior when observation lengths are unspecified or exceed logical-link lengths.
- Add unit tests and validate against three SUMO networks.

## [1.0.2]

- Prepare the first public release under the Eclipse Public License 2.0 (EPL-2.0).
- Add software authorship and Zenodo archival metadata.
- Include the license in the Python distribution. Control algorithms and defaults are unchanged.

## [1.0.1]

- Recognize near-side channelized turns in both left- and right-hand traffic.
- Preserve explicit U-turns as side movements at verified channelized endpoints.
- Allow a compatible main continuation when its opposite direction changes speed or permissions at a verified channelized endpoint.
- Add mirrored topology regressions. Signal timing and pressure algorithms unchanged.

## [1.0.0]

Initial release of SUMO-MP.
