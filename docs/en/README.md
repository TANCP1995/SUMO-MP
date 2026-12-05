# SUMO-MP

## Overview

SUMO-MP implements Max-Pressure traffic signal control for microscopic SUMO
simulations. It reads a SUMO network and observed vehicles, constructs logical
links and movements, and controls the selected traffic lights through TraCI or
libsumo. Existing route files, vehicle dynamics and network XML are not changed.

## Installation

Requirements: Python >=3.10, SUMO installed separately, a matching TraCI or
libsumo Python interface. SciPy is required for VT-MP. Install the supplied
wheel:

```sh
python -m pip install "sumo_mp-1.0.2-py3-none-any.whl[traci,vt]"
python -m sumo_mp --version
```

Use the existing environment with `--no-deps` if the required dependencies are
already present. The closed-loop validation environment used SUMO/TraCI
1.26.0 and Python 3.12.7. See [validation](../../validation/README.md) for
test coverage. The SUMO executable is not included in the wheel.

## Usage

Pass an existing `.sumocfg` file to the command. No preprocessing of the SUMO
input is necessary in the usual case. The network must include valid traffic
light programs with approved service phases. If the starting state is not an
approved green, use a soft control window; `--initial-phase first-green` is
only for an empty time-zero start.

```sh
sumo-mp scenario.sumocfg
sumo-mp scenario.sumocfg --pressure q --length-weighted --interval 15
sumo-mp scenario.sumocfg --pressure pw --timescale variable
sumo-mp scenario.sumocfg --pressure cv-mp --gui
```

If the SUMO binary is not on PATH, use `--binary <FILE>`. On Windows, for example:

```powershell
sumo-mp scenario.sumocfg --binary "C:\Program Files (x86)\Eclipse\Sumo\bin\sumo.exe"
```

### Pressure methods

| Value of `--pressure` | Description |
|---|---|
| `q` | Vehicle count (Q-MP). Add `--length-weighted` for length-normalized Q-MP. |
| `q-halt` | Stopped-vehicle count; threshold `--stop-speed` (m/s). |
| `pw` | Position-weighted pressure (PW-MP), using position along the logical link. |
| `cv-mp` | CV-MP, using elapsed link travel time normalized by free-flow time. Default. |

Select fixed or variable decision intervals independently of the pressure method.
A decision need not switch the green phase. `--interval` is not a cycle length.

### Simulation and timing options

| Option | Description | Default |
|---|---|---|
| `--backend <TYPE>` | `traci` or `libsumo` | `traci` |
| `--binary <FILE>` | SUMO executable | `sumo` |
| `--seed <INT>` | Simulation seed | 0 |
| `--gui` | Use SUMO-GUI (TraCI only) | off |
| `--tls <ID>` | Select traffic light; repeat for multiple IDs | all |
| `--end-time <TIME>` | Absolute simulation end limit (s) | unset |
| `--control-start <TIME>` | Requested MP start relative to initialization (s) | 0 |
| `--control-end <TIME>` | Requested MP end relative to initialization (s) | unset |
| `--timescale <TYPE>` | `fixed` or `variable` (VT-MP) | `fixed` |
| `--interval <FLOAT>` | Fixed decision interval (s) | 15 |
| `--min-interval <FLOAT>` | Minimum planned VT interval (s) | 5 |
| `--max-interval <FLOAT>` | Maximum planned VT interval (s) | 60 |
| `--interval-grid <FLOAT>` | VT interval resolution (s), aligned with simulation step | 1 |
| `--kappa <FLOAT>` | VT scaling factor, (1, 2] | 1.6 |
| `--rho-max <FLOAT>` | Load cap used for VT calculation | 0.9 |
| `--yellow <FLOAT>` | Yellow time (s) | 3 |
| `--all-red <FLOAT>` | All-red time (s) | 1 |
| `--switching-loss <FLOAT>` | Equivalent service loss (s), not physical clearance | max(0, yellow + all-red - 0.5) |
| `--min-green-time <FLOAT>` | Minimum continuous green (s) | 1 |
| `--max-green-time <FLOAT>` | Maximum continuous green (s) | unset |

The default maximum-green policy checks at normal decision times; use
`--constraint-policy strict-green` for a decision at the deadline. The default
clearance values are simulation settings, not site-specific safety certification.

### Control during a specified time period

```sh
sumo-mp scenario.sumocfg --control-start 900 --control-end 4500
```

With both default bounds, MP controls the whole simulation starting at
initialization. For an explicit window, native signal control remains
active during warmup while observations accumulate. Each selected TLS takes
control in an approved green, preserves its scheduled remaining green and then
makes its first MP decision. At the requested end, no new MP decision is made;
the current frame completes before control returns to a matching native green.
Actual handover times can differ between TLSs. Leave enough simulation time
for release. The native program is restored, not its original absolute offset.

### Observation and vehicle weights

| Option | Description | Default |
|---|---|---|
| `--observation <TYPE>` | `all` or `subset` | inferred from vehicle types |
| `--vehicle-type <ID>` | Observed vehicle type ID; repeat | unset |
| `--vehicle-class <CLASS>` | Restrict modeled vehicle classes; repeat | all vehicular classes |
| `--flow-window <TIME>` | Arrival rate window (s) | 300 |
| `--turning-window <TIME>` | Turning probability window (s) | 300 |
| `--sample-penetration <FLOAT>` | Known representative sample fraction (0, 1] | unset |
| `--vehicle-weighting <TYPE>` | `none` or `passengers` | `none` |
| `--vehicle-weight-scope <TYPE>` | `both` or `upstream` | `both` |

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --observation subset --vehicle-type CV
sumo-mp scenario.sumocfg --vehicle-weighting passengers --vehicle-weight-scope upstream
```

Vehicle type IDs are defined by the SUMO demand, not by SUMO-MP. Subset VT-MP
uses sample arrivals only unless a representative penetration or a user-supplied
arrival estimator is provided. Passenger weighting uses positive reported
onboard person counts, otherwise type/class fallback weights (passenger 1,
bus 15, tram 30 by default). These weights affect pressure, not physical rates
or storage. Scheduled transit stops are accounted for by default.

### Effective pressure observation length

By default, the original full logical links are used. Optionally limit the
pressure observation distance in metres with any of the following options:

| Option | Description | Default |
|---|---|---|
| `--observation-length <FLOAT>` | Common upper limit on both sides | unset (full link) |
| `--upstream-observation-length <FLOAT>` | Distance from the logical-link end; overrides the common limit | unset |
| `--downstream-observation-length <FLOAT>` | Distance from the logical-link start; overrides the common limit | unset |

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --observation-length 200
sumo-mp scenario.sumocfg --pressure pw --upstream-observation-length 200 --downstream-observation-length 100
```

The corresponding Python/JSON controller keys are `observation_length`,
`upstream_observation_length`, and `downstream_observation_length`. Use positive
finite distances or `None` (JSON `null`). Requires automatic or compiled logical
topology, not explicit `edge` mode. Distances are capped by the original link
length; the network and movement IDs are never modified. The same link has
independent upstream (suffix) and downstream (prefix) views, which may overlap.
Distances follow the logical reference-edge coordinates, including the existing
convention for internal connectors and side ports, not Euclidean distance.

Q/Halt-Q count vehicles within each view; length-weighted Q/Halt-Q divide by its
actual length. PW-MP uses positions relative to its virtual boundaries. CV-MP
uses elapsed time since the first observed entry into that view (at simulation
step resolution) and piecewise free-flow time from the included edge segments.
Vehicles first seen inside a region start their visit at that observation.
Whole-link free-flow calibration overrides are allocated in proportion to
nominal segment free-flow time. Arrival/turning estimates, VT-MP load, physical
storage, signal service and transit eligibility retain the full-link semantics.
Finite observation pressure may not inherit full-state stability guarantees.

Aggregate extension providers can read the optional `upstream_vehicles`,
`downstream_vehicles`, `upstream_link_lengths`, and `downstream_link_lengths`
fields of `ObservationContext` when actual truncation is active; otherwise these
are `None`. The original `vehicles` and `link_lengths` remain full-link inputs.
Custom aggregate estimators replace their side and are responsible for honoring
the desired view. Per-vehicle pressure/priority weight hooks receive the
corresponding projected state. Inspect `controller.diagnostics['observation_regions']`
for the actual shortened ranges and nominal free-flow times.

### Network and service options

| Option | Description | Default |
|---|---|---|
| `--topology <TYPE>` | `auto` logical links or `edge` physical edges | `auto` |
| `--min-logical-link-length <FLOAT>` | Extend short signal-adjacent logical links (m); 0 disables | 25 |
| `--short-signal-lane-warning-length <FLOAT>` | Warn about shorter physical signal approach lanes (m); 0 disables | 5 |
| `--service-model <TYPE>` | `auto`, `nominal`, `head-adjusted`, `effective` | `auto` |
| `--service-weighting <TYPE>` | `total` or `lane-average` | `total` |
| `--saturation-flow <FLOAT>` | Nominal lane saturation flow (veh/h) | 1800 |
| `--no-storage-correction` | Disable separate VT receiving-space interval constraint | off |
| `--no-receiving-correction` | Disable receiving-space correction in effective phase scoring | off |
| `--no-discharge-feedback` | Disable observed discharge feedback in effective phase scoring | off |

`auto` selects nominal service for Q/Halt-Q, and effective service for PW/CV-MP
when lane calibration is available. Effective service uses queue head, observed
discharge and downstream receiving space. The separate VT interval constraint
uses nominal service and does not change the pressure definition. See
[service-model details](service-model.md). Inspect the network without SUMO:

```sh
sumo-mp-topology scenario.sumocfg --output topology.json
```

Short-link extension uses legal connected, unambiguous through-road chains. It
never crosses protected signals or forces an ambiguous merge. A warning about
a very short physical lane does not repair the SUMO input network.

## Python API and configuration

```python
from sumo_mp import MPController

controller = MPController('scenario.sumocfg', pressure='cv-mp',
                          timescale='fixed', decision_interval=15)
controller.run(control_start=900, control_end=4500)
```

To integrate with your existing TraCI connection, call `initialize(traci)` once,
then `update()` before each `traci.simulationStep()`, and `close()` before
closing TraCI. Do not have two controllers write to the same TLS. Use an
explicit control window at initialization to schedule handovers. See
[examples](../../examples/README.md). For a portable data-only configuration,
use `sumo-mp --config experiment.json`. The JSON uses Python parameter names;
relative paths are resolved relative to the JSON file.

## Output

| Option | Output |
|---|---|
| `--log decisions.csv` | Decision records (time, TLS, phase, interval, load, etc.) |
| `--topology-report topology.json` | Physical-to-logical mapping, extensions and warnings |
| `--capacity-report <PATH>` | Lane/movement service reports |
| `--profile profile.json` | Timing and operation counts |
| `--diagnostics-dir <DIR> --diagnostic signals` | Signal events (`signals.jsonl.gz`) |
| `--diagnostic control_window` | Handover events; requires diagnostics directory |

Repeat `--diagnostic` for selected groups. `sumo-mp --help` lists all groups.
Use new output locations for separate experiments. Standard SUMO outputs can be
configured in the original `.sumocfg` or through the Python `sumo_args` option.

## Performance

Run headless for experiments. `--reader auto` selects batched subscriptions when
SUMO-MP owns a TraCI connection, otherwise direct getters; explicitly select
`--reader subscription` only when the connection's subscription data is owned
by SUMO-MP. For Python runs without stored decisions set `retain_records=False`.
Enable detailed diagnostics only when needed. libsumo can avoid TraCI socket
round trips, but verify behavioral equivalence and benchmark it separately.

## Limitations

- Near-side channelized topology is recognized for both traffic sides and has
  static regression coverage. Left-hand closed-loop behavior and special signal
  structures still need dedicated validation. NEMA is unsupported for soft handovers.
- Native program switching during a scheduled window or concurrent external
  control is not supported. An original program change can defer acquisition.
- In subset mode, unknown queue heads or receiving space rely on explicit
  fallbacks; observed samples are not complete traffic counts.
- Controller clearance settings and estimated receiving space do not certify
  real-world signal safety or prevent every spillback. Validate the original
  network, signal plans and calibration before interpreting results.

## References

- [SUMO traffic lights](https://sumo.dlr.de/docs/Simulation/Traffic_Lights.html)
- [TraCI](https://sumo.dlr.de/docs/TraCI.html)
- [CV-MP paper](https://doi.org/10.1016/j.trb.2025.103387)
- [VT-MP preprint](https://arxiv.org/abs/2610.32280)
