# SUMO-MP

## Overview

SUMO-MP implements Max-Pressure traffic signal control for microscopic SUMO
simulations. It reads a SUMO network and observed vehicles, constructs logical
links and movements, and controls the selected traffic lights through TraCI or
libsumo. Existing route files, vehicle dynamics and network XML are not changed.

## Installation

Use Python 3.10 or later and [install Eclipse SUMO separately](https://sumo.dlr.de/docs/Installing/index.html). SUMO-MP does not install the SUMO executable. Use a TraCI or libsumo interface compatible with your SUMO version.

**Install from PyPI (recommended):**

```sh
python -m pip install "sumo-mp[traci,vt]"
sumo-mp --version
```

Optional dependencies:

| Extra | Purpose |
|---|---|
| `traci` | TraCI client for an existing SUMO installation |
| `libsumo` | In-process SUMO interface (`--backend libsumo`) |
| `vt` | SciPy, required for variable decision intervals (VT-MP) |
| `dev` | Development and packaging tools |

Use `python -m pip install sumo-mp` if the required interfaces and dependencies are already available. For the libsumo backend, use `python -m pip install "sumo-mp[libsumo,vt]"`.

**Upgrade or reproduce a specific version:**

```sh
python -m pip install --upgrade "sumo-mp[traci,vt]"
python -m pip install "sumo-mp[traci,vt]==1.0.8"
```

For reproducible experiments, record the SUMO, Python and interface versions as well as the SUMO-MP version.

**Alternative installation methods:**

Download the corresponding wheel from [GitHub Releases](https://github.com/TANCP1995/SUMO-MP/releases), or install from a checked-out source directory:

```sh
python -m pip install "sumo_mp-1.0.8-py3-none-any.whl[traci,vt]"
python -m pip install ".[traci,vt]"
```

The second command is for the source directory only. Use `--no-deps` only when all required dependencies are already installed. No experimental road networks or demand files are bundled with the package.

The closed-loop validation environment used SUMO/TraCI 1.26.0 and Python 3.12.7. See [validation](../../validation/README.md) for test coverage.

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

If the SUMO binary is neither on PATH nor in `$SUMO_HOME/bin`, use
`--binary <FILE>`. On Windows, for example:

```powershell
sumo-mp scenario.sumocfg --binary "C:\Program Files (x86)\Eclipse\Sumo\bin\sumo.exe"
```

Arguments after a standalone `--` are passed to SUMO unchanged, for example
standard SUMO outputs:

```sh
sumo-mp scenario.sumocfg --pressure cv-mp -- --tripinfo-output trips.xml --statistic-output stats.xml
```

### Run summary and errors

Before SUMO starts, `sumo-mp` checks the configuration file, the SUMO
executable, a display for `--gui`, and the optional Python packages that the
selected options need (`traci`, `libsumo`, SciPy for VT-MP). Setup and
configuration errors are reported in one line with a hint; `--traceback` shows
the full Python traceback. Exit status is 0 on success, 2 for setup or
configuration errors and 1 when SUMO or the controller fails during the run.

After a run, one line reports the controlled traffic lights, decisions, phase
changes, simulated time span and wall time. A warning follows when no decision
was made, for example when the demand ends before `--control-start`. Use
`--quiet` to suppress the summary.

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
| `--backend <TYPE>` | `traci`, `libtraci` or `libsumo` (see [Performance](#performance)) | `traci` |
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
| `--clearance-mode <TYPE>` | Fixed durations or native departing-phase durations (`fixed`/`inherit`) | `fixed` |
| `--clearance-scope <TYPE>` | Preserve overlapping green permissions (`departing`) or use legacy intersection-wide clearance (`intersection`) | `departing` |
| `--yellow <FLOAT>` | Yellow time (s), fixed mode only | 3 |
| `--all-red <FLOAT>` | All-red time (s), fixed mode only | 1 |
| `--switching-loss <FLOAT>` | Equivalent service loss (s), not physical clearance | max(0, yellow + all-red - 0.5) |
| `--min-green-time <FLOAT>` | Minimum continuous green (s) | 1 |
| `--max-green-time <FLOAT>` | Maximum continuous green (s) | unset |

The default maximum-green policy checks at normal decision times; use
`--constraint-policy strict-green` for a decision at the deadline. The default
clearance values are simulation settings, not site-specific safety certification.

### Inherited clearance durations

```sh
sumo-mp scenario.sumocfg --clearance-mode inherit --pressure cv-mp
sumo-mp scenario.sumocfg --clearance-mode inherit --timescale variable
```

Python: `MPController(clearance_mode="inherit")`. In JSON, set
`"clearance_mode": "inherit"` in `controller`. The default `fixed` mode
retains the configured yellow and red-clearance durations. The clearance
scope is independent of the duration source.

The controller reads the active native program at initialization, follows
explicit `next` indices or the cyclic order, and maps each compiled green
state to the nominal duration of its subsequent yellow and full-red stages.
Consecutive stages of the same kind are summed. No separate full-red stage
means zero all-red time. The durations belong to the **departing** green
phase and apply regardless of the next phase selected by MP. Holding a phase
has no clearance. New yellow indications are generated from the actual old
and selected green states using the selected clearance scope; native yellow
state strings are not replayed. Identical green states and branching paths
must agree in their durations. Unsupported stages, missing yellow for a
multi-phase program that requires clearance, off-step durations and ambiguous paths raise an error
before control is applied; use `fixed` if inheritance is unsuitable.

The default equivalent service loss for a departure is
`max(0, yellow + all_red - 0.5)`. Explicit `switching_loss` overrides this
loss, not physical durations; `selection_loss` independently overrides the
scoring discount. VT-MP uses the mean loss of completed MP phase switches
within `flow_window` (300 s by default), weighted by switch counts; with no
records it uses the arithmetic mean across compiled phases. Native switches,
phase holds and unfinished clearances do not enter this history. Completed
direct transitions contribute zero loss. Scoring and
storage use the current departing phase's loss, not the VT average. The VT
planned interval lower bound is increased if needed to fit the departure
clearance plus the existing green floor on the interval grid. Fixed intervals
or VT maximum bounds that cannot accommodate a departure are rejected.

Inspect `controller.diagnostics['inherited_clearances']` for compiled durations
and losses. In inherited mode, decision logs also report physical yellow and
all-red for the selected action, departure loss, switch-history count and the
VT lower bound. `switching_loss` reports the VT timing loss in variable mode
and the departure loss in fixed-timescale mode.

Inheritance uses nominal durations, not actuated clearance dynamics or a
transition-specific safety matrix. Native durations may only be suitable for
the original successor; arbitrary MP transitions require independent safety
validation. The original VT stability result does not automatically extend
to this rolling-average approximation.

### Clearance scope and overlapping phases

The default `clearance_scope="departing"` retains service indications on
signal indices that are green in both the current and target phase. During
both yellow and red clearance, keep their original `G`/`g` priority; update
priority only when the target phase begins. An unchanged `s` (stop-and-proceed)
is retained. Only withdrawn `G`/`g` indications become yellow, then red; newly
opened indications remain red until clearance ends. For example, with
3 s yellow and 2 s red clearance, `GGr -> rGG` executes `yGr` for 3 s,
`rGr` for 2 s, and then `rGG`. If no service permission is withdrawn,
the approved target may be applied directly with zero clearance. Changed
`s` indications follow conservative clearance handling.

Use `--clearance-scope intersection` (Python/JSON: `clearance_scope` set to
`"intersection"`) to restore the previous policy, including whole-intersection
red clearance and interruption of `G`/`g` priority changes. With
`clearance_mode="fixed"` this restores v1.0.3 signal behavior. Both scope
options are available with fixed or inherited times.

For scoring, continuously available target service is not discounted when
its full nominal rate is supported by the old indications; a priority or
lane-set change that increases the target rate retains a conservative
movement-level discount. Storage estimates do not subtract a full service
loss from a movement that retains any service. VT-MP in inherited mode
counts actual direct transitions as zero loss; its initial mean is based
on the nominal departure durations. Fixed-mode VT timing retains the
configured equivalent switching loss. Decision records in departing mode
include `direct_transition`, physical `clearance_yellow`,
`clearance_all_red` (red-clearance duration), and `actual_switching_loss`.

The local policy assumes the compiled green states are admissible and that
common permissions can remain active during clearance. Inherit reads nominal
durations from supported native programs; it does not reconstruct per-link
intergreen matrices, native local-red stages with ambiguous green-state
semantics, or NEMA ring/barrier logic. Use `intersection` where a genuine
intersection-wide all-red is required. Validate arbitrary transitions and
clearance requirements for the actual network; neither policy certifies
real-world signal safety.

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
| `--turning-model {link,movement}` | Turning probability structure | link |
| `--turning-mode {historical,instantaneous,discharge}` | Turning estimator | historical |
| `--sample-penetration <FLOAT>` | Known representative sample fraction (0, 1] | unset |
| `--vehicle-weighting <TYPE>` | `none` or `passengers` | `none` |
| `--vehicle-weight-scope <TYPE>` | `both`, `upstream`, or `upstream-mean` | `both` |

```sh
sumo-mp scenario.sumocfg --pressure cv-mp --observation subset --vehicle-type CV
sumo-mp scenario.sumocfg --vehicle-weighting passengers --vehicle-weight-scope upstream
```

Vehicle type IDs are defined by the SUMO demand, not by SUMO-MP. Subset VT-MP
uses sample arrivals only unless a representative penetration or a user-supplied
arrival estimator is provided. Passenger weighting normally uses positive reported onboard person counts,
otherwise exact type/class fallback weights (passenger 1, bus 15, tram 30 by
default; unknown class 1). Fixed type/class overrides take precedence over
measured occupancy and all other values. Otherwise measured occupancy precedes
fallback, and an optional minimum is applied. Within each tier exact type
entries take precedence over class entries. `zero_person_count_is_known=True`
(or `--zero-person-count-is-known`) treats zero as a measured value.

| Additional CLI option | Meaning |
|---|---|
| `--vehicle-fixed-class-weights`, `--vehicle-fixed-type-weights` | Exact fixed weights, JSON mappings |
| `--vehicle-minimum-class-weights`, `--vehicle-minimum-type-weights` | Floors for non-fixed weights, JSON mappings |
| `--vehicle-unknown-weight` | Fallback if no type/class entry exists (default 1) |

`both` weights vehicles individually on both sides; `upstream` weights only
upstream vehicles individually. `upstream-mean` uses the arithmetic mean of
eligible observed upstream vehicle weights for both states of each target
movement. Empty eligible samples give zero effective upstream and receiving
states. Shared raw downstream states are not modified; approach aliases pool
samples before averaging. A Python `vehicle_weight` callback can supply
individual weights, but the new fixed/minimum/unknown options require the
built-in passenger model. `upstream-mean` supports custom per-vehicle state
functions, not aggregate state estimators or custom pressure models.

### Transit eligibility and priority configurations

Scheduled platform stops retain the original stop-aware behavior by default.
Enable the new upstream policy with `--transit-eligibility after-stop` (or
`transit_eligibility="after-stop"`). It uses the original stop eligibility and
by default also requires the next TLS and movement to match, with distance
no greater than lane speed × lookahead × distance factor. Missing/mismatched
TLS cannot satisfy an enabled distance gate. No travel-time clock is reset
at a stop; physical stock, service, arrival rates and storage are unchanged.
Downstream retains the original stop gate. The new policy is opt-in, so
existing configurations do not acquire a new distance restriction.

| Option | Meaning / default inside the new policy |
|---|---|
| `--transit-distance-mode` | `decision-horizon` (default), `fixed`, `none` |
| `--transit-max-distance` | Fixed threshold in metres; alone selects fixed mode |
| `--transit-distance-factor` | Positive multiplier (default 1) |
| `--transit-lookahead-seconds` | Nominal decision interval by default, including VT |
| `--transit-departure-lead-time` | Optional near-departure eligibility (default 0 s) |
| `--no-transit-stop-aware` | Disable the original platform-stop gate |

Positive departure lead time is an estimate based on remaining dwell/until
and the last relevant stop; it is not a departure guarantee. Python users can
supply a callable `transit_eligibility(ctx)` returning final upstream beta (0/1)
from immutable `TransitContext`.

Example configurations (all with the same controller):

| Configuration | `pressure` | `length_weighted` | `vehicle_weight_scope` | Transit options |
|---|---|---|---|---|
| OCC-style | `q` | `True` | `upstream-mean` | `transit_stop_aware=False` |
| eOCC-style | `q` | `True` | `upstream-mean` | `transit_stop_aware=True`, `transit_eligibility="after-stop"` |
| Transit-MP | `cv-mp` | `False` | `upstream` | `transit_stop_aware=True`, `transit_eligibility="after-stop"` |

Set `vehicle_weighting="passengers"` in each case. Use the existing length
normalization and nonnegative pressure; the examples do not reproduce every
choice of the original OCC/eOCC formulations. For partial observation, set
`observation="subset"` and the scenario's exact `vehicle_types`. No mTransit-MP
fallback or dedicated low-penetration state correction is implemented.

See [vehicle weighting](../passenger_weights_phase2.md),
[transit eligibility](../transit_eligibility_phase1.md) and
[examples](../../examples/README.md).

### Turning probabilities

The default `turning_model="link", turning_mode="historical"` preserves
v1.0.4 behavior. The five supported combinations are listed below.

| Model | Mode | Interpretation |
|---|---|---|
| `link` | `historical` (default) | Rolling link-level distribution |
| `link` | `instantaneous` | Current observed link-level distribution |
| `movement` | `historical` | Rolling conditional onward distribution |
| `movement` | `instantaneous` | Current observed conditional onward distribution |
| `movement` | `discharge` | Candidate-phase conditional distribution from screened discharge intentions |

Use `turning_model="movement"` for conditional onward
probabilities from `(a,b)` to `(b,c)`. `historical` uses one mutable entry
record per full logical-link visit (not repeated occupancy observations),
including a known terminal target `(b,None)`; rerouting updates a live event
without changing its timestamp. `instantaneous` uses current vehicle counts,
not the selected pressure weights. Empty instantaneous rows fall back to
historical rows; empty conditional historical rows fall back to the receiving
link's historical distribution and its existing uniform topology fallback.

```sh
sumo-mp scenario.sumocfg --turning-model movement --turning-mode historical
sumo-mp scenario.sumocfg --turning-model link --turning-mode instantaneous
sumo-mp scenario.sumocfg --turning-model movement --turning-mode discharge
```

`discharge` is supported only with `turning_model="movement"`. It evaluates
candidate-specific observed vehicle intentions using physical incoming lane
positions, calibrated lane service shares, effective green and a FIFO/jam-rank
screen. Moving probes must be able to reach the stop line within the candidate
frame at their observed speed. The screen uses `jam_density` in veh/m/lane;
unknown vehicles are not ranked by CV order alone. Physical lane budgets are
not duplicated for shared lanes or alternative target connections. Candidate
horizons respect strict-green and VT storage interval reductions. In subset
observation, unobserved potential discharge mass is allocated with the
historical conditional row. In all observation, unused capacity is not treated
as extra observed vehicles. No extra penetration or mixing parameter is needed
for this turning estimate. With no valid intent, use the historical row.

This mode is a capacity-based **intention screen**, not an exact discharge
forecast: it uses the currently observed vehicles on physical controlled
incoming lanes; future arrivals, lane changes, complex queue gaps and vehicles
still on earlier merged edges are not predicted individually. Potential MP
service scoring, load estimation, and storage correction retain their original
semantics. The new mode changes the turning row only. Its state/action-dependent
pressure is not claimed to inherit the classic fixed-routing stability proof.
For discharge, use separate movements and lane-calibrated services (not
`approach_aggregate`, aggregate `service_rates`, or custom pressure/service
providers). Explicit `turn_ratios` / `turning_estimator` remain available in the
legacy default configuration; they cannot be combined with the new modes.
`PressureContext.movement_turns` and `movement_receiving_state` expose conditional
rows for phase-independent custom pressure providers. The `turns` diagnostic
contains movement rows and, for discharge, phase-specific rows, lane allocations,
known/unknown mass and screened probes. `pressure` contains candidate weights.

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
closing TraCI. `summary()` returns the number of controlled traffic lights,
decisions and phase changes and the simulated time span. Do not have two
controllers write to the same TLS. Use an
explicit control window at initialization to schedule handovers. See
[examples](../../examples/README.md). For a portable data-only configuration,
use `sumo-mp --config experiment.json`. The JSON uses Python parameter names;
relative paths are resolved relative to the JSON file. The
[Python API reference](api.md) lists every constructor parameter with its
default and CLI option, the methods, and the extension contracts.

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
configured in the original `.sumocfg`, after `--` on the command line, or through
the Python `sumo_args` option.

## Performance

For subset observation, the subscription reader requests only TypeID for unobserved vehicles and the required traffic-state fields for observed vehicles. Type labels are refreshed from the current subscription batch; missing labels use direct queries. Type changes must occur before `simulationStep()`, not between the step and observation.

Run headless for experiments. `--reader auto` selects batched subscriptions when
SUMO-MP owns a TraCI connection, otherwise direct getters; explicitly select
`--reader subscription` only when the connection's subscription data is owned
by SUMO-MP.

Direct getters cost one TraCI round trip per vehicle and variable. On a 3 × 3
grid with about 5,300 vehicles, a one-hour CV-MP run took 480 s with direct
getters, 67 s with subscriptions and 27 s with libsumo (plain SUMO: 5 s). When
you call `initialize(traci)` and `update()` from your own loop, pass
`reader_mode='subscription'` if your code does not subscribe to vehicle
variables on the same connection (a new subscription for a vehicle replaces
the previous one) and does not change vehicles between `simulationStep()` and
`update()`. For Python runs without stored decisions set `retain_records=False`.
Enable detailed diagnostics only when needed.

The backend matters most for run time. Measured on generated scenarios
(1,800 simulated seconds, seed 1, median of two runs on a shared 8-core Linux
machine; SUMO 1.28):

| Scenario | `traci` | `libtraci` | `libsumo` |
|---|---:|---:|---:|
| 3 × 3 grid, CV-MP | 20.4 s | 13.3 s | 5.4 s |
| Corridor with buses, passenger weights, VT-MP | 20.3 s | 13.4 s | 6.4 s |
| 3 × 3 grid, subset observation, VT-MP | 26.6 s | 20.7 s | 14.2 s |

`libtraci` is SUMO's C++ TraCI client from `$SUMO_HOME/tools`. It starts SUMO as a
separate process like `traci`, so `--gui` works, and produced byte-identical
decisions to `traci` in these tests. `libsumo` runs SUMO inside the Python
process (no GUI). Its Python package bundles its own SUMO build, so check that its
version matches the SUMO version your results should refer to.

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
