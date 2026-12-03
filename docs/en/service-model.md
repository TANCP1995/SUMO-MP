# Service model details

## Service model

| Pressure | `service_model='auto'` | Optional modes |
|---|---|---|
| `q` (Q/WQ), `q-halt` | `nominal` | `effective`, `head-adjusted` |
| `pw`, `cv-mp` (alias `cv`) | `effective` | `nominal`, `head-adjusted` |

`nominal` uses the calibrated physical phase-service matrix (including
static class-permission-aware handling) without head, feedback or receiving
correction. `head-adjusted` applies queue-head correction only.
`effective` combines head correction, discharge feedback and receiving space.
The `head_observation` option controls the head component only; it is
ignored under nominal. Use `service_model='head-adjusted'` for
head-adjusted Q-MP. Movement-only `service_rates` cannot be uniquely
mapped to lanes: auto falls back to nominal with a warning; explicit effective
rejects these overrides. Use lane calibration for effective service.

```python
from sumo_mp import MPController
MPController('scenario.sumocfg', pressure='q')                         # nominal
MPController('scenario.sumocfg', pressure='q', service_model='effective')
MPController('scenario.sumocfg', pressure='pw')                        # effective
MPController('scenario.sumocfg', pressure='cv-mp', discharge_feedback=False)
MPController('scenario.sumocfg', pressure='cv-mp', receiving_correction=False)
MPController('scenario.sumocfg', pressure='cv-mp', service_model='head-adjusted')
MPController('scenario.sumocfg', pressure='cv-mp', observation='subset',
             vehicle_types=['CV','CAV'], sample_penetration=0.3)
```

CLI options: `--service-model {auto,nominal,head-adjusted,effective}`,
`--no-discharge-feedback`, `--no-receiving-correction`,
`--feedback-recovery-intervals 2`, `--feedback-min-green 3`,
`--feedback-min-waiting-cv 2`. All rates internally veh/s; lane saturation
calibration input remains veh/h.

### 1. Upstream service and measured discharge

Queue-head matching uses vehicle routes and lane permissions. Full observation identifies
the actual front vehicle; subset mode uses only a credible stopped CV within
`head_distance` (default 3 m). Unknown head retains calibrated nominal shares.
Collect unique observed stop-line crossings via SUMO controlled-lane connection
and its internal via lane; exact direct lane transitions are also counted.
Ambiguous crossings invalidate a feedback sample rather than imply zero flow.
Actual deployed G/g/s time is accumulated on each local connection before
updating the signal state. Red and yellow time are excluded; red-only periods
never create zero-rate observations. This measures green-period throughput, not
an intrinsic saturation-flow calibration.

A full-observation feedback sample requires >=1 stopped vehicle on the relevant
connection both at the start and end of the local decision window and >=3 s of
green. This guards against lowering service merely because the queue cleared.
Update `r=min(c,n/g)` using actual counts and green time. Subset observations
require two consecutive valid local green windows and >=2 stopped sampled
vehicles at both endpoints. With known representative penetration p use
`min(c,sum(n_cv)/(p*sum(g)))`; without known p, only two zero-passage samples
trigger zero feedback.
The two-window guard is a heuristic, not a statistical guarantee.
Feedback is used immediately (age 0), then recovers halfway at age 1 and fully
at age 2 unless refreshed by new evidence. Age is counted in local decisions,
not global simulation time. This supports asynchronous VT. Green duration and
counts are based on observed permissions; departures during yellow are excluded.

### 2. Direct receiving lane

The physical receiving lane is the actual `toLane` of a controlled connection,
not the entire downstream logical link or the vehicle's future turn lane.
For each target lane of length L, with last stopped observed vehicle front at x,
jam density j (default 0.15 veh/m) and usable fraction f (default 0.9),

```
tail = max(0, min(L,x)-1/j)
K = max(0, j*(f*L-(L-tail)))
```

If no stopped sample exists use tail=L; in partial observation this is an
optimistic fallback, not proof of empty storage. No p scaling of observed
tail position. The direct-connection VT storage constraint uses the same estimator. `storage_factor` and `jam_density` affect both modes. Static queued
storage neglects future dissipation, moving vehicles and lane changes; it may
under- or over-estimate actual receiving opportunity. Shared receiving space
is counted once. When one lane has multiple legal destinations, the estimator queries the
observed vehicle's TraCI `getNextLinks()` only to identify a matching immediate
target. For destinations that remain indistinguishable, scoring splits
one lane budget across legal target lanes (an approximation, not precise
vehicle-level destination prediction); VT checks each possible target
conservatively. The standard exclusive lane-to-lane case is exact in topology.

### 3. Scoring and VT

For each candidate, cap the head-compatible contribution by recent feedback.
For each target lane sum predicted vehicle inflows over its effective green
and proportionally scale competing contributions if the sum exceeds K. Aggregate
connection rates to logical movement score rates. Use effective green T minus
selection loss on interrupted movements; `select_phase` applies the
switching discount once (the corrected rates are per effective-green second).
For effective mode only, if all candidate scores are zero, prefer a
positive-service eligible phase before cyclic escape; if all service estimates
are zero, retain the cyclic fallback. The correction affects phase scoring rates, not pressure definitions, nominal saturation calibration, the load LP, arrival estimation or pressure-state aggregation.

VT `storage_mode='auto'` selects `connection` for lane-calibrated topologies.
Use `storage_mode='movement'` for logical-route-intent allocation
or `storage_mode='link'` for the aggregate link model; movement-only service
matrices/aggregate overrides use their supported aggregate modes. Connection
storage computes candidate interval bounds with NOMINAL rates (and full-
observation stock caps), not already receiving-capped rates.
Same physical receiving lane uses one budget. Multiple possible targets are
checked conservatively; partial observations do not impose an inferred stock
cap. Clearance, interval-grid, minimum-interval and feasible-phase constraints also apply. If no candidate meets the shortest legal interval, the
cyclic escape is retained and diagnostics explicitly mark storage infeasibility.
For VT-PW/CV, scoring uses the planned interval and the subsequent VT filter
may shorten it; no implicit fixed-point re-optimization.


See the [user guide](README.md) for options and the [verification summary](../../validation/README.md) for test status.
