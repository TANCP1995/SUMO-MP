# Implicit invariants: proofs and counterexamples

This directory records conditions the SUMO-MP code relies on without stating
or checking them. Each one is either proved on a model of the code or
falsified by a concrete counterexample. Nothing in `sumo_mp/` was changed.

```sh
pip install z3-solver hypothesis
python validation/invariants/run_all.py           # z3 models and exhaustive checks
python -m unittest discover -s tests -p "test_invariants*.py"
```

`run_all.py` and each script exit with status 0 only if every check gives its
expected result. A check is expected to give either PROVED or the documented
COUNTEREXAMPLE, so the run also fails if a documented counterexample stops
reproducing. The Hypothesis tests run the real float functions; the
counterexample tests are marked `@unittest.expectedFailure`.

## What the methods mean

- **proved (model)**: z3 shows that the property holds for all inputs that meet the
  precondition, on a hand-written model of the code. The models treat floats as
  exact reals or rationals, so binary rounding is not modelled. They model the
  code's explicit tolerances (`1e-10` in grid rounding, `1e-8` and `1e-7` in
  comparisons) exactly. In `timing_z3.py` the step and grid take every value in
  `CASES`, (step, grid) ∈ {(1,1), (1,2), (½,1), (1/10,1), (1,5), (1/5,3/5)}, and
  all other values are symbolic. Where a model uses a fixed number of terms (3
  turning targets, 3 candidates, 2 movements), the argument does not depend on
  that number. Every model has a matching Hypothesis test that runs the real
  function on the same property.
- **exhaustive**: every case in the stated finite domain is enumerated.
- **property**: Hypothesis checks the real function on generated cases.
  The checks are deterministic (`derandomize=True`): 40–150 cases per test in the
  suite. During development each test also ran 2,000–5,000 random cases without
  failure, except for the counterexamples listed below.
- **counterexample**: concrete inputs that violate the property.

## Results

### Counterexamples

| ID | Invariant | Code | Counterexample and impact |
|---|---|---|---|
| **VT-8 / SP-4 / LV-1** | A queued movement is eventually selected by pressure, so the switching discount `1 - loss/interval` must be > 0 | `core.py` `select_phase` (`discount`); `timing.py` `effective_loss`; `controller.py` `switching_loss`, `selection_loss` | **Substantive (liveness).** `effective_loss` accepts any finite override ≥ 0, and nothing checks it against the interval. With `MPController(decision_interval=15, switching_loss=15)` (or `selection_loss=16`), one vehicle waits on phase 1 while phase 0 has no demand, and phase 1 is never selected in 300 s. With the default loss the switch happens at t = 0 (`test_LV0`). Why: every candidate that would need a switch scores 0 (SP-4), and the tie rule keeps the current phase (SP-6). The zero-pressure red-time fallback does not apply because pressure is positive. In VT mode the same happens when `loss ≥ max_interval`. Only `max_red_time` or `max_green_time` breaks the lock. With the default loss, VT-7 proves discount > 0. Suggested precondition: `selection/switching loss < shortest admissible interval`. |
| **SI-4** | `storage_interval`: `constrained == False` means `interval == planned` | `timing.py` `storage_interval`; same formula in `permissions.py` `permission_storage_interval` | **Minor (diagnostic flag).** `storage_interval(Phase('G',{('a','b'):1.0}), planned=10.0, loss=0.0, capacities={'b':10.0}, occupancy={'b':5e-9}, factor=1.0)` returns `interval=9.0, constrained=False`. The cause is a tolerance mismatch: `constrained` is computed as `limit < planned - 1e-8`, but `_floor_grid` uses a `1e-10*grid` slack. A limit in `[planned - 1e-8, planned - 1e-10*grid)` is reported as unconstrained, yet the interval is floored one whole grid step. The executed interval is still the safe, shorter one; only the decision record `storage_constrained` is wrong. A real occupancy is unlikely to land in a 1e-8 s band. The connection and movement storage modes compute `constrained` from the deficit and do not have this problem. |
| GC-3 | strict-green hold: the next decision is at least one step later | `green.py` `GreenConstraint.interval` | **Unreachable with SUMO clocks.** With `green_since = 0.0625`, `now = 0.1`, `max = step = 0.1`, the result is 0.0375 < step. This needs a `green_since` that is off the step lattice. The only source would be a native age from `getSpentDuration` that is not a step multiple. SUMO reports ages on the step lattice, and GC-2 proves the lattice case. If it did happen, the decision would run one step late, so it is harmless. |
| PGB-2 | `planned_grid_bounds`: `lower >= min` for every accepted minimum | `timing.py` | **Tolerance artefact.** `min = 1.0000000001` passes the `1e-7` step-alignment check and gives `lower = 1`, below the minimum by 1e-10. For exact step multiples the property is proved (PGB-1). Harmless. |
| VT-5 | uncapped VT interval `>= raw` exactly | `timing.py` `variable_interval` | **Tolerance artefact.** `raw = 1.0000000001` gives `interval = 1`. The property holds within `1e-10*grid` (VT-4), so the stability slack is at least `-1e-10*grid` (VT-6). Harmless. |

Two smaller float effects appeared only in property tests and are accepted in the test tolerances:

- `local_load` returns 0 for offered rates around 1e-7 veh/s, because of the HiGHS feasibility tolerance.
- `DischargeFeedback.rate` at `age >= recovery` can be 1 ulp below nominal. `finish()` drops such entries, so the controller still reads nominal exactly.

### Proved, exhaustive and property-verified invariants

| ID | Invariant | Code | Precondition | Method | Result |
|---|---|---|---|---|---|
| EL-1 | default loss `max(0, y+r-0.5)` is finite, ≥ 0 and ≤ y+r | `timing.py:11` | y, r ≥ 0 | z3 + property | proved |
| FIX-1 | `fixed_interval` is on the step lattice, ≥ s − 1e-10·step and < s + step | `timing.py:112` | s > 0 | z3 (6 step cases) + property | proved |
| PGB-1 | `planned_grid_bounds`: min ≤ lower ≤ upper ≤ max, each bound within one grid of its limit, both on the grid | `timing.py:134` | min, max multiples of the step; grid a multiple of the step | z3 + property | proved |
| VT-1 | `variable_interval` lies in [lower, upper] ⊆ [min, max] and on the grid | `timing.py:147` | as PGB-1; raw ≥ 0 | z3 + property | proved |
| VT-2a/2b, VT-3 | `variable_interval` is monotone in ρ and in loss (composition of: ceil_grid monotone, clamp monotone, raw monotone) | `timing.py:147` | 1<κ≤2, 0≤ρ_max<1 | z3 (LIA + NRA) + property | proved |
| VT-4 | uncapped ⇒ interval ≥ raw − 1e-10·grid | `timing.py:147` | raw ≤ upper | z3 + property | proved |
| VT-6 | uncapped ⇒ slack ≥ (κ−1)·loss − 1e-10·grid ≥ −1e-10·grid | `timing.py:162` | ρ ≤ ρ_max | z3 (NRA) + property | proved |
| VT-7 | default loss < every interval admitted at `initialize` (≥ yellow + all-red + green floor), so discount > 0 | `core.py:269`, `controller.py:673,918` | default loss; aligned clearance | z3 | proved |
| CF-1 | `clearance_floor` ≥ min, and its grid-aligned VT lower bound leaves ≥ green floor after the departure clearance | `clearance.py:125` | aligned inputs | z3 + property | proved |
| SI-1 | `storage_interval` is on the grid with legal minimum ≤ interval ≤ planned | `timing.py:174` | planned on the grid, minimum ≤ planned | z3 (2 links) + property (1–3 links) | proved |
| SI-2 | not infeasible ⇒ each receiving link gets at most its space (to 1e-10·grid of discharge time); excess ≈ 0 | `timing.py:174` | as SI-1 | z3 + property | proved |
| SI-3 | constrained and feasible ⇒ the interval is the largest grid multiple not above the limit | `timing.py:174` | as SI-1 | z3 + property | proved |
| GC-1 | strict-green switch: `min(planned, clearance+max)` ≥ clearance + step, so the error "green deadline conflicts with physical clearance" is unreachable for a switch | `green.py:72`, `controller.py:1973` | limits on the step lattice (`validate`) | z3 | proved |
| GC-2 | strict-green hold: result ≥ step and next decision ≤ green_since + max | `green.py:72` | elapsed < max − 1e-8 (`candidates`), lattice times | z3 | proved |
| CW-1 | `remaining_green` ≥ step, on the lattice, ≥ remaining − 1e-8, < remaining + step | `control_window.py:37` | step > 0 | z3 | proved |
| CW-2 | `remaining_on_restore` ≥ step and does not extend the nominal native green by a step or more | `control_window.py:67` | duration > 0 | z3 | proved |
| PR-1 | `downstream_state`: 0 ≤ Σ r·d ≤ (1+1e-8)·max d | `core.py:184` | r ∈ [0,1], Σr ≤ 1+1e-8, d ≥ 0 | z3 + property | proved |
| PR-2 | pressures lie in [0, u] | `core.py:197` | states ≥ 0 | z3 + property | proved |
| PR-3 | PW: each vehicle's upstream and downstream weights sum to 1, so u+d = count | `core.py:111` | none | z3 + property | proved |
| PR-4 | turning sums > 1 + 1e-8 are rejected | `core.py:193` | — | unit test | holds |
| MS-1 | movement states are finite and ≥ 0, and terminal movements are excluded | `core.py:72` | finite vehicle data | property | holds |
| MS-2 | the `state_pair` `(u, u)` shortcut equals computing each side separately | `core.py:130` | scopes `both`/`upstream` | property | holds |
| UM-1 | upstream-mean: max(0, mU − mD) = m·max(0, U − D); the mean scales a pressure and never changes its sign | `weights.py:103` | m ≥ 0 | z3 + property | proved |
| UM-2 | upstream-mean with Q counts: mean·count = Σ individual weights | `weights.py:77` | same eligible sample | z3 + property | proved |
| UM-3 | `movement_mean_weights` returns exactly the sampled movements; each mean lies within the sample's range | `weights.py:77` | — | property | holds |
| SP-1 | discount ∈ [0, 1] | `core.py:269` | loss ≥ 0, interval > 0 | z3 | proved |
| SP-2 | unsigned scores ≥ 0; a phase never scores less as current than as a switch target | `core.py:274` | rates > 0 | z3 + property | proved |
| SP-3 | a phase with no positive pressure scores 0 | `core.py:274` | — | z3 | proved |
| SP-4 | loss ≥ interval ⇒ every non-continuous switch scores 0 (one half of the liveness counterexample) | `core.py:274` | — | z3 | proved |
| SP-5/6/7 | `best_of`: the chosen candidate is within tolerance of the best; the current phase is kept when it is within tolerance; otherwise the lowest index within tolerance | `core.py:278` | — | z3 (3 candidates) + property (1–4) | proved |
| SP-8 | the result does not depend on the order or duplicates of `eligible_phases` | `core.py:263` | — | property | holds |
| SP-9 | scores are equivariant under reordering of the phases | `core.py:274` | — | property | holds |
| SP-10 | the max-red path chooses a phase that serves an oldest feasible urgent movement | `core.py:284` | — | property | holds |
| SP-11 | the zero-pressure path chooses a phase that serves a longest-red movement | `core.py:292` | service rates ≫ tolerance 1e-9 | property | holds |
| CL-1 | intersection clearance opens nothing, keeps only identical G/g/s (none with all-red), and turns every other G/g yellow | `core.py:209` | approved states (rGgs) | exhaustive, per index ⇒ every width | proved |
| CL-2 | departing clearance: a kept indication is unchanged in both stages; a withdrawn G/g goes y then r; nothing opens | `clearance.py:36` | approved states | exhaustive, per index | proved |
| CL-3 | last clearance stage → target never withdraws a G/g without yellow | `controller.py:1255`, `clearance.py`, `core.py` | both scopes, with and without all-red | exhaustive, per index | proved |
| CL-4 | `direct_transition` holds only for a changed state that keeps every G/g/s permission | `clearance.py:26` | width ≤ 3 | exhaustive (4,368) | proved |
| CL-5 | an undiscounted (continuous) movement keeps service at every target index through every clearance stage, and its target rate is not higher | `core.py:222` | width ≤ 3, every index set, both scopes, ± all-red | exhaustive (227,736) | proved |
| SIG-1 | in the executed timeline, a G/g indication is followed only by G/g or y | `controller.py` update/stage machine | mock simulator, step 1 s | property (60 runs; 2,000 in exploration) | holds |
| SIG-2 | a direct transition withdraws no G/g | `controller.py:2080` | as SIG-1 | property | holds |
| SIG-3 | the target green appears exactly yellow + all-red after a switch decision | `controller.py:1495` | as SIG-1 | property | holds |
| SIG-4 | nothing opens during clearance; a kept indication is unchanged and is also green in the target | `controller.py` | as SIG-1 | property | holds |
| SIG-5 | every withdrawn G/g shows y for the whole yellow stage and no y remains after it | `controller.py` | as SIG-1 | property | holds |
| SIG-6 | the next decision leaves at least one green step after clearance | `controller.py:1972` | as SIG-1 | property | holds |
| SIG-7 | no switch happens before minimum green; a hold happens only before maximum green; under strict-green, elapsed + interval ≤ maximum | `green.py:60,72` | as SIG-1 | property | holds |
| LL-1 | `PreparedLoad` gives exactly the value of `local_load`, also on a cache hit | `timing.py:45` | scipy | property | holds |
| LL-2 | max_m f/ŝ ≤ ρ ≤ Σ_m f/ŝ (ŝ = best phase rate) | `timing.py:23` | — | property (LP tolerance 1e-6) | holds |
| LL-3 | ρ is homogeneous of degree 1 and monotone in demand | `timing.py:23` | — | property | holds |
| LL-4 | unserved demand gives ρ = ∞; VT then caps at ρ_max and flags the decision | `timing.py:23,147` | — | unit test | holds |
| PW-1..5 | passenger weights are finite and ≥ 0; a fixed type weight, then a fixed class weight, is exact; otherwise ≥ the minimum; measured count first; a zero count is unknown by default | `weights.py:59` | — | property | holds |
| TR-1 | the callback beta is accepted only if it equals 0 or 1, and is returned as a bool | `transit_eligibility.py:225` | — | property | holds |
| TR-2 | default beta = stop_ok ∧ distance_ok (none, fixed and decision-horizon modes) | `transit_eligibility.py:157` | — | property | holds |
| TR-3 | `project` changes only `pressure_eligible` and returns the same object when beta is unchanged | `transit_eligibility.py:238` | — | property | holds |
| TU-1 | `normalized` returns positive shares that sum to 1, or `{}` | `turning.py` | counts ≥ 0 | property | holds |
| TU-2 | every `conditional_rows` row is a distribution over continuations of the receiving link | `turning.py` | — | property | holds |
| TU-3 | instantaneous link rows from counts sum to 1 per link | `turning.py:23` | — | property | holds |
| TU-4 | `movement_receiving` is a convex combination of its member rows | `turning.py:64` | u ≥ 0 | property | holds |
| TU-5 | `discharge_rows` rows are distributions; predicted ≤ potential, known ≤ predicted, unknown ≥ 0; admitted mass per lane ≤ lane budget | `turning.py` | — | property | holds |
| AD-1 | `allocation_deficit` equals the Hall (max-flow/min-cut) deficit | `storage.py:290` | spaces ≥ 0 | property vs brute force | holds |
| AD-2 | `robust_allocation_deficit` equals the worst class assignment | `storage.py:348` | spaces ≥ 0 | property vs brute force | holds |
| AD-3 | the deficit is monotone in demand (precondition of both binary searches) | `storage.py:290` | — | property | holds |
| CS-1/2 | `connection_storage_interval`: feasibility is monotone in the interval, and the binary search returns the largest feasible grid interval | `effective_service.py` | spaces ≥ 0 | property vs linear scan | holds |
| FB-1/2/3 | feedback rate ∈ [min(rate, nominal), nominal], recovers monotonically, equals nominal from age ≥ recovery; a new estimate ≤ nominal | `effective_service.py:210` | rates ≥ 0 | z3 + property (±1 ulp) | proved |
| RC-1/2 | receiving cap: the scaled inflow into a target lane is min(inflow, space), and each effective rate is ≤ its head rate | `effective_service.py` `corrected_rates` | spaces ≥ 0 | z3 + property | proved |
| LA-1 | `lane_allocations` conserves each lane's movement rates (no double counting) | `effective_service.py` | each movement has ≥ 1 connection | property | holds |
| EW-1 | `EventWindow.counts` equals the counted labels of the live events, all > 0 | `observe.py:31` | caller relabels the event after `change` | property (op sequences) | holds |
| OB-1 | `Observer.turns` gives a probability row per link | `observe.py:421` | — | property | holds |
| SH-1 | `SwitchHistory.average` is the mean over (now − window, now], within [0, max loss] | `clearance.py:117` | — | property | holds |
| IC-1 | inherited clearance equals the summed native yellow and red stages | `clearance.py` `inherit_clearances` | supported native programs | property | holds |
| PM-2..3 | with identical class rates, `effective_service` and `class_load` reduce to the aggregate model (PM-1, `score_phase`, was removed with that unused function) | `permissions.py` | demand ≥ 1e-6 (subnormal inputs excluded) | property | holds |
| PM-4 | `class_load` ≥ the load with the best class rate per resource | `permissions.py:44` | — | property | holds |
