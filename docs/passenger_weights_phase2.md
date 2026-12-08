# Phase 2: unified vehicle weighting with upstream-mean scope

Local development increment based on the clean `dev/transit-mp` commit `665635f` (validated Phase 1). Supersedes both earlier Phase 2 packages; do not apply them first. No remote action or version bump. The installer checks the branch, HEAD, clean working tree, normalized source hashes and committed source bytes, then checks syntax before writing. No file outside the six listed paths is modified.

## Existing vehicle weights, extended scopes

There is no independent `movement_weight`, `movement_weighting`, or outer pressure multiplier. `vehicle_weighting='passengers'` enables the existing PassengerWeights model; a Python `vehicle_weight` callback can also supply individual priority values. The `vehicle_weight_scope` defines how those individual values are used:

| Scope | Upstream weight | Downstream weight |
| --- | --- | --- |
| `upstream` | Individual upstream weight | 1 |
| `both` (unchanged default) | Individual upstream weight | Individual downstream weight |
| `upstream-mean` | Arithmetic mean of eligible observed upstream vehicles on the target movement | The SAME target upstream mean for every receiving vehicle |

Unweighted MP retains `vehicle_weighting='none'`, with default scope `both`. `upstream-mean` requires an active passenger model or custom vehicle weight. It evaluates individual weights once on eligible upstream observations, after region projection and the Phase 1 beta projection. Only selected, nonterminal vehicles contribute; observed zero counts in the denominator. No eligible upstream sample gives both effective states zero. Alias groups pool vehicle samples before averaging. No averaging of averages.

For movement m=(i,j), form U_m = mean_m * U_raw_m and D_m = mean_m * sum_k r_jk D_raw_jk. Then use the original built-in nonnegative difference max(0,U_m-D_m). This is algebraically the same as applying the upstream mean to each upstream/downstream vehicle contribution. The shared unweighted downstream aggregation is retained; only target-dependent state pairs are formed. The same mean is used with each candidate's receiving state in movement-discharge mode. The upstream mean is not applied twice. Physical stock, arrivals, turning ratios, service capacities, class mix inputs, transit clock and eligibility are not redefined. The helper is `sumo_mp.weights.upstream_mean_state_pair`; no independent user-facing weight interface. The old two-shared-map `state_pair` API still supports both/upstream; it explicitly rejects upstream-mean because it cannot encode target-dependent receiving states. Use MPController for the new scope. Custom per-vehicle upstream/downstream state functions and individual weight callbacks are supported. Aggregate upstream/downstream estimators and custom pressure_model are explicitly incompatible with upstream-mean in this increment, rather than silently making assumptions about their output. Other old modes are unaffected. For service/phase provider contexts, upstream is the effective target state and movement_receiving is the effective receiving state; shared downstream/receiving-link maps remain raw.

## Occupancy configuration

Five new constructor options: `vehicle_fixed_class_weights`, `vehicle_fixed_type_weights`, `vehicle_minimum_class_weights`, `vehicle_minimum_type_weights`, `vehicle_unknown_weight` (default 1). Mapping defaults None. CLI uses hyphenated equivalents with JSON mappings. JSON controller accepts the same names. Exact type overrides class within each tier. Fixed values override everything, including the minimum. Otherwise measured occupancy precedes type/class/unknown fallback, then the type/class minimum applies. Existing `vehicle_class_weights` and `vehicle_type_weights` are fallback maps. Reported zero is unknown by default; `zero_person_count_is_known=True` treats it as real zero. Defaults remain bus 15, tram 30, passenger 1, other 1. Explicit new occupancy options require an active built-in passenger model without a custom vehicle_weight. Old callback combinations remain unchanged.

## Example: OCC-style weighting

```python
MPController(..., pressure='q',
    vehicle_weighting='passengers', vehicle_weight_scope='upstream-mean',
    transit_stop_aware=False,
    vehicle_class_weights={'bus':1,'tram':1},
    zero_person_count_is_known=True,
    vehicle_fixed_class_weights={'passenger':2},
    vehicle_minimum_class_weights={'bus':20,'tram':20})
```

This reproduces the Amsterdam benchmark occupancy callback (including missing occupancy), not the complete original OCC algorithm yet. Square-root length normalization and original signed pressure remain for Phase 3. For eOCC use stop-aware eligibility; choose the desired Phase 1 distance/lead policy explicitly. Transit-MP uses scope `upstream` and CV travel-time state. Downstream eligibility retains Phase 1 behavior: new beta projects upstream only. State diagnostics in mean mode expose effective `upstream` and `movement_receiving`, `upstream_unweighted` and `upstream_mean_vehicle_weight`; shared `downstream` and `receiving` are raw. In discharge mode the logged receiving state corresponds to the selected candidate, while baseline and candidate pressures remain separately available.

## Local verification

Run apply_phase2.py --repo PATH --check then --apply. Verify six changes (core.py, controller.py, cli.py, weights.py, tests/test_passenger_weights_phase2.py, docs/passenger_weights_phase2.md). Run the new unit tests and the entire local suite. 18 tests passed against an isolated copy of the validated source modules (not a live SUMO simulation). Dynamic tests must verify the old external occupancy callback equivalence, shared target-specific weighted state pairs, Phase 1 projection, both legacy scopes and the five turning configurations, including discharge candidates. Do not commit until local validation; do not push before all v1.0.6 features are validated.
