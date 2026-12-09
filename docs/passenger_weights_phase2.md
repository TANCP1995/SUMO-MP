# Generalized vehicle weighting

## Existing vehicle weights, extended scopes

There is no independent `movement_weight`, `movement_weighting`, or outer pressure multiplier. `vehicle_weighting='passengers'` enables the existing PassengerWeights model; a Python `vehicle_weight` callback can also supply individual priority values. The `vehicle_weight_scope` defines how those individual values are used:

| Scope | Upstream weight | Downstream weight |
| --- | --- | --- |
| `upstream` | Individual upstream weight | 1 |
| `both` (unchanged default) | Individual upstream weight | Individual downstream weight |
| `upstream-mean` | Arithmetic mean of eligible observed upstream vehicles on the target movement | The SAME target upstream mean for every receiving vehicle |

Unweighted MP retains `vehicle_weighting='none'`, with default scope `both`. `upstream-mean` requires an active passenger model or custom vehicle weight. It evaluates individual weights once on eligible upstream observations, after region projection and the upstream transit eligibility projection. Only selected, nonterminal vehicles contribute; observed zero counts in the denominator. No eligible upstream sample gives both effective states zero. Alias groups pool vehicle samples before averaging. No averaging of averages.

For movement m=(i,j), form U_m = mean_m * U_raw_m and D_m = mean_m * sum_k r_jk D_raw_jk. Then use the original built-in nonnegative difference max(0,U_m-D_m). This is algebraically the same as applying the upstream mean to each upstream/downstream vehicle contribution. The shared unweighted downstream aggregation is retained; only target-dependent state pairs are formed. The same mean is used with each candidate's receiving state in movement-discharge mode. The upstream mean is not applied twice. Physical stock, arrivals, turning ratios, service capacities, class mix inputs, transit clock and eligibility are not redefined. The helper is `sumo_mp.weights.upstream_mean_state_pair`; no independent user-facing weight interface. The old two-shared-map `state_pair` API still supports both/upstream; it explicitly rejects upstream-mean because it cannot encode target-dependent receiving states. Use MPController for the new scope. Custom per-vehicle upstream/downstream state functions and individual weight callbacks are supported. Aggregate upstream/downstream estimators and custom pressure_model are explicitly incompatible with upstream-mean in this scope, rather than silently making assumptions about their output. Other old modes are unaffected. For service/phase provider contexts, upstream is the effective target state and movement_receiving is the effective receiving state; shared downstream/receiving-link maps remain raw.

## Occupancy configuration

Five new constructor options: `vehicle_fixed_class_weights`, `vehicle_fixed_type_weights`, `vehicle_minimum_class_weights`, `vehicle_minimum_type_weights`, `vehicle_unknown_weight` (default 1). Mapping defaults None. CLI uses hyphenated equivalents with JSON mappings. JSON controller accepts the same names. Exact type overrides class within each tier. Fixed values override everything, including the minimum. Otherwise measured occupancy precedes type/class/unknown fallback, then the type/class minimum applies. Existing `vehicle_class_weights` and `vehicle_type_weights` are fallback maps. Reported zero is unknown by default; `zero_person_count_is_known=True` treats it as real zero. Defaults remain bus 15, tram 30, passenger 1, other 1. Explicit new occupancy options require an active built-in passenger model without a custom vehicle_weight. Old callback combinations remain unchanged.

## Example: OCC-style weighting

```python
from sumo_mp import MPController

controller = MPController('scenario.sumocfg', pressure='q', length_weighted=True,
    vehicle_weighting='passengers', vehicle_weight_scope='upstream-mean',
    transit_stop_aware=False,
    vehicle_class_weights={'bus':1,'tram':1},
    zero_person_count_is_known=True,
    vehicle_fixed_class_weights={'passenger':2},
    vehicle_minimum_class_weights={'bus':20,'tram':20})
```

These illustrative occupancy settings reproduce the Amsterdam benchmark occupancy callback (including missing occupancy). This OCC-style configuration uses existing length-normalized Q states and nonnegative pressure, not the original square-root-normalized, signed OCC formulation. For eOCC use stop-aware eligibility; choose the desired distance/lead policy explicitly. Transit-MP uses scope `upstream` and CV travel-time state. Downstream eligibility retains the legacy downstream behavior: new beta projects upstream only. State diagnostics in mean mode expose effective `upstream` and `movement_receiving`, `upstream_unweighted` and `upstream_mean_vehicle_weight`; shared `downstream` and `receiving` are raw. In discharge mode the logged receiving state corresponds to the selected candidate, while baseline and candidate pressures remain separately available.

See [transit eligibility](transit_eligibility_phase1.md), [configuration examples](../examples/README.md), and the [command-line reference](cli-reference.txt).
