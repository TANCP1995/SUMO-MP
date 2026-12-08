# Transit eligibility — phase 1 (local development)

The legacy v1.0.5 path is unchanged if no new eligibility settings are provided. `transit_stop_aware` retains its existing default and semantics. The new policy is activated by `transit_eligibility="after-stop"`, a Python callback, or an explicit new distance/lead/lookahead option. The default **inside the new policy** is `decision-horizon`, not `none`. This distinction is required to preserve existing Q/PW/CV/VT configurations (including their original default stop awareness).

```python
MPController(..., pressure="cv-mp", vehicle_weighting="passengers",
             vehicle_weight_scope="upstream", transit_stop_aware=True,
             transit_eligibility="after-stop")
```

Distance is checked using the next TLS ID and connection index from the observed route, matched to the controlled movement. A missing or mismatched TLS is not a valid upstream priority request when distance gating is enabled. No gating is added to uncontrolled onward movements. Options: `transit_distance_mode="none"` (off), `"fixed"` (requires `transit_max_distance`, metres; specifying the distance alone implies fixed), `"decision-horizon"` (lane speed in m/s × lookahead seconds × positive `transit_distance_factor`, default 1). The lookahead is the nominal `decision_interval`, not a candidate VT interval, unless `transit_lookahead_seconds` is explicitly provided. This avoids circular dependencies in variable-timescale scoring. Default lead time is zero. Positive `transit_departure_lead_time` allows a still-stopped vehicle to contribute upstream only when its observed remaining duration/until is within the lead time and there is no later platform stop on the current contiguous logical visit; triggered stops are not assumed to be about to depart. This is a prediction, not a guarantee of actual departure.

```python
def my_beta(ctx):
    return ctx.default_beta and ctx.distance_to_tls is not None and ctx.distance_to_tls <= 120

MPController(..., transit_eligibility=my_beta)
```

The callback returns the **final upstream beta**, `True`/`False` or numeric 0/1. It may keep or replace the default decision. The callback receives immutable `TransitContext` and immutable `TransitStop` values, no simulator or future trajectory access. `pending_stops` is the ordered remaining stop plan (including active stop); `duration` for future stops is the scheduled duration, not a remaining-time prediction. Unknown values are `None`. Optional lead time affects upstream only. Downstream uses the original v1.0.5 stop gate and unmodified vehicle state. The original full logical-link elapsed and free-flow time, physical stock, arrivals, turning observations, storage, nominal service, red-time demand policy and safety logic are not changed by the new eligibility projection. Existing custom upstream estimators are given the projected `ObservationContext.upstream_vehicles`; they own their aggregation and must use that view to honor the new eligibility. Latest decisions are readable from `controller.transit_eligibility_snapshot` (mapping vehicle ID → immutable `TransitDecision`); the snapshot is replaced at each decision epoch. No new diagnostic field is appended to the legacy vehicle schema.

CLI: `--transit-eligibility after-stop`, `--transit-distance-mode fixed --transit-max-distance 150`, `--transit-distance-mode none`, `--transit-distance-factor 1.0`, `--transit-departure-lead-time 1`, `--transit-lookahead-seconds 10`. JSON config accepts corresponding constructor keys. Callable providers use Python only.

## Local application

Unzip outside the source repository. Use `apply_phase1.py --repo <SUMO-MP-source> --check` first. The installer refuses main/master/detached HEAD, checks the existing development branch, ancestry and byte-equivalence (normalizing line endings) of targeted files against frozen commit e1dc6f6. It refuses to overwrite an existing modified file, and does not create branches, commits or push. Use `--apply` only on the confirmed branch. For nonstandard branch name specify `--branch <exact existing branch>`. After patch, run `python -m unittest discover -s tests -p test_transit_eligibility_phase1.py -v` and the existing full unit suite. Review `git diff` and untracked files. Real Amsterdam same-trajectory audit and regression are mandatory before release.
