"""Optional conditional turning estimates and lane-based discharge screening.

Counts are vehicles (not pressure weights). The discharge screen is causal and
approximate, and only changes the turning row used in phase scoring. It does
not replace the controller's existing service, storage or signal safety model.
"""
from collections import Counter, defaultdict
from math import floor


def validate_turning(model, mode):
    if model not in ('link', 'movement') or mode not in ('historical', 'instantaneous', 'discharge'):
        raise ValueError('turning_model: link/movement; turning_mode: historical/instantaneous/discharge')
    if model == 'link' and mode == 'discharge':
        raise ValueError('discharge turning_mode requires turning_model=movement')


def normalized(counts):
    total = sum(counts.values())
    return {k: v / total for k, v in counts.items() if v > 0} if total > 0 else {}


def instantaneous_links(sample, history):
    counts = defaultdict(Counter)
    for v in sample:
        counts[v.movement[0]][v.movement] += 1
    links = defaultdict(dict)
    for m, r in history.items():
        links[m[0]][m] = r
    return {m: r for a in sorted(set(links) | set(counts), key=str)
            for m, r in (normalized(counts[a]) or links[a]).items()}


def instantaneous_pairs(sample):
    return Counter((v.movement, v.onward_movement) for v in sample
                   if v.movement[1] is not None and v.onward_movement is not None
                   and v.onward_movement[0] == v.movement[1])


def conditional_rows(movements, link_history, joint_history, instant=None):
    """Row order: current sample (optional), entry-event history, link history.

    A known trip ending on b is the explicit (b,None) sink, not missing data.
    Missing/unmapped intents never count as a real turn. No observed/legal
    continuation is represented by a zero-pressure exit.
    """
    links, hist, current = defaultdict(dict), defaultdict(Counter), defaultdict(Counter)
    for n, p in link_history.items():
        links[n[0]][n] = p
    for source, target in joint_history:
        if target is not None and source[1] is not None and target[0] == source[1]:
            hist[source][target] += joint_history[source, target]
    for (source, target), count in (instant or {}).items():
        current[source][target] += count
    result = {}
    for m in sorted(set(movements) | set(hist) | set(current), key=str):
        if m[1] is None:
            continue
        result[m] = (normalized(current[m]) or normalized(hist[m]) or
                     normalized(links[m[1]]) or {(m[1], None): 1.0})
    return result


def movement_receiving(rows, d, raw_u, aliases):
    """Pressure aliases pool physical rows by upstream state (CVRoute convention)."""
    weighted, weight, unweighted, size = Counter(), Counter(), Counter(), Counter()
    for m, row in rows.items():
        rep = aliases.get(m, m)
        value = sum(p * d.get(aliases.get(n, n), 0.) for n, p in row.items() if n[1] is not None)
        w = max(0., raw_u.get(m, 0.))
        weighted[rep] += w * value
        weight[rep] += w
        unweighted[rep] += value
        size[rep] += 1
    return {m: weighted[m] / weight[m] if weight[m] else unweighted[m] / size[m] for m in size}


def discharge_rows(sample_by_lane, rows, allocations, lengths, density, stop_speed, subset, *,
                   horizon=None, allowed_classes=None):
    """Predict lane-local discharge intentions using position and service budgets.

    allocations[(lane,m)] = (potential vehicle mass, effective green seconds).
    Lane/movement shares have already been allocated by the service model.
    Full observation uses exact order on each currently observed incoming lane;
    subset observation estimates stopped-queue rank from distance and jam density.
    A known stopped red/blocked predecessor prevents using probes behind it.
    Free-moving probes must be able to reach the stop line within effective green.
    Partial observation fills remaining potential mass with history, without
    dividing by penetration or treating all unobserved vehicles as absent.
    Returns rows and auditable mass estimates (possibly fractional at capacity).
    """
    potential, predicted, known = Counter(), Counter(), Counter()
    targets = defaultdict(Counter)
    admitted_probes = defaultdict(list)
    by_lane = defaultdict(dict)
    for (lane, m), (budget, green) in allocations.items():
        if budget > 1e-12 and green > 1e-12:
            by_lane[lane][m] = (budget, green)
            potential[m] += budget
    for lane, lane_budget in by_lane.items():
        remaining = {m: b for m, (b, _) in lane_budget.items()}
        capacity = sum(remaining.values())
        length = lengths[lane]
        # Lane membership, position, and speed come only from the declared sample.
        vehicles = sorted(sample_by_lane.get(lane, ()), key=lambda v: (-v.lane_position, v.vehicle_id or ''))
        admitted = 0.
        estimated_rank = 0.
        for rank, v in enumerate(vehicles, 1):
            distance = max(0., length - v.lane_position)
            stopped = v.speed <= stop_speed
            # Jam spacing estimates the position of a stopped CV among all cars,
            # not its rank among CVs. Use max with observed rank for consistency.
            estimated_rank = max(estimated_rank + 1., rank,
                                 1 + floor(distance * density + 1e-9) if subset and stopped else rank)
            queue_rank = estimated_rank
            if queue_rank - 1 >= capacity - 1e-9 and stopped:
                break
            m = v.movement
            legal = (allowed_classes or {}).get((lane,m))
            if m not in lane_budget or not v.pressure_eligible or (legal is not None and v.vehicle_class not in legal):
                if stopped:
                    break  # a known blocked head/vehicle is not bypassed in FIFO
                continue
            budget, green = lane_budget[m]
            # All target greens end at the local frame end. Previously
            # retained movements may have served predecessors during clearance,
            # so use the total lane mass for FIFO rank, and the per-movement
            # mass separately for its share. Do not discount the rank twice.
            lane_reach = capacity
            if queue_rank - 1 >= lane_reach - 1e-9:
                continue
            # Travel can occur during clearance, but the queue discharge budget
            # uses effective green only.
            if not stopped and distance / max(v.speed, 1e-9) > (green if horizon is None else horizon) + 1e-9:
                continue
            amount = min(1., remaining[m], max(0., capacity - admitted),
                         max(0., lane_reach - (queue_rank - 1)))
            if amount <= 1e-12:
                # Conservative FIFO: no overtaking a stopped movement whose
                # allocated lane share has been exhausted.
                if stopped:
                    break
                continue
            remaining[m] -= amount
            admitted += amount
            predicted[m] += amount
            n = v.onward_movement
            admitted_probes[m].append({'vehicle':v.vehicle_id,'lane':lane,'distance':distance,
                                       'rank':queue_rank,'mass':amount,'target':n})
            if n is not None and n[0] == m[1]:
                known[m] += amount
                targets[m][n] += amount
    result = dict(rows)
    trace = {}
    for m, capacity in potential.items():
        # In all-vehicle observation don't fabricate unobserved demand from
        # unused capacity. In subset mode unknown vehicles may fill capacity.
        total = capacity if subset else predicted[m]
        prior = rows.get(m, {(m[1], None): 1.})
        missing = max(0., total - known[m])
        counts = Counter(targets[m])
        for n, p in prior.items():
            counts[n] += missing * p
        result[m] = normalized(counts) or prior
        trace[m] = {'potential': capacity, 'predicted_observed': predicted[m],
                    'estimated_total': total, 'known': known[m], 'unknown': missing,
                    'known_targets': dict(targets[m]), 'probes':admitted_probes[m]}
    return result, trace
