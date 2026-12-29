"""Property tests of the estimators that feed phase scoring, VT timing and
storage: vehicle weights, transit eligibility, turning rows, storage
allocation, discharge feedback, event ledgers, switch history and inherited
clearance extraction. Row identifiers refer to validation/invariants/README.md.
"""
import math
import unittest
from collections import Counter
from itertools import combinations, product
from types import SimpleNamespace as NS

try:
    from hypothesis import given, settings, HealthCheck, strategies as st
except ImportError:  # pragma: no cover - the tests below are skipped
    # Stubs absorb strategy construction at import time, so the module still loads.
    from _property_support import assume, given, settings, st  # noqa: F401
    HealthCheck = ()
    HYPOTHESIS = False
else:
    HYPOTHESIS = True

from sumo_mp.core import VehicleState, movement_states
from sumo_mp.weights import PassengerWeights, movement_mean_weights, upstream_mean_state_pair
from sumo_mp.transit_eligibility import TransitPolicy
from sumo_mp.turning import normalized, conditional_rows, instantaneous_links, movement_receiving, discharge_rows
from sumo_mp.storage import allocation_deficit, robust_allocation_deficit
from sumo_mp.effective_service import DischargeFeedback, corrected_rates, lane_allocations, connection_storage_interval
from sumo_mp.head_service import Connection
from sumo_mp.observe import EventWindow, Observer
from sumo_mp.clearance import SwitchHistory, inherit_clearances, Clearance

FAST = dict(derandomize=True, deadline=None, max_examples=120,
            suppress_health_check=list(HealthCheck) if HYPOTHESIS else ())
MS = [('a', 'x'), ('b', 'x'), ('c', 'y'), ('x', 'p'), ('x', 'q'), ('y', 'p')]
CLASSES = ['passenger', 'bus', 'tram', 'truck']
TYPES = ['car', 'busT', 'tramT', 'CV']


def vehicle(**kw):
    base = dict(movement=('a', 'x'), elapsed=1., speed=0., progress=.5, type_id='car', free_flow_time=10.,
                link_length=100.)
    base.update(kw)
    return VehicleState(**base)


if True:  # strategies are stubs without Hypothesis
    vstate = st.builds(
        vehicle, movement=st.sampled_from(MS + [('a', None)]), type_id=st.sampled_from(TYPES),
        vehicle_class=st.sampled_from(CLASSES), person_count=st.one_of(st.none(), st.integers(0, 60)),
        pressure_eligible=st.booleans(), speed=st.floats(0, 15), vehicle_id=st.text('vw0123', min_size=1, max_size=4),
        lane_position=st.floats(0, 100), onward_movement=st.one_of(st.none(), st.sampled_from(MS)))
    weight_map = lambda keys: st.dictionaries(st.sampled_from(keys), st.floats(0, 50), max_size=3)


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class WeightAndTransitInvariants(unittest.TestCase):

    @settings(**FAST)
    @given(vstate, weight_map(CLASSES), weight_map(TYPES), weight_map(CLASSES), weight_map(TYPES),
           weight_map(CLASSES), weight_map(TYPES), st.booleans(), st.floats(0, 5))
    def test_PW_passenger_weights(self, v, cw, tw, fc, ft, mc, mt, known, unknown):
        pw = PassengerWeights(cw, tw, zero_person_count_is_known=known, fixed_by_class=fc, fixed_by_type=ft,
                              minimum_by_class=mc, minimum_by_type=mt, unknown_weight=unknown)
        w = pw(v)
        self.assertTrue(math.isfinite(w) and w >= 0)                       # PW-1
        if v.type_id in ft:
            self.assertEqual(w, ft[v.type_id])                              # PW-2 fixed type is exact
            return
        if v.vehicle_class in fc:
            self.assertEqual(w, fc[v.vehicle_class])                        # PW-2 fixed class is exact
            return
        minimum = mt.get(v.type_id, mc.get(v.vehicle_class, 0.))
        self.assertGreaterEqual(w, minimum)                                 # PW-3 minimum applies
        n = v.person_count
        if n is not None and (n > 0 or known):
            self.assertEqual(w, max(float(n), minimum))                     # PW-4 measured occupancy first
        else:
            fallback = tw.get(v.type_id, {'bus': 15., 'tram': 30., 'passenger': 1., **cw}.get(v.vehicle_class, unknown))
            self.assertEqual(w, max(fallback, minimum))                     # PW-5 zero count unknown -> fallback

    @settings(**FAST)
    @given(st.lists(vstate, max_size=12), st.one_of(st.none(), st.just(frozenset({'CV', 'car'}))))
    def test_UM_upstream_mean(self, vs, types):
        weight = PassengerWeights()
        means = movement_mean_weights(vs, weight, types)
        sample = {}
        for v in vs:
            if v.pressure_eligible and v.movement[1] is not None and (types is None or v.type_id in types):
                sample.setdefault(v.movement, []).append(weight(v))
        self.assertEqual(set(means), set(sample))                           # UM-3 no fabricated movement
        for m, ws in sample.items():
            self.assertTrue(min(ws) - 1e-9 <= means[m] <= max(ws) + 1e-9)    # UM-3 mean within sample
        u = movement_states(vs, 'q', types)
        weighted = movement_states(vs, 'q', types, vehicle_weight=weight)
        for m in u:
            self.assertAlmostEqual(means[m] * u[m], weighted[m], places=7)  # UM-2 mean*count = sum
        recv = {m: 0.5 * x for m, x in u.items()}
        eu, ed = upstream_mean_state_pair(u, recv, means, MS)
        for m in MS:                                                        # UM-1 same mean both sides
            self.assertAlmostEqual(eu[m], means.get(m, 0.) * u.get(m, 0.))
            self.assertAlmostEqual(ed[m], means.get(m, 0.) * recv.get(m, 0.))

    def _api(self, index, distance, lane_speed):
        vehicle_api = NS(getNextTLS=lambda vid: [('J', index, distance, 'r')], getLaneID=lambda vid: 'a_0',
                         getStopState=lambda vid: 0, getStops=lambda vid: [], getSpeed=lambda vid: 5.0)
        return NS(vehicle=vehicle_api, lane=NS(getMaxSpeed=lambda lane: lane_speed))

    @settings(**FAST)
    @given(st.one_of(st.booleans(), st.integers(-2, 3), st.floats(allow_nan=True), st.none(), st.text(max_size=2),
                     st.sampled_from(['np_bool', 'np_int', 'np_float_half', 'np_complex', 'array'])))
    def test_TR1_callback_beta_is_binary(self, value):
        try:
            import numpy as np
            value = {'np_bool': np.bool_(True), 'np_int': np.int64(1), 'np_float_half': np.float32(.5),
                     'np_complex': np.complex64(1), 'array': np.array([1])}.get(value, value) if isinstance(value, str) else value
        except ImportError:
            pass
        policy = TransitPolicy(lambda ctx: value)
        bus = vehicle(type_id='busT', vehicle_class='bus', vehicle_id='b0', movement=('a', 'b'))
        try:
            beta = policy.evaluate(self._api(0, 50., 10.), bus, 100., NS(joins={}), {'J': {0}}).beta
        except ValueError:
            return
        self.assertIsInstance(beta, bool)
        self.assertTrue(value == 0 or value == 1)
        self.assertEqual(beta, bool(value))

    @settings(**FAST)
    @given(st.sampled_from(['none', 'fixed', 'decision-horizon']), st.integers(0, 2), st.floats(0, 400),
           st.floats(1, 30), st.floats(0.1, 3), st.floats(1, 60), st.booleans())
    def test_TR2_default_beta(self, mode, index, distance, speed, factor, lookahead, eligible):
        kw = dict(distance_mode=mode, distance_factor=factor, lookahead_seconds=lookahead)
        if mode == 'fixed':
            kw['max_distance'] = 120.
        policy = TransitPolicy('after-stop', **kw)
        bus = vehicle(type_id='busT', vehicle_class='bus', vehicle_id='b0', movement=('a', 'b'),
                      pressure_eligible=eligible)
        d = policy.evaluate(self._api(index, distance, speed), bus, 100., NS(joins={}), {'J': {0}})
        limit = {'none': None, 'fixed': 120., 'decision-horizon': factor * speed * lookahead}[mode]
        distance_ok = limit is None or (index == 0 and distance <= limit + 1e-8)
        self.assertEqual(d.beta, eligible and distance_ok)                 # TR-2
        projected = TransitPolicy.project((bus,), {'b0': d})[0]
        self.assertEqual(projected.pressure_eligible, d.beta)              # TR-3 only beta changes
        self.assertEqual(projected.__class__(**{**projected.__dict__, 'pressure_eligible': bus.pressure_eligible}), bus)
        if d.beta == bus.pressure_eligible:
            self.assertIs(projected, bus)


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class TurningInvariants(unittest.TestCase):

    def assert_row(self, row, link=None):
        self.assertTrue(all(p > 0 for p in row.values()))
        self.assertAlmostEqual(sum(row.values()), 1.0, places=9)
        if link is not None:
            self.assertTrue(all(n[0] == link for n in row))

    @settings(**FAST)
    @given(st.dictionaries(st.sampled_from(MS), st.integers(0, 20)))
    def test_TU1_normalized(self, counts):
        row = normalized(counts)
        if sum(counts.values()) > 0:
            self.assert_row(row)
        else:
            self.assertEqual(row, {})

    @settings(**FAST)
    @given(st.dictionaries(st.sampled_from(MS + [('x', None)]), st.floats(0, 1)),
           st.dictionaries(st.tuples(st.sampled_from(MS), st.sampled_from(MS + [('x', None), ('y', None)])), st.integers(0, 9)),
           st.lists(vstate, max_size=10), st.booleans())
    def test_TU2_conditional_rows_are_distributions(self, link_hist, joint, sample, instant):
        from sumo_mp.turning import instantaneous_pairs
        rows = conditional_rows(MS, link_hist, joint, instantaneous_pairs(sample) if instant else None)
        for m, row in rows.items():
            self.assertIsNotNone(m[1])
            self.assert_row(row, link=m[1])
        links = instantaneous_links(sample, {m: 0.5 for m in MS})
        for a in {v.movement[0] for v in sample}:                          # TU-3
            self.assertAlmostEqual(sum(r for m, r in links.items() if m[0] == a), 1.0, places=9)
        d = {m: float(i) for i, m in enumerate(MS)}
        raw_u = {m: float(i % 3) for i, m in enumerate(MS)}
        aliases = {('b', 'x'): ('a', 'x')}
        recv = movement_receiving(rows, d, raw_u, aliases)
        for rep, value in recv.items():                                     # TU-4 convex combination
            members = [m for m in rows if aliases.get(m, m) == rep]
            vals = [sum(p * d.get(aliases.get(n, n), 0.) for n, p in rows[m].items() if n[1] is not None) for m in members]
            self.assertTrue(min(vals) - 1e-9 <= value <= max(vals) + 1e-9)

    @settings(**FAST)
    @given(st.lists(vstate, max_size=12), st.dictionaries(
        st.tuples(st.sampled_from(['L0', 'L1']), st.sampled_from(MS[:3])),
        st.tuples(st.floats(0, 4), st.floats(0, 30)), max_size=4), st.booleans(), st.floats(0.05, 0.2))
    def test_TU5_discharge_rows(self, vs, allocations, subset, density):
        lanes = {}
        for i, v in enumerate(vs):
            lanes.setdefault('L0' if i % 2 else 'L1', []).append(v)
        rows = conditional_rows(MS, {}, {})
        result, trace = discharge_rows(lanes, rows, allocations, {'L0': 100., 'L1': 100.}, density, .1, subset)
        for m, row in result.items():
            self.assert_row(row)
        for m, t in trace.items():
            self.assertLessEqual(t['predicted_observed'], t['potential'] + 1e-9)
            self.assertLessEqual(t['known'], t['predicted_observed'] + 1e-9)
            self.assertGreaterEqual(t['unknown'], 0.)
        for lane in ('L0', 'L1'):
            cap = sum(b for (l, _), (b, g) in allocations.items() if l == lane and b > 1e-12 and g > 1e-12)
            used = sum(p['mass'] for t in trace.values() for p in t['probes'] if p['lane'] == lane)
            self.assertLessEqual(used, cap + 1e-9)


def hall_deficit(demands, spaces):
    groups = [(a, v) for a, v in demands.items() if v > 1e-10]
    best = 0.
    for k in range(1, len(groups) + 1):
        for subset in combinations(groups, k):
            lanes = frozenset().union(*(a for a, _ in subset))
            best = max(best, sum(v for _, v in subset) - sum(spaces.get(l, 0.) for l in lanes))
    return best


if True:  # strategies are stubs without Hypothesis
    access = st.frozensets(st.sampled_from(['l0', 'l1', 'l2', 'l3']), max_size=3)
    demands = st.dictionaries(access, st.floats(0, 20), max_size=5)
    spaces_s = st.fixed_dictionaries({l: st.floats(0, 15) for l in ['l0', 'l1', 'l2', 'l3']})


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class StorageInvariants(unittest.TestCase):

    @settings(**FAST)
    @given(demands, spaces_s, st.floats(1, 2))
    def test_AD1_allocation_deficit_is_hall_deficit(self, dem, spaces, grow):
        value = allocation_deficit(dem, spaces)
        self.assertAlmostEqual(value, hall_deficit(dem, spaces), delta=1e-6)          # AD-1
        self.assertGreaterEqual(allocation_deficit({a: v * grow for a, v in dem.items()}, spaces), value - 1e-6)  # AD-3

    @settings(**FAST)
    @given(st.dictionaries(st.one_of(access, st.lists(access, min_size=2, max_size=3).map(tuple)),
                           st.floats(0, 20), max_size=4), spaces_s)
    def test_AD2_robust_deficit_is_worst_class_assignment(self, dem, spaces):
        options = [(a if isinstance(a, tuple) else (a,), v) for a, v in dem.items()]
        worst = 0.
        for choice in product(*(opts for opts, _ in options)):
            chosen = Counter()
            for a, (_, v) in zip(choice, options):
                chosen[a] += v
            worst = max(worst, allocation_deficit(chosen, spaces))
        self.assertAlmostEqual(robust_allocation_deficit(dem, spaces), worst, delta=1e-6)

    @settings(**FAST)
    @given(st.lists(st.tuples(st.sampled_from(['a', 'c', 'e']), st.sampled_from(['b_0', 'b_1']), st.floats(0.05, 1)),
                    min_size=1, max_size=4, unique_by=lambda x: (x[0], x[1])),
           st.fixed_dictionaries({'b_0': st.floats(0, 30), 'b_1': st.floats(0, 30)}),
           st.integers(1, 12), st.sampled_from([1., 2., 5.]), st.floats(0, 6))
    def test_CS_connection_storage_interval(self, conns, spaces, p, grid, loss):
        entries, nominal = {}, {}
        for src, tgt, rate in conns:
            m = (src, 'b')
            entries.setdefault(src + '_0', []).append(Connection(m, 'b', None, rate, tgt))
            nominal.setdefault(src + '_0', {})[m] = max(rate, nominal.get(src + '_0', {}).get(m, 0.))
        compiled = (entries, nominal, {})
        losses = {(src, 'b'): loss for src, _, _ in conns}
        planned = p * grid
        run = lambda T: connection_storage_interval(compiled, spaces, T, losses, minimum=grid, grid=grid)
        d = run(planned)
        feasible = [k for k in range(1, p + 1) if not run(k * grid).constrained]
        # CS-2: feasibility is monotone in the interval (binary-search precondition).
        self.assertEqual(feasible, list(range(1, len(feasible) + 1)))
        # CS-1: the binary search returns the largest feasible grid interval.
        if not d.constrained:
            self.assertEqual(d.interval, planned)
        else:
            self.assertEqual(d.limit, (max(feasible) if feasible else 0) * grid)
            self.assertEqual(d.interval, max(grid, d.limit))
            self.assertEqual(d.infeasible, not feasible)

    @settings(**FAST)
    @given(st.floats(0, 2), st.floats(0, 2), st.integers(0, 5), st.integers(1, 4))
    def test_FB_feedback_rate(self, rate, nominal, age, recovery):
        f = DischargeFeedback(recovery=recovery)
        f.feedback['k'] = (rate, age)
        values = [f.rate('k', nominal)]
        for a in range(age + 1, recovery + 2):
            f.feedback['k'] = (rate, a)
            values.append(f.rate('k', nominal))
        self.assertTrue(min(rate, nominal) - 1e-12 <= values[0] <= nominal)   # FB-1
        # FB-2, up to one rounding of rate + 1.0*(nominal - rate); finish() drops entries
        # with age >= recovery, so the controller then reads nominal exactly.
        self.assertTrue(all(b >= a - 1e-15 for a, b in zip(values, values[1:])))
        self.assertAlmostEqual(values[-1], nominal, delta=1e-15)

    @settings(**FAST)
    @given(st.lists(st.tuples(st.sampled_from(['a', 'c', 'e', 'g']), st.sampled_from(['b_0', 'b_1']), st.floats(0.05, 1)),
                    min_size=1, max_size=5, unique_by=lambda x: x[0]),
           st.fixed_dictionaries({'b_0': st.floats(0, 10), 'b_1': st.floats(0, 10)}), st.floats(0, 40))
    def test_RC_receiving_cap_and_lane_conservation(self, conns, spaces, green):
        entries, nominal, baseline = {}, {}, Counter()
        for src, tgt, rate in conns:
            m = (src, 'b')
            entries[src + '_0'] = [Connection(m, 'b', None, rate, tgt)]
            nominal[src + '_0'] = {m: rate}
            baseline[m] += rate
        compiled = (entries, nominal, {})
        alloc = lane_allocations(compiled, {})
        for lane, ln in nominal.items():                                        # LA-1
            self.assertAlmostEqual(sum(r for l, _, r in alloc if l == lane), sum(ln.values()))
        _, trace = corrected_rates(compiled, dict(baseline), {}, None, NS(spaces=spaces), lambda m: green)
        for tgt in spaces:
            rows = [t for t in trace if t['connection'][1] == tgt]
            inflow = sum(t['effective_rate'] * t['green_s'] for t in rows)
            total = sum(t['head_rate'] * t['green_s'] for t in rows)
            self.assertAlmostEqual(inflow, min(total, spaces[tgt]), delta=1e-9)  # RC-1
            self.assertTrue(all(0 <= t['effective_rate'] <= t['head_rate'] + 1e-12 for t in rows))  # RC-2


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class PermissionInvariants(unittest.TestCase):
    """sumo_mp/permissions.py: class-aware scoring and load reduce to the aggregate model."""

    @staticmethod
    def resources(draw_rows, identical):
        from sumo_mp.permissions import Resource
        phases = []
        for p, row in enumerate(draw_rows):
            rs = []
            for lane, (m, rates) in enumerate(row):
                if identical:
                    rates = {c: rates['passenger'] for c in rates}
                rs.append(Resource(f'l{p}_{lane}', m, rates))
            phases.append(tuple(rs))
        return phases

    if True:  # strategies are stubs without Hypothesis
        rows = st.lists(st.lists(st.tuples(st.sampled_from(MS[:3]), st.fixed_dictionaries(
            {'passenger': st.floats(0.05, 1), 'bus': st.floats(0.05, 1)})), min_size=1, max_size=3,
            unique_by=lambda x: x[0]), min_size=1, max_size=3)
        classes = st.dictionaries(st.tuples(st.sampled_from(MS[:3]), st.sampled_from(['passenger', 'bus'])),
                                  st.one_of(st.just(0.), st.floats(1e-6, 0.4)), max_size=6)

    @settings(**dict(FAST, max_examples=60))
    @given(rows, classes, st.floats(0, 1))
    def test_PM_identical_rates_reduce_to_aggregate(self, rows, demand, discount):
        # PM-1 (score_phase) was removed with that unused function.
        from sumo_mp.permissions import effective_service, class_load
        from sumo_mp.core import Phase
        from sumo_mp.timing import local_load
        phases = self.resources(rows, identical=True)
        upstream = {k: v * 10 for k, v in demand.items()}
        nominal = {}
        for r in phases[0]:
            nominal[r.movement] = nominal.get(r.movement, 0.) + r.rates['passenger']
        # PM-2: effective_service equals the nominal lane-summed rate.
        eff = effective_service(phases[0], upstream, nominal)
        for m in nominal:
            self.assertAlmostEqual(eff[m], nominal[m], places=9)
        # PM-3: class_load equals local_load of the aggregated rates and demand.
        agg_phases = tuple(Phase('G', {m: sum(r.rates['passenger'] for r in rs if r.movement == m)
                                       for m in {r.movement for r in rs}}) for rs in phases)
        offered = Counter()
        for (m, c), v in demand.items():
            offered[m] += v
        self.assertAlmostEqual(class_load(phases, demand), local_load(agg_phases, dict(offered)), delta=1e-6)

    @settings(**dict(FAST, max_examples=60))
    @given(rows, classes)
    def test_PM4_class_load_at_least_relaxed_load(self, rows, demand):
        from sumo_mp.permissions import class_load
        from sumo_mp.core import Phase
        from sumo_mp.timing import local_load
        phases = self.resources(rows, identical=False)
        relaxed = tuple(Phase('G', {m: sum(max(r.rates.values()) for r in rs if r.movement == m)
                                    for m in {r.movement for r in rs}}) for rs in phases)
        offered = Counter()
        for (m, c), v in demand.items():
            offered[m] += v
        self.assertGreaterEqual(class_load(phases, demand), local_load(relaxed, dict(offered)) - 1e-6)


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class LedgerAndClearanceInvariants(unittest.TestCase):

    @settings(**FAST)
    @given(st.lists(st.tuples(st.sampled_from(['append', 'change', 'expire']), st.integers(0, 3),
                              st.sampled_from(MS)), max_size=40))
    def test_EW1_event_window_counts(self, ops):
        w, live, t = EventWindow(), [], 0
        for op, k, m in ops:
            if op == 'append':
                t += k
                e = [t, m]
                w.append(e)
                live.append(e)
            elif op == 'change' and live:
                e = live[k % len(live)]
                w.change(e, m)       # caller protocol (Observer.observe): change, then relabel
                e[1] = m
            elif op == 'expire':
                w.expire(t - 3 + k)
        expected = Counter(e[1] for e in w.events)
        self.assertEqual(w.counts, expected)
        self.assertTrue(all(v > 0 for v in w.counts.values()))
        # OB-1: Observer.turns gives a probability row per link.
        obs = NS(_turn_events=w, _storage_turn_events=w)
        turns = Observer.turns(obs, set(MS), set())
        for link in {m[0] for m in turns}:
            self.assertAlmostEqual(sum(r for m, r in turns.items() if m[0] == link), 1.0, places=9)

    @settings(**FAST)
    @given(st.lists(st.tuples(st.integers(0, 50), st.one_of(st.none(), st.integers(0, 2))), max_size=12),
           st.lists(st.floats(0, 10), min_size=3, max_size=3), st.floats(1, 300))
    def test_SH1_switch_history_average(self, events, losses, window):
        h, t = SwitchHistory(), 0.
        for dt, phase in events:
            t += dt
            h.complete(t, phase)
        now = t + 1.
        avg, count = h.average(now, window, losses)
        kept = [p for s, p in events_times(events) if s > now - window]
        self.assertEqual(count, len(kept))
        if count:
            self.assertAlmostEqual(avg, sum(0. if p is None else losses[p] for p in kept) / count)
        else:
            self.assertAlmostEqual(avg, sum(losses) / 3)
        self.assertTrue(0 <= avg <= max(losses) + 1e-12)                       # SH-1

    @settings(**FAST)
    @given(st.lists(st.text(alphabet='rGgs', min_size=3, max_size=3).filter(lambda s: any(c in 'Gg' for c in s)),
                    min_size=2, max_size=4, unique=True),
           st.lists(st.tuples(st.lists(st.integers(1, 3), min_size=1, max_size=2),
                              st.lists(st.integers(1, 3), max_size=2)), min_size=4, max_size=4),
           st.sampled_from([0.5, 1.0]))
    def test_IC1_inherited_clearance(self, greens, stages, step):
        phases, expected = [], []
        for g, (ys, rs) in zip(greens, stages):
            phases.append(NS(state=g, duration=10 * step, next=()))
            phases += [NS(state=''.join('y' if c in 'Gg' else c if c == 's' else 'r' for c in g), duration=y * step, next=())
                       for y in ys]
            phases += [NS(state='r' * len(g), duration=r * step, next=()) for r in rs]
            expected.append(Clearance(sum(ys) * step, sum(rs) * step))
        logic = NS(type=0, phases=tuple(phases))
        got = inherit_clearances('T', logic, tuple(p.state for p in phases), tuple(greens), step, scope='intersection')
        self.assertEqual(got, tuple(expected))                                  # IC-1


def events_times(events):
    t, out = 0., []
    for dt, p in events:
        t += dt
        out.append((t, p))
    return out


if __name__ == '__main__':
    unittest.main()
