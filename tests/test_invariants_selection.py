"""Property tests of pressures, states and phase selection (sumo_mp/core.py) and
the switching-loss liveness counterexample. Row identifiers refer to
validation/invariants/README.md; validation/invariants/selection_z3.py holds
the matching z3 models.
"""
import math
import unittest

try:
    from hypothesis import given, settings, HealthCheck, strategies as st
except ImportError:  # pragma: no cover - the tests below are skipped
    # Stubs absorb strategy construction at import time, so the module still loads.
    from _property_support import assume, given, settings, st  # noqa: F401
    HealthCheck = ()
    HYPOTHESIS = False
else:
    HYPOTHESIS = True

from sumo_mp import MPController
from sumo_mp.core import (Phase, VehicleState, select_phase, pressures, downstream_state,
                          movement_states, state_pair)

FAST = dict(derandomize=True, deadline=None, max_examples=150,
            suppress_health_check=list(HealthCheck) if HYPOTHESIS else ())
MS = [('a', 'x'), ('b', 'x'), ('c', 'y'), ('d', 'y')]
TOL = 1e-9

if True:  # strategies are stubs without Hypothesis
    @st.composite
    def selection_case(draw):
        n = draw(st.integers(1, 4))
        phases = []
        for i in range(n):
            served = draw(st.lists(st.sampled_from(MS), min_size=1, max_size=4, unique=True))
            phases.append(Phase('G' + 'r' * i, {m: draw(st.floats(0.05, 1.0)) for m in served}))
        pressure = {m: draw(st.one_of(st.just(0.), st.floats(0, 20), st.floats(-5, 0))) for m in MS}
        current = draw(st.integers(0, n - 1))
        eligible = draw(st.lists(st.integers(0, n - 1), min_size=1, max_size=6))
        interval = draw(st.one_of(st.none(), st.floats(1, 60)))
        loss = draw(st.floats(0, 10))
        continuous = tuple(frozenset(draw(st.lists(st.sampled_from(MS), max_size=2))) for _ in range(n))
        return phases, pressure, current, eligible, interval, loss, continuous

    def vehicles(min_size=0):
        return st.lists(st.builds(
            VehicleState,
            movement=st.sampled_from(MS + [('a', None)]),
            elapsed=st.floats(-5, 300), speed=st.floats(0, 20), progress=st.floats(-0.5, 1.5),
            type_id=st.sampled_from(['car', 'CV']), free_flow_time=st.floats(0.5, 60),
            link_length=st.floats(10, 500), pressure_eligible=st.booleans()), min_size=min_size, max_size=12)


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class SelectionInvariants(unittest.TestCase):

    @settings(**FAST)
    @given(selection_case())
    def test_SP_select_phase(self, case):
        phases, pressure, current, eligible, interval, loss, continuous = case
        kw = dict(interval=interval, loss=loss, continuous=continuous)
        chosen, scores = select_phase(tuple(phases), pressure, current, eligible_phases=eligible, **kw)
        allowed = sorted(set(eligible))
        best = max(scores[i] for i in allowed)
        # SP-2: scores nonnegative; SP-5: chosen is allowed and near-optimal.
        self.assertTrue(all(s >= 0 and math.isfinite(s) for s in scores))
        self.assertIn(chosen, allowed)
        self.assertGreaterEqual(scores[chosen], best - TOL)
        # SP-6: the current phase is kept when it is within tolerance.
        if current in allowed and scores[current] >= best - TOL:
            self.assertEqual(chosen, current)
        # SP-7: otherwise the lowest-index near-best candidate.
        if chosen != current:
            self.assertTrue(all(best - scores[i] > TOL for i in allowed if i < chosen))
        # SP-8: invariant to order and duplicates of eligible_phases.
        again = select_phase(tuple(phases), pressure, current, eligible_phases=list(reversed(eligible)) * 2, **kw)
        self.assertEqual(again, (chosen, scores))
        # SP-9: scores are equivariant under a reordering of the candidate phases.
        perm = list(reversed(range(len(phases))))
        _, permuted = select_phase(tuple(phases[i] for i in perm), pressure, perm.index(current),
                                   interval=interval, loss=loss, continuous=tuple(continuous[i] for i in perm))
        self.assertEqual(tuple(permuted), tuple(scores[i] for i in perm))

    @settings(**FAST)
    @given(selection_case(), st.dictionaries(st.sampled_from(MS), st.floats(0, 200)),
           st.lists(st.sampled_from(MS), min_size=1, max_size=4))
    def test_SP10_urgent_serves_oldest(self, case, red, urgent):
        phases, pressure, current, eligible, interval, loss, continuous = case
        chosen, _ = select_phase(tuple(phases), pressure, current, interval=interval, loss=loss,
                                 red_times=red, urgent_movements=set(urgent), eligible_phases=eligible)
        allowed = sorted(set(eligible))
        feasible = [m for m in urgent if any(phases[i].service.get(m, 0) > 0 for i in allowed)]
        if feasible:
            oldest = max(red.get(m, 0.) for m in feasible)
            targets = [m for m in feasible if oldest - red.get(m, 0.) <= TOL]
            self.assertTrue(any(phases[chosen].service.get(m, 0) > 0 for m in targets))
        self.assertIn(chosen, allowed)

    @settings(**FAST)
    @given(selection_case(), st.dictionaries(st.sampled_from(MS), st.floats(0, 200)))
    def test_SP11_zero_pressure_serves_longest_red(self, case, red):
        phases, _, current, eligible, interval, loss, continuous = case
        chosen, _ = select_phase(tuple(phases), {}, current, interval=interval, loss=loss,
                                 red_times=red, eligible_phases=eligible)
        allowed = sorted(set(eligible))
        ms = {m for i in allowed for m in phases[i].service}
        longest = max(red.get(m, 0.) for m in ms)
        targets = {m for m in ms if longest - red.get(m, 0.) <= TOL}
        self.assertTrue(any(phases[chosen].service.get(m, 0) > 0 for m in targets))

    @settings(**FAST)
    @given(st.dictionaries(st.sampled_from(MS), st.floats(0, 50)),
           st.dictionaries(st.sampled_from([('x', 'p'), ('x', 'q'), ('y', 'p'), ('y', None)]), st.floats(0, 0.5)),
           st.dictionaries(st.sampled_from([('x', 'p'), ('x', 'q'), ('y', 'p'), ('y', None)]), st.floats(0, 50)))
    def test_PR_pressures(self, u, turns, d):
        # PR-1/PR-2: receiving state is a sub-average of onward states; pressures in [0, u].
        down = downstream_state(turns, d)
        for link, value in down.items():
            onward = [v for (a, _), v in d.items() if a == link] + [0.]
            self.assertLessEqual(value, (1 + 1e-8) * max(onward) + 1e-12)
            self.assertGreaterEqual(value, 0)
        p = pressures(u, turns, MS, downstream_weights=d)
        for m in MS:
            self.assertTrue(0 <= p[m] <= u.get(m, 0.))

    def test_PR4_turns_over_one_rejected(self):
        with self.assertRaises(ValueError):
            downstream_state({('x', 'p'): 0.6, ('x', 'q'): 0.5}, {})

    @settings(**FAST)
    @given(vehicles(), st.sampled_from(['q', 'q-halt', 'pw', 'cv-mp']), st.sampled_from(['both', 'upstream']),
           st.booleans(), st.one_of(st.none(), st.just(frozenset({'CV'}))))
    def test_MS_states(self, vs, method, scope, weighted, types):
        weight = (lambda v: 2.0 if v.type_id == 'CV' else 0.5) if weighted else None
        u, d = state_pair(vs, method, types, vehicle_weight=weight, vehicle_weight_scope=scope)
        # MS-1: finite, nonnegative, only nonterminal movements.
        for side in (u, d):
            self.assertTrue(all(math.isfinite(x) and x >= 0 and m[1] is not None for m, x in side.items()))
        # MS-2: the (u, u) shortcut equals computing each side separately.
        su = movement_states(vs, method, types, vehicle_weight=weight)
        sd = movement_states(vs, method, types, side='downstream',
                             vehicle_weight=weight if scope == 'both' else None)
        self.assertEqual((u, d), (su, sd))
        # PR-3: PW upstream + downstream weights of each vehicle sum to 1 (unweighted).
        if method == 'pw' and not weighted:
            count = {}
            for v in vs:
                if v.pressure_eligible and v.movement[1] is not None and (types is None or v.type_id in types):
                    count[v.movement] = count.get(v.movement, 0) + 1
            for m, n in count.items():
                self.assertAlmostEqual(u.get(m, 0.) + d.get(m, 0.), n, places=9)


def _waiting_vehicle_run(**kw):
    """One queued vehicle on the movement of phase 1; current phase 0 has no demand."""
    from test_control_window import NativeAPI
    a = NativeAPI(origin=0., initial=0)
    a.positions = {'v1': ('Tc_0', 50., ['Tc', 'Td'], 0)}
    c = MPController(topology='edge', pressure='q', transit_stop_aware=False, decision_interval=15., **kw)
    c.initialize(a)
    a.tick(c, 300)
    return c


class LivenessCounterexample(unittest.TestCase):
    def test_LV0_default_loss_serves_queue(self):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            c = _waiting_vehicle_run()
        self.assertIn(1, {r['phase'] for r in c.records})

    @unittest.expectedFailure
    def test_LV1_loss_at_least_interval_never_serves_queue(self):
        # COUNTEREXAMPLE VT-8/SP-4: switching_loss (or selection_loss) >= the decision
        # interval is accepted, the switching discount is 0, every switch scores 0 and the
        # tie rule keeps the zero-pressure current phase: a waiting vehicle is never served.
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            c = _waiting_vehicle_run(switching_loss=15.)
        self.assertIn(1, {r['phase'] for r in c.records})


if __name__ == '__main__':
    unittest.main()
