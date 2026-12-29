"""Property tests tying the z3 models in validation/invariants/timing_z3.py to
the real float functions in sumo_mp/timing.py and sumo_mp/clearance.py.
Row identifiers (VT-1, SI-4, ...) refer to validation/invariants/README.md.
"""
import math
import unittest

try:
    from hypothesis import given, settings, assume, HealthCheck, strategies as st
except ImportError:  # pragma: no cover - the tests below are skipped
    # Stubs absorb strategy construction at import time, so the module still loads.
    from _property_support import assume, given, settings, st  # noqa: F401
    HealthCheck = ()
    HYPOTHESIS = False
else:
    HYPOTHESIS = True
try:
    import scipy  # noqa: F401
except ImportError:  # pragma: no cover
    scipy = None

from sumo_mp.core import Phase
from sumo_mp.clearance import Clearance, clearance_floor
from sumo_mp.timing import (effective_loss, fixed_interval, planned_grid_bounds, variable_interval,
                            storage_interval, local_load, PreparedLoad)

FAST = dict(derandomize=True, deadline=None, max_examples=150,
            suppress_health_check=list(HealthCheck) if HYPOTHESIS else ())
SLOW = dict(FAST, max_examples=40)
STEPS = (0.1, 0.2, 0.25, 0.5, 1.0, 2.0)


def on_grid(x, grid):
    return abs(x / grid - round(x / grid)) <= 1e-9


if True:  # strategies are stubs without Hypothesis
    lattice = st.fixed_dictionaries(dict(step=st.sampled_from(STEPS), gk=st.integers(1, 5),
                                         a=st.integers(1, 80), extra=st.integers(0, 120)))
    reals = st.floats(0, 200, allow_nan=False)
    rho_s = st.one_of(st.floats(0, 3, allow_nan=False), st.just(math.inf))


def bounds_of(lat):
    step, grid = lat['step'], lat['step'] * lat['gk']
    mn, mx = lat['a'] * step, (lat['a'] + lat['extra']) * step
    return step, grid, mn, mx


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class TimingInvariants(unittest.TestCase):

    @settings(**FAST)
    @given(st.floats(0, 100, allow_nan=False), st.floats(0, 100, allow_nan=False))
    def test_EL1_effective_loss(self, y, r):
        v = effective_loss(y, r)
        self.assertTrue(math.isfinite(v) and 0 <= v <= y + r)

    @settings(**FAST)
    @given(st.floats(1e-3, 500, allow_nan=False), st.sampled_from(STEPS))
    def test_FIX1_fixed_interval(self, seconds, step):
        v = fixed_interval(seconds, step).interval
        self.assertTrue(on_grid(v, step))
        self.assertGreaterEqual(v, seconds - 1e-9 * step)
        self.assertLess(v, seconds + step)

    @settings(**FAST)
    @given(lattice)
    def test_PGB1_planned_grid_bounds(self, lat):
        step, grid, mn, mx = bounds_of(lat)
        try:
            lo, up = planned_grid_bounds(mn, mx, step, grid)
        except ValueError:
            assume(False)
        self.assertTrue(on_grid(lo, grid) and on_grid(up, grid))
        self.assertTrue(mn - 1e-9 <= lo <= up <= mx + 1e-9)
        self.assertLess(lo - mn, grid + 1e-9)
        self.assertLess(mx - up, grid + 1e-9)

    @settings(**FAST)
    @given(lattice, rho_s, rho_s, reals, reals, st.floats(1.0001, 2), st.floats(0, 0.99))
    def test_VT_variable_interval(self, lat, rho1, rho2, loss1, loss2, kappa, rho_max):
        step, grid, mn, mx = bounds_of(lat)
        try:
            lo, up = planned_grid_bounds(mn, mx, step, grid)
        except ValueError:
            assume(False)
        rho1, rho2 = sorted((rho1, rho2))
        loss1, loss2 = sorted((loss1, loss2))
        f = lambda rho, loss: variable_interval(rho, loss, kappa, mn, mx, step, rho_max=rho_max, interval_grid=grid)
        d = f(rho1, loss1)
        # VT-1: bounds and grid.
        self.assertTrue(lo <= d.interval <= up and on_grid(d.interval, grid))
        # VT-2/VT-3: monotone in rho and in loss.
        self.assertLessEqual(d.interval, f(rho2, loss1).interval)
        self.assertLessEqual(d.interval, f(rho1, loss2).interval)
        raw = kappa * loss1 / (1 - min(rho1, rho_max))
        self.assertEqual(d.capped, rho1 > rho_max or raw > up)
        if not d.capped:
            # VT-4 and VT-6.
            self.assertGreaterEqual(d.interval, raw - 1e-9 * grid)
            self.assertGreaterEqual(d.slack, -1e-9 * grid)

    @settings(**FAST)
    @given(lattice, st.integers(0, 10), st.integers(0, 10), st.integers(1, 10))
    def test_CF1_clearance_floor(self, lat, y, r, f):
        step, grid, mn, mx = bounds_of(lat)
        c = Clearance(y * step, r * step)
        floor = clearance_floor(mn, c, f * step, grid)
        self.assertGreaterEqual(floor, mn)
        try:
            lo, _ = planned_grid_bounds(floor, mx, step, grid)
        except ValueError:
            assume(False)  # rejected at initialize ('VT maximum interval too short')
        self.assertGreaterEqual(lo, c.total + f * step - 1e-9)

    @settings(**FAST)
    @given(lattice, st.integers(1, 40), reals,
           st.lists(st.tuples(st.floats(0.05, 2), st.floats(1, 60), st.floats(0, 80)), min_size=1, max_size=3),
           st.floats(0.1, 1))
    def test_SI_storage_interval(self, lat, p, loss, links, factor):
        step, grid, mn, _ = bounds_of(lat)
        planned = p * grid
        assume(mn <= planned)
        service = {(f'u{i}', f'b{i}'): rate for i, (rate, _, _) in enumerate(links)}
        caps = {f'b{i}': k for i, (_, k, _) in enumerate(links)}
        occ = {f'b{i}': n for i, (_, _, n) in enumerate(links)}
        d = storage_interval(Phase('G', service), planned, loss, caps, occ, factor=factor, step=step,
                             minimum=mn, interval_grid=grid)
        legal = math.ceil(mn / grid - 1e-10) * grid
        # SI-1
        self.assertTrue(legal - 1e-9 <= d.interval <= planned + 1e-9 and on_grid(d.interval, grid))
        spaces = {b: max(0., factor * caps[b] - occ[b]) for b in caps}
        if not d.infeasible:
            # SI-2: every link receives at most its space (to rounding).
            for (_, b), rate in service.items():
                self.assertLessEqual(rate * max(0., d.interval - loss), spaces[b] + rate * 1e-9 * grid + 1e-9)
            self.assertLessEqual(d.excess, 1e-6)
            # SI-3: the shortening is minimal.
            if d.constrained:
                self.assertGreater(d.interval + grid, d.limit)

    @unittest.expectedFailure
    def test_SI4_unconstrained_means_planned_counterexample(self):
        # COUNTEREXAMPLE SI-4: a limit within 1e-8 s below the planned interval is reported
        # as not constrained, but the interval is floored a whole grid step below planned.
        d = storage_interval(Phase('G', {('a', 'b'): 1.0}), 10.0, 0.0, {'b': 10.0}, {'b': 5e-9}, factor=1.0)
        self.assertEqual((d.interval, d.constrained), (9.0, False))  # what the code returns
        self.assertTrue(d.constrained or d.interval == 10.0)          # the invariant: fails

    @unittest.skipIf(scipy is None, 'scipy is not installed')
    @settings(**SLOW)
    @given(st.lists(st.lists(st.floats(0.05, 1), min_size=3, max_size=3), min_size=1, max_size=3),
           st.lists(st.one_of(st.just(0.), st.floats(0, 0.5)), min_size=3, max_size=3),
           st.floats(1.01, 3))
    def test_LL_local_load(self, rows, offered, scale):
        ms = [('a', 'x'), ('b', 'y'), ('c', 'z')]
        phases = tuple(Phase('G', {m: r for m, r in zip(ms, row)}) for row in rows)
        off = dict(zip(ms, offered))
        rho = local_load(phases, off)
        # LL-1: the cached solver gives exactly the same value, also on a cache hit.
        prepared = PreparedLoad(phases)
        self.assertEqual(prepared(off), rho)
        self.assertEqual(prepared(dict(off)), rho)
        # LL-2: bounds max_m f_m/max_p s_pm <= rho <= sum_m f_m/max_p s_pm.
        best = {m: max(p.service[m] for p in phases) for m in ms}
        lower = max(off[m] / best[m] for m in ms)
        upper = sum(off[m] / best[m] for m in ms)
        # HiGHS feasibility tolerance (~1e-7): absolute slack of 1e-6 in phase-time fraction.
        self.assertGreaterEqual(rho, lower - 1e-6)
        self.assertLessEqual(rho, upper + 1e-6)
        # LL-3: homogeneous of degree 1 and monotone.
        self.assertAlmostEqual(local_load(phases, {m: v * scale for m, v in off.items()}), rho * scale, delta=1e-5)
        self.assertGreaterEqual(local_load(phases, {m: v + 0.01 for m, v in off.items()}), rho - 1e-6)

    def test_LL4_unserved_demand_is_infinite_load(self):
        phases = (Phase('G', {('a', 'x'): 0.5}),)
        self.assertEqual(local_load(phases, {('b', 'y'): 0.1}), math.inf) if scipy else None
        # VT then caps rho at rho_max and flags the decision as capped.
        d = variable_interval(math.inf, 3.5, 1.6, 5, 60, 1.0)
        self.assertTrue(d.capped and d.rho_used == 0.9 and d.slack == -math.inf)


if __name__ == '__main__':
    unittest.main()
