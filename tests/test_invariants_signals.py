"""Property tests of the executed signal sequence (mock simulator, no SUMO).

Random approved green sets, clearance durations, scopes, timescales, green
limits and a random phase choice at every decision. The displayed state
timeline (the last state written at each simulation step) is checked against
the safety and timing invariants listed in validation/invariants/README.md
(rows SIG-1 to SIG-7).
"""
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

from sumo_mp import MPController

if True:  # strategies are stubs without Hypothesis
    from test_inherited_clearance import api

SETTINGS = dict(derandomize=True, deadline=None, max_examples=60,
                suppress_health_check=list(HealthCheck) if HYPOTHESIS else ())
HORIZON = 70


def _yellow_of(state):
    return ''.join('y' if c in 'Gg' else 'r' for c in state)


def _native(greens, clearances):
    """Native program: every approved green followed by its own yellow and full-red stages."""
    phases = []
    for g, (y, r) in zip(greens, clearances):
        phases.append((g, 10))
        if y:
            phases.append((_yellow_of(g), y))
        if r:
            phases.append(('r' * len(g), r))
    return phases


def _build(greens, clearances):
    a = api(_native(greens, clearances))
    width = len(greens[0])
    a.groups = {'T': tuple(((f'a{i}_0', f'b{i}_0', ''),) for i in range(width))}
    a.lane.getIDList = lambda: [f'{x}{i}_0' for i in range(width) for x in ('a', 'b')]
    return a


if True:  # strategies are stubs without Hypothesis
    green_state = st.text(alphabet='rGgs', min_size=3, max_size=3).filter(
        lambda s: any(c in 'Gg' for c in s))
    scenario = st.fixed_dictionaries(dict(
        greens=st.lists(green_state, min_size=2, max_size=4, unique=True),
        clearances=st.lists(st.tuples(st.integers(1, 4), st.integers(0, 3)), min_size=4, max_size=4),
        mode=st.sampled_from(['fixed', 'inherit']),
        scope=st.sampled_from(['departing', 'intersection']),
        timescale=st.sampled_from(['fixed', 'variable']),
        interval=st.integers(4, 14),
        min_green=st.integers(1, 6),
        max_green=st.one_of(st.none(), st.integers(6, 20)),
        policy=st.sampled_from(['decision', 'strict-green']),
        choices=st.lists(st.integers(0, 3), min_size=1, max_size=40),
    ))


def _run(sc):
    greens = sc['greens']
    clear = sc['clearances'][:len(greens)]
    a = _build(greens, clear)
    picks = iter(sc['choices'] * 50)

    def chooser(ctx):
        cands = tuple(ctx.candidates)
        return (cands[next(picks) % len(cands)],)

    kw = dict(topology='edge', pressure='q', transit_stop_aware=False, phase_filters=(chooser,),
              clearance_mode=sc['mode'], clearance_scope=sc['scope'], timescale=sc['timescale'],
              min_green_time=float(sc['min_green']), constraint_policy=sc['policy'])
    if sc['max_green'] is not None:
        kw['max_green_time'] = float(sc['max_green'])
    if sc['mode'] == 'fixed':
        kw.update(yellow_time=float(clear[0][0]), all_red_time=float(clear[0][1]))
    if sc['timescale'] == 'fixed':
        kw['decision_interval'] = float(sc['interval'])
    else:
        kw.update(min_interval=float(sc['interval']), max_interval=float(sc['interval'] + 10),
                  storage_mode='link', storage_correction=False)
    try:
        c = MPController(**kw)
        c.initialize(a)
    except ValueError:
        return None  # configuration rejected before any signal write: not a run
    a.tick(c, HORIZON)
    return a, c, greens, clear, kw


def _timeline(a):
    shown, last = {}, None
    for t, _, kind, s in a.calls:
        if kind == 'state':
            shown[int(round(t))] = s
    out = []
    for t in range(0, HORIZON + 1):
        last = shown.get(t, last)
        out.append(last)
    return out


@unittest.skipIf(not HYPOTHESIS, 'hypothesis is not installed')
class SignalSequenceInvariants(unittest.TestCase):

    @settings(**SETTINGS)
    @given(scenario)
    def test_signal_sequence(self, sc):
        run = _run(sc)
        assume(run is not None)
        a, c, greens, clear, kw = run
        s = c.signals['T']
        phases = [p.state for p in s.phases]
        line = _timeline(a)
        self.assertIsNotNone(line[0])
        fixed_y, fixed_r = (clear[0] if kw['clearance_mode'] == 'fixed' else (None, None))

        def clearance(i):
            if kw['clearance_mode'] == 'fixed':
                return fixed_y, fixed_r
            return s.clearances[i].yellow, s.clearances[i].all_red

        # SIG-1: a G/g indication is only ever followed by G/g or y.
        for t in range(HORIZON):
            for i, (x, z) in enumerate(zip(line[t], line[t + 1])):
                if x in 'Gg':
                    self.assertIn(z, 'Ggy', (t, line[t], line[t + 1]))

        records = c.records
        green_active = c.green.active
        for k, r in enumerate(records):
            t, old, new = int(round(r['time'])), r['old_phase'], r['phase']
            nxt = int(round(records[k + 1]['time'])) if k + 1 < len(records) else None
            if new == old:
                continue
            direct = r.get('direct_transition', False)
            o, n = phases[old], phases[new]
            if direct:
                # SIG-2: a direct change withdraws no G/g.
                self.assertTrue(all(b in 'Gg' for a_, b in zip(o, n) if a_ in 'Gg'))
                continue
            y, red = clearance(old)
            start = t + int(y) + int(red)
            if start <= HORIZON:
                # SIG-3: the target green appears exactly after yellow + all-red.
                self.assertEqual(line[start], n, (r, line[t:start + 1]))
            for u in range(t, min(start, HORIZON + 1)):
                shown = line[u]
                for i, ch in enumerate(shown):
                    # SIG-4: no indication opens during clearance; kept ones are unchanged.
                    if ch in 'Ggs':
                        self.assertEqual(ch, o[i], (r, u, shown))
                        self.assertIn(n[i], 'Ggs', (r, u, shown))
                    # SIG-5: every withdrawn G/g shows yellow for the whole yellow stage.
                    if u < t + y and o[i] in 'Gg' and not (n[i] in 'Gg' and ch in 'Gg'):
                        self.assertEqual(ch, 'y', (r, u, shown))
                    if t + y <= u and ch == 'y':
                        self.fail(('yellow after yellow stage', r, u, shown))
            # SIG-6: the next decision leaves at least one green step after clearance.
            if nxt is not None:
                self.assertGreaterEqual(nxt - start, 1, (r, records[k + 1]))
        # SIG-7: green limits at every decision.
        for r in records:
            if green_active and 'green_elapsed' in r and r['green_elapsed'] is not None:
                lim = c.green.limits('T', r['old_phase'])
                if r['phase'] != r['old_phase']:
                    self.assertGreaterEqual(r['green_elapsed'], lim.minimum - 1e-8, r)
                elif lim.maximum is not None:
                    self.assertLess(r['green_elapsed'], lim.maximum - 1e-8 + 1e-9, r)
                    if kw['constraint_policy'] == 'strict-green':
                        self.assertLessEqual(r['green_elapsed'] + r['interval'], lim.maximum + 1e-8, r)


if __name__ == '__main__':
    unittest.main()
