"""Property-based regressions for signal execution and signal diagnostics. No SUMO required."""
from types import SimpleNamespace as NS
import unittest
import warnings

from sumo_mp import MPController
from sumo_mp.performance import Profile

from _property_support import examples, given, requires_hypothesis, st
from test_control_window import NativeAPI, alternate

GREEN = 'Gg'


def withdrawn(old, new):
    """Signal indices whose service permission ends with the change old -> new."""
    return [i for i, (a, b) in enumerate(zip(old, new))
            if (a in GREEN and b not in GREEN) or (a == 's' and b != 's')]


def native_program(first, second, yellow, red):
    """A native cycle first -> second -> first, with yellow and all-red stages where a permission ends."""
    phases = []
    for old, new in ((first, second), (second, first)):
        phases.append((old, 10.))
        if withdrawn(old, new):
            # Native clearance stages are never approved green states; fixed clearance ignores their content.
            phases.append((''.join('y' if c in GREEN else 'r' for c in old), yellow))
            if red > 0:
                phases.append(('r' * len(old), red))
    return phases


def run_switch(first, second, yellow, red):
    """Switch first -> second at t = 0; return the clearance writes and the final (time, state) write.

    The next decision is at t = 15 s, so every write up to yellow + all-red belongs to this switch.
    """
    api = NativeAPI(origin=0, initial=0)
    api.phases = tuple(NS(state=s, duration=d, minDur=-1.) for s, d in native_program(first, second, yellow, red))
    api.logic['T'].phases = api.phases
    api.switch['T'] = api.phases[0].duration
    api.state['T'] = api.phases[0].state
    width = len(first)
    # One physical connection per signal index.
    api.groups = {'T': tuple(((f'a{i}_0', f'b{i}_0', ''),) for i in range(width))}
    api.lane.getIDList = lambda: [f'{x}{i}_0' for i in range(width) for x in 'ab']
    controller = MPController(topology='edge', pressure='q', transit_stop_aware=False, phase_filters=(alternate,),
                              yellow_time=yellow, all_red_time=red)
    with warnings.catch_warnings():
        # Mock lanes have no conflict data; the capacity model warns and uses its fallback.
        warnings.simplefilter('ignore', RuntimeWarning)
        controller.initialize(api)
    api.tick(controller, yellow + red)
    writes = [(t, s) for t, tls, kind, s in api.calls if kind == 'state']
    assert writes[0] == (0, first) and writes[-1][1] == second, writes
    return writes[1:-1], writes[-1]


@st.composite
def phase_pairs(draw):
    """Two different approved green states of one signal (each index G, g, r or s)."""
    width = draw(st.integers(2, 5))
    state = st.text(alphabet='Ggrs', min_size=width, max_size=width)
    first = draw(state.filter(lambda s: any(c in GREEN for c in s)))
    second = draw(state.filter(lambda s: any(c in GREEN for c in s) and s != first))
    return first, second


@requires_hypothesis
class DepartureClearanceProperties(unittest.TestCase):
    @examples(80)
    @given(phase_pairs(), st.sampled_from([2., 3., 4.]), st.sampled_from([0., 1., 2.]))
    def test_clearance_keeps_overlapping_green_and_opens_nothing(self, pair, yellow, red):
        """3b62103: during clearance every index green in both phases stays green with its old priority,
        and no index gains a permission it lacks in either phase."""
        first, second = pair
        clearance, _ = run_switch(first, second, yellow, red)
        for _, state in clearance:
            for i, (old, shown, new) in enumerate(zip(first, state, second)):
                if old in GREEN and new in GREEN:
                    self.assertEqual(shown, old, f'index {i} interrupted: {first} -> {state} -> {second}')
                elif shown in GREEN + 's':
                    self.assertEqual((old, new), (shown, shown), f'index {i} opened: {first} -> {state} -> {second}')

    @examples(80)
    @given(phase_pairs(), st.sampled_from([2., 3., 4.]), st.sampled_from([0., 1., 2.]))
    def test_switch_without_withdrawn_permission_is_direct(self, pair, yellow, red):
        """3b62103: a change that withdraws no permission (e.g. only G <-> g) shows no yellow or red stage;
        any other change clears for exactly yellow + all-red."""
        first, second = pair
        clearance, (arrival, _) = run_switch(first, second, yellow, red)
        if not withdrawn(first, second):
            self.assertEqual(clearance, [], f'{first} -> {second}')
            self.assertEqual(arrival, 0)
        else:
            self.assertTrue(clearance)
            self.assertEqual(arrival, yellow + red)


class _Ordered(set):
    """A set that iterates in a given order, like a set under another PYTHONHASHSEED."""
    def __init__(self, items, order):
        super().__init__(items)
        self.order = order

    def __iter__(self):
        return iter(self.order)


movement_sets = st.sets(st.tuples(st.sampled_from('abcxyz'), st.sampled_from('abcxyz')), min_size=1, max_size=8)


@requires_hypothesis
class SignalDiagnosticsProperties(unittest.TestCase):
    @examples(100)
    @given(movement_sets.flatmap(lambda s: st.tuples(st.just(s), st.permutations(sorted(s)))))
    def test_served_movements_do_not_depend_on_iteration_order(self, case):
        """4c383ab: the served movements written to signals.jsonl are the sorted set, whatever its iteration order."""
        movements, order = case
        rows = []
        fake = NS(profile=Profile(None),
                  api=NS(trafficlight=NS(setRedYellowGreenState=lambda tls, state: None)),
                  sink=NS(enabled=lambda group: True, emit=lambda group, row, time, tls: rows.append(row)))
        signal = NS(deployed_state='', movements=tuple(sorted(movements)), red_since={})
        MPController._apply(fake, 'T', signal, 'G' * len(movements), 0.0, _Ordered(movements, order))
        self.assertEqual(rows[0]['served'], tuple(sorted(movements)))
        self.assertEqual(signal.red_since, {m: None for m in movements})


if __name__ == '__main__':
    unittest.main()
