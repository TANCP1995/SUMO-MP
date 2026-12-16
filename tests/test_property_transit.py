"""Property-based regressions for transit eligibility (issue #5, aa10b4f, 2699a5d). No SUMO required."""
import contextlib
import io
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import warnings

from sumo_mp import MPController, TransitPolicy, cli
from sumo_mp.core import VehicleState

from _property_support import examples, given, requires_hypothesis, st

try:
    import numpy as np
except ImportError:  # numpy comes with the vt extra
    np = None


def evaluate(policy, distance=100.0):
    """Evaluate one bus `distance` metres before link index 2 of TLS, with no scheduled stop."""
    vehicle = SimpleNamespace(getNextTLS=lambda vid: [('TLS', 2, distance, 'r')], getLaneID=lambda vid: 'a_0',
                              getStopState=lambda vid: 0, getStops=lambda vid: [], getSpeed=lambda vid: 5.0,
                              getPersonNumber=lambda vid: 20)
    api = SimpleNamespace(vehicle=vehicle, lane=SimpleNamespace(getMaxSpeed=lambda lane: 13.9))
    bus = VehicleState(('a', 'b'), 60.0, 0.0, 0.3, 'bus', 10.0, 100.0, 'bus0', 'bus', 20, True)
    return policy.evaluate(api, bus, 100.0, SimpleNamespace(joins={}), {'TLS': {2}})


def callback_beta(value):
    return evaluate(TransitPolicy(lambda ctx: value)).beta


bits = st.sampled_from([0, 1])
NUMPY_REAL = ([] if np is None else
              [np.bool_, np.int8, np.int16, np.int32, np.int64, np.uint8, np.uint16, np.uint32, np.uint64,
               np.float16, np.float32, np.float64, np.longdouble])
binary_real_scalars = st.one_of(
    bits.map(bool), bits, bits.map(float), st.just(-0.0),
    *([st.tuples(st.sampled_from(NUMPY_REAL), bits).map(lambda t: t[0](t[1]))] if np is not None else []))

non_binary_reals = st.one_of(st.integers().filter(lambda x: x not in (0, 1)),
                             st.floats(allow_nan=True, allow_infinity=True).filter(lambda x: x not in (0, 1)))
python_non_scalars = st.one_of(
    st.none(), st.text(max_size=2), st.binary(max_size=2), bits.map(lambda b: complex(b, 0)),
    bits.map(lambda b: [b]), bits.map(lambda b: (b,)))
numpy_non_scalars = st.nothing() if np is None else st.one_of(
    # Arrays of any shape holding binary values, including 0-d and one-element arrays.
    st.tuples(st.sampled_from(NUMPY_REAL), st.lists(st.integers(0, 2), max_size=3), bits).map(
        lambda t: np.full(t[1], t[2], dtype=t[0])),
    st.tuples(st.sampled_from([np.complex64, np.complex128]), bits).map(lambda t: t[0](t[1])),
    bits.map(lambda b: np.timedelta64(b, 's')),
    st.tuples(st.sampled_from(NUMPY_REAL[1:]), st.integers(2, 100)).map(lambda t: t[0](t[1])))


@st.composite
def transit_options(draw, callbacks=False):
    """A valid set of explicit MPController transit options (possibly empty)."""
    options = {}
    distance = draw(st.sampled_from(['omitted', 'decision-horizon', 'none', 'fixed', 'implied-fixed']))
    limit = st.floats(0.0, 500.0)
    if distance in ('decision-horizon', 'none'):
        options['transit_distance_mode'] = distance
    elif distance == 'fixed':
        options.update(transit_distance_mode='fixed', transit_max_distance=draw(limit))
    elif distance == 'implied-fixed':
        options['transit_max_distance'] = draw(limit)
    if draw(st.booleans()):  # the documented default 1.0 is drawn first and shrunk to
        options['transit_distance_factor'] = draw(st.one_of(st.just(1.0), st.floats(0.1, 5.0)))
    if draw(st.booleans()):
        options['transit_departure_lead_time'] = draw(st.one_of(st.just(0.0), st.floats(0.0, 60.0)))
    if draw(st.booleans()):
        options['transit_lookahead_seconds'] = draw(st.floats(1.0, 60.0))
    eligibility = draw(st.sampled_from([None, 'after-stop'] + (['callback'] if callbacks else [])))
    if eligibility == 'callback':
        options['transit_eligibility'] = lambda ctx: ctx.default_beta
    elif eligibility is not None:
        options['transit_eligibility'] = eligibility
    return options


def expected_mode(options):
    if 'transit_distance_mode' in options:
        return options['transit_distance_mode']
    return 'fixed' if 'transit_max_distance' in options else 'decision-horizon'


def quiet_controller(sumocfg='scenario.sumocfg', **options):
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        return MPController(sumocfg, **options)


CLI_OPTIONS = {'transit_distance_mode': '--transit-distance-mode', 'transit_max_distance': '--transit-max-distance',
               'transit_distance_factor': '--transit-distance-factor',
               'transit_departure_lead_time': '--transit-departure-lead-time',
               'transit_lookahead_seconds': '--transit-lookahead-seconds', 'transit_eligibility': '--transit-eligibility'}


@requires_hypothesis
class CallbackResultProperties(unittest.TestCase):
    @examples(150)
    @given(binary_real_scalars)
    def test_every_binary_real_scalar_is_accepted(self, value):
        """aa10b4f (#5.1): a callback returning any Python or NumPy real scalar equal to 0 or 1 yields bool(value)."""
        self.assertIs(callback_beta(value), bool(value))

    @examples(200)
    @given(st.one_of(non_binary_reals, python_non_scalars, numpy_non_scalars))
    def test_every_other_result_is_rejected(self, value):
        """2699a5d: arrays (of any shape), complex values, non-numbers and non-binary reals are rejected."""
        with self.assertRaisesRegex(ValueError, 'must return 0 or 1'):
            callback_beta(value)


@requires_hypothesis
class ActivationProperties(unittest.TestCase):
    @examples(150)
    @given(transit_options())
    def test_any_explicit_option_activates_the_policy_with_its_value(self, options):
        """aa10b4f (#5.2): the policy is active iff some transit option is given, whatever its value;
        given values are used, omitted ones take the documented defaults."""
        controller = quiet_controller(**options)
        policy = controller.transit_policy
        if not options:
            self.assertIsNone(policy)
            return
        self.assertIsNotNone(policy, options)
        self.assertEqual(policy.distance_mode, expected_mode(options))
        self.assertEqual(policy.max_distance, options.get('transit_max_distance'))
        self.assertEqual(policy.distance_factor, options.get('transit_distance_factor', 1.0))
        self.assertEqual(policy.departure_lead_time, options.get('transit_departure_lead_time', 0.0))
        self.assertEqual(policy.lookahead, options.get('transit_lookahead_seconds', controller.decision_interval))

    @examples(60)
    @given(transit_options())
    def test_cli_activates_the_policy_iff_an_option_is_given(self, options):
        """aa10b4f (#5.2): on the command line, the policy is active iff a transit option is given."""
        argv = ['input.sumocfg', '--quiet']
        for name, value in options.items():
            argv += [CLI_OPTIONS[name], str(value)]
        with patch.object(cli, 'preflight', side_effect=lambda **kw: kw['binary']), \
                patch.object(cli, 'MPController') as mock, contextlib.redirect_stdout(io.StringIO()):
            cli.main(argv)
        call = mock.call_args
        for name in CLI_OPTIONS:
            self.assertEqual(call.kwargs[name], options.get(name), name)
        policy = quiet_controller(*call.args, **call.kwargs).transit_policy
        self.assertEqual(policy is not None, bool(options), options)

    @examples(100)
    @given(st.floats(0.0, 500.0), st.floats(0.0, 1000.0), st.sampled_from(['after-stop', 'callback']))
    def test_max_distance_alone_means_fixed_mode(self, limit, distance, eligibility):
        """aa10b4f (#5.3): TransitPolicy(max_distance=d) is the explicit fixed-distance policy for every d."""
        eligibility = (lambda ctx: ctx.default_beta) if eligibility == 'callback' else eligibility
        implied = TransitPolicy(eligibility, max_distance=limit)
        explicit = TransitPolicy(eligibility, distance_mode='fixed', max_distance=limit)
        self.assertEqual((implied.distance_mode, implied.max_distance), ('fixed', limit))
        self.assertEqual(evaluate(implied, distance).beta, evaluate(explicit, distance).beta)

    @examples(150)
    @given(transit_options(callbacks=True), st.booleans())
    def test_warning_iff_an_explicit_option_has_no_effect(self, options, stop_aware):
        """aa10b4f (#5 minor): a UserWarning names exactly the given options that cannot change the result."""
        mode = expected_mode(options)
        ignored = set()
        if options and mode != 'decision-horizon':
            if 'transit_distance_factor' in options:
                ignored.add('transit_distance_factor')
            if 'transit_lookahead_seconds' in options and not callable(options.get('transit_eligibility')):
                ignored.add('transit_lookahead_seconds')
        if options.get('transit_departure_lead_time', 0.0) > 0 and not stop_aware:
            ignored.add('transit_departure_lead_time')
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter('always')
            MPController('scenario.sumocfg', transit_stop_aware=stop_aware, **options)
        messages = ' '.join(str(w.message) for w in caught if issubclass(w.category, UserWarning))
        named = {name for name in CLI_OPTIONS if name in messages}
        self.assertEqual(named, ignored, messages)


if __name__ == '__main__':
    unittest.main()
