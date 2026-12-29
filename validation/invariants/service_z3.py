"""z3 models of sumo_mp/effective_service.py: DischargeFeedback.rate recovery
and the shared receiving-space cap in corrected_rates.

Abstraction: floats as exact reals. The receiving cap is modelled with three
connections into one target lane; the argument does not depend on the count
(tests/test_invariants_estimation.py checks the real function).

Run: python validation/invariants/service_z3.py
"""
import z3
from _z3check import check, zmax, zmin, finish

ZERO, ONE = z3.RealVal(0), z3.RealVal(1)

rate, nominal, age, recovery, age2 = z3.Reals('rate nominal age recovery age2')


def recovered(a):
    return zmin(nominal, rate + zmin(ONE, a / recovery) * zmax(ZERO, nominal - rate))


fb_pre = [rate >= 0, nominal >= 0, recovery > 0, age >= 0]
check('FB-1', 'DischargeFeedback.rate is in [min(feedback, nominal), nominal]',
      fb_pre, z3.And(recovered(age) <= nominal, recovered(age) >= zmin(rate, nominal)))
check('FB-2', 'DischargeFeedback.rate recovers monotonically with age and equals nominal at age >= recovery',
      fb_pre + [age <= age2], z3.And(recovered(age) <= recovered(age2),
                                     z3.Implies(age >= recovery, recovered(age) == nominal)))
n_, g_, c_ = z3.Reals('passed green nominal_c')
check('FB-3', 'a new full-observation estimate min(c, n/g) never exceeds the nominal rate (g >= min_green > 0)',
      [n_ >= 0, g_ > 0, c_ >= 0], zmin(c_, n_ / g_) <= c_)

# corrected_rates: one target lane, three incoming connections.
val = z3.Reals('value0 value1 value2')
gt = z3.Reals('green0 green1 green2')
space = z3.Real('space')
total = z3.Sum([a * b for a, b in zip(val, gt)])
scale = z3.If(total > 0, zmin(ONE, space / total), ONE)
rc_pre = [x >= 0 for x in val + gt] + [space >= 0]
check('RC-1', 'corrected_rates: scaled inflow sum(value*green*scale) into a target lane == min(inflow, space)',
      rc_pre, z3.Implies(total > 0, z3.Sum([a * b * scale for a, b in zip(val, gt)]) == zmin(total, space)))
check('RC-2', 'corrected_rates: every effective rate is in [0, its unscaled value] (scale in [0, 1])',
      rc_pre, z3.And(*[z3.And(a * scale >= 0, a * scale <= a) for a in val]))

finish()
