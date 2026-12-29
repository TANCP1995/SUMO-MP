"""z3 models of sumo_mp/green.py (GreenConstraint.interval) and
sumo_mp/control_window.py (NativeSignal.remaining_green / remaining_on_restore).

Abstraction: floats as exact reals; tolerances (1e-8) modelled exactly. Times
the controller keeps on the step lattice (now, green_since, limits, clearance)
are integers of steps; the step is symbolic (> 1e-7 s).

Run: python validation/invariants/green_window_z3.py
"""
import z3
from _z3check import check, ceil_int, zmax, zmin, finish

E8 = z3.RealVal('1/100000000')
step = z3.Real('step')
n, m, x, c, pk = z3.Ints('now_steps green_since_steps max_steps clearance_steps planned_steps')
sec = lambda k: z3.ToReal(k) * step
now, gs, mx, C, P = sec(n), sec(m), sec(x), sec(c), sec(pk)
base = [step > z3.RealVal('1/10000000'), x >= 1, c >= 0, m <= n, m >= 0]

# GreenConstraint.interval, policy strict-green.
switch_result = zmin(P, zmax(z3.RealVal(0), now + C + mx - now))
check('GC-1', 'strict-green switch: min(planned, clearance + max_green) >= clearance + step, so the '
      "'green deadline conflicts with physical clearance' error is unreachable for a switch",
      base + [P >= C + step], switch_result >= C + step)

hold_result = zmin(P, zmax(z3.RealVal(0), gs + mx - now))
check('GC-2', 'strict-green hold (allowed only while elapsed < max - 1e-8): result >= one step, the next decision is '
      'in the future and never later than green_since + max',
      base + [P >= step, now - gs < mx - E8],
      z3.And(hold_result >= step, now + hold_result <= gs + mx))

# Without step alignment of green_since (e.g. a native age that is not a step multiple).
g_real = z3.Real('green_since')
hold_free = zmin(P, zmax(z3.RealVal(0), g_real + mx - now))
check('GC-3', 'hold result >= one step also when green_since is off the step lattice',
      base + [P >= step, g_real >= 0, g_real <= now, now - g_real < mx - E8, step >= z3.RealVal('1/10')], hold_free >= step,
      expect='COUNTEREXAMPLE', show=('step', 'green_since', 'now_steps', 'max_steps'))

# NativeSignal.remaining_green: max(step, ceil((remaining - EPS)/step)*step).
rem = z3.Real('remaining')
k, kc = ceil_int('k', (rem - E8) / step)
res = zmax(step, z3.ToReal(k) * step)
check('CW-1', 'remaining_green: >= step, on the step lattice, >= remaining - 1e-8, and < remaining + step when remaining >= step',
      [step > 0, kc],
      z3.And(res >= step, z3.Or(res == step, res == z3.ToReal(k) * step), res >= rem - E8,
             z3.Implies(rem >= step, res < rem + step)))

# NativeSignal.remaining_on_restore: nominal = max(duration, minDur); max(step, ceil((nominal - max(0, age) - EPS)/step)*step).
dur, mind, age = z3.Reals('duration minDur green_age')
nominal = zmax(dur, mind)
k2, kc2 = ceil_int('k2', (nominal - zmax(z3.RealVal(0), age) - E8) / step)
res2 = zmax(step, z3.ToReal(k2) * step)
check('CW-2', 'remaining_on_restore: >= step, never more than the nominal native green (+1 step rounding), and '
      'a restored green never runs longer than nominal - age rounded up to the step',
      [step > 0, dur > 0, kc2],
      z3.And(res2 >= step, res2 < nominal + step,
             z3.Implies(nominal - zmax(z3.RealVal(0), age) >= step, res2 < nominal - zmax(z3.RealVal(0), age) + step)))

finish()
