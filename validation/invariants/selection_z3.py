"""z3 models of sumo_mp/core.py (pressures, downstream_state, movement_states,
select_phase scoring and tie rule) and sumo_mp/weights.py (upstream-mean).

Abstraction: floats as exact reals; tolerances modelled exactly. Sums are
modelled with a fixed small number of terms (3 turning targets, 3 candidate
phases, 2 movements per phase); each claim is a per-term argument that does
not depend on the count, and tests/test_invariants_selection.py checks the
real functions with arbitrary sizes.

Run: python validation/invariants/selection_z3.py
"""
import z3
from _z3check import check, zmax, zmin, finish

E8 = z3.RealVal('1/100000000')
TOL = z3.RealVal('1/1000000000')  # select_phase default tolerance
ZERO, ONE = z3.RealVal(0), z3.RealVal(1)

# ---------------------------------------------------------------- downstream_state / pressures
u = z3.Real('u')
r = z3.Reals('r0 r1 r2')
d = z3.Reals('d0 d1 d2')
turn_pre = [x >= 0 for x in d] + [z3.And(x >= 0, x <= 1) for x in r] + [z3.Sum(r) <= 1 + E8]
down = z3.Sum([ri * di for ri, di in zip(r, d)])
dmax = zmax(d[0], zmax(d[1], d[2]))
check('PR-1', 'downstream_state: 0 <= sum r*d <= (1+1e-8) * max d (receiving state is a sub-average)',
      turn_pre, z3.And(down >= 0, down <= (1 + E8) * dmax))
p = zmax(ZERO, u - down)
check('PR-2', 'pressures: 0 <= max(0, u - downstream) <= u for nonnegative states',
      turn_pre + [u >= 0], z3.And(p >= 0, p <= u))

# ---------------------------------------------------------------- movement_states, PW
prog = z3.Real('progress')
xcl = zmin(ONE, zmax(ZERO, prog))
check('PR-3', 'PW: each vehicle weighs x on the upstream side and 1-x downstream, both in [0,1], summing to 1',
      [], z3.And(xcl >= 0, xcl <= 1, xcl + (1 - xcl) == 1))

# ---------------------------------------------------------------- upstream-mean
mean, U, Dn = z3.Reals('mean U D')
w = z3.Reals('w0 w1 w2')
check('UM-1', 'upstream-mean: max(0, mean*U - mean*D) == mean * max(0, U - D): the mean only scales a movement '
      'pressure, never changes its sign or zero set (mean >= 0)',
      [mean >= 0], zmax(ZERO, mean * U - mean * Dn) == mean * zmax(ZERO, U - Dn))
check('UM-2', 'upstream-mean with Q counts: mean * count == sum of individual weights (3 vehicles)',
      [x >= 0 for x in w], (z3.Sum(w) / 3) * 3 == z3.Sum(w))

# ---------------------------------------------------------------- select_phase scores
loss, interval = z3.Reals('loss interval')
discount = zmax(ZERO, 1 - loss / interval)
check('SP-1', 'switching discount max(0, 1 - loss/interval) is in [0, 1]',
      [loss >= 0, interval > 0], z3.And(discount >= 0, discount <= 1))

rate = z3.Reals('rate0 rate1')
pw = z3.Reals('w_m0 w_m1')
cont = z3.Bools('continuous0 continuous1')


def score(is_current):
    return z3.Sum([rt * zmax(ZERO, wi) * z3.If(z3.Or(is_current, ci), ONE, discount)
                   for rt, wi, ci in zip(rate, pw, cont)])


sp_pre = [loss >= 0, interval > 0] + [x > 0 for x in rate]
check('SP-2', 'unsigned score sum rate*max(0,w)*factor is >= 0, and a phase scores no less as current than as a '
      'switch target (holding is never penalised relative to switching)',
      sp_pre, z3.And(score(False) >= 0, score(True) >= score(False)))
check('SP-3', 'a phase with zero (or negative) pressure on every movement scores 0 (unsigned)',
      sp_pre + [x <= 0 for x in pw], score(False) == 0)
check('SP-4', 'every candidate scores 0 when loss >= interval: switching can never beat a zero-pressure current phase',
      sp_pre + [loss >= interval] + [z3.Not(c_) for c_ in cont], score(False) == 0)

# ---------------------------------------------------------------- select_phase: best_of tie rule
v = z3.Reals('v0 v1 v2')
cur = z3.Int('current')
best = zmax(v[0], zmax(v[1], v[2]))
vcur = z3.If(cur == 0, v[0], z3.If(cur == 1, v[1], v[2]))
first = z3.If(best - v[0] <= TOL, 0, z3.If(best - v[1] <= TOL, 1, 2))
chosen = z3.If(best - vcur <= TOL, cur, first)
vch = z3.If(chosen == 0, v[0], z3.If(chosen == 1, v[1], v[2]))
bo_pre = [cur >= 0, cur <= 2]
check('SP-5', 'best_of: the chosen candidate scores within tolerance of the best',
      bo_pre, vch >= best - TOL)
check('SP-6', 'best_of: the current phase is kept whenever it is within tolerance of the best',
      bo_pre, z3.Implies(vcur >= best - TOL, chosen == cur))
check('SP-7', 'best_of: a switch goes to the lowest-index candidate within tolerance of the best',
      bo_pre, z3.Implies(chosen != cur, z3.And(*[z3.Implies(z3.IntVal(i) < chosen, best - v[i] > TOL) for i in range(3)])))

finish()
