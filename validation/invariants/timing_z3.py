"""z3 models of sumo_mp/timing.py and sumo_mp/clearance.py:clearance_floor.

Abstraction: Python floats are modelled as exact reals/rationals (binary
rounding is not modelled); the code's explicit tolerances (1e-10 in grid
rounding, 1e-8 in comparisons) are modelled exactly. Step and grid are
concrete values from CASES (exact rationals; grid an integer multiple of the
step as _validate_grid requires), everything else is symbolic. Inputs aligned
"to the step" are exact integer multiples (encoded as integers of steps)
unless a check says otherwise. The Hypothesis tests in
tests/test_invariants_timing.py check the same properties on the real
float functions, including other step/grid values.

Run: python validation/invariants/timing_z3.py
"""
from fractions import Fraction as F
import z3
from _z3check import check, ceil_int, floor_int, zmax, zmin, finish

E10 = z3.RealVal('1/10000000000')   # _ceil_grid/_floor_grid slack
E8 = z3.RealVal('1/100000000')      # comparison tolerance
E7 = z3.RealVal('1/10000000')       # step-alignment acceptance tolerance
CASES = [(F(1), F(1)), (F(1), F(2)), (F(1, 2), F(1)), (F(1, 10), F(1)), (F(1), F(5)), (F(1, 5), F(3, 5))]


def R(x):
    return z3.RealVal(str(x))


def ceil_grid(tag, v, g):
    n, c = ceil_int(tag, v / g - E10)
    return z3.ToReal(n) * g, c


def floor_grid(tag, v, g):
    n, c = floor_int(tag, v / g + E10)
    return z3.ToReal(n) * g, c


D = 10 ** 10  # 1e-10 = 1/D


def gk_of(step, grid):
    gk = F(str(grid)) / F(str(step))
    assert gk.denominator == 1, 'grid must be a multiple of step (_validate_grid)'
    return int(gk)


def ceil_aligned(tag, steps, gk):
    """n = ceil(steps/gk - 1e-10) for an integer number of steps, in pure integer arithmetic.

    n - 1 < steps/gk - 1/D <= n  <=>  gk*D*(n-1) < steps*D - gk <= gk*D*n.
    """
    n = z3.Int(tag)
    return n, z3.And(gk * D * (n - 1) < steps * D - gk, steps * D - gk <= gk * D * n)


def floor_aligned(tag, steps, gk):
    """n = floor(steps/gk + 1e-10) for an integer number of steps."""
    n = z3.Int(tag)
    return n, z3.And(gk * D * n <= steps * D + gk, steps * D + gk < gk * D * (n + 1))


def bounds(step, grid, tag=''):
    """planned_grid_bounds with min/max exact step multiples (a, b steps); returns (pre, min, max, lower, upper) in seconds."""
    gk, st = gk_of(step, grid), R(step)
    a, b = z3.Ints(f'a{tag} b{tag}')
    lo_n, c1 = ceil_aligned('lo' + tag, a, gk)
    up_n, c2 = floor_aligned('up' + tag, b, gk)
    sec = lambda k: z3.ToReal(k) * st
    lower, upper = sec(gk * lo_n), sec(gk * up_n)
    pre = [a >= 1, a <= b, c1, c2, z3.Not(lower > upper + E8)]
    return pre, sec(a), sec(b), lower, upper


def vt(step, grid, raw, tag=''):
    pre, mn, mx, lower, upper = bounds(step, grid, tag)
    c, cc = ceil_grid('c' + tag, raw, R(grid))
    interval = zmin(upper, zmax(lower, c))
    return pre + [cc, raw >= 0], mn, mx, lower, upper, interval


# ---------------------------------------------------------------- effective_loss
y, r, f, L = z3.Reals('yellow all_red floor loss')
loss_default = zmax(R(0), y + r - R('0.5'))
check('EL-1', 'effective_loss default is finite, >= 0 and <= yellow + all_red',
      [y >= 0, r >= 0], z3.And(loss_default >= 0, loss_default <= y + r))

# ---------------------------------------------------------------- fixed_interval
def fix_pre(step, grid):
    s = z3.Real('seconds')
    n, c = ceil_int('n', s / R(step) - E10)
    return [s > 0, c], s, z3.ToReal(n) * R(step)


check('FIX-1', 'fixed_interval (= n*step by construction): >= seconds - 1e-10*step and < seconds + step',
      lambda st, g: fix_pre(st, g)[0],
      lambda st, g: (lambda p, s, res: z3.And(res >= s - E10 * R(st), res < s + R(st)))(*fix_pre(st, g)),
      cases=CASES)

# ---------------------------------------------------------------- planned_grid_bounds
def pgb(st, g):
    pre, mn, mx, lo, up = bounds(st, g)
    # lower/upper are n*grid by construction (ceil_grid/floor_grid), so on the grid.
    return pre, z3.And(mn <= lo, up <= mx, lo - mn < R(g), mx - up < R(g))


check('PGB-1', 'planned_grid_bounds: min <= lower, upper <= max, each within one grid, both on grid',
      lambda st, g: pgb(st, g)[0], lambda st, g: pgb(st, g)[1], cases=CASES)


def pgb_tol(st, g):
    # Minimum accepted by the 1e-7 alignment check without being an exact multiple.
    mn = z3.Real('min')
    k = z3.Int('k')
    lo, c = ceil_grid('lo', mn, R(g))
    return [k >= 1, mn / R(st) - z3.ToReal(k) <= E7, z3.ToReal(k) - mn / R(st) <= E7, mn > 0, c], lo >= mn


check('PGB-2', 'lower >= min also for minima accepted by the 1e-7 alignment tolerance (tolerance artefact)',
      lambda st, g: pgb_tol(st, g)[0], lambda st, g: pgb_tol(st, g)[1], cases=CASES[:1], expect='COUNTEREXAMPLE')

# ---------------------------------------------------------------- variable_interval
raw, raw2 = z3.Reals('raw raw2')


def vt1(st, g):
    pre, mn, mx, lo, up, i = vt(st, g, raw)
    # On the grid: interval is one of lower, upper, ceil_grid(raw), each n*grid by construction.
    c = z3.ToReal(z3.Int('c')) * R(g)
    return pre, z3.And(lo <= i, i <= up, mn <= i, i <= mx, z3.Or(i == lo, i == up, i == c))


check('VT-1', 'variable_interval in [lower, upper] within [min, max] and on the interval grid',
      lambda st, g: vt1(st, g)[0], lambda st, g: vt1(st, g)[1], cases=CASES)


def vt2(st, g):
    # Two lemmas compose to monotonicity: (a) ceil_grid is monotone, (b) the clamp is monotone.
    g_ = R(g)
    c1, k1 = ceil_grid('c1', raw, g_)
    c2, k2 = ceil_grid('c2', raw2, g_)
    lo, up, x1, x2 = z3.Reals('lower upper x1 x2')
    n1, n2 = z3.Ints('c1 c2')  # c_i = n_i * grid, grid > 0: compare the integer indices
    lemma_a = (lambda: ([k1, k2, raw <= raw2], n1 <= n2))
    lemma_b = (lambda: ([lo <= up, x1 <= x2], zmin(up, zmax(lo, x1)) <= zmin(up, zmax(lo, x2))))
    return lemma_a, lemma_b


check('VT-2a', 'ceil_grid(raw) is monotone in raw',
      lambda st, g: vt2(st, g)[0]()[0], lambda st, g: vt2(st, g)[0]()[1], cases=CASES)
check('VT-2b', 'clamp min(upper, max(lower, x)) is monotone in x; with VT-2a and VT-3: variable_interval is monotone in rho and loss',
      vt2(1, 1)[1]()[0], vt2(1, 1)[1]()[1])

rho1, rho2, rmax, kappa, loss1, loss2, rw1, rw2 = z3.Reals('rho1 rho2 rho_max kappa loss1 loss2 rw1 rw2')
u1, u2 = zmin(rho1, rmax), zmin(rho2, rmax)
check('VT-3', 'raw = kappa*loss/(1-min(rho,rho_max)) is monotone in rho and in loss (NRA)',
      [rho1 >= 0, rho1 <= rho2, loss1 >= 0, loss1 <= loss2, 1 < kappa, kappa <= 2, 0 <= rmax, rmax < 1,
       rw1 * (1 - u1) == kappa * loss1, rw2 * (1 - u2) == kappa * loss2], rw1 <= rw2)


def vt4(st, g, exact):
    pre, mn, mx, lo, up, i = vt(st, g, raw)
    claim = i >= raw if exact else i >= raw - E10 * R(g)
    return pre + [raw <= up], claim


check('VT-4', 'uncapped (raw <= upper): interval >= raw - 1e-10*grid',
      lambda st, g: vt4(st, g, False)[0], lambda st, g: vt4(st, g, False)[1], cases=CASES)
check('VT-5', 'uncapped: interval >= raw exactly (tolerance artefact)',
      lambda st, g: vt4(st, g, True)[0], lambda st, g: vt4(st, g, True)[1], cases=CASES[:1],
      expect='COUNTEREXAMPLE', show=('raw',))

rho, ivl, gr, lo_ = z3.Reals('rho interval grid lossv')
check('VT-6', 'uncapped (rho <= rho_max, interval >= raw - 1e-10*grid): slack >= (kappa-1)*loss - 1e-10*grid >= -1e-10*grid',
      [rho >= 0, rho <= rmax, rmax < 1, 1 < kappa, kappa <= 2, lo_ >= 0, gr > 0,
       raw * (1 - rho) == kappa * lo_, ivl >= raw - E10 * gr],
      z3.And((1 - rho) * ivl - lo_ >= (kappa - 1) * lo_ - E10 * gr, (1 - rho) * ivl - lo_ >= -E10 * gr))

# Switching discount 1 - loss/interval in select_phase.
yi, ri, fi = z3.Ints('y_steps r_steps floor_steps')


def disc(st, g, override):
    Y, Rr, Fl = z3.ToReal(yi) * R(st), z3.ToReal(ri) * R(st), z3.ToReal(fi) * R(st)
    interval = z3.Real('interval')
    lv = z3.Real('loss_override') if override else zmax(R(0), Y + Rr - R('0.5'))
    pre = [yi >= 1, ri >= 0, fi >= 1, interval >= Y + Rr + Fl]
    if override:
        pre.append(lv >= 0)
    return pre, lv < interval


check('VT-7', 'default loss: every interval admitted at initialize (>= yellow+all_red+green floor) exceeds the loss, so discount > 0',
      lambda st, g: disc(st, g, False)[0], lambda st, g: disc(st, g, False)[1], cases=CASES)
check('VT-8', 'with a switching_loss/selection_loss override (any finite >= 0 accepted) discount > 0',
      lambda st, g: disc(st, g, True)[0], lambda st, g: disc(st, g, True)[1], cases=CASES[:1],
      expect='COUNTEREXAMPLE', show=('interval', 'loss_override'))

# ---------------------------------------------------------------- clearance_floor
def cf(st, g):
    gk = gk_of(st, g)
    pre, mn, mx, _, _ = bounds(st, g)
    a = z3.Int('a')
    tot = yi + ri + fi                       # clearance + green floor, in steps
    c_n, cc = ceil_aligned('cf', tot, gk)
    floor_steps = z3.If(a >= gk * c_n, a, gk * c_n)   # max(minimum, ceil_grid(total + floor))
    lo_n, cl = ceil_aligned('lo2', floor_steps, gk)
    return (pre + [yi >= 0, ri >= 0, fi >= 1, cc, cl],
            z3.And(floor_steps >= a, gk * lo_n >= tot))


check('CF-1', 'clearance_floor >= min, and its grid-aligned VT lower bound leaves >= green floor after clearance',
      lambda st, g: cf(st, g)[0], lambda st, g: cf(st, g)[1], cases=CASES)

# ---------------------------------------------------------------- storage_interval
def storage(st, g):
    st_, g_ = R(st), R(g)
    gk = gk_of(st, g)
    p, a = z3.Ints('p a')
    P, mn = z3.ToReal(p) * g_, z3.ToReal(a) * st_
    lossv, q1, q2 = z3.Reals('loss q1 q2')  # q_b = space_b / rate_b (rate_b > 0)
    limit = zmin(lossv + q1, lossv + q2)
    lmin_n, c1 = ceil_aligned('lmin', a, gk)
    lmin = z3.ToReal(lmin_n) * g_
    fl, c2 = floor_grid('fl', zmin(P, limit), g_)
    allowed = zmin(P, fl)
    interval = zmax(lmin, allowed)
    pre = [p >= 1, a >= 1, a <= gk * p, lossv >= 0, q1 >= 0, q2 >= 0, c1, c2]
    # Facts in exact integer steps, implied by the definitions (they help the solver).
    pre += [lmin_n <= p]
    return dict(pre=pre, P=P, interval=interval, lmin=lmin, limit=limit, allowed=allowed, loss=lossv, q=(q1, q2), g=g_,
                constrained=limit < P - E8, infeasible=allowed < lmin - E8)


def S(fn):
    return (lambda st, g: storage(st, g)['pre'], lambda st, g: fn(storage(st, g)))


check('SI-1', 'storage_interval: on grid, legal minimum <= interval <= planned',
      *S(lambda d: z3.And(d['lmin'] <= d['interval'], d['interval'] <= d['P'],
                    z3.Or(d['interval'] == d['lmin'], d['interval'] == d['P'],
                          d['interval'] == z3.ToReal(z3.Int('fl')) * d['g']))), cases=CASES)
check('SI-2', 'not infeasible => every receiving link gets <= its space (to 1e-10*grid of discharge time)',
      *S(lambda d: z3.Implies(z3.Not(d['infeasible']),
                              z3.And(*[zmax(R(0), d['interval'] - d['loss']) <= q + E10 * d['g'] for q in d['q']]))), cases=CASES)
check('SI-3', 'constrained and feasible => interval is the largest grid multiple not above the limit',
      *S(lambda d: z3.Implies(z3.And(d['constrained'], z3.Not(d['infeasible'])), d['interval'] + d['g'] > d['limit'])), cases=CASES)
check('SI-4', 'not constrained => interval == planned',
      *S(lambda d: z3.Implies(z3.Not(d['constrained']), d['interval'] == d['P'])), cases=CASES[:1],
      expect='COUNTEREXAMPLE', show=('p', 'q1', 'q2', 'loss'))

finish()
