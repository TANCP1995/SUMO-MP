"""Shared z3 driver: prove `claim` under `pre`, or print a counterexample model.

Each check states the result it is expected to give (PROVED or
COUNTEREXAMPLE). A script exits with status 0 only if every check gives its
expected result, so a changed result (a counterexample that disappears, or a
proof that breaks) is noticed.
"""
import sys

try:
    import z3
except ImportError:  # pragma: no cover
    print('z3-solver is not installed: pip install z3-solver')
    sys.exit(2)

RESULTS = []


def ceil_int(name, x):
    """Integer n with n = ceil(x): n - 1 < x <= n."""
    n = z3.Int(name)
    return n, z3.And(n - 1 < x, x <= n)


def floor_int(name, x):
    """Integer n with n = floor(x): n <= x < n + 1."""
    n = z3.Int(name)
    return n, z3.And(n <= x, x < n + 1)


def zmax(a, b):
    return z3.If(a >= b, a, b)


def zmin(a, b):
    return z3.If(a <= b, a, b)


# Solver heuristics on mixed integer/real problems are sensitive to term order;
# an UNKNOWN (timeout) is retried with other seeds and the legacy arithmetic solver.
ATTEMPTS = ({}, {'random_seed': 1}, {'arith.solver': 2}, {'random_seed': 7}, {'random_seed': 13, 'arith.solver': 2})


def _solve(pre, claim, timeout_ms, show, label=''):
    for options in ATTEMPTS:
        s = z3.Solver()
        s.set('timeout', timeout_ms)
        for k, v in options.items():
            s.set(k, v)
        s.add(*pre)
        s.add(z3.Not(claim))
        r = s.check()
        if r != z3.unknown:
            break
    if r == z3.unsat:
        return 'PROVED', ''
    if r == z3.sat:
        m = s.model()
        vals = []
        for d in m.decls():
            if not show or d.name() in show:
                v = m[d]
                try:
                    v = v.as_decimal(12)
                except AttributeError:
                    pass
                vals.append(f'{d.name()}={v}')
        return 'COUNTEREXAMPLE', f'  [{label}' + ', '.join(sorted(vals)) + ']'
    return 'UNKNOWN', f'  ({s.reason_unknown()})'


def check(ident, text, pre, claim, expect='PROVED', timeout_ms=15000, show=(), cases=None):
    """Prove `claim` under `pre`. With `cases`, pre/claim are functions of each case."""
    if cases is None:
        got, detail = _solve(pre, claim, timeout_ms, show)
    else:
        got, detail = 'PROVED', ''
        for case in cases:
            g, d = _solve(pre(*case), claim(*case), timeout_ms, show, f'case={case}: ')
            if g != 'PROVED':
                got, detail = g, d
                break
    ok = got == expect
    RESULTS.append(ok)
    flag = '' if ok else f'   <-- expected {expect}'
    print(f'{ident:8s} {got:14s} {text}{detail}{flag}')
    return ok


def finish():
    bad = RESULTS.count(False)
    print(f'-- {len(RESULTS) - bad}/{len(RESULTS)} checks gave the expected result')
    sys.exit(1 if bad else 0)
