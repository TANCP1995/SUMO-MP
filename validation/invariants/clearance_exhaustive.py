"""Exhaustive checks of the clearance state constructors.

transition_state, departing_states and keeps_permission act index by index
(zip over the two state strings), so checking every pair of approved
indications (r, G, g, s) for one index proves each per-index property for
states of every width. direct_transition and continuous_movements are not
pointwise; they are checked exhaustively over all approved states of width
<= 3 (every movement index set, both rate orders, both scopes, with and
without all-red).

Run: python validation/invariants/clearance_exhaustive.py
"""
import os
import sys
from itertools import product

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))
from sumo_mp.clearance import keeps_permission, departing_states, direct_transition  # noqa: E402
from sumo_mp.core import Phase, transition_state, continuous_movements  # noqa: E402

APPROVED = 'rGgs'
RESULTS = []


def report(ident, text, failures, cases):
    ok = not failures
    RESULTS.append(ok)
    got = 'PROVED' if ok else 'COUNTEREXAMPLE'
    detail = f'  (exhaustive, {cases} cases)' if ok else f'  {failures[0]}'
    print(f'{ident:8s} {got:14s} {text}{detail}')


pairs = list(product(APPROVED, APPROVED))

# CL-1: intersection-scope clearance (core.transition_state).
bad, n = [], 0
for (a, b), red in product(pairs, (False, True)):
    n += 1
    y = transition_state(a, b, all_red=red)
    if y in 'Ggs' and not (y == a == b and not red):
        bad.append((a, b, red, y))
    if a in 'Gg' and not (y == a == b and not red) and y != 'y':
        bad.append((a, b, red, y))
    if y not in (a, 'y', 'r'):
        bad.append((a, b, red, y))
report('CL-1', 'transition_state: opens nothing; keeps only identical G/g/s (not with all-red); '
       'every other G/g becomes y', bad, n)

# CL-2: departing-scope clearance (clearance.departing_states).
bad, n = [], 0
for a, b in pairs:
    n += 1
    y, kept = departing_states(a, b)
    keep = keeps_permission(a, b)
    if (y in 'Ggs' or kept in 'Ggs') and not keep:
        bad.append((a, b, y, kept))
    if keep and (y != a or kept != a):
        bad.append((a, b, y, kept))
    if not keep and a in 'Gg' and (y, kept) != ('y', 'r'):
        bad.append((a, b, y, kept))
    if not keep and a not in 'Gg' and (y, kept) != ('r', 'r'):
        bad.append((a, b, y, kept))
report('CL-2', 'departing_states: a kept indication is unchanged in both stages; a withdrawn G/g is y then r; '
       'nothing opens', bad, n)

# CL-3: the step from the last clearance stage to the target never withdraws a G/g.
bad, n = [], 0
for (a, b), scope, red in product(pairs, ('departing', 'intersection'), (False, True)):
    n += 1
    if scope == 'departing':
        y, kept = departing_states(a, b)
        last = kept if red else y
    else:
        last = 'r' if red else transition_state(a, b)
    if last in 'Gg' and b not in 'Gg':
        bad.append((scope, red, a, b, last))
report('CL-3', 'last clearance stage -> target: no G/g is withdrawn without yellow', bad, n)

# CL-4: direct_transition withdraws no service.
bad, n = [], 0
for width in (1, 2, 3):
    for old in product(APPROVED, repeat=width):
        for new in product(APPROVED, repeat=width):
            o, w = ''.join(old), ''.join(new)
            n += 1
            if direct_transition(o, w):
                if o == w or any(x in 'Ggs' and not keeps_permission(x, z) for x, z in zip(o, w)):
                    bad.append((o, w))
                if any(x in 'Gg' and z not in 'Gg' for x, z in zip(o, w)):
                    bad.append((o, w))
report('CL-4', 'direct_transition: only for a changed state that keeps every G/g/s permission', bad, n)

# CL-5: continuity used by select_phase (no switching discount) implies that the
# movement is actually served at all its target indices through every clearance stage.
m = ('a', 'x')
states = [''.join(s) for k in (1, 2, 3) for s in product(APPROVED, repeat=k) if any(c in 'Ggs' for c in s)]
bad, n = [], 0
for o in states:
    for w in states:
        if len(o) != len(w):
            continue
        width = len(o)
        subsets = [frozenset(i for i in range(width) if mask >> i & 1) for mask in range(1, 1 << width)]
        for idx, (ro, rw), departing, red in product(subsets, ((1., 1.), (1., 2.)), (True, False), (False, True)):
            n += 1
            old, new = Phase(o, {m: ro}), Phase(w, {m: rw})
            if m not in continuous_movements(old, new, {m: idx}, all_red=red, departing=departing):
                continue
            if departing:
                y, kept = departing_states(o, w)
                shown = (y, kept) if red else (y,)
            else:
                shown = (transition_state(o, w, all_red=red),) + (('r' * width,) if red else ())
            target = [i for i in idx if w[i] in 'Ggs']
            if rw > ro or not target or any(s[i] not in 'Ggs' for s in shown for i in target):
                bad.append((o, w, sorted(idx), ro, rw, departing, red, shown))
report('CL-5', 'continuous_movements: an undiscounted movement keeps service at every target index during '
       'every clearance stage, and its target rate is not higher', bad, n)

print(f'-- {RESULTS.count(True)}/{len(RESULTS)} checks gave the expected result')
sys.exit(0 if all(RESULTS) else 1)
