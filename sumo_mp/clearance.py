"""Departure-phase clearance durations from an existing SUMO signal program."""
from collections import deque
from dataclasses import dataclass
from math import isfinite, ceil
from .timing import effective_loss


@dataclass(frozen=True)
class Clearance:
    yellow: float
    all_red: float

    @property
    def total(self):
        return self.yellow + self.all_red

    def loss(self, override=None):
        return effective_loss(self.yellow, self.all_red, override)


def keeps_permission(old, new):
    """Retain green permission (including priority changes), or identical s."""
    return (old in 'Gg' and new in 'Gg') or (old == new == 's')


def direct_transition(old, new):
    """No service indication is withdrawn: no physical clearance is needed.

    This is a simulation policy for already approved green states, not a
    conflict/intergreen safety certification. A withdrawn s is conservative.
    """
    return old != new and all(a not in 'Ggs' or keeps_permission(a, b)
                              for a, b in zip(old, new))


def departing_states(old, new):
    """Preserve old priority throughout clearance; open no new permissions."""
    kept = ''.join(a if keeps_permission(a, b) else 'r' for a, b in zip(old, new))
    yellow = ''.join(a if keeps_permission(a, b) else 'y' if a in 'Gg' else 'r'
                     for a, b in zip(old, new))
    return yellow, kept


def inherit_clearances(tls, logic, normalized_states, approved_states, step, *, scope='intersection'):
    """Follow native next indices (implicit cyclic successor when omitted).

    Extract nominal yellow then full-red duration, not a native target state.
    All paths departing the same approved indication must agree. Reject
    unsupported stages/ambiguous durations instead of silently substituting
    the fixed defaults. A green without a yellow is not suitable for arbitrary
    MP switching. Native non-service green states still delimit a transition.
    """
    phases = tuple(logic.phases)
    states = tuple(normalized_states)
    if int(getattr(logic, 'type', 0)) not in (0, 3, 5):
        raise ValueError(f'{tls}: unsupported native program type for inherited clearance')
    if not phases or len(phases) != len(states) or not isfinite(step) or step <= 0:
        raise ValueError(f'{tls}: invalid native phase metadata')
    green = lambda state: any(c in 'Gg' for c in state) and set(state) <= set('rGgs')

    def successors(i):
        raw = getattr(phases[i], 'next', ()) or ()
        try:
            targets = tuple(raw) or ((i + 1) % len(phases),)
        except TypeError as exc:
            raise ValueError(f'{tls}: invalid next indices at native phase {i}') from exc
        if any(type(j) is not int or not 0 <= j < len(phases) for j in targets):
            raise ValueError(f'{tls}: invalid next indices at native phase {i}')
        return targets

    def walk(i, seen, yellow, red):
        if green(states[i]):
            return {Clearance(yellow, red)}
        if i in seen:
            raise ValueError(f'{tls}: clearance path cycles without reaching a green phase')
        state = states[i]
        duration = float(phases[i].duration)
        if not isfinite(duration) or duration <= 0 or abs(duration / step - round(duration / step)) > 1e-7:
            raise ValueError(f'{tls}: native clearance duration at phase {i} must be a positive multiple of SUMO step')
        # A yellow state can retain green/stop-and-proceed indications. The
        # runtime constructs a new target-compatible state, never copies it.
        if any(c in 'yY' for c in state) and set(state) <= set('rGgsyY') and red == 0:
            yellow += duration
        elif state and set(state) == {'r'}:
            red += duration
        else:
            raise ValueError(f'{tls}: unsupported clearance state/order at native phase {i}: {state}')
        result = set()
        for j in successors(i):
            result.update(walk(j, seen | {i}, yellow, red))
        return result

    output = []
    for state in approved_states:
        options = set()
        for i, original in enumerate(states):
            if original == state:
                for j in successors(i):
                    options.update(walk(j, {i}, 0., 0.))
        if len(options) != 1:
            raise ValueError(f'{tls}: ambiguous native clearance for departure state {state}: {sorted((c.yellow,c.all_red) for c in options)}')
        value = next(iter(options))
        if value.yellow <= 0 and any(target != state and not (scope == 'departing' and direct_transition(state, target)) for target in approved_states):
            raise ValueError(f'{tls}: no native yellow duration for departure state {state}; arbitrary MP switching requires yellow')
        output.append(value)
    return tuple(output)


class SwitchHistory:
    """Completed MP switches only, in the rolling (now-window, now] interval."""
    def __init__(self):
        self.events = deque()

    def complete(self, now, phase):
        self.events.append((now, phase))

    def average(self, now, window, losses):
        while self.events and self.events[0][0] <= now - window:
            self.events.popleft()
        if not self.events:
            return sum(losses) / len(losses), 0
        return sum(0. if p is None else losses[p] for _, p in self.events) / len(self.events), len(self.events)


def clearance_floor(minimum, clearance, green_floor, grid):
    """Smallest grid-aligned VT lower bound admitting a departure switch."""
    return max(minimum, ceil((clearance.total + green_floor) / grid - 1e-10) * grid)
