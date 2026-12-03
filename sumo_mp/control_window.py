"""Optional relative-time control window and state-preserving native handover."""
from dataclasses import dataclass
from math import isfinite, ceil

EPS = 1e-8


def validate_window(start=0., end=None):
    start = float(start)
    end = None if end is None else float(end)
    if not isfinite(start) or start < 0 or (end is not None and (not isfinite(end) or end <= start)):
        raise ValueError('control_start must be finite and nonnegative; control_end must be finite and greater than control_start, or None')
    return start, end


@dataclass
class NativeSignal:
    program: str
    phases: tuple
    occupied: frozenset
    width: int
    logic_type: int
    status: str = 'waiting'
    native_index: int | None = None
    last_native_state: str = ''
    last_native_since: float | None = None
    blocked_program: str | None = None

    def normalize(self, state):
        if any(i >= len(state) for i in self.occupied):
            return None
        return ''.join(state[i] if i in self.occupied else 'r' for i in range(self.width))

    def matching(self, state):
        return [i for i, p in enumerate(self.phases) if self.normalize(p.state) == state]

    def remaining_green(self, domain, tls, now, step):
        remaining = float(domain.getNextSwitch(tls)) - now
        if not isfinite(remaining):
            raise ValueError(f'{tls}: native next-switch time must be finite')
        return max(step, ceil((remaining-EPS)/step)*step)

    def observe_native(self, raw_state, now):
        if raw_state != self.last_native_state or self.last_native_since is None:
            self.last_native_state, self.last_native_since = raw_state, now

    def native_age(self, domain, tls, raw_state, now):
        # getSpentDuration is not present in every supported SUMO version.
        self.observe_native(raw_state,now)
        getter = getattr(domain, 'getSpentDuration', None)
        if callable(getter):
            try:
                age = float(getter(tls))
                if isfinite(age) and age >= 0:
                    return age
            except Exception:
                # Conservative observed lower bound; never assume a green age.
                pass
        return max(0., now-self.last_native_since)

    def restore_index(self, state):
        matches = self.matching(state)
        if not matches:
            raise RuntimeError('No native phase matches the active MP green; refusing an abrupt handover')
        return self.native_index if self.native_index in matches else matches[0]

    def remaining_on_restore(self, index, green_age, step):
        phase = self.phases[index]
        duration = float(phase.duration)
        min_duration = float(getattr(phase, 'minDur', -1.))
        if not isfinite(duration) or duration <= 0:
            raise ValueError('Native phase duration must be finite and positive')
        # Do not restart a full green unnecessarily. Native controller resumes
        # at the identical green, and owns its next transition. Actuated logic
        # may still adjust this remaining time according to its own rules.
        nominal = max(duration, min_duration if isfinite(min_duration) else 0.)
        return max(step, ceil((nominal-max(0., green_age)-EPS)/step)*step)
