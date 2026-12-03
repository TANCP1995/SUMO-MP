"""Phase-continuous green duration constraints, separate from VT timing."""
from dataclasses import dataclass
from math import isfinite
from collections.abc import Mapping


@dataclass(frozen=True)
class GreenLimits:
    minimum: float
    maximum: float | None = None

    def __post_init__(self):
        if not isfinite(self.minimum) or self.minimum <= 0:
            raise ValueError('Minimum green must be positive finite seconds')
        if self.maximum is not None and (not isfinite(self.maximum) or self.maximum < self.minimum):
            raise ValueError('Maximum green must be finite and at least minimum green')


class GreenConstraint:
    """Check only normal decisions, or insert a decision at the max-green deadline.

    Initial phase age is unknown; explicit constraints start its clock at attach.
    A minimum constrains switching rather than forcing long individual frames.
    """
    def __init__(self, minimum=1., maximum=None, overrides=None, policy='decision'):
        if policy not in ('decision','strict-green'):
            raise ValueError('constraint_policy must be decision or strict-green')
        self.default = GreenLimits(float(minimum), None if maximum is None else float(maximum))
        self.policy = policy
        self.overrides = {}
        for tls, phases in (overrides or {}).items():
            if not isinstance(phases, Mapping):
                raise TypeError('phase_green_limits maps TLS -> phase index -> limits')
            for i, val in phases.items():
                if isinstance(val, GreenLimits):
                    limits = val
                elif isinstance(val, Mapping):
                    maximum = val.get('max', self.default.maximum)
                    limits = GreenLimits(float(val.get('min', self.default.minimum)), None if maximum is None else float(maximum))
                else:
                    raise TypeError('phase limit must be GreenLimits or {min, max}')
                self.overrides[str(tls), int(i)] = limits
        self.active = bool(self.overrides or maximum is not None or minimum != 1.)

    def limits(self, tls, index):
        return self.overrides.get((tls,index), self.default)

    def validate(self, signals, step):
        if set(self.overrides)-{(tls,i) for tls,s in signals.items() for i in range(len(s.phases))}:
            raise ValueError('Unknown phase_green_limits TLS/phase index')
        for tls,s in signals.items():
            for i in range(len(s.phases)):
                limits=self.limits(tls,i)
                for x in (limits.minimum,limits.maximum):
                    if x is not None and (x < step-1e-8 or abs(x/step-round(x/step))>1e-7):
                        raise ValueError('Green limits must be positive multiples of SUMO step')
                if len(s.phases)==1 and limits.maximum is not None:
                    raise ValueError(f'{tls}: maximum green cannot be enforced with one phase')

    def candidates(self,tls,s,now):
        allowed=tuple(range(len(s.phases)))
        if not self.active or s.green_since is None:
            return allowed, None
        elapsed=max(0.,now-s.green_since)
        limits=self.limits(tls,s.current)
        if elapsed < limits.minimum-1e-8:
            return (s.current,), 'minimum_green'
        if limits.maximum is not None and elapsed >= limits.maximum-1e-8:
            return tuple(i for i in allowed if i!=s.current), 'maximum_green'
        return allowed, None

    def interval(self,tls,s,chosen,now,planned,clearance):
        if not self.active or self.policy!='strict-green':
            return planned
        maximum=self.limits(tls,chosen).maximum
        if maximum is None:
            return planned
        deadline=(now+clearance+maximum if chosen!=s.current else
                  (now if s.green_since is None else s.green_since)+maximum)
        return min(planned, max(0.,deadline-now))
