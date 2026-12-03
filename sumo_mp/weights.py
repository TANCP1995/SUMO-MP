"""Optional person/priority weights; never applied to physical flow or storage."""

from math import isfinite
from types import MappingProxyType
# None means no runtime vehicle-class whitelist.
DEFAULT_VEHICLE_CLASSES = None
DEFAULT_CLASS_WEIGHTS = MappingProxyType({'bus': 15.0, 'tram': 30.0, 'passenger': 1.0})


class PassengerWeights:
    """Use measured positive onboard persons, or configurable class/type fallback.

    SUMO personNumber defaults to zero. By default zero means unknown; set
    zero_person_count_is_known=True only when actual empty vehicles are modeled.
    Type and class mappings are fallbacks, not overrides of measured occupancy.
    A separate custom callback may override all these rules.
    """

    def __init__(self, class_weights=None, type_weights=None, *, zero_person_count_is_known=False):
        self.class_weights = {**DEFAULT_CLASS_WEIGHTS, **dict(class_weights or {})}
        self.type_weights = dict(type_weights or {})
        self.zero_person_count_is_known = bool(zero_person_count_is_known)
        for mapping in (self.class_weights, self.type_weights):
            if any((not isinstance(k, str) or not k or (not isfinite(v)) or (v < 0) for k, v in mapping.items())):
                raise ValueError('Vehicle weight mappings require nonempty string keys and finite nonnegative values')

    def __call__(self, v):
        n = v.person_count
        if n is not None:
            if not isfinite(n) or n < 0 or int(n) != n:
                raise ValueError('Invalid onboard person count')
            if n > 0 or self.zero_person_count_is_known:
                return float(n)
        return float(self.type_weights.get(v.type_id, self.class_weights.get(v.vehicle_class, 1.0)))
