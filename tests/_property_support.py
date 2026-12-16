"""Shared Hypothesis setup for the property-based regression tests.

Hypothesis is optional: without it these tests are skipped and the rest of the
suite still runs. Examples are derandomized so every run checks the same cases.
"""
import unittest

try:
    import hypothesis
    from hypothesis import assume, given, settings, strategies as st
except ImportError:  # pragma: no cover - exercised only without Hypothesis
    hypothesis = None

    class _Stub:
        """Absorbs strategy construction at import time when Hypothesis is absent."""
        def __getattr__(self, name):
            return self

        def __call__(self, *args, **kwargs):
            return self

    st = _Stub()

    def _identity_decorator(*args, **kwargs):
        return lambda function: function

    given = settings = _identity_decorator

    def assume(condition):
        return True


def examples(n):
    """Deterministic, deadline-free settings with n examples and no example database."""
    return settings(derandomize=True, deadline=None, max_examples=n, database=None)


requires_hypothesis = unittest.skipIf(hypothesis is None, 'Hypothesis is not installed')
