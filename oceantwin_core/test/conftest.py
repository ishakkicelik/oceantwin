"""Settings for all tests."""
import json
import os

import numpy as np
import pytest

os.environ['OCEANTWIN_CACHE'] = 'off'  # the tests calculate everything anew

if not hasattr(np, 'trapezoid'):  # numpy 1.26 of ROS 2 Jazzy
    np.trapezoid = np.trapz


@pytest.fixture
def compare(record_property):
    """compare(what, with_what, difference, limit, unit) fails when the largest difference is not below the limit.

    tools/verify.py takes the numbers from here into its report.
    """
    largest = {}

    def check(what, with_what, difference, limit, unit=''):
        d = float(np.max(np.abs(difference)))
        largest[what, with_what, limit, unit] = max(d, largest.get((what, with_what, limit, unit), 0.0))
        assert d < limit, f'{what}: {d:.4g} {unit}, but only {limit:g} is allowed'
    yield check
    for (what, with_what, limit, unit), d in largest.items():
        record_property('compare', json.dumps([what, with_what, d, limit, unit]))
