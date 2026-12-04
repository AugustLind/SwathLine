from math import inf, nan
from types import SimpleNamespace

import pytest
from swathline_bringup.range_finder import scan_range


def scan(ranges, minimum=0.1, maximum=100.0):
    return SimpleNamespace(ranges=ranges, range_min=minimum, range_max=maximum)


def test_scan_range_returns_first_measurement():
    assert scan_range(scan([2.5])) == 2.5


@pytest.mark.parametrize("value", [inf, -inf, nan, 0.0, 0.05, 101.0])
def test_scan_range_ignores_invalid_or_out_of_bounds_measurements(value):
    assert scan_range(scan([value])) is None


def test_scan_range_ignores_empty_scan():
    assert scan_range(scan([])) is None
