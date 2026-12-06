from collections import Counter

import pytest

from telemetry.rainflow import rainflow, turning_points

HISTORY = [-2, 1, -3, 5, -1, 3, -4, 4, -2]
# ASTM E1049 Fig. 6, finite history. Independent expected entries:
# (range, amplitude, mean, count, start, end); indices here are zero based.
EXPECTED = [
    (3, 1.5, -.5, .5, 0, 1), (4, 2, -1, .5, 1, 2),
    (4, 2, 1, 1, 4, 5), (8, 4, 1, .5, 2, 3),
    (9, 4.5, .5, .5, 3, 6), (8, 4, 0, .5, 6, 7), (6, 3, 1, .5, 7, 8),
]


def rows(series):
    return [(c.range, c.amplitude, c.mean, c.count, c.start, c.end) for c in rainflow(series)]


def test_astm_fig6_exact_cycle_table():
    assert rows(HISTORY) == EXPECTED
    assert sum(c.count for c in rainflow(HISTORY)) == 4


def test_reversed_time_and_reversed_sign():
    assert Counter(rows(HISTORY[::-1])) == Counter(
        (r, a, m, n, 8-end, 8-start) for r, a, m, n, start, end in EXPECTED)
    assert rows([-x for x in HISTORY]) == [
        (r, a, -m, n, start, end) for r, a, m, n, start, end in EXPECTED]


@pytest.mark.parametrize("series", [[], [4], [4, 4, 4]])
def test_no_excursion(series):
    assert rows(series) == []


@pytest.mark.parametrize("series", [[1, 2, 3, 4], [4, 3, 2, 1], [1, 1, 4, 4]])
def test_monotone_half_cycle(series):
    assert rows(series) == [(3, 1.5, 2.5, .5, 0, 3)]


def test_plateaus_and_equal_boundary_ranges():
    assert list(turning_points([0, 0, 1, 1, 0, 1, 1])) == [(0,0), (2,1), (4,0), (6,1)]
    assert [c.count for c in rainflow([0,1,0,1])] == [.5,.5,.5]


def test_nested_cycles_and_variation_conservation():
    series = [0, 10, 2, 8, 3, 7, -1]
    cycles = list(rainflow(series))
    assert [(c.range, c.count) for c in cycles] == [(4,1), (6,1), (10,.5), (11,.5)]
    assert sum(2*c.count*c.range for c in cycles) == sum(abs(y-x) for x,y in zip(series,series[1:]))


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_nonfinite_load_is_rejected(bad):
    with pytest.raises(ValueError, match="nonfinite"):
        list(rainflow([0,bad,2]))
