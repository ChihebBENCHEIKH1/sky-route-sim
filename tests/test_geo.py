"""Positions on Earth to local metres, checked against formulas the code does not use."""
from math import cos, hypot, radians

import pytest

from sky_route_sim.geo import LocalFrame

LAT, LON = 36.5, 12.6


def metres_per_degree(lat):
    """Published series for the length of one degree (latitude, longitude)."""
    p = radians(lat)
    return (111132.954 - 559.822 * cos(2 * p) + 1.175 * cos(4 * p),
            111412.84 * cos(p) - 93.5 * cos(3 * p) + 0.118 * cos(5 * p))


def test_anchor_is_the_origin():
    assert LocalFrame(LAT, LON).to_local(LAT, LON) == pytest.approx((0, 0), abs=1e-9)


def test_north_and_east_match_the_published_length_of_a_degree():
    f, (north, east) = LocalFrame(LAT, LON), metres_per_degree(LAT)
    assert f.to_local(LAT + 0.004, LON)[1] == pytest.approx(0.004 * north, rel=1e-4)
    assert f.to_local(LAT, LON + 0.005)[0] == pytest.approx(0.005 * east, rel=1e-4)


def test_east_is_x_and_north_is_y():
    x, y = LocalFrame(LAT, LON).to_local(LAT + 0.001, LON + 0.002)
    assert x > y > 0


@pytest.mark.parametrize("x,y", [(0, 0), (480, -480), (-1990, 15), (1200, 1500)])
def test_round_trip_is_better_than_a_centimetre(x, y):
    f = LocalFrame(LAT, LON)
    assert hypot(*(a - b for a, b in zip(f.to_local(*f.to_geodetic(x, y)), (x, y)))) < 0.01


def test_web_mercator_metres_would_be_wrong_by_a_quarter():
    """The reason tile coordinates are never used as metres."""
    from math import log, pi, tan
    mercator = lambda lat: 6378137 * log(tan(pi / 4 + radians(lat) / 2))
    real = LocalFrame(LAT, LON).to_local(LAT + 0.004, LON)[1]
    assert (mercator(LAT + 0.004) - mercator(LAT)) / real == pytest.approx(1.24, abs=0.02)
