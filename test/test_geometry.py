import math

from person_follower.geometry import bearing, clamp, distance, focal_length
import pytest

FOCAL = focal_length(640, 1.085595)
TILT = 0.33


def project(height, range_):
    """Return the image row of a point seen by a camera on the floor."""
    return 240 - FOCAL * math.tan(math.atan2(height, range_) - TILT)


def test_bearing_sign():
    assert bearing(320, 640, FOCAL) == 0.0
    assert bearing(100, 640, FOCAL) > 0.0
    assert bearing(600, 640, FOCAL) < 0.0


@pytest.mark.parametrize('range_', [2.0, 3.5, 6.0])
def test_distance_matches_projection(range_):
    top, bottom = project(1.6, range_), project(-0.1, range_)
    assert distance(top, bottom, 480, FOCAL, TILT, 1.7) == pytest.approx(range_, rel=0.01)


def test_clamp():
    assert clamp(5, 0, 1) == 1
    assert clamp(-5, 0, 1) == 0
