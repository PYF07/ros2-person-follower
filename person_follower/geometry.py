"""Turn a box in the image into a direction and a distance."""

import math


def focal_length(image_width, horizontal_fov):
    """Return the focal length in pixels."""
    return image_width / (2.0 * math.tan(horizontal_fov / 2.0))


def bearing(box_x, image_width, focal):
    """Return the angle to the box in rad, positive to the left."""
    return math.atan((image_width / 2.0 - box_x) / focal)


def distance(box_top, box_bottom, image_height, focal, tilt, person_height):
    """
    Estimate the distance to a standing person in metres.

    The top and bottom of the box give two viewing angles. Their difference
    and the known height of a person give the distance.
    """
    centre = image_height / 2.0
    top_angle = tilt + math.atan((centre - box_top) / focal)
    bottom_angle = tilt + math.atan((centre - box_bottom) / focal)
    spread = math.tan(top_angle) - math.tan(bottom_angle)
    return person_height / max(spread, 1e-3)


def clamp(value, low, high):
    """Limit a value to a range."""
    return max(low, min(high, value))
