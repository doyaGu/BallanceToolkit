"""The space reserved for the native balloon's visible departure."""

from ..core.geometry import at
from ..game.resources import resource


def boxes(balloon):
    """Conservative world boxes, split along the flight to preserve heading.

    Include the entire basket, folding bridge, ropes and small balloons,
    rather than just the player's centre or the parked marker mesh.
    """
    if balloon is None:
        return []
    (x, y, z), heading = balloon
    description = resource('Balloon')['runtime']['departure']
    back, forward, low, high, left, right = description['bounds']
    result = []
    a = back
    while a < forward:
        b = min(a + description['step'], forward)
        corners = [at((x, z), heading, along, side) for along in (a, b) for side in (left, right)]
        result.append(
            (
                min(p[0] for p in corners),
                max(p[0] for p in corners),
                y + low,
                y + high,
                min(p[1] for p in corners),
                max(p[1] for p in corners),
            )
        )
        a = b
    return result


def ball_keepout_boxes(balloon):
    """Conservative world keepout boxes for the player ball riding the
    departing finish balloon, subtracted from DepthTestCubes so upper-deck
    death zones never kill the ball during the victory flight."""
    if balloon is None:
        return []
    (x, y, z), heading = balloon
    description = resource('Balloon')['runtime']['departure']
    back, forward, low, high, left, right = description['bounds']
    along_min = max(back, -12.0)
    along_max = forward
    side_min = max(left, -12.0)
    side_max = min(right, 12.0)
    hx, hz = heading
    cardinal = abs(hx) < 1e-6 or abs(hz) < 1e-6
    step = along_max - along_min if cardinal else 25.0
    result = []
    a = along_min
    while a < along_max - 1e-6:
        b = min(a + step, along_max)
        corners = [
            at((x, z), heading, along, side)
            for along in (a, b)
            for side in (side_min, side_max)
        ]
        result.append(
            (
                min(p[0] for p in corners),
                max(p[0] for p in corners),
                y + low,
                y + high,
                min(p[1] for p in corners),
                max(p[1] for p in corners),
            )
        )
        a = b
    return result
