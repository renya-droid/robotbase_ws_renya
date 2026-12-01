"""Observation planes for the landing and cabin faces of a door."""

import math


def observation_plane(model, body_xy):
    """Keep aperture geometry fixed and choose the observed face by body side.

    A positive calibrated offset describes the cabin face along the inside
    axis. It does not enlarge the closed band or move navigation geometry.
    Return None while the body reference lies between the two faces.
    """
    offset = getattr(model, 'door_inside_plane_offset_m', 0.0)
    if type(offset) not in (int, float) or not math.isfinite(offset) or offset < 0:
        raise ValueError('door_inside_plane_offset_m must be finite and nonnegative')
    depth = model.world_to_elevator_local(*body_xy)[1]
    if not math.isfinite(depth):
        return None
    if offset > 0 and 0 <= depth <= offset + 0.05:
        return None
    shift = offset if depth > 0 else 0.0
    return (model.door_center_x + shift * model.inside_axis_x,
            model.door_center_y + shift * model.inside_axis_y, shift)
