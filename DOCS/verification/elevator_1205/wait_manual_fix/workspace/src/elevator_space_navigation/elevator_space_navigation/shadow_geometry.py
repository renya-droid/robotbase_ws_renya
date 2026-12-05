"""Directed finite-hit occlusion strip, in metres at the sensor sample time."""
import math


def directed_shadow(x, y, origin, shadows, start_margin, depth, half_width, prepared=None):
    """Hit at range r: margin < along-r <= depth, abs(lateral) <= half_width.

    along/lateral are projections onto the ray from sensor to that hit. Front
    and antiparallel points are never behind it. Boundaries use 1e-12m rounding
    tolerance only; the near boundary remains exclusive.
    """
    dx, dy = x-origin[0], y-origin[1]
    beams = prepared if prepared is not None else prepare_shadows(origin, shadows)
    for r,co,si in beams:
        along = dx*co+dy*si
        if along-r <= start_margin+1e-12 or along-r > depth+1e-12:
            continue
        if abs(-dx*si+dy*co) <= half_width+1e-12:
            return True
    return False


def prepare_shadows(origin, shadows):
    beams=[]
    for hit in shadows:
        r,angle=hit.get('hit_range'),hit.get('scan_angle')
        if r is None or angle is None or not all(math.isfinite(v) for v in (r,angle)) or r<=0:
            continue
        a=origin[2]+angle
        beams.append((r,math.cos(a),math.sin(a)))
    return tuple(beams)
