"""Draft five cabin poses from the annotated 1019 map and the known middle cabin.

This is a map measurement aid, not a field calibration. Run manually when the
reference map or the middle-cabin measurements change. It writes only the
inactive 1018_bank_template profile.
"""
import math
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / 'config/profiles/1018_bank_template'
MAP = '/home/koko-chan-nuc/robotbase_ws_renya/maps_waypoints/maps/1018_13F.yaml'
ROUTES = '/home/koko-chan-nuc/robotbase_ws_renya/maps_waypoints/waypoints/1018_13F_arrivals'
SOURCE = yaml.safe_load((ROOT / 'config/entry.local.yaml').read_text())[
    'elevator_entry_map_diff']['ros__parameters']
RESOLUTION = 0.05
HEIGHT = 1406
ORIGIN = (-14.325, -34.925)
# Cabin labels follow the screenshot: three on the left, then two on the right.
# Door centres for the four additional cabins are approximate image pixels.
TARGETS = {
    'A': ('translate', (22, -73)),
    'B': ('translate', (0, 0)),
    'C': ('translate', (-18, 73)),
    'E': ('rotate_180', (405, 462)),
    'F': ('rotate_180', (393, 524)),
}


def map_from_pixel(x, y):
    return ORIGIN[0] + x * RESOLUTION, ORIGIN[1] + (HEIGHT - 1 - y) * RESOLUTION


def pixel_from_map(x, y):
    return (x - ORIGIN[0]) / RESOLUTION, HEIGHT - 1 - (y - ORIGIN[1]) / RESOLUTION


def transformed_point(point, mode, value, base_door_mid):
    px, py = pixel_from_map(*point)
    if mode == 'translate':
        px += value[0]
        py += value[1]
    else:
        px = base_door_mid[0] - px + value[0]
        py = base_door_mid[1] - py + value[1]
    return map_from_pixel(px, py)


def rounded(values):
    return [round(float(v), 6) for v in values]


def main():
    door = [(SOURCE['door_left_x'], SOURCE['door_left_y']),
            (SOURCE['door_right_x'], SOURCE['door_right_y'])]
    polygon = list(zip(SOURCE['elevator_polygon_x'], SOURCE['elevator_polygon_y']))
    base_mid = tuple((a + b) / 2 for a, b in zip(pixel_from_map(*door[0]),
                                                 pixel_from_map(*door[1])))
    cabins = []
    for index, (label, (mode, value)) in enumerate(TARGETS.items(), 1):
        t = lambda point: transformed_point(point, mode, value, base_mid)
        transformed_door = [t(point) for point in door]
        transformed_polygon = [t(point) for point in polygon]
        d0, d1 = transformed_door
        dx, dy = d1[0] - d0[0], d1[1] - d0[1]
        length = math.hypot(dx, dy)
        inside = (-dy / length, dx / length)
        centre = ((d0[0] + d1[0]) / 2, (d0[1] + d1[1]) / 2)
        # The robot's whole footprint must stop outside the threshold.
        approach = (centre[0] - 1.4 * inside[0],
                    centre[1] - 1.4 * inside[1], math.atan2(inside[1], inside[0]))
        params = {
            'door_left_x': round(d0[0], 6), 'door_left_y': round(d0[1], 6),
            'door_right_x': round(d1[0], 6), 'door_right_y': round(d1[1], 6),
            'elevator_inside_sign': 1.0,
            'elevator_local_x_min': SOURCE['elevator_local_x_min'],
            'elevator_local_x_max': SOURCE['elevator_local_x_max'],
            'elevator_local_y_min': SOURCE['elevator_local_y_min'],
            'elevator_local_y_max': SOURCE['elevator_local_y_max'],
            'use_elevator_polygon': True,
            'elevator_polygon_x': rounded(x for x, _ in transformed_polygon),
            'elevator_polygon_y': rounded(y for _, y in transformed_polygon),
        }
        if label == 'B':
            for key in ('door_left_x', 'door_left_y', 'door_right_x', 'door_right_y',
                        'elevator_polygon_x', 'elevator_polygon_y'):
                params[key] = SOURCE[key]
        arrival = {
            'door_left_x': params['door_left_x'], 'door_left_y': params['door_left_y'],
            'door_right_x': params['door_right_x'], 'door_right_y': params['door_right_y'],
            'elevator_inside_sign': 1.0,
            'use_door_based_elevator': True, 'use_elevator_polygon': True,
            'elevator_polygon_x': params['elevator_polygon_x'],
            'elevator_polygon_y': params['elevator_polygon_y'],
            'elevator_x_min': min(params['elevator_polygon_x']),
            'elevator_x_max': max(params['elevator_polygon_x']),
            'elevator_y_min': min(params['elevator_polygon_y']),
            'elevator_y_max': max(params['elevator_polygon_y']),
            'elevator_local_x_min': params['elevator_local_x_min'],
            'elevator_local_x_max': params['elevator_local_x_max'],
            'elevator_local_y_min': params['elevator_local_y_min'],
            'elevator_local_y_max': params['elevator_local_y_max'],
            'door_front_local_x_min': SOURCE['door_front_local_x_min'],
            'door_front_local_x_max': SOURCE['door_front_local_x_max'],
            'door_front_local_y_min': SOURCE['door_front_local_y_min'],
            'door_front_local_y_max': SOURCE['door_front_local_y_max'],
            'map_yaml_path': MAP,
        }
        (PROFILE / f'arrival_{label}.yaml').write_text(
            '# Map-derived draft. Confirm physical 13F geometry before use.\n'
            + yaml.safe_dump({'arrival_geometry': arrival}, sort_keys=False))
        cabins.append({
            'id': index, 'door_topic': f'/elevator_bank/door_ev{index}',
            'approach': rounded(approach),
            'arrival_geometry_file': f'arrival_{label}.yaml',
            'arrival_waypoint_file': f'{ROUTES}/from_{label}.yaml',
            'parameters': params,
        })
    (PROFILE / 'bank.yaml').write_text(
        '# 1019ele image-derived draft in the 1018 coordinate frame.\n'
        '# IDs 1-5 mean A,B,C,E,F positions, not physical car numbers.\n'
        '# site.yaml keeps this profile inactive until field review.\n'
        + yaml.safe_dump({'elevators': cabins, 'wait_timeout_sec': 90.0}, sort_keys=False))


if __name__ == '__main__':
    main()
