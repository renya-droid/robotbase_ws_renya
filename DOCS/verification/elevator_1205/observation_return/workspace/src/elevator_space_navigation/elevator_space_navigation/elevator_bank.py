"""Arrival selection from independently observed, fresh door states."""
import math
from pathlib import Path

import yaml

DOOR_FRONT_KEYS = ('door_front_local_x_min', 'door_front_local_x_max',
                   'door_front_local_y_min', 'door_front_local_y_max')


def validate_door_front_parameters(params):
    """Optional cabin overrides; legacy banks inherit the shared parameters."""
    present = set(DOOR_FRONT_KEYS) & params.keys()
    if present:
        if len(present) != len(DOOR_FRONT_KEYS):
            raise ValueError('Door-front bounds require all four values')
        if any(type(params[k]) not in (int, float) or not math.isfinite(params[k])
               for k in DOOR_FRONT_KEYS):
            raise ValueError('Door-front bounds must be finite numbers')
        for prefix in ('door_front_local_x', 'door_front_local_y'):
            if params[prefix+'_min'] >= params[prefix+'_max']:
                raise ValueError('Door-front bounds must have positive width and depth')
    if 'use_door_front_forbidden' in params and type(params['use_door_front_forbidden']) is not bool:
        raise ValueError('use_door_front_forbidden must be boolean')


def load_bank_arrivals(elevators, bank_path, target_map):
    """Validate optional per-cabin arrival geometry/routes before any movement.

    Paths are relative to the bank file. Legacy fixed-pose banks remain valid.
    All cabins use the configured destination map; only their door frames and
    onward routes differ. Actual stopped pose/yaw is transferred at map handoff.
    """
    from .arrival_geometry import load_geometry
    arrivals = {}
    for elevator in elevators:
        geometry_file = elevator.get('arrival_geometry_file')
        route_file = elevator.get('arrival_waypoint_file')
        if geometry_file is None and route_file is None:
            continue
        if not target_map or not geometry_file or not route_file:
            raise ValueError('Each bank arrival requires map switching, geometry and waypoint files')
        if 'exit_map_initial_pose' in elevator['parameters']:
            raise ValueError('Bank arrival geometry cannot be combined with a fixed initial pose')
        def resolve(value):
            path = Path(value).expanduser()
            return path.resolve() if path.is_absolute() else (Path(bank_path).parent/path).resolve()
        geometry_path, route_path = resolve(geometry_file), resolve(route_file)
        geometry = load_geometry(geometry_path)
        if Path(geometry['map_yaml_path']).resolve() != Path(target_map).resolve():
            raise ValueError('Bank arrival geometry must use the configured destination map')
        if elevator['parameters'].get('elevator_inside_sign', 1.) != geometry['elevator_inside_sign']:
            raise ValueError('Bank arrival door ordering must use the same inside sign')
        route = yaml.safe_load(route_path.read_text())
        points = route.get('waypoints') if isinstance(route, dict) else None
        if not isinstance(points, list) or not points:
            raise ValueError('Bank arrival waypoint route must not be empty')
        for point in points:
            if (not isinstance(point, dict)
                    or any(type(point.get(k)) not in (int, float) or not math.isfinite(point[k])
                           for k in ('x', 'y', 'angle_radians'))
                    or point.get('elevator') or point.get('change_map')):
                raise ValueError('Bank arrival waypoints require finite poses and no new elevator/map task')
        arrivals[elevator['id']] = dict(geometry=geometry,
            geometry_file=str(geometry_path), waypoint_file=str(route_path))
    if arrivals and len(arrivals) != len(elevators):
        raise ValueError('All cabins need an arrival mapping when per-cabin arrivals are enabled')
    return arrivals


class ArrivalSelector:
    def __init__(self, elevators, stale_sec=.6):
        self.elevators = {e['id']: e for e in elevators}
        if not self.elevators or len(self.elevators) != len(elevators):
            raise ValueError('Elevator ids must be nonempty and unique')
        self.stale_sec = stale_sec
        self.observations = {}
        self.selected = None
        self.blocked_until_closed = set()

    def block_until_closed(self, index):
        self.blocked_until_closed.add(index)

    def observe(self, index, text, now):
        fields = text.split(',')
        values = dict(item.split('=', 1) for item in fields[1:] if '=' in item)
        if fields[0] == 'CLOSED' and values.get('inputs_valid') == '1' and values.get('confirmed_closed') == '1':
            self.blocked_until_closed.discard(index)
        self.observations[index] = (now, fields[0] == 'OPEN'
            and values.get('confirmed_open') == '1' and values.get('inputs_valid') == '1')

    def available(self, index, now):
        stamp, opened = self.observations.get(index, (-math.inf, False))
        return index not in self.blocked_until_closed and opened and 0 <= now-stamp <= self.stale_sec

    def choose(self, x, y, now):
        if self.selected is not None:
            return self.selected
        available = [e for i, e in self.elevators.items() if self.available(i, now)]
        if available:
            # Simultaneous arrivals: nearest approach, then stable id tie break.
            chosen = min(available, key=lambda e: (math.hypot(e['approach'][0]-x,
                                                          e['approach'][1]-y), e['id']))
            self.selected = chosen['id']
        return self.selected
