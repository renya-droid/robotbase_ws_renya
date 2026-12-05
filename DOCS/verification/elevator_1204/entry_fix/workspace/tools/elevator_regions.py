"""Offline map annotations exported to the existing elevator configuration format."""
from copy import deepcopy
from dataclasses import dataclass
import math
from pathlib import Path
import re
import shutil
import sys
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/elevator_space_navigation'))
from elevator_space_navigation.arrival_geometry import (
    DOOR_KEYS, GEOMETRY_KEYS, _point_segment_distance, _segments_intersect,
)
from elevator_space_navigation.elevator_bank import DOOR_FRONT_KEYS, validate_door_front_parameters


def resolve(value, directory):
    path = Path(value).expanduser()
    return (path if path.is_absolute() else directory / path).resolve()


@dataclass
class MapTransform:
    """Continuous image coordinates, with image edges at 0 and width/height."""
    resolution: float
    origin: tuple
    height: int

    def pixel_to_world(self, point):
        x, y = point[0] * self.resolution, (self.height - point[1]) * self.resolution
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        return (ox + c*x - s*y, oy + s*x + c*y)

    def world_to_pixel(self, point):
        ox, oy, yaw = self.origin
        x, y = point[0] - ox, point[1] - oy
        c, s = math.cos(yaw), math.sin(yaw)
        return ((c*x + s*y) / self.resolution,
                self.height - (-s*x + c*y) / self.resolution)


def read_map(path):
    path = Path(path).resolve()
    try:
        config = yaml.safe_load(path.read_text())
    except yaml.YAMLError as exc:
        raise ValueError('地図YAMLの形式が不正です') from exc
    if not isinstance(config, dict):
        raise ValueError('地図YAMLを選んでください')
    resolution, origin = config.get('resolution'), config.get('origin')
    if (type(resolution) not in (int, float) or not math.isfinite(resolution) or resolution <= 0
            or not isinstance(origin, list) or len(origin) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in origin)):
        raise ValueError('地図の resolution / origin が不正です')
    if not isinstance(config.get('image'), str) or not config['image']:
        raise ValueError('地図YAMLに画像の image がありません')
    image = resolve(config['image'], path.parent)
    if not image.is_file():
        raise ValueError(f'地図画像がありません: {image}')
    return image, float(resolution), tuple(origin)


def validate_polygon(points, convex=False):
    if len(points) < 3 or any(len(p) != 2 or any(not math.isfinite(v) for v in p) for p in points):
        raise ValueError('範囲を3点以上で囲んでください')
    edges = list(zip(points, points[1:] + points[:1]))
    area = sum(a[0]*b[1] - b[0]*a[1] for a, b in edges)
    if abs(area) < 1e-6 or any(math.dist(a, b) < 1e-6 for a, b in edges):
        raise ValueError('範囲が小さすぎるか、頂点が重複しています')
    for i, (a, b) in enumerate(edges):
        for j in range(i + 1, len(edges)):
            if j == i + 1 or (i == 0 and j == len(edges) - 1):
                continue
            if _segments_intersect(a, b, *edges[j]):
                raise ValueError('辺が交差しています。外周に沿って囲んでください')
    if convex:
        turns = [(b[0]-a[0])*(c[1]-b[1]) - (b[1]-a[1])*(c[0]-b[0])
                 for a, b, c in zip(points, points[1:]+points[:1], points[2:]+points[:2])]
        if not (all(v > 1e-8 for v in turns) or all(v < -1e-8 for v in turns)):
            raise ValueError('既存の複数基制御では凸多角形を使用してください')


def geometry_from_marks(points, door, base, tolerance=.08, convex=False):
    """Derive door ordering and bounds without changing the controller's inside sign."""
    points = [tuple(map(float, p)) for p in points]
    validate_polygon(points, convex)
    if len(door) != 2 or any(not math.isfinite(v) for p in door for v in p):
        raise ValueError('入口の辺をクリックするか、ドア両端を2点指定してください')
    a, b = (tuple(map(float, p)) for p in door)
    width = math.dist(a, b)
    if width < .1:
        raise ValueError('ドア幅は10cm以上必要です')
    edges = list(zip(points, points[1:]+points[:1]))
    # Both jambs must lie on one boundary edge, not across the cabin interior.
    if not any(max(_point_segment_distance(p, u, v) for p in (a, b)) <= tolerance
               for u, v in edges):
        raise ValueError('ドア両端は、かご外周の同じ辺の上に指定してください')
    sign = float(base.get('elevator_inside_sign', 1.))
    if sign not in (-1., 1.):
        raise ValueError('元の elevator_inside_sign が不正です')
    cx, cy = (a[0]+b[0])/2, (a[1]+b[1])/2
    ux, uy = (b[0]-a[0])/width, (b[1]-a[1])/width
    nx, ny = -uy*sign, ux*sign
    depths = [(x-cx)*nx+(y-cy)*ny for x, y in points]
    if sum(depths) < 0:
        a, b = b, a
        ux, uy, nx, ny = -ux, -uy, -nx, -ny
        depths = [-v for v in depths]
    if min(depths) < -tolerance or max(depths) < .1:
        raise ValueError('かごの内側を向く入口の辺を選んでください')
    local_x = [(x-cx)*ux+(y-cy)*uy for x, y in points]
    g = deepcopy(base)
    g.update(door_left_x=a[0], door_left_y=a[1], door_right_x=b[0], door_right_y=b[1],
             elevator_inside_sign=sign, use_door_based_elevator=True, use_elevator_polygon=True,
             elevator_polygon_x=[p[0] for p in points], elevator_polygon_y=[p[1] for p in points],
             elevator_x_min=min(p[0] for p in points), elevator_x_max=max(p[0] for p in points),
             elevator_y_min=min(p[1] for p in points), elevator_y_max=max(p[1] for p in points),
             elevator_local_x_min=min(local_x), elevator_local_x_max=max(local_x),
             elevator_local_y_min=min(depths), elevator_local_y_max=max(depths),
             door_front_local_x_min=-width/2, door_front_local_x_max=width/2)
    g.setdefault('door_front_local_y_min', 0.)
    g.setdefault('door_front_local_y_max', .6)
    return g


def marks_from_geometry(g):
    points = list(zip(g.get('elevator_polygon_x', []), g.get('elevator_polygon_y', [])))
    return points, [(g['door_left_x'], g['door_left_y']), (g['door_right_x'], g['door_right_y'])]


def door_frame(g):
    a, b = marks_from_geometry(g)[1]
    width = math.dist(a, b)
    sign = g.get('elevator_inside_sign', 1.)
    if width < .1 or not math.isfinite(width) or sign not in (-1., 1.):
        raise ValueError('先にドアの位置と向きを指定してください')
    ux, uy = (b[0]-a[0])/width, (b[1]-a[1])/width
    return ((a[0]+b[0])/2, (a[1]+b[1])/2), (ux, uy), (-uy*sign, ux*sign)


def door_front_from_marks(points, geometry):
    """Two diagonal clicks define an exact rectangle in the door frame."""
    if len(points) != 2 or any(len(p) != 2 or any(not math.isfinite(v) for v in p) for p in points):
        raise ValueError('ドア前禁止領域の対角2点を指定してください')
    (cx, cy), (ux, uy), (nx, ny) = door_frame(geometry)
    x = [(p[0]-cx)*ux+(p[1]-cy)*uy for p in points]
    y = [(p[0]-cx)*nx+(p[1]-cy)*ny for p in points]
    bounds = dict(zip(DOOR_FRONT_KEYS, (min(x), max(x), min(y), max(y))))
    validate_door_front_parameters(bounds)
    if max(x)-min(x) < .01 or max(y)-min(y) < .01:
        raise ValueError('ドア前禁止領域の幅と奥行きは1cm以上にしてください')
    return bounds


def door_front_polygon(geometry):
    if not all(k in geometry for k in DOOR_FRONT_KEYS):
        return []
    validate_door_front_parameters(geometry)
    (cx, cy), (ux, uy), (nx, ny) = door_frame(geometry)
    x0, x1, y0, y1 = (geometry[k] for k in DOOR_FRONT_KEYS)
    return [(cx+ux*x+nx*y, cy+uy*x+ny*y) for x, y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1))]


@dataclass
class RegionTarget:
    key: str
    label: str
    geometry: dict
    map_path: Path | None
    cabin_id: int = 0
    arrival: bool = False


class RegionProject:
    """Edit a copy of a profile; originals and the map images are never written."""
    def __init__(self, source='current', root=ROOT):
        if not re.fullmatch(r'[A-Za-z0-9_-]+', source):
            raise ValueError('環境名が不正です')
        self.root, self.source = Path(root), source
        self.directory = self.root/'config' if source == 'current' else self.root/'config/profiles'/source
        self.docs = {name: yaml.safe_load((self.directory/name).read_text())
                     for name in ('entry.local.yaml', 'arrival.local.yaml', 'site.yaml', 'imu.local.yaml')}
        entry = self.docs['entry.local.yaml']['elevator_entry_map_diff']['ros__parameters']
        self.targets = []
        self.bank = None
        self.arrival_files = {}
        self.changed = set()
        self.front_changed = set()
        self.geometry_changed = set()
        departure_map = resolve(entry['map_yaml_path'], self.directory) if entry.get('map_yaml_path') else None
        if entry.get('elevator_bank_config'):
            bank_path = resolve(entry['elevator_bank_config'], self.directory)
            self.bank = yaml.safe_load(bank_path.read_text())
            for cabin in self.bank['elevators']:
                index = cabin['id']
                self.targets.append(RegionTarget(f'ev{index}', f'出発側 EV{index}',
                    dict({k: entry[k] for k in DOOR_FRONT_KEYS + ('use_door_front_forbidden',) if k in entry},
                         **deepcopy(cabin['parameters'])), departure_map, index))
                if cabin.get('arrival_geometry_file'):
                    path = resolve(cabin['arrival_geometry_file'], bank_path.parent)
                    self._arrival(f'ev{index}_arrival', f'到着側 EV{index}', path, index)
                if cabin.get('arrival_waypoint_file'):
                    cabin['arrival_waypoint_file'] = str(resolve(cabin['arrival_waypoint_file'], bank_path.parent))
        else:
            self.targets.append(RegionTarget('departure', '出発側', deepcopy(entry), departure_map))
        # Preserve every referenced arrival file, even when its map switch mode is inactive.
        for field in ('arrival_geometry_file', 'exit_map_geometry_file'):
            if entry.get(field):
                path = resolve(entry[field], self.directory)
                if path not in self.arrival_files.values():
                    key = f'arrival{len(self.arrival_files)}'
                    self._arrival(key, '到着側' if not self.bank else '到着側（共通設定）', path)

    def _arrival(self, key, label, path, cabin_id=0):
        doc = yaml.safe_load(path.read_text())
        g = doc['arrival_geometry']
        self.arrival_files[key] = path
        self.targets.append(RegionTarget(key, label, deepcopy(g),
            resolve(g['map_yaml_path'], path.parent) if g.get('map_yaml_path') else None, cabin_id, True))

    def target(self, key):
        return next(t for t in self.targets if t.key == key)

    def update(self, key, points, door, map_path, tolerance=.08, *,
               front_bounds=None, geometry_changed=True):
        target = self.target(key)
        path = Path(map_path).resolve()
        read_map(path)
        geometry = (geometry_from_marks(points, door, target.geometry, tolerance,
                                       convex=bool(self.bank and not target.arrival))
                    if geometry_changed else deepcopy(target.geometry))
        if front_bounds is not None:
            validate_door_front_parameters(front_bounds)
            if not all(k in front_bounds for k in DOOR_FRONT_KEYS):
                raise ValueError('ドア前禁止領域の幅と奥行きを指定してください')
            geometry.update({k: front_bounds[k] for k in DOOR_FRONT_KEYS})
            geometry['use_door_front_forbidden'] = True
        target.geometry, target.map_path = geometry, path
        self.changed.add(key)
        if front_bounds is not None:
            self.front_changed.add(key)
        if geometry_changed:
            self.geometry_changed.add(key)

    def save_as(self, name, reviewed=False):
        if not re.fullmatch(r'[A-Za-z0-9_-]+', name) or name == 'current':
            raise ValueError('新しい環境名は英数字・_・-で指定してください（currentは使用不可）')
        if not self.changed:
            raise ValueError('範囲を編集してから保存してください')
        parent = self.root/'config/profiles'
        target_dir = parent/name
        if target_dir.exists():
            raise ValueError('同名の環境があります。別の名前で保存してください')
        docs, bank = deepcopy(self.docs), deepcopy(self.bank)
        entry = docs['entry.local.yaml']['elevator_entry_map_diff']['ros__parameters']
        door_params = docs['entry.local.yaml']['elevator_door_node']['ros__parameters']
        site = docs['site.yaml']
        # Resolve shared maps/routes against the source, never against the new directory.
        for key in ('map_yaml_path', 'exit_map_yaml_path', 'voice_directory'):
            if entry.get(key):
                entry[key] = str(resolve(entry[key], self.directory))
        for key in ('departure_waypoint_file', 'arrival_waypoint_file'):
            if site.get(key):
                site[key] = str(resolve(site[key], self.directory))
        files, arrival_outputs = {}, {}
        primary_field = 'exit_map_geometry_file' if entry.get('switch_map_after_exit') else 'arrival_geometry_file'
        primary_path = resolve(entry[primary_field], self.directory) if entry.get(primary_field) else None
        for region in self.targets:
            if region.arrival:
                original = self.arrival_files[region.key]
                # The existing GUI and profile copier also use this conventional filename.
                filename = 'arrival.local.yaml' if original == primary_path else f'region_{region.key}.yaml'
                arrival_outputs[region.key] = filename
                doc = yaml.safe_load(original.read_text())
                doc['arrival_geometry'] = dict(region.geometry,
                    map_yaml_path=str(region.map_path) if region.map_path else None)
                files[filename] = doc
                for field in ('arrival_geometry_file', 'exit_map_geometry_file'):
                    if entry.get(field) and resolve(entry[field], self.directory) == original:
                        entry[field] = filename
                if bank and region.cabin_id:
                    next(c for c in bank['elevators'] if c['id'] == region.cabin_id)['arrival_geometry_file'] = filename
            elif region.key in self.changed:
                if bank:
                    cabin = next(c for c in bank['elevators'] if c['id'] == region.cabin_id)
                    keys = set(cabin['parameters'])
                    if region.key in self.front_changed:
                        keys.update(DOOR_FRONT_KEYS + ('use_door_front_forbidden',))
                    cabin['parameters'] = {k: v for k, v in region.geometry.items()
                                           if k in keys}
                    # Recompute the approach with the old door-relative offset and heading.
                    old = next(c for c in self.bank['elevators'] if c['id'] == region.cabin_id)
                    from elevator_space_navigation.arrival_geometry import transfer_pose
                    if region.key in self.geometry_changed:
                        cabin['approach'] = list(transfer_pose(old['parameters'], region.geometry, old['approach']))
                else:
                    entry.update({k: region.geometry[k] for k in GEOMETRY_KEYS if k in region.geometry})
                    door_params.update({k: region.geometry[k] for k in DOOR_KEYS})
        if self.front_changed:
            entry['use_door_front_forbidden'] = True
        departure_maps = {str(t.map_path) if t.map_path else None for t in self.targets if not t.arrival}
        if len(departure_maps) != 1:
            raise ValueError('複数基の出発側は全号機で同じ地図を指定してください')
        entry['map_yaml_path'] = departure_maps.pop()
        if bank:
            files['bank.yaml'] = bank
            entry['elevator_bank_config'] = 'bank.yaml'
            arrival_maps = {str(t.map_path) if t.map_path else None
                            for t in self.targets if t.arrival and t.cabin_id}
            if len(arrival_maps) > 1:
                raise ValueError('複数基の到着側は全号機で同じ地図を指定してください')
            if arrival_maps:
                entry['exit_map_yaml_path'] = arrival_maps.pop()
        elif entry.get('switch_map_after_exit'):
            for region in self.targets:
                if region.arrival and entry.get('exit_map_geometry_file') == arrival_outputs[region.key]:
                    entry['exit_map_yaml_path'] = str(region.map_path) if region.map_path else None
        if site.get('stationary_mock_elevator'):
            site['mock_geometry_reviewed'] = bool(reviewed)
        site['measurements_reviewed'] = bool(reviewed)
        # A copied unreviewed trial must not bypass the ordinary review check.
        site['allow_unreviewed_trial'] = False
        docs.update(files)
        parent.mkdir(parents=True, exist_ok=True)
        temporary = Path(tempfile.mkdtemp(prefix='.region-', dir=parent))
        try:
            for filename, doc in docs.items():
                (temporary/filename).write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False))
            (temporary/'regions.yaml').write_text(yaml.safe_dump(dict(
                source_profile=self.source, edited_targets=sorted(self.changed),
                measurements_reviewed=bool(reviewed)), allow_unicode=True, sort_keys=False))
            # rename does not replace an existing nonempty profile directory.
            if target_dir.exists():
                raise ValueError('同名の環境が作成されました。別名で保存してください')
            temporary.rename(target_dir)
        except BaseException:
            shutil.rmtree(temporary, ignore_errors=True)
            raise
        return target_dir
