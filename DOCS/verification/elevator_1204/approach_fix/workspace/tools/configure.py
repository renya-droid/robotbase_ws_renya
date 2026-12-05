"""Offline validation; does not connect to ROS or change robot configuration."""
from pathlib import Path
import math
import shlex
import sys
import yaml
import os
import json
import hashlib
import subprocess
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]
DOOR_OBSERVATION_KEYS=('door_detection_x_margin','door_closed_band','door_open_depth',
    'door_min_observation_beams','door_open_ratio','door_closed_ratio',
    'door_open_confirm_sec','door_close_confirm_sec','door_inside_plane_offset_m')


def profile_dir(root=ROOT):
    name = os.environ.get('ELEVATOR_PROFILE', 'current')
    if not name or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in name):
        raise ValueError('ELEVATOR_PROFILE は英数字・_・-で指定してください')
    directory = root/'config' if name == 'current' else root/'config/profiles'/name
    if not directory.is_dir():
        raise ValueError(f'環境設定がありません: {directory}')
    return directory


def profile_paths(root=ROOT):
    return {name: profile_dir(root)/name for name in
            ('site.yaml', 'entry.local.yaml', 'imu.local.yaml', 'arrival.local.yaml')}


def arrival_door_parameters(cfg):
    entry=cfg['elevator_entry_map_diff']['ros__parameters']
    geometry=yaml.safe_load(Path(entry['arrival_geometry_file']).read_text())['arrival_geometry']
    door=dict(cfg['elevator_door_node']['ros__parameters'])
    # A departure cabin-face calibration must not silently reach another floor.
    door.pop('door_inside_plane_offset_m',None)
    overrides=cfg.get('elevator_door_arrival',{}).get('ros__parameters',{})
    unknown=set(overrides)-set(DOOR_OBSERVATION_KEYS)
    if unknown:raise ValueError('到着ドアの上書きは観測設定のみです: '+', '.join(sorted(unknown)))
    door.update(overrides)
    for key in ('door_left_x','door_left_y','door_right_x','door_right_y','elevator_inside_sign'):
        door[key]=float(geometry[key])
    door['door_state_topic']=entry['arrival_door_state_topic']
    return door


def snapshot(root=ROOT):
    paths = profile_paths(root)
    files = {str(p.relative_to(root)): dict(sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
             yaml=yaml.safe_load(p.read_text())) for p in paths.values() if p.is_file()}
    entry = files[str(paths['entry.local.yaml'].relative_to(root))]['yaml']['elevator_entry_map_diff']['ros__parameters']
    geometry_path=entry.get('arrival_geometry_file')
    if isinstance(geometry_path,str) and geometry_path and not Path(geometry_path).is_absolute():
        geometry_path=str((profile_dir(root)/geometry_path).resolve())
    artifacts={}
    exit_geometry_path=entry.get('exit_map_geometry_file')
    if exit_geometry_path and not Path(exit_geometry_path).is_absolute():
        exit_geometry_path=str((profile_dir(root)/exit_geometry_path).resolve())
    site = files[str(paths['site.yaml'].relative_to(root))]['yaml']
    candidates=[entry.get('map_yaml_path'),geometry_path,entry.get('exit_map_yaml_path'),exit_geometry_path]
    candidates.extend(site.get(key) for key in ('departure_waypoint_file', 'arrival_waypoint_file'))
    bank_file = entry.get('elevator_bank_config')
    if bank_file:
        bank_path = resolve_profile_file(bank_file, profile_dir(root))
        candidates.append(str(bank_path))
        if bank_path.is_file():
            bank = yaml.safe_load(bank_path.read_text())
            for cabin in bank.get('elevators', []):
                for key in ('arrival_geometry_file', 'arrival_waypoint_file'):
                    if cabin.get(key):
                        candidates.append(str(resolve_profile_file(cabin[key], bank_path.parent)))
    if geometry_path and Path(geometry_path).is_file():
        candidates.append(yaml.safe_load(Path(geometry_path).read_text())['arrival_geometry'].get('map_yaml_path'))
    for value in candidates:
        p = Path(value).expanduser() if isinstance(value, str) and value else None
        if p and p.is_file() and str(p) not in files:
            files[str(p)] = dict(sha256=hashlib.sha256(p.read_bytes()).hexdigest(), yaml=yaml.safe_load(p.read_text()))
        if p and p.is_file():
            config=yaml.safe_load(p.read_text())
            if isinstance(config,dict) and config.get('image'):
                image=Path(config['image']);image=image if image.is_absolute() else p.parent/image
                if image.is_file():artifacts[str(image)]=hashlib.sha256(image.read_bytes()).hexdigest()
    def git(*args):
        result = subprocess.run(['git', '-C', str(root), *args], capture_output=True, text=True)
        return result.stdout.strip() if result.returncode == 0 else 'unavailable'
    return dict(stamp_utc=datetime.now(timezone.utc).isoformat(), profile=os.environ.get('ELEVATOR_PROFILE','current'),
                commit=git('rev-parse','HEAD'), branch=git('branch','--show-current'),
                worktree=git('status','--porcelain'), files=files,artifact_sha256=artifacts,
                source_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
                               for p in sorted([*(root/'src').rglob('*.py'),*(root/'tools').glob('*.py'),
                                                *(root/'bash').glob('*.sh'),*root.glob('*.py')]) if '__pycache__' not in p.parts})


def load_site(root=ROOT):
    site = yaml.safe_load(profile_paths(root)['site.yaml'].read_text())
    domain = site['ros_domain_id']
    if type(domain) is not int or not 0 <= domain <= 232:
        raise ValueError('ros_domain_id must be an integer 0..232')
    if domain in (67, 74):
        raise ValueError('67/74 are reserved for this project simulation; use the real robot Domain')
    return site


def map_file(value):
    if not isinstance(value, str) or not value or not Path(value).is_absolute():
        raise ValueError('地図は実機上の絶対パスを指定してください')
    path = Path(value)
    config = yaml.safe_load(path.read_text())
    image = Path(config['image'])
    if not image.is_absolute():
        image = path.parent / image
    if not image.is_file():
        raise ValueError(f'地図画像がありません: {image}')


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def resolve_profile_file(value, directory):
    path = Path(value).expanduser()
    return (path if path.is_absolute() else directory / path).resolve()


def validate_bank(entry, directory):
    """Reject incomplete multi-cabin configurations before any ROS node starts."""
    if not entry.get('switch_map_after_exit') or entry.get('switch_map_before_exit'):
        raise ValueError('複数基モードは退出後の地図切替が必要です')
    if entry.get('exit_map_geometry_file') or entry.get('exit_map_initial_pose'):
        raise ValueError('複数基モードでは共有の到着形状・固定姿勢を使用しません')
    path = resolve_profile_file(entry['elevator_bank_config'], directory)
    bank = yaml.safe_load(path.read_text())
    elevators = bank.get('elevators') if isinstance(bank, dict) else None
    if not isinstance(elevators, list) or not elevators:
        raise ValueError('bankには実測済みの号機設定が1件以上必要です')
    timeout = bank.get('wait_timeout_sec', 90.)
    if not finite(timeout) or timeout <= 0:
        raise ValueError('bankの待機期限が不正です')
    sys.path.insert(0, str(ROOT/'src/elevator_space_navigation'))
    from elevator_space_navigation.elevator_bank import (
        load_bank_arrivals, DOOR_FRONT_KEYS, validate_door_front_parameters,
    )
    arrivals = load_bank_arrivals(elevators, path, entry['exit_map_yaml_path'])
    if len(arrivals) != len(elevators):
        raise ValueError('全号機に到着形状と到着waypointが必要です')
    ids, topics = set(), set()
    for cabin in elevators:
        index, topic = cabin.get('id'), cabin.get('door_topic')
        if type(index) is not int or index < 1 or index in ids:
            raise ValueError('bankの号機IDが不正または重複しています')
        if not isinstance(topic, str) or not topic.startswith('/') or topic in topics:
            raise ValueError('bankのドアtopicが不正または重複しています')
        ids.add(index); topics.add(topic)
        p = cabin.get('parameters')
        approach = cabin.get('approach')
        if not isinstance(p, dict) or not isinstance(approach, list) or len(approach) != 3 or not all(finite(v) for v in approach):
            raise ValueError('bankの接近点または形状が不正です')
        allowed = {'door_left_x','door_left_y','door_right_x','door_right_y',
                   'elevator_inside_sign','elevator_local_x_min','elevator_local_x_max',
                   'elevator_local_y_min','elevator_local_y_max','use_elevator_polygon',
                   'elevator_polygon_x','elevator_polygon_y'}
        allowed.update(DOOR_FRONT_KEYS + ('use_door_front_forbidden',))
        if set(p) - allowed:
            raise ValueError(f'EV{index}: bank形状に未対応の設定があります')
        validate_door_front_parameters(p)
        for name, value in p.items():
            values = value if isinstance(value, list) else [value]
            if any(type(v) not in (int, float, bool) or not math.isfinite(v) for v in values):
                raise ValueError(f'EV{index}: {name} は有限の実測値が必要です')
        for key in ('door_left_x','door_left_y','door_right_x','door_right_y','elevator_inside_sign',
                    'elevator_local_x_min','elevator_local_x_max','elevator_local_y_min','elevator_local_y_max'):
            if not finite(p.get(key)):
                raise ValueError(f'EV{index}: 実測値がありません: {key}')
        if p['elevator_inside_sign'] not in (-1, 1):
            raise ValueError(f'EV{index}: inside signが不正です')
        for prefix in ('elevator_local_x','elevator_local_y'):
            if p[prefix+'_min'] >= p[prefix+'_max']:
                raise ValueError(f'EV{index}: かご範囲が不正です')
        px, py = p.get('elevator_polygon_x'), p.get('elevator_polygon_y')
        if p.get('use_elevator_polygon') is not True or not isinstance(px, list) or not isinstance(py, list) or len(px) != len(py) or len(px) < 3 or not all(finite(v) for v in px+py):
            raise ValueError(f'EV{index}: 実測かご多角形が必要です')
        vertices = list(zip(px, py))
        turns = []
        for i in range(len(vertices)):
            a, b, c = vertices[i-2], vertices[i-1], vertices[i]
            turns.append((b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0]))
        if not (all(v > 1e-8 for v in turns) or all(v < -1e-8 for v in turns)):
            raise ValueError(f'EV{index}: かご多角形は凸形で頂点順が必要です')
        length = math.hypot(p['door_right_x']-p['door_left_x'],p['door_right_y']-p['door_left_y'])
        if length < .1:
            raise ValueError(f'EV{index}: ドア幅が不正です')
        ux, uy = (p['door_right_x']-p['door_left_x'])/length,(p['door_right_y']-p['door_left_y'])/length
        nx, ny = -uy*p['elevator_inside_sign'], ux*p['elevator_inside_sign']
        cx, cy = (p['door_left_x']+p['door_right_x'])/2,(p['door_left_y']+p['door_right_y'])/2
        x,y,yaw = approach; c,s = math.cos(yaw),math.sin(yaw)
        corners = [(x+c*dx-s*dy,y+s*dx+c*dy) for dx,dy in (
            (entry['robot_front_length'],entry['robot_left_width']),
            (entry['robot_front_length'],-entry['robot_right_width']),
            (-entry['robot_rear_length'],entry['robot_left_width']),
            (-entry['robot_rear_length'],-entry['robot_right_width']))]
        if max((qx-cx)*nx+(qy-cy)*ny for qx,qy in corners) >= -.3:
            raise ValueError(f'EV{index}: 接近点で全車体がドアから30cm以上外にありません')
    entry['elevator_bank_config'] = str(path)
    return bank, arrivals


def validate_departure_route(site, arrivals=None):
    route_file = site.get('departure_waypoint_file')
    if not isinstance(route_file, str) or not route_file:
        raise ValueError('複数基モードには出発waypointが必要です')
    route_path = Path(route_file).expanduser().resolve()
    route = yaml.safe_load(route_path.read_text())
    points = route.get('waypoints') if isinstance(route, dict) else None
    if not isinstance(points, list) or not points:
        raise ValueError('出発waypointが空です')
    elevator_points = []
    for index, point in enumerate(points):
        if (not isinstance(point, dict)
                or any(not finite(point.get(k)) for k in ('x','y','angle_radians'))
                or point.get('change_map')):
            raise ValueError('出発waypointに未記入・非有限値・地図切替タスクがあります')
        if point.get('elevator') is True:
            elevator_points.append(point.get('number', index + 1))
    if elevator_points != [site.get('departure_wait_waypoint_number')]:
        raise ValueError('共通待機点とelevator waypointが一致しません')
    if site.get('arrival_waypoint_file'):
        # A common onward route is valid only when every independently
        # verified cabin mapping names that exact route. Geometry stays
        # cabin-specific; a common route must never hide a missing mapping.
        shared = Path(site['arrival_waypoint_file']).expanduser().resolve()
        if not arrivals or any(Path(a['waypoint_file']).resolve() != shared
                               for a in arrivals.values()):
            raise ValueError('共有の到着waypointは全号機の検証済み経路と一致する必要があります')
    return route_path


def validate(root=ROOT, allow_unreviewed=False):
    paths=profile_paths(root)
    raw_site=yaml.safe_load(paths['site.yaml'].read_text())
    raw_entry=yaml.safe_load(paths['entry.local.yaml'].read_text())
    missing=[]
    def visit(value,prefix):
        if value is None:missing.append(prefix)
        elif isinstance(value,dict):
            for key,item in value.items():visit(item,prefix+'.'+str(key))
    for key in ('ros_domain_id','robot_workspace','mux_config'):
        if raw_site.get(key) is None:missing.append('site.yaml.'+key)
    mock=raw_site.get('stationary_mock_elevator') is True
    trial_flag = raw_site.get('allow_unreviewed_trial', False)
    if type(trial_flag) is not bool:
        raise ValueError('allow_unreviewed_trial は true/false で指定してください')
    trial = trial_flag and raw_site.get('elevator_mode') == 'bank'
    if trial_flag and not trial:
        raise ValueError('allow_unreviewed_trial は複数基設定のみで使えます')
    if raw_site.get('measurements_reviewed') is not True and not mock and not allow_unreviewed and not trial:
        missing.append('site.yaml.measurements_reviewed (実測未確認)')
    visit(raw_entry,'entry.local.yaml')
    geometry=raw_entry['elevator_entry_map_diff']['ros__parameters'].get('arrival_geometry_file')
    if raw_entry['elevator_entry_map_diff']['ros__parameters'].get('switch_map_before_exit') and geometry:
        gp=Path(geometry);gp=gp if gp.is_absolute() else profile_dir(root)/gp
        if gp.is_file():visit(yaml.safe_load(gp.read_text()),'arrival.local.yaml')
        else:missing.append('arrival_geometry_file (ファイルなし): '+str(gp))
    exit_geometry=raw_entry['elevator_entry_map_diff']['ros__parameters'].get('exit_map_geometry_file')
    if raw_entry['elevator_entry_map_diff']['ros__parameters'].get('switch_map_after_exit') and exit_geometry:
        gp=Path(exit_geometry);gp=gp if gp.is_absolute() else profile_dir(root)/gp
        if gp.is_file():visit(yaml.safe_load(gp.read_text()),'exit_map_geometry_file')
        else:missing.append('exit_map_geometry_file (ファイルなし): '+str(gp))
    if missing:raise ValueError('環境設定が未完了です。自動動作は開始できません:\n- '+'\n- '.join(missing))
    site = load_site(root)
    if site.get('measurements_reviewed') is not True and not mock and not allow_unreviewed and not trial:
        raise ValueError('実測値を確認し site.yaml の measurements_reviewed を true にしてください')
    if not isinstance(site.get('destination_floor', ''), str):
        raise ValueError('destination_floor は文字列または省略にしてください')
    cfg = yaml.safe_load(profile_paths(root)['entry.local.yaml'].read_text())
    door = cfg['elevator_door_node']['ros__parameters']
    entry = cfg['elevator_entry_map_diff']['ros__parameters']
    sys.path.insert(0, str(ROOT/'src/elevator_space_navigation'))
    from elevator_space_navigation.boarding_admission import validate_boarding_settings
    validate_boarding_settings(entry)
    from elevator_space_navigation.exiting_yield import validate_yield_settings
    validate_yield_settings(entry)
    from elevator_space_navigation.controller_weights import validate_controller_weight_settings
    validate_controller_weight_settings(entry)
    if type(entry.get('preboard_data_wait_enabled',False)) is not bool:
        raise ValueError('preboard_data_wait_enabled must be boolean')
    if entry.get('preboard_data_wait_enabled') and not entry.get('stop_latching_enabled',True):
        raise ValueError('乗車前のデータ待機には専用停止保持が必要です')
    geometry_path = entry.get('arrival_geometry_file')
    if isinstance(geometry_path,str) and geometry_path and not Path(geometry_path).is_absolute():
        entry['arrival_geometry_file']=str((profile_dir(root)/geometry_path).resolve())
    exit_geometry_path=entry.get('exit_map_geometry_file')
    if isinstance(exit_geometry_path,str) and exit_geometry_path and not Path(exit_geometry_path).is_absolute():
        entry['exit_map_geometry_file']=str((profile_dir(root)/exit_geometry_path).resolve())
    for params in (door, entry):
        if any(value is None for value in params.values()):
            raise ValueError('entry.local.yaml に null が残っています')
        for key, value in params.items():
            if isinstance(value, (int, float)) and not math.isfinite(value):
                raise ValueError(f'{key}: nonfinite value')
        if params.get('use_sim_time') is not False or params.get('use_odom_pose') is not False:
            raise ValueError('実機では use_sim_time/use_odom_pose は false を維持してください')
    for key in ('door_left_x', 'door_left_y', 'door_right_x', 'door_right_y', 'elevator_inside_sign'):
        if not finite(entry[key]) or entry[key] != door[key]:
            raise ValueError(f'ドア設定が不一致または未設定: {key}')
    if entry['elevator_inside_sign'] not in (-1., 1.):
        raise ValueError('elevator_inside_sign must be +1 or -1')
    if math.hypot(entry['door_left_x']-entry['door_right_x'], entry['door_left_y']-entry['door_right_y']) < .1:
        raise ValueError('ドア両端が近すぎます')
    for key in ('scan_topic', 'pose_topic', 'odom_topic'):
        if entry[key] != door[key]:
            raise ValueError(f'Door/Entry mismatch: {key}')
    source_door=entry.get('door_state_topic','/elevator_door_state')
    if source_door!=door.get('door_state_topic','/elevator_door_state'):
        raise ValueError('Door/Entry mismatch: door_state_topic')
    # Public task interfaces are shared with the existing robot waypoint and
    # operator tools; changing only one subscriber would silently disconnect it.
    for key,topic in (('lift_imu_state_topic','/elevator_imu_monitor/state'),
                      ('lift_floor_confirmation_topic','/elevator_floor_confirmation')):
        if entry.get(key,topic)!=topic:raise ValueError(key+' は既存連携の '+topic+' を使用してください')
    for key in ('robot_front_length', 'robot_rear_length', 'robot_left_width', 'robot_right_width', 'safe_distance', 'static_wall_clearance'):
        if not finite(entry[key]) or entry[key] <= 0:
            raise ValueError(f'{key} must be measured and positive')
    for prefix in ('elevator_local_x', 'elevator_local_y', 'door_front_local_x', 'door_front_local_y'):
        lo, hi = entry[prefix+'_min'], entry[prefix+'_max']
        if not finite(lo) or not finite(hi) or lo >= hi:
            raise ValueError(f'{prefix}: invalid bounds')
    for key in ('manual_exit_local_x', 'manual_exit_local_y'):
        if not finite(entry[key]):
            raise ValueError(key)
    if entry['manual_exit_local_y'] + entry['robot_front_length'] >= -.05:
        raise ValueError('退出目標を車体全体が外に出る位置にしてください')
    required_true = ('stop_latching_enabled', 'use_full_door_cycle', 'use_door_open_check', 'use_exiting_person_wait')
    required_false = ('start_immediately', 'auto_start_on_closed', 'hold_door_open_during_exit', 'reset_amcl_from_odom_before_exit')
    if any(entry.get(k) is not True for k in required_true) or any(entry.get(k, False) is not False for k in required_false):
        raise ValueError('実機検証用の監視・停止・手動開始設定が変更されています')
    if mock:
        if site.get('mock_geometry_reviewed') is not True:
            raise ValueError('模擬かごの地図・ドア座標を確認してください (mock_geometry_reviewed)')
        if (entry.get('verify_active_map') is not True or entry.get('lift_cycle_enabled') is not False or entry.get('switch_map_before_exit') is not False
                or entry.get('switch_map_after_exit') is not False or entry.get('lift_auto_exit_after_stop_open') is not False
                or entry.get('preboard_data_wait_enabled') is not False):
            raise ValueError('地上模擬かごは昇降待ち・地図切替・自動退出を無効にしてください')
    elif entry.get('lift_cycle_enabled') is not True:
        raise ValueError('実機では lift_cycle_enabled=true が必要です')
    bank_mode = site.get('elevator_mode', 'fixed')
    if bank_mode not in ('fixed', 'bank'):
        raise ValueError('elevator_mode は fixed または bank が必要です')
    if not entry.get('door_command_topic', '').startswith('/elevator_test/unused_'):
        raise ValueError('人によるボタン操作の設定を維持してください')
    if bank_mode == 'fixed' and entry.get('elevator_bank_config'):
        raise ValueError('1基固定モードでbankは指定できません')
    if bank_mode == 'bank' and not entry.get('elevator_bank_config'):
        raise ValueError('複数基モードにはbank設定が必要です')
    if bank_mode == 'bank':
        _, arrivals = validate_bank(entry, profile_dir(root))
        validate_departure_route(site, arrivals)
    if entry.get('cmd_vel_topic') != '/cmd_vel_stop' or entry.get('safety_lock_topic') != '/elevator_safety_stop':
        raise ValueError('専用停止経路を維持してください')
    for key in ('voice_exit_door_not_visible_enabled', 'entry_door_check_once', 'exit_door_check_once', 'lift_start_after_body_stop', 'lift_exit_door_after_imu_stop', 'lift_auto_exit_after_stop_open', 'lift_allow_closed_continuation',
                'switch_map_before_exit','switch_map_after_exit','lift_require_human_destination'):
        if type(entry.get(key, False)) is not bool:
            raise ValueError(key + ' must be boolean')
    if entry.get('lift_auto_exit_after_stop_open', False) and not entry.get('lift_exit_door_after_imu_stop', False):
        raise ValueError('自動退出にはIMU停止確認後の新しいドア判定が必要です')
    if entry.get('lift_start_after_body_stop', False) and not (
            entry.get('lift_cycle_enabled', False) and entry.get('lift_exit_door_after_imu_stop', False)):
        raise ValueError('本体停止後の昇降待ちには昇降監視と停止後のドア観測が必要です')
    if entry.get('lift_allow_closed_continuation', False) and not (
            entry.get('lift_cycle_enabled', False) and entry.get('lift_exit_door_after_imu_stop', False)):
        raise ValueError('閉扉中の再昇降には昇降監視と停止後のドア観測が必要です')
    if entry.get('switch_map_before_exit', False):
        if entry.get('switch_map_after_exit', False) or not entry.get('lift_exit_door_after_imu_stop', False):
            raise ValueError('退出前の地図切替設定が競合しています')
        if entry['pose_topic']!='/amcl_pose':raise ValueError('退出前切替は/amcl_poseを使用してください')
        if entry.get('arrival_door_state_topic','/elevator_arrival_door_state')==source_door:
            raise ValueError('出発側と到着側のドアtopicは分けてください')
        sys.path.insert(0, str(root/'src/elevator_space_navigation'))
        from elevator_space_navigation.arrival_geometry import load_geometry
        geometry = load_geometry(entry['arrival_geometry_file'])
        map_file(geometry['map_yaml_path'])
        from elevator_space_navigation.map_identity import file_identity
        file_identity(geometry['map_yaml_path'])
        file_identity(entry['map_yaml_path'])
        arrival_door_parameters(cfg)
        for settings in (door,arrival_door_parameters(cfg)):
            for key in DOOR_OBSERVATION_KEYS:
                if key == 'door_inside_plane_offset_m':
                    value=settings.get(key,0.)
                    if not finite(value) or value<0:raise ValueError(key+' must be finite and nonnegative')
                    continue
                if key in settings and (not finite(settings[key]) or settings[key]<=0):raise ValueError(key+' must be positive')
            for key in ('door_open_ratio','door_closed_ratio'):
                if settings.get(key,.5)>1:raise ValueError(key+' must be <=1')
            width=math.hypot(settings['door_right_x']-settings['door_left_x'],settings['door_right_y']-settings['door_left_y'])
            if width/2<=settings.get('door_detection_x_margin',.12):raise ValueError('ドア観測幅が0以下です。ドア両端とmarginを確認してください')
            if type(settings.get('door_min_observation_beams',5)) is not int:raise ValueError('door_min_observation_beams must be integer')
        for key in ('arrival_initial_pose','arrival_exit_local_pose','entry_fixed_local_pose'):
            pose=entry.get(key,[])
            if pose and (len(pose)!=3 or not all(finite(v) for v in pose)):
                raise ValueError(key+' must be [x,y,yaw] or []')
        exit_pose=entry.get('arrival_exit_local_pose',[])
        if exit_pose:
            _,depth,yaw=exit_pose
            extent=abs(math.sin(yaw))*max(entry['robot_front_length'],entry['robot_rear_length'])+abs(math.cos(yaw))*max(entry['robot_left_width'],entry['robot_right_width'])
            if depth+extent>=-.05:raise ValueError('arrival_exit_local_pose: 車体全体がドア外に出ません')
        from elevator_space_navigation.arrival_geometry import footprint_inside,frame
        dimensions=tuple(entry[k] for k in ('robot_front_length','robot_rear_length','robot_left_width','robot_right_width'))
        if entry.get('arrival_initial_pose') and not footprint_inside(entry['arrival_initial_pose'],geometry,dimensions):
            raise ValueError('arrival_initial_pose: 車体全体が到着かご内にありません')
        fixed=entry.get('entry_fixed_local_pose',[])
        if fixed:
            cx,cy,angle=frame(entry);sign=entry['elevator_inside_sign'];x,y,yaw=fixed
            pose=(cx+math.cos(angle)*x-math.sin(angle)*sign*y,
                  cy+math.sin(angle)*x+math.cos(angle)*sign*y,angle+yaw)
            if not footprint_inside(pose,entry,dimensions):raise ValueError('entry_fixed_local_pose: 車体全体が出発かご内にありません')
        for key in ('arrival_map_timeout_sec','arrival_pose_settle_sec','arrival_pose_tolerance_m','arrival_yaw_tolerance_rad',
                    'arrival_max_xy_std_m','arrival_max_yaw_std_rad'):
            if key in entry and (not finite(entry[key]) or entry[key]<=0):raise ValueError(key+' must be positive')
    mode = entry.get('arrival_exit_mode', 'auto')
    if mode not in ('auto','map_only','preview','manual'):
        raise ValueError('arrival_exit_mode: auto / map_only / preview / manual')
    if mode != 'auto' and not entry.get('switch_map_before_exit', False):
        raise ValueError('段階試験には switch_map_before_exit=true が必要です')
    if type(site.get('require_human_destination',False)) is not bool:raise ValueError('require_human_destination must be boolean')
    if (site.get('require_human_destination', False) or entry.get('lift_require_human_destination',False)) and entry.get('lift_auto_exit_after_stop_open', False):
        raise ValueError('この環境は人の目的階確認が必要です。lift_auto_exit_after_stop_open=false にしてください')
    map_file(entry['map_yaml_path'])
    if entry.get('switch_map_after_exit'):
        map_file(entry['exit_map_yaml_path'])
        from elevator_space_navigation.map_identity import file_identity
        file_identity(entry['exit_map_yaml_path'])
        file_identity(entry['map_yaml_path'])
        if entry['pose_topic']!='/amcl_pose' or entry.get('use_odom_pose',False):
            raise ValueError('退出後切替は/amcl_poseを使用してください')
        geometry_path=entry.get('exit_map_geometry_file')
        if geometry_path:
            from elevator_space_navigation.arrival_geometry import load_geometry
            geometry=load_geometry(geometry_path)
            if Path(geometry['map_yaml_path']).resolve()!=Path(entry['exit_map_yaml_path']).resolve():
                raise ValueError('exit_map_geometry_file and exit_map_yaml_path must refer to the same map')
            if entry['elevator_inside_sign']!=geometry['elevator_inside_sign']:
                raise ValueError('Post-exit door ordering must use the same inside sign')
        elif bank_mode != 'bank':
            pose = entry.get('exit_map_initial_pose', [])
            if len(pose) != 3 or not all(finite(v) for v in pose):
                raise ValueError('exit_map_initial_pose must be [x,y,yaw]')
        for key,default in (('exit_map_switch_timeout_sec',30.),('exit_map_localization_wait_sec',2.)):
            value=entry.get(key,default)
            if not finite(value) or value<0 or (key=='exit_map_switch_timeout_sec' and value==0):
                raise ValueError(key+' is invalid')
    imu = yaml.safe_load(profile_paths(root)['imu.local.yaml'].read_text())['elevator_imu_monitor']['ros__parameters']
    if not isinstance(imu.get('imu_topic'), str) or not imu['imu_topic'].startswith('/'):
        raise ValueError('IMU topic must be absolute')
    if imu.get('use_sim_time', False) is not False:
        raise ValueError('IMU must use real time')
    return site, cfg


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'check'
    try:
        if mode == 'env':
            site = load_site()
            values = {'ELEVATOR_TEST_ROBOT_WS': str(Path(site['robot_workspace']).expanduser().resolve()),
                      'ELEVATOR_TEST_DOMAIN': str(site['ros_domain_id']),
                      'ELEVATOR_TEST_MUX': str(Path(site['mux_config']).expanduser().resolve()),
                      'ELEVATOR_TEST_PARAMS': str(profile_paths()['entry.local.yaml']),
                      'ELEVATOR_TEST_IMU_PARAMS': str(profile_paths()['imu.local.yaml']),
                      'ELEVATOR_TEST_SITE': str(profile_paths()['site.yaml'])}
            print('\n'.join('export '+key+'='+shlex.quote(value) for key, value in values.items()))
        elif mode == 'check':
            site, _ = validate()
            print('試験設定チェックOK（座標は画像推定・実測未確認。起動後の走行は現地確認が必要）'
                  if site.get('allow_unreviewed_trial') else
                  '設定チェックOK（実機の安全・走行確認を意味しません）')
        elif mode == 'draft-check':
            site, _ = validate(allow_unreviewed=True)
            print('地図・座標案の設定チェックOK（試験用の通常起動は可能・実測未確認）'
                  if site.get('allow_unreviewed_trial') else
                  '地図・座標案の設定チェックOK（実機起動不可：実測未確認）')
        elif mode == 'snapshot':
            print(json.dumps(snapshot(), ensure_ascii=False, indent=2))
        elif mode == 'topics':
            from recording_profile import recording_profile
            print('\n'.join(recording_profile(ROOT)['topics']))
        else:
            raise ValueError('env / check / draft-check / snapshot')
    except (ValueError, KeyError, OSError, TypeError) as exc:
        print(str(exc), file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
