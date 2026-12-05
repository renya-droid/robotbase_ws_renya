"""Read the launcher's recorder command as data; never source or execute it."""
import hashlib
from pathlib import Path
import shlex

import yaml

ELEVATOR_TOPICS = (
    '/elevator_entry_state', '/elevator_status', '/elevator_imu_monitor/state',
    '/elevator_safety_events', '/elevator_floor_confirmation', '/elevator_manual_command',
    '/elevator_safety_stop', '/cmd_vel_stop', '/elevator_map_switch_done',
    '/elevator_navigation_goal', '/elevator_exit_preview', '/elevator_experiment_result',
    '/elevator_geometry_markers', '/elevator_score_markers', '/elevator_evidence_markers',
    '/elevator_candidate_diagnostics',
    '/elevator_entry_decision', '/elevator_motion_distance', '/elevator_observation_diagnostics',
    '/elevator_motion_context', '/elevator_sweep_evaluation',
)


def launcher_profile(workspace):
    workspace = Path(workspace).expanduser().resolve()
    source = workspace / 'bash/startup_bash/record_rosbag.sh'
    content = source.read_text()
    tokens = shlex.split(content.replace('\\\n', ' '), comments=True)
    starts = [i for i in range(len(tokens) - 2) if tokens[i:i+3] == ['ros2', 'bag', 'record']]
    if len(starts) != 1:
        raise ValueError('ランチャーのros2 bag recordコマンドを一意に取得できません: ' + str(source))
    start = starts[0] + 3
    end = tokens.index('&', start)
    args = tokens[start:end]
    topics_at = args.index('--topics')
    topics = [t for t in args[topics_at+1:] if t != '${RECORD_CLOCK_TOPICS[@]}']
    options = args[:topics_at]
    # Explicitly handle the launcher's output and real/sim placeholders. Other
    # shell expansions are rejected rather than evaluated or silently dropped.
    output_at = options.index('-o')
    if options[output_at+1] != '$CURRENT_BAG_PATH':
        raise ValueError('ランチャーの保存先指定が変わっています')
    del options[output_at:output_at+2]
    options = [t.replace('${_ROBOTBASE_SCRIPT_WS}', str(workspace))
               for t in options if t != '${RECORD_TIME_OPTIONS[@]}']
    if any('$' in t or '`' in t for t in options):
        raise ValueError('ランチャーの記録オプションに未対応の変数があります')
    if any(not t.startswith('/') or any(c.isspace() for c in t) or '$' in t for t in topics):
        raise ValueError('ランチャーの記録topicを取得できません')
    if options[options.index('--storage')+1] != 'mcap':
        raise ValueError('ランチャーの記録形式がMCAPではありません')
    for option in ('--include-hidden-topics', '--all-services', '--disable-keyboard-controls'):
        if option not in options:
            raise ValueError('ランチャーの必須記録オプションがありません: ' + option)
    storage = Path(options[options.index('--storage-config-file')+1])
    finalizer = workspace / 'tools/finalize_rosbag.py'
    if not storage.is_file() or not finalizer.is_file():
        raise ValueError('ランチャーのMCAP設定または保存確認ツールがありません')
    return dict(source=str(source), source_sha256=hashlib.sha256(content.encode()).hexdigest(),
                options=options, topics=topics, storage_config=str(storage), finalizer=str(finalizer))


def recording_profile(root):
    from configure import load_site, profile_paths

    root = Path(root)
    paths = profile_paths(root)
    site = load_site(root)
    entry = yaml.safe_load(paths['entry.local.yaml'].read_text())['elevator_entry_map_diff']['ros__parameters']
    imu = yaml.safe_load(paths['imu.local.yaml'].read_text())['elevator_imu_monitor']['ros__parameters']
    base = launcher_profile(site['robot_workspace'])
    extra = site.get('extra_record_topics', ['/odom/filtered', '/hokuyo_scan_filtered'])
    if not isinstance(extra, list):
        raise ValueError('extra_record_topics must be a list')
    additional = [entry.get(k, d) for k, d in (
        ('scan_topic', '/scan3'), ('pose_topic', '/amcl_pose'), ('odom_topic', '/odom'),
        ('entry_start_topic', '/elevator_entry_start'), ('door_state_topic', '/elevator_door_state'),
        ('arrival_door_state_topic', '/elevator_arrival_door_state'),
    )] + [imu['imu_topic']] + list(ELEVATOR_TOPICS) + extra
    if entry.get('exiting_yield_enabled', False):
        additional.extend(('/backup/_action/status', '/backup/_action/feedback'))
    if entry.get('exiting_yield_return_to_wait', False):
        additional.extend(('/drive_on_heading/_action/status', '/drive_on_heading/_action/feedback'))
    bank_file = entry.get('elevator_bank_config')
    if bank_file:
        bank_path = Path(bank_file).expanduser()
        if not bank_path.is_absolute():
            bank_path = paths['entry.local.yaml'].parent / bank_path
        bank = yaml.safe_load(bank_path.read_text())
        additional.extend(cabin['door_topic'] for cabin in bank['elevators'])
    if any(not isinstance(t, str) or not t.startswith('/') or any(c.isspace() for c in t) for t in additional):
        raise ValueError('記録topicは空白を含まない絶対名が必要です')
    topics = list(dict.fromkeys(base['topics'] + additional))
    qos = root / 'config/record_qos.yaml'
    if not qos.is_file():
        raise ValueError('記録用QoS設定がありません: ' + str(qos))
    return dict(launcher=base, topics=topics,
                elevator_additional_topics=[t for t in topics if t not in base['topics']],
                qos_config=str(qos))


def record_command(profile, output, storage_config, qos_config):
    options = list(profile['launcher']['options'])
    options[options.index('--storage-config-file')+1] = str(storage_config)
    return ['ros2', 'bag', 'record', '-o', str(output), *options,
            '--qos-profile-overrides-path', str(qos_config), '--topics', *profile['topics']]
