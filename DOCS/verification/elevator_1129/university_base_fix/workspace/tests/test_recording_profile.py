"""Recorder configuration and save lifecycle; no ROS nodes or DDS traffic."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from configure import load_site
from record_elevator_bag import prepare_run, record_and_finalize
from recording_profile import launcher_profile, recording_profile
from bag_content_check import check_bag_content


LAUNCHER = r'''#!/bin/bash
touch "$THIS_MUST_NEVER_BE_EXECUTED"
ros2 bag record -o "$CURRENT_BAG_PATH" \
  --storage mcap \
  --storage-config-file "${_ROBOTBASE_SCRIPT_WS}/params/common/rosbag_mcap.yaml" \
  --disable-keyboard-controls "${RECORD_TIME_OPTIONS[@]}" \
  --all-services --include-hidden-topics --topics \
  "${RECORD_CLOCK_TOPICS[@]}" /scan3 /map /plan /navigate_to_pose/_action/feedback &
'''


@pytest.fixture
def configured(tmp_path, monkeypatch):
    monkeypatch.delenv('ELEVATOR_PROFILE', raising=False)
    robot = tmp_path / 'launcher workspace'
    script = robot / 'bash/startup_bash/record_rosbag.sh'
    script.parent.mkdir(parents=True)
    script.write_text(LAUNCHER)
    storage = robot / 'params/common/rosbag_mcap.yaml'
    storage.parent.mkdir(parents=True)
    storage.write_text('compression: Zstd\nnoSummary: false\nnoMessageIndex: false\n')
    finalizer = robot / 'tools/finalize_rosbag.py'
    finalizer.parent.mkdir()
    finalizer.write_text('import sys\nfrom pathlib import Path\n'
                         'sys.exit(0 if (Path(sys.argv[1]) / "closed").is_file() else 3)\n')
    config = tmp_path / 'config'; config.mkdir()
    (config / 'site.yaml').write_text(yaml.safe_dump(dict(robot_workspace=str(robot), ros_domain_id=54)))
    (config / 'entry.local.yaml').write_text(yaml.safe_dump(dict(elevator_entry_map_diff=dict(ros__parameters=dict(
        scan_topic='/custom_scan', door_state_topic='/departure_door', arrival_door_state_topic='/arrival_door')))))
    (config / 'imu.local.yaml').write_text(yaml.safe_dump(dict(elevator_imu_monitor=dict(ros__parameters=dict(imu_topic='/imu/raw')))))
    (config / 'record_qos.yaml').write_bytes((ROOT / 'config/record_qos.yaml').read_bytes())
    return tmp_path, robot, script


def test_launcher_command_is_data_and_real_time_placeholders_are_removed(configured, monkeypatch):
    root, robot, _ = configured
    marker = root / 'must_not_exist'
    monkeypatch.setenv('THIS_MUST_NEVER_BE_EXECUTED', str(marker))
    profile = launcher_profile(robot)
    assert not marker.exists()
    assert profile['topics'] == ['/scan3', '/map', '/plan', '/navigate_to_pose/_action/feedback']
    assert '--all-services' in profile['options'] and '--include-hidden-topics' in profile['options']
    assert '--use-sim-time' not in profile['options']
    assert not any('$' in s for s in profile['options'])


def test_new_launcher_topics_are_inherited_without_copying_lists(configured):
    root, _, script = configured
    script.write_text(script.read_text().replace('/scan3 /map', '/new_launcher_topic /scan3 /map'))
    profile = recording_profile(root)
    assert '/new_launcher_topic' in profile['topics']
    assert set(profile['launcher']['topics']) <= set(profile['topics'])
    assert len(profile['topics']) == len(set(profile['topics']))
    assert {'/elevator_score_markers', '/elevator_geometry_markers', '/elevator_candidate_diagnostics',
            '/elevator_entry_state', '/custom_scan', '/imu/raw', '/arrival_door', '/departure_door'} <= set(profile['topics'])


@pytest.mark.parametrize('replacement', [
    ('/scan3 /map', '$UNSUPPORTED /map'),
    ('--all-services', ''), ('--include-hidden-topics', ''),
    ('--storage mcap', '--storage sqlite3'),
])
def test_incompatible_launcher_format_cannot_silently_record_less(configured, replacement):
    _, robot, script = configured
    script.write_text(script.read_text().replace(*replacement))
    with pytest.raises(ValueError): launcher_profile(robot)


def test_snapshot_preserves_exact_options_topics_storage_and_qos(configured):
    root, _, _ = configured
    profile = recording_profile(root)
    run, command = prepare_run(root, profile, {'profile': 'current'})
    manifest = json.loads((run / 'manifest.json').read_text())
    assert manifest['recording']['launcher']['source_sha256'] == profile['launcher']['source_sha256']
    assert manifest['recording']['command'] == command
    assert (run / 'recording_topics.txt').read_text().splitlines() == profile['topics']
    assert command[:3] == ['ros2', 'bag', 'record']
    assert command[command.index('--storage-config-file')+1] == str(run / 'rosbag_mcap.yaml')
    assert command[command.index('--qos-profile-overrides-path')+1] == str(run / 'record_qos.yaml')
    assert (run / 'rosbag_mcap.yaml').read_bytes() == Path(profile['launcher']['storage_config']).read_bytes()
    qos = yaml.safe_load((run / 'record_qos.yaml').read_text())
    for topic in ('/tf_static', '/map', '/elevator_score_markers', '/elevator_geometry_markers', '/elevator_candidate_diagnostics'):
        assert qos[topic]['durability'] == 'transient_local'
        assert qos[topic]['reliability'] == 'reliable'


def test_current_profile_contains_every_launcher_topic(monkeypatch):
    monkeypatch.delenv('ELEVATOR_PROFILE', raising=False)
    source = Path(load_site()['robot_workspace']).expanduser() / 'bash/startup_bash/record_rosbag.sh'
    if not source.is_file(): pytest.skip('ランチャーがない環境ではfixtureで確認')
    profile = recording_profile(ROOT)
    assert set(profile['launcher']['topics']) <= set(profile['topics'])
    assert {'/plan', '/global_costmap/costmap', '/local_costmap/costmap',
            '/follow_path/_action/feedback', '/navigate_to_pose/_action/feedback'} <= set(profile['topics'])


def test_all_current_thresholds_are_90():
    from elevator_space_navigation.boarding_admission import AREA_DEFAULTS
    assert set(AREA_DEFAULTS.values()) == {90.}
    for path in (ROOT / 'config/entry.local.yaml', ROOT / 'config/profiles/nakanoshima/entry.local.yaml'):
        entry = yaml.safe_load(path.read_text())['elevator_entry_map_diff']['ros__parameters']
        assert all(entry[key] == 90. for key in AREA_DEFAULTS)


@pytest.mark.parametrize('failure', ['writer', 'finalizer'])
def test_failure_is_not_reported_as_save_complete(configured, failure, capsys):
    root, _, _ = configured
    profile = recording_profile(root)
    run, _ = prepare_run(root, profile, {})
    if failure == 'writer':
        command = [sys.executable, '-c', 'raise SystemExit(7)']
    else:
        command = [sys.executable, '-c', 'pass']
    assert record_and_finalize(run, command, profile['launcher']['finalizer']) == 1
    result = json.loads((run / 'record_result.json').read_text())
    assert not result['save_verified']
    assert '保存が完了しました' not in capsys.readouterr().out


# The replacement CLI uses the real MCAP writer but no ROS context, DDS, robot
# nodes or network. It writes representative markers and matching area metrics.
FAKE_ROS2 = '''#!/usr/bin/env python3
import json, pathlib, signal, sys, time
import rosbag2_py
from rclpy.serialization import serialize_message
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
assert '--all-services' in sys.argv and '--include-hidden-topics' in sys.argv
assert '--qos-profile-overrides-path' in sys.argv
directory = pathlib.Path(sys.argv[sys.argv.index('-o')+1])
writer = rosbag2_py.SequentialWriter()
writer.open(rosbag2_py.StorageOptions(uri=str(directory), storage_id='mcap',
    storage_config_uri=sys.argv[sys.argv.index('--storage-config-file')+1]), rosbag2_py.ConverterOptions('', ''))
marker = Marker(); marker.header.frame_id = 'map'; marker.id = 1
marker.type = Marker.CUBE; marker.scale.x = marker.scale.y = .1
markers = MarkerArray(markers=[marker])
stats = dict(evaluated_at=100., total_count=100, danger_rate=35., unknown_rate=20., free_rate=45.)
diagnostic = String(data=json.dumps(dict(evaluated_at=100., area_stats=stats)))
for i, (topic, kind, msg) in enumerate([
    ('/elevator_geometry_markers', 'visualization_msgs/msg/MarkerArray', markers),
    ('/elevator_score_markers', 'visualization_msgs/msg/MarkerArray', markers),
    ('/elevator_candidate_diagnostics', 'std_msgs/msg/String', diagnostic)]):
    writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=topic, type=kind, serialization_format='cdr'))
    writer.write(topic, serialize_message(msg), 100000000000)
def stop(*_):
    global writer
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    time.sleep(.1)
    del writer
    (directory / 'closed').touch()
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
(directory / 'ready').touch()
while True: time.sleep(.02)
'''


@pytest.mark.parametrize('stop_signal', [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_gui_stop_flushes_mcap_markers_and_ratios(configured, stop_signal):
    rosbag = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    root, _, _ = configured
    profile = recording_profile(root)
    run, command = prepare_run(root, profile, {})
    cli = root / 'ros2'; cli.write_text(FAKE_ROS2); cli.chmod(0o755)
    env = dict(os.environ, PATH=str(root) + ':' + os.environ['PATH'])
    worker = ('import json,sys; sys.path.insert(0,sys.argv[4]); '
              'from record_elevator_bag import record_and_finalize; '
              'sys.exit(record_and_finalize(sys.argv[1],json.loads(sys.argv[2]),sys.argv[3]))')
    proc = subprocess.Popen([sys.executable, '-c', worker, str(run), json.dumps(command),
                             profile['launcher']['finalizer'], str(ROOT / 'tools')], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 10.
        while not (run / 'bag/ready').exists():
            assert proc.poll() is None, proc.communicate()[0]
            assert time.monotonic() < deadline
            time.sleep(.02)
        proc.send_signal(stop_signal)
        time.sleep(.03)
        proc.send_signal(stop_signal)  # Repeated stop must not interrupt saving.
        output, _ = proc.communicate(timeout=10)
        assert proc.returncode == 0, output + (run / 'recording.log').read_text()
        assert '保存が完了しました' in output
        result = json.loads((run / 'record_result.json').read_text())
        assert result['save_verified'] and result['content_verified']
        assert result['content_check']['topics']['/elevator_candidate_diagnostics']['usable_count'] == 1
        assert (run / 'bag/metadata.yaml').is_file()
        reader = rosbag.SequentialReader()
        reader.open(rosbag.StorageOptions(uri=str(run / 'bag'), storage_id='mcap'), rosbag.ConverterOptions('', ''))
        messages = {}
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            messages[topic] = (data, stamp)
        markers = deserialize_message(messages['/elevator_score_markers'][0], MarkerArray)
        stats = json.loads(deserialize_message(messages['/elevator_candidate_diagnostics'][0], String).data)['area_stats']
        assert len(markers.markers) == 1 and stats['danger_rate'] == 35.
        assert messages['/elevator_score_markers'][1] == messages['/elevator_candidate_diagnostics'][1]
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGTERM)
            proc.communicate(timeout=10)


def make_offline_bag(run, mode):
    rosbag = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray

    writer = rosbag.SequentialWriter()
    writer.open(rosbag.StorageOptions(uri=str(run / 'bag'), storage_id='mcap'),
                rosbag.ConverterOptions('', ''))
    marker = Marker(action=Marker.ADD)
    stats = dict(total_count=100, danger_rate=35., unknown_rate=20., free_rate=45.)
    payload = dict(valid=True, area_stats=stats)
    if mode == 'reset_only':
        marker.action = Marker.DELETEALL
        payload = dict(valid=False, area_stats=None, cells=[])
    elif mode == 'zero_candidates':
        stats['total_count'] = 0
    elif mode == 'nonfinite_ratio':
        stats['danger_rate'] = float('nan')
    samples = [
        ('/elevator_geometry_markers', 'visualization_msgs/msg/MarkerArray', MarkerArray(markers=[marker])),
        ('/elevator_score_markers', 'visualization_msgs/msg/MarkerArray', MarkerArray(markers=[marker])),
        ('/elevator_candidate_diagnostics', 'std_msgs/msg/String', String(data=json.dumps(payload))),
    ]
    if mode == 'missing_all':
        samples = [('/unrelated_test_topic', 'std_msgs/msg/String', String(data='offline'))]
    elif mode in ('missing_markers', 'missing_ratios'):
        samples = [s for s in samples if (s[0] == '/elevator_candidate_diagnostics') == (mode == 'missing_markers')]
    for i, (topic, kind, message) in enumerate(samples):
        writer.create_topic(rosbag.TopicMetadata(id=i, name=topic, type=kind, serialization_format='cdr'))
        writer.write(topic, serialize_message(message), 100000000000)
    del writer
    (run / 'bag/closed').touch()


@pytest.mark.parametrize('mode', [
    'missing_all', 'missing_markers', 'missing_ratios', 'reset_only',
    'zero_candidates', 'nonfinite_ratio',
])
def test_incomplete_bag_is_saved_but_not_reported_complete(configured, mode, capsys):
    root, _, _ = configured
    profile = recording_profile(root)
    run, _ = prepare_run(root, profile, {})
    make_offline_bag(run, mode)
    assert record_and_finalize(run, [sys.executable, '-c', 'pass'], profile['launcher']['finalizer']) == 3
    result = json.loads((run / 'record_result.json').read_text())
    assert result['save_verified'] and not result['content_verified']
    assert not result['content_check']['complete']
    assert '保存が完了しました' not in capsys.readouterr().out
    assert (run / 'bag/metadata.yaml').is_file()
    assert list((run / 'bag').glob('*.mcap'))  # Incomplete content is retained.


def test_valid_bag_content_counts_actual_usable_payloads(configured):
    root, _, _ = configured
    profile = recording_profile(root)
    run, _ = prepare_run(root, profile, {})
    make_offline_bag(run, 'valid')
    check = check_bag_content(run / 'bag')
    assert check['complete']
    assert all(c['message_count'] == c['usable_count'] == 1 for c in check['topics'].values())


def test_content_reader_failure_is_distinct_from_file_save_failure(configured, monkeypatch, capsys):
    root, _, _ = configured
    profile = recording_profile(root)
    run, _ = prepare_run(root, profile, {})
    (run / 'bag').mkdir(); (run / 'bag/closed').touch()
    def fail(_):
        raise RuntimeError('unreadable bag')
    monkeypatch.setattr('record_elevator_bag.check_bag_content', fail)
    assert record_and_finalize(run, [sys.executable, '-c', 'pass'], profile['launcher']['finalizer']) == 4
    result = json.loads((run / 'record_result.json').read_text())
    assert result['save_verified'] and not result['content_verified']
    assert result['content_check']['error'] == 'unreadable bag'
    assert '保存が完了しました' not in capsys.readouterr().out
