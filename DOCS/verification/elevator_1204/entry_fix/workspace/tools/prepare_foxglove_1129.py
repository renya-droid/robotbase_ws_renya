#!/usr/bin/env python3
"""Prepare local Foxglove files for the last elevator recording on 2026-11-29.

Reads bag metadata and copies MCAP files. It never starts or publishes ROS.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
from zoneinfo import ZoneInfo

import yaml

ROOT = Path(__file__).resolve().parents[1]
JST = ZoneInfo('Asia/Tokyo')
MAGIC = b'\x89MCAP0\r\n'


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def local_time(ns):
    return datetime.fromtimestamp(ns/1e9, JST).isoformat(timespec='milliseconds')


def layout(info, elevator):
    topics = {t['topic_metadata']['name'] for t in info['topics_with_message_count'] if t['message_count'] > 0}
    template = json.loads((ROOT/'foxglove/elevator_success_20261121.layout.json').read_text())
    view = next(v for k, v in template['configById'].items() if k.startswith('3D!'))
    view['cameraState']['targetOffset'] = [227., 13., 0.]
    view['cameraState']['distance'] = 12 if elevator else 35
    view['title'] = view['foxglovePanelTitle'] = ('11/29 14:05 最後のエレベータ試験' if elevator else '11/29 15:36 最後の通常走行')
    view['topics'] = {name: settings for name, settings in view['topics'].items() if name in topics}
    for name, color in (('/hokuyo_scan', '#70c8ff'), ('/elevator_geometry_markers', None),
                        ('/elevator_score_markers', None), ('/elevator_evidence_markers', None)):
        if name in topics:
            view['topics'][name] = dict(visible=True)
            if color:
                view['topics'][name].update(pointSize=2, colorMode='flat', flatColor=color)
    configs = {'3D!nov29': view}
    raw = [('/elevator_status', 'elevator_status / 入室・昇降の状態'),
           ('/elevator_entry_state', '制御フェーズ・監視状態'),
           ('/elevator_candidate_diagnostics', '停止候補・選択した座標'),
           ('/elevator_imu_monitor/state', 'IMU昇降判定'),
           ('/elevator_experiment_result', '実験結果'),
           ('/rosout', '記録されたログ'),
           ('/elevator_geometry_markers', 'MarkerArray / かご・ドア・禁止領域'),
           ('/elevator_score_markers', 'MarkerArray / 停止候補・選択目標'),
           ('/elevator_evidence_markers', 'MarkerArray / 観測根拠')]
    if not elevator:
        raw = [('/rosout', 'waypoint・Nav2のログ'), ('/amcl_pose', '地図上の自己位置'),
               ('/navigate_to_pose/_action/status', 'Nav2の状態')]
    panels = []
    topic_panels = {}
    for topic, title in raw:
        if topic not in topics:
            continue
        panel = 'RawMessages!nov29_' + str(len(panels))
        configs[panel] = dict(topicPath=topic, title=title, foxglovePanelTitle=title,
                             diffEnabled=False, diffMethod='custom', diffTopicPath='', showFullMessageForDiff=False)
        panels.append(panel)
        topic_panels[topic] = panel
    right = panels[-1]
    for panel in reversed(panels[:-1]):
        right = dict(direction='column', first=panel, second=right, splitPercentage=25)
    if elevator:
        def tab_panel(panel_id, items, title):
            tabs = [dict(title=label, layout=topic_panels[topic])
                    for topic, label in items if topic in topic_panels]
            if not tabs:
                return None
            configs[panel_id] = dict(activeTabIdx=0, tabs=tabs,
                                    title=title, foxglovePanelTitle=title)
            return panel_id
        marker_tabs = tab_panel('Tab!nov29_markers', [
            ('/elevator_geometry_markers', 'かご・ドア'),
            ('/elevator_score_markers', '停止候補'),
            ('/elevator_evidence_markers', '観測根拠')], 'elevator MarkerArray')
        detail_tabs = tab_panel('Tab!nov29_details', [
            ('/elevator_entry_state', '制御状態'),
            ('/elevator_candidate_diagnostics', '候補診断'),
            ('/elevator_imu_monitor/state', 'IMU'),
            ('/elevator_experiment_result', '結果'),
            ('/rosout', 'ログ')], '制御の詳細')
        sections = [panel for panel in (topic_panels.get('/elevator_status'), marker_tabs, detail_tabs) if panel]
        right = sections[-1]
        for panel in reversed(sections[:-1]):
            right = dict(direction='column', first=panel, second=right, splitPercentage=35)
    template['configById'] = configs
    template['layout'] = dict(direction='row', first='3D!nov29', second=right,
                              splitPercentage=65 if elevator else 70)
    return template


def prepare(bag_root, output):
    candidates = []
    for metadata in bag_root.glob('*/metadata.yaml'):
        info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
        start = info['starting_time']['nanoseconds_since_epoch']
        if local_time(start).startswith('2026-11-29'):
            candidates.append((start, metadata.parent, info))
    if not candidates:
        raise ValueError('2026-11-29のrosbagがありません')
    elevator_bags = [b for b in candidates if any(t['topic_metadata']['name'] == '/elevator_status'
        and t['message_count'] > 0 for t in b[2]['topics_with_message_count'])]
    if not elevator_bags:
        raise ValueError('エレベータ状態を記録したbagがありません')
    output.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for kind, (start, directory, info) in (('elevator', max(elevator_bags)), ('last_record', max(candidates))):
        if info['storage_identifier'] != 'mcap':
            raise ValueError('MCAP形式の記録が必要です')
        paths = []
        for index, relative in enumerate(info['relative_file_paths']):
            source = directory/relative
            with source.open('rb') as stream:
                if stream.read(8) != MAGIC:
                    raise ValueError(f'MCAP header is missing: {source}')
                stream.seek(-8, 2)
                if stream.read(8) != MAGIC:
                    raise ValueError(f'MCAP footer is missing: {source}')
            sha = digest(source)
            if kind == 'elevator':
                target = output/f'last_elevator_{index}.mcap'
                if not target.exists() or digest(target) != sha:
                    temporary = target.with_suffix('.copying')
                    shutil.copyfile(source, temporary)
                    if digest(temporary) != sha:
                        raise ValueError('MCAP copy checksum mismatch')
                    temporary.replace(target)
            else:
                target = source
            paths.append(dict(source=str(source), file=str(target), sha256=sha))
        layout_path = ROOT/'foxglove'/('elevator_last_20261129.layout.json' if kind == 'elevator'
                                      else 'last_record_20261129.layout.json')
        layout_path.write_text(json.dumps(layout(info, kind == 'elevator'), ensure_ascii=False, indent=2)+'\n')
        manifest[kind] = dict(source_directory=str(directory), start_jst=local_time(start),
            end_jst=local_time(start+info['duration']['nanoseconds']),
            duration_sec=info['duration']['nanoseconds']/1e9, message_count=info['message_count'],
            files=paths, layout=str(layout_path),
            topics={t['topic_metadata']['name']:t['message_count'] for t in info['topics_with_message_count']})
    (output/'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
    for kind, data in manifest.items():
        print(kind, data['start_jst'], '->', data['end_jst'])
        for item in data['files']:
            print(' MCAP:', item['file'])
        print(' Layout:', data['layout'])
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag-root', type=Path, default=Path.home()/'rosbag2_data')
    parser.add_argument('--output', type=Path, default=ROOT/'records/foxglove_20261129_last_elevator')
    args = parser.parse_args()
    prepare(args.bag_root, args.output)
