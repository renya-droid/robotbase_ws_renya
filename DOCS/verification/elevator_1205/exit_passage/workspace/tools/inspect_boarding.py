#!/usr/bin/env python3
"""Offline candidate audit. Imports production predicates; creates no ROS node or client."""
import argparse
from collections import Counter
import html
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/elevator_space_navigation'))
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff as Entry
from elevator_space_navigation.observation import ScanEvidence
from elevator_space_navigation.sweep_geometry import make_geometry


BORROW = ('is_too_close_to_static_wall', 'is_in_door_front_area',
          'is_in_unknown_shadow', 'distance_to_nearest_obstacle',
          'is_robot_footprint_safe', 'sample_robot_footprint',
          'sampled_axis_values', 'distance_from_obstacle_to_footprint',
          'is_exit_path_clear', 'is_narrow_between_obstacles',
          'find_best_goal', 'print_score_grid', 'get_dynamic_obstacles',
          'get_hokuyo_obstacles')


def selector(settings):
    model = make_geometry(settings, SimpleNamespace(info=lambda *_: None))
    for name in BORROW:
        setattr(type(model), name, Entry.__dict__[name])
    model.is_too_close_to_static_wall = Entry.is_too_close_to_static_wall.__get__(model)
    model.is_in_door_front_area = Entry.is_in_door_front_area.__get__(model)
    model.goal_footprint_yaw = Entry.goal_footprint_yaw.__get__(model)
    model.is_in_unknown_shadow = Entry.is_in_unknown_shadow.__get__(model)
    model.entry_fixed_local_pose = settings.get('entry_fixed_local_pose', [])
    model.operation_phase = 'WAIT_INITIAL_OPEN'
    model.observation_guard_enabled = False
    # Synthetic scans contain only the upper sensor. Live fusion is checked
    # separately with real Hokuyo scans and their measured extrinsic.
    model.hokuyo_scan_topic = ''
    model.comparison_method = 'legacy'
    model.area_stats = None
    model.entry_area_rejection = []
    model.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2_000_000_000))
    model.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warn=lambda *_: None)
    model.print_score_grid = lambda *_: None
    model.publish_score_markers = lambda *_: None
    model.publish_entry_state = lambda: None
    model.publish_status = lambda *_: None
    return model


def synthetic_scan(model, boxes, occlude=False):
    """2-D raycast of configured cabin bounds and labeled boxes; no wall/height claim."""
    from sensor_msgs.msg import LaserScan
    scan = LaserScan()
    scan.header.frame_id = 'synthetic/base_footprint'
    scan.header.stamp.sec = 1
    scan.angle_min = -math.pi
    scan.angle_increment = math.radians(1)
    scan.angle_max = math.pi
    scan.range_min = .05
    scan.range_max = 8.
    origin_local = (0., -.75)
    origin = model.elevator_local_to_world(*origin_local)
    model.robot_x, model.robot_y = origin
    model.robot_yaw = model.goal_footprint_yaw()
    model.scan_origin_x, model.scan_origin_y, model.scan_origin_yaw = origin[0], origin[1], model.robot_yaw
    # Walls are raycast from configured local bounds. The static map filter then
    # decides whether a return is a mapped wall, exactly as production does.
    rectangles = [(model.elevator_local_x_min, model.elevator_local_x_max,
                   model.elevator_local_y_max, model.elevator_local_y_max)]
    rectangles += [(x, x, 0., model.elevator_local_y_max) for x in
                   (model.elevator_local_x_min, model.elevator_local_x_max)]
    for x, y, width, depth in boxes:
        rectangles.append((x-width/2, x+width/2, y-depth/2, y+depth/2))
    ranges = []
    for i in range(361):
        angle = scan.angle_min + i * scan.angle_increment
        # Robot yaw points along local +y; local ray components are (-sin,cos).
        vx, vy = -math.sin(angle), math.cos(angle)
        hits = []
        for xmin, xmax, ymin, ymax in rectangles:
            for edge in (xmin, xmax):
                if abs(vx) > 1e-9:
                    t = (edge-origin_local[0])/vx
                    yy = origin_local[1]+t*vy
                    if t > scan.range_min and ymin-1e-8 <= yy <= ymax+1e-8:
                        hits.append(t)
            for edge in (ymin, ymax):
                if abs(vy) > 1e-9:
                    t = (edge-origin_local[1])/vy
                    xx = origin_local[0]+t*vx
                    if t > scan.range_min and xmin-1e-8 <= xx <= xmax+1e-8:
                        hits.append(t)
        ranges.append(min(hits) if hits else float('inf'))
    if occlude:
        # The front object causes the normal geometric ray occlusion naturally.
        pass
    scan.ranges = ranges
    model.latest_scan = scan
    return scan


def inspect(model, label, boxes, occlude=False):
    scan = synthetic_scan(model, boxes, occlude)
    obstacles, shadows = model.get_dynamic_obstacles()
    goal = model.find_best_goal(obstacles, shadows)
    evidence = ScanEvidence(scan, (model.scan_origin_x, model.scan_origin_y,
                                   model.scan_origin_yaw), min_valid=0, min_fraction=0.)
    cells = model.candidate_diagnostics['cells']
    values = evidence.coverage([(c['x'], c['y']) for c in cells], margin=.05)
    labels = {1: 'observed_free', 0: 'unconfirmed', -1: 'return_before_cell'}
    for cell, value in zip(cells, values):
        label_value = labels[int(value)]
        if value == 1 and model.is_in_unknown_shadow(cell['x'],cell['y'],shadows):
            label_value = 'shadow_conflict'
        cell['ray_evidence'] = label_value
    reasons = model.entry_area_rejection.copy()
    if goal is None and not reasons:
        reasons.append('NO_VALID_CANDIDATE')
    return dict(label=label, source='synthetic_2d_ray_cast', scan_stamp=1.,
                decision_stamp=2., scan_frame=scan.header.frame_id,
                scan=dict(angle_min=scan.angle_min,
                          angle_increment=scan.angle_increment,
                          range_min=scan.range_min, range_max=scan.range_max,
                          ranges_m=[float(r) if math.isfinite(r) else None
                                    for r in scan.ranges],
                          null_means_invalid_or_no_return=True),
                candidate_method='production_legacy_predicates',
                ray_classification='diagnostic_only_not_used_by_selector',
                first_rejection_only=True, path_status='NOT_CHECKED_OFFLINE', path_points=[],
                boxes=[list(box) for box in boxes], obstacles=[list(p) for p in obstacles],
                shadow_count=len(shadows), cells=cells, selected_goal=goal,
                admission='candidate_allowed_path_unchecked' if goal else 'declined',
                admission_reasons=reasons, area_stats=model.area_stats,
                ray_quality=evidence.quality)


def bag_decision(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from nav_msgs.msg import Path as NavPath
    bag = Path(path)
    uri = bag.parent if bag.is_file() else bag
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    latest = None
    last_message = None
    paths = []
    while reader.has_next():
        topic, data, bag_stamp = reader.read_next()
        if topic == '/elevator_candidate_diagnostics':
            item = json.loads(deserialize_message(data, String).data)
            last_message = item
            if item.get('valid') and item.get('cells'):
                latest = item
        elif topic == '/plan':
            path_msg = deserialize_message(data, NavPath)
            if path_msg.poses:
                paths.append((bag_stamp/1e9,
                              [[p.pose.position.x,p.pose.position.y] for p in path_msg.poses]))
    if latest is None:
        raise ValueError('bagに有効な候補診断がありません')
    evidence = latest.get('evidence') or {}
    goal = latest.get('selected_goal', latest.get('best_goal'))
    plan = []
    if goal:
        for at, points in paths:
            if (latest['evaluated_at']-.5 <= at <= latest['evaluated_at']+30.
                    and math.hypot(points[-1][0]-goal[0],points[-1][1]-goal[1]) <= .30):
                plan = points
                break
    return dict(label='recorded_bag', source=str(bag),
                latest_record_valid=bool(last_message and last_message.get('valid')),
                later_invalidation_reason=(last_message.get('invalidation_reason')
                                           if last_message and not last_message.get('valid') else None),
                scan_stamp=evidence.get('scan_stamp'),
                decision_stamp=latest.get('evaluated_at'),
                scan_frame=evidence.get('scan_frame'),
                candidate_method='recorded_diagnostics', first_rejection_only=True,
                ray_classification=evidence.get('classification', 'not_recorded'),
                path_status=('RECORDED_PLAN_MATCHED_TO_GOAL' if plan else
                             'NO_MATCHING_PLAN_IN_BAG'), path_points=plan,
                boxes=[], obstacles=evidence.get('used_obstacle_points', []),
                shadow_count=len(evidence.get('used_shadow_rays', [])),
                cells=latest['cells'],
                selected_goal=goal,
                admission_reasons=latest.get('entry_area_gate_reasons', []),
                admission=('candidate_allowed_path_unchecked' if latest.get('best_goal') and
                           not latest.get('entry_area_gate_reasons') else 'declined'),
                area_stats=latest.get('area_stats'), ray_quality=evidence.get('ray_quality'))


COLORS = dict(free='#20b96a', wall='#777d89', door_front='#f0ce28',
              danger='#e34848', exit_blocked='#f28a30', unknown='#8554db')


def render(result, model, target):
    h = html.escape
    to_local = model.world_to_elevator_local
    def xy(x, y):
        lx, ly = to_local(x, y)
        return 370+220*lx, 510-220*ly
    def polygon(points, color, fill='none', width=3, cls='geometry'):
        return f'<polygon class="{cls}" points="' + ' '.join(
            f'{xy(x,y)[0]:.1f},{xy(x,y)[1]:.1f}' for x,y in points
        ) + f'" fill="{fill}" stroke="{color}" stroke-width="{width}"/>'
    svg = ['<svg viewBox="0 0 740 590" xmlns="http://www.w3.org/2000/svg">',
           '<rect width="740" height="590" fill="#101827"/>']
    cabin = model.elevator_polygon if model.use_elevator_polygon else [
        model.elevator_local_to_world(x,y) for x,y in (
            (model.elevator_local_x_min,model.elevator_local_y_min),
            (model.elevator_local_x_max,model.elevator_local_y_min),
            (model.elevator_local_x_max,model.elevator_local_y_max),
            (model.elevator_local_x_min,model.elevator_local_y_max))]
    svg.append(polygon(cabin, '#55d6ef', 'none', 3))
    x0,x1 = model.door_front_local_x_min-.5*model.grid_step,model.door_front_local_x_max+.5*model.grid_step
    y0,y1 = model.door_front_local_y_min-.5*model.grid_step,model.door_front_local_y_max+.5*model.grid_step
    svg.append(polygon([model.elevator_local_to_world(x,y) for x,y in
                        ((x0,y0),(x1,y0),(x1,y1),(x0,y1))], '#f0ce28', '#f0ce2822', 2, 'forbidden'))
    svg.append(polygon([(model.door_left_x,model.door_left_y),
                        (model.door_right_x,model.door_right_y)], '#ff9b48', 'none', 5))
    for box in result['boxes']:
        x,y,w,d = box
        svg.append(polygon([model.elevator_local_to_world(a,b) for a,b in
                            ((x-w/2,y-d/2),(x+w/2,y-d/2),(x+w/2,y+d/2),(x-w/2,y+d/2))],
                           '#f7a3c9', '#f7a3c955', 2, 'synthetic'))
    for cell in result['cells']:
        x,y = xy(cell['x'],cell['y'])
        color=COLORS.get(cell['type'],'#ffffff')
        reason=h(cell.get('reason',''))
        svg.append(f'<rect class="candidates" x="{x-9:.1f}" y="{y-9:.1f}" width="18" height="18" '
                   f'fill="{color}" fill-opacity=".60"><title>{reason}</title></rect>')
        evidence=cell.get('ray_evidence')
        if evidence:
            color={'observed_free':'#00e5c3','unconfirmed':'#6f8cff',
                   'return_before_cell':'#ff9b48','shadow_conflict':'#d06fff'}.get(evidence,'#fff')
            svg.append(f'<circle class="ray" cx="{x:.1f}" cy="{y:.1f}" r="2.5" fill="{color}"/>')
    for ox,oy in result['obstacles']:
        x,y=xy(ox,oy)
        svg.append(f'<circle class="obstacles" cx="{x:.1f}" cy="{y:.1f}" r="2.8" fill="#ff49c2"/>')
    path_points = result.get('path_points') or []
    if path_points:
        svg.append('<polyline class="plan" points="' + ' '.join(
            f'{xy(x,y)[0]:.1f},{xy(x,y)[1]:.1f}' for x,y in path_points
        ) + '" fill="none" stroke="#fff" stroke-width="3" stroke-dasharray="8 5"/>')
    goal=result['selected_goal']
    if goal and not result['admission_reasons']:
        x,y=xy(*goal[:2]); svg.append(f'<circle class="goal" cx="{x:.1f}" cy="{y:.1f}" r="10" fill="#2672ff" stroke="white" stroke-width="2"/>')
        svg.append(polygon(model.robot_footprint_corners(goal[0],goal[1],
                            model.goal_footprint_yaw()),'#2672ff','none',4,'goal'))
    svg.append('</svg>')
    counts=Counter(c['reason'] for c in result['cells'] if c['type']!='free')
    report = dict(result, reason_counts=dict(counts))
    target.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    rows=''.join(f'<tr><td>{h(k)}</td><td>{v}</td></tr>' for k,v in counts.most_common())
    legend=''.join(f'<span><b style="background:{v}"></b>{h(k)}</span>' for k,v in COLORS.items())
    page=f'''<!doctype html><html lang="ja"><meta charset="utf-8"><title>{h(result['label'])}</title>
<style>body{{background:#101827;color:#e8eef9;font:15px sans-serif;margin:24px}}main{{display:grid;grid-template-columns:minmax(600px,740px) 1fr;gap:24px}}svg{{width:100%;border:1px solid #456}}label{{margin-right:14px}}.legend span{{display:inline-block;margin:6px}}.legend b{{display:inline-block;width:14px;height:14px;margin-right:5px}}table{{border-collapse:collapse}}td{{border-bottom:1px solid #456;padding:4px 10px}}.hide-candidates .candidates,.hide-ray .ray,.hide-obstacles .obstacles,.hide-goal .goal,.hide-forbidden .forbidden,.hide-plan .plan{{display:none}}small{{color:#b7c9df}}</style>
<h1>{h(result['label'])}</h1><p>観測時刻 {h(str(result['scan_stamp']))} / 判断時刻 {h(str(result['decision_stamp']))} / 入室経路 {h(result['path_status'])}</p>
<p>候補結果: {h(result['admission'])} / 見送り理由: {h(', '.join(result['admission_reasons']) or 'なし（経路未確認）')}</p>
<p>記録末尾の有効状態: {h(str(result.get('latest_record_valid','模擬')))} / 後続の無効化: {h(str(result.get('later_invalidation_reason') or 'なし'))}。無効化後の旧評価は履歴表示であり、現在の目標ではない。</p>
<p><label><input type="checkbox" data-layer="candidates" checked>候補</label><label><input type="checkbox" data-layer="ray" checked>光線による観測区分</label><label><input type="checkbox" data-layer="obstacles" checked>判断に使用した障害物点</label><label><input type="checkbox" data-layer="goal" checked>目標とfootprint</label><label><input type="checkbox" data-layer="forbidden" checked>停車禁止範囲</label><label><input type="checkbox" data-layer="plan" checked>記録済み経路</label></p>
<main><div>{''.join(svg)}<div class="legend">{legend}<span><b style="background:#ff49c2"></b>障害物点</span><span><b style="background:#00e5c3"></b>光線上の空き（判断未使用）</span><span><b style="background:#6f8cff"></b>未確認（判断未使用）</span><span><b style="background:#d06fff"></b>影と光線の競合（空きにしない）</span><span><b style="background:#2672ff"></b>選択候補</span><span><b style="background:#fff"></b>記録済み経路</span></div></div>
<div><h2>判定記録</h2><p>各候補は最初に該当した除外理由のみ記録。光線による空き／未確認の分類は現行legacy選択には使わない。紫の候補は障害物の背後0.6 m以内の影。青い小点はより広い「未確認」であり、紫の候補と同義ではない。</p><p>箱と壁の光線は2-D模擬。人物判定、高さ判定、Nav2経路成立は含まない。</p><table><tr><th>最初の除外理由</th><th>セル数</th></tr>{rows}</table><p><a href="{h(target.with_suffix('.json').name)}">全セルのJSON</a></p><small>scan frame: {h(str(result['scan_frame']))}; source: {h(str(result['source']))}</small></div></main>
<script>document.querySelectorAll('[data-layer]').forEach(e=>e.addEventListener('change',()=>document.body.classList.toggle('hide-'+e.dataset.layer,!e.checked)))</script></html>'''
    target.with_suffix('.html').write_text(page,encoding='utf-8')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',default=str(ROOT/'config/entry.local.yaml'))
    p.add_argument('--output',default=str(ROOT/'analysis/boarding_audit_outputs'))
    p.add_argument('--bag',help='read recorded candidate diagnostic; no ROS playback')
    args=p.parse_args()
    settings=yaml.safe_load(Path(args.config).read_text())['elevator_entry_map_diff']['ros__parameters']
    if args.bag:
        bag = Path(args.bag).resolve()
        manifest = (bag.parent.parent if bag.is_file() else bag.parent) / 'manifest.json'
        if manifest.exists():
            recorded = json.loads(manifest.read_text())
            settings = recorded['files']['config/entry.local.yaml']['yaml']['elevator_entry_map_diff']['ros__parameters']
    model=selector(settings)
    output=Path(args.output); output.mkdir(parents=True,exist_ok=True)
    if args.bag:
        results=[bag_decision(args.bag)]
    else:
        results=[inspect(model,label,boxes,hide) for label,boxes,hide in (
            ('empty_cabin',[],False),
            ('left_box',[(-.55,1.1,.35,.35)],False),
            ('right_box',[(.55,1.1,.35,.35)],False),
            ('entrance_center_box',[(0.,.50,.35,.35)],False),
            ('occluded_back',[(0.,.72,.45,.35)],True))]
    for result in results:
        render(result,model,output/result['label'])
        print(result['label'], 'goal=',result['selected_goal'],
              'reasons=',result['admission_reasons'],
              'cells=',len(result['cells']))
    print('wrote',output)


if __name__=='__main__':
    main()
