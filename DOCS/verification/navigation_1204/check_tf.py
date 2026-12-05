"""Feed recorded TF/scans into a real tf2 Buffer without ROS/DDS or motion."""
from collections import Counter
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from robotbase_waypoint import navigation_guard as guard
from robotbase_waypoint import waypoint_follow as follow

ROOT = Path(__file__).resolve().parent


def transform(edge, row):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = edge.split(' -> ')
    msg.header.stamp = Time(nanoseconds=round(row['stamp'] * 1e9)).to_msg()
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = row['xyz']
    (msg.transform.rotation.x, msg.transform.rotation.y,
     msg.transform.rotation.z, msg.transform.rotation.w) = row['quat']
    return msg


def check(name, start=None, duration=None):
    data = json.loads((ROOT / f'{name}.json').read_text())
    events = [(r['t'], 'tf', (edge, r)) for edge, rows in data['tf'].items() for r in rows]
    events += [(r['t'], 'scan', r) for r in data['scans']]
    events.sort(key=lambda e: e[0])
    now = events[0][0]
    node = guard.NavigationGuard()
    node.map_frame, node.odom_frame, node.base_frame = 'map', 'robot/odom', 'robot/base_footprint'
    node.tf_edges, node.static_tf_edges, node.scans = {}, set(), {}
    node.tf_freshness_sec = .5
    node.tf_buffer = Buffer()
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(nanoseconds=round(now * 1e9)))
    guard.monotonic = lambda: now
    for row in data['static']:
        msg = transform(row['edge'], row)
        node.tf_buffer.set_transform_static(msg, 'bag')
        node._guard_static_tf(TFMessage(transforms=[msg]))
    failures = Counter()
    examples = {}
    stable = longest = 0.
    last_bad = None
    checks = good = 0
    for now, kind, value in events:
        if start is not None and now < start:
            continue
        if start is not None and duration is not None and now > start + duration:
            break
        if kind == 'tf':
            msg = transform(*value)
            node.tf_buffer.set_transform(msg, 'bag')
            node._guard_tf(TFMessage(transforms=[msg]))
        else:
            msg = LaserScan()
            msg.header.frame_id = value['frame']
            msg.header.stamp = Time(nanoseconds=round(value['stamp'] * 1e9)).to_msg()
            node._guard_scan(msg)
        healthy, reason = node._tf_health()
        checks += 1
        if healthy:
            good += 1
            if last_bad is not None:
                longest = max(longest, now - last_bad)
        else:
            last_bad = now
            key = reason.split('. ')[0]
            failures[key] += 1
            examples.setdefault(key, dict(t=now, reason=reason))
    summary = dict(bag=name, start=start, duration=duration, checks=checks, healthy=good,
                   max_healthy_run_sec=longest, failures=dict(failures), examples=examples)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return summary


def startup_check(name, start, *, before=False, outage=False):
    """Run the production startup wait with recorded input and a real TF buffer."""
    data = json.loads((ROOT / f'{name}.json').read_text())
    events = [(r['t'], 'tf', (edge, r)) for edge, rows in data['tf'].items() for r in rows]
    events += [(r['t'], 'scan', r) for r in data['scans']]
    events = iter(sorted((e for e in events if e[0] >= start), key=lambda e: e[0]))
    now = start
    node = guard.NavigationGuard()
    node.map_frame, node.odom_frame, node.base_frame = 'map', 'robot/odom', 'robot/base_footprint'
    node.tf_edges, node.static_tf_edges, node.scans = {}, set(), {}
    node.tf_freshness_sec = .5
    node.tf_retry_timeout_sec, node.tf_recovery_stable_sec = 20., 2.
    node.manual_paused = False
    node.tf_buffer = Buffer()
    node.shutdown = ''
    node._is_shutting_down = lambda: bool(node.shutdown)
    node.request_shutdown = lambda reason: setattr(node, 'shutdown', reason)
    node.shutdown_request = SimpleNamespace()
    # The production code reads this property immediately after request_shutdown.
    class Request:
        @property
        def reason(self):
            return node.shutdown
    node.shutdown_request = Request()
    node.tf_fault_at, node.tf_fault_reason = None, ''
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(nanoseconds=round(now * 1e9)))
    outputs = []
    node._publish_safety_zero = lambda: outputs.append(('zero', now))
    node._publish_stop = lambda value: outputs.append(('stop', value, now)) or True
    logs = []
    node.get_logger = lambda: SimpleNamespace(
        info=lambda msg: logs.append(msg), error=lambda msg: logs.append(msg))
    for row in data['static']:
        msg = transform(row['edge'], row)
        node.tf_buffer.set_transform_static(msg, 'bag')
        node._guard_static_tf(TFMessage(transforms=[msg]))
    if before:
        spec = importlib.util.spec_from_file_location('guard_before', ROOT / 'navigation_guard_before.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.monotonic = lambda: now
        node._tf_health = lambda: module.NavigationGuard._tf_health(node)

    def spin(_node, **kwargs):
        nonlocal now
        try:
            now, kind, value = next(events)
        except StopIteration:
            node.request_shutdown('bag exhausted')
            return
        outage_kind = 'map_tf' if outage is True else outage
        if kind == 'tf':
            if ((outage_kind == 'map_tf' and value[0] == 'map -> robot/odom')
                    or (outage_kind == 'odom_tf'
                        and value[0] == 'robot/odom -> robot/base_footprint')):
                return
            msg = transform(*value)
            node.tf_buffer.set_transform(msg, 'bag')
            node._guard_tf(TFMessage(transforms=[msg]))
        else:
            if outage_kind == 'scan':
                return
            msg = LaserScan()
            msg.header.frame_id = value['frame']
            msg.header.stamp = Time(nanoseconds=round(value['stamp'] * 1e9)).to_msg()
            node._guard_scan(msg)

    old_mono, old_follow_mono = guard.monotonic, follow.monotonic
    old_ok, old_spin = follow.rclpy.ok, follow.rclpy.spin_once
    try:
        guard.monotonic = follow.monotonic = lambda: now
        follow.rclpy.ok = lambda: True
        follow.rclpy.spin_once = spin
        ready = follow.WaypointFollower._wait_for_initial_localization(node)
    finally:
        guard.monotonic, follow.monotonic = old_mono, old_follow_mono
        follow.rclpy.ok, follow.rclpy.spin_once = old_ok, old_spin
    summary = dict(bag=name, before=before, injected_map_tf_outage=outage,
                   ready=ready, elapsed_sec=now-start, shutdown=node.shutdown,
                   stop_released=any(o[:2] == ('stop', False) for o in outputs), logs=logs)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return summary


if __name__ == '__main__':
    # The latest follower started listening approximately at 18:26:18 JST.
    result = check('1204_1', start=1796376378., duration=21.)
    (ROOT / 'tf_check.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    results = [startup_check('1204_1', 1796376378., before=True),
               startup_check('1204_1', 1796376378.),
               startup_check('1204_1', 1796376378., outage=True)]
    assert not results[0]['ready'] and not results[0]['stop_released']
    assert results[1]['ready'] and results[1]['stop_released']
    assert not results[2]['ready'] and not results[2]['stop_released']
    (ROOT / 'startup_checks.json').write_text(json.dumps(results, ensure_ascii=False, indent=2) + '\n')
