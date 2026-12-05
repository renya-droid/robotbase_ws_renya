"""Check elevator payloads in a closed MCAP bag without starting ROS or DDS."""
import json
import math


REQUIRED_TYPES = {
    '/elevator_geometry_markers': 'visualization_msgs/msg/MarkerArray',
    '/elevator_score_markers': 'visualization_msgs/msg/MarkerArray',
    '/elevator_candidate_diagnostics': 'std_msgs/msg/String',
}


def usable_area_stats(payload):
    if not isinstance(payload, dict) or payload.get('valid') is False:
        return False
    stats = payload.get('area_stats')
    if not isinstance(stats, dict):
        return False
    count = stats.get('total_count')
    if type(count) is not int or count <= 0:
        return False
    for key in ('free_rate', 'danger_rate', 'unknown_rate'):
        value = stats.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 100:
            return False
    return True


def check_bag_content(directory):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    counts = {topic: dict(message_count=0, usable_count=0, invalid_count=0)
              for topic in REQUIRED_TYPES}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(REQUIRED_TYPES)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        count = counts[topic]
        count['message_count'] += 1
        try:
            if types[topic] != REQUIRED_TYPES[topic]:
                raise ValueError('unexpected topic type')
            if topic == '/elevator_candidate_diagnostics':
                usable = usable_area_stats(json.loads(deserialize_message(data, String).data))
            else:
                markers = deserialize_message(data, MarkerArray).markers
                usable = any(marker.action == Marker.ADD for marker in markers)
            if usable:
                count['usable_count'] += 1
        except (ValueError, TypeError, RuntimeError):
            count['invalid_count'] += 1
    missing = [t for t, c in counts.items() if c['message_count'] == 0]
    empty = [t for t, c in counts.items() if c['message_count'] and not c['usable_count']]
    return dict(complete=not missing and not empty, topics=counts,
                missing_topics=missing, no_usable_data_topics=empty, error=None)
