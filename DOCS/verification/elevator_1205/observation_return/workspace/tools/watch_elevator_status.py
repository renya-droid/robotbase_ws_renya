"""Stream elevator telemetry to the GUI. Subscriptions only; no robot commands."""
import json


def state_packet(text):
    try:
        value = json.loads(text)
    except (ValueError, TypeError):
        return None
    if not isinstance(value, dict) or not isinstance(value.get('phase'), str) or not value['phase']:
        return None
    return dict(type='state', value=value)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import String

    rclpy.init()
    node = Node('elevator_gui_status_observer', enable_rosout=False, start_parameter_services=False)
    def emit(packet):
        if packet is not None:
            print(json.dumps(packet, ensure_ascii=False), flush=True)
    subscriptions = [
        node.create_subscription(String, '/elevator_entry_state', lambda msg: emit(state_packet(msg.data)), 10),
        node.create_subscription(String, '/elevator_status', lambda msg: emit(dict(type='status', value=msg.data)), 10),
    ]
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
