from concurrent.futures import Future
from types import SimpleNamespace as NS

import pytest
from rclpy.parameter import Parameter

from elevator_space_navigation.stop_route import EXPECTED, StopRoute


class Graph:
    def __init__(self):
        self.stop_latching_enabled = True
        self.safety_group = object()
        self.endpoints = True
        self.ready = True
        self.reply = Future()

    def create_client(self, *args, **kwargs):
        return NS(service_is_ready=lambda: self.ready, call_async=lambda request: self.reply,
                  remove_pending_request=lambda future: None)

    def get_subscriptions_info_by_topic(self, topic):
        return [] if not self.endpoints else [NS(
            node_name='twist_mux', node_namespace='/',
            topic_type='geometry_msgs/msg/Twist' if topic == '/cmd_vel_stop' else 'std_msgs/msg/Bool')]


@pytest.mark.parametrize('fault', [None, 'wrong_priority', 'wrong_type', 'missing_endpoint', 'timeout', 'exception'])
def test_loaded_mux_configuration_and_endpoint_check(monkeypatch, fault):
    now = [100.]
    monkeypatch.setattr('elevator_space_navigation.stop_route.time.monotonic', lambda: now[0])
    graph = Graph()
    check = StopRoute(graph)
    check.poll()
    assert not check.verified
    values = [Parameter(name=name, value=value).get_parameter_value() for name, value in EXPECTED.items()]
    if fault == 'wrong_priority':
        values[3] = Parameter(name='priority', value=10).get_parameter_value()
    if fault == 'wrong_type':
        values[5] = Parameter(name='timeout', value=False).get_parameter_value()
    if fault == 'missing_endpoint':
        graph.endpoints = False
    if fault == 'exception':
        graph.reply.set_exception(RuntimeError('disconnected'))
    elif fault == 'timeout':
        now[0] += 1.1
    else:
        graph.reply.set_result(NS(values=values))
    check.poll()
    assert check.verified == (fault is None)
    if fault is None:
        graph.endpoints = False
        check.poll()
        assert not check.verified
