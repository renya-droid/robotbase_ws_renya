from concurrent.futures import Future
from types import SimpleNamespace as NS
from pathlib import Path

import pytest
import yaml
from rclpy.parameter import Parameter

from elevator_space_navigation.stop_route import EXPECTED, StopRoute
from elevator_space_navigation.runtime_preflight import validate_mux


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
            topic_type='std_msgs/msg/Bool' if topic == '/elevator_safety_stop' else 'geometry_msgs/msg/Twist')]


@pytest.mark.parametrize('fault', [None, 'wrong_priority', 'wrong_manual_priority', 'wrong_type', 'missing_endpoint', 'timeout', 'exception'])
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
    if fault == 'wrong_manual_priority':
        values[-1] = Parameter(name='priority', value=100).get_parameter_value()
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


def manual_override_config():
    return yaml.safe_load((Path(__file__).resolve().parents[3]/'reference/twist_mux.example.yaml').read_text())


def test_keyboard_priority_is_allowed_above_elevator_stop():
    checked=validate_mux(manual_override_config())
    assert checked['manual_priority']==255 and checked['priority']==254


@pytest.mark.parametrize('change', ['old_manual_priority', 'competing_navigation', 'missing_keyboard'])
def test_manual_override_policy_rejects_inconsistent_mux_settings(change):
    config=manual_override_config()
    topics=config['twist_mux']['ros__parameters']['topics']
    if change=='old_manual_priority':topics['teleop']['priority']=100
    elif change=='competing_navigation':topics['navigation']['priority']=255
    else:del topics['teleop']
    with pytest.raises(ValueError):validate_mux(config)
