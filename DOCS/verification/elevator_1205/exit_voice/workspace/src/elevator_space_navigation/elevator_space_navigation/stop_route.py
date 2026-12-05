"""Asynchronous checks of mux endpoints and its loaded stop parameters."""

import time

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters


EXPECTED = {
    'use_stamped': False,
    'topics.elevator_stop.topic': '/cmd_vel_stop',
    'topics.elevator_stop.timeout': 0.5,
    'topics.elevator_stop.priority': 254,
    'locks.elevator_stop.topic': '/elevator_safety_stop',
    'locks.elevator_stop.timeout': 0.0,
    'locks.elevator_stop.priority': 254,
    'topics.teleop.topic': '/cmd_vel_teleop',
    'topics.teleop.timeout': 0.5,
    'topics.teleop.priority': 255,
}


def parameter_value(value):
    attribute = {ParameterType.PARAMETER_BOOL: 'bool_value',
                 ParameterType.PARAMETER_INTEGER: 'integer_value',
                 ParameterType.PARAMETER_DOUBLE: 'double_value',
                 ParameterType.PARAMETER_STRING: 'string_value'}.get(value.type)
    return None if attribute is None else getattr(value, attribute)


class StopRoute:
    def __init__(self, node):
        self.node = node
        self.required = node.stop_latching_enabled
        self.future = None
        self.request_at = None
        self.last_success = None
        self.verified = not self.required
        self.reason = 'UNVERIFIED' if self.required else 'DISABLED_NO_LATCH'
        if not self.required:
            return
        self.client = node.create_client(
            GetParameters, '/twist_mux/get_parameters', callback_group=node.safety_group)
        self.future = None
        self.request_at = None
        self.last_success = None
        self.verified = False
        self.reason = 'UNVERIFIED'

    def poll(self):
        if not self.required:
            return
        now = time.monotonic()
        expected_endpoints = [('/cmd_vel_stop', 'geometry_msgs/msg/Twist'),
                              ('/elevator_safety_stop', 'std_msgs/msg/Bool'),
                              ('/cmd_vel_teleop', 'geometry_msgs/msg/Twist')]
        try:
            endpoints = all(any(
                info.node_name == 'twist_mux' and info.node_namespace == '/'
                and info.topic_type == msg_type
                for info in self.node.get_subscriptions_info_by_topic(topic))
                for topic, msg_type in expected_endpoints)
        except Exception:
            endpoints = False
        if not endpoints:
            self.verified, self.reason = False, 'MUX_ENDPOINT_MISSING'
        elif self.last_success is None or now - self.last_success > 3.:
            self.verified, self.reason = False, 'MUX_PARAMETERS_UNVERIFIED'
        if self.future is not None:
            if self.future.done():
                try:
                    values = self.future.result().values
                    valid = len(values) == len(EXPECTED) and all(
                        type(parameter_value(value)) is type(expected)
                        and parameter_value(value) == expected
                        for value, expected in zip(values, EXPECTED.values()))
                    self.verified = valid and endpoints
                    self.reason = 'VERIFIED' if self.verified else 'MUX_CONFIG_MISMATCH'
                    if self.verified:
                        self.last_success = now
                except Exception:
                    self.verified, self.reason = False, 'MUX_QUERY_EXCEPTION'
                self.future = None
            elif now - self.request_at > 1.:
                self.client.remove_pending_request(self.future)
                self.future = None  # late read-only replies cannot change the current verdict
                self.verified, self.reason = False, 'MUX_QUERY_TIMEOUT'
        if self.future is None and (self.request_at is None or now - self.request_at >= 1.):
            self.request_at = now
            if self.client.service_is_ready():
                try:
                    request = GetParameters.Request()
                    request.names = list(EXPECTED)
                    self.future = self.client.call_async(request)
                except Exception:
                    self.verified, self.reason = False, 'MUX_QUERY_EXCEPTION'
            else:
                self.verified, self.reason = False, 'MUX_SERVICE_MISSING'

    def snapshot(self):
        return {'required': self.required, 'verified': self.verified, 'reason': self.reason,
                'last_verified_age_sec': None if self.last_success is None
                else max(0., time.monotonic() - self.last_success)}
