"""Evidence used for bounded TF recovery and map handoff barriers."""

from collections import deque
import hashlib
import math
from time import monotonic

from lifecycle_msgs.msg import State, TransitionEvent
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathThroughPoses, ComputePathToPose, FollowPath
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformException


def stamp_ns(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


def map_identity(grid):
    """Include all geometry and cells, excluding publication/load timestamps."""
    return (grid.header.frame_id, serialize_message(grid.info.origin),
            grid.info.width, grid.info.height, round(grid.info.resolution, 7),
            hashlib.sha256(memoryview(grid.data).cast('B')).digest())


class NavigationGuard:
    """Mixin; callbacks and mission state run on the same executor thread."""

    def _init_navigation_guard(self):
        defaults = {'tf_retry_interval_sec': 2.0, 'tf_retry_timeout_sec': 20.0,
                    'tf_retry_limit': 3, 'tf_recovery_stable_sec': 2.0,
                    'tf_freshness_sec': 0.5, 'map_reload_limit': 3}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
            setattr(self, name, self.get_parameter(name).value)
            if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f'{name} must be positive and finite')
        self.tf_edges = {}
        self.static_tf_edges = set()
        self.scans = {}
        self.scan_history = {}
        self.tf_retry = None
        self.tf_retry_count = 0
        self.tf_retry_index = None
        self.tf_fault_at = None
        self.tf_fault_reason = ''
        self.latest_map_identity = None
        self.latest_map_stamp = None
        self.committed_map = None
        self.static_map_ack = None
        self.guard_subscriptions = [
            self.create_subscription(TFMessage, '/tf', self._guard_tf, 100),
            self.create_subscription(TFMessage, '/tf_static', self._guard_static_tf,
                                     QoSProfile(
                                         depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(LaserScan, '/scan3', self._guard_scan,
                                     qos_profile_sensor_data),
            self.create_subscription(
                OccupancyGrid, '/map', self._guard_map,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(Header, '/global_costmap/static_map_applied',
                                     self._guard_static_map, 10),
        ]
        self.map_parameters = AsyncParameterClient(self, '/map_server')
        self.mask_parameters = AsyncParameterClient(self, '/filter_mask_server')
        self.localization_states = {}
        self.lifecycle_clients = {}
        self.lifecycle_pending = {}
        self.lifecycle_poll_at = 0.0
        for name in ('amcl', 'map_server', 'global_costmap/global_costmap'):
            self.lifecycle_clients[name] = self.create_client(GetState, f'/{name}/get_state')
            self.guard_subscriptions.append(self.create_subscription(
                TransitionEvent, f'/{name}/transition_event',
                lambda event, name=name: self._guard_lifecycle(name, event), 10))

    def _guard_tf(self, message):
        for tf in message.transforms:
            key = (tf.header.frame_id, tf.child_frame_id)
            ns = stamp_ns(tf.header.stamp)
            old = self.tf_edges.get(key)
            # Repeated or backwards stamps are not proof of an updating TF.
            if old is None or ns > old[0]:
                self.tf_edges[key] = (ns, monotonic())

    def _guard_scan(self, message):
        frame = message.header.frame_id
        sample = (message.header.stamp, monotonic())
        self.scans[frame] = sample
        if not hasattr(self, 'scan_history'):
            self.scan_history = {}
        self.scan_history.setdefault(frame, deque(maxlen=32)).append(sample)

    def _guard_static_tf(self, message):
        self.static_tf_edges.update((tf.header.frame_id, tf.child_frame_id)
                                    for tf in message.transforms)

    def _tf_health(self):
        now = self.get_clock().now()
        for key in ((self.map_frame, self.odom_frame), (self.odom_frame, self.base_frame)):
            edge = self.tf_edges.get(key)
            if (key == (self.map_frame, self.odom_frame) and edge is None
                    and key in getattr(self, 'static_tf_edges', set())):
                continue
            if edge is None or monotonic() - edge[1] > self.tf_freshness_sec:
                return False, f'TF {key} is missing or not updating'
        try:
            # AMCL's future-dated map->odom must also cover current ROS time.
            self.tf_buffer.lookup_transform(self.map_frame, self.odom_frame, now)
            base = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
            age = (now.nanoseconds - stamp_ns(base.header.stamp)) / 1e9
            if not -0.1 <= age <= self.tf_freshness_sec:
                return False, f'odom->base stamp age={age:.3f}s'
            if not self.scans:
                return False, 'no localization scan received'
            for frame, (stamp, received) in self.scans.items():
                if (monotonic() - received > self.tf_freshness_sec
                        or abs(now.nanoseconds - stamp_ns(stamp)) / 1e9 > self.tf_freshness_sec):
                    return False, f'scan {frame} is stale'
                # A scan can arrive just before the odom TF covering its stamp.
                # Keep requiring transforms at a real, fresh scan timestamp,
                # but allow the preceding scan while the newest awaits TF.
                # Never use latest-TF time or widen the freshness threshold.
                history = getattr(self, 'scan_history', {}).get(frame, ())
                candidates = [(stamp, received), *reversed(history)]
                error = None
                for scan_stamp, scan_received in candidates:
                    if (monotonic() - scan_received > self.tf_freshness_sec
                            or abs(now.nanoseconds - stamp_ns(scan_stamp)) / 1e9
                            > self.tf_freshness_sec):
                        continue
                    try:
                        for target in (self.map_frame, self.odom_frame):
                            self.tf_buffer.lookup_transform(
                                target, frame, Time.from_msg(scan_stamp))
                    except TransformException as pending:
                        error = pending
                    else:
                        break
                else:
                    if error is not None:
                        return False, f'scan {frame} has no fresh transformable sample: {error}'
                    return False, f'scan {frame} has no fresh transformable sample'
        except TransformException as error:
            return False, str(error)
        return True, ''

    def _sample_tf_health(self):
        healthy, reason = self._tf_health()
        if not healthy:
            self.tf_fault_at, self.tf_fault_reason = monotonic(), reason
        return healthy, reason

    def _begin_tf_retry(self, serial, result):
        """Retry only a confirmed ABORT paired with observable TF failure."""
        healthy, reason = self._sample_tf_health()
        code = getattr(result, 'error_code', None)
        tf_codes = {ComputePathToPose.Result.TF_ERROR, ComputePathThroughPoses.Result.TF_ERROR,
                    FollowPath.Result.TF_ERROR}
        recent_fault = (self.tf_fault_at is not None
                        and monotonic() - self.tf_fault_at <= self.tf_freshness_sec)
        # Error codes/messages are logged, never guessed or string-matched.
        if code not in tf_codes and (code != 0 or (healthy and not recent_fault)):
            return False
        if self.tf_retry_index != self.index:
            self.tf_retry_index, self.tf_retry_count = self.index, 0
        detail = (f'status=ABORTED error_code={getattr(result, "error_code", None)} '
                  f'error_msg={getattr(result, "error_msg", "")} '
                  f'TF={reason or self.tf_fault_reason}')
        if self.tf_retry_count >= self.tf_retry_limit:
            self._handle_failure(f'TF retry limit reached; {detail}', serial, unconfirmed=True)
            return True
        self._commit_state(tf_retry={'serial': serial, 'index': self.index, 'started': monotonic(),
                                     'stable': None, 'reason': detail},
                           goal_serial=self.goal_serial + 1,
                           goal_handle=None, goal_result_future=None, holding_stop=True)
        self._publish_safety_zero()
        self._publish_stop(True)
        self.get_logger().warning(f'[WP:{self.waypoints[self.index].number}] waiting: {detail}')
        return True

    def _continue_tf_retry(self):
        state = self.tf_retry
        self._publish_safety_zero()
        self._publish_stop(True)
        for record in self.goal_records.values():
            self._ensure_cancel_requested(record)
        if self.index != state['index'] or self.manual_paused:
            self.tf_retry = None
            return
        healthy, reason = self._sample_tf_health()
        if not healthy:
            state['stable'] = None
        elif state['stable'] is None:
            state['stable'] = monotonic()
        if monotonic() - state['started'] >= self.tf_retry_timeout_sec:
            self.tf_retry = None
            self._handle_failure(f'TF recovery timed out: {reason}; {state["reason"]}',
                                 self.goal_serial, unconfirmed=True)
            return
        if (state['stable'] is None
                or monotonic() - state['stable'] < self.tf_recovery_stable_sec
                or monotonic() - state['started'] < self.tf_retry_interval_sec
                or any(not record.resolved for record in self.goal_records.values())):
            return
        if not self._publish_stop(False):
            self._handle_failure('TF recovery stop release failed', self.goal_serial,
                                 unconfirmed=True)
            return
        self.tf_retry_count += 1
        self._commit_state(tf_retry=None, holding_stop=False)
        self.get_logger().info(f'[WP:{self.waypoints[self.index].number}] '
                               f'resending same waypoint; TF retry {self.tf_retry_count}')
        self._send_current_goal()

    def _guard_map(self, message):
        self.latest_map_identity = map_identity(message)
        self.latest_map_stamp = stamp_ns(message.header.stamp)
        state = self.map_switch
        if state and state['stage'] == 'localizing' and not self._destination_map_matches(state):
            self._reset_map_confirmation(state, 'published map changed during handoff')
        elif state is None and getattr(self, 'committed_map', None) is not None:
            if self.committed_map != (self.latest_map_identity, self.latest_map_stamp):
                self._handle_failure(
                    'published map changed after handoff; localization must be checked',
                    self.goal_serial, unconfirmed=True)

    def _guard_static_map(self, message):
        self.static_map_ack = (stamp_ns(message.stamp), message.frame_id, monotonic())

    def _destination_map_matches(self, state):
        return (self.latest_map_identity == state.get('map_identity')
                and self.latest_map_stamp == state.get('map_stamp'))

    def _guard_lifecycle(self, name, event):
        self.localization_states[name] = (event.goal_state.id, monotonic())
        state = self.map_switch
        if (state and state['stage'] != 'fault'
                and event.goal_state.id != State.PRIMARY_STATE_ACTIVE):
            self._reset_map_confirmation(state, f'{name} lifecycle={event.goal_state.id}')
        elif (state is None and getattr(self, 'committed_map', None) is not None
              and event.goal_state.id != State.PRIMARY_STATE_ACTIVE):
            self._handle_failure(f'{name} left active state after handoff',
                                 self.goal_serial, unconfirmed=True)

    def _poll_localization_active(self):
        now = monotonic()
        for name, future in list(self.lifecycle_pending.items()):
            if not future.done():
                continue
            del self.lifecycle_pending[name]
            try:
                current = future.result().current_state.id
                self.localization_states[name] = (current, now)
                state = self.map_switch
                if (current != State.PRIMARY_STATE_ACTIVE and state
                        and state['stage'] not in ('ready', 'fault')):
                    self._reset_map_confirmation(state, f'{name} is no longer active')
            except Exception:  # transport loss means no active confirmation
                self.localization_states.pop(name, None)
        if now >= self.lifecycle_poll_at:
            self.lifecycle_poll_at = now + 0.5
            for name, client in self.lifecycle_clients.items():
                if name not in self.lifecycle_pending and client.service_is_ready():
                    self.lifecycle_pending[name] = client.call_async(GetState.Request())
        return all(name in self.localization_states
                   and self.localization_states[name][0] == State.PRIMARY_STATE_ACTIVE
                   and now - self.localization_states[name][1] < 1.5
                   for name in self.lifecycle_clients)

    def _reset_map_confirmation(self, state, reason):
        """Discard all evidence from a previous localization/map incarnation."""
        state.update(stage='ready', pose_confirmed=False, stable=None,
                     ready_at=monotonic() + self.tf_retry_interval_sec,
                     future=None, reason=reason)
        self.static_map_ack = None
        self.tf_edges.clear()
        # Results from an outstanding pre-reset state query cannot certify recovery.
        self.lifecycle_pending.clear()
        self.localization_states.clear()
        self.get_logger().warning(f'Map handoff waiting again: {reason}')

    def _persist_map_path(self, state, *, mask=False):
        client = self.mask_parameters if mask else self.map_parameters
        if not client.services_are_ready():
            return False
        path = state['mask_path'] if mask else state['path']
        state['future'] = client.set_parameters([Parameter('yaml_filename', value=str(path))])
        state['stage'] = 'mask_persisting' if mask else 'persisting'
        return True

    def _map_barrier_ready(self, state):
        active = self._poll_localization_active()
        healthy, reason = self._sample_tf_health()
        ack = self.static_map_ack
        initial_ns = stamp_ns(state['pose_stamp'])
        new_tf = all(self.tf_edges.get(edge, (0,))[0] > initial_ns for edge in (
            (self.map_frame, self.odom_frame), (self.odom_frame, self.base_frame)))
        pose_matches_tf = False
        if healthy:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
                first = state['waypoints'][0]
                rotation = tf.transform.rotation
                yaw = 2 * math.atan2(rotation.z, rotation.w)
                delta = math.atan2(math.sin(yaw - first.angle_radians),
                                   math.cos(yaw - first.angle_radians))
                distance = math.hypot(tf.transform.translation.x - first.x,
                                      tf.transform.translation.y - first.y)
                pose_matches_tf = distance <= self.precise_threshold and abs(delta) <= 0.5
            except TransformException:
                pass
        ready = (active and healthy and state['pose_confirmed']
                 and new_tf and pose_matches_tf
                 and self._destination_map_matches(state) and ack is not None
                 and ack[0] == state['map_stamp'] and ack[1] == self.map_frame
                 and monotonic() - ack[2] < 1.5)
        if not ready:
            state['stable'] = None
            state['reason'] = reason or (
                'waiting for destination map / AMCL / static layer / lifecycle')
            return False
        if state.get('stable') is None:
            state['stable'] = monotonic()
        return monotonic() - state['stable'] >= self.map_switch_settle_sec
