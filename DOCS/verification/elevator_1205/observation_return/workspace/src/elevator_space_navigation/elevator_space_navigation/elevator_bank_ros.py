"""Optional multi-elevator arrival handoff using the existing navigation owner.

No simulator arrival id, door command or lift command is an input to selection.
A selected cabin stays locked through approach, boarding and floor transition.
"""
import math
import time
from pathlib import Path
import yaml
from geometry_msgs.msg import Point
from std_msgs.msg import String,Bool
from nav_msgs.msg import Odometry
from action_msgs.msg import GoalStatusArray
from visualization_msgs.msg import Marker
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from .elevator_bank import (
    ArrivalSelector, load_bank_arrivals, DOOR_FRONT_KEYS, validate_door_front_parameters,
)
from .motion_watchdog import motion_locked
from .bank_observation_return import BankObservationReturn


def bank_geometry_markers(elevators, selected_id, stamp, *,
                          door_detection_x_margin=0.12,
                          door_closed_band=0.15, door_open_depth=0.40):
    """Draw all cabins and the door detector's surveyed aperture in map coordinates."""
    markers = []
    for index, elevator in sorted(elevators.items()):
        params = elevator['parameters']
        door = [(params['door_left_x'], params['door_left_y']),
                (params['door_right_x'], params['door_right_y'])]
        width = math.dist(door[0], door[1])
        ux = (door[1][0] - door[0][0]) / width
        uy = (door[1][1] - door[0][1]) / width
        sign = params.get('elevator_inside_sign', 1.)
        nx, ny = -uy * sign, ux * sign
        center = ((door[0][0] + door[1][0]) / 2,
                  (door[0][1] + door[1][1]) / 2)

        def world(local_x, local_y):
            return Point(x=center[0] + ux * local_x + nx * local_y,
                         y=center[1] + uy * local_x + ny * local_y, z=0.2)

        if params.get('use_elevator_polygon'):
            cabin = list(zip(params['elevator_polygon_x'], params['elevator_polygon_y']))
        else:
            cabin = [(center[0] + ux * x + nx * y,
                      center[1] + uy * x + ny * y)
                     for x, y in ((params['elevator_local_x_min'], params['elevator_local_y_min']),
                                  (params['elevator_local_x_min'], params['elevator_local_y_max']),
                                  (params['elevator_local_x_max'], params['elevator_local_y_max']),
                                  (params['elevator_local_x_max'], params['elevator_local_y_min']))]

        def new_marker(namespace, marker_type, color):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = stamp
            marker.ns = namespace
            marker.id = index
            marker.type = marker_type
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.color.a = 1.0
            marker.color.r, marker.color.g, marker.color.b = color
            markers.append(marker)
            return marker

        selected = index == selected_id
        outline_color = (0.0, 1.0, 0.2) if selected else (0.0, 0.7, 1.0)
        door_marker = new_marker('elevator_bank_door', Marker.LINE_STRIP,
                                 (0.0, 1.0, 0.2) if selected else (1.0, 0.45, 0.0))
        door_marker.scale.x = 0.07
        door_marker.points = [Point(x=x, y=y, z=0.16) for x, y in door]

        cabin_marker = new_marker('elevator_bank_cabin', Marker.LINE_STRIP, outline_color)
        cabin_marker.scale.x = 0.07
        cabin_marker.points = [Point(x=x, y=y, z=0.16) for x, y in cabin + cabin[:1]]

        if all(key in params for key in DOOR_FRONT_KEYS) and params.get('use_door_front_forbidden', True):
            forbidden = new_marker('elevator_bank_stop_forbidden', Marker.LINE_STRIP, (1.0, 0.2, 0.3))
            forbidden.scale.x = 0.035
            x0, x1, y0, y1 = (params[key] for key in DOOR_FRONT_KEYS)
            corners = [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
            forbidden.points = [world(x, y) for x, y in corners + corners[:1]]

        label = new_marker('elevator_bank_label', Marker.TEXT_VIEW_FACING, outline_color)
        label.pose.position.x = sum(x for x, _ in cabin) / len(cabin)
        label.pose.position.y = sum(y for _, y in cabin) / len(cabin)
        label.pose.position.z = 0.52
        label.scale.z = 0.35
        label.text = f'EV{index}'

        approach = new_marker('elevator_bank_approach', Marker.SPHERE,
                              (0.0, 1.0, 0.2) if selected else (1.0, 0.85, 0.0))
        approach.pose.position.x, approach.pose.position.y = elevator['approach'][:2]
        approach.pose.position.z = 0.12
        approach.scale.x = approach.scale.y = approach.scale.z = 0.17

        # DoorNode intersects scan rays with this narrowed opening. The
        # closed slab and +/- depth lines show where returns are classified.
        half = width * 0.5 - door_detection_x_margin
        if half > 0:
            aperture = new_marker('elevator_bank_detect_aperture', Marker.LINE_STRIP,
                                  (1.0, 0.0, 0.8))
            aperture.scale.x = 0.09
            aperture.points = [world(-half, 0), world(half, 0)]

            slab = new_marker('elevator_bank_closed_band', Marker.LINE_STRIP,
                              (1.0, 0.2, 0.2))
            slab.scale.x = 0.025
            slab.points = [world(x, y) for x, y in
                           ((-half, -door_closed_band), (half, -door_closed_band),
                            (half, door_closed_band), (-half, door_closed_band),
                            (-half, -door_closed_band))]

            depth = new_marker('elevator_bank_detection_depth', Marker.LINE_LIST,
                               (0.65, 0.2, 1.0))
            depth.scale.x = 0.035
            depth.points = [world(-half, -door_open_depth), world(half, -door_open_depth),
                            world(-half, door_open_depth), world(half, door_open_depth)]
    return markers


class ElevatorBankLink(BankObservationReturn):
    def setup_elevator_bank(self):
        path = self.get_parameter('elevator_bank_config').value
        self.bank_enabled = bool(path)
        self.bank_stage = 'DISABLED'
        self.bank_selected = None
        self.bank_approach_open_confirmed = False
        self.bank_arrival_waypoint_file = ''
        self.bank_started = None
        self.bank_yield_started = self.bank_clear_since = None
        if not path:
            return
        if (not self.stop_latching_enabled or self.auto_start_on_closed
                or not self.use_full_door_cycle or not self.use_door_open_check):
            raise ValueError('Bank mode requires latched stops, waypoint start, and full door monitoring')
        config = yaml.safe_load(Path(path).read_text())
        elevators = config['elevators']
        if (not isinstance(elevators, list) or not elevators
                or len({e['id'] for e in elevators}) != len(elevators)
                or len({e['door_topic'] for e in elevators}) != len(elevators)):
            raise ValueError('Bank requires unique cabin ids and door topics')
        self.bank_arrivals = load_bank_arrivals(elevators, path,
            self.exit_map_yaml_path if self.switch_map_after_exit else '')
        allowed = {'door_left_x', 'door_left_y', 'door_right_x', 'door_right_y',
                   'elevator_inside_sign', 'elevator_local_x_min', 'elevator_local_x_max',
                   'elevator_local_y_min', 'elevator_local_y_max', 'exit_map_initial_pose',
                   'use_elevator_polygon', 'elevator_polygon_x', 'elevator_polygon_y'}
        allowed.update(DOOR_FRONT_KEYS + ('use_door_front_forbidden',))
        self.bank_door_front_defaults = {
            key: getattr(self, key) for key in DOOR_FRONT_KEYS + ('use_door_front_forbidden',)
            if hasattr(self, key)
        }
        for e in elevators:
            if type(e['id']) is not int or e['id'] < 1 or not e['door_topic'].startswith('/'):
                raise ValueError('Invalid elevator id/topic')
            if len(e['approach']) != 3 or not all(type(v) in (int,float) and math.isfinite(v) for v in e['approach']):
                raise ValueError('Invalid approach pose')
            p = e['parameters']
            if set(p)-allowed or not all(k in p for k in ('door_left_x','door_left_y','door_right_x','door_right_y')):
                raise ValueError('Unsupported/missing bank geometry parameters')
            validate_door_front_parameters(p)
            if math.hypot(p['door_left_x']-p['door_right_x'], p['door_left_y']-p['door_right_y']) <= 1e-6:
                raise ValueError('Door endpoints must be distinct')
            width=math.hypot(p['door_right_x']-p['door_left_x'],p['door_right_y']-p['door_left_y'])
            axis=((p['door_right_x']-p['door_left_x'])/width,(p['door_right_y']-p['door_left_y'])/width)
            sign=1. if p.get('elevator_inside_sign',1.)>=0 else -1.
            normal=(-axis[1]*sign,axis[0]*sign);center=((p['door_left_x']+p['door_right_x'])/2,(p['door_left_y']+p['door_right_y'])/2)
            corners=self.robot_footprint_corners(*e['approach'])
            if max((x-center[0])*normal[0]+(y-center[1])*normal[1] for x,y in corners)>=-.3:
                raise ValueError('Approach goal must leave the entire robot at least 30cm outside the doorway')
            if p.get('use_elevator_polygon', False):
                px, py = p.get('elevator_polygon_x', []), p.get('elevator_polygon_y', [])
                if len(px) != len(py) or len(px) < 3:
                    raise ValueError('Each cabin polygon needs matching x/y lists and at least 3 points')
            for value in p.values():
                if not all(type(v) in (int,float,bool) and math.isfinite(v)
                           for v in (value if isinstance(value,list) else [value])):
                    raise ValueError('Nonfinite elevator geometry')
            if (self.switch_map_after_exit and e['id'] not in self.bank_arrivals
                    and len(p.get('exit_map_initial_pose', [])) != 3):
                raise ValueError('Each elevator needs its own destination initial pose')
        self.bank_selector = ArrivalSelector(elevators)
        self.bank_messages = {}
        timeout = config.get('wait_timeout_sec', 0.)
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout < 0:
            raise ValueError('Invalid arrival wait timeout')
        self.bank_wait_timeout = float(timeout)  # Zero means no preboarding wait limit.
        BankObservationReturn.setup_bank_observation_return(self)
        for e in elevators:
            self.create_subscription(String, e['door_topic'],
                lambda msg, i=e['id']: self.bank_door_callback(i, msg), 10,
                callback_group=self.safety_group)
        if not self.lift_cycle_enabled:
            self.bank_body_sub=self.create_subscription(Odometry,self.odom_topic,self.lift_odom_callback,qos_profile_sensor_data,callback_group=self.input_group)
            self.bank_nav_status_sub=self.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',self.lift_nav_status_callback,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE),callback_group=self.safety_group)
        self.bank_stage = 'WAIT_WAYPOINT'

    @motion_locked
    def bank_door_callback(self, index, msg):
        self.bank_selector.observe(index, msg.data, time.monotonic())
        self.bank_messages[index] = msg
        if index == self.bank_selected:
            self.door_state_callback(msg)
        if (getattr(self, 'bank_enabled', False)
                and self.bank_stage == 'WAIT_ARRIVAL'
                and self.bank_selector.available(index, time.monotonic())):
            # A confirmed opening can be shorter than the main-loop period.
            # Bind the cabin while this observation is current, without sending
            # a navigation goal from the door subscription. Approach stays
            # outside the doorway; boarding still requires a new confirmed OPEN.
            self.bank_tick(select_only=True)

    def bank_snapshot(self):
        return dict(enabled=getattr(self, 'bank_enabled', False),
                    stage=getattr(self, 'bank_stage', 'DISABLED'),
                    selected_id=getattr(self, 'bank_selected', None),
                    approach_open_confirmed=getattr(self, 'bank_approach_open_confirmed', False),
                    observation_returns=getattr(self, 'bank_observation_returns', 0),
                    arrival_waypoint_file=getattr(self, 'bank_arrival_waypoint_file', ''))

    def bank_approach_authorized(self, x, y):
        """Use the observed arrival only for the configured goal outside the door."""
        if (not getattr(self, 'bank_enabled', False)
                or not getattr(self, 'bank_approach_open_confirmed', False)
                or getattr(self, 'bank_stage', '') not in ('APPROACH', 'YIELD_CANCEL', 'YIELD_WAIT')):
            return False
        if not math.isfinite(x) or not math.isfinite(y):
            return False
        cabin = self.bank_selector.elevators.get(self.bank_selected)
        if cabin is None or math.hypot(x-cabin['approach'][0], y-cabin['approach'][1]) > 1e-6:
            return False
        if (not self.door_source_valid or self.last_door_state_time is None
                or not 0 <= time.monotonic()-self.last_door_state_time <= self.door_state_stale_sec):
            return False
        for pose in ((self.robot_x, self.robot_y, self.robot_yaw), tuple(cabin['approach'])):
            if any(value is None or not math.isfinite(value) for value in pose):
                return False
            corners = self.robot_footprint_corners(*pose)
            if max(self.world_to_elevator_local(px, py)[1] for px, py in corners) >= -.3:
                return False
        return True

    def bank_point_blocks_approach(self, x, y):
        """Check the swept approach corridor, excluding the door beyond its goal."""
        cabin = self.bank_selector.elevators.get(self.bank_selected)
        if cabin is None:
            return True
        gx, gy = cabin['approach'][:2]
        dx, dy = gx-self.robot_x, gy-self.robot_y
        length2 = dx*dx + dy*dy
        t = 0. if length2 <= 1e-12 else max(0., min(1.,
            ((x-self.robot_x)*dx + (y-self.robot_y)*dy)/length2))
        radius = math.hypot(max(self.robot_front_length, self.robot_rear_length),
                            max(self.robot_left_width, self.robot_right_width)) + .15
        return math.hypot(x-self.robot_x-t*dx, y-self.robot_y-t*dy) <= radius

    def bank_dynamic_doorway_occupied(self):
        scan=self.latest_scan
        if scan is None:return True
        count=0
        for index,distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min<=distance<=scan.range_max:continue
            angle=self.robot_yaw+scan.angle_min+index*scan.angle_increment
            x=self.robot_x+distance*math.cos(angle);y=self.robot_y+distance*math.sin(angle)
            side,depth=self.world_to_elevator_local(x,y)
            if not (-.85<=side<=.85 and -1.2<=depth<=1.0):continue
            if self.is_near_wall_on_static_map(x,y,.15):continue
            if (getattr(self, 'bank_approach_open_confirmed', False)
                    and not self.bank_point_blocks_approach(x, y)):
                continue
            count+=1
            if count>=self.exiting_person_min_points:return True
        return False

    @motion_locked
    def bank_pause_approach(self):
        if self.stop_active or self.bank_stage!='APPROACH':return
        self.bank_stage='YIELD_CANCEL';self.bank_yield_started=time.monotonic();self.bank_clear_since=None
        self.operation_phase='BANK_YIELDING';self.emit_stop()
        self.publish_status('降車者・開口の障害物を検出：接近目標を取消し、ドア外で譲ります')
        self.safety_event('bank_yield_requested')
        self.request_nav_cancel()

    def bank_approach_cancelled(self):
        self.goal_sent=False;self.current_goal_x=self.current_goal_y=None;self.manual_goal_yaw=None
        self.bank_stage='YIELD_WAIT';self.operation_phase='BANK_YIELDING'
        self.safety_event('bank_yield_navigation_terminal')

    @motion_locked
    def bank_tick(self, *, select_only=False):
        if not getattr(self, 'bank_enabled', False) or self.stop_active or self.shutdown_requested:
            return
        return_enabled = getattr(self, 'bank_return_to_observation_enabled', False)
        if return_enabled and self.bank_stage in ('RETURN_WAIT', 'RETURNING', 'RETURN_STOP'):
            if not select_only:
                self.bank_return_tick()
            return
        if return_enabled and not select_only and self.bank_return_from_door_if_needed():
            return
        if self.bank_stage in ('YIELD_CANCEL','YIELD_WAIT'):
            self.emit_stop()
            if not self.inputs_valid() or not self.stop_route.verified:
                self.request_motion_stop('BANK_YIELD_INPUT_OR_STOP_ROUTE_LOST');return
            elapsed=time.monotonic()-self.bank_yield_started
            if self.bank_stage=='YIELD_CANCEL':
                self.request_nav_cancel()
                if self.navigation_unresolved():
                    if elapsed>self.cancel_timeout_sec:self.request_motion_stop('BANK_YIELD_CANCEL_TIMEOUT')
                    return
                self.bank_stage='YIELD_WAIT'
            if self.bank_wait_timeout > 0 and elapsed>self.bank_wait_timeout:
                self.request_motion_stop('BANK_YIELD_TIMEOUT');return
            approach = self.bank_selector.elevators[self.bank_selected]['approach']
            clear=(not self.bank_dynamic_doorway_occupied()
                   and self.bank_approach_authorized(*approach[:2])
                   and getattr(self,'lift_nav_status_seen',False) and not self.lift_foreign_active_ids
                   and self.lift_body_stopped(time.monotonic(),self.get_clock().now().nanoseconds/1e9))
            if not clear:self.bank_clear_since=None;return
            if self.bank_clear_since is None:self.bank_clear_since=time.monotonic();return
            if time.monotonic()-self.bank_clear_since<self.exiting_person_clear_time_sec:return
            self.safety_lock_pub.publish(Bool(data=False));self.cancel_state='NONE';self.cancel_requested_at=None
            self.bank_stage='APPROACH';self.operation_phase='BANK_APPROACH'
            self.safety_event('bank_yield_clear_resume')
        if self.bank_stage == 'WAIT_WAYPOINT' and self.waypoint_cycle_armed:
            self.bank_started = time.monotonic()
            self.bank_stage = 'WAIT_ARRIVAL'
            self.operation_phase = 'WAIT_ARRIVAL'
            self.publish_status(f'waypoint到達：{len(self.bank_selector.elevators)}基の開扉を監視して到着かごを待っています')
        if self.bank_stage == 'WAIT_ARRIVAL':
            if self.bank_wait_timeout > 0 and time.monotonic()-self.bank_started > self.bank_wait_timeout:
                self.request_motion_stop('BANK_ARRIVAL_TIMEOUT')
                return
            if not self.inputs_valid() or self.navigation_unresolved():
                return
            if return_enabled and not self.bank_capture_observation_pose():
                return
            index = self.bank_selector.choose(self.robot_x, self.robot_y, time.monotonic())
            if index is None:
                return
            self.bank_selected = index
            self.bank_approach_open_confirmed = self.bank_selector.available(index, time.monotonic())
            e = self.bank_selector.elevators[index]
            arrival = getattr(self, 'bank_arrivals', {}).get(index)
            if arrival:
                self.exit_map_geometry = arrival['geometry']
                self.exit_map_geometry_file = arrival['geometry_file']
                self.bank_arrival_waypoint_file = arrival['waypoint_file']
                self.safety_event('bank_arrival_bound', selected_id=index,
                    geometry_file=self.exit_map_geometry_file,
                    waypoint_file=self.bank_arrival_waypoint_file)
            elif self.switch_map_after_exit and 'exit_map_initial_pose' in e['parameters']:
                # Legacy banks explicitly provide a seed for each cabin. A
                # shared geometry cached during setup must not override it.
                self.exit_map_geometry = None
                self.exit_map_geometry_file = ''
            # Change geometry only while idle and wholly outside the new doorway.
            self.use_elevator_polygon = False
            for name, value in getattr(self, 'bank_door_front_defaults', {}).items():
                setattr(self, name, value)
            for name, value in e['parameters'].items():
                if name in ('elevator_polygon_x', 'elevator_polygon_y'):
                    continue
                setattr(self, name, value)
            if self.use_elevator_polygon:
                self.elevator_polygon = list(zip(e['parameters']['elevator_polygon_x'],
                                                e['parameters']['elevator_polygon_y']))
            self.elevator_geometry_valid = True
            self.configure_door_based_frame()
            if not self.elevator_geometry_valid or self.doorway_region() != 'OUTSIDE':
                self.request_motion_stop('BANK_GEOMETRY_OR_OUTSIDE_INVALID')
                return
            self.door_state_callback(self.bank_messages[index])
            self.publish_geometry_markers()
            self.bank_stage = 'APPROACH'
            self.operation_phase = 'BANK_APPROACH'
            self.safety_event('bank_arrival_selected', selected_id=index,
                              source='door_callback' if select_only else 'main_loop')
            self.publish_status(f'EV{index}の開扉を確認：ドア外の接近点へ移動します')
        if select_only:
            return
        if (self.bank_stage == 'READY_TO_BOARD' and not self.entry_enabled
                and self.bank_wait_timeout > 0
                and time.monotonic()-self.bank_ready_at > self.bank_wait_timeout):
            self.request_motion_stop('BANK_OPEN_RECONFIRM_TIMEOUT')
            return
        if self.bank_stage == 'APPROACH' and self.bank_dynamic_doorway_occupied():
            self.bank_pause_approach();return
        if self.bank_stage == 'APPROACH' and not self.navigation_unresolved():
            e = self.bank_selector.elevators[self.bank_selected]
            if not self.bank_approach_authorized(*e['approach'][:2]):
                self.operation_phase='BANK_WAIT_OPEN'
                self.publish_status('ドア外で待機：新しい観測と安全な接近位置を確認しています')
                if self.bank_wait_timeout > 0 and time.monotonic()-self.bank_started>self.bank_wait_timeout:
                    self.request_motion_stop('BANK_OPEN_RECONFIRM_TIMEOUT')
                return
            self.manual_goal_yaw = e['approach'][2]
            if self.submit_navigation(*e['approach'][:2], mode='bank_approach'):
                self.operation_phase = 'BANK_APPROACH'

    def bank_approach_result(self, x, y):
        self.goal_sent = False
        self.current_goal_x = self.current_goal_y = None
        self.manual_goal_yaw = None
        # Nav2 success can race with preemption; never board at an old endpoint.
        if math.hypot(self.robot_x-x, self.robot_y-y) > .35:
            self.operation_phase = 'BANK_APPROACH'
            return
        if self.doorway_region() != 'OUTSIDE':
            self.request_motion_stop('BANK_APPROACH_NOT_OUTSIDE')
            return
        self.bank_stage = 'READY_TO_BOARD'
        self.bank_approach_open_confirmed = False
        self.bank_ready_at = time.monotonic()
        self.operation_phase = 'WAIT_START'
        # An observed arrival is already OPEN. Do not wait for another close/open.
        self.waypoint_cycle_closed_seen = True
        self.publish_status(f'EV{self.bank_selected}前へ到達：新鮮な開扉・IMU・静止を再確認中')
