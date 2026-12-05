"""Independent evaluation publisher. No velocity, cancellation, or reset API."""
import copy
import json
import math
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Path
from action_msgs.msg import GoalStatusArray
from tf2_ros import Buffer, TransformListener
from .sweep_geometry import DEFAULTS, make_geometry
from .sweep_core import SweepCore, yaw
from .sweep_protocol import geometry_signature
from .observation_ros import ObservationGuard

class SweepEvaluator(ObservationGuard, Node):
    def __init__(self):
        super().__init__('elevator_sweep_evaluator')
        self.setup_observation_guard()
        from .sweep_horizon import setup_horizon
        profile=setup_horizon(self)
        params = {}
        for key, value in DEFAULTS.items():
            self.declare_parameter(key, value)
            params[key] = self.get_parameter(key).value
        if params['use_odom_pose']:
            raise ValueError('sweep evaluator currently requires a map-frame pose topic')
        self.model = make_geometry(params, self.get_logger())
        self.model.sweep_horizon_profile=profile
        self.model.observation_profile=self.observation_profile
        self.geometry = geometry_signature(self.model)
        self.core = SweepCore(self.model)
        self.boot = uuid.uuid4().hex
        self.sequence = 0
        self.owner_context = None
        self.input_error = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.output = self.create_publisher(String, '/elevator_sweep_evaluation', 10)
        self.create_subscription(String, '/elevator_motion_context', self.context_callback, qos)
        self.create_subscription(LaserScan, params['scan_topic'], self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, params['pose_topic'], self.pose_callback, qos_profile_sensor_data)
        self.create_subscription(Path, '/plan', lambda m:self.core.set_plan(m, time.monotonic()), 10)
        self.create_subscription(Path, '/transformed_global_plan', self.controller_path_callback, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', lambda m:setattr(self.core,'nav_statuses',[(bytes(s.goal_info.goal_id.uuid).hex(),s.status) for s in m.status_list]), qos)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.1, self.evaluate, clock=self.steady)

    def context_callback(self, msg):
        try:
            c = json.loads(msg.data)
            if c['schema'] != 1 or c['geometry'] != self.geometry:
                self.input_error = 'OWNER_GEOMETRY_MISMATCH'
                return
            self.owner_context = c
            self.core.set_context(c)
            if self.input_error == 'OWNER_GEOMETRY_MISMATCH':
                self.input_error = None
        except (ValueError, KeyError, TypeError):
            return

    def scan_callback(self, msg):
        if self.observation_guard_enabled:
            self.observe_scan(msg)
            self.core.receive('scan',msg,time.monotonic())
            return
        if msg.header.frame_id != 'base_footprint':
            try:
                tr = self.tf.lookup_transform('base_footprint', msg.header.frame_id, Time.from_msg(msg.header.stamp))
                q, p = tr.transform.rotation, tr.transform.translation
                if math.hypot(p.x,p.y)>1e-6 or abs(yaw(q))>1e-6 or abs(q.x)>1e-6 or abs(q.y)>1e-6:
                    raise ValueError('nonzero planar laser extrinsic is unsupported')
                msg = copy.deepcopy(msg)
                msg.header.frame_id = 'base_footprint'
            except Exception:
                self.input_error = 'SCAN_TRANSFORM_UNAVAILABLE'
                return
        self.input_error = None
        self.core.receive('scan', msg, time.monotonic())

    def pose_callback(self,msg):
        self.observe_pose(msg)
        self.core.receive('pose',msg,time.monotonic())

    def controller_path_callback(self, msg):
        try:
            if msg.header.frame_id != 'map':
                tr = self.tf.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
                a = yaw(tr.transform.rotation)
                msg = copy.deepcopy(msg)
                for pose in msg.poses:
                    p, q = pose.pose.position, pose.pose.orientation
                    x, y = p.x, p.y
                    p.x = tr.transform.translation.x+math.cos(a)*x-math.sin(a)*y
                    p.y = tr.transform.translation.y+math.sin(a)*x+math.cos(a)*y
                    pa = yaw(q)+a
                    q.x=q.y=0.; q.z=math.sin(pa/2); q.w=math.cos(pa/2)
                msg.header.frame_id = 'map'
            self.core.receive('controller_plan', msg, time.monotonic())
        except Exception:
            self.core.inputs.pop('controller_plan', None)

    def evaluate(self):
        now, ros_now = time.monotonic(), self.get_clock().now().nanoseconds/1e9
        self.sequence += 1
        c = self.owner_context or {}
        try:
            if self.observation_guard_enabled:
                snapshot=self.get_observation()
                self.publish_observation(snapshot['detail'])
                self.core.observation=snapshot.get('evidence')
                self.input_error=None if snapshot.get('evidence') is not None and snapshot['evidence'].reason=='OK' else snapshot['detail']['reason']
                if self.core.observation is not None:
                    self.core.receive('scan',snapshot['scan'],snapshot['receipt'])
            result = self.core.evaluate(now, ros_now)
            health = self.core.health(now, ros_now)
            ready = all(health[k]['valid'] for k in ('scan','pose')) and self.input_error is None
            if self.input_error:
                result.update(state='INDETERMINATE', reasons=[self.input_error])
            plan = self.core.inputs.get('plan')
            plan_stamp = None if plan is None else (plan['msg'].header.stamp.sec*1000000000+plan['msg'].header.stamp.nanosec)
            result.update(schema=1, owner_id=c.get('owner_id'), epoch=c.get('epoch'), nav_token=c.get('nav_token'),
                          nav_uuid=c.get('nav_uuid'), selected_goal=c.get('goal'), geometry=self.geometry,
                          boot_id=self.boot, sequence=self.sequence, ready=ready, health=health,
                          plan_stamp_ns=plan_stamp, issued_ros=self.get_clock().now().nanoseconds/1e9)
            # Compact transport: raw poses/scans remain in the recorder; the
            # stop link receives identity, validity, reasons and first distance.
            for key in ('forward_sweep_poses','obstacle_points','estimated_shadow_rays'):
                result.pop(key, None)
        except Exception as exc:
            result = dict(schema=1, state='INDETERMINATE', reasons=['EVALUATOR_EXCEPTION '+type(exc).__name__],
                          owner_id=c.get('owner_id'), epoch=c.get('epoch'), nav_token=c.get('nav_token'),
                          nav_uuid=c.get('nav_uuid'), selected_goal=c.get('goal'), geometry=self.geometry,
                          boot_id=self.boot, sequence=self.sequence, ready=False,
                          issued_ros=self.get_clock().now().nanoseconds/1e9)
        self.output.publish(String(data=json.dumps(result, allow_nan=False)))

def main(args=None):
    from .observer_lifecycle import run_observer
    run_observer(SweepEvaluator, args)

if __name__ == '__main__':
    main()
