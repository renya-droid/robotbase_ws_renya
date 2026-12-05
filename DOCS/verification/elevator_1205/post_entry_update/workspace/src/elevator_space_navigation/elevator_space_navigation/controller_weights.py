"""Temporary MPPI critic weights, coupled to the elevator costmap profile."""
import math
import time


DEFAULTS = dict(dynamic_controller_profile=False, controller_plugin_id='FollowPath',
                entry_prefer_forward_cost_weight=0., entry_path_angle_cost_weight=0.,
                nav_profile_timeout_sec=5.)
CRITICS = ('PreferForwardCritic', 'PathAngleCritic')


def validate_controller_weight_settings(settings):
    if type(settings.get('dynamic_controller_profile', False)) is not bool:
        raise ValueError('dynamic_controller_profile must be boolean')
    if settings.get('dynamic_controller_profile', False) and not settings.get('dynamic_costmap_profile', True):
        raise ValueError('controller profile requires dynamic_costmap_profile')
    plugin = settings.get('controller_plugin_id', 'FollowPath')
    if not isinstance(plugin, str) or not plugin or any(c.isspace() for c in plugin):
        raise ValueError('controller_plugin_id must be nonempty and contain no whitespace')
    for key in ('entry_prefer_forward_cost_weight', 'entry_path_angle_cost_weight', 'nav_profile_timeout_sec'):
        value = settings.get(key, DEFAULTS[key])
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError(key + ' must be finite and nonnegative')
    if settings.get('nav_profile_timeout_sec', 5.) <= 0:
        raise ValueError('nav_profile_timeout_sec must be positive')


class ControllerWeightProfile:
    def setup_controller_weights(self):
        from rcl_interfaces.srv import GetParameters, SetParameters

        for key, value in DEFAULTS.items():
            self.declare_parameter(key, value)
            setattr(self, key, self.get_parameter(key).value)
        settings = {k: getattr(self, k) for k in DEFAULTS}
        settings['dynamic_costmap_profile'] = self.dynamic_costmap_profile
        validate_controller_weight_settings(settings)
        self.controller_original_weights = None
        self.controller_snapshot_future = None
        self.controller_snapshot_started = None
        if self.dynamic_controller_profile:
            self.controller_get_client = self.create_client(GetParameters, '/controller_server/get_parameters')
            self.controller_param_client = self.create_client(SetParameters, '/controller_server/set_parameters')

    def controller_weight_names(self):
        return [self.controller_plugin_id + '.' + critic + '.cost_weight' for critic in CRITICS]

    def capture_controller_weights(self):
        from rcl_interfaces.srv import GetParameters

        if self.controller_original_weights is not None:
            return True
        if self.controller_snapshot_future is not None:
            if time.monotonic() - self.controller_snapshot_started > self.nav_profile_timeout_sec:
                if not self.stop_active:
                    self.request_motion_stop('CONTROLLER_SNAPSHOT_TIMEOUT')
            return False
        if not self.controller_get_client.service_is_ready():
            return False
        names = [self.controller_plugin_id + '.' + key for key in ('plugin', 'vx_min', 'critics')]
        names += self.controller_weight_names()
        self.controller_snapshot_started = time.monotonic()
        try:
            self.controller_snapshot_future = self.controller_get_client.call_async(GetParameters.Request(names=names))
            self.controller_snapshot_future.add_done_callback(self.controller_snapshot_callback)
        except Exception as exc:
            self.controller_snapshot_future = None
            self.request_motion_stop('CONTROLLER_SNAPSHOT_FAILED ' + str(exc))
        return False

    def controller_snapshot_callback(self, future):
        with self.motion_lock:
            self._controller_snapshot_callback(future)

    def _controller_snapshot_callback(self, future):
        from rcl_interfaces.msg import ParameterType

        if future is not self.controller_snapshot_future:
            return  # A canceled ride must not supply the next ride's snapshot.
        self.controller_snapshot_future = None
        if self.stop_active or self.shutdown_requested or not self.entry_enabled or self.operation_finished:
            return
        try:
            values = future.result().values
            if len(values) != 5:
                raise ValueError('incomplete controller parameter response')
            plugin, vx_min, critics, *weights = values
            if (plugin.type != ParameterType.PARAMETER_STRING
                    or plugin.string_value not in ('nav2_mppi_controller::MPPIController',
                                                   'nav2_mppi_controller/MPPIController')):
                raise ValueError('controller must be MPPI')
            if (vx_min.type != ParameterType.PARAMETER_DOUBLE
                    or not math.isfinite(vx_min.double_value) or vx_min.double_value >= 0):
                raise ValueError('MPPI vx_min does not allow reversing')
            if critics.type != ParameterType.PARAMETER_STRING_ARRAY or not set(CRITICS) <= set(critics.string_array_value):
                raise ValueError('required MPPI critics are not loaded')
            if any(v.type != ParameterType.PARAMETER_DOUBLE or not math.isfinite(v.double_value)
                   or v.double_value < 0 for v in weights):
                raise ValueError('invalid MPPI critic weights')
            self.controller_original_weights = dict(zip(self.controller_weight_names(),
                                                        (v.double_value for v in weights)))
            self.safety_event('controller_weights_captured', weights=self.controller_original_weights,
                              vx_min=vx_min.double_value)
        except Exception as exc:
            self.request_motion_stop('CONTROLLER_SNAPSHOT_FAILED ' + str(exc))

    def make_controller_request(self, profile):
        from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
        from rcl_interfaces.srv import SetParameters

        if profile == 'entry':
            weights = dict(zip(self.controller_weight_names(), (
                self.entry_prefer_forward_cost_weight, self.entry_path_angle_cost_weight)))
        else:
            weights = self.controller_original_weights
        return SetParameters.Request(parameters=[Parameter(name=k, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(v))) for k, v in weights.items()])

    def controller_weights_snapshot(self):
        return dict(enabled=getattr(self, 'dynamic_controller_profile', False),
                    original=getattr(self, 'controller_original_weights', None),
                    snapshot_pending=getattr(self, 'controller_snapshot_future', None) is not None,
                    entry_prefer_forward_cost_weight=getattr(self, 'entry_prefer_forward_cost_weight', 0.),
                    entry_path_angle_cost_weight=getattr(self, 'entry_path_angle_cost_weight', 0.))
