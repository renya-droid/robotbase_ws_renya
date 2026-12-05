"""MPPI weight handoff using fake parameter services; no robot or ROS context."""
from concurrent.futures import Future
from types import SimpleNamespace as NS

import pytest
from rcl_interfaces.msg import ParameterType as T, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters

from elevator_space_navigation.controller_weights import validate_controller_weight_settings
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.elevator_entry_map_diff import restore_costmap_profile_on_shutdown
from test_motion_watchdog import Harness


class Client:
    def __init__(self):
        self.requests = []
        self.futures = []
    def service_is_ready(self):
        return True
    def call_async(self, request):
        self.requests.append(request)
        future = Future(); self.futures.append(future)
        return future


def snapshot(weights=(40., 5.), plugin='nav2_mppi_controller::MPPIController', vx_min=-.3,
             critics=('PreferForwardCritic', 'PathAngleCritic')):
    return GetParameters.Response(values=[
        ParameterValue(type=T.PARAMETER_STRING, string_value=plugin),
        ParameterValue(type=T.PARAMETER_DOUBLE, double_value=vx_min),
        ParameterValue(type=T.PARAMETER_STRING_ARRAY, string_array_value=list(critics)),
        *[ParameterValue(type=T.PARAMETER_DOUBLE, double_value=v) for v in weights],
    ])


class ProfileHarness(Harness):
    request_costmap_profile = ElevatorEntryMapDiff.request_costmap_profile
    make_costmap_request = ElevatorEntryMapDiff.make_costmap_request
    costmap_profile_callback = ElevatorEntryMapDiff.costmap_profile_callback

    def __init__(self, monkeypatch):
        super().__init__(monkeypatch)
        self.dynamic_costmap_profile = self.dynamic_controller_profile = True
        self.controller_plugin_id = 'FollowPath'
        self.entry_prefer_forward_cost_weight = self.entry_path_angle_cost_weight = 0.
        self.nav_profile_timeout_sec = 5.
        self.controller_original_weights = self.controller_snapshot_future = None
        self.controller_snapshot_started = None
        self.costmap_profile_state = 'normal'
        self.costmap_profile_request = self.costmap_profile_started = None
        self.costmap_profile_success = True
        self.costmap_profile_pending = 0
        self.costmap_restore_required = False
        self.global_costmap_param_client = Client()
        self.local_costmap_param_client = Client()
        self.controller_get_client = Client()
        self.controller_param_client = Client()
        self.inflation_radius = .4
        self.entry_cost_scaling_factor = 8.
        self.entry_global_inflation_radius = self.entry_global_cost_scaling_factor = 0.
        self.normal_inflation_radius = .7
        self.normal_global_cost_scaling_factor = 3.
        self.normal_local_cost_scaling_factor = 5.
        self.lift_foreign_active_ids = set()

    def get_logger(self):
        return NS(info=lambda _: None, warn=lambda _: None, error=lambda _: None)

    def capture(self, response=None):
        assert not self.request_costmap_profile('entry')
        assert not self.global_costmap_param_client.requests
        self.controller_get_client.futures[-1].set_result(response or snapshot())

    def replies(self, success=True):
        for client in (self.global_costmap_param_client, self.local_costmap_param_client,
                       self.controller_param_client):
            if not client.futures or client.futures[-1].done():
                continue
            client.futures[-1].set_result(SetParameters.Response(results=[
                SetParametersResult(successful=success or client is not self.controller_param_client),
                SetParametersResult(successful=True)]))


def values(request):
    return {p.name: p.value.double_value for p in request.parameters}


def test_entry_waits_for_all_services_and_restores_actual_original_weights(monkeypatch):
    h = ProfileHarness(monkeypatch)
    assert h.request_costmap_profile('normal')
    h.capture(snapshot(weights=(27., 3.5)))
    assert h.controller_get_client.requests[0].names[-2:] == [
        'FollowPath.PreferForwardCritic.cost_weight', 'FollowPath.PathAngleCritic.cost_weight']
    assert not h.request_costmap_profile('entry')
    assert h.costmap_profile_pending == 3 and h.costmap_restore_required
    request = h.controller_param_client.requests[-1]
    assert values(request) == dict(zip(h.controller_weight_names(), (0., 0.)))
    assert not h.submit_navigation(0., 1., 'entry')
    h.replies()
    assert h.request_costmap_profile('entry') and h.costmap_profile_state == 'entry'
    assert not h.request_costmap_profile('normal')
    assert values(h.controller_param_client.requests[-1]) == dict(zip(h.controller_weight_names(), (27., 3.5)))
    h.replies()
    assert h.request_costmap_profile('normal') and not h.costmap_restore_required
    assert h.controller_original_weights is None
    # The next ride captures the then-current values, rather than reusing 40/5.
    assert not h.request_costmap_profile('entry')
    assert len(h.controller_get_client.requests) == 2


def test_partial_update_failure_blocks_navigation_and_restores_even_before_entry_ready(monkeypatch):
    h = ProfileHarness(monkeypatch); h.capture()
    h.request_costmap_profile('entry'); h.replies(success=False)
    assert h.stop_active and h.stop_reason == 'NAV_PROFILE_UPDATE_FAILED'
    assert h.costmap_profile_state == 'unknown' and h.costmap_restore_required
    assert not h.submit_navigation(0., 1., 'entry')
    h.request_costmap_profile('normal'); h.replies()
    assert h.costmap_profile_state == 'normal' and not h.costmap_restore_required
    assert h.stop_active  # Restoring parameters never releases a stop.


@pytest.mark.parametrize('response', [
    snapshot(plugin='dwb_core::DWBLocalPlanner'), snapshot(vx_min=0.),
    snapshot(critics=('PreferForwardCritic',)), snapshot(weights=(float('nan'), 5.)),
    GetParameters.Response(values=[]),
])
def test_incompatible_controller_is_not_modified(monkeypatch, response):
    h = ProfileHarness(monkeypatch); h.capture(response)
    assert h.stop_active and h.stop_reason.startswith('CONTROLLER_SNAPSHOT_FAILED')
    assert not h.global_costmap_param_client.requests and not h.controller_param_client.requests


def test_snapshot_timeout_stops_without_changing_controller(monkeypatch):
    h = ProfileHarness(monkeypatch); h.request_costmap_profile('entry')
    h.now += 5.1; h.request_costmap_profile('entry')
    assert h.stop_reason == 'CONTROLLER_SNAPSHOT_TIMEOUT'
    h.controller_get_client.futures[-1].set_result(snapshot())
    assert h.controller_original_weights is None and not h.controller_param_client.requests


def test_update_timeout_keeps_pending_request_until_late_reply_then_allows_restore(monkeypatch):
    h = ProfileHarness(monkeypatch); h.capture(); h.request_costmap_profile('entry')
    h.now += 5.1; h.request_costmap_profile('entry')
    assert h.stop_reason == 'NAV_PROFILE_UPDATE_TIMEOUT' and h.costmap_profile_pending == 3
    assert not h.request_costmap_profile('normal')  # Do not race an unresolved update.
    h.replies()
    h.request_costmap_profile('normal'); h.replies()
    assert h.costmap_profile_state == 'normal' and not h.costmap_restore_required and h.stop_active


def test_foreign_navigation_prevents_weight_changes(monkeypatch):
    h = ProfileHarness(monkeypatch); h.lift_foreign_active_ids = {'another-owner'}
    assert not h.request_costmap_profile('entry')
    assert not h.controller_get_client.requests and not h.controller_param_client.requests


def test_canceled_snapshot_does_not_supply_next_ride(monkeypatch):
    h = ProfileHarness(monkeypatch)
    h.request_costmap_profile('entry')
    old_read = h.controller_get_client.futures[-1]
    assert h.request_costmap_profile('normal')
    h.request_costmap_profile('entry')
    new_read = h.controller_get_client.futures[-1]
    old_read.set_result(snapshot(weights=(40., 5.)))
    assert h.controller_snapshot_future is new_read and h.controller_original_weights is None
    new_read.set_result(snapshot(weights=(30., 4.)))
    assert list(h.controller_original_weights.values()) == [30., 4.]


def test_shutdown_waits_for_controller_restore_as_well_as_costmaps(monkeypatch):
    h = ProfileHarness(monkeypatch); h.capture(); h.request_costmap_profile('entry'); h.replies()
    h.timer = NS(cancel=lambda: None)
    monkeypatch.setattr('elevator_space_navigation.elevator_entry_map_diff.rclpy.ok', lambda: True)
    def spin(**kwargs):
        h.now += .1
        for client in (h.global_costmap_param_client, h.local_costmap_param_client):
            if not client.futures[-1].done():
                client.futures[-1].set_result(SetParameters.Response(results=[
                    SetParametersResult(successful=True), SetParametersResult(successful=True)]))
        if h.now > 100.4:
            h.replies()
    result = restore_costmap_profile_on_shutdown(h, NS(spin_once=spin), timeout_sec=1.)
    assert h.now > 100.4 and result['profile_restored'] and not h.costmap_restore_required
    assert values(h.controller_param_client.requests[-1]) == dict(zip(h.controller_weight_names(), (40., 5.)))
    assert h.stop_active and h.shutdown_requested and not h.nav_client.sent


@pytest.mark.parametrize('settings', [
    {'dynamic_controller_profile': 'true'},
    {'dynamic_controller_profile': True, 'dynamic_costmap_profile': False},
    {'entry_prefer_forward_cost_weight': -1.}, {'entry_path_angle_cost_weight': float('nan')},
    {'nav_profile_timeout_sec': 0.}, {'controller_plugin_id': ''},
])
def test_controller_settings_reject_invalid_values(settings):
    with pytest.raises(ValueError):
        validate_controller_weight_settings(settings)
