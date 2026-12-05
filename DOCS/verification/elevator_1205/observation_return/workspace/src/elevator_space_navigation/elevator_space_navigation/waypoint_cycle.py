"""Arm one correlated door cycle after the waypoint owner's arrival."""

from uuid import uuid4

from std_srvs.srv import Trigger

from .motion_watchdog import motion_locked


class WaypointCycleLink:
    def setup_waypoint_cycle(self):
        self.declare_parameter('waypoint_allow_map_switch', False)
        self.waypoint_allow_map_switch = self.get_parameter('waypoint_allow_map_switch').value
        if type(self.waypoint_allow_map_switch) is not bool:
            raise ValueError('waypoint_allow_map_switch must be boolean')
        self.waypoint_cycle_closed_seen = False
        self.waypoint_cycle_id = None
        self.waypoint_cycle_result = ''
        self.waypoint_cycle_armed = False
        self.waypoint_cycle_service = self.create_service(
            Trigger, '/elevator_cycle_start', self.arm_waypoint_cycle,
            callback_group=self.safety_group)

    @motion_locked
    def arm_waypoint_cycle(self, _request, response):
        response.success = False
        if self.auto_start_on_closed:
            response.message = 'waypoint連携用設定を選んでください（起動時の自動開始を無効にします）'
        elif not self.use_full_door_cycle or not self.use_door_open_check:
            response.message = 'waypoint連携にはドア監視と入退室サイクルが必要です'
        elif (self.switch_map_after_exit or getattr(self,'switch_map_before_exit',False)) and not getattr(self, 'waypoint_allow_map_switch', False):
            response.message = 'このwaypoint連携は同じ地図での入退室用です'
        elif getattr(self,'exit_map_requires_restart',False):
            response.message = '地図切替要求後のため、地図と自己位置を確認して制御を再起動してください'
        elif (self.shutdown_requested or self.stop_active or self.navigation_unresolved()
              or self.waypoint_cycle_armed or (self.entry_enabled and not self.operation_finished)):
            response.message = '入退室または終了処理が進行中です'
        elif (getattr(self,'switch_map_before_exit',False) or self.switch_map_after_exit) and not self.departure_map_ready():
            response.message = '出発地図と現在の/mapが一致しません。地図・初期位置を確認してください'
        elif not self.inputs_valid() or self.doorway_region() != 'OUTSIDE':
            response.message = '新しいセンサー・自己位置と車体全体のドア外位置を確認してください'
        else:
            if getattr(self, 'bank_return_to_observation_enabled', False):
                self.bank_reset_for_waypoint()
            self.waypoint_cycle_id = uuid4().hex
            self.waypoint_cycle_result = ''
            self.waypoint_cycle_armed = True
            self.waypoint_cycle_closed_seen = False
            self.auto_start_consumed = False
            self.entry_enabled = False
            self.operation_finished = False
            self.operation_phase = 'WAIT_START'
            response.success = True
            response.message = self.waypoint_cycle_id
            self.publish_status('waypoint到着要求を受理：最初の閉扉確認から一連動作を自動開始します')
        return response
