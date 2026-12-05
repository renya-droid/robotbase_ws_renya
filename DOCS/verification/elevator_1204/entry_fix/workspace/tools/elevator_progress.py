"""Read-only presentation of elevator telemetry; no ROS or control operations."""
from collections import deque
import json
import time

STEPS = ('開始待ち', '開扉・入室判断', '入室', '閉扉確認', '昇降',
         '停止・開扉確認', '退出', '退出停止確認', '地図切替', '完了')
PHASES = {
    'WAIT_START': ('開始要求待ち', 0),
    'WAIT_ARRIVAL': ('エレベーターの到着・号機選択待ち', 1),
    'BANK_APPROACH': ('選択したエレベーターの前へ移動中', 1),
    'BANK_WAIT_OPEN': ('選択したエレベーターの開扉待ち', 1),
    'BANK_YIELDING': ('他者に通路を譲って待機中', 1),
    'WAIT_INITIAL_OPEN': ('開扉・入室条件を確認中', 1),
    'WAIT_SKIP_CLOSE': ('今回は乗車見送り：次の閉扉待ち', 1),
    'WAIT_SKIP_OPEN': ('乗車見送り後：次の開扉待ち', 1),
    'ENTERING': ('入室中', 2),
    'WAIT_BOARD_STOP': ('乗車位置・車体停止を確認中', 2),
    'YIELD_BACKING': ('降車者に通路を譲るため低速後退中', 1),
    'YIELD_WAIT_CLEAR': ('降車者の通過・車体停止・開扉を確認中', 1),
    'YIELD_RETURNING': ('後退前の待機位置へ低速で復帰中', 1),
    'YIELD_WAIT_RETURN_STOP': ('元の待機位置・向き・車体停止を確認中', 1),
    'WAIT_CLOSE': ('乗車後の閉扉確認待ち', 3),
    'WAIT_LIFT_START': ('閉扉確認済み：昇降開始待ち', 4),
    'WAIT_LIFT_STOP': ('昇降中：減速・停止を確認中（IMU推定）', 4),
    'WAIT_DESTINATION': ('昇降停止後の退出条件を確認中', 5),
    'READY_EXIT': ('退出準備が整いました', 5),
    'WAIT_REOPEN': ('退出前の開扉・待機条件を確認中', 5),
    'ARRIVAL_MAP_SWITCH': ('退出前の到着地図切替中', 8),
    'ARRIVAL_HOLD': ('到着地図確認済み：退出許可待ち', 5),
    'EXITING': ('退出中', 6),
    'WAIT_EXIT_STOP': ('車体全体の退出・停止を確認中', 7),
    'SWITCHING_MAP': ('退出停止後の地図切替中', 8),
    'FINISHED': ('処理終了（結果を確認）', None),
    'STOPPING': ('停止・Nav2取消を確認中', None),
    'STOP_LATCHED': ('安全停止を保持中', None),
    'CANCELED': ('処理を中止しました', None),
    'CANCEL_FAILED': ('Nav2の取消確認に失敗', None),
    'CANCEL_TIMEOUT': ('Nav2の取消確認がタイムアウト', None),
    'MAP_SWITCH_FAILED': ('地図切替に失敗して停止', None),
    'OPERATOR_HANDOFF': ('手動操作へ引き継ぎ済み', None),
}
MAP_STAGES = {
    'LOAD': '地図読込・配信内容の確認', 'INITIAL_POSE': '到着側の初期位置を設定',
    'SETTLE': '新しい自己位置・TFの安定確認', 'WAIT_LOCALIZATION': '新しい自己位置・TF・開扉の確認',
    'CLEAR_GLOBAL': '大域costmapを消去', 'CLEAR_LOCAL': '局所costmapを消去',
    'RESTORE': '通常Nav2設定への復帰確認', 'READY': '到着側の準備完了',
}
REASONS = {
    'LIFT_WAIT_TIMEOUT': '昇降の確認待ちが制限時間を超えました',
    'LIFT_MOVED_AFTER_STOP': '停止確認後に再移動を推定しました',
    'OPERATOR_STOP': '操作者による停止要求', 'SHUTDOWN': '制御の終了要求',
    'NO_VALID_CANDIDATE': '安全条件を満たす停車候補がありません',
    'WAIT_CLOSED_DOOR': '連続した閉扉確認を待っています',
    'WAIT_FRESH_STOPPED_BASELINE': '閉扉後の新しいIMU停止基準を待っています',
    'WAIT_FRESH_STOPPED_BASELINE_AFTER_BODY_STOP': '本体停止後の新しいIMU停止基準を待っています',
    'WAIT_ACCELERATION_AFTER_CLOSED': '閉扉後の昇降開始推定を待っています',
    'WAIT_ACCELERATION_AFTER_BODY_STOP': '本体停止後の昇降開始推定を待っています',
    'WAIT_EXPLICIT_FLOOR_CONFIRMATION': '目的階の明示確認を待っています',
    'BODY_NOT_INSIDE': '車体全体がかご内にあることを確認できません',
    'BODY_NOT_STOPPED': '車体停止を確認できません',
    'POSE_STALE_OR_BEFORE_INITIAL_POSE': '初期位置設定後の新しい自己位置を待っています',
    'SCAN_STALE_OR_BEFORE_INITIAL_POSE': '初期位置設定後の新しいLiDARを待っています',
    'TF_STALE_OR_BEFORE_INITIAL_POSE': '初期位置設定後の新しいTFを待っています',
    'TARGET_MAP_NOT_CONFIRMED': '切替先地図の一致を確認できません',
    'WAIT_TARGET_MAP_PUBLICATION': '切替先地図の配信を待っています',
    'TF_UNAVAILABLE': '座標変換TFを受信できません',
    'TF_AMCL_DISAGREE': 'TFと自己位置の整合を確認できません',
    'AMCL_UNCERTAIN': '自己位置のばらつきが大きい状態です',
}
DOORS = {'OPEN': '開', 'CLOSED': '閉', 'BLOCKED': '遮蔽・判定面の手前に反射', 'UNKNOWN': '不明'}
REGIONS = {'INSIDE': '車体全体がかご内', 'OUTSIDE': '車体全体がドア外',
           'STRADDLING': '車体がドアをまたいでいる', 'UNKNOWN': '位置未確認'}


def reason_text(code):
    return REASONS.get(str(code), str(code))


def format_state(state):
    phase = state.get('phase', '')
    title, step = PHASES.get(phase, ('未対応の処理段階（コードを確認）', None))
    cycle, safety = state.get('lift_cycle') or {}, state.get('safety') or {}
    if phase == 'WAIT_LIFT_START' and cycle.get('start_after_body_stop'):
        title = '本体停止確認済み：昇降開始待ち'
    failure = safety.get('reason') or (cycle.get('reason') if cycle.get('phase') == 'FAULT' else None)
    result = str(state.get('waypoint_cycle_result') or '')
    failed_result = result.startswith('NG_')
    completed = (phase == 'FINISHED' and not failure and not failed_result
                 and (cycle.get('phase') == 'COMPLETE' or result == 'GOAL_REACHED')
                 and state.get('normal_profile_ready') is True
                 and (not state.get('map_switch_enabled') or state.get('map_switched') is True))
    if completed:
        title, step = '乗降処理が完了しました', 9
    elif phase == 'FINISHED' and failed_result:
        title = '処理終了（乗降未完了）'
    reasons = []
    if failure:
        reasons.append('停止理由：' + reason_text(failure) + f' [{failure}]')
    if state.get('preboard_data_waiting'):
        reasons.extend(reason_text(v) for v in state.get('preboard_data_wait_reasons', []))
    if phase in ('WAIT_SKIP_CLOSE', 'WAIT_SKIP_OPEN'):
        reasons.append(reason_text((state.get('boarding') or {}).get('reason', 'NO_VALID_CANDIDATE')))
    if phase == 'WAIT_DESTINATION':
        if cycle.get('auto_exit_after_stop_open'):
            reasons.append('停止後の新しい開扉確認待ち：条件成立で自動退出')
        else:
            reasons.append('目的階の明示確認待ち：③から到着確認を送信')
    elif phase in ('WAIT_CLOSE', 'WAIT_LIFT_START'):
        reasons.append(reason_text(cycle.get('reason') or ('WAIT_CLOSED_DOOR' if phase == 'WAIT_CLOSE' else 'WAIT_ACCELERATION_AFTER_CLOSED')))
    if state.get('path_checking'):
        reasons.append('Nav2で進入・退出経路を確認しています')
    for key in ('arrival_wait_reasons', 'exit_map_wait_reasons'):
        reasons.extend(reason_text(v) for v in state.get(key, []))
    map_stage = state.get('map_switch_stage') or state.get('arrival_map_stage')
    details = [f'処理コード：{phase}',
               'ドア：' + DOORS.get(state.get('door'), '未受信')
               + ('（開扉確定）' if state.get('door_confirmed_open') else ''),
               '車体位置：' + REGIONS.get(safety.get('doorway_region'), '未確認'),
               'IMU：' + str(cycle.get('packet_state') or '未受信／未使用'),
               'Nav2ゴール：' + ('実行中・応答または取消待ち' if state.get('nav_unresolved') else '未解決ゴールなし'),
               '通常Nav2設定への復帰：' + ('確認済み' if state.get('normal_profile_ready') else '未確認')]
    if map_stage:
        details.append('地図切替の詳細：' + MAP_STAGES.get(map_stage, str(map_stage)) + f' [{map_stage}]')
    if state.get('exit_map_yaml_path'):
        details.append('切替先：' + str(state['exit_map_yaml_path']).rsplit('/', 1)[-1])
    if result:
        details.append('今回の結果：' + result)
    return dict(title=title, step=step, reason='\n'.join(dict.fromkeys(reasons)),
                details='\n'.join(details),
                level='error' if failure or failed_result or phase in ('STOP_LATCHED', 'STOPPING', 'CANCEL_FAILED', 'CANCEL_TIMEOUT', 'MAP_SWITCH_FAILED')
                else 'ok' if completed else 'waiting', phase=phase)


class ProgressMonitor:
    """Local receipt freshness and observed stages, reset for a new session."""
    def __init__(self, freshness=3.):
        self.freshness = freshness
        self.reset()

    def reset(self):
        self.state, self.received, self.status_received = None, None, None
        self.status = ''
        self.session, self.sequence = None, None
        self.history, self.seen = deque(maxlen=50), set()
        self.last_transition = None

    def observe_state(self, value, now=None):
        now = time.monotonic() if now is None else now
        if isinstance(value, str):
            try:
                value = json.loads(value)
            except (ValueError, TypeError):
                return False
        if not isinstance(value, dict) or not isinstance(value.get('phase'), str) or not value['phase']:
            return False
        for key in ('lift_cycle', 'safety', 'boarding'):
            if value.get(key) is not None and not isinstance(value[key], dict):
                return False
        for key in ('arrival_wait_reasons', 'exit_map_wait_reasons', 'preboard_data_wait_reasons'):
            if key in value and not isinstance(value[key], list):
                return False
        session = value.get('session_id') or value.get('run_manifest_path')
        sequence = value.get('state_sequence')
        if sequence is not None and (type(sequence) is not int or sequence < 0):
            return False
        if self.state is not None and session == self.session and sequence is not None and self.sequence is not None and sequence <= self.sequence:
            return False
        if self.state is not None and session != self.session:
            self.reset()
        self.state, self.received, self.session, self.sequence = value, now, session, sequence
        view = format_state(value)
        transition = (view['phase'], view['reason'])
        if transition != self.last_transition:
            self.history.append(dict(received=now, title=view['title'], phase=view['phase'], reason=view['reason']))
            self.last_transition = transition
        if view['step'] is not None:
            self.seen.add(view['step'])
        return True

    def observe_status(self, text, now=None):
        if not isinstance(text, str):
            return False
        self.status, self.status_received = text[:12000], time.monotonic() if now is None else now
        return True

    def fresh(self, now=None):
        now = time.monotonic() if now is None else now
        return self.received is not None and 0 <= now-self.received <= self.freshness

    def view(self, now=None):
        now = time.monotonic() if now is None else now
        if self.state is None:
            return dict(title='処理状態を受信していません', step=None, reason='制御ノードと選択環境・Domainを確認してください',
                        details='受信元：/elevator_entry_state と /elevator_status', phase='', level='idle', fresh=False,
                        status=self.status or '説明メッセージ未受信', age=None)
        view = format_state(self.state)
        view.update(fresh=self.fresh(now), age=max(0., now-self.received))
        view['status'] = self.status if self.status_received is not None and self.status_received >= self.received else str(self.state.get('status') or self.status or '説明メッセージ未受信')
        if not view['fresh']:
            view.update(title='状態更新が停止しています',
                        reason=f'最後の状態：{view["title"]} [{view["phase"]}]／{view["age"]:.1f}秒前\n最新の進行状況は未確認です', level='idle')
        return view
