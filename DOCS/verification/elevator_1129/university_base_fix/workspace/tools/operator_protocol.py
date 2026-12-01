"""Build a human confirmation bound to one fresh, stopped arrival."""
import math


def confirmation(state, now_ros, floor=''):
    stamp = state.get('stamp_ros')
    if type(stamp) not in (int, float) or not math.isfinite(stamp) or not -.1 <= now_ros-stamp <= 1.5:
        raise ValueError('状態が古いため承認できません')
    cycle = state.get('lift_cycle') or {}
    safety = state.get('safety') or {}
    if (state.get('phase') != 'WAIT_DESTINATION' or cycle.get('phase') != 'WAIT_DESTINATION'
            or cycle.get('packet_state') != 'STOPPED_ESTIMATED' or state.get('shutdown_requested')
            or safety.get('stop_latched') or safety.get('cancel_in_progress')):
        raise ValueError('IMU停止後の退出承認待ちではありません')
    if (not cycle.get('operation_id') or not cycle.get('arrival_id')
            or type(cycle.get('leg_id')) is not int or cycle['leg_id'] < 1):
        raise ValueError('今回の乗車・到着IDがありません')
    return dict(operation_id=cycle['operation_id'], leg_id=cycle['leg_id'], arrival_id=cycle['arrival_id'],
                confirmed=True, stamp_ros=now_ros, floor=floor, source='human_operator')
