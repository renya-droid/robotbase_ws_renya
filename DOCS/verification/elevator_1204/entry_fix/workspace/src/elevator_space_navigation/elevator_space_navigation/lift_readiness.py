"""Passive startup evidence. Recovery updates readiness, never releases a stop."""
from .lift_cycle import finite


class ImuReadiness:
    def __init__(self, boot_ros, timeout):
        self.boot_ros, self.timeout = boot_ros, timeout
        self.source = None
        self.sequence = self.sample_sequence = -1
        self.stamp = self.received = None
        self.state = None
        self.valid = False

    def observe(self, p, now, ros_now):
        try:
            source = (p['monitor_id'], p['generation'], p['frame_id'])
            seq, sample_seq = p['sequence'], p['sample_sequence']
            stamp, age = p['sample_stamp_ros'], p['sample_age_seconds']
            if (type(p.get('schema')) is not int or p['schema'] != 1
                    or not isinstance(source[0], str) or not source[0]
                    or not isinstance(source[2], str) or not source[2]
                    or type(source[1]) is not int or type(seq) is not int or type(sample_seq) is not int
                    or seq < 0 or sample_seq < 1
                    or not finite(stamp) or not finite(age) or not self.boot_ros < stamp <= ros_now+.1
                    or not 0 <= age <= self.timeout or ros_now-stamp > self.timeout):
                raise ValueError('invalid startup IMU')
            if source == self.source and (seq <= self.sequence or sample_seq <= self.sample_sequence):
                return
            if source == self.source and self.stamp is not None and stamp <= self.stamp:
                raise ValueError('reversed startup sample')
            self.source, self.sequence, self.sample_sequence = source, seq, sample_seq
            self.stamp, self.received, self.state = stamp, now, p['state']
            self.valid = p.get('calibrated') is True and p['state'] == 'STOPPED_ESTIMATED'
        except (KeyError, TypeError, ValueError):
            self.valid = False

    def ready(self, now, ros_now):
        return (self.valid and self.received is not None
                and 0 <= now-self.received <= self.timeout
                and -.1 <= ros_now-self.stamp <= self.timeout)
