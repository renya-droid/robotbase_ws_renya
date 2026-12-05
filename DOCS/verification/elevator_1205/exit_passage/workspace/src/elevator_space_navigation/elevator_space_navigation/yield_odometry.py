"""Align a map pose and a scan through bounded, fresh planar wheel odometry."""
from collections import deque
from dataclasses import dataclass
import math


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


@dataclass(frozen=True)
class OdomSample:
    stamp: float
    received: float
    frame: str
    child: str
    x: float
    y: float
    yaw: float
    speed: float
    rotation: float


class YieldOdometry:
    def __init__(self):
        self.samples = deque(maxlen=200)

    def observe(self, msg, received):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        values = (stamp, received, p.x, p.y, q.x, q.y, q.z, q.w, v.x, v.y, w.z)
        if (not all(math.isfinite(x) for x in values) or stamp <= 0
                or not msg.header.frame_id or not msg.child_frame_id
                or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) > 1e-3
                or abs(q.x) > .1 or abs(q.y) > .1):
            self.samples.clear()
            return
        if self.samples:
            last = self.samples[-1]
            if stamp <= last.stamp:
                return
            if (stamp-last.stamp > .2 or received-last.received > .2
                    or (last.frame, last.child) != (msg.header.frame_id, msg.child_frame_id)):
                self.samples.clear()
        self.samples.append(OdomSample(stamp, received, msg.header.frame_id, msg.child_frame_id,
            p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
            math.hypot(v.x, v.y), abs(w.z)))

    def at(self, stamp):
        before = next((p for p in reversed(self.samples) if p.stamp <= stamp), None)
        after = next((p for p in self.samples if p.stamp >= stamp), None)
        if before is None or after is None:
            nearest = before or after
            if nearest is None or abs(nearest.stamp-stamp) > .05:
                raise ValueError('YIELD_ODOM_TIME_NOT_COVERED')
            return nearest.x, nearest.y, nearest.yaw
        duration = after.stamp-before.stamp
        if duration > .2:
            raise ValueError('YIELD_ODOM_GAP')
        f = (stamp-before.stamp)/duration if duration else 0.
        return (before.x+(after.x-before.x)*f, before.y+(after.y-before.y)*f,
                angle(before.yaw+angle(after.yaw-before.yaw)*f))

    def project(self, map_pose, pose_stamp, scan_stamp, now, ros_now):
        if not self.samples:
            raise ValueError('YIELD_ODOM_POSE_MISSING')
        latest = self.samples[-1]
        if not (0 <= now-latest.received <= .2 and -.1 <= ros_now-latest.stamp <= .2):
            raise ValueError('YIELD_ODOM_POSE_STALE')
        if latest.speed > .15 or latest.rotation > .25:
            raise ValueError('YIELD_ODOM_MOTION_EXCESSIVE')
        if (pose_stamp is None or not all(math.isfinite(v) for v in (*map_pose, pose_stamp, scan_stamp))
                or not -.1 <= scan_stamp-pose_stamp <= 2.):
            raise ValueError('YIELD_MAP_POSE_TIME_INVALID')
        baseline, current = self.at(pose_stamp), self.at(scan_stamp)
        dx, dy = current[0]-baseline[0], current[1]-baseline[1]
        elapsed = abs(scan_stamp-pose_stamp)
        yaw_change = angle(current[2]-baseline[2])
        if math.hypot(dx, dy) > .15*elapsed+.05 or abs(yaw_change) > .25*elapsed+.03:
            raise ValueError('YIELD_ODOM_DISCONTINUITY')
        c, s = math.cos(map_pose[2]-baseline[2]), math.sin(map_pose[2]-baseline[2])
        return ((map_pose[0]+c*dx-s*dy, map_pose[1]+s*dx+c*dy, angle(map_pose[2]+yaw_change)),
                latest.child)
