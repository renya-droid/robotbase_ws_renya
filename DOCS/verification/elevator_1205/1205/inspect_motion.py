"""Extract recorded velocity and lock intervals without playback."""
from collections import defaultdict
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
JST = timezone(timedelta(hours=9))


def clock(ns):
    return datetime.fromtimestamp(ns/1e9,JST).isoformat(timespec='milliseconds')


def main():
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri='/home/koko-chan-nuc/rosbag2_data/1205',storage_id='mcap'),
                rosbag2_py.ConverterOptions('',''))
    names=['/cmd_vel','/cmd_vel_teleop','/cmd_vel_stop','/cmd_vel_direct','/cmd_vel_nav',
           '/elevator_safety_stop','/stop','/odom/filtered']
    types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in names}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    rows=defaultdict(list)
    while reader.has_next():
        topic,raw,ns=reader.read_next()
        msg=deserialize_message(raw,types[topic])
        if hasattr(msg,'data'):
            value=bool(msg.data)
        else:
            tw=msg.twist.twist if topic=='/odom/filtered' else msg
            value=[tw.linear.x,tw.linear.y,tw.angular.z]
        rows[topic].append((ns,value))
    result={}
    for topic, values in rows.items():
        intervals=[]
        for ns,v in values:
            state=v if type(v)==bool else any(abs(a)>1e-4 for a in v)
            if not intervals or state!=intervals[-1]['active']:
                intervals.append(dict(start=clock(ns),end=clock(ns),active=state,count=0))
            intervals[-1]['end']=clock(ns)
            intervals[-1]['count']+=1
        result[topic]=dict(count=len(values),intervals=intervals)
        if topic=='/cmd_vel_teleop':
            # Check that recorded output continued to match manual commands while
            # the elevator lock remained asserted; allow 30 ms publication skew.
            out=rows['/cmd_vel']
            stop=1796451688.406e9
            manual=[(ns,v) for ns,v in values if ns>stop and any(abs(a)>1e-4 for a in v)]
            matches=sum(any(0<=ons-ns<=30e6 and all(abs(a-b)<1e-5 for a,b in zip(v,ov))
                            for ons,ov in out) for ns,v in manual)
            result[topic].update(nonzero_after_stop=len(manual),output_matches_within_30ms=matches)
        print(topic,json.dumps(result[topic],ensure_ascii=False))
    (ROOT/'motion.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':
    main()
