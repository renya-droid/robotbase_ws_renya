"""Counterfactual exit submission from recorded inputs, without ROS/DDS.

The real callbacks stop at the Nav2 submission boundary. No synthetic exit is
presented as recorded motion. Static map/scan checks describe one candidate
reverse path and cannot reproduce a planner or newly exposed surroundings.
"""
from collections import Counter
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import threading
from types import MethodType, SimpleNamespace as NS
from unittest.mock import patch

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from elevator_space_navigation.input_health import InputHealth
from elevator_space_navigation.lift_cycle import LiftCycle
from elevator_space_navigation.lift_cycle_ros import LiftCycleLink
from elevator_space_navigation.lift_readiness import ImuReadiness
from elevator_space_navigation.motion_watchdog import MotionWatchdog
from elevator_space_navigation.arrival_geometry import load_geometry, transfer_pose
from elevator_space_navigation.map_identity import file_identity, grid_identity

HERE = Path(__file__).resolve().parent
SOURCE = Path('/home/koko-chan-nuc/kuwa_ws2')
PROFILE = SOURCE/'config/profiles/nakanoshima'
JST = timezone(timedelta(hours=9))


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Owner(LiftCycleLink, MotionWatchdog):
    pass


def make_owner(params, clock, events, goals):
    n = Owner()
    for k, v in params.items():
        setattr(n, k, v)
    n.motion_lock = threading.RLock()
    n.lift_body_lock = threading.RLock()
    n.lift_times = lambda: tuple(clock)
    n.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(clock[1]*1e9)))
    n.get_logger = lambda: NS(info=lambda _: None, warn=lambda _: None)
    n.publish_status = n.publish_experiment_result = lambda _: None
    n.safety_event = lambda event, **kw: events.append(dict(t=clock[0], event=event))
    n.input_trackers = {k: InputHealth(params[k+'_timeout_sec'], params[k+'_stamp_timeout_sec'])
                        for k in ('scan', 'pose')}
    n.input_health = lambda: {k: t.snapshot(*clock) for k, t in n.input_trackers.items()}
    n.inputs_valid = lambda: all(v['valid'] for v in n.input_health().values())
    n.robot_x = n.robot_y = n.robot_yaw = None
    n.elevator_polygon = list(zip(n.elevator_polygon_x, n.elevator_polygon_y))
    n.door_raw_state, n.door_source_valid = 'UNKNOWN', False
    n.door_confirmed_open = n.door_confirmed_closed = False
    n.door_state_summary = dict(observed=0, open=0, closed=0, blocked=0)
    n.door_state_stale_sec, n.last_door_state_time = 1., None
    n.observe_boarding_skip_door = lambda: None
    for method in ('configure_door_based_frame', 'world_to_elevator_local',
                   'elevator_local_to_world', 'robot_footprint_corners',
                   'door_state_callback', 'get_door_state', 'wait_for_door_reopen_and_exit',
                   'prepare_navigation_after_elevator_move', 'force_exit_elevator'):
        setattr(n, method, MethodType(getattr(ElevatorEntryMapDiff, method), n))
    n.configure_door_based_frame()
    n.lift_cycle = LiftCycle(wait_timeout=params['lift_wait_timeout_sec'],
                            exit_door_after_stop=params['lift_exit_door_after_imu_stop'],
                            auto_exit_after_stop_open=params['lift_auto_exit_after_stop_open'],
                            allow_closed_continuation=params.get('lift_allow_closed_continuation', False))
    n.lift_imu_readiness = ImuReadiness(0., 1.5)
    n.lift_body_stop_hold_sec = .5
    n.lift_body_quiet_at = n.lift_body_received = n.lift_body_stamp = None
    n.lift_board_wait_at = n.lift_exit_wait_at = None
    n.lift_foreign_active_ids = set()
    n.stop_active = n.shutdown_requested = n.operation_finished = n.path_checking = False
    n.operation_phase = 'WAIT_START'
    n.navigation_unresolved = lambda: False
    n.arrival_map_stage, n.arrival_map_ready = None, False
    n.exit_map_switched = False
    n.lift_startup_snapshot = lambda: dict(ready=False)
    n.preboard_wait_tick = lambda: False
    n.door_reopen_confirmed_at = n.door_reopen_wait_start_time = None
    n.exit_localization_reset_at = n.exit_costmap_clear_requested_at = None
    n.exit_door_hold_sent, n.exit_path_retry_due = False, None
    # Default values declared by the production Node (not overridden by current).
    n.door_reopen_settle_sec, n.use_exit_path_precheck = 3., False
    n.set_inflation_radius = lambda: None  # service/action boundary, no ROS I/O
    def capture(x, y, mode):
        goals.append(dict(t=clock[0], jst=datetime.fromtimestamp(clock[1], JST).isoformat(timespec='milliseconds'),
                          x=x, y=y, yaw=n.manual_goal_yaw, mode=mode,
                          pose=[n.robot_x, n.robot_y, n.robot_yaw],
                          inputs=n.input_health(), door=n.get_door_state(),
                          body_stopped=n.lift_body_stopped(*clock)))
        return True
    n.send_nav_goal = capture
    def stop(reason):
        if n.stop_active:
            return
        n.stop_active = True
        n.operation_phase = 'STOP_LATCHED'
        n.lift_cycle.fail(reason)
        events.append(dict(t=clock[0], event='stop', reason=reason))
    n.request_motion_stop = stop
    return n


def run_callbacks(path, params, until=140., timer_phase=0.):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    start = reader.get_metadata().starting_time.nanoseconds/1e9
    names = ('/scan3', '/hokuyo_scan', '/amcl_pose', '/odom', '/elevator_door_state',
             '/elevator_imu_monitor/state', '/elevator_safety_events', '/elevator_manual_command',
             '/global_costmap/costmap', '/local_costmap/costmap', '/map', '/tf', '/tf_static')
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in names}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    clock, events, goals, history = [0., start], [], [], []
    n = make_owner(params, clock, events, goals)
    armed = False
    next_safety, next_main = 0., 0.
    latest, snapshots, recorded_entry = {}, {}, None
    transforms = {}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        received = stamp/1e9-start
        if received > until:
            break
        while armed and not goals and min(next_safety, next_main) < received:
            t = min(next_safety, next_main)
            clock[:] = [t, start+t]
            with patch('time.monotonic', return_value=t):
                if next_safety <= next_main:
                    next_safety += .1
                    n.lift_tick()
                else:
                    next_main += params['main_loop_period_sec']
                    if n.operation_phase == 'WAIT_REOPEN':
                        n.wait_for_door_reopen_and_exit()
            state = dict(phase=n.operation_phase, lift_phase=n.lift_cycle.phase, reason=n.lift_cycle.reason)
            if not history or any(history[-1][k] != v for k, v in state.items()):
                history.append(dict(t=t, jst=datetime.fromtimestamp(start+t, JST).isoformat(timespec='milliseconds'), **state))
            if goals:
                snapshots = dict(latest)
                snapshots['transforms'] = dict(transforms)
        clock[:] = [received, start+received]
        msg = deserialize_message(raw, types[topic])
        latest[topic] = (received, msg)
        if topic in ('/tf', '/tf_static'):
            for tr in msg.transforms:
                transforms[(tr.header.frame_id, tr.child_frame_id)] = tr
        with patch('time.monotonic', return_value=received):
            if topic == '/scan3':
                n.input_trackers['scan'].receive(msg, received)
            elif topic == '/amcl_pose':
                n.input_trackers['pose'].receive(msg, received)
                p=msg.pose.pose
                n.robot_x, n.robot_y, n.robot_yaw = p.position.x, p.position.y, yaw(p.orientation)
            elif topic == '/odom':
                n.lift_odom_callback(msg)
            elif topic == '/elevator_door_state':
                n.door_state_callback(msg)
            elif topic == '/elevator_imu_monitor/state':
                n.lift_imu_callback(msg)
            elif topic == '/elevator_safety_events':
                e=json.loads(msg.data)
                if e['event']=='nav_terminal_result' and e.get('result_status')==4:
                    recorded_entry = dict(t=received, pose=[n.robot_x,n.robot_y,n.robot_yaw])
                    n.operation_phase = 'WAIT_BOARD_STOP'
                    armed = True
                    next_safety = math.ceil((received-timer_phase% .1)*10)/10+timer_phase% .1
                    next_main = math.ceil((received-timer_phase)*2)/2+timer_phase
            elif topic == '/elevator_manual_command' and msg.data=='stop':
                n.request_motion_stop('RECORDED_OPERATOR_STOP')
    assert len(goals)<=1 and all(g['mode']=='force_exit' for g in goals)
    return dict(bag=str(path), recorded_entry=recorded_entry, history=history, events=events,
                captured_exit=goals[0] if goals else None, final_lift=n.lift_cycle.snapshot(),
                timer_phase_assumption=f'0.1s watchdog and 0.5s main timer; assumed main phase {timer_phase}s relative to bag zero. Exact restarted timer phase is unknown',
                boundary='Stops counterfactual control progression at Nav2 submission; profile service/action responses and robot motion are not replayed.'), snapshots


class Grid:
    def __init__(self, path=None, msg=None):
        if msg is not None:
            self.res = msg.info.resolution
            self.ox, self.oy = msg.info.origin.position.x, msg.info.origin.position.y
            self.angle = yaw(msg.info.origin.orientation)
            self.cells = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height,msg.info.width)
            self.frame = msg.header.frame_id
        else:
            p=Path(path);cfg=yaml.safe_load(p.read_text())
            image=Path(cfg['image']);image=image if image.is_absolute() else p.parent/image
            pixels=cv2.imread(str(image),cv2.IMREAD_GRAYSCALE)
            prob=(255.-pixels)/255.
            cells=np.full(pixels.shape,-1,dtype=np.int16)
            cells[prob<cfg['free_thresh']]=0;cells[prob>cfg['occupied_thresh']]=100
            self.cells=np.flipud(cells)
            self.res=cfg['resolution'];self.ox,self.oy,self.angle=cfg['origin'];self.frame='map'

    def sample(self, points):
        q=np.asarray(points)-[self.ox,self.oy]
        c,s=math.cos(self.angle),math.sin(self.angle)
        u=np.floor((q[:,0]*c+q[:,1]*s)/self.res).astype(int)
        v=np.floor((-q[:,0]*s+q[:,1]*c)/self.res).astype(int)
        ok=(u>=0)&(v>=0)&(u<self.cells.shape[1])&(v<self.cells.shape[0])
        out=np.full(len(q),-2,dtype=int);out[ok]=self.cells[v[ok],u[ok]]
        return out


def trajectory(start, end, heading):
    count=math.ceil(math.dist(start[:2],end[:2])/.025)+1
    return np.c_[np.linspace(start[0],end[0],count),np.linspace(start[1],end[1],count),np.linspace(start[2],heading,count)]


def footprint_samples(poses, cfg):
    # Include boundary and interior at 2cm spacing; map resolution is 5cm.
    x=np.linspace(-cfg['robot_rear_length'],cfg['robot_front_length'],31)
    y=np.linspace(-cfg['robot_right_width'],cfg['robot_left_width'],35)
    xx,yy=np.meshgrid(x,y);local=np.c_[xx.ravel(),yy.ravel()]
    result=[]
    for px,py,angle in poses:
        c,s=math.cos(angle),math.sin(angle)
        result.append(local@np.array([[c,s],[-s,c]])+[px,py])
    return np.concatenate(result)


def counts(grid, points):
    values=grid.sample(points)
    return dict(samples=len(values), occupied=int(sum(values==100)),
                unknown=int(sum(values==-1)), outside=int(sum(values==-2)),
                maximum=int(max(values)), free=int(sum(values==0)))


def transform_between(transforms, source, target):
    """Return a 2D transform from target coordinates into source coordinates."""
    edges={}
    for (parent,child), tr in transforms.items():
        angle=yaw(tr.transform.rotation);c,s=math.cos(angle),math.sin(angle)
        matrix=np.array([[c,-s,tr.transform.translation.x],
                         [s,c,tr.transform.translation.y],[0,0,1.]])
        edges.setdefault(parent,[]).append((child,matrix))
        edges.setdefault(child,[]).append((parent,np.linalg.inv(matrix)))
    pending=[(source,np.eye(3))];seen=set()
    while pending:
        frame, matrix=pending.pop(0)
        if frame==target:return matrix
        if frame in seen:continue
        seen.add(frame)
        pending.extend((child,matrix@step) for child,step in edges.get(frame,[]) if child not in seen)
    return None


def apply_transform(matrix, points):
    return (np.c_[points,np.ones(len(points))]@matrix.T)[:,:2]


def observed_scan(snapshot, transforms, robot_pose, poses, cfg):
    received, scan=snapshot
    matrix=transform_between(transforms, cfg['motion_base_frame'], scan.header.frame_id)
    if matrix is None:return dict(received_t=received,frame=scan.header.frame_id,extrinsic_missing=True),np.empty((0,2))
    ranges=np.asarray(scan.ranges)
    valid=np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<=scan.range_max)
    angles=scan.angle_min+np.arange(len(ranges))*scan.angle_increment
    xy=np.c_[ranges[valid]*np.cos(angles[valid]),ranges[valid]*np.sin(angles[valid])]
    xy=apply_transform(matrix,xy)
    x,y,a=robot_pose;c,s=math.cos(a),math.sin(a)
    xy=xy@np.array([[c,s],[-s,c]])+[x,y]
    intersects=np.zeros(len(xy),dtype=bool)
    for x,y,a in poses:
        c,s=math.cos(a),math.sin(a);q=(xy-[x,y])@np.array([[c,-s],[s,c]])
        intersects|=(q[:,0]>=-cfg['robot_rear_length'])&(q[:,0]<=cfg['robot_front_length'])&(
            q[:,1]>=-cfg['robot_right_width'])&(q[:,1]<=cfg['robot_left_width'])
    return dict(received_t=received,frame=scan.header.frame_id,valid_returns=len(xy),
                extrinsic_xy=matrix[:2,2].tolist(),returns_in_nominal_swept_body=int(sum(intersects)),
                intersecting_points=xy[intersects].tolist(),
                interpretation='One fixed-view raw scan snapshot. Returns may be walls or obstacles; unobserved/newly exposed space and motion are not simulated.'),xy


def main():
    cfg=yaml.safe_load((PROFILE/'entry.local.yaml').read_text())['elevator_entry_map_diff']['ros__parameters']
    summaries=json.loads((HERE.parent/'day_review/summary.json').read_text())
    path=Path(next(b['path'] for b in summaries if '\\' in b['path']))
    replay,snapshots=run_callbacks(path,cfg)
    assert replay['captured_exit'] is not None
    goal=replay['captured_exit'];start=goal['pose'];end=[goal['x'],goal['y'],goal['yaw']]
    poses=trajectory(start,end,goal['yaw']);points=footprint_samples(poses,cfg)
    source=Grid(path=cfg['map_yaml_path']);target=Grid(path=cfg['exit_map_yaml_path'])
    geometry=load_geometry(PROFILE/cfg['exit_map_geometry_file'])
    target_poses=np.asarray([transfer_pose(cfg,geometry,p) for p in poses])
    target_points=footprint_samples(target_poses,cfg)
    endpoint=transfer_pose(cfg,geometry,end)
    source_data=source.sample(points);target_data=target.sample(target_points)
    result=dict(replay=replay, exit_goal_departure=end, predicted_exit_stop_target=endpoint,
                candidate_reverse_path_length_m=math.dist(start[:2],end[:2]),
                doorway_width_m=math.hypot(cfg['door_left_x']-cfg['door_right_x'],cfg['door_left_y']-cfg['door_right_y']),
                source_static_sweep=counts(source,points), target_static_sweep=counts(target,target_points),
                aligned_corridor_map_agreement=float(np.mean(source_data==target_data)),
                source_goal=counts(source,footprint_samples(np.asarray([end]),cfg)),
                target_goal=counts(target,footprint_samples(np.asarray([endpoint]),cfg)),
                source_map_recording_matches_current=grid_identity(snapshots['/map'][1])==file_identity(cfg['map_yaml_path']))
    # The recorded global costmap is in map; do not mix an odom-frame grid.
    for topic in ('/global_costmap/costmap','/local_costmap/costmap'):
        t,msg=snapshots[topic];grid=Grid(msg=msg)
        info=dict(received_t=t,frame=grid.frame,age_sec=goal['t']-t)
        frame_to_map=transform_between(snapshots['transforms'],'map',grid.frame)
        if frame_to_map is not None:
            mapped=apply_transform(np.linalg.inv(frame_to_map),points)
            mapped_goal=apply_transform(np.linalg.inv(frame_to_map),footprint_samples(np.asarray([end]),cfg))
            info['candidate_sweep']=counts(grid,mapped)
            info['goal_footprint']=counts(grid,mapped_goal)
            info['centerline']=counts(grid,apply_transform(np.linalg.inv(frame_to_map),poses[:,:2]))
        result[topic]=info
    scans={}
    for topic in ('/scan3','/hokuyo_scan'):
        result[topic],scans[topic]=observed_scan(snapshots[topic],snapshots['transforms'],start,poses,cfg)
        result[topic]['age_sec']=goal['t']-snapshots[topic][0]
    # The original motion did not happen: mark the target stop explicitly as hypothetical.
    result['map_switch_limit']='The ATC6 stop pose is the transform of the proposed goal, assuming it is reached. No new target-map AMCL/TF, map-service response or physical exit is recorded.'
    route=yaml.safe_load(Path('/home/koko-chan-nuc/robotbase_ws_renya/maps_waypoints/waypoints/atc6.yaml').read_text())['waypoints'][0]
    result['arrival_waypoint_1']={k:route[k] for k in ('x','y')}
    result['distance_target_stop_to_waypoint1_m']=math.hypot(endpoint[0]-route['x'],endpoint[1]-route['y'])
    # Check whether the new timer period's unknown phase changes the conclusion.
    result['timer_phase_sensitivity']=[dict(main_phase=0.,exit_jst=goal['jst'],exit_t=goal['t'])]
    for phase in (.125,.25,.375):
        variant,_=run_callbacks(path,cfg,timer_phase=phase)
        assert variant['captured_exit'] is not None
        g=variant['captured_exit']
        result['timer_phase_sensitivity'].append(dict(main_phase=phase,exit_jst=g['jst'],exit_t=g['t']))
    other,_=run_callbacks(Path('/home/koko-chan-nuc/rosbag2_data/1129ele_2'),cfg,until=180.)
    assert other['captured_exit'] is None and other['final_lift']['reason']=='LIFT_MOVED_AFTER_STOP'
    result['earlier_1347_trial_same_university_policy']=other
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.family']='Noto Sans CJK JP'
    fig,axes=plt.subplots(1,2,figsize=(12,5),constrained_layout=True)
    for ax,grid,path_points,title in zip(axes,(source,target),(poses,target_poses),
                                         ('退出時に使うATC4地図','退出・停止後に切り替えるATC6地図')):
        x0,y0=path_points[:,0].min()-1,path_points[:,1].min()-1.2
        x1,y1=path_points[:,0].max()+1,path_points[:,1].max()+1.2
        xs=np.arange(x0,x1,.025);ys=np.arange(y0,y1,.025);xx,yy=np.meshgrid(xs,ys)
        cells=grid.sample(np.c_[xx.ravel(),yy.ravel()]).reshape(xx.shape)
        ax.imshow(cells,origin='lower',extent=[x0,x1,y0,y1],cmap='gray_r',vmin=-1,vmax=100)
        ax.plot(path_points[:,0],path_points[:,1],color='#1565c0',label='後退経路候補')
        ax.scatter(path_points[0,0],path_points[0,1],c='#ec8700',label='記録されたかご内位置')
        ax.scatter(path_points[-1,0],path_points[-1,1],c='#00884a',label='退出目標／変換先')
        for index in (0,len(path_points)//2,len(path_points)-1):
            x,y,a=path_points[index];c,s=math.cos(a),math.sin(a)
            rect=np.array([[.3,.34],[.3,-.34],[-.3,-.34],[-.3,.34],[.3,.34]])@np.array([[c,s],[-s,c]])+[x,y]
            ax.plot(rect[:,0],rect[:,1],c='#1565c0',alpha=.6)
        if grid is source:
            for name,xy in scans.items():
                ax.scatter(xy[:,0],xy[:,1],s=2,alpha=.45,label=name)
        ax.set(xlim=(x0,x1),ylim=(y0,y1),xlabel='map X [m]',ylabel='map Y [m]',title=title)
        ax.set_aspect('equal');ax.legend(fontsize=8,loc='lower right')
    fig.suptitle('14:05開始bagに基づく退出候補：実際の退出走行は記録されていない')
    fig.savefig(HERE/'bag_exit_geometry.png',dpi=160)
    np.savez_compressed(HERE/'audit_geometry.npz',source_poses=poses,target_poses=target_poses)
    (HERE/'bag_feasibility.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
