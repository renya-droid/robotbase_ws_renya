from types import SimpleNamespace as NS

import pytest
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff


@pytest.mark.parametrize('blocked',[False,True])
def test_fixed_boarding_retains_footprint_gate_and_requested_heading(blocked):
    h=NS(use_door_based_elevator=True,entry_fixed_local_pose=[.2,1.,.7],operation_phase='WAIT_INITIAL_OPEN',
         door_axis_x=1.,door_axis_y=0.,elevator_local_x_min=-1.,elevator_local_x_max=1.,
         elevator_local_y_min=0.,elevator_local_y_max=2.,grid_step=.1,safe_distance=.3,
         static_wall_clearance=.2,exit_path_clearance=.3,footprint_sample_step=.08,map_wall_threshold=65.,
         robot_front_length=.3,robot_rear_length=.3,robot_left_width=.29,robot_right_width=.29,
         last_footprint_rejection={'reason':'test_obstacle'})
    h.elevator_local_to_world=lambda x,y:(10+x,20+y)
    h.goal_footprint_yaw=lambda:ElevatorEntryMapDiff.goal_footprint_yaw(h)
    h.is_inside_elevator=lambda *_:True;h.is_too_close_to_static_wall=lambda *_:False
    h.is_in_door_front_area=lambda *_:False;h.is_in_unknown_shadow=lambda *_:False
    h.distance_to_nearest_obstacle=lambda *_:1.
    checked=[]
    h.is_robot_footprint_safe=lambda *args:checked.append(args[:3]) or not blocked
    h.is_narrow_between_obstacles=lambda *_:False;h.is_exit_path_clear=lambda *_:True
    h.print_score_grid=h.publish_score_markers=lambda *_:None
    h.publish_entry_state=lambda:None;h.publish_status=lambda *_:None
    h.get_clock=lambda:NS(now=lambda:NS(nanoseconds=1000000000))
    h.get_logger=lambda:NS(info=lambda *_:None,warn=lambda *_:None)
    goal=ElevatorEntryMapDiff.find_best_goal(h,[(0.,0.)],[])
    assert checked==[(10.2,21.,.7)]
    assert (goal is None) is blocked
    if goal:assert goal[:2]==(10.2,21.)
