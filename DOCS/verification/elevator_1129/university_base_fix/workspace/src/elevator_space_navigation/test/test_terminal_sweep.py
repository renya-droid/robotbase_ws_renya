"""The goal must accommodate heading changes without testing distant visibility."""
import math
import numpy as np
from types import SimpleNamespace as NS
from elevator_space_navigation.terminal_sweep import padded_samples, terminal_turn_radius, terminal_turn_blocked
from elevator_space_navigation.sweep_core import SweepCore
from test_research_comparison import replay


def test_same_padding_and_all_turns_enclosed():
    m=NS(robot_front_length=.3,robot_rear_length=.3,robot_left_width=.29,robot_right_width=.29,safe_distance=.3)
    core=SweepCore(m)
    np.testing.assert_array_equal(core.local_samples,padded_samples(.3,.3,.29,.29))
    poses=np.array([[0,0,a] for a in np.linspace(-math.pi,math.pi,160)])
    assert np.linalg.norm(core.body_points(poses),axis=2).max()+.02 <= terminal_turn_radius(m)+1e-12


def test_empty_fixed_goal_allowed_but_turn_hits_back_wall(tmp_path):
    m=replay.model(tmp_path/'map')
    m.robot_x,m.robot_y=m.elevator_local_to_world(0,-1.8)
    m.robot_yaw=m.goal_footprint_yaw()
    m.latest_scan=NS()
    p=m.elevator_local_to_world(0,1.9)
    # Fixed physical body fits; padded turn envelope crosses the rear wall.
    assert not any(m.is_wall_on_static_map(*q) for q in m.sample_robot_footprint(*p,m.goal_footprint_yaw()))
    assert terminal_turn_blocked(m,*p)
    for mode in 'ABC':
        m.comparison_method=mode
        m.find_best_goal([],[])
        chosen=[c for c in m.cells if c['type']=='free']
        assert chosen and all(not c['terminal_turn_reasons'] for c in chosen)
        assert any('terminal_turn_static_wall' in c['reasons'] for c in m.cells)
        # No route/scan coverage queried by the static precheck.
        assert not hasattr(m,'get_observation')


def test_static_check_does_not_require_future_scan():
    calls=[]
    m=NS(robot_front_length=.3,robot_rear_length=.3,robot_left_width=.29,robot_right_width=.29,
         is_wall_like_on_static_map=lambda x,y,radius:calls.append((x,y,radius)) or False)
    assert not terminal_turn_blocked(m,3,4)
    assert calls==[(3,4,terminal_turn_radius(m))]


def test_vectorized_disk_matches_original_map_policy(tmp_path):
    m=replay.model(tmp_path/'map')
    for x in np.linspace(-1.3,1.3,23):
        for y in np.linspace(-.2,2.5,24):
            p=m.elevator_local_to_world(x,y)
            assert terminal_turn_blocked(m,*p)==m.is_wall_like_on_static_map(*p,radius=terminal_turn_radius(m))
    for p in [(m.origin_x-1,m.origin_y-1),(m.origin_x,m.origin_y)]:
        assert terminal_turn_blocked(m,*p)==m.is_wall_like_on_static_map(*p,radius=terminal_turn_radius(m))


def test_terminal_rejections_do_not_change_base_area_gate_or_shadow_attribution():
    from elevator_space_navigation.comparison import comparison_summary
    cells=[dict(type='danger',base_reasons=[],terminal_turn_reasons=['terminal_turn_static_wall'],
                unknown_reasons=['footprint_unknown_shadow'],exit_reasons=[],
                reasons=['terminal_turn_static_wall','footprint_unknown_shadow']) for _ in range(10)]
    s=comparison_summary(cells,'B')
    assert s['base_danger_rate_pct']==0
    assert 'BASE_AREA_LIMIT' not in s['gate_reasons']
    assert s['terminal_turn_rejected_count']==10
    assert s['shadow_candidate_exclusions']==0
    assert 'UNKNOWN_AREA_LIMIT' in s['shadow_gate_reasons']
    assert 'NO_VALID_CANDIDATE' in s['gate_reasons']
