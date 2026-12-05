from types import SimpleNamespace as NS
import threading
import pytest
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff

@pytest.mark.parametrize('profile,override,expected',[
 ('entry',False,[(.4,8.),(.4,8.)]),
 ('entry',True,[(.6,3.),(.4,8.)]),
 ('normal',True,[(.7,3.),(.7,5.)]),
])
def test_global_override_preserves_local_and_normal_profiles(profile,override,expected):
    requests=[]
    class Client:
        def service_is_ready(self):return True
        def call_async(self,r):
            requests.append(r)
            return NS(add_done_callback=lambda cb:None)
    node=NS(motion_lock=threading.RLock(),dynamic_costmap_profile=True,costmap_profile_state='other',costmap_profile_request=None,
            global_costmap_param_client=Client(),local_costmap_param_client=Client(),
            inflation_radius=.4,entry_cost_scaling_factor=8.,normal_inflation_radius=.7,
            normal_global_cost_scaling_factor=3.,normal_local_cost_scaling_factor=5.,
            entry_global_inflation_radius=.6 if override else 0.,entry_global_cost_scaling_factor=3. if override else 0.,
            make_costmap_request=lambda a,b:(a,b),costmap_profile_callback=lambda _:None,
            get_logger=lambda:NS(info=lambda _:None))
    assert ElevatorEntryMapDiff.request_costmap_profile(node,profile) is False
    assert requests==expected
