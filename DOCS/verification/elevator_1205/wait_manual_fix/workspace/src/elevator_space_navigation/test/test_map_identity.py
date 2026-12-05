import math

import pytest
from nav_msgs.msg import OccupancyGrid
from elevator_space_navigation.map_identity import file_identity,grid_identity
from elevator_space_navigation.elevator_entry_map_diff import ElevatorEntryMapDiff
from types import SimpleNamespace as NS


def test_trinary_image_orientation_origin_and_cells(tmp_path):
    (tmp_path/'map.pgm').write_bytes(b'P5\n2 2\n255\n'+bytes([255,0,205,255]))
    path=tmp_path/'map.yaml'
    path.write_text('image: map.pgm\nresolution: 0.05\norigin: [1.0, 2.0, 0.25]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    msg=OccupancyGrid();msg.header.frame_id='map';msg.info.width=msg.info.height=2
    msg.info.resolution=.05;msg.info.origin.position.x=1.;msg.info.origin.position.y=2.
    msg.info.origin.orientation.w=math.cos(.25/2);msg.info.origin.orientation.z=math.sin(.25/2)
    msg.data=[-1,0,0,100]
    assert file_identity(path)==grid_identity(msg)
    msg.header.stamp.sec=100
    assert file_identity(path)==grid_identity(msg)  # stamps do not identify the map
    msg.data[0]=0
    assert file_identity(path)!=grid_identity(msg)
    msg.data=[-1,0,0,100];msg.info.origin.position.x+=1
    assert file_identity(path)!=grid_identity(msg)
    msg.header.frame_id='odom'
    with pytest.raises(ValueError,match='FRAME'):grid_identity(msg)


def test_unsupported_map_mode_fails_closed(tmp_path):
    path=tmp_path/'map.yaml';path.write_text('mode: scale\n')
    with pytest.raises(ValueError,match='TRINARY'):file_identity(path)


def test_rotated_map_pixel_conversion_and_outside_boundary():
    h=NS(origin_x=10.,origin_y=20.,origin_yaw=math.pi/2,resolution=1.,height=10)
    assert ElevatorEntryMapDiff.world_to_map_pixel(h,8.5,22.5)==(2,8)
    h.origin_yaw=0.
    assert ElevatorEntryMapDiff.world_to_map_pixel(h,9.9,20.1)[0]==-1


@pytest.mark.parametrize('change',[{'resolution':0},{'origin':[0,0,float('nan')]},
                                   {'occupied_thresh':.1},{'negate':2}])
def test_invalid_map_metadata_is_rejected(tmp_path,change):
    import yaml
    cfg=dict(image='map.pgm',resolution=.05,origin=[0,0,0],free_thresh=.196,occupied_thresh=.65,negate=0)
    cfg.update(change);p=tmp_path/'map.yaml';p.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError,match='METADATA'):file_identity(p)
