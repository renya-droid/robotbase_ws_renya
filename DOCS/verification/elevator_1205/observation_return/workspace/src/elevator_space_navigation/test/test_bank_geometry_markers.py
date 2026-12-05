from builtin_interfaces.msg import Time

from elevator_space_navigation.elevator_bank_ros import bank_geometry_markers


def test_all_five_cabins_have_distinct_map_markers():
    elevators = {}
    for index in range(1, 6):
        x = float(index * 3)
        elevators[index] = {
            'approach': [x, 0.0, 0.0],
            'parameters': {
                'door_left_x': x - 0.5, 'door_left_y': 1.0,
                'door_right_x': x + 0.5, 'door_right_y': 1.0,
                'use_elevator_polygon': True,
                'elevator_polygon_x': [x - 0.7, x + 0.7, x + 0.7, x - 0.7],
                'elevator_polygon_y': [1.0, 1.0, 2.5, 2.5],
            },
        }

    markers = bank_geometry_markers(elevators, 3, Time())

    assert len(markers) == 35
    assert len({(marker.ns, marker.id) for marker in markers}) == 35
    assert all(marker.header.frame_id == 'map' for marker in markers)
    assert {marker.text for marker in markers if marker.ns == 'elevator_bank_label'} == {
        'EV1', 'EV2', 'EV3', 'EV4', 'EV5'}
    assert next(marker for marker in markers if marker.ns == 'elevator_bank_cabin'
                and marker.id == 3).color.g == 1.0
    assert {marker.id for marker in markers if marker.ns == 'elevator_bank_detect_aperture'} == set(range(1, 6))
    aperture = next(marker for marker in markers if marker.ns == 'elevator_bank_detect_aperture' and marker.id == 1)
    assert round(aperture.points[0].x, 3) == 2.62
    assert round(aperture.points[1].x, 3) == 3.38


def test_cabin_front_override_is_drawn_in_its_own_rotated_door_frame():
    params = dict(door_left_x=4., door_left_y=2., door_right_x=4., door_right_y=3.,
                  elevator_inside_sign=1., use_elevator_polygon=True,
                  elevator_polygon_x=[4.,4.,2.,2.], elevator_polygon_y=[2.,3.,3.,2.],
                  door_front_local_x_min=-.3, door_front_local_x_max=.4,
                  door_front_local_y_min=.1, door_front_local_y_max=.8)
    elevators = {1: dict(parameters=params, approach=[5.,2.5,0.])}
    markers = bank_geometry_markers(elevators, 1, Time())
    rectangle = next(m for m in markers if m.ns == 'elevator_bank_stop_forbidden')
    assert [(round(p.x, 3), round(p.y, 3)) for p in rectangle.points] == [
        (3.9,2.2),(3.9,2.9),(3.2,2.9),(3.2,2.2),(3.9,2.2)]
    params['use_door_front_forbidden'] = False
    assert not any(m.ns == 'elevator_bank_stop_forbidden'
                   for m in bank_geometry_markers(elevators, 1, Time()))
