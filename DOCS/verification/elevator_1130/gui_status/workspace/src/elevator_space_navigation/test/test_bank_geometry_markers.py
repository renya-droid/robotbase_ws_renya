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
