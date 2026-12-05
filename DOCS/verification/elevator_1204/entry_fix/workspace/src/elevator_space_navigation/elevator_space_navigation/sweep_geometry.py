"""Geometry-only adapter to the existing Entry methods; never constructs Entry."""
DEFAULTS = {'door_left_x': 44.298343658447266,
 'door_left_y': 7.2010178565979,
 'door_right_x': 45.20166778564453,
 'door_right_y': 7.103000164031982,
 'elevator_inside_sign': 1.0,
 'use_door_based_elevator': True,
 'use_elevator_polygon': True,
 'elevator_polygon_x': [43.98731231689453,
                        44.15085983276367,
                        45.940914154052734,
                        45.79412078857422],
 'elevator_polygon_y': [7.327237129211426,
                        8.86912727355957,
                        8.470598220825195,
                        7.162367820739746],
 'grid_step': 0.1,
 'safe_distance': 0.3,
 'robot_front_length': 0.3,
 'robot_rear_length': 0.3,
 'robot_left_width': 0.34,
 'robot_right_width': 0.34,
 'footprint_sample_step': 0.08,
 'static_wall_clearance': 0.2,
 'use_unknown_shadow': True,
 'unknown_start_margin': 0.05,
 'unknown_shadow_depth': 0.6,
 'unknown_shadow_width': 0.12,
 'map_wall_threshold': 100,
 'elevator_local_x_min': -1.05,
 'elevator_local_x_max': 1.05,
 'elevator_local_y_min': 0.0,
 'elevator_local_y_max': 1.55,
 'use_door_front_forbidden': True,
 'door_front_local_x_min': -0.55,
 'door_front_local_x_max': 0.55,
 'door_front_local_y_min': 0.0,
 'door_front_local_y_max': 0.6,
 'use_exit_path_check': True,
 'exit_path_clearance': 0.25,
 'exit_path_sample_step': 0.05,
 'map_yaml_path': '/home/koko-chan-nuc/robotbase_ws/maps_waypoints/maps/1013ele.yaml.yaml',
 'scan_topic': '/scan',
 'pose_topic': '/amcl_pose',
 'use_odom_pose': True}

METHODS = """load_map configure_door_based_frame world_to_elevator_local elevator_local_to_world world_to_map_pixel is_wall_on_static_map is_wall_like_on_static_map is_point_in_polygon is_inside_elevator get_dynamic_obstacles is_near_wall_on_static_map normalize_angle goal_footprint_yaw robot_footprint_corners""".split()

def make_geometry(parameters, logger):
    # Imported lazily: merely borrow pure functions. No Entry/Node constructor.
    from .elevator_entry_map_diff import ElevatorEntryMapDiff
    class Geometry:
        pass
    for name in METHODS:
        setattr(Geometry, name, ElevatorEntryMapDiff.__dict__[name])
    model = Geometry()
    for key, value in {**DEFAULTS, **parameters}.items():
        setattr(model, key, value)
    model.elevator_polygon = list(zip(model.elevator_polygon_x, model.elevator_polygon_y))
    model.elevator_geometry_valid = True
    model.get_logger = lambda: logger
    model.configure_door_based_frame()
    if not model.elevator_geometry_valid:
        raise ValueError('invalid cabin geometry')
    model.load_map()
    return model
