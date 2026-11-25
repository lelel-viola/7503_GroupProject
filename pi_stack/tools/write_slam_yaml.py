import io
import os

YAML = """/**:
  ros__parameters:
    # solver
    solver_plugin: solver_plugins::CeresSolver
    ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
    ceres_preconditioner: SCHUR_JACOBI
    ceres_trust_strategy: LEVENBERG_MARQUARDT
    ceres_dogleg_type: TRADITIONAL_DOGLEG
    ceres_loss_function: None

    # frames and topic
    odom_frame: odom
    map_frame: map
    base_frame: base_link
    scan_topic: /scan_fixed
    mode: mapping

    # scan matcher, tuned for this venue: the room is cluttered and the scan
    # is sparse, so a wide correlation window lets the matcher jump onto the
    # wrong chair and that is what doubles the walls on the saved map
    use_scan_matching: true
    use_scan_barycenter: true
    minimum_travel_distance: 0.20
    minimum_travel_heading: 0.20
    scan_buffer_size: 20
    scan_buffer_maximum_scan_distance: 10.0
    link_match_minimum_response_fine: 0.1
    link_scan_maximum_distance: 1.5

    # no loop closing: the venue is one room, a false closure folds the map
    do_loop_closing: false
    loop_search_maximum_distance: 3.0
    loop_match_minimum_chain_size: 10
    loop_match_maximum_variance_coarse: 3.0
    loop_match_minimum_response_coarse: 0.35
    loop_match_minimum_response_fine: 0.45

    correlation_search_space_dimension: 0.20
    correlation_search_space_resolution: 0.01
    correlation_search_space_smear_deviation: 0.03

    loop_search_space_dimension: 8.0
    loop_search_space_resolution: 0.05
    loop_search_space_smear_deviation: 0.03

    distance_variance_penalty: 0.5
    angle_variance_penalty: 1.0
    fine_search_angle_offset: 0.00349
    coarse_search_angle_offset: 0.349
    coarse_angle_resolution: 0.0349
    minimum_angle_penalty: 0.9
    minimum_distance_penalty: 0.5
    use_response_expansion: true

    # map output
    resolution: 0.05
    map_update_interval: 2.0
    transform_publish_period: 0.02
    transform_timeout: 0.2
    tf_buffer_duration: 30.0
    stack_size_to_use: 40000000
    throttle_scans: 1
    debug_logging: false
    enable_interactive_mode: true
    restamp_tf: false
    min_pass_through: 2
    occupancy_threshold: 0.1
"""

P = os.path.expanduser('~/maps/slam_wild.yaml')
io.open(P, 'w', encoding='utf-8', newline='\n').write(YAML)
print('rewrote %s (%d lines)' % (P, YAML.count('\n')))
