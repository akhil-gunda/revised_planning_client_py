"""One line on the settings people tune. Others have none; the profile messages and
tesseract-guide.md describe every field."""

FIELD_HELP = {
    'planning_time': 'Seconds OMPL may search.',
    'max_solutions': 'Solutions OMPL collects before it stops.',
    'simplify': "Shorten the path with OMPL's simplifier after the search.",
    'optimize': 'Keep searching until the time or solution limit and take the best.',
    'default_margin': 'Distance (m) every checked pair of links must keep.',
    'pair_margins': 'Own distance (m) for a pair of links.',
    'pair_margin_override_type': 'How pair_margins apply: NONE ignores them, MODIFY changes those pairs, '
                                 'REPLACE replaces all pair margins.',
    'evaluator_type': 'DISCRETE checks the states only; LVS_DISCRETE also points between them; '
                      'CONTINUOUS types check the swept motion.',
    'longest_valid_segment_length': 'Longest step between checked points (LVS types).',
    'enabled': 'Whether this cost or constraint is used.',
    'use_tolerance_override': 'Use the tolerances here instead of those on the waypoint.',
    'lower_tolerance': 'Allowed deviation below the target (Cartesian: x y z in m, rx ry rz in rad).',
    'upper_tolerance': 'Allowed deviation above the target (Cartesian: x y z in m, rx ry rz in rad).',
    'coeff': 'Weights.',
    'default_coefficient': 'Weight of every pair without its own.',
    'pair_coefficients': 'Own weight for a pair of links.',
    'collision_margin_buffer': 'Extra distance (m) beyond the margin at which TrajOpt already looks at a pair.',
    'smooth_velocities': 'Penalise joint velocity.',
    'smooth_accelerations': 'Penalise joint acceleration.',
    'smooth_jerks': 'Penalise joint jerk.',
    'min_length': 'Smallest number of states; more are interpolated in before planning.',
    'max_velocity_scaling_factor': 'Fraction of the velocity limits used for timing (0 to 1).',
    'max_acceleration_scaling_factor': 'Fraction of the acceleration limits used for timing (0 to 1).',
    'max_iter': 'Iteration limit.',
    'target_pose_fixed': 'true: only the exact pose. false: also poses turned about target_pose_sample_axis.',
    'target_pose_sample_resolution': 'Angle (rad) between sampled poses.',
    'manipulator_ik_solver': "IK solver Descartes uses; empty: the program's.",
    'use_redundant_joint_solutions': 'Also consider the ±2π copies of IK solutions.',
}
