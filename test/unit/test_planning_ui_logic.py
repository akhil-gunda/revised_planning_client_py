"""The rules the planning UI must not get wrong: what is previewed, what a plan reached, playback,
the plan history and editing profiles. The server is faked; its real behaviour for profiles is
pinned by test_profile_resolver in tesseract_planning_kinematics."""
import math

from revised_planning_client_py.planning_ui import pair_margins, planner_help, planner_list, profile_fields
from revised_planning_client_py.planning_ui.ik_choice import Contact, Solution, configurations, probe_states, static_pairs
from revised_planning_client_py.planning_ui.pair_margins import MarginConfig
from revised_planning_client_py.planning_ui.model import CartesianTarget, JointTarget, Move, Pose, Program
from revised_planning_client_py.planning_ui.plan_history import PlanInput, input_changes
from revised_planning_client_py.planning_ui.plan_match import match
from revised_planning_client_py.planning_ui.profile_editor import RESET, ProfileEditor
from revised_planning_client_py.planning_ui.profile_groups import MOVE, PROGRAM, Group, groups_for
from revised_planning_client_py.planning_ui.profile_options import inactive_reason, sections
from revised_planning_client_py.planning_ui.profile_set import ProfileSet
from revised_planning_client_py.planning_ui.profile_workspace import (
    SPLINE_MOVE, SPLINE_TASK, ProfileWorkspace, speed_overrides)
from revised_planning_client_py.planning_web.playback import Playback

DOWN = Pose((-0.2, 0.7, 0.35), (0.0, 1.0, 0.0, 0.0))


def program(**changes):
    return Program(moves=[Move(CartesianTarget(DOWN))], **changes)


def test_pin_and_unpin_keep_the_pose():
    edited = program()
    edited.pin(0, ('a', 'b'), [0.1, 0.2])
    assert isinstance(edited.moves[0].target, JointTarget) and edited.moves[0].target.pinned_from == DOWN
    edited.unpin(0)
    assert edited.moves[0].target == CartesianTarget(DOWN)


def test_ik_copies_are_one_configuration_and_a_free_copy_beats_a_nearer_colliding_one():
    fixed = Contact('base', 'upper_arm', 0.017)

    def solution(positions, redundant=False, source=0, hit=False):
        contacts = (fixed, Contact('tool', 'table', -0.01)) if hit else (fixed,)
        return Solution(tuple(positions), True, redundant, source, hit, contacts)

    solutions = [solution([0.0, 1.0]), solution([2 * math.pi, 1.0], True), solution([-2 * math.pi, 1.0], True, hit=True),
                 solution([1.0, -1.0], source=3, hit=True)]
    free, colliding = configurations(solutions, reference=[-6.0, 1.0], ignore=frozenset({fixed.pair}))
    assert free.members == [0, 1, 2] and free.best == 0 and free.free_members == 2
    assert colliding.notes == ['in collision']


def test_only_a_pair_equally_close_at_every_tool_pose_is_static():
    fixed, camera, gone = ('base', 'upper_arm'), ('camera', 'box'), ('jaw', 'box')
    samples = [[Contact(*fixed, 0.017), Contact(*camera, -0.0268), Contact(*gone, 0.1)],
               [Contact(*reversed(fixed), 0.0171), Contact(*camera, 0.05), Contact(*gone, 0.1)],
               [Contact(*fixed, 0.018), Contact(*fixed, 0.017), Contact(*camera, -0.0268)]]
    assert static_pairs(samples) == {frozenset(fixed): 0.017}
    assert static_pairs(samples[:1]) == {}  # one pose proves nothing


def test_probe_states_move_every_joint_and_stay_within_the_limits():
    lower, upper = [-math.pi, -0.2, 0.0], [math.pi, 0.2, 3.0]
    states = probe_states([0.0, 0.1, 2.9], lower, upper)
    assert states[0] == [0.0, 0.1, 2.9] and len(states) == 4
    for state in states[1:]:
        assert all(low <= v <= high for v, low, high in zip(state, lower, upper))
        assert all(v != start for v, start in zip(state, states[0]))
    assert len({tuple(s) for s in states}) == 4


def test_a_plan_in_another_configuration_than_previewed_is_flagged():
    points = [(0.0, 0.0), (1.0, 0.5), (1.0 + 2 * math.pi, 1.0)]
    tcp = [Pose((x, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) for x in (0.0, 1.5, 2.0)]
    targets = [CartesianTarget(tcp[1]), CartesianTarget(tcp[2])]
    first, last = match(points, tcp, ('a', 'b'), targets, [(0.75, 0.75), (1.0, 1.0)])
    assert (first.index, first.differs_from_preview) == (1, True)
    assert (last.index, last.differs_from_preview) == (2, False)  # 2 pi apart is the same arm pose


def test_every_pipeline_has_its_settings_and_ompl_is_previewed_with_its_zero_seed():
    for name in planner_help.PIPELINE_NAMES:
        for group in groups_for(name):
            profile_fields.profile_class(group.profile_type)
        checked = any(g.profile_type == 'contact_check' for g in groups_for(name))
        assert checked == planner_help.pipeline(name).contact_check
    assert planner_help.ik_seed_for('OMPLPipeline', [1, 2], [3, 4]) == []
    assert planner_help.ik_seed_for('TrajOptPipeline', [1, 2], [3, 4]) == [3, 4]


def test_playback_follows_the_planned_times_and_stops_at_the_end():
    playback = Playback([0.0, 1.0, 3.0], [(0.0,), (1.0,), (5.0,)])
    playback.play()
    playback.advance(1.0, speed=0.5)
    assert playback.positions() == (0.5,)
    playback.advance(10.0)
    assert (playback.playing, playback.positions()) == (False, (5.0,))


def test_a_plan_keeps_what_was_sent_even_when_it_changes_later():
    profiles = {'T': {'A': {'min_length': {'min_length': 5}}}}
    first = PlanInput.of(program(), profiles, False, 'base_link', (0.0,), 'test')
    profiles['T']['A']['min_length']['min_length'] = 9
    second = PlanInput.of(program(), profiles, True, 'base_link', (0.0,), 'test')
    assert input_changes(first, second) == ['setting T.A.min_length.min_length: 5 → 9']


# --- editing profiles ---------------------------------------------------------------------

CHECK = ('DiscreteContactCheckTask', 'DEFAULT', 'contact_check')
LENGTH = ('collision_check_config', 'longest_valid_segment_length')
OMPL_MOVE = Group('OMPLMotionPlannerTask', 'ompl_real_vector_move', MOVE)


def contact_check_server(profile_type, settings, done):
    """Like the server's contact check: a block that is sent replaces the profile's."""
    out = []
    for one in settings:
        block = one.get('collision_check_config')
        if block and block.get('longest_valid_segment_length', 1) <= 0:
            done(None, 'longest_valid_segment_length must be positive')
            return
        usual = {'evaluator_type': 'LVS_DISCRETE', 'longest_valid_segment_length': 0.05}
        replaced = {'evaluator_type': 'DISCRETE', 'longest_valid_segment_length': 0.005, **(block or {})}
        out.append({'collision_check_config': usual if block is None else replaced})
    done(out, None)


def apply(profiles, changes):
    got = []
    ProfileEditor(contact_check_server).apply(profiles, *CHECK, changes, lambda r, e: got.append((r, e)))
    return got[0]


def test_only_what_is_changed_changes():
    profiles = ProfileSet()
    report, error = apply(profiles, {LENGTH: 0.02})
    assert error is None
    assert profiles.entry(*CHECK)['collision_check_config']['evaluator_type'] == 'LVS_DISCRETE'
    assert report.kept == ['collision_check_config.evaluator_type = LVS_DISCRETE']


def test_a_reset_goes_back_to_the_default():
    profiles = ProfileSet()
    apply(profiles, {LENGTH: 0.02})
    apply(profiles, {LENGTH: RESET})
    assert not profiles.has_entry(*CHECK) and not profiles.dirty


def test_a_reset_unsets_only_that_option():
    def server(profile_type, settings, done):
        usual = {'planning_time': 5.0, 'max_solutions': 10}
        done([{'solver_config': {**usual, **(one.get('solver_config') or {})}} for one in settings], None)
    key = ('OMPLMotionPlannerTask', 'X', 'ompl_real_vector_move')
    profiles = ProfileSet()
    profiles.set_entry(*key, {'solver_config': {'planning_time': 5.0, 'max_solutions': 20}})
    ProfileEditor(server).apply(profiles, *key, {('solver_config', 'max_solutions'): RESET}, lambda *_: None)
    assert profiles.entry(*key) == {'solver_config': {'planning_time': 5.0}}  # 5.0 is the default too


def test_a_rejected_value_changes_nothing():
    profiles = ProfileSet()
    report, error = apply(profiles, {LENGTH: -1.0})
    assert report is None and 'positive' in error and not profiles.dirty


# --- the Profiles tab ----------------------------------------------------------------------


def all_options(message, prefix=()):
    for f in profile_fields.describe(message):
        if f.kind == profile_fields.BLOCK:
            yield from all_options(f.message, prefix + (f.name,))
        else:
            yield prefix + (f.name,)


def test_every_option_of_every_profile_is_shown_once():
    for name in planner_help.PIPELINE_NAMES:
        for group in groups_for(name):
            shown = [row.path for section in sections(group.profile_type) for row in section.rows]
            message = profile_fields.profile_class(group.profile_type)
            assert sorted(shown) == sorted(all_options(message)), group.profile_type


def test_an_option_without_effect_says_which_switch_is_off():
    effective = {'collision_cost_config': {'enabled': False}, 'smooth_jerks': True}
    margin = ('collision_cost_config', 'contact_manager_config', 'default_margin')
    assert 'collision_cost_config.enabled is false' in inactive_reason('trajopt_default_composite', margin, effective)
    assert not inactive_reason('trajopt_default_composite', ('collision_cost_config', 'enabled'), effective)
    assert not inactive_reason('trajopt_default_composite', ('jerk_coeff',), effective)


CONSTRAINT = ('collision_constraint_config', 'contact_manager_config')
COST = ('collision_cost_config', 'contact_manager_config')


def pair(first, second, margin):
    return {'first_link': first, 'second_link': second, 'margin': margin}


def test_setting_or_removing_a_pair_leaves_every_other_pair_and_its_place():
    configs = (MarginConfig(CONSTRAINT), MarginConfig(COST, 0.02))
    arm_pair, table_pair = pair('gripper', 'arm', 0.01), pair('table', 'gripper', 0.03)
    settings = {'collision_cost_config': {'contact_manager_config': {
        'pair_margin_override_type': 'MODIFY', 'pair_margins': [table_pair, arm_pair]}}}
    # one table: a pair once, the link that stays put first
    assert pair_margins.table(settings, configs, ['arm', 'gripper']) == [
        ('gripper', 'arm', {'collision_cost_config': 0.01}), ('table', 'gripper', {'collision_cost_config': 0.03})]
    both = {'collision_constraint_config': 0.01, 'collision_cost_config': 0.04}
    # the pair is the same one with its links the other way round, and keeps its place
    out = pair_margins.changes(settings, settings, configs, 'gripper', ['table'], both, RESET)
    assert out[COST + ('pair_margins',)] == [pair('table', 'gripper', 0.04), arm_pair]
    assert out[CONSTRAINT + ('pair_margins',)] == [pair('gripper', 'table', 0.01)]
    assert out[CONSTRAINT + ('pair_margin_override_type',)] == 'MODIFY'
    assert pair_margins.changes(settings, settings, configs, 'table', ['gripper'],
                                {'collision_cost_config': 0.03}, RESET) == {}  # nothing differs
    gone = pair_margins.changes(settings, settings, configs, 'arm', ['gripper'],
                                dict.fromkeys(both, None), RESET)
    assert gone == {COST + ('pair_margins',): [table_pair]}


def echo_server(profile_type, settings, done):
    """Refuses a negative planning_time, else answers what it was sent."""
    if any((one.get('solver_config') or {}).get('planning_time', 1) < 0 for one in settings):
        done(None, 'planning_time must be positive')
        return
    done([dict(one) for one in settings], None)


def workspace_of(program_):
    workspace = ProfileWorkspace(lambda: program_, None, None, lambda: None)
    workspace.editor = ProfileEditor(echo_server)
    workspace._sets[program_.profiles_file] = ProfileSet(
        {'OMPLMotionPlannerTask': {'SHARED': {'ompl_real_vector_move': {}}}})
    return workspace


def set_time(workspace, move, seconds):
    errors = []
    workspace.edit(OMPL_MOVE, move, lambda *_: {('solver_config', 'planning_time'): seconds},
                   lambda name, report, error: errors.append(error))
    return errors[0]


def test_editing_a_waypoint_never_changes_another_one_or_the_named_profile():
    first, second = (Move(CartesianTarget(Pose()), profile='SHARED') for _ in range(2))
    program_ = Program(moves=[first, second], pipeline='OMPLPipeline', profiles_file='')
    workspace = workspace_of(program_)
    assert set_time(workspace, first, 7.0) is None
    assert (first.profile, second.profile) == ('CUSTOM_1', 'SHARED')
    set_time(workspace, first, 8.0)
    assert first.profile == 'CUSTOM_1'  # its own: edited in place
    assert workspace.save_profile('CUSTOM_1', 'SLOW_SEARCH', every_waypoint=False) == []
    second.profile = 'SLOW_SEARCH'
    set_time(workspace, second, 9.0)
    profiles = workspace.current()
    times = {name: profiles.entry('OMPLMotionPlannerTask', name, 'ompl_real_vector_move')
             for name in ('SHARED', 'SLOW_SEARCH', 'CUSTOM_1')}
    assert times['SHARED'] == {}
    assert times['SLOW_SEARCH']['solver_config']['planning_time'] == 8.0
    assert times['CUSTOM_1']['solver_config']['planning_time'] == 9.0
    workspace.revert()
    assert (first.profile, second.profile) == ('SHARED', 'SHARED')


def test_a_refused_edit_leaves_no_new_profile():
    move = Move(CartesianTarget(Pose()), profile='SHARED')
    workspace = workspace_of(Program(moves=[move], profiles_file=''))
    assert 'positive' in set_time(workspace, move, -1.0)
    assert move.profile == 'SHARED' and not workspace.current().dirty and not workspace.busy


PROGRAM_TIME = Group('MinLengthTask', 'min_length', PROGRAM)
SPLINE = Group(SPLINE_TASK, SPLINE_MOVE, MOVE)


def edit(workspace, group, move, changes):
    got = []
    workspace.edit(group, move, lambda *_: changes, lambda name, report, error: got.append((name, report, error)))
    return got[0]


def test_a_program_edit_leaves_its_profile_as_it_was_and_copies_all_of_it():
    move = Move(CartesianTarget(Pose()), profile='SHARED')
    program_ = Program(moves=[move], profile='SHARED', profiles_file='')
    workspace = workspace_of(program_)
    name, report, error = edit(workspace, PROGRAM_TIME, None, {('min_length',): 30})
    assert error is None and report.made_from == 'SHARED'
    assert (program_.profile, move.profile) == ('CUSTOM_1', 'SHARED')
    profiles = workspace.current()
    assert not profiles.has_entry('MinLengthTask', 'SHARED', 'min_length')
    # the program's start state is looked up by this name, so the move profiles come too
    assert profiles.has_entry('OMPLMotionPlannerTask', 'CUSTOM_1', 'ompl_real_vector_move')
    edit(workspace, PROGRAM_TIME, None, {('min_length',): 40})
    assert program_.profile == 'CUSTOM_1'
    workspace.revert()
    assert program_.profile == 'SHARED'


def test_a_new_profile_does_not_change_the_speed_by_itself():
    factors = ('max_velocity_scaling_factor', 'max_acceleration_scaling_factor')
    default, named = Move(CartesianTarget(Pose())), Move(CartesianTarget(Pose()), profile='SHARED')
    program_ = Program(moves=[default, named], profile='SLOW', profiles_file='')
    workspace = workspace_of(program_)
    workspace.current().set_entry(SPLINE_TASK, 'SLOW', 'iterative_spline_composite', dict.fromkeys(factors, 0.1))
    # DEFAULT: the server's own entry (factors 1) goes along to the copy
    set_time(workspace, default, 7.0)
    assert workspace.current().entry(SPLINE_TASK, default.profile, SPLINE_MOVE) == dict.fromkeys(factors, 1.0)
    # a first speed entry replaces both of the composite's factors: the other one keeps its value
    _, report, _ = edit(workspace, SPLINE, named, {('max_velocity_scaling_factor',): 0.05})
    assert workspace.current().entry(SPLINE_TASK, named.profile, SPLINE_MOVE) == {
        'max_velocity_scaling_factor': 0.05, 'max_acceleration_scaling_factor': 0.1}
    assert any('max_acceleration_scaling_factor = 0.1' in line for line in report.kept)


def test_choosing_another_name_does_not_overtake_an_edit_being_checked():
    move = Move(CartesianTarget(Pose()), profile='SHARED')
    workspace = workspace_of(Program(moves=[move], profiles_file=''))
    replies = []
    workspace.editor = ProfileEditor(
        lambda kind, settings, done: replies.append(lambda: echo_server(kind, settings, done)))
    workspace.edit(OMPL_MOVE, move, lambda *_: {('solver_config', 'planning_time'): 7.0}, lambda *_: None)
    workspace.when_idle(lambda: setattr(move, 'profile', 'DEFAULT'))
    assert workspace.busy and move.profile == 'SHARED'
    while replies:
        replies.pop(0)()
    assert move.profile == 'DEFAULT' and not workspace.busy
    assert workspace.current().has_entry('OMPLMotionPlannerTask', 'CUSTOM_1', 'ompl_real_vector_move')


def test_what_runs_faster_than_the_programs_speed_is_found():
    factors = ('max_velocity_scaling_factor', 'max_acceleration_scaling_factor')
    program_ = Program(profile='SLOW', profiles_file='', moves=[
        Move(CartesianTarget(Pose()), profile=name) for name in ('DEFAULT', 'PLAIN', 'GENTLE', 'HALF')])
    profiles = ProfileSet()
    assert speed_overrides(program_, profiles)[1] == []  # nothing is slowed, so nothing overrides it
    profiles.set_entry(SPLINE_TASK, 'SLOW', 'iterative_spline_composite', dict.fromkeys(factors, 0.2))
    profiles.set_entry(SPLINE_TASK, 'GENTLE', SPLINE_MOVE, dict.fromkeys(factors, 0.1))
    profiles.set_entry(SPLINE_TASK, 'HALF', SPLINE_MOVE, {factors[0]: 0.1})  # acceleration: 1
    limit, faster = speed_overrides(program_, profiles)
    assert limit == (0.2, 0.2)
    assert faster == [('waypoint 1', 'DEFAULT', (1.0, 1.0), True), ('waypoint 4', 'HALF', (0.1, 1.0), False)]
    program_.profile = 'DEFAULT'  # the start state is looked up by the program's name
    profiles.set_entry(SPLINE_TASK, 'DEFAULT', 'iterative_spline_composite', dict.fromkeys(factors, 0.2))
    assert speed_overrides(program_, profiles)[1][0] == ('start state', 'DEFAULT', (1.0, 1.0), True)


def test_a_saved_move_profile_goes_to_every_waypoint_and_revert_gives_each_its_own_back():
    moves = [Move(CartesianTarget(Pose()), profile=name) for name in ('SHARED', 'SHARED', 'DEFAULT')]
    workspace = workspace_of(Program(moves=moves, profiles_file=''))
    set_time(workspace, moves[0], 7.0)
    assert workspace.save_profile('CUSTOM_1', 'PICK', every_waypoint=True) == [(2, 'SHARED'), (3, 'DEFAULT')]
    assert [move.profile for move in moves] == ['PICK'] * 3
    assert workspace.current().entry('OMPLMotionPlannerTask', 'SHARED', 'ompl_real_vector_move') == {}
    workspace.revert()
    assert [move.profile for move in moves] == ['SHARED', 'SHARED', 'DEFAULT']


def test_editing_planners_writes_only_what_was_set():
    defaults = planner_list.entries(None, ['rrt_connect', 'rrt_connect'])
    first = planner_list.with_parameter(defaults, 1, 'rrt_connect', 'range', 0.5)
    assert first == [{'rrt_connect': {}}, {'rrt_connect': {'range': 0.5}}]
    old = planner_list.entries(first, ['rrt_connect', 'rrt_connect'])
    # adding a planner leaves the others as they were: no default gets written
    assert planner_list.with_types(old, ['rrt_connect', 'rrt_connect', 'rrt_star'])[:2] == first
    assert planner_list.with_types(old, [None, 'rrt_star']) == [{'rrt_star': {}}]  # another type: its own
    assert planner_list.with_parameter(old, 1, 'rrt_connect', 'range', None) == [{'rrt_connect': {}}] * 2
    assert planner_list.with_parameter(old, 1, 'rrt_star', 'range', 1.0) is None  # no longer that planner
    assert planner_list.with_parameter(old, 0, 'rrt_connect', 'range', None) is None  # nothing to unset
