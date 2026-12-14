from types import SimpleNamespace

from tesseract_planning_kinematics_msgs.msg import TrajectoryContact
from tesseract_planning_profile_msgs.msg import (
    CollisionCheckConfig, ContactCheckProfile, ContactManagerConfig)
import pytest

from revised_planning_client_py.planning_ui import plan_check

SPEC = {'DiscreteContactCheckTask': {'NEAR': {'contact_check': {
    'contact_manager_config': {'default_margin': 0.02}}}}}


def test_the_plan_entry_under_the_program_profile_is_asked_for():
    entry = plan_check.request_dictionary(SPEC, 'NEAR').entries[0]

    assert (entry.profile_namespace, entry.profile_name) == ('DiscreteContactCheckTask', 'NEAR')
    assert list(entry.profile.contact_check[0].contact_manager_config[0].default_margin) == [0.02]


def test_without_an_entry_the_defaults_are_asked_for():
    entry = plan_check.request_dictionary(SPEC, 'DEFAULT').entries[0]

    assert entry.profile_name == 'DEFAULT'
    assert list(entry.profile.contact_check[0].contact_manager_config) == []


def _resolved():
    return ContactCheckProfile(
        contact_manager_config=[ContactManagerConfig(default_margin=[0.0])],
        collision_check_config=[CollisionCheckConfig(
            evaluator_type=[CollisionCheckConfig.EVALUATOR_LVS_DISCRETE],
            longest_valid_segment_length=[0.05], exit_condition=[CollisionCheckConfig.EXIT_FIRST],
            check_program_mode=[0])])


def test_settings_are_read_and_changed_without_touching_the_original():
    base = _resolved()
    assert plan_check.settings_of(base) == plan_check.CheckSettings('LVS_DISCRETE', 0.05, 0.0, 'FIRST')

    changed = plan_check.with_settings(base, plan_check.CheckSettings('CONTINUOUS', 0.01, 0.03, 'ALL'))

    assert plan_check.settings_of(changed) == plan_check.CheckSettings('CONTINUOUS', 0.01, 0.03, 'ALL')
    assert plan_check.settings_of(base).check_type == 'LVS_DISCRETE'
    assert list(changed.collision_check_config[0].check_program_mode) == [0]


def test_a_zero_segment_length_is_refused():
    with pytest.raises(ValueError):
        plan_check.with_settings(_resolved(), plan_check.CheckSettings('DISCRETE', 0.0, 0.0, 'ALL'))


def test_the_pose_of_a_contact_follows_cc_time():
    contact = TrajectoryContact(step=11, substep=1, substeps=4, state0=[0.0, 1.0], state1=[1.0, 1.0])
    contact.cc_time = [-1.0, -1.0]
    assert plan_check.contact_pose(contact) == (0.0, 1.0)
    assert plan_check.step_text(contact) == '11.2'
    contact.cc_time = [-1.0, 0.25]
    assert plan_check.contact_pose(contact) == (0.25, 1.0)


def _stamp(revision, server='a', environment='cell'):
    return SimpleNamespace(environment_id=environment, revision=revision, server=(server,))


def _checked(revision, environment='cell'):
    return SimpleNamespace(environment_id=environment, revision=revision)


@pytest.mark.parametrize('checked, run, planned, now, expected', [
    (_checked(5), _stamp(5), _stamp(5), _stamp(5), []),
    (_checked(6), _stamp(6), _stamp(5), _stamp(6), ['not the scene this plan was made in']),
    # the copy lags: it must not look like a clean check of the plan's own scene
    (_checked(5), _stamp(6), _stamp(5), _stamp(6), ['not the scene', 'not up to date']),
    # a restarted server with the same revision
    (_checked(5), _stamp(5, 'b'), _stamp(5), _stamp(5, 'b'), ['not the scene']),
    (_checked(5), _stamp(5), None, _stamp(5), ['not known']),
    (_checked(5), _stamp(5), _stamp(5), _stamp(7), ['changed since this check']),
])
def test_what_is_said_about_the_scene_of_a_check(checked, run, planned, now, expected):
    notes = plan_check.scene_notes(checked, run, planned, now)

    assert len(notes) == len(expected)
    assert all(part in note for part, note in zip(expected, notes))
