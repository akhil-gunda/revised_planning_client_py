from types import SimpleNamespace

from tesseract_msgs.msg import Joint

from revised_planning_client_py.planning_ui.session import joint_limits
from revised_planning_client_py.planning_web.joint_plots import series_of


def _joint(name, kind, empty=False, **limits):
    joint = Joint(name=name, type=kind)
    joint.limits.empty = empty
    for key, value in limits.items():
        setattr(joint.limits, key, value)
    return joint


def test_joint_limits_keeps_the_moving_joints():
    limits = joint_limits([
        _joint('pan', Joint.REVOLUTE, lower=-1.0, upper=1.0, velocity=3.0, acceleration=1.5),
        _joint('grip', Joint.PRISMATIC, upper=0.05, velocity=0.1, acceleration=0.05),
        _joint('fixed', Joint.FIXED),
        _joint('none', Joint.REVOLUTE, empty=True),
    ])

    assert sorted(limits) == ['grip', 'pan']
    assert (limits['pan'].velocity, limits['pan'].acceleration) == (3.0, 1.5)
    assert limits['grip'].prismatic and not limits['pan'].prismatic


def test_series_is_the_joint_column_or_empty_when_missing():
    result = SimpleNamespace(joint_names=('a', 'b'), times=(0.0, 1.0),
                             velocities=((1.0, 2.0), (3.0, 4.0)), accelerations=())

    assert list(series_of(result, 'b', 'velocities')) == [2.0, 4.0]
    assert len(series_of(result, 'b', 'accelerations')) == 0
