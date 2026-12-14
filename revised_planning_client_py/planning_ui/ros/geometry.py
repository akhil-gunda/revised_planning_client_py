"""Pose composition for the ghost markers (quaternion maths, no numpy)."""

from revised_planning_client_py.planning_ui.model import Pose


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rotate(q, v):
    x, y, z, _ = quaternion_multiply(quaternion_multiply(q, (*v, 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def compose(a: Pose, b: Pose) -> Pose:
    """a * b: b given in a's frame."""
    offset = rotate(a.orientation, b.position)
    return Pose(tuple(p + o for p, o in zip(a.position, offset)),
                quaternion_multiply(a.orientation, b.orientation))


def inverse(a: Pose) -> Pose:
    q = (-a.orientation[0], -a.orientation[1], -a.orientation[2], a.orientation[3])
    p = rotate(q, a.position)
    return Pose(tuple(-v for v in p), q)
