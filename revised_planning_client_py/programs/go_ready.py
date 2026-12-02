"""One joint move from wherever the arm is to the ready pose (UR5e only).

Run it before three_waypoints: with TrajOptPipeline, three_waypoints planned from the ready pose but
not from the straight-up pose (elbow and wrist_2 at 0, a singularity) or from where it ends.
    ros2 launch revised_planning_client_py revised_planning_client.launch.py config:=go_ready.yaml
"""

from tesseract_planning_instruction_msgs.msg import CompositeInstruction
from tesseract_planning_instruction_msgs.msg import JointWaypoint
from tesseract_planning_instruction_msgs.msg import MoveInstruction
from tesseract_planning_instruction_msgs.msg import StateWaypoint

PROFILE = 'DEFAULT'
# rad; the ready pose of simple_ur_cell_moveit_config/config/initial_positions.yaml
READY = {
    'shoulder_pan_joint': 0.0,
    'shoulder_lift_joint': -1.5708,
    'elbow_joint': 1.5708,
    'wrist_1_joint': -1.5708,
    'wrist_2_joint': -1.5708,
    'wrist_3_joint': 0.0,
}


def build_program(joint_names, start_positions, manipulator_info):
    """Return the program to plan."""
    program = CompositeInstruction()
    program.profile = PROFILE
    program.manipulator_info = manipulator_info

    start_waypoint = StateWaypoint()
    start_waypoint.joint_names = joint_names
    start_waypoint.position = start_positions
    start_move = MoveInstruction()
    start_move.move_type = MoveInstruction.FREESPACE
    start_move.manipulator_info = manipulator_info
    start_move.profile = PROFILE
    start_move.waypoint.state.append(start_waypoint)
    program.instructions.append(start_move)

    target = JointWaypoint()
    target.joint_names = joint_names
    target.position = [READY[name] for name in joint_names]
    move_1 = MoveInstruction()
    move_1.move_type = MoveInstruction.FREESPACE
    move_1.manipulator_info = manipulator_info
    move_1.profile = PROFILE
    move_1.waypoint.joint.append(target)
    program.instructions.append(move_1)
    return program
