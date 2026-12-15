from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # The node name sets the service names (/<name>/execute, /<name>/cancel).
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'name',
                default_value='trajectory_executor',
                description='node name, so the services are /<name>/execute and /<name>/cancel',
            ),
            DeclareLaunchArgument(
                'controller_action',
                default_value='/scaled_joint_trajectory_controller/follow_joint_trajectory',
                description='the FollowJointTrajectory action of the controller that moves the arm',
            ),
            DeclareLaunchArgument(
                'environment_name',
                default_value='simple_ur_cell',
                description='the environment id the planning server must report, else nothing moves',
            ),
            # The one switch that lets this node move the robot.
            DeclareLaunchArgument(
                'allow_execution',
                default_value='false',
                description='true (or 1): the executor may move the robot',
            ),
            Node(
                package='revised_planning_client_py',
                executable='trajectory_executor',
                name=LaunchConfiguration('name'),
                output='screen',
                parameters=[{
                    'controller_action': LaunchConfiguration('controller_action'),
                    'environment_name': LaunchConfiguration('environment_name'),
                    'allow_execution': PythonExpression(
                        ["'", LaunchConfiguration('allow_execution'), "'.strip().lower() in ('true', '1', 'yes')"]),
                }],
            ),
        ]
    )
