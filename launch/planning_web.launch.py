from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # The planning UI in the browser. Needs the planning server, the trajectory conversion service and
    # the kinematics service (revised_planning_server compose file), and the robot's mesh files at the
    # paths the server uses (/opt/robot_descriptions: compose.run.yaml mounts the descriptions image).
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8080', description='http://localhost:<port>'),
        DeclareLaunchArgument('monitor_namespace', default_value='revised_planning_server'),
        DeclareLaunchArgument('send_trajectory_topic', default_value='',
                              description='Topic chosen in Publish Plan at start'),
        Node(
            package='revised_planning_client_py',
            executable='planning_web',
            name='planning_web',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'monitor_namespace': LaunchConfiguration('monitor_namespace'),
                # value_type: an empty value stays an empty string.
                'send_trajectory_topic': ParameterValue(LaunchConfiguration('send_trajectory_topic'),
                                                        value_type=str),
            }],
        ),
    ])
