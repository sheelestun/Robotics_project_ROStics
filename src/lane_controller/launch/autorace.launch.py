"""Run one Gazebo 2026 race. The referee controls the draw, light and gate."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    simulator = PathJoinSubstitution([
        FindPackageShare('robot_bringup'), 'launch', 'autorace_2026.launch.py',
    ])
    defaults = PathJoinSubstitution([
        FindPackageShare('lane_controller'), 'config', 'race.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('gz_args', default_value='-r autorace_2026.sdf'),
        DeclareLaunchArgument('params_file', default_value=defaults),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulator),
            launch_arguments={'rviz': 'false', 'gz_args': LaunchConfiguration('gz_args')}.items(),
        ),
        Node(
            package='lane_controller', executable='race', output='screen',
            parameters=[LaunchConfiguration('params_file'), {'use_sim_time': True}],
        ),
    ])
