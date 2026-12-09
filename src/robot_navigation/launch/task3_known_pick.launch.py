import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_robot_navigation = get_package_share_directory('robot_navigation')
    pkg_robot_brain = get_package_share_directory('robot_brain')

    default_task_params = os.path.join(
        pkg_robot_brain, 'config', 'task_params.yaml'
    )
    default_slam_params = os.path.join(
        pkg_robot_navigation, 'config', 'slam_params_mapping.yaml'
    )
    default_nav2_params = os.path.join(
        pkg_robot_navigation, 'config', 'nav2_params.yaml'
    )

    task_params_file = LaunchConfiguration('task_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    cmd_vel_target = LaunchConfiguration('cmd_vel_target')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    use_perception = LaunchConfiguration('use_perception')
    target_color = LaunchConfiguration('target_color')

    declare_task_params = DeclareLaunchArgument(
        'task_params_file', default_value=default_task_params
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true'
    )
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true'
    )
    declare_cmd_vel_target = DeclareLaunchArgument(
        'cmd_vel_target', default_value='/diffdrive_controller/cmd_vel_unstamped'
    )
    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file', default_value=default_slam_params
    )
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file', default_value=default_nav2_params
    )
    declare_use_perception = DeclareLaunchArgument(
        'use_perception', default_value='false'
    )
    declare_target_color = DeclareLaunchArgument(
        'target_color', default_value='red'
    )

    base_nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_navigation, 'launch', 'online_nav_base.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_rviz': use_rviz,
            'cmd_vel_target': cmd_vel_target,
            'slam_params_file': slam_params_file,
            'nav2_params_file': nav2_params_file,
        }.items(),
    )

    task3_node = Node(
        package='robot_brain',
        executable='task3_node',
        name='task3_node',
        output='screen',
        parameters=[
            task_params_file,
            {
                'use_sim_time': use_sim_time,
                'use_perception': use_perception,
                'target_color': target_color,
            },
        ],
    )

    return LaunchDescription([
        declare_task_params,
        declare_use_sim_time,
        declare_use_rviz,
        declare_cmd_vel_target,
        declare_slam_params,
        declare_nav2_params,
        declare_use_perception,
        declare_target_color,
        base_nav_launch,
        task3_node,
    ])