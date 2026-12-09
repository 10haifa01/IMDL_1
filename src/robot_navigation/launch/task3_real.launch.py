import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_robot_navigation = get_package_share_directory('robot_navigation')
    pkg_robot_brain = get_package_share_directory('robot_brain')
    pkg_robot_perception = get_package_share_directory('robot_perception')

    default_task_params = os.path.join(
        pkg_robot_brain, 'config', 'task_params.yaml'
    )
    default_slam_params = os.path.join(
        pkg_robot_navigation, 'config', 'slam_params_mapping_real.yaml'
    )
    default_nav2_params = os.path.join(
        pkg_robot_navigation, 'config', 'nav2_params_real.yaml'
    )

    task_params_file = LaunchConfiguration('task_params_file')
    use_rviz = LaunchConfiguration('use_rviz')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    use_perception = LaunchConfiguration('use_perception')
    launch_perception = LaunchConfiguration('launch_perception')
    use_camera = LaunchConfiguration('use_camera')
    target_color = LaunchConfiguration('target_color')

    declare_task_params = DeclareLaunchArgument(
        'task_params_file', default_value=default_task_params
    )
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false'
    )
    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file', default_value=default_slam_params
    )
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file', default_value=default_nav2_params
    )
    declare_use_perception = DeclareLaunchArgument(
        'use_perception', default_value='true'
    )
    declare_launch_perception = DeclareLaunchArgument(
        'launch_perception',
        default_value='true',
        description='Include robot_perception perception.launch.py (RealSense D455 + color_detector_node)',
    )
    declare_use_camera = DeclareLaunchArgument(
        'use_camera',
        default_value='true',
        description='Start RealSense D455 driver inside perception.launch.py',
    )
    declare_target_color = DeclareLaunchArgument(
        'target_color',
        default_value='red',
        description='Target cube color: red, blue, green, yellow, or any',
    )

    # Bridge Create 3 namespaced TF topics to global /tf and /tf_static
    tf_relay = Node(
        package='topic_tools',
        executable='relay',
        name='create3_tf_relay',
        arguments=['/robot1_ws/tf', '/tf'],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )

    tf_static_relay = Node(
        package='topic_tools',
        executable='relay',
        name='create3_tf_static_relay',
        arguments=['/robot1_ws/tf_static', '/tf_static'],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )

    # Launch RealSense D455 + HSV color/depth block detector
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_perception, 'launch', 'perception.launch.py')
        ),
        launch_arguments={
            'use_camera': use_camera,
        }.items(),
        condition=IfCondition(launch_perception),
    )

    base_nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_navigation, 'launch', 'online_nav_base.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'use_rviz': use_rviz,
            'cmd_vel_target': '/robot1_ws/cmd_vel',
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
                'use_sim_time': False,
                'use_perception': use_perception,
                'target_color': target_color,
            },
        ],
    )

    return LaunchDescription([
        declare_task_params,
        declare_use_rviz,
        declare_slam_params,
        declare_nav2_params,
        declare_use_perception,
        declare_launch_perception,
        declare_use_camera,
        declare_target_color,
        tf_relay,
        tf_static_relay,
        perception_launch,
        base_nav_launch,
        task3_node,
    ])