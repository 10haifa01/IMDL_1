import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    pkg_robot_description = get_package_share_directory('robot_description')
    pkg_realsense = get_package_share_directory('realsense2_camera')
    xacro_file = os.path.join(pkg_robot_description, 'urdf', 'create3_sensors.urdf.xacro')

    use_camera = LaunchConfiguration('use_camera')
    declare_use_camera = DeclareLaunchArgument(
        'use_camera',
        default_value='false',
        description='Launch Intel RealSense D455 driver when true'
    )

    # Process URDF for physical hardware execution (sim:=false)
    robot_description_config = xacro.process_file(xacro_file, mappings={'sim': 'false'}).toxml()
    robot_description_param = ParameterValue(robot_description_config, value_type=str)

    # 1. Robot State Publisher (static TFs from URDF + dynamic TFs from /joint_states)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_param,
            'use_sim_time': False
        }]
    )

    # 2. LiDAR Driver
    lidar_driver_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': 460800,
            'frame_id': 'lidar_link',
            'angle_compensate': True,
        }],
        remappings=[('scan', '/scan')]
    )

    # 3. Intel RealSense D455 Camera Driver (disabled unless use_camera:=true)
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_realsense, 'launch', 'rs_launch.py')
        ),
        condition=IfCondition(use_camera),
        launch_arguments={
            'camera_name': 'camera',
            'camera_namespace': '',
            'publish_tf': 'true',
            'align_depth.enable': 'true',
        }.items()
    )

    # 4. Joint State Publisher (keeps URDF arm links published in TF)
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': False}]
    )

    return LaunchDescription([
        declare_use_camera,
        robot_state_publisher_node,
        lidar_driver_node,
        realsense_launch,
        joint_state_publisher_node,
    ])