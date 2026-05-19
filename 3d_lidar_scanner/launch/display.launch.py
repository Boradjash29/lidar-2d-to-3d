from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

import os
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('3d_lidar_scanner')
    urdf_file = os.path.join(pkg_share, 'description', 'laser_scanner.urdf.xacro')

    # Process xacro → URDF string
    robot_description_config = xacro.process_file(urdf_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # --- robot_state_publisher ---
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}]
    )

    # --- joint_state_publisher_gui (lets you manually move the servo slider) ---
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        parameters=[robot_description]
    )

    # --- scan_to_cloud node ---
    scan_to_cloud = Node(
        package='3d_lidar_scanner',
        executable='scan_to_cloud.py',
        name='assemble_3d_cloud',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # --- RViz2  (config.rviz is installed at share/3d_lidar_scanner/config.rviz) ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(pkg_share, 'config.rviz')]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),
        robot_state_publisher,
        joint_state_publisher_gui,
        scan_to_cloud,
        rviz_node,
    ])
