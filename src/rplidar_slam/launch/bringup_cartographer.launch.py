from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    sadit_share = FindPackageShare('sadit_description')
    xacro_file = PathJoinSubstitution([sadit_share, 'urdf', 'sadit.xacro'])
    robot_description = {'robot_description': Command(['xacro ', xacro_file])}

    slam_share = get_package_share_directory('rplidar_slam')
    cfg_dir = os.path.join(slam_share, 'config')

    rplidar = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_node',
        output='screen',
        parameters=[{
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': 1000000,
            'frame_id': 'lidar_link',      # xacro’daki name ile aynı
            'angle_compensate': True,
        }],
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=[
            '-configuration_directory', cfg_dir,
            '-configuration_basename', 'rplidar.lua',
        ],
        remappings=[('scan', '/scan')],
    )

    # <<< burada isim düzeltildi
    occ_grid = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'resolution': 0.05, 'publish_period_sec': 1.0}],
    )

    return LaunchDescription([rplidar, rsp, cartographer, occ_grid])
