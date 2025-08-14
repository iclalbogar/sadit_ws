# sadit_controller/launch/sadit.launch.py

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():

    # --- 1. Gerekli Dosya Yollarını ve URDF'i Tanımla ---
    pkg_sadit_description = get_package_share_directory('sadit_description')
    
    world_file = os.path.join(pkg_sadit_description, 'world', 'sadit.world')
    xacro_file = os.path.join(pkg_sadit_description, 'urdf', 'sadit.xacro')
    
    robot_description_config = xacro.process_file(xacro_file)
    robot_urdf = robot_description_config.toxml()
    robot_description = {'robot_description': robot_urdf}

    # --- 2. Her Şeyi Doğrudan Terminal Komutu Olarak Tanımla ---

    # Gazebo Server'ı başlat
    gzserver = ExecuteProcess(
        cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so', world_file],
        output='screen',
    )
    
    # Gazebo Client'ı (Arayüz) başlat
    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen'
    )

    # Robot State Publisher'ı başlat
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )
    
    # Robotu Gazebo'ya ekle
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'sadit'],
        output='screen'
    )
    
    # Kontrolcüleri yükle
    # Not: Controller Manager'ı biz başlatmıyoruz, Gazebo eklentisi kendi içinde başlatıyor.
    spawn_joint_state_broadcaster = ExecuteProcess(
        cmd=['ros2', 'run', 'controller_manager', 'spawner', 'joint_broad'],
        shell=True,
        output='screen',
    )

    spawn_diff_drive_controller = ExecuteProcess(
        cmd=['ros2', 'run', 'controller_manager', 'spawner', 'diff_cont'],
        shell=True,
        output='screen',
    )
    
    # Klavye kontrolcüsünü, manuel olarak çalıştırdığımızdaki gibi başlat
    teleop_keyboard = ExecuteProcess(
        cmd=[
            'xterm', '-e', 'ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard',
            '--ros-args', '-r', '/cmd_vel:=/diff_cont/cmd_vel_unstamped'
        ],
        shell=True,
        output='screen'
    )
    
    # --- 3. Her Şeyi Başlat ---
    return LaunchDescription([
        gzserver,
        gzclient,
        robot_state_publisher_node,
        spawn_entity,
        spawn_joint_state_broadcaster,
        spawn_diff_drive_controller,
        teleop_keyboard,
    ])
