import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # 1. Setup paths
    pkg_path = get_package_share_directory('yahboom_rosmaster')
    xacro_file = os.path.join(pkg_path, 'urdf', 'robots', 'rosmaster_x3.urdf.xacro')

    # 2. Process XACRO to URDF string
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 3. Robot State Publisher (Required for the spawner to find the model)
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw, 'use_sim_time': True}]
    )

    # 4. Gazebo Sim (Harmonic) - Loading an empty world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )

    # 5. Spawn Entity (Using the new 'create' executable for Gazebo Harmonic)
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'yahboom_bot'],
        output='screen'
    )

    return LaunchDescription([
        node_robot_state_publisher,
        gazebo,
        spawn_entity
    ])
