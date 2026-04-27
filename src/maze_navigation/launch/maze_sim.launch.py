import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Package directories
    pkg_maze_nav = get_package_share_directory("maze_navigation")
    pkg_robot = get_package_share_directory("yahboom_rosmaster")

    # Path to your custom maze world
    world_file = os.path.join(pkg_maze_nav, "worlds", "simple_maze.world")

    # Path to Robot URDF/XACRO
    xacro_file = os.path.join(pkg_robot, "urdf", "robots", "rosmaster_x3.urdf.xacro")
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 1. Start Gazebo Sim
    gz_sim_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")]
        ),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
    )

    # 2. Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description_raw, "use_sim_time": True}],
    )

    # 3. Spawn the robot
    start_robot_spawner_cmd = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "yahboom_bot",
            "-world", "maze_world",
            "-x", "0.5",
            "-y", "0.5",
            "-z", "0.2",
            "-Y", "1.5708",  # Adds 180 degrees Yaw (rotation on the ground)
        ],
        output="screen",
    )

    # 4. The Bridge (Fixed syntax and directions)
    start_gazebo_ros_bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            #'/model/yahboom_bot/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/model/yahboom_bot/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            
            '/model/yahboom_bot/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        remappings=[
            ('/model/yahboom_bot/ground_truth', '/ground_truth_pose'),
            #('/model/yahboom_bot/imu', '/imu/data'),
            ('/model/yahboom_bot/cmd_vel', '/cmd_vel'),
           
        ],
        output='screen'
    )   

    return LaunchDescription(
        [
            gz_sim_cmd,
            robot_state_publisher,
            start_robot_spawner_cmd,
            start_gazebo_ros_bridge_cmd,
            # Removed the joint_state_broadcaster as the DiffDrive plugin handles states internally
        ]
    )
