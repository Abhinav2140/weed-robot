import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('weed_robot_description')
    ros_gz = get_package_share_directory('ros_gz_sim')
    worlds = os.path.join(pkg, 'worlds')
    robot = xacro.process_file(
        os.path.join(pkg, 'urdf', 'weed_robot.urdf.xacro')).toxml()

    return LaunchDescription([
        # Choose the world with world:=field.sdf or world:=test.sdf
        DeclareLaunchArgument('world', default_value='field.sdf'),
        # 1. Start Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r ', worlds, '/', LaunchConfiguration('world')]}.items()),
        # 2. Publish the robot model
        Node(package='robot_state_publisher',
             executable='robot_state_publisher',
             parameters=[{'robot_description': robot, 'use_sim_time': True}]),
        # 3. Put the robot into Gazebo
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description',
                        '-name', 'weed_robot', '-z', '0.12']),
        # 4. Pass messages between ROS and Gazebo ( ] = to Gazebo, [ = to ROS )
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=[
                 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                 '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                 '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                 '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                 '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                 '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                 '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                 '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']),
    ])
