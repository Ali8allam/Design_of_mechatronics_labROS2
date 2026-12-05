import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('arm_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    robot_desc = xacro.process_file(
        os.path.join(pkg, 'urdf', 'arm.urdf.xacro')).toxml()

    # 1. Gazebo (-r = start running immediately)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r empty.sdf'}.items())

    # 2. Publish robot_description + TF (uses simulation time)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_desc,
                            'use_sim_time': True}],
               output='screen')

    # 3. Spawn the arm into Gazebo from /robot_description
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'arm'],
                 output='screen')

    # 4. Bridge Gazebo's clock to ROS 2
    clock_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                        output='screen')

    # 5. Controllers (started one after another)
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    arm_ctrl = Node(package='controller_manager', executable='spawner',
                    arguments=['arm_controller'], output='screen')

    # 6. RViz
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(pkg, 'rviz', 'arm.rviz')],
                parameters=[{'use_sim_time': True}], output='screen')

    return LaunchDescription([
        gz_sim, rsp, clock_bridge, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb,
                                           on_exit=[arm_ctrl])),
        rviz,
    ])