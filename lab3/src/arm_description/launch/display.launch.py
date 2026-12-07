import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro

def generate_launch_description():
    pkg = get_package_share_directory('arm_description')
    urdf = os.path.join(pkg, 'urdf', 'arm.urdf.xacro') # edited to reflect the xacro file name change
    rviz_config = os.path.join(pkg, 'rviz', 'arm.rviz')

    robot_desc = xacro.process(urdf) # edited to use xacro.process instead of reading the file directly
    with open(urdf, 'r') as infp:
        robot_desc = xacro.process(infp)

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),
    ])