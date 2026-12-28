"""Show the URDF in RViz with ROS 2 (tested with Jazzy). No package build needed:

    ros2 launch robot_description/view_urdf.launch.py
    ros2 launch robot_description/view_urdf.launch.py pose:=crouch rviz:=false
"""
import json
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
JOINTS = [f'{side}_{axis}_joint' for side in ('left', 'right') for axis in ('hip', 'knee', 'wheel')]


def nodes(context):
    pose = json.loads((HERE.parent/'design.json').read_text())['poses'][LaunchConfiguration('pose').perform(context)]
    urdf = (HERE/'urdf/MiniTRON6.urdf').read_text().replace('filename="../', f'filename="file://{HERE}/')
    message = json.dumps({'header': {'stamp': 'now'}, 'name': JOINTS, 'position': [float(q) for q in pose]*2})
    return [Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': urdf}]),
            ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--rate', '10', '/joint_states', 'sensor_msgs/msg/JointState', message], output='log'),
            Node(package='rviz2', executable='rviz2', arguments=['-d', str(HERE/'config/view.rviz')], condition=IfCondition(LaunchConfiguration('rviz')))]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('pose', default_value='stand', choices=['stand', 'crouch', 'extend']),
                              DeclareLaunchArgument('rviz', default_value='true'), OpaqueFunction(function=nodes)])
