"""ros2_control + MoveIt 2 execution stack for the ABB IRB1520ID camera scan.

    ros2 launch abb_irb1520id/camera_scan/ros2/launch/scan_sim.launch.py gen_dir:=<run>/generated [rviz:=true]

Hardware is selected by the <ros2_control> tag of gen_dir/abb_camera.urdf:
  abb_mujoco_hardware/MujocoSystem  (default, mj_step physics)  |  mock_components/GenericSystem (kinematic)
For a real ABB robot, keep this launch, MoveIt config and controllers, and replace that plugin with the
ABB driver (abb_ros2 / EGM) — see camera_scan/README_VI.md.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    gen = Path(LaunchConfiguration('gen_dir').perform(context)).resolve()
    urdf = (gen / 'abb_camera.urdf').read_text()
    moveit = str(gen / 'moveit_params.yaml')
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='abb_scan_robot_state_publisher', output='log',
             parameters=[{'robot_description': urdf}]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[str(gen / 'ros2_controllers.yaml')],
             remappings=[('~/robot_description', '/robot_description')]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager']),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager']),
        Node(package='moveit_ros_move_group', executable='move_group', output='log',
             parameters=[moveit, {'publish_planning_scene': True}],
             condition=IfCondition(LaunchConfiguration('move_group'))),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', str(Path(__file__).resolve().parents[2] / 'config/scan.rviz')],
             parameters=[moveit], condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gen_dir', description='run directory /generated with URDF, SRDF, params'),
        DeclareLaunchArgument('move_group', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=setup),
    ])
