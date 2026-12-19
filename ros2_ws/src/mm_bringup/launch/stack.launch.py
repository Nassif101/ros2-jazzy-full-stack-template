"""The whole stack: the example robot in its simulator, Nav2, MoveIt with the known world, and RViz.

The arguments of simulation.launch.py (scenario, seed, real_time_factor, run_dir) and navigation.launch.py (map) work here
too; `ros2 launch mm_bringup stack.launch.py -s` lists them all.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mm_bringup import robot_setup


def payload(robot):
    """Return what the arm carries as parameters of load_scene. ROS has no empty lists, and no whole numbers among others."""
    load = robot.get('payload') or {}
    return {f'payload.{key}': [float(v) for v in value] if key in ('size', 'center') else value
            for key, value in load.items() if value}


def generate_launch_description():
    """Include the parts, each of which also runs by itself."""
    launch = Path(get_package_share_directory('mm_bringup')) / 'launch'
    move_group = Path(get_package_share_directory('mm_moveit_config')) / 'launch/move_group.launch.py'
    setup = robot_setup.load()
    scene = setup['world'].get('scene')
    use_sim_time = LaunchConfiguration('use_sim_time')
    clock = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}

    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='true', description='false: the robot runs elsewhere'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='false for a real robot'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('scene', default_value=robot_setup.path(scene) if scene else 'none',
                              description='the known world for MoveIt, a file of boxes; none: the floor only'),
        IncludeLaunchDescription(str(launch / 'simulation.launch.py'),
                                 condition=IfCondition(LaunchConfiguration('simulation'))),
        IncludeLaunchDescription(str(launch / 'navigation.launch.py'),
                                 launch_arguments={'use_sim_time': use_sim_time}.items()),
        IncludeLaunchDescription(str(move_group), launch_arguments={
            'urdf': robot_setup.path(setup['robot']['urdf']), 'use_sim_time': use_sim_time}.items()),
        Node(package='mm_bringup', executable='load_scene', output='screen', parameters=[
            clock, {'boxes_file': LaunchConfiguration('scene'), 'frame': setup['robot']['frames']['map']},
            payload(setup['robot'])]),
        Node(package='rviz2', executable='rviz2', output='screen', parameters=[clock],
             arguments=['-d', str(launch.parent / 'rviz/stack.rviz')], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
