"""MoveIt's move_group for the arm. robot_state_publisher runs elsewhere (simulation.launch.py of mm_bringup)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def move_group(context):
    """Return the node, with the configuration of this package and the URDF of the argument."""
    config = (MoveItConfigsBuilder('mobile_manipulator', package_name='mm_moveit_config')
              .robot_description(file_path=LaunchConfiguration('urdf').perform(context))
              .robot_description_semantic(file_path='config/mobile_manipulator.srdf')
              .robot_description_kinematics(file_path='config/kinematics.yaml')
              .joint_limits(file_path='config/joint_limits.yaml')
              .trajectory_execution(file_path='config/moveit_controllers.yaml')
              .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
              .planning_scene_monitor(publish_robot_description_semantic=True)  # RViz and arm_to read it
              .to_moveit_configs())
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return [Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                 parameters=[config.to_dict(), {'use_sim_time': use_sim_time, 'publish_planning_scene_hz': 10.0}])]


def generate_launch_description():
    """Declare the arguments and start move_group."""
    return LaunchDescription([
        DeclareLaunchArgument('urdf', description='the robot, as a URDF file'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=move_group),
    ])
