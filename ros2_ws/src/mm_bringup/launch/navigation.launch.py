"""Nav2 with config/nav2.yaml, and the filter that takes the robot's own points out of the lidar's cloud."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mm_bringup import robot_setup

# Nav2's servers, each with the package that has it, in the order in which the lifecycle manager starts them.
SERVERS = {
    'map_server': 'nav2_map_server',
    'planner_server': 'nav2_planner',
    'controller_server': 'nav2_controller',
    'behavior_server': 'nav2_behaviors',
    'velocity_smoother': 'nav2_velocity_smoother',
    'collision_monitor': 'nav2_collision_monitor',
    'bt_navigator': 'nav2_bt_navigator',
}
PRIMITIVES = 'sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json'


def generate_launch_description():
    """Start the filter and the servers; activate the servers when the robot's clock runs."""
    share = Path(get_package_share_directory('mm_bringup'))
    setup = robot_setup.load()
    robot = setup['robot']
    sim_time = LaunchConfiguration('use_sim_time')
    clock = {'use_sim_time': ParameterValue(sim_time, value_type=bool)}

    extra = {
        'map_server': {'yaml_filename': LaunchConfiguration('map')},
        'planner_server': {
            'Lattice.lattice_filepath': str(Path(get_package_share_directory('nav2_smac_planner')) / PRIMITIVES)},
        'bt_navigator': {'default_nav_to_pose_bt_xml': str(share / 'behavior_trees/navigate_to_pose.xml')},
    }
    remappings = [('cmd_vel', 'cmd_vel_nav')]  # the controller's output and the smoother's input
    servers = [Node(package=package, executable=name, name=name, output='screen',
                    parameters=[str(share / 'config/nav2.yaml'), extra.get(name, {}), clock],
                    remappings=[] if name == 'collision_monitor' else remappings)
               for name, package in SERVERS.items()]

    crop_robot = Node(
        package='mm_bringup', executable='crop_robot', output='screen',
        remappings=[('cloud', robot['topics']['cloud']), ('cropped', robot['topics']['cropped_cloud'])],
        parameters=[clock, {'frame': robot['frames']['base'],
                            **{corner: [float(v) for v in values] for corner, values in robot['self_crop'].items()}}])

    def manager(condition=None):
        return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                    output='screen', condition=condition,
                    parameters=[clock, {'autostart': True, 'node_names': list(SERVERS)}])

    # A costmap that waits for the robot's pose before the simulator's clock runs gives up at once and stays empty; the
    # planner would then plan through walls. So the servers are activated after the first message on /clock.
    first_clock = ExecuteProcess(
        cmd=['ros2', 'topic', 'echo', '--once', '--no-daemon', '/clock', 'rosgraph_msgs/msg/Clock'],
        condition=IfCondition(sim_time))

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=robot_setup.path(setup['world']['map']), description='a map (YAML)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        crop_robot,
        *servers,
        RegisterEventHandler(OnProcessExit(
            target_action=first_clock, on_exit=lambda event, _: [manager()] if event.returncode == 0 else [])),
        first_clock,
        manager(UnlessCondition(sim_time)),
    ])
