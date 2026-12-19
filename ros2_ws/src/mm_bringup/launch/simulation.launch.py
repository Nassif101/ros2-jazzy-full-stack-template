"""The example robot in its simulator, mujoco-site-testbed. The only file here that knows the simulator.

Another simulator, or the drivers of a real robot, take its place when they offer the same (names: config/setup.yaml):
- TF from map to odom and from odom to the base frame, and nav_msgs/Odometry on /odom;
- robot_state_publisher with the URDF, and all moving joints on /joint_states;
- the lidar's sensor_msgs/PointCloud2;
- a base that drives as geometry_msgs/Twist on /cmd_vel says, and stops when nothing comes;
- ros2_control's joint trajectory controller for the arm;
- a simulator also the time, on /clock.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

ARGUMENTS = {
    'scenario': ('v2_open_yard_nav', "where the robot starts, and what stands in its way: the test bed's catalog"),
    'seed': ('1', "the noise's seed"),
    'real_time_factor': ('1.0', 'the speed of the simulation'),
    'run_dir': ('', "a directory for the run's ground truth (plant_truth.json: contacts, clearances)"),
}


def generate_launch_description():
    """Start the test bed with the arm's controller, without its RViz."""
    arguments = {name: LaunchConfiguration(name) for name in ARGUMENTS}
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=text)
          for name, (default, text) in ARGUMENTS.items()),
        # In a group, or rviz:=false would hold for what is launched after it too.
        GroupAction([IncludeLaunchDescription(
            [FindPackageShare('mujoco_site_testbed'), '/launch/testbed.launch.py'],
            launch_arguments={**arguments, 'arm_control': 'true', 'rviz': 'false'}.items())]),
    ])
