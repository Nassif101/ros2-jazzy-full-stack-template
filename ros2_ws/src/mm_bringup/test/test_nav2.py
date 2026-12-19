"""What config/nav2.yaml has to keep beside what test_setup.py compares."""
import math
import xml.etree.ElementTree as ElementTree
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from mm_bringup import robot_setup
from test_setup import holds

SHARE = Path(get_package_share_directory('mm_bringup'))
ROBOT = robot_setup.load()['robot']
FILE = yaml.safe_load((SHARE / 'config/nav2.yaml').read_text())
NAV2 = {name: node.get(name, node)['ros__parameters'] for name, node in FILE.items()}
COSTMAPS = [NAV2['global_costmap'], NAV2['local_costmap']]


def servers():
    """Return the servers that the launch file starts."""
    spec = spec_from_file_location('navigation', SHARE / 'launch/navigation.launch.py')
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.SERVERS


def zone(name):
    """Return a zone of the collision monitor as (x min, y min, x max, y max). The zones are rectangles."""
    corners = yaml.safe_load(NAV2['collision_monitor'][name]['points'])
    xs, ys = sorted({x for x, _ in corners}), sorted({y for _, y in corners})
    assert len(corners) == 4 and len(xs) == len(ys) == 2
    return xs[0], ys[0], xs[1], ys[1]


def spare(outer, inner):
    """Return the least distance from a side of the inner rectangle to the outer one's."""
    return min(inner[0] - outer[0], inner[1] - outer[1], outer[2] - inner[2], outer[3] - inner[3])


def test_every_server_has_its_parameters():
    """The file has a block for each server, and none that nothing reads."""
    assert set(FILE) == set(servers()) | {'global_costmap', 'local_costmap'}


def test_the_velocity_goes_through_the_smoother_and_the_monitor():
    """The controller's velocity reaches the base only through the collision monitor."""
    monitor = NAV2['collision_monitor']
    assert monitor['cmd_vel_in_topic'] == 'cmd_vel_smoothed'  # the smoother's output; the launch file does the rest
    assert monitor['cmd_vel_out_topic'] == ROBOT['topics']['cmd_vel']
    stamped = [NAV2[name]['enable_stamped_cmd_vel']
               for name in ('controller_server', 'velocity_smoother', 'collision_monitor', 'behavior_server')]
    assert len(set(stamped)) == 1, 'all with a stamp, or none'


def test_a_turn_in_place_can_start():
    """The controller's first command moves the base, which starts to turn at about 0.07 rad/s; the smoother lets it by."""
    controller, smoother = NAV2['controller_server'], NAV2['velocity_smoother']
    first = controller['FollowPath']['max_angular_accel'] / controller['controller_frequency']
    assert first > 0.1
    assert controller['FollowPath']['rotate_to_heading_angular_vel'] <= smoother['max_velocity'][2]


def padded_footprint():
    """Return what the planner and the controller keep clear of obstacles. Nav2 moves every corner away from the axes."""
    paddings = {costmap['footprint_padding'] for costmap in COSTMAPS}
    assert len(paddings) == 1
    padding = paddings.pop()
    return [[x + math.copysign(padding, x), y + math.copysign(padding, y)] for x, y in ROBOT['footprint']]


def test_the_planner_stays_out_of_places_where_the_monitor_stops():
    """Where the planner may lead the robot, the stop zone is free: the robot could not leave by itself."""
    assert {'StopZone', 'FootprintApproach'} <= set(NAV2['collision_monitor']['polygons'])
    x0, y0, x1, y1 = zone('StopZone')
    assert all(holds(padded_footprint(), corner) for corner in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)))
    # The approach check stops the robot too: it has to use the footprint itself, not the costmap's padded one.
    assert 'footprint_topic' not in NAV2['collision_monitor']['FootprintApproach']


def test_the_costmaps_inflate_by_more_than_the_robot():
    """The planner sees the cost rise before a corner touches; both costmaps agree."""
    reach = max(math.hypot(x, y) for x, y in padded_footprint())
    radii = [costmap['inflation_layer']['inflation_radius'] for costmap in COSTMAPS]
    assert radii[0] == radii[1] > reach
    for costmap in COSTMAPS:
        assert 'robot_radius' not in costmap
        assert costmap['plugins'][-2:] == ['obstacle_layer', 'inflation_layer']


def test_the_zones_reach_beyond_the_crop_box():
    """An obstacle in the crop box is invisible: the robot has to stop before."""
    low, high = ROBOT['self_crop']['min'], ROBOT['self_crop']['max']
    assert spare(zone('StopZone'), (*low[:2], *high[:2])) > 0.0999
    assert spare(zone('SlowdownZone'), zone('StopZone')) > 0.0


def test_the_planners_steps_fit_the_map():
    """The motion primitives that Nav2 installs are for cells of 0.05 m."""
    world_map = yaml.safe_load(Path(robot_setup.path(robot_setup.load()['world']['map'])).read_text())
    assert NAV2['planner_server']['Lattice']['plugin'] == 'nav2_smac_planner::SmacPlannerLattice'
    assert world_map['resolution'] == pytest.approx(0.05)
    assert NAV2['global_costmap']['resolution'] == pytest.approx(0.05)


def test_the_behavior_tree_uses_what_is_there():
    """The tree has only Nav2's own nodes, and asks for no plugin and no behavior that is not configured."""
    tree = ElementTree.parse(SHARE / 'behavior_trees/navigate_to_pose.xml').getroot().find('BehaviorTree')
    known = ElementTree.parse(Path(get_package_share_directory('nav2_behavior_tree')) / 'nav2_tree_nodes.xml')
    names = {node.get('ID') for node in known.iter() if node.get('ID')}
    names |= {'Fallback', 'Inverter', 'ReactiveFallback', 'ReactiveSequence', 'Sequence'}  # BehaviorTree.CPP's
    used = {node.tag for node in tree.iter()} - {'BehaviorTree'}
    assert used <= names, used - names
    assert not used & {'Spin', 'BackUp', 'DriveOnHeading'}
    assert tree.find('.//ComputePathToPose').get('planner_id') in NAV2['planner_server']['planner_plugins']
    assert tree.find('.//FollowPath').get('controller_id') in NAV2['controller_server']['controller_plugins']


def test_the_launch_file_sets_the_clock():
    """The launch argument use_sim_time reaches every server: the file does not set it."""
    assert not [name for name, parameters in NAV2.items() if 'use_sim_time' in parameters]
