"""config/setup.yaml, the robot's URDF and the files of MoveIt and Nav2 that repeat parts of them agree.

After a change of the robot, the failures name the files and keys that still describe the old one.
"""
import copy
import math
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from mm_bringup import robot_setup

# These tests break the example robot's files on purpose, by their names. They are no use for another robot.
example = pytest.mark.skipif(robot_setup.load()['robot']['urdf']['package'] != 'mujoco_site_testbed', reason='another robot')
MOVEIT_FILES = ('moveit_controllers.yaml', 'joint_limits.yaml', 'kinematics.yaml', 'ompl_planning.yaml')


def load():
    """Return what problems() compares: the setup, the URDF, the SRDF and the other files by name."""
    moveit = Path(get_package_share_directory('mm_moveit_config')) / 'config'
    files = {name: yaml.safe_load((moveit / name).read_text()) for name in MOVEIT_FILES}
    bringup = Path(get_package_share_directory('mm_bringup'))
    files['nav2.yaml'] = yaml.safe_load((bringup / 'config/nav2.yaml').read_text())
    files['stack.rviz'] = yaml.safe_load((bringup / 'rviz/stack.rviz').read_text())
    return {
        'setup': robot_setup.load(),
        'urdf': robot_setup.urdf_text(),
        'srdf': (moveit / 'mobile_manipulator.srdf').read_text(),
        'files': files,
    }


def holds(polygon, point):
    """Whether the point lies inside the polygon."""
    x, y = point
    inside = False
    for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y0 > y) != (y1 > y) and x < (x1 - x0) * (y - y0) / (y1 - y0) + x0:
            inside = not inside
    return inside


def crosses_itself(polygon):
    """Whether two sides that share no corner meet."""
    def side(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    sides = list(zip(polygon, polygon[1:] + polygon[:1]))
    n = len(sides)
    return any(side(*sides[i], sides[j][0]) * side(*sides[i], sides[j][1]) < 0
               and side(*sides[j], sides[i][0]) * side(*sides[j], sides[i][1]) < 0
               for i in range(n) for j in range(i + 2, n) if (j + 1) % n != i)


def chain(joints, base, tip):
    """Return the moving joints from link `base` to link `tip`, or None when they are not connected."""
    by_child = {joint.find('child').get('link'): joint for joint in joints.values()}
    names = []
    while tip != base:
        if tip not in by_child:
            return None
        joint = by_child[tip]
        if joint.get('type') != 'fixed':
            names.insert(0, joint.get('name'))
        tip = joint.find('parent').get('link')
    return names


def problems(setup, urdf, srdf, files):
    """Return one line for every disagreement: `<file>: <key>: <what>`."""
    found = []

    def check(ok, where, what):
        if not ok:
            found.append(f'{where}: {what}')

    robot, arm = setup['robot'], setup['robot']['arm']
    frames, arm_joints, footprint = robot['frames'], arm['joints'], robot['footprint']
    urdf, srdf = ElementTree.fromstring(urdf), ElementTree.fromstring(srdf)
    links = {link.get('name') for link in urdf.findall('link')}
    joints = {joint.get('name'): joint for joint in urdf.findall('joint')}
    moving = [name for name, joint in joints.items() if joint.get('type') != 'fixed']

    check(frames['base'] in links, 'setup.yaml: robot.frames.base', f'the URDF has no link {frames["base"]}')
    payload = robot.get('payload') or {}
    for link in [payload[key] for key in ('link',) if key in payload] + payload.get('touches', []):
        check(link in links, 'setup.yaml: robot.payload', f'the URDF has no link {link}')
    check(set(arm_joints) <= set(moving), 'setup.yaml: robot.arm.joints', 'not all are moving joints of the URDF')
    check(not crosses_itself(footprint) and holds(footprint, (0.0, 0.0)), 'setup.yaml: robot.footprint',
          'not a simple polygon around the base frame')
    low, high = robot['self_crop']['min'], robot['self_crop']['max']
    check(all(low[0] <= x <= high[0] and low[1] <= y <= high[1] for x, y in footprint),
          'setup.yaml: robot.self_crop', 'does not hold the footprint')

    check(srdf.get('name') == urdf.get('name'), 'mobile_manipulator.srdf: robot name', f'is not {urdf.get("name")}')
    group = srdf.find(f"group[@name='{arm['group']}']")
    if group is None:
        return found + [f'mobile_manipulator.srdf: group: there is no {arm["group"]}']
    arm_chain = group.find('chain')
    members = ([joint.get('name') for joint in group.findall('joint')] if arm_chain is None else
               chain(joints, arm_chain.get('base_link'), arm_chain.get('tip_link')))
    check(members == arm_joints, f'mobile_manipulator.srdf: group {arm["group"]}',
          f'has the joints {members}, not those of setup.yaml')
    virtual = srdf.find('virtual_joint')
    check(virtual is not None and (virtual.get('parent_frame'), virtual.get('child_link')) ==
          (frames['map'], frames['base']), 'mobile_manipulator.srdf: virtual_joint',
          f'is not from {frames["map"]} to {frames["base"]}')
    check(virtual is not None and virtual.get('type') != 'fixed', 'mobile_manipulator.srdf: virtual_joint',
          'is fixed: MoveIt would not see the base move')
    poses = {state.get('name'): {joint.get('name'): float(joint.get('value')) for joint in state.findall('joint')}
             for state in srdf.findall('group_state') if state.get('group') == arm['group']}
    check(arm['drive_pose'] in poses, 'setup.yaml: robot.arm.drive_pose',
          f'the SRDF has no pose {arm["drive_pose"]}')
    for pose, values in poses.items():
        where = f'mobile_manipulator.srdf: group_state {pose}'
        check(set(values) == set(arm_joints), where, 'does not set exactly the joints of the arm')
        for name, value in values.items():
            limit = joints[name].find('limit') if name in joints else None
            if limit is not None and joints[name].get('type') == 'revolute':
                check(float(limit.get('lower')) <= value <= float(limit.get('upper')), where,
                      f'{name} is outside its limits')
    for pair in srdf.findall('disable_collisions'):
        for link in (pair.get('link1'), pair.get('link2')):
            check(link in links, 'mobile_manipulator.srdf: disable_collisions', f'the URDF has no link {link}')

    manager = files['moveit_controllers.yaml']['moveit_simple_controller_manager']
    check(arm['controller'] in manager['controller_names'], 'moveit_controllers.yaml: controller_names',
          f'has no {arm["controller"]}')
    check(manager.get(arm['controller'], {}).get('joints') == arm_joints,
          f'moveit_controllers.yaml: {arm["controller"]}.joints', 'not those of setup.yaml')
    limits = set(files['joint_limits.yaml']['joint_limits'])
    check(set(arm_joints) <= limits <= set(moving), 'joint_limits.yaml: joint_limits',
          'lacks a joint of the arm, or has one that the URDF lacks')
    for name in ('kinematics.yaml', 'ompl_planning.yaml'):
        check(arm['group'] in files[name], f'{name}: {arm["group"]}', 'is missing')
    window = files['stack.rviz']['Visualization Manager']
    shown = {display['Topic']['Value'] for display in window['Displays'] if 'Topic' in display}
    for key in ('cloud', 'cropped_cloud'):
        check(robot['topics'][key] in shown, 'stack.rviz: Displays', f'nothing shows {robot["topics"][key]}')
    check(window['Global Options']['Fixed Frame'] == frames['map'], 'stack.rviz: Fixed Frame', f'is not {frames["map"]}')
    check(window['Views']['Current']['Target Frame'] == frames['base'], 'stack.rviz: Target Frame', f'is not {frames["base"]}')
    return found + nav2_problems(robot, files['nav2.yaml'])


def nav2_problems(robot, nav2):
    """Return the disagreements of nav2.yaml."""
    frames, topics = robot['frames'], robot['topics']
    expected = {
        'map_server.frame_id': frames['map'],
        'controller_server.odom_topic': topics['odom'],
        'velocity_smoother.odom_topic': topics['odom'],
        'bt_navigator.odom_topic': topics['odom'],
        'bt_navigator.global_frame': frames['map'],
        'bt_navigator.robot_base_frame': frames['base'],
        'behavior_server.global_frame': frames['map'],
        'behavior_server.local_frame': frames['odom'],
        'behavior_server.robot_base_frame': frames['base'],
        'collision_monitor.base_frame_id': frames['base'],
        'collision_monitor.odom_frame_id': frames['odom'],
        'collision_monitor.cmd_vel_out_topic': topics['cmd_vel'],
        'collision_monitor.lidar.topic': topics['cropped_cloud'],
        'collision_monitor.FootprintApproach.points': robot['footprint'],
    }
    for costmap, frame in (('global_costmap', frames['map']), ('local_costmap', frames['odom'])):
        expected[f'{costmap}.global_frame'] = frame
        expected[f'{costmap}.robot_base_frame'] = frames['base']
        expected[f'{costmap}.obstacle_layer.lidar.topic'] = topics['cropped_cloud']
        expected[f'{costmap}.footprint'] = robot['footprint']
    found = []
    for key, value in expected.items():
        server, *names = key.split('.')
        node = nav2.get(server, {})
        for name in ['ros__parameters'] + names:
            node = node.get(server, node).get(name) if isinstance(node, dict) else None
        if names[-1] in ('footprint', 'points') and node is not None:
            node = yaml.safe_load(node)
        if node != value:
            found.append(f'nav2.yaml: {key}: is {node}, not {value} as in setup.yaml')
    return found


def test_the_files_agree():
    """No file describes another robot than config/setup.yaml."""
    assert problems(**load()) == []


def edit_setup(*path, value):
    """Return a fault: one value of setup.yaml changed."""
    def edit(inputs):
        node = inputs['setup']
        for key in path[:-1]:
            node = node[key]
        node[path[-1]] = value
    return edit


def edit_srdf(old, new):
    """Return a fault: one text of the SRDF replaced."""
    def edit(inputs):
        assert old in inputs['srdf']
        inputs['srdf'] = inputs['srdf'].replace(old, new)
    return edit


def rename_controller(inputs):
    """Give MoveIt a controller of another name."""
    manager = inputs['files']['moveit_controllers.yaml']['moveit_simple_controller_manager']
    manager['controller_names'] = ['other_controller']
    manager['other_controller'] = manager.pop('arm_controller')


def edit_nav2(*path, value):
    """Return a fault: one value of nav2.yaml changed."""
    def edit(inputs):
        node = inputs['files']['nav2.yaml']
        for key in path[:-1]:
            node = node[key]
        assert path[-1] in node
        node[path[-1]] = value
    return edit


FAULTS = [
    (edit_setup('robot', 'frames', 'base', value='base'), 'setup.yaml: robot.frames.base'),
    (edit_setup('robot', 'arm', 'drive_pose', value='tucked'), 'setup.yaml: robot.arm.drive_pose'),
    (edit_setup('robot', 'footprint', value=[[1.0, 1.0], [1.0, 0.5], [0.5, 0.5]]), 'setup.yaml: robot.footprint'),
    (edit_setup('robot', 'footprint', value=[[1, 1], [-1, -1], [1, -1], [-1, 1.5]]), 'setup.yaml: robot.footprint'),
    (edit_setup('robot', 'self_crop', 'max', value=[0.1, 0.1, 2.0]), 'setup.yaml: robot.self_crop'),
    (edit_srdf('<joint name="elbow_joint"', '<joint name="elbow"'), 'mobile_manipulator.srdf: group_state home'),
    (edit_srdf('<robot name="mobile_manipulator"', '<robot name="another"'), 'mobile_manipulator.srdf: robot name'),
    (edit_srdf('type="planar"', 'type="fixed"'), 'mobile_manipulator.srdf: virtual_joint'),
    (edit_srdf('tip_link="tool0"', 'tip_link="wrist_1_link"'), 'mobile_manipulator.srdf: group arm'),
    (edit_srdf('link2="base_link"', 'link2="chassis"'), 'mobile_manipulator.srdf: disable_collisions'),
    (rename_controller, 'moveit_controllers.yaml: controller_names'),
    (edit_nav2('local_costmap', 'local_costmap', 'ros__parameters', 'robot_base_frame', value='base_link'),
     'nav2.yaml: local_costmap.robot_base_frame'),
    (edit_nav2('global_costmap', 'global_costmap', 'ros__parameters', 'footprint', value='[[1, 1], [1, -1], [-1, 0]]'),
     'nav2.yaml: global_costmap.footprint'),
    (lambda inputs: inputs['files']['nav2.yaml'].pop('bt_navigator'), 'nav2.yaml: bt_navigator.global_frame'),
    (edit_setup('robot', 'topics', 'cloud', value='/scan'), 'stack.rviz: Displays'),
]


@example
@pytest.mark.parametrize('fault, where', FAULTS)
def test_a_disagreement_names_the_file_and_the_key(fault, where):
    """Each fault is reported, at its place."""
    inputs = copy.deepcopy(load())
    fault(inputs)
    assert any(line.startswith(where) for line in problems(**inputs)), problems(**inputs)


@example
def test_another_robot_may_have_more_or_less():
    """A gripper beside the arm, and nothing carried, are no disagreement."""
    inputs = copy.deepcopy(load())
    manager = inputs['files']['moveit_controllers.yaml']['moveit_simple_controller_manager']
    manager['controller_names'].append('gripper_controller')
    inputs['files']['joint_limits.yaml']['joint_limits']['front_left_wheel_joint'] = {'has_velocity_limits': False}
    del inputs['setup']['robot']['payload']
    assert problems(**inputs) == []


@example
def test_a_pose_outside_the_limits_is_found():
    """The SRDF's poses are checked against the URDF's limits."""
    inputs = copy.deepcopy(load())
    srdf = ElementTree.fromstring(inputs['srdf'])
    srdf.find("group_state[@name='home']/joint").set('value', str(4 * math.pi))
    inputs['srdf'] = ElementTree.tostring(srdf, encoding='unicode')
    assert any('home: ' in line and 'limits' in line for line in problems(**inputs)), problems(**inputs)


@example
def test_the_example_robot():
    """The poses and the controller are the test bed's."""
    testbed = Path(get_package_share_directory('mujoco_site_testbed'))
    inputs = load()
    arm = inputs['setup']['robot']['arm']
    payload = yaml.safe_load((testbed / 'robot/payload.json').read_text())
    srdf = ElementTree.fromstring(inputs['srdf'])
    for name, values in payload['poses_rad'].items():
        state = srdf.find(f"group_state[@name='{name}']")
        assert [float(joint.get('value')) for joint in state] == pytest.approx(values, abs=1e-4), name
    controllers = yaml.safe_load((testbed / 'config/controllers.yaml').read_text())
    assert controllers[arm['controller']]['ros__parameters']['joints'] == arm['joints']
