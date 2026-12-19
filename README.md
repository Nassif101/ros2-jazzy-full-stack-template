# ros2-jazzy-full-stack-template

A starting point for a mobile manipulator with ROS 2 Jazzy: a dev container, Nav2 and MoveIt 2 configured for one
robot, and a simulated robot to try them on.

![The robot drives around a pallet that its map lacks, turns the panel it carries upright and back, and returns](docs/stack.webp)

*RViz at four times the real speed. The map does not have the pallet; the lidar (orange points) finds it, Nav2 plans
the green path around its cost field, and MoveIt turns the panel upright and back before the robot returns.*

Clone it, open the container, and a robot drives and moves its arm. Then replace the robot by yours: one file
describes it, and a test names everything that still describes the old one.

## What is in it

- **A dev container** with ROS 2 Jazzy, Nav2, MoveIt 2, ros2_control and Gazebo, native on Apple Silicon and on
  x86-64. RViz and other windows show in the browser.
- **Nav2** for a differential drive with a footprint that is not round: Smac Lattice, Regulated Pure Pursuit, costmaps
  from a 3D lidar, and the collision monitor as the last word on the velocity
  ([nav2.yaml](ros2_ws/src/mm_bringup/config/nav2.yaml)).
- **MoveIt 2** for the arm: named poses, the known world as collision objects, and the carried load attached to the
  hand ([mm_moveit_config](ros2_ws/src/mm_moveit_config)).
- **Three small programs** where the stock nodes leave a gap: `crop_robot` takes the robot's own points out of the
  lidar's cloud, `load_scene` gives MoveIt the known world, `arm_to` moves the arm to a named pose.
- **Tests** that keep the configuration files consistent, and one that drives the whole stack. CI builds the container
  and runs them in it, on both architectures.

```mermaid
flowchart LR
  subgraph robot["the robot, or its simulator (simulation.launch.py)"]
    lidar & odometry & base & arm["arm controller"]
  end
  lidar -- /livox/lidar --> crop_robot -- /points_cropped --> costmaps & monitor
  odometry -- "/odom, TF" --> nav
  subgraph nav["Nav2 (navigation.launch.py)"]
    costmaps --> planner["planner, controller"] --> smoother["velocity smoother"] --> monitor["collision monitor"]
  end
  monitor -- /cmd_vel --> base
  goal(["goal"]) -- navigate_to_pose --> planner
  subgraph moveit["MoveIt (move_group.launch.py)"]
    move_group
  end
  load_scene -- "boxes, floor, load" --> move_group
  arm_to -- move_action --> move_group -- follow_joint_trajectory --> arm
```

The example robot is a base with four wheels and a six-joint arm that carries a panel of 1.2 x 1.2 m on a construction
site. It comes from [mujoco-site-testbed](https://github.com/Nassif101/mujoco-site-testbed), with the simulator, the
map and the scenarios.

## Quick start

You need Docker (Docker Desktop on macOS and Windows) and about 12 GB of disk. On Windows, clone inside WSL2.

```bash
git clone https://github.com/Nassif101/ros2-jazzy-full-stack-template.git && cd ros2-jazzy-full-stack-template
```

With VS Code and its Dev Containers extension: *Reopen in Container*. Without:

```bash
cd .devcontainer
docker compose build       # on Linux, when your user id is not 1000: USER_UID=$(id -u) USER_GID=$(id -g) docker compose build
docker compose up -d
docker compose exec ros bash .devcontainer/post-create.sh   # fetches the simulator and the packages' dependencies
docker compose exec ros bash
```

In the container:

```bash
cb        # builds the workspace and sources it
novnc     # starts the desktop and prints its address; open it in your browser
ros2 launch mm_bringup stack.launch.py scenario:=v2_unknown_pallet_nav
```

RViz opens on the desktop. Send the robot somewhere with *2D Goal Pose*. Or from a second shell in the container:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 4.0, y: -5.5}, orientation: {w: 1.0}}}}"
ros2 run mm_bringup arm_to vertical_carry   # the panel upright
ros2 run mm_bringup arm_to carry            # and back: the pose in which the robot drives
```

`real_time_factor:=0.5` slows the simulation down for a slow host. The scenarios come from the [test
bed](https://github.com/Nassif101/mujoco-site-testbed#scenarios). These work with the configuration here:

| `scenario:=` | |
|---|---|
| `v2_open_yard_nav` | nothing in the way |
| `v2_unknown_pallet_nav`, `v2_low_beam_123_nav`, `tilt_fixture_nav`, `gap_turn_nav` | obstacles that the map lacks, with a way around them |
| `v2_worker_crossing_nav`, `v2_worker_stops_in_lane_nav` | a worker who crosses the lane, or stops in it |

In the others the way leads through a passage that is narrower than the panel: the arm would have to tilt it on the
way.

## The container

| | |
|---|---|
| `cb [arguments of colcon build]` | builds the workspace; `BUILD_TYPE=Debug cb` for the debugger, `cb --parallel-workers 1` with little memory |
| `novnc` | starts the desktop, at <http://localhost:6080/vnc.html?autoconnect=1&resize=scale> |

- Add [docker-compose.nvidia.yml](.devcontainer/docker-compose.nvidia.yml) for an NVIDIA GPU, or
  [docker-compose.wslg.yml](.devcontainer/docker-compose.wslg.yml) to get the windows on the Windows 11 desktop: in
  `devcontainer.json`, or with `docker compose -f docker-compose.yml -f docker-compose.wslg.yml up -d`.
- `build`, `install` and `log` are Docker volumes, because a folder shared with macOS or Windows is slow. They look
  empty on the host.
- All processes have to use the same DDS. The container sets Cyclone DDS; set `RMW_IMPLEMENTATION` likewise on a robot
  that talks to it.
- The desktop has no password, so its port is open to your own machine only. When something else has port 6080, set
  `NOVNC_PORT` to another one before `docker compose up`.
- A dependency of a package of yours belongs in its `package.xml`; `.devcontainer/post-create.sh` installs it.

## Use your own robot

1. Give the project a name of its own: `name` in [docker-compose.yml](.devcontainer/docker-compose.yml). Two projects
   of the same name would share their container and what they have built.
2. Put your robot's description package, and whatever drives or simulates it, into `ros2_ws/src`, by hand or in
   [example.repos](example.repos). To do without the test bed, take it out there and out of mm_bringup's
   `package.xml`, and delete its folder; the tests that need it then no longer run.
3. Describe the robot in [setup.yaml](ros2_ws/src/mm_bringup/config/setup.yaml): its URDF, frames, topics, the arm's
   joints and controller, the footprint, what it carries, the map.
4. Run the tests. They compare that file with the URDF and with the files of Nav2, MoveIt and RViz, and name each
   place that disagrees:

   ```bash
   cd $ROS_WS && colcon test --packages-select mm_bringup mm_moveit_config --ctest-args -LE stack
   colcon test-result --verbose
   ```

   ```
   nav2.yaml: local_costmap.robot_base_frame: is base_footprint, not base_link as in setup.yaml
   mobile_manipulator.srdf: group_state home: does not set exactly the joints of the arm
   ```

5. Make a new [SRDF](ros2_ws/src/mm_moveit_config/config/mobile_manipulator.srdf) with the MoveIt Setup Assistant
   (`ros2 launch moveit_setup_assistant setup_assistant.launch.py`), and set the speeds, accelerations and tolerances
   in `nav2.yaml` and [joint_limits.yaml](ros2_ws/src/mm_moveit_config/config/joint_limits.yaml).
6. Set the box around the robot that `crop_robot` empties (`self_crop`): a little more than the footprint, and as high
   as the lidar sees the robot (RViz shows the raw cloud; arm in its drive pose, nothing near). Nothing is seen inside
   the box, so the collision monitor's stop zone has to reach 0.1 m farther, and the costmaps' padded footprint
   farther still. The tests check that.

**Another simulator, or the real robot.** Only
[simulation.launch.py](ros2_ws/src/mm_bringup/launch/simulation.launch.py) knows the simulator. It starts with the
list of what a replacement has to offer. With a robot that runs elsewhere:

```bash
ros2 launch mm_bringup stack.launch.py simulation:=false use_sim_time:=false map:=/path/to/map.yaml scene:=none
```

`scene` is the known world for MoveIt, in the format of the test bed's
[boxes.yaml](https://github.com/Nassif101/mujoco-site-testbed/blob/main/data/sites/construction_site_v2/boxes.yaml);
with `none` there is only the floor.

That robot and the container find each other only in the same network. On a Linux host, put `network_mode: host` in
place of `ports` in `docker-compose.yml`, and `NOVNC_LISTEN: 127.0.0.1` under `environment`, or the desktop, which has
no password, is open to that network too. With Docker Desktop, ROS's discovery does not get through to a robot.

**Localization.** The simulator publishes where the robot really is. A real robot needs something that publishes the
transform from `map` to `odom`: AMCL, or SLAM Toolbox, which the container has.

## Tests

`colcon test` without `--ctest-args` also runs the whole stack, for some minutes: the robot drives around the unmapped
pallet, turns the panel upright and back, and returns, and the simulator's own record must show no contact. By hand:
`ros2_ws/src/mm_bringup/test/test_stack.sh v2_open_yard_nav`.

## Limits

- **Drive only with the arm in its drive pose.** The footprint and the box of `crop_robot` are fixed. In another pose
  the robot takes its own arm for an obstacle, or does not know how far it reaches.
  [nav2-hull-footprint](https://github.com/Nassif101/nav2-hull-footprint) makes the footprint follow the arm; the box
  would have to follow too.
- While the arm moves, the lidar sees it beside the box, and the costmaps keep these points. Nav2 clears them when
  they stand in its way: it fails once, clears the costmaps, and drives on.
- Nav2 and MoveIt do not know of each other. For base and arm in one motion see
  [wholebody-motion-planner](https://github.com/Nassif101/wholebody-motion-planner).
- The robot does not turn in place or back up to free itself. It waits, because it carries something large.
- When there is no way to the goal, Nav2 mostly says so. But its recovery also clears from the costmap what the lidar
  saw and does not see from here: then the robot may drive to and fro between two ways that are both closed. Cancel
  the goal.
- Checked on an Apple M4 with Docker Desktop, and by CI on x86-64 and arm64 Linux. The overlays for NVIDIA and WSLg
  have not been run with this repository.

## License and credits

- Apache-2.0, © 2026 Mohamad Nassif.
- The behavior tree is derived from one of [Nav2](https://github.com/ros-navigation/navigation2)'s (Apache-2.0).
- The container installs its packages from Ubuntu and ROS, under their own licenses.
