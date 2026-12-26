# robot_model_pkg

ROS 2 Jazzy robot model for Gazebo Harmonic. The model uses `gz_ros2_control`
and a `diff_drive_controller` configured for skid-steer motion.

## Install dependencies

On Ubuntu 24.04 with the ROS 2 Jazzy apt repository configured:

```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rosgraph-msgs \
  ros-jazzy-slam-toolbox \
  ros-jazzy-nav2-bringup \
  ros-jazzy-xacro \
  python3-colcon-common-extensions
```

## Build and launch

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_model_pkg robot_xacro.launch.py
```

The launch file starts Gazebo Harmonic with a world that loads the Sensors
system, spawns the robot, and bridges `/clock` and the lidar's `/scan` topic to
ROS 2. Check the scan with `ros2 topic echo /scan` and controller status in
another sourced terminal:

```bash
ros2 control list_controllers
```

The `diff_cont` diff-drive controller accepts stamped
`geometry_msgs/msg/TwistStamped` commands on `/diff_cont/cmd_vel`.
The launch runs `twist_mux` with a navigation input on `/cmd_vel`. The mux
publishes stamped commands to `/diff_cont/cmd_vel`. A joystick is not started
by this package.

The robot launch also starts SLAM Toolbox after the diff-drive controller is
active. Drive the robot around to build a map. Its parameters are in
`config/slam_params.yaml`. To run SLAM Toolbox separately instead, launch
`slam_toolbox/online_async_launch.py` with `use_sim_time:=true` rather than
starting a second SLAM node alongside the robot launch.

The launch starts SLAM Toolbox, Nav2, `twist_mux`, RViz, and the wandering
node. Nav2 sends stamped velocity commands through the Nav2 velocity pipeline
to `/cmd_vel`; `twist_mux` publishes the selected stamped command on
`/diff_cont/cmd_vel`. The wandering node publishes on `/cmd_vel_nav`, so it
passes through the Nav2 smoother and collision monitor.

Nav2 is started with `autostart=true`. After the launch finishes starting,
verify that the nodes are active and that SLAM publishes the map transform:

```bash
ros2 lifecycle get /bt_navigator
ros2 run tf2_ros tf2_echo map base_footprint
```

`/bt_navigator` should report `active [3]`, and the TF command should print a
continuous transform rather than an "Invalid frame ID" message.

The Nav2 lifecycle manager configures and activates the Nav2 nodes. The
`obstacle_avoidance.py` node provides normal obstacle avoidance while no
`/navigate_to_pose` goal is active. Nav2 takes control while a goal is active.

With the launch running, send a goal through RViz's **Nav2 Goal** tool or the
action command:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: map}, pose: {position: {x: 2.575, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"
```
