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
The default launch starts Gazebo, the lidar, the diff-drive controller,
and the obstacle-avoidance wandering node. Wandering publishes directly to
`/diff_cont/cmd_vel`. SLAM, Nav2, RViz, twist mux, and joystick support are
disabled or omitted.

The Gazebo launch uses Ogre 1 instead of the Harmonic default Ogre 2 for
more reliable rendering in virtualized or GPU-constrained environments.
This follows the Gazebo Harmonic troubleshooting guidance for systems that
cannot provide the OpenGL requirements of Ogre 2.

SLAM, Nav2, and RViz can be enabled explicitly for later development:

```bash
ros2 launch robot_model_pkg robot_xacro.launch.py \
  enable_slam:=true enable_nav2:=true enable_rviz:=true
```

Their parameters are in `config/slam_params.yaml`, `config/nav2_params.yaml`,
and `config/rover.rviz`. Nav2 must be started with `autostart=true`, and SLAM
must publish the `map -> odom -> base_link` transform before navigation.

```bash
ros2 lifecycle get /bt_navigator
ros2 run tf2_ros tf2_echo map base_footprint
```
