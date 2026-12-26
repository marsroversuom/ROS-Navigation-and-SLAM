from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("robot_model_pkg")
    robot_xacro = PathJoinSubstitution([package_share, "urdf", "robot.xacro"])
    world_file = PathJoinSubstitution([package_share, "worlds", "lidar_world.sdf"])
    controllers_file = PathJoinSubstitution(
        [package_share, "config", "controllers.yaml"]
    )
    slam_params_file = PathJoinSubstitution(
        [package_share, "config", "slam_params.yaml"]
    )
    robot_description = Command(
        ["xacro ", robot_xacro, " controllers_file:=", controllers_file]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "gz_args": [LaunchConfiguration("gz_args"), " ", LaunchConfiguration("world")]
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True}
        ],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_robot",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "robot_model",
            "-x",
            "-2.8",
            "-y",
            "1.1",
            "-z",
            "0.26",
        ],
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        parameters=[{"use_sim_time": True}],
    )

    scan_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="scan_bridge",
        arguments=["/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_cont",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--controller-ros-args",
            "-r /diff_cont/odom:=/odom",
        ],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("slam_toolbox"),
                    "launch",
                    "online_async_launch.py",
                ]
            )
        ),
        launch_arguments={
            "slam_params_file": slam_params_file,
            "use_sim_time": "true",
            "autostart": "true",
        }.items(),
        condition=IfCondition(LaunchConfiguration("enable_slam")),
    )

    nav2_params_file = PathJoinSubstitution(
        [package_share, "config", "nav2_params.yaml"]
    )
    nav2 = ExecuteProcess(
        cmd=[
            "bash",
            "-lc",
            [
                "ros2 launch nav2_bringup navigation_launch.py "
                "use_sim_time:=true params_file:=",
                nav2_params_file,
                " autostart:=true 2>&1 | tee ~/nav2.log",
            ],
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_nav2")),
    )
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[
            PathJoinSubstitution([package_share, "config", "twist_mux.yaml"]),
            {"use_sim_time": True, "use_stamped": True},
        ],
        remappings=[
            ("cmd_vel_out", "/diff_cont/cmd_vel"),
        ],
        condition=IfCondition(LaunchConfiguration("enable_twist_mux")),
    )
    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[
            {"autorepeat_rate": 20.0, "deadzone": 0.05, "use_sim_time": True}
        ],
        condition=IfCondition(LaunchConfiguration("enable_wandering")),
    )
    teleop_joy = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy",
        output="screen",
        parameters=[
            {
                "axis_linear": {"x": 1},
                "axis_angular": {"yaw": 0},
                "scale_linear": {"x": 0.5},
                "scale_angular": {"yaw": 1.0},
                "enable_button": 4,
                "enable_turbo_button": -1,
                "require_enable_button": True,
                "publish_stamped_twist": True,
                "frame_id": "base_link",
                "use_sim_time": True,
            }
        ],
        remappings=[("cmd_vel", "/cmd_vel_joy")],
        condition=IfCondition(LaunchConfiguration("enable_wandering")),
    )
    navigation_fallback = Node(
        package="robot_model_pkg",
        executable="obstacle_avoidance.py",
        name="obstacle_avoidance",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_wandering")),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            PathJoinSubstitution(
                [package_share, "config", "rover.rviz"]
            ),
        ],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_rviz")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value=world_file),
            DeclareLaunchArgument("gz_args", default_value="-r"),
            DeclareLaunchArgument("enable_slam", default_value="true"),
            DeclareLaunchArgument("enable_nav2", default_value="true"),
            DeclareLaunchArgument("enable_twist_mux", default_value="true"),
            DeclareLaunchArgument("enable_wandering", default_value="true"),
            DeclareLaunchArgument("enable_rviz", default_value="true"),
            SetEnvironmentVariable(
                name="GZ_SIM_RESOURCE_PATH",
                value=[
                    EnvironmentVariable(
                        name="GZ_SIM_RESOURCE_PATH", default_value=""
                    ),
                    ":",
                    package_share,
                ],
            ),
            gazebo,
            robot_state_publisher,
            clock_bridge,
            scan_bridge,
            spawn_robot,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_robot,
                    on_exit=[joint_state_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_state_spawner,
                    on_exit=[diff_drive_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=diff_drive_spawner,
                    on_exit=[
                        slam,
                        nav2,
                        twist_mux,
                        joy_node,
                        teleop_joy,
                        navigation_fallback,
                        rviz,
                    ],
                )
            ),
        ]
    )
