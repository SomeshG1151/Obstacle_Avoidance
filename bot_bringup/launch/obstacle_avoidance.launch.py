import os
from os import pathsep
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bot_description_dir = get_package_share_directory("bot_description")
    bot_controller_dir  = get_package_share_directory("bot_controller")

    # ─── Arguments ────────────────────────────────────────────────────────────
    world_name_arg = DeclareLaunchArgument(
        "world_name",
        default_value="obstacle_world",
        description="World SDF filename (without .world extension)",
    )

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(
            bot_description_dir, "urdf", "bot.urdf.xacro"
        ),
        description="Absolute path to robot URDF xacro file",
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz2 alongside Gazebo",
    )

    # ─── Gazebo world path ────────────────────────────────────────────────────
    world_path = PathJoinSubstitution([
        bot_description_dir,
        "worlds",
        PythonExpression(
            expression=["'", LaunchConfiguration("world_name"), "'", " + '.world'"]
        ),
    ])

    # ─── GZ_SIM_RESOURCE_PATH (so Gazebo finds models) ───────────────────────
    model_path = str(Path(bot_description_dir).parent.resolve())
    model_path += pathsep + os.path.join(bot_description_dir, "models")

    gz_resource_path = SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", model_path)

    # ─── Robot description (xacro → URDF string) ─────────────────────────────
    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model"), " is_sim:=True"]),
        value_type=str,
    )

    # ─── Nodes ────────────────────────────────────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True}
        ],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch"
            ),
            "/gz_sim.launch.py",
        ]),
        launch_arguments={
            "gz_args": PythonExpression(["'", world_path, " -v 4 -r'"])
        }.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "robot_description",
            "-name",  "bot",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.15",
            "-R", "0.0",
            "-P", "0.0",
            "-Y", "0.0",
        ],
    )

    # ROS ↔ Gazebo bridge: clock + scan topic
    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        ],
        output="screen",
    )

    # ros2_control spawners
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
        ],
    )

    wheel_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "wheel_controller",
            "--controller-manager", "/controller_manager",
        ],
    )

    # ─── Obstacle Avoidance Node ──────────────────────────────────────────────
    obstacle_avoidance_node = Node(
        package="bot_script",
        executable="obstacle_avoidance",
        name="obstacle_avoidance_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # ─── RViz2 ───────────────────────────────────────────────────────────────
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=[
            "-d",
            os.path.join(bot_description_dir, "rviz", "display.rviz"),
        ],
        parameters=[{"use_sim_time": True}],
        condition=None,   # always on — toggle via use_rviz_arg if desired
        output="screen",
    )

    # ─── Launch Description ───────────────────────────────────────────────────
    return LaunchDescription([
        world_name_arg,
        model_arg,
        use_rviz_arg,
        gz_resource_path,
        robot_state_publisher,
        gazebo,
        spawn_robot,
        gz_ros2_bridge,
        joint_state_broadcaster,
        wheel_controller,
        obstacle_avoidance_node,
        rviz_node,
    ])
