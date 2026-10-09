"""rrbot with the stand-in Cartesian velocity controller and the line planner.

Starts the rrbot mock hardware with forward_position_controller (which forwards
joint velocities), the stand-in controller and line_planner. Replace the stand-in
with the real Part 2 controller once it is ready.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rrbot = get_package_share_directory("rrbot")
    robot_description = xacro.process_file(
        os.path.join(rrbot, "urdf", "rrbot.urdf.xacro")).toxml()
    controllers = os.path.join(rrbot, "config", "rrbot_controllers.yaml")

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controllers],
        output="both",
        remappings=[("~/robot_description", "/robot_description")],
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "publish_frequency": 200.0}],
    )
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )
    velocity_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["forward_position_controller", "--controller-manager", "/controller_manager"],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", os.path.join(rrbot, "config", "rrbot.rviz")],
        condition=IfCondition(LaunchConfiguration("gui")),
    )
    standin = Node(
        package="lab03",
        executable="standin_controller",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "ee_frame": "tool_link",
            # rrbot moves in the x-z plane only: track x and z, leave y and orientation free
            "kp": [2.0] * 6,
            "dof_mask": [1.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            "home_q": [0.5, 1.0],
        }],
    )
    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("lab03"), "launch", "line_planner.launch.py")),
        launch_arguments={"robot": "rrbot"}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        control_node,
        robot_state_publisher,
        joint_state_broadcaster,
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[velocity_controller, rviz, standin])),
        planner,
    ])
