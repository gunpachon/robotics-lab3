from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# base frame, end-effector frame
ROBOTS = {
    "rrbot": ("world", "tool_link"),
    "panda": ("world", "panda_link7"),
}

def _launch_setup(context):
    robot = LaunchConfiguration("robot").perform(context)
    base_frame, default_ee_frame = ROBOTS[robot]
    ee_frame = LaunchConfiguration("ee_frame").perform(context) or default_ee_frame

    def number(name):
        return float(LaunchConfiguration(name).perform(context))

    return [
        Node(
            package="lab03",
            executable="line_planner",
            output="screen",
            parameters=[{
                "base_frame": base_frame,
                "ee_frame": ee_frame,
                "cmd_topic": LaunchConfiguration("cmd_topic").perform(context),
                "max_linear_velocity": number("max_linear_velocity"),
                "max_linear_acceleration": number("max_linear_acceleration"),
                "max_angular_velocity": number("max_angular_velocity"),
                "max_angular_acceleration": number("max_angular_acceleration"),
                "num_waypoints": int(LaunchConfiguration("num_waypoints").perform(context)),
                "log_dir": LaunchConfiguration("log_dir").perform(context),
            }],
        ),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="rrbot", choices=list(ROBOTS)),
        DeclareLaunchArgument("ee_frame", default_value=""),
        DeclareLaunchArgument("cmd_topic", default_value="/cartesian_velocity_controller/cmd_vel"),
        DeclareLaunchArgument("max_linear_velocity", default_value="0.2"),
        DeclareLaunchArgument("max_linear_acceleration", default_value="0.1"),
        DeclareLaunchArgument("max_angular_velocity", default_value="0.5"),
        DeclareLaunchArgument("max_angular_acceleration", default_value="0.25"),
        DeclareLaunchArgument("num_waypoints", default_value="50"),
        DeclareLaunchArgument("log_dir", default_value="/home/ubuntu/ros2_ws/logs/lab03"),
        OpaqueFunction(function=_launch_setup),
    ])
