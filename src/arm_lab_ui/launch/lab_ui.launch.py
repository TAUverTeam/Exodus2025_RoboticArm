"""Start the arm lab UI (backend + web UI, port 5871 by default).

The arm itself is started from the UI (System tab), or automatically with
``autostart:=arm_sim``.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value=EnvironmentVariable("LAB_UI_PORT", default_value="5871")),
        DeclareLaunchArgument("autostart", default_value=EnvironmentVariable("LAB_UI_AUTOSTART", default_value=""),
                              description="Comma-separated launch profiles to start, e.g. arm_sim"),
        SetEnvironmentVariable("LAB_UI_PORT", LaunchConfiguration("port")),
        SetEnvironmentVariable("LAB_UI_AUTOSTART", LaunchConfiguration("autostart")),
        Node(
            package="arm_lab_ui",
            executable="lab_ui",
            name="arm_lab_ui",
            output="screen",
        ),
    ])
