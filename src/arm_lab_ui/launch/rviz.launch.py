"""RViz on its own, e.g. to reopen it after its window was closed.

Gives RViz the same robot model parameters arm_moveit_config's moveit.launch.py gives its
RViz, loaded from the team's packages (URDF xacro, SRDF, kinematics.yaml). The arm
simulation (moveit.launch.py) must be running for the MotionPlanning display to work.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _read(package: str, rel: str) -> str:
    with open(os.path.join(get_package_share_directory(package), rel), "r", encoding="utf-8") as f:
        return f.read()


def generate_launch_description() -> LaunchDescription:
    robot_description = {"robot_description": ParameterValue(Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([FindPackageShare("arm_description"), "urdf", "arm.urdf.xacro"]),
        " use_fake_hardware:=true"]), value_type=str)}
    semantic = {"robot_description_semantic": _read(
        "arm_moveit_config", "config/Arm_MoveIt_Assembly.SLDASM.srdf")}
    kinematics = {"robot_description_kinematics": yaml.safe_load(
        _read("arm_moveit_config", "config/kinematics.yaml"))}
    return LaunchDescription([
        DeclareLaunchArgument("rviz_config", default_value=PathJoinSubstitution(
            [FindPackageShare("arm_lab_ui"), "config", "arm.rviz"])),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
             arguments=["-d", LaunchConfiguration("rviz_config")],
             parameters=[robot_description, semantic, kinematics]),
    ])
