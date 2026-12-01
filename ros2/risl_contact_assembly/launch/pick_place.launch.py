"""Run the setpoint pick-and-place from ``config/setpoint.yaml``.

``assembly.launch.py`` with ``setpoint_file`` set: the same driver, gripper,
dry-run default, ``execute:=true`` opt-in, per-step Enter and guards. Every
other ``assembly.launch.py`` argument passes through, ``robot_ip`` included,
which stays required. The cell viewer draws no baseplate here.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Build the setpoint run.

    Returns:
        The included assembly launch with ``setpoint_file`` set.
    """
    share = FindPackageShare("risl_contact_assembly")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "setpoint_file",
                default_value=PathJoinSubstitution([share, "config", "setpoint.yaml"]),
                description="Pick pose, place pose and limits.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([share, "launch", "assembly.launch.py"])
                ),
                launch_arguments={
                    "setpoint_file": LaunchConfiguration("setpoint_file"),
                    "positions_file": "",
                }.items(),
            ),
        ]
    )
