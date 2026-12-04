"""Print the robot's current TCP pose as a setpoint YAML entry. Read only.

    read_tcp_pose --robot-ip <address> [--name pick]

The only connection is ur_rtde's ``RTDEReceiveInterface``, which subscribes to
the controller's state stream (RTDE, port 30004) and has no command of any
kind: nothing here imports ``rtde_control``, opens the dashboard or script
ports, or writes an RTDE input. Install it with ``pip install ur_rtde``.

The pose is the controller's ``actual_TCP_pose`` in the pendant's Base feature,
which is the ``base`` frame. With the pendant TCP at zero it is ``tool0``.
"""

from argparse import ArgumentParser

import numpy as np
from scipy.spatial.transform import Rotation


def pose_entry(tcp_pose: list[float]) -> str:
    """Format a controller pose as a setpoint YAML pose.

    Args:
        tcp_pose: ``[x, y, z, rx, ry, rz]``: metres and a rotation vector in
            radians, in ``base``.

    Returns:
        ``{xyz_m: [x, y, z], rpy_deg: [roll, pitch, yaw]}``, metres and
        extrinsic XYZ degrees.
    """
    xyz_m = np.round(tcp_pose[:3], 5).tolist()
    rpy_deg = np.round(
        Rotation.from_rotvec(tcp_pose[3:]).as_euler("xyz", degrees=True), 3
    ).tolist()
    return f"{{xyz_m: {xyz_m}, rpy_deg: {rpy_deg}}}"


def main() -> None:
    """Read one state sample and print the pose and joint angles."""
    parser = ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--robot-ip", required=True, help="UR controller address")
    parser.add_argument("--name", default="pose", help="YAML key to print")
    options = parser.parse_args()
    # Imported here so the package and its tests do not need ur_rtde.
    from rtde_receive import RTDEReceiveInterface

    receiver = RTDEReceiveInterface(options.robot_ip)
    tcp_pose = receiver.getActualTCPPose()
    joints_rad = receiver.getActualQ()
    receiver.disconnect()
    print(f"{options.name}: {pose_entry(tcp_pose)}")
    print(f"# joints deg: {np.round(np.degrees(joints_rad), 2).tolist()}")
