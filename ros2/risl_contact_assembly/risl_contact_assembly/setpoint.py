"""Load one pick pose and one place pose for a setpoint pick-and-place.

Frames:

- ``frame`` in the YAML names the frame of both poses and of the workspace
  box: ``base`` (the UR controller frame, the pendant's Base feature) or
  ``base_link`` (the ROS frame). ``base_link`` is ``base`` rotated pi about Z,
  so a point ``(x, y, z)`` in ``base`` is ``(-x, -y, z)`` in ``base_link``.
- Everything is converted to ``base`` on load; from there the conventions of
  ``planner`` apply (``T_base_tool0``, metres, ``rpy_deg`` extrinsic XYZ).
- The simulation worlds use ``base`` as their world frame: the Isaac twin
  loads the robot at the origin yawed pi, and ``risl_simulation`` builds its
  MuJoCo scene with ``world_frame: base``. A simulated world position is
  therefore a ``base`` position, unchanged.

Gripper widths are millimetres. ``/gripper_command`` receives
``round(10 * width)`` tenths of a millimetre; ``/gripper_queried_width``
reports millimetres.
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from risl_contact_assembly.planner import (
    GRIPPER_MAX_WIDTH_MM,
    MAX_ACCELERATION_M_S2,
    MAX_CONTACT_SPEED_M_S,
    MAX_PRESS_FORCE_N,
    MAX_PRESS_OVERTRAVEL_M,
    MAX_ROTATION_SPEED_DEG_S,
    MAX_TILT_DEG,
    MAX_TRAVEL_SPEED_M_S,
    Motion,
    PickPlace,
    Safety,
    pose_matrix,
)

# T_base_base_link: a rotation by pi about Z.
BASE_FROM_BASE_LINK = np.diag([-1.0, -1.0, 1.0, 1.0])
MAX_WIDTH_TOLERANCE_MM = 2.0


@dataclass(frozen=True)
class SetpointGripper:
    """Gripper widths, millimetres.

    ``open_mm`` is commanded before the pick and for the release.
    ``grasp_command_mm`` is commanded to grasp, narrower than the brick so the
    fingers clamp it. ``held_width_mm`` is the width the gripper reports while
    holding the brick; a report more than ``width_tolerance_mm`` away aborts.
    """

    open_mm: float
    grasp_command_mm: float
    held_width_mm: float
    width_tolerance_mm: float


@dataclass(frozen=True)
class Setpoint:
    """One pick and one place, ``T_base_tool0``, with their limits in ``base``."""

    pick: np.ndarray
    place: np.ndarray
    motion: Motion
    safety: Safety
    gripper: SetpointGripper

    def pick_place(self) -> PickPlace:
        """Describe the move for ``planner.plan_pick_and_place``.

        Returns:
            The brick's pick, place and gripper widths.
        """
        return PickPlace(
            "brick",
            self.pick,
            self.place,
            self.gripper.open_mm,
            self.gripper.grasp_command_mm,
            self.gripper.held_width_mm,
        )


def load_setpoint(path: str | Path) -> Setpoint:
    """Load and validate a setpoint YAML, converting it to ``base``.

    Args:
        path: Setpoint file; see ``config/setpoint.yaml``.

    Returns:
        Validated setpoint in ``base``.

    Raises:
        ValueError: If the frame is unknown, a limit exceeds its hard cap, or
            the gripper widths cannot tell an empty grasp from a held brick.
    """
    document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    frame = document["frame"]
    if frame not in ("base", "base_link"):
        raise ValueError(f"frame must be base or base_link, not {frame!r}")
    to_base = np.eye(4) if frame == "base" else BASE_FROM_BASE_LINK
    safety = document["safety"]
    corners = [
        np.array(safety[key], dtype=float)
        for key in ("workspace_min_m", "workspace_max_m")
    ]
    if not np.all(corners[0] < corners[1]):
        raise ValueError("safety.workspace_min_m must be below workspace_max_m")
    # A box turned by pi about Z is still axis-aligned; re-sort its corners.
    corners = [to_base[:3, :3] @ corner for corner in corners]
    setpoint = Setpoint(
        pick=to_base @ pose_matrix(document["pick"]),
        place=to_base @ pose_matrix(document["place"]),
        motion=Motion(**document["motion"]),
        safety=Safety(
            workspace_min_m=np.minimum(*corners),
            workspace_max_m=np.maximum(*corners),
            max_tilt_deg=safety["max_tilt_deg"],
            press_force_n=safety["press_force_n"],
            press_overtravel_m=safety["press_overtravel_m"],
        ),
        gripper=SetpointGripper(**document["gripper"]),
    )
    motion, gripper = setpoint.motion, setpoint.gripper
    for name, value, cap in (
        ("motion.travel_clearance_m", motion.travel_clearance_m, 1.0),
        ("motion.travel_speed_m_s", motion.travel_speed_m_s, MAX_TRAVEL_SPEED_M_S),
        ("motion.contact_speed_m_s", motion.contact_speed_m_s, MAX_CONTACT_SPEED_M_S),
        ("motion.contact_zone_m", motion.contact_zone_m, motion.travel_clearance_m),
        ("motion.acceleration_m_s2", motion.acceleration_m_s2, MAX_ACCELERATION_M_S2),
        (
            "motion.rotation_speed_deg_s",
            motion.rotation_speed_deg_s,
            MAX_ROTATION_SPEED_DEG_S,
        ),
        ("safety.max_tilt_deg", setpoint.safety.max_tilt_deg, MAX_TILT_DEG),
        ("safety.press_force_n", setpoint.safety.press_force_n, MAX_PRESS_FORCE_N),
        ("gripper.open_mm", gripper.open_mm, GRIPPER_MAX_WIDTH_MM),
        (
            "gripper.width_tolerance_mm",
            gripper.width_tolerance_mm,
            MAX_WIDTH_TOLERANCE_MM,
        ),
    ):
        if not 0 < value <= cap:
            raise ValueError(f"{name} = {value} must be in (0, {cap}]")
    if not 0 <= setpoint.safety.press_overtravel_m <= MAX_PRESS_OVERTRAVEL_M:
        raise ValueError(
            f"safety.press_overtravel_m must be in [0, {MAX_PRESS_OVERTRAVEL_M}]"
        )
    # An empty grasp closes to grasp_command_mm and must fail the width check,
    # as must fingers that stayed open.
    margin_mm = 2 * gripper.width_tolerance_mm
    if not (
        0 <= gripper.grasp_command_mm
        and gripper.grasp_command_mm + margin_mm <= gripper.held_width_mm
        and gripper.held_width_mm + margin_mm <= gripper.open_mm
    ):
        raise ValueError(
            "gripper widths must satisfy grasp_command_mm + 2 * width_tolerance_mm "
            "<= held_width_mm and held_width_mm + 2 * width_tolerance_mm <= open_mm"
        )
    return setpoint
