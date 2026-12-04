"""Tests for the setpoint YAML, its frame transform and the log tools."""

from pathlib import Path

import numpy as np
import pytest
import yaml
from risl_contact_assembly.compare_step_logs import compare
from risl_contact_assembly.planner import plan_pick_and_place
from risl_contact_assembly.read_tcp_pose import pose_entry
from risl_contact_assembly.setpoint import BASE_FROM_BASE_LINK, load_setpoint
from risl_ur.custom_libraries.gripper_geometry import gripper_width_to_reach
from scipy.spatial.transform import Rotation

SETPOINT = Path(__file__).resolve().parents[1] / "config" / "setpoint.yaml"


def edited(tmp_path: Path, **changes: object) -> Path:
    """Write the shipped setpoint with top-level or ``section.key`` changes.

    Args:
        tmp_path: Directory for the file.
        **changes: New values; ``section__key`` addresses a nested key.

    Returns:
        Path of the edited file.
    """
    document = yaml.safe_load(SETPOINT.read_text(encoding="utf-8"))
    for key, value in changes.items():
        section, _, name = key.partition("__")
        if name:
            document[section][name] = value
        else:
            document[section] = value
    path = tmp_path / "setpoint.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    return path


def test_defaults_are_the_simulated_poses_in_base() -> None:
    """Defaults: Isaac C01 x, y; heights from Max's table plane and RG2 reach."""
    setpoint = load_setpoint(SETPOINT)
    assert setpoint.pick[:3, 3] == pytest.approx([-0.450, -0.350, 0.1536])
    assert setpoint.place[:3, 3] == pytest.approx([-0.298, -0.330, 0.1568])
    # Fingertips 3 mm above the brick bottom on Max's table plane, base z = 0,
    # with risl_ur's measured reach at the 15.8 mm grasp opening.
    reach_m = gripper_width_to_reach(158)
    assert setpoint.pick[2, 3] == pytest.approx(0.003 + reach_m, abs=5e-5)
    for pose in (setpoint.pick, setpoint.place):
        assert pose[:3, 2] == pytest.approx([0.0, 0.0, -1.0])
    # The place is one baseplate (3.2 mm) above the pick: both on the tabletop.
    assert setpoint.place[2, 3] - setpoint.pick[2, 3] == pytest.approx(0.0032)
    assert setpoint.safety.workspace_min_m[2] < setpoint.pick[2, 3]


def test_base_link_is_base_turned_half_a_turn_about_z() -> None:
    """``T_base_base_link`` is Rz(pi): x and y change sign, z stays."""
    expected = np.eye(4)
    expected[:3, :3] = Rotation.from_euler("z", np.pi).as_matrix()
    assert BASE_FROM_BASE_LINK == pytest.approx(expected)
    assert (BASE_FROM_BASE_LINK @ [0.1, -0.2, 0.3, 1.0])[:3] == pytest.approx(
        [-0.1, 0.2, 0.3]
    )


def test_base_link_file_loads_to_the_same_base_poses(tmp_path: Path) -> None:
    """The same cell written in ``base_link`` loads identically in ``base``."""
    base = load_setpoint(SETPOINT)
    document = yaml.safe_load(SETPOINT.read_text(encoding="utf-8"))
    for name in ("pick", "place"):
        pose = BASE_FROM_BASE_LINK @ getattr(base, name)
        document[name] = {
            "xyz_m": pose[:3, 3].tolist(),
            "rpy_deg": Rotation.from_matrix(pose[:3, :3])
            .as_euler("xyz", degrees=True)
            .tolist(),
        }
    low, high = (
        document["safety"]["workspace_min_m"],
        document["safety"]["workspace_max_m"],
    )
    document["safety"]["workspace_min_m"] = [-high[0], -high[1], low[2]]
    document["safety"]["workspace_max_m"] = [-low[0], -low[1], high[2]]
    document["frame"] = "base_link"
    path = tmp_path / "base_link.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")

    loaded = load_setpoint(path)
    assert loaded.pick == pytest.approx(base.pick)
    assert loaded.place == pytest.approx(base.place)
    assert loaded.safety.workspace_min_m == pytest.approx(base.safety.workspace_min_m)
    assert loaded.safety.workspace_max_m == pytest.approx(base.safety.workspace_max_m)


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"frame": "world"}, "frame must be base or base_link"),
        ({"motion__travel_speed_m_s": 0.2}, "travel_speed_m_s"),
        ({"motion__contact_speed_m_s": 0.05}, "contact_speed_m_s"),
        ({"safety__press_force_n": 60.0}, "press_force_n"),
        ({"safety__press_overtravel_m": 0.01}, "press_overtravel_m"),
        ({"gripper__open_mm": 150.0}, "open_mm"),
        ({"gripper__grasp_command_mm": 15.0}, "gripper widths"),
        ({"gripper__open_mm": 17.0}, "gripper widths"),
        ({"safety__workspace_min_m": [0.3, -0.6, 0.1516]}, "workspace_min_m"),
    ],
)
def test_unsafe_or_ambiguous_values_are_refused(
    tmp_path: Path, changes: dict[str, object], message: str
) -> None:
    """Limits above the code caps and indistinguishable widths fail loading."""
    with pytest.raises(ValueError, match=message):
        load_setpoint(edited(tmp_path, **changes))


def test_plan_is_the_nine_step_pick_and_place() -> None:
    """Open, above, descend, grasp, lift, above place, seat, release, retreat."""
    setpoint = load_setpoint(SETPOINT)
    plan = plan_pick_and_place(
        [setpoint.pick_place()], setpoint.motion, setpoint.safety
    )
    assert [step.label.removeprefix("brick: ") for step in plan.steps] == [
        "open gripper",
        "move above pick",
        "descend to pick",
        "grasp",
        "lift",
        "move above place",
        "descend and seat",
        "release",
        "retreat",
    ]
    assert plan.travel_z_m == pytest.approx(0.1568 + 0.10)
    seat = plan.steps[6].moves[-1]
    assert seat.contact == "seat"
    assert seat.pose[2, 3] == pytest.approx(0.1568 - 0.0005)
    assert plan.steps[3].gripper_mm == 11.8
    assert plan.steps[3].expected_mm == 15.8


def test_target_outside_the_box_is_refused(tmp_path: Path) -> None:
    """A place pose below the workspace floor fails planning."""
    setpoint = load_setpoint(
        edited(tmp_path, place={"xyz_m": [-0.3, -0.33, 0.14], "rpy_deg": [0, 180, 0]})
    )
    with pytest.raises(ValueError, match="outside the workspace box"):
        plan_pick_and_place([setpoint.pick_place()], setpoint.motion, setpoint.safety)


def test_pose_entry_converts_a_controller_pose() -> None:
    """A tool pointing straight down prints rpy [180, 0, 0] or equivalent."""
    entry = pose_entry([-0.45, -0.35, 0.1536, 0.0, np.pi, 0.0])
    document = yaml.safe_load(f"pick: {entry}")["pick"]
    assert document["xyz_m"] == pytest.approx([-0.45, -0.35, 0.1536])
    rotation = Rotation.from_euler("xyz", document["rpy_deg"], degrees=True)
    assert rotation.as_matrix() == pytest.approx(
        Rotation.from_rotvec([0.0, np.pi, 0.0]).as_matrix(), abs=1e-6
    )


def test_compare_reports_per_step_deltas() -> None:
    """Achieved differences are in millimetres, matched by step label."""
    record = {
        "step": "brick: grasp",
        "achieved_xyz_m": [-0.45, -0.35, 0.0682],
        "position_error_mm": None,
        "gripper_measured_mm": 15.8,
        "wrench": None,
    }
    plan = [record | {"run_label": "plan"}]
    real = [
        record
        | {
            "run_label": "real",
            "achieved_xyz_m": [-0.449, -0.35, 0.0702],
            "gripper_measured_mm": 16.3,
            "wrench": [0.0, 3.0, 4.0, 0.0, 0.0, 0.0],
        },
        record | {"run_label": "real", "step": "brick: release"},
    ]
    lines = compare(plan, real)
    assert lines[0] == "reference: plan, other: real"
    assert "[1.0, 0.0, 2.0]" in lines[2]
    assert "0.50" in lines[2]
    assert "5.00" in lines[2]
    assert lines[3].split() == ["brick:", "release", "only", "in", "other"]
