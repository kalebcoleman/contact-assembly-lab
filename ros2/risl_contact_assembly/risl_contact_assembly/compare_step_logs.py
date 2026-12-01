"""Print per-step differences between two step logs, e.g. plan or mock vs real.

    compare_step_logs reference.jsonl other.jsonl

Steps are matched by label and occurrence. Per step it prints each log's
position error (achieved minus commanded, mm), the achieved tool0 position of
``other`` minus ``reference`` (x, y, z in ``base``, mm), the measured gripper
width difference (mm) and each log's force magnitude (N).
"""

import json
from argparse import ArgumentParser
from pathlib import Path

import numpy as np


def compare(reference: list[dict], other: list[dict]) -> list[str]:
    """Build the comparison table.

    Args:
        reference: Step records of the reference run, in order.
        other: Step records of the compared run, in order.

    Returns:
        Table lines: the run labels, a header and one line per step of either log.
    """
    keyed = {}
    for side, records in enumerate((reference, other)):
        seen: dict[str, int] = {}
        for record in records:
            seen[record["step"]] = seen.get(record["step"], 0) + 1
            keyed.setdefault((record["step"], seen[record["step"]]), [None, None])[
                side
            ] = record
    lines = [
        f"reference: {reference[0]['run_label']}, other: {other[0]['run_label']}",
        f"{'step':40s} {'err ref':>8s} {'err oth':>8s}"
        f" {'achieved oth - ref xyz mm':>34s}"
        f" {'d grip':>7s} {'|F| ref':>8s} {'|F| oth':>8s}",
    ]

    def number(value: float | None) -> str:
        return "-" if value is None else f"{value:.2f}"

    for (label, _), (first, second) in keyed.items():
        if first is None or second is None:
            lines.append(
                f"{label:40s} only in {'other' if first is None else 'reference'}"
            )
            continue
        delta_mm = np.subtract(second["achieved_xyz_m"], first["achieved_xyz_m"]) * 1000
        grip = (
            None
            if first["gripper_measured_mm"] is None
            or second["gripper_measured_mm"] is None
            else second["gripper_measured_mm"] - first["gripper_measured_mm"]
        )
        forces = [
            None
            if record["wrench"] is None
            else float(np.linalg.norm(record["wrench"][:3]))
            for record in (first, second)
        ]
        lines.append(
            f"{label:40s} {number(first['position_error_mm']):>8s}"
            f" {number(second['position_error_mm']):>8s}"
            f" {str(np.round(delta_mm, 2).tolist()):>34s} {number(grip):>7s}"
            f" {number(forces[0]):>8s} {number(forces[1]):>8s}"
        )
    return lines


def main() -> None:
    """Read two step logs and print their per-step differences."""
    parser = ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("reference", type=Path)
    parser.add_argument("other", type=Path)
    options = parser.parse_args()
    reference, other = (
        [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
        for path in (options.reference, options.other)
    )
    print("\n".join(compare(reference, other)))
