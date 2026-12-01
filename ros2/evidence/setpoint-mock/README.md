# MOCK: setpoint pick-and-place, 2026-11-30

**Mock only, not hardware-tested.** `ur_robot_driver` with
`use_fake_hardware:=true` (`mock_components/GenericSystem`) and `fake_gripper`,
`ROS_LOCALHOST_ONLY=1`, on the laptop. No robot or gripper was contacted.
Workspace built with `vcs import src < ros2/risl.repos`; MuJoCo 3.1.6 and
trimesh were installed to a scratch directory for the viewer, not the system.
Enter was sent by a pty script only after each `>>>` prompt had appeared.

Default `config/setpoint.yaml` (pick [-0.450, -0.350, 0.1536],
place [-0.298, -0.330, 0.1568], `base`). Heights assume Max's table plane at
`base` z = 0, so the viewer ran with the twin's bench raised 85.5 mm
(`bench_offset_m:="[0.0, 0.0, 0.0855]"`) to put its tabletop there.

| Run | Command | Result |
|---|---|---|
| Dry run | `pick_place.launch.py robot_ip:=0.0.0.0 use_fake_hardware:=true` | 9 steps planned, 38 s of motion, nothing commanded ([console](MOCK-dry-run-console.log), [steps](MOCK-dry-run-steps.jsonl), label `plan`: planned joints only, re-run after the label rename) |
| Execute + cell viewer | `... execute:=true viewer:=true bench_offset_m:="[0.0, 0.0, 0.0855]"` | 9/9 steps confirmed and completed; gripper commanded 23.8 / 11.8 / 23.8 mm, measured 15.8 mm while held ([console](MOCK-execute-console.log), [steps](MOCK-execute-steps.jsonl), label `mock`); 0 cell contacts in 1765 checked poses at 10 mm clearance ([report](MOCK-cell-contacts.json)) |
| Negative control | same, bench raised 90.5 mm (table 5 mm above Max's plane) | both fingers reported 1.06 mm inside the tabletop ([console](MOCK-table-5mm-higher-console.log), [report](MOCK-cell-contacts-table-5mm-higher.json)), so the clean run above is a real check |
| Empty grasp | `... execute:=true fake_object_width_mm:=0.0` | aborted at step 4: "gripper reports 11.8 mm, expected 15.8 mm" ([console](MOCK-missed-grasp-console.log), [steps](MOCK-missed-grasp-steps.jsonl)) |

[`compare_step_logs` dry vs execute](MOCK-compare-dry-vs-execute.txt): every
difference is 0.00 mm, because the mock arm follows its command exactly. That
shows the log pipeline, not tracking accuracy. The mock has no force signal,
so `wrench` is null and the press force limit and guarded pick are covered by
the unit tests only.
