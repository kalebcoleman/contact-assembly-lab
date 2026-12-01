# Setpoint pick-and-place: lab run sheet

One 2x4 brick, placed by hand at the pick spot, is picked, carried and pressed
onto one target on the baseplate. **Mock-validated only; never run on the
robot.** Kaleb runs every robot command himself, with an operator at the
e-stop.

Sequence (Enter before each step, Ctrl-C aborts and stops the arm):
open → above pick → descend → grasp, check width → lift → above place →
descend and press (stops at the force limit or 0.5 mm deep) → release → retreat.

## Poses: `risl_contact_assembly/config/setpoint.yaml`

Everything you edit on site is in that one file.

| Key | Default | Unit, frame |
|---|---|---|
| `frame` | `base` | `base` = pendant Base feature; `base_link` = `base` rotated π about Z, so (x, y) change sign |
| `pick` | xyz [-0.450, -0.350, 0.1536], rpy [0, 180, 0] | tool0, m and deg |
| `place` | xyz [-0.298, -0.330, 0.1568], rpy [0, 180, 0] | tool0, m and deg |
| `motion.travel_clearance_m` | 0.10 | approach height above the higher pose |
| `safety.press_force_n`, `press_overtravel_m` | 20 N, 0.0005 m | press limit, depth below `place` |
| `safety.workspace_min_m` / `max_m` | [-0.50, -0.60, 0.1516] / [0.20, -0.20, 0.45] | box, its floor is the min Z |
| `gripper.open_mm`, `grasp_command_mm`, `held_width_mm` | 23.8, 11.8, 15.8 | mm; sent as tenths of a mm |

Heights follow Max's cell: the table plane at `base` z = 0 (his gripper
controller, camera localizer and MuJoCo viewer all use it) and his measured
RG2 reach, 0.1506 m at a 15.8 mm opening. Max has no LEGO poses, so x and y
come from the Isaac simulation (case C01, brick 1), whose world frame is
`base`: brick centre (-0.450, -0.350), target studs [3, 8] on the 20x20 plate
at (-0.25, -0.33). The Isaac twin's own tabletop, z = -0.0855 m, is CAD and is
not used. The YAML header gives every source. **They are not lab
measurements.**

## Once, on the laptop

```bash
sudo apt install ros-humble-ur-robot-driver python3-vcstool socat python3-pip
python3 -m pip install --user pymodbus==2.5.3 ur_rtde
mkdir -p ~/setpoint_ws/src && cd ~/setpoint_ws
ln -s <this repo>/ros2/risl_contact_assembly src/
vcs import src < <this repo>/ros2/risl.repos
source /opt/ros/humble/setup.bash
colcon build --packages-up-to risl_contact_assembly && source install/setup.bash
colcon test --packages-select risl_contact_assembly && colcon test-result --verbose
```

Rehearse without the robot (nothing connects to `robot_ip`):

```bash
M="ros2 launch risl_contact_assembly pick_place.launch.py robot_ip:=0.0.0.0 use_fake_hardware:=true"
$M                       # dry run
$M execute:=true         # mock arm, Enter at each step
# MuJoCo cell viewer with the twin's bench raised to Max's table plane, z = 0:
$M execute:=true viewer:=true bench_offset_m:="[0.0, 0.0, 0.0855]"
```

## At the lab, in this order

Network and pendant as in [LAB_QUICKSTART.md](LAB_QUICKSTART.md) sections 1-2.

```bash
source /opt/ros/humble/setup.bash && source ~/setpoint_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
cp ~/setpoint_ws/src/risl_contact_assembly/config/setpoint.yaml ~/setpoint_lab.yaml
L="ros2 launch risl_contact_assembly pick_place.launch.py robot_ip:=192.168.1.111 setpoint_file:=$HOME/setpoint_lab.yaml"
```

**1. Set and measure (pendant, no program running).**

- TCP all zeros, so the reported TCP is tool0. Payload: RG2 plus anything on
  the flange; a wrong payload skews the force that ends the press.
- `$L record:=true`: at the prompt, `open` and `close` drive the gripper.
  Close on a 2x4 brick across its short side and copy the reported width into
  `held_width_mm`. Keep `open_mm` and `grasp_command_mm` at least
  `2 * width_tolerance_mm` (3 mm) away from it. `q` quits.
- Pick: put a brick at the pick spot by hand. Freedrive the open fingers around
  its short side, fingertips about 3 mm above its bottom, tool straight down,
  then read the pose:
  `ros2 run risl_contact_assembly read_tcp_pose --robot-ip 192.168.1.111 --name pick`
  (RTDE receive only; it cannot move the robot). Paste the line over `pick:`. The angles may
  print as an equivalent triplet, e.g. [180, 0, 180] for [0, 180, 0].
- Place: seat a brick on the target studs by hand, grip it the same way and
  read `--name place`.
- Check the fingers close along the brick's short side at both poses; if not,
  change the yaw of both poses by 90 degrees.
- Table height: with the tool straight down and the fingers closed on a
  brick lying on the table, the read tool0 z minus 0.1506 m should be about
  +0.003 m (Max's table plane, `base` z = 0). If it is far off, the cell is not
  as Max's code assumes; stop and re-check before changing anything else.
- Workspace box: floor 2 mm below the pick z, ceiling above
  pick/place z + 0.10, x and y around both poses and the start pose.
- Press: keep `press_force_n` at 20 N or lower and `press_overtravel_m` at
  0.0005 for the first run. Both are untested guesses.
- `frame` stays `base`: both pendant (Base feature) and `read_tcp_pose` report
  `base`. Use `base_link` only for numbers taken from ROS TF.

**2. Dry run.** Jog the arm above the table inside the box, tool down. `$L`
plans every move from the current joints, prints the nine steps and commands
nothing. Its step log (`setpoint-steps-<time>.jsonl`, label `plan`) is the
reference for step 4.

**3. Execute.** Operator at the e-stop, pendant speed slider at 50 %.
`$L execute:=true`; press Play on the pendant when asked, then Enter before
each step. A run with no brick at the pick is a safe first motion test: it
descends and aborts at the grasp.

**4. Compare.**
`ros2 run risl_contact_assembly compare_step_logs <dry>.jsonl <real>.jsonl`
prints per step the commanded-vs-achieved error, achieved real − plan in mm,
gripper width and force differences.

The run aborts and stops the arm on Ctrl-C, a wrong gripper width (missed or
dropped brick), contact while picking, tool speed over 1.5x the move speed,
leaving the box (the floor is the minimum Z), stale feedback or a timeout.
Speeds are capped in code at 50 mm/s travel and 10 mm/s contact (5 mm/s set).
