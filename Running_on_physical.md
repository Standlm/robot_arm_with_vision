# Drawing on the physical UR3e

Run the commands from the repository root in fresh Ubuntu terminals so Pixi
provides ROS 2 Jazzy. **Set `ROS_DOMAIN_ID=3` in every terminal**, including
the driver, MoveIt, TF, subscriber, publisher, and any terminal used to inspect
the ROS graph.

## Run the hardware pipeline

After exporting a drawing, stop any manually launched driver, MoveIt, and
paper TF publisher in domain 3. With the UR3e in Remote Control mode, run
the following from the repository root on the Ubuntu workstation. Set
`PAPER_X`, `PAPER_Y`, `PAPER_Z`, and `TIP_OFFSET_M` to your measured values
in metres. The paper origin is its bottom-left corner in `base_link`.

```bash
python3 vision/run_physical.py vision/outputs/drawing_paths.json \
  --paper-x "$PAPER_X" --paper-y "$PAPER_Y" --paper-z "$PAPER_Z" \
  --tip-offset-m "$TIP_OFFSET_M" --calibration "$HOME/ur3e_calibration.yaml"
```

The pipeline builds the workspace, starts the driver, MoveIt, and paper TF
in domain 3, then plans the first pen-up approach and reports the result.
It shuts down the processes it started when it exits. Set `--robot-ip` if
the arm uses a different IPv4 address. Use `--paper-roll`, `--paper-pitch`,
and `--paper-yaw` in radians to match the measured board orientation. For
the axes in `board_calibration.json`, use `--paper-roll 1.5707963267948966`
with pitch and yaw at zero. This puts the paper's up axis along base +Z
and its outward normal along base −Y.

When ready to draw with the operator at the pendant and the area clear,
rerun the same command with `--execute`. The pipeline repeats the
preflight before executing and uses collision checking throughout motion
planning. Add `--clearance-m` with a measured positive value for a test
pass above the paper. The first preflight covers the pen-up approach.
The subscriber checks each Cartesian stroke before executing it.

## 1. Prepare a drawing

With Pixi installed, run:

```bash
pixi install
pixi run build
python3 -m venv vision/.venv
vision/.venv/bin/python -m pip install -r vision/requirements.txt
vision/.venv/bin/python vision/main.py --once --output-dir vision/outputs
```

Click the source drawing’s corners clockwise from the top left, then press **s**. Add `--image /path/to/cropped.png` to use a saved image. Set `--width-m` and `--height-m` to the dimensions of the destination drawing area. The export defaults to 0.30 × 0.21 m and writes `vision/outputs/drawing_paths.json`.

## 2. Start the hardware driver and MoveIt

Stop any simulation or mock driver running in the same ROS domain. With a trained lab operator, put the UR3e in Remote Control mode and confirm its IP is `192.168.56.101`. Start the driver in one terminal. [UR headless operation](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/jazzy/doc/ur_robot_driver/ur_robot_driver/doc/operation_modes.html)

```bash
export ROS_DOMAIN_ID=3
pixi run driver
```

`pixi run driver` runs this command in the Pixi ROS environment:

```bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=192.168.56.101 headless_mode:=true
```

The factory calibration YAML is optional for starting the driver and
checking ROS discovery. For physical drawing, use the arm's factory
calibration to improve the robot model's tool pose accuracy. If you have the
export for this arm, pass it as
`kinematics_params_file:="$HOME/ur3e_calibration.yaml"` when launching the
driver. [UR calibration setup](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/jazzy/doc/ur_robot_driver/ur_robot_driver/doc/installation/robot_setup.html)

In a second terminal, run:

```bash
export ROS_DOMAIN_ID=3
pixi run moveit
```

### If ROS waits for the controller manager

Leave the driver running and the drawing publisher stopped. Confirm that
you set `ROS_DOMAIN_ID=3` before starting the driver. In another Ubuntu
terminal, run these checks. They do not command motion.

```bash
export ROS_DOMAIN_ID=3
pixi run ros2 node list --no-daemon
pixi run ros2 control list_controllers -c /controller_manager
```

- If `/controller_manager` is missing or the list command keeps waiting
  for `/controller_manager/list_controllers`, check the driver terminal
  for the first startup or robot connection error.
- If the list returns but `scaled_joint_trajectory_controller` is missing
  or inactive, check the driver's controller startup messages.
- If the controller is active and the drawing subscriber still waits,
  check its full `Drawing queued. Waiting for …` line. The subscriber also
  checks for fresh joint states and the required MoveIt services and actions.

## 3. Calibrate the paper and start the subscriber

Assume the marker tip starts directly above the center of the paper. Use
its projection onto the paper as the XY reference. For paper width `W`
and height `H`, the center is `(W/2, H/2)` in `drawing_plane`. For the
default 0.30 × 0.21 m drawing area, that is `(0.15, 0.105)` m. Locate the
frame origin by moving half the width left and half the height down along
the paper axes from that reference. Measure the paper surface height
separately from the tip's starting height.

Establish a TF frame named `drawing_plane` relative to the robot. Put its origin at the physical paper’s bottom-left corner, with +X right, +Y toward the top of the paper, and +Z away from the surface. Measure the marker tip’s offset along `tool0` +Z. Add the table and nearby fixtures to the MoveIt planning scene and account for the mounted marker and holder in collision checking. The simulator offsets are specific to Gazebo. [Drawing integration guide](src/ur_moveit_py/ur_moveit_py/ros_connection/README.md)

In a third terminal, with the calibrated TF running, check that `scaled_joint_trajectory_controller` is active. Replace `MEASURED_OFFSET_M` with the measured offset in meters. `drawing_z:=0.0` assumes that the calibrated frame’s Z=0 is the paper surface. For the first hardware pass, set `drawing_z` to a measured positive clearance and use a short test stroke at low pendant speed.

```bash
export ROS_DOMAIN_ID=3
pixi run ros control list_controllers
pixi run ros run ur_moveit_py drawing_subscriber --ros-args \
  -p use_sim_time:=false \
  -p trajectory_controller:=scaled_joint_trajectory_controller \
  -p tip_offset_m:=MEASURED_OFFSET_M \
  -p drawing_z:=0.0
```

### Sharpie setup with the paper 10 cm below the tip

Use these commands when the Sharpie extends 0.15 m along `tool0` +Z and
points straight down along `base_link` −Z at the starting pose. The
example uses the paper origin from the physical run logs, with X/Y at
`(-0.13, -0.11)` m and the paper axes aligned with `base_link`. Use
your measured X/Y and rotation if the paper is placed differently.

With the driver running, read the Z value on the `Translation` line,
then stop the echo with Ctrl+C.

```bash
export ROS_DOMAIN_ID=3
pixi run ros run tf2_ros tf2_echo base_link tool0
```

Stop any previous publisher for `drawing_plane`. Start the new static
transform in a dedicated terminal. The calculation subtracts 0.15 m
from `tool0` to the tip and 0.10 m from the tip to the paper.

```bash
export ROS_DOMAIN_ID=3
printf 'Enter tool0 Z in meters: '
read -r TOOL0_Z
PAPER_Z=$(awk -v z="$TOOL0_Z" 'BEGIN { printf "%.6f", z - 0.25 }')

pixi run ros run tf2_ros static_transform_publisher \
  --x -0.13 --y -0.11 --z "$PAPER_Z" \
  --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id base_link --child-frame-id drawing_plane
```

Restart the subscriber in its own terminal. The paper surface is at
Z = 0 in `drawing_plane`, so the contact setting is `drawing_z:=0.0`.

```bash
export ROS_DOMAIN_ID=3
pixi run ros run ur_moveit_py drawing_subscriber --ros-args \
  -p use_sim_time:=false \
  -p trajectory_controller:=scaled_joint_trajectory_controller \
  -p tip_offset_m:=0.15 \
  -p drawing_z:=0.0
```

Check the first pen-up pose in MoveIt with collision checking enabled
before publishing. With the example X/Y, the first target in the
subscriber log was about 7.4 cm from the base origin in XY and failed IK
at the logged approach height. Raising `drawing_z` changes only height.
With the drawing publisher stopped, check the actual paper transform:

```bash
export ROS_DOMAIN_ID=3
pixi run ros run tf2_ros tf2_echo base_link drawing_plane
```

If the paper sits close to the base, test a farther location in RViz with
collision checking enabled, then move the paper and recalibrate its TF to
match. When the TF origin is on the paper surface, use `drawing_z:=0.0`
for contact and a measured positive value for a clearance pass.

After rebuilding and restarting the subscriber, an IK failure reports
whether a diagnostic query without collision checking found a joint
solution. If it did, inspect the planning scene for self-collision and
nearby objects. If both searches failed, check the measured transform,
marker orientation, and reach in RViz. A diagnostic query never sends a
motion goal.

## Verify ROS discovery before publishing

In the fourth terminal, run these checks while the driver, MoveIt, and
subscriber are running:

```bash
export ROS_DOMAIN_ID=3
pixi run ros node list --no-daemon
pixi run ros interface show drawing_interfaces/msg/DrawingPaths
pixi run ros topic info /drawing_paths --verbose --no-daemon
```

The node list should include `/move_group` and `/drawing_path_subscriber`.
In the topic output, look for `Subscription count: 1` and
`Node name: drawing_path_subscriber` under the subscription details. This
confirms registration without publishing a drawing or moving the arm.

If ROS reports `Unknown topic '/drawing_paths'`, check the subscriber
terminal for startup errors and confirm it was launched with
`ROS_DOMAIN_ID=3`. If the interface check fails, review the output from
`pixi run build`. `Publisher count: 0` is expected between drawings because
the publisher exits after sending.

## 4. Publish the drawing

**Publishing can start motion as soon as the subscriber is ready.** With the area clear and the operator at the pendant, publish from a fourth terminal:

```bash
export ROS_DOMAIN_ID=3
pixi run ros run ur_moveit_py drawing_publisher vision/outputs/drawing_paths.json
```

Watch the subscriber terminal for `Executed drawing with … strokes` or `Drawing queued. Waiting for …`.
