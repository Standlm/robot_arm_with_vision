# Run the drawing pipeline on the physical UR3e

Run these steps from the repository root on the Linux x86-64 lab PC. `vision/run_pipeline.py` starts Gazebo, and `pixi run control-hw` runs the joint-motion demo. The drawing workflow uses the UR driver, MoveIt, and `drawing_subscriber`. This sequence has been checked against the repository and UR launch documentation and still needs validation on the physical arm.

## 1. Build and capture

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

Stop any simulation or mock driver running in the same ROS domain. With a trained lab operator, put the UR3e in Remote Control mode and confirm its IP address. In one terminal, replace `ROBOT_IP` and `/path/to/calibration.yaml` with the selected arm’s IP and factory calibration YAML path. [UR headless operation](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/jazzy/doc/ur_robot_driver/ur_robot_driver/doc/operation_modes.html) · [UR calibration setup](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/jazzy/doc/ur_robot_driver/ur_robot_driver/doc/installation/robot_setup.html)

```bash
pixi run ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur3e robot_ip:=ROBOT_IP headless_mode:=true \
  kinematics_params_file:=/path/to/calibration.yaml launch_rviz:=false
```

In a second terminal, run:

```bash
pixi run moveit
```

## 3. Calibrate the paper and start the subscriber

Establish a TF frame named `drawing_plane` relative to the robot. Put its origin at the physical paper’s bottom-left corner, with +X right, +Y toward the top of the paper, and +Z away from the surface. Measure the marker tip’s offset along `tool0` +Z. Add the table and nearby fixtures to the MoveIt planning scene and account for the mounted marker and holder in collision checking. The simulator offsets are specific to Gazebo. [Drawing integration guide](src/ur_moveit_py/ur_moveit_py/ros_connection/README.md)

In a third terminal, with the calibrated TF running, check that `scaled_joint_trajectory_controller` is active. Replace `MEASURED_OFFSET_M` with the measured offset in meters. `drawing_z:=0.0` assumes that the calibrated frame’s Z=0 is the paper surface. For the first hardware pass, set `drawing_z` to a measured positive clearance and use a short test stroke at low pendant speed.

```bash
pixi shell
source install/setup.bash
ros2 control list_controllers
ros2 run ur_moveit_py drawing_subscriber --ros-args \
  -p use_sim_time:=false \
  -p trajectory_controller:=scaled_joint_trajectory_controller \
  -p tip_offset_m:=MEASURED_OFFSET_M \
  -p drawing_z:=0.0
```

## 4. Publish the drawing

**Publishing can start motion as soon as the subscriber is ready.** With the area clear and the operator at the pendant, publish from a fourth terminal:

```bash
pixi shell
source install/setup.bash
ros2 run ur_moveit_py drawing_publisher vision/outputs/drawing_paths.json
```

Watch the subscriber terminal for `Executed drawing with … strokes` or `Drawing queued. Waiting for …`.
