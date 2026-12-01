# UR5e drawing subscriber

The subscriber reads drawings from `/drawing_paths` and joint feedback from
`/joint_states`. It calls MoveIt for inverse kinematics and queues completed
joint-space drawings in memory. The subscriber does not command robot motion.

## 1. Build the drawing messages

Use a Bash terminal on a ROS 2 machine with Colcon, the Universal Robots ROS 2
driver, and MoveIt 2 with `ur_moveit_config` installed. Source your ROS 2
installation and any workspace containing the UR driver and MoveIt packages.

From the repository's `ros_connection` directory, run the following. The build
uses a separate workspace under your home directory.

```bash
DRAWING_INTERFACES="$PWD/drawing_interfaces"
mkdir -p ~/ur5e_drawing_ws
cd ~/ur5e_drawing_ws
colcon build --base-paths "$DRAWING_INTERFACES" --packages-select drawing_interfaces
source ~/ur5e_drawing_ws/install/setup.bash
```

In each new terminal, source your ROS 2 installation and the applicable
workspaces. Use the same `ROS_DOMAIN_ID` across the driver, MoveIt, subscriber,
and publisher.

## 2. Start the UR5e driver and MoveIt

For a local test with mock hardware, start the driver in one terminal.

```bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e \
  robot_ip:=192.0.2.1 use_mock_hardware:=true launch_rviz:=false
```

For a physical arm, follow the UR setup instructions for the External Control
program and robot calibration. Replace the example IP with the robot's IP,
set `use_mock_hardware:=false`, and supply the extracted calibration file with
`kinematics_params_file:=/absolute/path/to/calibration.yaml`.
[Universal Robots driver startup](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_robot_driver/doc/usage/startup.html)

In a second terminal, launch MoveIt for the same UR5e.
[Universal Robots MoveIt configuration](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_moveit_config/doc/index.html)

```bash
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e launch_rviz:=false
```

## 3. Start the subscriber

In a third terminal, source the drawing interface workspace and run the
subscriber from `ros_connection`.

```bash
source ~/ur5e_drawing_ws/install/setup.bash
python3 drawing_subscriber.py
```

The subscriber logs when it receives joint feedback. If drawings are queued and
processing has yet to start, check that feedback and the IK service are available.

```bash
ros2 topic echo /joint_states --once
ros2 service type /compute_ik
```

The service type should be `moveit_msgs/srv/GetPositionIK`.

## 4. Send a one-point test drawing

In another sourced terminal, publish a point at the origin of `tool0`. With the
subscriber defaults, this asks for the current tool pose and checks the pipeline
without a calibrated drawing board.

```bash
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /drawing_paths drawing_interfaces/msg/DrawingPaths \
  '{header: {frame_id: tool0}, strokes: [{points: [{x: 0.0, y: 0.0}]}]}'
```

On success, the subscriber logs `Stored joint solutions for 1 strokes`.

## 5. Send a drawing from an image

Make the calibrated board frame available to MoveIt through TF. The image
publisher defaults to `drawing_plane`. Its origin is the board's bottom-left
corner, with positive X pointing right and positive Y pointing up. The
subscriber uses `drawing_z` in meters and `tool_orientation` in XYZW quaternion
order, both relative to the drawing frame. If needed, restart the subscriber
with calibrated values using ROS parameters.

```bash
# Example values. Use the height and orientation for your drawing setup.
python3 drawing_subscriber.py --ros-args \
  -p drawing_z:=0.0 -p 'tool_orientation:=[0.0, 0.0, 0.0, 1.0]'
```

In a sourced publisher terminal, use a Python environment that can import ROS 2
and the repository's image-processing dependencies. From the repository root,
run the following with the actual board dimensions in meters. See the
[project README](../README.md) for camera capture.

```bash
python3 main.py --ros --image test_shapes.png --frame-id drawing_plane \
  --width-m 0.30 --height-m 0.20
```

The subscriber processes drawings in arrival order and waits for each IK result
before requesting the next point. Failed drawings are logged and their partial
results discarded. Each successful entry in `solved_drawings` contains the
input header and ordered strokes of `sensor_msgs/JointState` solutions. The
queue is local to the subscriber process and is cleared on exit.
