# Drawing paths in the UR3e simulation

Run `pixi run sim` from the repository root on a Linux x86-64 machine with
the Pixi environment installed. In a second terminal run `pixi run drawing-sim`.
This builds the drawing messages and starts the subscriber and the
`drawing_plane` transform. Gazebo and MoveIt are provided by `pixi run sim`.

In a third terminal on the same machine, check discovery from the repo root:

```bash
pixi run ros node list --no-daemon
pixi run ros interface show drawing_interfaces/msg/DrawingPaths
pixi run ros topic info /drawing_paths --verbose --no-daemon
```

Look for `/drawing_path_subscriber` and a subscription on `/drawing_paths`.
The publisher sends one drawing and exits, so its count normally returns
to zero. If the interface command fails, check the build output from
`drawing-sim`. If the interface loads but the node is missing, check the
subscriber terminal for startup errors and use the same `ROS_DOMAIN_ID` and
discovery settings in all terminals. For `vision/run_pipeline.py`, copy
the inspection command it prints.

## Publish a test path

In a third terminal, from the repository root:

```bash
pixi run ros run ur_moveit_py drawing_publisher - <<'JSON'
{"frame_id":"drawing_plane","strokes":[[[0.14,0.08],[0.16,0.08],[0.16,0.10]],[[0.13,0.10],[0.13,0.08]]]}
JSON
```

Watch the tool move in Gazebo and look for
`Executed drawing with 2 strokes` in the subscriber terminal. The subscriber
waits for fresh joint states and processes drawings in arrival order. It
assumes the marker is already mounted and points it down toward the paper.
In the pen-down state the tip follows the paper surface. In the pen-up state
the tip is 2 cm above the paper for approach, transfer between strokes, and
the final lift. An incomplete Cartesian plan stops that drawing and logs which
stroke failed.

## Connect the vision pipeline

Run the pipeline in a Python environment that can import ROS 2 and the built
workspace packages. Pass its output to the publisher:

```python
from ur_moveit_py.ros_connection.drawing_publisher import drawing_publisher

with drawing_publisher() as publish:
    publish({"frame_id": "drawing_plane", "strokes": strokes}, wait_for_subscriber=True)
```

`strokes` is a sequence of ordered point sequences. The first two values of
each point are X and Y in meters from the drawing plane's bottom-left corner.
X and Y follow the drawing frame's axes. Existing three-value points are accepted and
their third value is ignored. Split disconnected lines into separate strokes.

The simulation drawing frame is horizontal with its origin at world
`(-0.15, 0.25, 0)` by default. Its positive Z points up. Set `paper_x`,
`paper_y`, `paper_z`, and `paper_yaw` on `drawing_sim.launch.py` to match the
paper's bottom-left corner and heading. The launch adds the floor
to MoveIt's planning scene for collision checking. The default `drawing_z`
is 0 m, the paper surface along the drawing frame's Z axis. The default
`tip_offset_m` is 0.15 m, matching the existing tool model's offset along
`tool0` local +Z. With the default orientation, the flange is 15 cm above the
paper in pen-down and 17 cm above it in pen-up.

If the mounted marker has a different offset, set `tip_offset_m` to the
distance from `tool0` to its tip. Set `drawing_z` to the measured paper surface height in
the drawing frame, and use `lift_m` to adjust tip clearance. For example:

```bash
ros2 launch ur_moveit_py drawing_sim.launch.py tip_offset_m:=0.12 drawing_z:=0.001 lift_m:=0.02
```

If you already publish a calibrated TF
frame, run `ros2 run ur_moveit_py drawing_subscriber --ros-args -p use_sim_time:=true`
from the sourced workspace and publish with that frame ID. For the code above,
keep the publisher context open across drawings. The context manages its own
ROS initialization and shutdown.
