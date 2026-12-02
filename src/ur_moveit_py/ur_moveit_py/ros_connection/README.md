# Drawing paths in the UR3e simulation

Run `pixi run sim` from the repository root on a Linux x86-64 machine with
the Pixi environment installed. In a second terminal run `pixi run drawing-sim`.
This builds the drawing messages and starts the subscriber and the
`drawing_plane` transform. Gazebo and MoveIt are provided by `pixi run sim`.

## Publish a test path

In a third terminal, from the repository root:

```bash
pixi shell
source install/setup.bash
ros2 run ur_moveit_py drawing_publisher - <<'JSON'
{"frame_id":"drawing_plane","strokes":[[[0.14,0.08],[0.16,0.08],[0.16,0.10]],[[0.13,0.10],[0.13,0.08]]]}
JSON
```

Watch the tool move in Gazebo and look for
`Executed drawing with 2 strokes` in the subscriber terminal. The subscriber
processes drawings in arrival order. It approaches the first point of each
stroke with 2 cm of clearance, traces the stroke as a Cartesian path, and
lifts at the end. An incomplete Cartesian plan stops that drawing and logs
which stroke failed.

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

The simulation drawing frame is horizontal at world Z=0 and starts at
world X=-0.15 m, Y=0.25 m. Its positive Z points up. The launch sets
`drawing_z` to 5 mm above the floor and adds the floor to MoveIt's planning
scene for collision checking. The subscriber's `drawing_z` parameter is the
tool height along the frame's Z axis. If you already publish a calibrated TF
frame, run `ros2 run ur_moveit_py drawing_subscriber --ros-args -p use_sim_time:=true`
from the sourced workspace and publish with that frame ID. For the code above,
keep the publisher context open across drawings. The context manages its own
ROS initialization and shutdown.
