# Whiteboard to ROS simulation

On the Linux x86-64 machine where the robot repository's Pixi environment runs,
set up the vision dependencies from the robot repository root.

```sh
python3 -m venv vision/.venv
vision/.venv/bin/python -m pip install -r vision/requirements.txt
```

Run the camera-to-Gazebo pipeline from the same directory.

```sh
vision/.venv/bin/python vision/run_pipeline.py
```

Click the corners of the drawing area in clockwise order, starting at the
top left, then press **s** or **c** to capture. Press **q** to cancel. For
a cropped image, add `--image /path/to/drawing.png`. Use `--width-m` and
`--height-m` to match the paper area (defaults: 0.30 m × 0.21 m). The
image's bottom-left corner maps to `(0, 0)` on the paper. X increases to
the right and Y increases toward the paper's top edge, so a line near the
bottom of the image stays near the bottom of the paper. The runner prints
the exported X/Y bounds before starting ROS.

Use `--paper-x`, `--paper-y`, and `--paper-z` to set the bottom-left
corner in Gazebo world coordinates in meters, and `--paper-yaw` to rotate
the paper about world +Z in radians. The defaults are `(-0.15, 0.25, 0)`
and zero rotation. These options set the coordinate frame used by MoveIt.

Use `--paper-under-tool` to center the simulated paper below the arm's
starting `tool0` position. The runner reads that position once before publishing
the drawing and keeps the paper fixed in world coordinates. Combine this
option with `--paper-z` and `--paper-yaw` to set the surface height and
heading. Manual `--paper-x` and `--paper-y` are for fixed placement.

The runner exports to `vision/outputs/`, builds the ROS workspace, starts
Gazebo and the drawing subscriber, and publishes the new JSON via
`ur_moveit_py drawing_publisher`. Watch the subscriber log for the execution
result. If it prints `Drawing queued. Waiting for …`, the listed ROS
prerequisites must become ready before any movement starts. Press Ctrl+C
to close the simulation.

`main.py`, `geometry_corection.py`, and `robot_paths.py` are the vision files.
The ROS pipeline reads `frame_id` and the X/Y coordinates in `strokes` from
`drawing_paths.json`. The subscriber uses its own contact height and lift.
The PNGs, SVG, and CSV are available for inspection.
