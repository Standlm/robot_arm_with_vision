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
`--height-m` to match the drawing area.

The runner exports to `vision/outputs/`, builds the ROS workspace, starts
Gazebo and the drawing subscriber, and publishes the new JSON via
`ur_moveit_py drawing_publisher`. Watch the subscriber log for the execution
result, then press Ctrl+C to close the simulation.

`main.py`, `geometry_corection.py`, and `robot_paths.py` are the vision files.
The ROS pipeline reads `frame_id` and the X/Y coordinates in `strokes` from
`drawing_paths.json`. The subscriber uses its own contact height and lift.
The PNGs, SVG, and CSV are available for inspection.
