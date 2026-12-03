# UR3E arm Getting Started

## Whiteboard to ROS simulation

Run these commands from the robot repo root on a Linux x86-64 machine with a
desktop session. On Debian or Ubuntu, install the build tools and Python venv
support first if they're missing.

```sh
sudo apt install build-essential python3-venv
```

Then run this block. The Pixi install line only runs if Pixi is missing.

```sh
command -v pixi >/dev/null || curl -fsSL https://pixi.sh/install.sh | sh
export PATH="$HOME/.pixi/bin:$PATH"
python3 -m venv vision/.venv
vision/.venv/bin/python -m pip install -r vision/requirements.txt
vision/.venv/bin/python vision/run_pipeline.py
```

Click the board corners clockwise from the top left and press **s** to capture.
The runner builds the ROS workspace, starts Gazebo and the drawing subscriber,
and sends the drawing. The subscriber assumes a marker is already mounted
with its tip 15 cm from `tool0` and waits for fresh joint states before drawing.
Press **Ctrl+C** to stop the simulation. On later runs, only the last command is needed.
To inspect the running ROS graph from a second terminal, copy the
`pixi run ros topic info` command printed by the runner. It includes the
simulation's ROS domain ID and localhost discovery setting.

For a saved image, add `--image /path/to/drawing.png` to the last command.
See the [vision README](vision/README.md) for capture options and output files.

Our lab contains two UR3e robot arms, each bolted in place on its own table.

[The official documentation for using Universal Robot arms with ROS2 is
here.](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/)

If you *really* hate ROS, there is a standalone C++ client library also
described at that link. If you're in the robotics class, you should use ROS.

## Setup

We use pixi to make install and usage easier. We've defined some pixi tasks to
launch nodes, you can inspect these tasks in `pixi.toml`.

To install pixi, and set up the environment:

``` bash
curl -fsSL https://pixi.sh/install.sh | sh
pixi install
```

The example commands below will launch ROS nodes; to kill the node, press
`CTRL+C` in the terminal where the node was launched.


## Simulation

It is essential to test out programs in simulation before trying on the actual
hardware.

### Visualize with no physics

This command will open RViz with a model of the ur3e robot arm, as well as
running the underlying UR ROS2 driver.

```bash
pixi run mock
```

### Simulate with physics

This command will launch a physics-based simulator (Gazebo), as well as
a visualizer (RViz) containing a model of our robot arm. Use this only if you
need physics for your project (estimating forces, interacting with objects
dynamically, etc). Tested on Debian lab machines (don't forget to run `source
set_pixi_env` in each terminal if you're using Pixi on lab machines).

``` bash
pixi run sim
```

### Follow a drawing in the UR3e simulation

With `pixi run sim` running, start `pixi run drawing-sim` in a second
terminal. The subscriber reads `/drawing_paths` and uses the running
MoveIt instance to trace each stroke. The drawing message build needs a
system C/C++ toolchain on Linux (for example, Debian's `build-essential`).
Use fresh terminals without sourcing `/opt/ros/*/setup.bash` so these
commands use the Pixi ROS 2 Jazzy environment.

See the [drawing integration guide](src/ur_moveit_py/ur_moveit_py/ros_connection/README.md)
for a test path and the Python publisher API.

## Control

Once you have started RViz and/or Gazebo, you'll launch another package to
actually control the arm (launch in new terminal).

The following pixi task will build your package, source your environment, and
spin up the ROS2 node defined in `src/ur_moveit_py/ur_moveit_py/move_arm.py`.
The robot arm should move from the home position by rotating one joint, then
will move back to home.

```bash
pixi run control-sim
```

You can leave RViz/Gazebo running while you iterate on the python
script, re-running the script with the above command. This is because we use
`colcon build symlink-install` to build our package.

You may want to add a
"reset" command at the beginning of the script, because the script will pick
up from wherever the robot is in the simulator.

## Launching MoveIt GUI

The primary software we use for performing motion planning with the arms is
[MoveIt](https://moveit.picknik.ai/main/index.html). MoveIt includes a
graphical user interface for planning, as well as Python and C++ APIs.
The C++ API is more developed and complete than the Python API, but most
things can be done in python. The working example here is in python.

However, sometimes it's easier to use the GUI to prototype poses and plans
rather than spinning up the entire Gazebo simulator.

To launch MoveIt using our Pixi package (you must run `pixi run mock`
first if not connected to hardware robot):

``` bash
pixi run moveit
```

Tip: You must let MoveIt know that the table exists, otherwise it will attempt to path through it.
You should do this programmatically in either your python script or your launch
file, but to do this in the GUI, the simplest way to do this is to go to the scene objects tab, add a box of size (2.0, 2.0, 0.01)
then offset its position by (0, 0, -0.01), finally press publish to add it to the scene.

## Defining Scenes and End-Effectors

To programmatically add collision objects to your scene for planning, see [the
official MoveIt API documentation
here](https://moveit.picknik.ai/main/doc/examples/motion_planning_python_api/motion_planning_python_api_tutorial.html#using-a-planning-scene).

To add an end effector, you'll probably want to use local URDF and SRDF files to
define the shape and control groups. Files have been provided in
`src/ur_moveit_py/urdf/` and `src/ur_moveit_py/srdf/` to get you started, but
you'll need to modify your launch file and possibly a few other things to get
your system to load the local custom URDF/SRDF instead of loading the robot
description from the messages published by the UR driver.

## Running on Robot Hardware

For the physical drawing publisher and subscriber, follow the
[physical UR3e setup](Running_on_physical.md). Set the same ROS domain in
every terminal, including the driver, MoveIt, and ROS CLI terminals.

Once you have tested and validated your control code in simulation, including
checking there are no collisions with the table, you can run your code on the
robot arm.

Make sure the robot arm is turned on and in remote control mode (you switch
modes on the teach pendant; you should be trained in-person on this process
and related safety considerations, reach out to a professor or TA if not).

Make sure the area and table top are clear of humans and other fragile things.

The separate MoveItPy example is launched with

```
pixi run control-hw
```

### End Effectors

[See this page for more information on end effectors for the robot arms](./end_effectors.md).
# robot_arm_with_vision
