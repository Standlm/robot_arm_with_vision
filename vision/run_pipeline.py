"""Capture one drawing, publish it, and keep the simulation open."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

VISION = Path(__file__).resolve().parent
ROBOT = VISION.parent
OUTPUTS = VISION / 'outputs'


def start_ros(*command):
    # Keep each launch and its descendants in a separate group for cleanup.
    return subprocess.Popen(
        ['pixi', 'run', *command], cwd=ROBOT, stdin=subprocess.DEVNULL,
        start_new_session=True,
    )


def stop_ros(processes):
    for process in reversed(processes):
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    for process in reversed(processes):
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def check_running(processes):
    for process in processes:
        status = process.poll()
        if status is not None:
            raise RuntimeError(f'{process.args[-1]} exited with status {status}')


def main():
    if sys.platform != 'linux' and not any(arg in {'-h', '--help'} for arg in sys.argv[1:]):
        raise RuntimeError('The robot workspace Pixi environment requires Linux x86-64.')

    subprocess.run(
        [sys.executable, str(VISION / 'main.py'), *sys.argv[1:],
         '--once', '--output-dir', str(OUTPUTS)],
        check=True,
    )
    if any(arg in {'-h', '--help'} for arg in sys.argv[1:]):
        return

    drawing = OUTPUTS / 'drawing_paths.json'
    payload = json.loads(drawing.read_text())
    if not payload['strokes']:
        raise RuntimeError('No strokes were detected. Check the captured image and try again.')
    if payload['frame_id'] != 'drawing_plane':
        raise RuntimeError('The simulation launch provides the drawing_plane frame.')

    subprocess.run(['pixi', 'run', 'build'], cwd=ROBOT, check=True)
    processes = []
    try:
        processes.append(start_ros('sim'))
        processes.append(start_ros(
            'bash', '-c', 'source install/setup.bash && exec ros2 launch ur_moveit_py drawing_sim.launch.py',
        ))
        with subprocess.Popen(
            ['pixi', 'run', 'bash', '-c',
             'source install/setup.bash && exec ros2 run ur_moveit_py drawing_publisher "$1"',
             'drawing-publisher', str(drawing)],
            cwd=ROBOT,
        ) as publisher:
            if publisher.wait():
                raise RuntimeError('Drawing publisher failed. See ROS output above.')
        print('Drawing sent to ROS. Press Ctrl+C to close the simulation.', flush=True)
        while True:
            check_running(processes)
            time.sleep(0.2)
    finally:
        stop_ros(processes)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
