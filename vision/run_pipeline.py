"""Capture one drawing, publish it, and keep the simulation open."""
import argparse
import json
import os
from pathlib import Path
from random import SystemRandom
import signal
import subprocess
import sys
import time
from math import isfinite
from uuid import uuid4

VISION = Path(__file__).resolve().parent
ROBOT = VISION.parent
OUTPUTS = VISION / 'outputs'


def start_ros(*command, env):
    # Keep each launch and its descendants in a separate group for cleanup.
    return subprocess.Popen(
        ['pixi', 'run', *command], cwd=ROBOT, stdin=subprocess.DEVNULL,
        start_new_session=True, env=env,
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
            name = 'simulation' if process.args[2] == 'sim' else 'drawing subscriber launch'
            raise RuntimeError(f'{name} exited with status {status}')


def main():
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--paper-x', type=float, default=-0.15)
    parser.add_argument('--paper-y', type=float, default=0.25)
    parser.add_argument('--paper-z', type=float, default=0.0)
    parser.add_argument('--paper-yaw', type=float, default=0.0)
    paper, vision_args = parser.parse_known_args()
    if any(arg in {'-h', '--help'} for arg in vision_args):
        print('Simulation paper pose: --paper-x X --paper-y Y --paper-z Z --paper-yaw RADIANS',
              flush=True)
        subprocess.run([sys.executable, str(VISION / 'main.py'), '--help'], check=True)
        return
    if not all(isfinite(value) for value in vars(paper).values()):
        parser.error('Paper coordinates and yaw must be finite.')
    if sys.platform != 'linux':
        raise RuntimeError('The robot workspace Pixi environment requires Linux x86-64.')

    subprocess.run(
        [sys.executable, str(VISION / 'main.py'), *vision_args,
         '--once', '--output-dir', str(OUTPUTS)],
        check=True,
    )
    drawing = OUTPUTS / 'drawing_paths.json'
    payload = json.loads(drawing.read_text())
    if not payload['strokes']:
        raise RuntimeError('No strokes were detected. Check the captured image and try again.')
    if payload['frame_id'] != 'drawing_plane':
        raise RuntimeError('The simulation launch provides the drawing_plane frame.')
    xs, ys = zip(*((x, y) for stroke in payload['strokes'] for x, y, *_ in stroke))
    print(f'Drawing bounds from the paper’s bottom-left corner: '
          f'X {min(xs):.3f} to {max(xs):.3f} m, Y {min(ys):.3f} to {max(ys):.3f} m',
          flush=True)

    subprocess.run(['pixi', 'run', 'build'], cwd=ROBOT, check=True)
    # Keep stale or neighboring simulations from supplying our clock, robot
    # description, joint states, or controller services.
    sim_env = os.environ.copy()
    sim_env.update(
        ROS_DOMAIN_ID=sim_env.get('ROS_DOMAIN_ID') or str(SystemRandom().randint(1, 101)),
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        GZ_PARTITION=f'robot_arm_{uuid4().hex}',
    )
    print(f"Simulation ROS_DOMAIN_ID={sim_env['ROS_DOMAIN_ID']} "
          f"GZ_PARTITION={sim_env['GZ_PARTITION']}", flush=True)
    print(f"Inspect from another terminal on this machine: "
          f"ROS_DOMAIN_ID={sim_env['ROS_DOMAIN_ID']} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "
          "pixi run ros topic info /drawing_paths --verbose --no-daemon", flush=True)
    processes = []
    try:
        processes.append(start_ros('sim', env=sim_env))
        processes.append(start_ros(
            'ros', 'launch', 'ur_moveit_py', 'drawing_sim.launch.py',
            *(f'{name}:={value}' for name, value in vars(paper).items()),
            env=sim_env,
        ))
        with subprocess.Popen(
            ['pixi', 'run', 'ros', 'run', 'ur_moveit_py', 'drawing_publisher', str(drawing)],
            cwd=ROBOT, env=sim_env,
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
