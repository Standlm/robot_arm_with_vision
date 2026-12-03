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
from math import cos, isfinite, sin
from uuid import uuid4

from robot_paths import PAPER_WIDTH_M, PAPER_HEIGHT_M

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
    parser.add_argument('--paper-x', type=float)
    parser.add_argument('--paper-y', type=float)
    parser.add_argument('--paper-z', type=float, default=0.0)
    parser.add_argument('--paper-yaw', type=float, default=0.0)
    parser.add_argument('--paper-under-tool', action='store_true')
    parser.add_argument('--width-m', type=float, default=PAPER_WIDTH_M)
    parser.add_argument('--height-m', type=float, default=PAPER_HEIGHT_M)
    paper, vision_args = parser.parse_known_args()
    if any(arg in {'-h', '--help'} for arg in vision_args):
        print('Simulation paper pose: --paper-x X --paper-y Y --paper-z Z --paper-yaw RADIANS',
              flush=True)
        print('Use --paper-under-tool to center the paper below the starting tool0.', flush=True)
        subprocess.run([sys.executable, str(VISION / 'main.py'), '--help'], check=True)
        return
    if paper.paper_under_tool and (paper.paper_x is not None or paper.paper_y is not None):
        parser.error('--paper-under-tool cannot be combined with --paper-x or --paper-y.')
    if not all(isfinite(value) for value in vars(paper).values() if value is not None):
        parser.error('Paper coordinates and yaw must be finite.')
    if sys.platform != 'linux':
        raise RuntimeError('The robot workspace Pixi environment requires Linux x86-64.')

    subprocess.run(
        [sys.executable, str(VISION / 'main.py'), *vision_args,
         '--width-m', str(paper.width_m), '--height-m', str(paper.height_m),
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
        paper_x = -0.15 if paper.paper_x is None else paper.paper_x
        paper_y = 0.25 if paper.paper_y is None else paper.paper_y
        if paper.paper_under_tool:
            result = subprocess.run(
                ['pixi', 'run', 'python', str(VISION / 'read_starting_tool.py')],
                cwd=ROBOT, env=sim_env, stdout=subprocess.PIPE, text=True, check=True,
            )
            tool_x, tool_y = json.loads(result.stdout)
            half_width, half_height = paper.width_m / 2, paper.height_m / 2
            yaw = paper.paper_yaw
            paper_x = tool_x - (cos(yaw) * half_width - sin(yaw) * half_height)
            paper_y = tool_y - (sin(yaw) * half_width + cos(yaw) * half_height)
            print(f'Paper centered under starting tool0 at world ({tool_x:.3f}, {tool_y:.3f}) m.',
                  flush=True)
        processes.append(start_ros(
            'ros', 'launch', 'ur_moveit_py', 'drawing_sim.launch.py',
            f'paper_x:={paper_x}', f'paper_y:={paper_y}',
            f'paper_z:={paper.paper_z}', f'paper_yaw:={paper.paper_yaw}',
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
