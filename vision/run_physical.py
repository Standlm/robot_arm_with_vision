"""Plan or execute an exported drawing with the physical UR3e."""

import argparse
from ipaddress import IPv4Address
import json
from math import isfinite
import os
from pathlib import Path
import subprocess
import sys
import time

from run_pipeline import ROBOT, start_ros, stop_ros


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('drawing', type=Path, help='Exported drawing_paths.json')
    for axis in ('x', 'y', 'z'):
        parser.add_argument(f'--paper-{axis}', type=float, required=True,
                            help=f'Measured base_link {axis.upper()} of the paper origin in metres')
    for angle in ('roll', 'pitch', 'yaw'):
        parser.add_argument(f'--paper-{angle}', type=float, default=0.0,
                            help=f'Paper {angle} in radians')
    parser.add_argument('--robot-ip', type=IPv4Address, default='192.168.56.101',
                        help='UR3e IPv4 address (default: %(default)s)')
    parser.add_argument('--tip-offset-m', type=float, required=True)
    parser.add_argument('--clearance-m', type=float, default=0.0)
    parser.add_argument('--calibration', type=Path, help='Factory calibration YAML')
    parser.add_argument('--execute', action='store_true', help='Draw after preflight passes')
    args = parser.parse_args()
    if not all(isfinite(value) for value in (
        args.paper_x, args.paper_y, args.paper_z,
        args.paper_roll, args.paper_pitch, args.paper_yaw,
        args.tip_offset_m, args.clearance_m,
    )):
        parser.error('Paper pose, tip offset, and clearance must be finite')
    if args.tip_offset_m < 0 or args.clearance_m < 0:
        parser.error('Tip offset and clearance must be nonnegative')
    drawing = args.drawing.resolve(strict=True)
    payload = json.loads(drawing.read_text())
    if payload.get('frame_id') != 'drawing_plane' or not payload.get('strokes'):
        parser.error('The drawing must contain strokes in drawing_plane')
    if sys.platform != 'linux':
        parser.error('The physical ROS workspace requires Linux x86-64')

    env = dict(os.environ, ROS_DOMAIN_ID='3')
    driver = [
        'ros2', 'launch', 'ur_robot_driver', 'ur_control.launch.py',
        'ur_type:=ur3e', f'robot_ip:={args.robot_ip}', 'headless_mode:=true',
    ]
    if args.calibration:
        calibration = args.calibration.resolve(strict=True)
        if not calibration.is_file():
            parser.error('--calibration must point to the robot factory calibration YAML file')
        driver.append(f'kinematics_params_file:={calibration}')
    subprocess.run(['pixi', 'run', 'build'], cwd=ROBOT, env=env, check=True)
    processes = {}
    try:
        processes['hardware driver'] = start_ros(*driver, env=env)
        processes['MoveIt'] = start_ros('moveit', env=env)
        processes['paper TF'] = start_ros(
            'ros', 'run', 'tf2_ros', 'static_transform_publisher',
            '--x', str(args.paper_x), '--y', str(args.paper_y), '--z', str(args.paper_z),
            '--roll', str(args.paper_roll), '--pitch', str(args.paper_pitch),
            '--yaw', str(args.paper_yaw),
            '--frame-id', 'base_link', '--child-frame-id', 'drawing_plane', env=env,
        )
        subscriber = [
            'ros', 'run', 'ur_moveit_py', 'drawing_subscriber', '--ros-args',
            '-p', 'use_sim_time:=false',
            '-p', 'trajectory_controller:=scaled_joint_trajectory_controller',
            '-p', f'drawing_z:={args.clearance_m}',
            '-p', f'tip_offset_m:={args.tip_offset_m}',
            '-p', f'drawing_file:={json.dumps(str(drawing))}',
        ]
        modes = ('true', 'false') if args.execute else ('true',)
        for plan_only in modes:
            operation = 'preflight' if plan_only == 'true' else 'drawing'
            worker = start_ros(*subscriber, '-p', f'plan_only:={plan_only}', env=env)
            processes[operation] = worker
            while worker.poll() is None:
                for name, process in processes.items():
                    if process is not worker and process.poll() is not None:
                        raise RuntimeError(f'{name} exited with status {process.returncode}')
                time.sleep(0.2)
            del processes[operation]
            if worker.returncode:
                raise RuntimeError(f'{operation} failed with status {worker.returncode}')
    finally:
        stop_ros(list(processes.values()))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
