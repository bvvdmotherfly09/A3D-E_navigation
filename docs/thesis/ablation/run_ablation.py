#!/usr/bin/env python3
"""Run A3D and A3D-E over the multi-terrain task list.

Usage:  python3 docs/thesis/ablation/run_ablation.py [--dry-run] [--only course_22]
Each run is a separate ros2 launch; data goes to
docs/thesis/ablation/data/<task>/<algo>.csv.
"""
import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SRC = ROOT / 'src' / 'ugv_gazebo' / 'worlds'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--only', default=None)
    ap.add_argument('--gui', action='store_true', help='use a window (workaround for EGL)')
    ap.add_argument('--force', action='store_true', help='re-run even if a CSV exists')
    ap.add_argument('--wall-scale', type=float, default=1.0,
                    help='multiply task timeout when the GUI runs slower than real time')
    args = ap.parse_args()
    spec = json.loads((HERE / 'tasks.json').read_text())
    for task in spec['tasks']:
        if args.only and task['id'] != args.only:
            continue
        for algo in spec['algorithms']:
            out = HERE / 'data' / task['id']
            out.mkdir(parents=True, exist_ok=True)
            csv = out / f'{algo}.csv'
            if csv.exists() and csv.stat().st_size > 100 and not args.force:
                print(f'skip existing {csv}')
                continue
            log = out / f'{algo}.log'
            if algo == 'a3d':
                cmd = [
                    'ros2', 'launch', 'a3d_nav', 'a3d_demo.launch.py',
                    'headless:=false' if args.gui else 'headless:=true', 'rviz:=false',
                    f"world:={task['world']}",
                    f"goal_x:={task['goal'][0]}", f"goal_y:={task['goal'][1]}",
                    'v_max:=0.28', f"spawn_z:={task.get('spawn_z', 0.65)}", 'drive_mode:=angle',
                    'control_mode:=direct', 'startup_spin:=false',
                    'startup_spin_deg:=0.0',
                    f'debug_dir:={out / "debug" / algo}',
                    'dump_every:=600', 'dump_max:=3',
                    f'log_csv:={csv}',
                ]
            else:
                cmd = [
                    'ros2', 'launch', 'a3d_nav', 'a3d_e_demo.launch.py',
                    'headless:=false' if args.gui else 'headless:=true', 'rviz:=false',
                    f"world:={task['world']}",
                    f"goal_x:={task['goal'][0]}", f"goal_y:={task['goal'][1]}",
                    'v_max:=0.28', f"spawn_z:={task.get('spawn_z', 0.65)}", 'drive_mode:=angle',
                    'control_mode:=direct', 'startup_spin:=false',
                    'startup_spin_deg:=0.0', 'escape_selector:=sa',
                    f'escape_csv:={out / "escape.csv"}',
                    f'debug_dir:={out / "debug" / algo}',
                    'dump_every:=600', 'dump_max:=3',
                    f'log_csv:={csv}',
                ]
            print('RUN', task['id'], algo, ' '.join(cmd))
            if args.dry_run:
                continue
            env = os.environ.copy()
            env['HOME'] = str(HERE / 'ros_home')
            env['ROS_HOME'] = str(HERE / 'ros_home' / 'ros')
            (HERE / 'ros_home').mkdir(parents=True, exist_ok=True)
            with open(log, 'w') as f:
                p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT,
                                     start_new_session=True, env=env)
                try:
                    time.sleep(task['timeout_s'] * args.wall_scale)
                finally:
                    try:
                        os.killpg(os.getpgid(p.pid), signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    time.sleep(3)
                    try:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                    except ProcessLookupError:
                        pass
            subprocess.run(['pkill', '-9', '-f', '[g]z-sim-main'],
                           check=False)
            print('DONE', csv, csv.stat().st_size if csv.exists() else 'MISSING')


if __name__ == '__main__':
    main()
