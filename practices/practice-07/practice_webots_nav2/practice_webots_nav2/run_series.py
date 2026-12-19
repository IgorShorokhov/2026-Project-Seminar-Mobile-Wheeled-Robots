import argparse
import os
import shutil
import select
import signal
import subprocess
import time


def stop_process_group(proc):
    if proc is None:
        return
    pgid = proc.pid
    for sig, wait_sec in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + wait_sec
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                break
            time.sleep(0.2)
        if proc.poll() is not None and sig != signal.SIGINT:
            break
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def check_no_active_sim():
    patterns = ['spawn_robot.launch.py', 'webots_tcp_client.py', 'run_experiment']
    for pat in patterns:
        res = subprocess.run(['pgrep', '-f', f'[{pat[0]}]{pat[1:]}'], capture_output=True, text=True)
        if res.returncode == 0 and res.stdout.strip():
            raise RuntimeError(
                f'Active process matching "{pat}" found (PIDs: {res.stdout.strip()}). '
                'Stop existing simulation before starting run_series.'
            )


FAIL_MARKS = ['process has died', 'Failed to activate controller', 'cannot be parsed']


def wait_launch_ready(launch_proc, log_path, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if launch_proc.poll() is not None:
            return False
        with open(log_path, 'r', encoding='utf-8', errors='replace') as f:
            text = f.read()
        if any(mark in text for mark in FAIL_MARKS):
            return False
        if any('[lifecycle_manager_navigation]' in line and 'Managed nodes are active' in line
               for line in text.splitlines()):
            return True
        time.sleep(1.0)
    return False


def run_single(run_idx, output_dir, time_limit, use_rviz, batch_size):
    run_name = f'run_{run_idx}'
    launch_log_path = os.path.join(output_dir, f'{run_name}_launch.log')
    exp_log_path = os.path.join(output_dir, f'{run_name}_experiment.log')

    launch_cmd = [
        'ros2',
        'launch',
        'practice_webots_nav2',
        'spawn_robot.launch.py',
        f'use_rviz:={use_rviz}',
        f'batch_size:={batch_size}',
    ]
    exp_cmd = [
        'ros2',
        'run',
        'practice_webots_nav2',
        'run_experiment',
        '--ros-args',
        '-p',
        f'run_name:={run_name}',
        '-p',
        f'output_dir:={output_dir}',
        '-p',
        f'time_limit:={time_limit}',
    ]

    print(f'=== Starting {run_name} ===', flush=True)
    launch_proc = None
    exp_proc = None
    with open(launch_log_path, 'w', encoding='utf-8') as launch_log, open(
        exp_log_path, 'w', encoding='utf-8'
    ) as exp_log:
        try:
            launch_proc = subprocess.Popen(
                launch_cmd,
                stdout=launch_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            if not wait_launch_ready(launch_proc, launch_log_path, 120.0):
                print(f'{run_name}: system did not start, will retry', flush=True)
                return None
            exp_proc = subprocess.Popen(
                exp_cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=0,
                start_new_session=True,
            )
            fd = exp_proc.stdout.fileno()
            deadline = time.monotonic() + time_limit + 120.0
            while exp_proc.poll() is None:
                ready, _, _ = select.select([fd], [], [], 0.2)
                if ready:
                    raw = os.read(fd, 4096)
                    if raw:
                        text = raw.decode('utf-8', errors='replace')
                        exp_log.write(text)
                        exp_log.flush()
                        print(text, end='', flush=True)
                if launch_proc.poll() is not None:
                    print(f'{run_name}: launch process exited unexpectedly', flush=True)
                    return False
                if time.monotonic() > deadline:
                    print(f'{run_name}: wall-clock timeout exceeded', flush=True)
                    return False
            while True:
                raw = os.read(fd, 4096)
                if not raw:
                    break
                text = raw.decode('utf-8', errors='replace')
                exp_log.write(text)
                exp_log.flush()
                print(text, end='', flush=True)
            ok = exp_proc.returncode == 0
            print(f'=== Finished {run_name}: success={ok} ===', flush=True)
            return ok
        finally:
            stop_process_group(exp_proc)
            stop_process_group(launch_proc)
            time.sleep(3.0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--output-dir', default='results')
    parser.add_argument('--time-limit', type=float, default=360.0)
    parser.add_argument('--batch-size', type=int, default=1000)
    parser.add_argument('--use-rviz', default='false')
    args = parser.parse_args()

    check_no_active_sim()

    output_dir = os.path.abspath(args.output_dir)
    os.makedirs(output_dir, exist_ok=True)
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('practice_webots_nav2')
    shutil.copy(os.path.join(share, 'config', 'nav2_params.yaml'), os.path.join(output_dir, 'nav2_params.yaml'))
    with open(os.path.join(output_dir, 'series.txt'), 'w', encoding='utf-8') as f:
        f.write(f'batch_size={args.batch_size}\ntime_limit={args.time_limit}\nruns={args.runs}\n')

    results = []
    for i in range(1, args.runs + 1):
        ok = None
        for attempt in range(3):
            ok = run_single(i, output_dir, args.time_limit, args.use_rviz, args.batch_size)
            if ok is not None:
                break
            time.sleep(10.0)
        ok = bool(ok)
        results.append((f'run_{i}', ok))

    print('Summary:', results, flush=True)
    if not all(ok for _, ok in results):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
