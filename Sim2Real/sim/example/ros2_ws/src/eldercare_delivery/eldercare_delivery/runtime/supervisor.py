"""Supervise the local detector and the x2_grasp node group."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import urlopen
from ..perception.detector import DETECTION_CONTRACT_VERSION
from .local_domain import has_local_dds_environment

from .paths import detector_config, config_directory, workspace_root


def configuration_sha256(config):
    return hashlib.sha256(
        json.dumps(config, sort_keys=True, separators=(',', ':')).encode()
    ).hexdigest()


def health(port, expected):
    try:
        with urlopen(f'http://127.0.0.1:{port}/health', timeout=0.3) as response:
            data = json.loads(response.read(4096))
        return (
            isinstance(data, dict)
            and data.get('ready') is True
            and data.get('detection_contract_version') == DETECTION_CONTRACT_VERSION
            and all(data.get(key) == expected[key] for key in ('model', 'revision'))
            and data.get('config_sha256') == configuration_sha256(expected)
        )
    except (URLError, ValueError, TimeoutError, OSError):
        return False


def terminate(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGTERM)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def require_grasp_graph_absent(environment):
    output = subprocess.check_output(
        [
            'ros2',
            'node',
            'list',
            '--no-daemon',
            '--spin-time',
            '5',
            '--all',
        ],
        env=environment,
        text=True,
        timeout=15.0,
    )
    # Include retired node names so a process left running before an upgrade
    # cannot compete with the current grasp graph.
    owned = {
        '/x2_grasp_node',
        '/x2_rgbd_localizer',
        '/x2_command_publisher',
        '/local_vision',
        '/x2_sim_robot_hal',
        '/portable_local_vision',
    }
    existing = owned.intersection(line.strip() for line in output.splitlines())
    if existing:
        raise RuntimeError(
            'grasp runtime nodes already exist; complete original UI cleanup '
            'and stop the old runtime before starting another: ' + ', '.join(sorted(existing))
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--worker-python', default=sys.executable)
    parser.add_argument('--worker-config', type=Path, default=detector_config())
    parser.add_argument('--reuse-worker', action='store_true')
    parser.add_argument('--ros-domain', default=os.getenv('ROS_DOMAIN_ID', '70'))
    parser.add_argument(
        'launch_args', nargs='*', help='additional ros2 launch key:=value arguments'
    )
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('port must be 1..65535')
    workspace = workspace_root()
    if not (workspace / 'install/local_setup.bash').is_file():
        parser.error('build example/ros2_ws with colcon build and source install/setup.bash first')
    subprocess.run([sys.executable, str(workspace / 'verify_source.py')], check=True)
    environment = dict(os.environ, ROS_DOMAIN_ID=args.ros_domain)
    if not has_local_dds_environment(environment):
        parser.error('requires the configured loopback-only simulation DDS transport')
    require_grasp_graph_absent(environment)
    expected = json.loads(args.worker_config.read_text())
    worker = ros = None
    stop_requested = False

    def request_stop(*_):
        nonlocal stop_requested
        stop_requested = True

    previous_signals = {
        sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        if args.reuse_worker:
            if not health(args.port, expected):
                raise RuntimeError(
                    'existing worker is absent or has a different detector configuration'
                )
        else:
            if health(args.port, expected):
                raise RuntimeError('a worker is already running; use --reuse-worker explicitly')
            worker = subprocess.Popen(
                [
                    args.worker_python,
                    str(Path(__file__).resolve().parents[1] / 'perception/detector.py'),
                    '--config',
                    str(args.worker_config.resolve()),
                    '--serve',
                    '--port',
                    str(args.port),
                ],
                env=environment,
                start_new_session=True,
            )
            deadline = time.monotonic() + 120
            worker_ready = False
            while time.monotonic() < deadline and not stop_requested:
                worker_ready = health(args.port, expected)
                if worker_ready:
                    break
                if worker.poll() is not None:
                    raise RuntimeError(f'offline worker exited with status {worker.returncode}')
                time.sleep(0.2)
            if stop_requested:
                return 130
            if not worker_ready:
                raise RuntimeError('offline model did not become ready within 120 seconds')
        if stop_requested:
            return 130
        profile = config_directory()
        options = [
            'vision:=local',
            f'offline_endpoint:=http://127.0.0.1:{args.port}/detect',
            f'grasp_baseline_file:={profile / "grasp/baseline.yaml"}',
            f'grasp_override_file:={profile / "grasp/override.yaml"}',
        ]
        # ros2 run is already inside the sourced ROS/SDK environment. Its child
        # process can be supervised directly, without a container PID bridge.
        ros = subprocess.Popen(
            [
                'ros2',
                'launch',
                'eldercare_delivery',
                'grasp_nodes.launch.py',
                *options,
                *args.launch_args,
            ],
            env=environment,
            start_new_session=True,
        )
        while ros.poll() is None and not stop_requested:
            time.sleep(0.1)
        return 130 if stop_requested else ros.returncode
    finally:
        if ros is not None and ros.poll() is None:
            os.killpg(ros.pid, signal.SIGINT)
            try:
                ros.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
        terminate(ros)
        terminate(worker)
        for sig, handler in previous_signals.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
