"""Exercise child ownership and cleanup without starting ROS or a detector."""

import json
import signal
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from eldercare_delivery.runtime import supervisor as runtime


@pytest.fixture
def environment(monkeypatch, tmp_path):
    workspace = tmp_path / 'ros2_ws'
    (workspace / 'install').mkdir(parents=True)
    (workspace / 'install/local_setup.bash').touch()
    config = tmp_path / 'detector.json'
    config.write_text(json.dumps({'model': 'pinned', 'revision': 'fixed'}))
    monkeypatch.setattr(runtime, 'detector_config', lambda: config)
    monkeypatch.setattr(runtime, 'workspace_root', lambda: workspace)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setattr(runtime, 'require_grasp_graph_absent', Mock())
    monkeypatch.setattr(runtime.subprocess, 'run', Mock())
    monkeypatch.setattr(runtime.time, 'sleep', lambda _: None)
    # The production runner targets Linux; supply its process-group primitive
    # when exercising the supervisor with fake children on Windows.
    monkeypatch.setattr(runtime.os, 'killpg', Mock(), raising=False)
    monkeypatch.setattr(
        sys, 'argv', ['grasp_runtime', '--worker-python', '/detector/python', 'execute:=true']
    )
    return tmp_path


def test_supervisor_runs_installed_modules_and_cleans_up_owned_worker(monkeypatch, environment):
    worker = SimpleNamespace(pid=101, poll=Mock(return_value=None), wait=Mock())
    graph = SimpleNamespace(pid=102, poll=Mock(return_value=0), returncode=0, wait=Mock())
    create = Mock(side_effect=[worker, graph])
    monkeypatch.setattr(runtime.subprocess, 'Popen', create)
    responses = iter([False, True])
    monkeypatch.setattr(runtime, 'health', lambda *_: next(responses))
    assert runtime.main() == 0
    worker_command = create.call_args_list[0].args[0]
    graph_command = create.call_args_list[1].args[0]
    assert worker_command[0] == '/detector/python'
    assert worker_command[1].endswith(
        'eldercare_delivery/perception/detector.py'
    ) or worker_command[1].endswith('eldercare_delivery\\perception\\detector.py')
    assert graph_command[:4] == ['ros2', 'launch', 'eldercare_delivery', 'grasp_nodes.launch.py']
    assert graph_command[-1] == 'execute:=true'
    assert graph_command.index(
        next(arg for arg in graph_command if arg.startswith('grasp_baseline_file:='))
    ) < graph_command.index(
        next(arg for arg in graph_command if arg.startswith('grasp_override_file:='))
    )
    assert all(call.kwargs['start_new_session'] for call in create.call_args_list)
    runtime.os.killpg.assert_called_once_with(worker.pid, signal.SIGTERM)
    worker.wait.assert_called_once_with(timeout=5)


def test_worker_failure_prevents_grasp_graph_startup(monkeypatch, environment):
    worker = SimpleNamespace(pid=101, poll=Mock(return_value=7), returncode=7, wait=Mock())
    create = Mock(return_value=worker)
    monkeypatch.setattr(runtime.subprocess, 'Popen', create)
    monkeypatch.setattr(runtime, 'health', lambda *_: False)
    with pytest.raises(RuntimeError, match='offline worker exited with status 7'):
        runtime.main()
    create.assert_called_once()
    runtime.os.killpg.assert_not_called()


def test_reuse_rejects_unproven_worker_without_starting_or_stopping_children(
    monkeypatch, environment
):
    monkeypatch.setattr(sys, 'argv', ['grasp_runtime', '--reuse-worker'])
    create = Mock()
    monkeypatch.setattr(runtime.subprocess, 'Popen', create)
    monkeypatch.setattr(runtime, 'health', lambda *_: False)
    with pytest.raises(RuntimeError, match='existing worker is absent'):
        runtime.main()
    create.assert_not_called()
    runtime.os.killpg.assert_not_called()


def test_shutdown_interrupts_graph_before_terminating_worker(monkeypatch, environment):
    worker = SimpleNamespace(pid=101, poll=Mock(return_value=None), wait=Mock())
    graph = SimpleNamespace(pid=102, poll=Mock(return_value=None), wait=Mock(), returncode=None)
    handlers = {}

    def register(kind, handler):
        previous = handlers.get(kind)
        handlers[kind] = handler
        return previous

    monkeypatch.setattr(runtime.signal, 'signal', register)

    def create(command, **options):
        if command[0] == 'ros2':
            handlers[signal.SIGINT](signal.SIGINT, None)
            return graph
        return worker

    monkeypatch.setattr(runtime.subprocess, 'Popen', create)
    responses = iter([False, True])
    monkeypatch.setattr(runtime, 'health', lambda *_: next(responses))
    assert runtime.main() == 130
    calls = runtime.os.killpg.call_args_list
    assert calls[0].args == (graph.pid, signal.SIGINT)
    assert calls[-1].args == (worker.pid, signal.SIGTERM)


@pytest.mark.parametrize('override,expected', [(None, '71'), ('72', '72')])
def test_supervisor_keeps_simulation_domain_for_discovery_and_children(
    monkeypatch, environment, override, expected
):
    monkeypatch.setenv('ROS_DOMAIN_ID', '71')
    arguments = ['grasp_runtime', '--reuse-worker', 'execute:=true']
    if override is not None:
        arguments = ['grasp_runtime', '--reuse-worker', '--ros-domain', override, 'execute:=true']
    monkeypatch.setattr(sys, 'argv', arguments)
    monkeypatch.setattr(runtime, 'health', lambda *_: True)
    graph = SimpleNamespace(pid=102, poll=Mock(return_value=0), returncode=0, wait=Mock())
    create = Mock(return_value=graph)
    monkeypatch.setattr(runtime.subprocess, 'Popen', create)
    assert runtime.main() == 0
    assert runtime.require_grasp_graph_absent.call_args.args[0]['ROS_DOMAIN_ID'] == expected
    assert create.call_args.kwargs['env']['ROS_DOMAIN_ID'] == expected
