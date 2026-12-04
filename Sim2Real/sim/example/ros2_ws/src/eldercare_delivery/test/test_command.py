from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from eldercare_delivery.runtime.command import CommandClient, CppCommandClient


REJECTED = 'C++ command publisher rejected the command stream'


def client():
    command = object.__new__(CommandClient)
    command.node = SimpleNamespace(wait=Mock())
    return command


def test_successful_command_returns_without_an_extra_wait(monkeypatch):
    metrics = {'frames_published': 50}
    execute = Mock(return_value=metrics)
    monkeypatch.setattr(CppCommandClient, '_execute', execute)
    command = client()
    assert command._execute('goal', lambda: False) is metrics
    execute.assert_called_once()
    command.node.wait.assert_not_called()


def test_rejected_unaccepted_goal_can_follow_previous_stream_cleanup(monkeypatch):
    execute = Mock(side_effect=[RuntimeError(REJECTED), {'frames_published': 50}])
    monkeypatch.setattr(CppCommandClient, '_execute', execute)
    command = client()
    assert command._execute('goal', lambda: False) == {'frames_published': 50}
    assert execute.call_count == 2
    command.node.wait.assert_called_once()


def test_persistent_rejection_is_bounded_and_remains_a_failure(monkeypatch):
    execute = Mock(side_effect=RuntimeError(REJECTED))
    monkeypatch.setattr(CppCommandClient, '_execute', execute)
    command = client()
    with pytest.raises(RuntimeError) as failure:
        command._execute('goal', lambda: False)
    assert str(failure.value) == REJECTED
    assert execute.call_count == 3
    assert command.node.wait.call_count == 2


@pytest.mark.parametrize('error', [RuntimeError('watchdog deadline'), InterruptedError('canceled')])
def test_an_accepted_stream_failure_is_never_replayed(monkeypatch, error):
    execute = Mock(side_effect=error)
    monkeypatch.setattr(CppCommandClient, '_execute', execute)
    command = client()
    with pytest.raises(type(error), match=str(error)):
        command._execute('goal', lambda: False)
    execute.assert_called_once()
    command.node.wait.assert_not_called()


def test_stop_while_waiting_for_rejected_goal_blocks_resubmission(monkeypatch):
    execute = Mock(side_effect=RuntimeError(REJECTED))
    monkeypatch.setattr(CppCommandClient, '_execute', execute)
    command = client()
    stopped = [False]
    command.node.wait.side_effect = lambda *_args: stopped.__setitem__(0, True)
    with pytest.raises(InterruptedError, match='before submission'):
        command._execute('goal', lambda: stopped[0])
    execute.assert_called_once()
