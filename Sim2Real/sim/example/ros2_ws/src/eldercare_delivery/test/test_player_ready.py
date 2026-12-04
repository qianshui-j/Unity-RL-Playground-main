import copy

import pytest


from eldercare_delivery.runtime import player_ready as MODULE


def ready_samples():
    return dict(
        control=(
            10.0,
            dict(
                state='ready',
                standing=True,
                owner='',
                hardware_ready=True,
                root_speed_mps=0.01,
                root_angular_speed_radps=0.02,
                episode_id=1,
                session_id='new',
            ),
        ),
        competition=(10.0, dict(state='ready', episode_id=1)),
    )


def test_player_startup_gate_does_not_require_or_command_ui():
    assert MODULE.player_is_ready(ready_samples(), 10.0)


@pytest.mark.parametrize(
    'topic,field,value',
    [
        ('control', 'state', 'running'),
        ('competition', 'state', 'running'),
        ('control', 'owner', 'held'),
        ('control', 'hardware_ready', False),
        ('control', 'episode_id', True),
        ('competition', 'episode_id', 2),
        ('control', 'session_id', ''),
    ],
)
def test_player_startup_rejects_lifecycle_or_identity_failures(topic, field, value):
    latest = copy.deepcopy(ready_samples())
    latest[topic][1][field] = value
    assert not MODULE.player_is_ready(latest, 10.0)


@pytest.mark.parametrize(
    'field,value',
    [('standing', False), ('root_speed_mps', 0.02), ('root_angular_speed_radps', 0.05)],
)
def test_ros_consumes_unity_ready_without_reconstructing_the_posture_gate(field, value):
    latest = ready_samples()
    latest['control'][1][field] = value
    assert MODULE.player_is_ready(latest, 10.0)


@pytest.mark.parametrize('topic', ['control', 'competition'])
def test_player_startup_rejects_stale_and_missing_feedback(topic):
    latest = ready_samples()
    latest[topic] = (9.5, latest[topic][1])
    assert not MODULE.player_is_ready(latest, 10.0)
    del latest[topic]
    assert not MODULE.player_is_ready(latest, 10.0)
