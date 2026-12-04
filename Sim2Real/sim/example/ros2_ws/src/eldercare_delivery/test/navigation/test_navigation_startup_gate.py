"""A missing/stale Unity stream must not start Nav2 activation."""

import pytest
import json
from types import SimpleNamespace
from unittest.mock import Mock
from eldercare_delivery.navigation.startup_gate import NavigationStartupGate, observations_ready


@pytest.mark.parametrize(
    'received, clock, transform, ready',
    [
        (None, None, None, False),
        (10.0, 0.0, 0.0, False),
        (8.0, 5.0, 4.99, False),
        (10.0, 5.0, None, False),
        (10.0, 5.0, 4.0, False),
        (10.0, 5.0, 5.2, False),
        (10.0, 5.0, 4.99, True),
    ],
)
def test_requires_recent_clock_and_matching_tf(received, clock, transform, ready):
    assert observations_ready(received, clock, transform, 10.1) is ready


@pytest.mark.parametrize(
    'session,generation,reset',
    [
        ('player', 2, True),
        ('new_player', 1, True),
        ('player', 1, False),
    ],
)
def test_active_nav2_resets_for_a_new_localization_epoch(session, generation, reset):
    node = SimpleNamespace(epoch=('player', 1), started=True, needs_reset=False, buffer=Mock())
    NavigationStartupGate.receive_state(
        node,
        SimpleNamespace(
            data=json.dumps(
                dict(session_id=session, generation=generation, state='waiting_for_pose')
            )
        ),
    )
    assert node.needs_reset is reset
    assert node.buffer.clear.call_count == int(reset)
