import pytest

from x2_fetch.audio_gate import permits_audio


@pytest.mark.parametrize("data", [
    '{"stage":"idle"}', '{"stage":"idle","audio_enabled":false}',
    '{"stage":"idle","audio_enabled":"true"}',
    '{"stage":"outbound","audio_enabled":true}',
    '{"stage":"failed","audio_enabled":true}', '[]', 'null', '{',
])
def test_not_listening_without_ready_idle_state(data):
    assert not permits_audio(data, require_localization=True)


@pytest.mark.parametrize("stage", ["idle", "completed"])
def test_ready_idle_state_enables_audio(stage):
    assert permits_audio('{"stage":"%s","audio_enabled":true}' % stage,
                         require_localization=True)


def test_standalone_test_does_not_need_localization():
    assert permits_audio('{"stage":"idle"}')
    assert not permits_audio('{"stage":"accepting"}')
