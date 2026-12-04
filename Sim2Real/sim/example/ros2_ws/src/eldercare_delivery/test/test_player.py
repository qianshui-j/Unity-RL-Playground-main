from pathlib import Path
import json
import pytest

from eldercare_delivery.runtime import player as MODULE


def test_player_path_and_window_settings_reach_player_without_round_override():
    config = dict(player_build='build/example/Player')
    command = MODULE.build_command(config, width=1600, height=900)
    assert Path(command[0]) == Path(__file__).resolve().parents[5] / 'build/example/Player'
    assert command[command.index('-screen-width') + 1] == '1600'
    assert command[command.index('-screen-height') + 1] == '900'
    assert not any('timeout' in value for value in command)
    assert config == dict(player_build='build/example/Player')


def test_ros_runtime_config_has_no_round_limit():
    config = json.loads(MODULE.DEFAULT_CONFIG.read_text())
    assert set(config) == {'player_build'}


def test_default_launch_uses_unity_work_area_sizing_and_custom_title_bar():
    command = MODULE.build_command(dict(player_build='build/example/Player'))
    assert '-screen-width' not in command
    assert '-screen-height' not in command
    assert '-popupwindow' in command


@pytest.mark.parametrize(('width', 'height'), [(0, 720), (1920, -1)])
def test_invalid_explicit_window_size_is_rejected(width, height):
    with pytest.raises(ValueError, match='must be positive'):
        MODULE.build_command(dict(player_build='build/example/Player'), width, height)


def test_player_cli_rejects_round_limit_setting(monkeypatch):
    monkeypatch.setattr('sys.argv', ['player', '--episode-timeout-seconds', '300'])
    with pytest.raises(SystemExit) as result:
        MODULE.main()
    assert result.value.code == 2
