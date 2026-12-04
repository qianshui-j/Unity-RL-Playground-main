#!/usr/bin/env python3
"""Launch the simulation using its Unity-owned round settings."""

import argparse
import json
import os
from pathlib import Path


from .paths import config_directory, repository_root

ROOT = repository_root()
DEFAULT_CONFIG = config_directory() / 'runtime.json'


def build_command(config, width=None, height=None, log_file=None):
    player = ROOT / config['player_build']
    command = [
        str(player),
        '--x2-portable-grasp',
        '--grasp-bench',
        '--disable-bootstrap',
        '--ros-ip',
        '127.0.0.1',
        '--ros-port',
        '7447',
        '--sim-speed',
        '1',
        '--rgbd-hd',
        '--no-compressed-rgb',
        '--free-base',
        '--control-render-60hz',
        '-popupwindow',
        '-screen-fullscreen',
        '0',
    ]
    if width is not None or height is not None:
        width = 1920 if width is None else width
        height = 1080 if height is None else height
        if width <= 0 or height <= 0:
            raise ValueError('Window width and height must be positive.')
        command += ['-screen-width', str(width), '-screen-height', str(height)]
    if log_file is not None:
        command += ['-logFile', str(Path(log_file).resolve())]
    return command


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--player-build', help='Override the configured Player executable')
    parser.add_argument('--width', type=int, help='Override the Unity-managed recommended width')
    parser.add_argument('--height', type=int, help='Override the Unity-managed recommended height')
    parser.add_argument('--log-file', type=Path)
    parser.add_argument('--print-command', action='store_true')
    args = parser.parse_args()
    try:
        config = json.loads(args.config.read_text())
        if args.player_build is not None:
            config['player_build'] = args.player_build
        command = build_command(config, args.width, args.height, args.log_file)
    except (ValueError, KeyError, OSError) as error:
        parser.error(str(error))
    if args.print_command:
        print(json.dumps(command, ensure_ascii=False))
        return
    if not Path(command[0]).is_file():
        parser.error('Player build does not exist: ' + command[0])
    os.chdir(ROOT)
    os.execv(command[0], command)


if __name__ == '__main__':
    main()
