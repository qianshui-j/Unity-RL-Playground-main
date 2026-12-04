"""Locate installed ROS resources and the simulator repository."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET


def package_share(name):
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError:
        get_package_share_directory = None
    if get_package_share_directory is not None:
        from ament_index_python.packages import PackageNotFoundError

        try:
            return Path(get_package_share_directory(name))
        except PackageNotFoundError:
            pass
    sources = workspace_root() / 'src'
    for manifest in sources.glob('*/package.xml'):
        if ET.parse(manifest).getroot().findtext('name') == name:
            return manifest.parent
    raise RuntimeError(f'ROS package is not installed: {name}; build and source the workspace')


def config_directory():
    return package_share('eldercare_delivery') / 'config'


def detector_config():
    return config_directory() / 'perception/offline_grounding.json'


def workspace_root():
    return repository_root() / 'example/ros2_ws'


def repository_root():
    configured = os.environ.get('X02_REPOSITORY_ROOT')
    if configured:
        return Path(configured).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent / 'example/setup.bash').is_file() and (
            parent / 'example/ros2_ws/src'
        ).is_dir():
            return parent
    raise RuntimeError('Set X02_REPOSITORY_ROOT to the repository root when installing outside it')
