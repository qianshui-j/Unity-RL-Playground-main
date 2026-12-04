"""Run production official imports and launch without the custom nav overlay."""
import os
import subprocess
import sys
import pytest


def test_official_imports_do_not_load_custom_navigation():
    pytest.importorskip('rclpy')
    script='''
import sys, importlib.abc
class RejectNavigation(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in ('agibot_tour','my_nav2_pointcloud_pkg','nav2_msgs'):
            raise AssertionError('Official code imported '+fullname)
sys.meta_path.insert(0,RejectNavigation())
import x2_fetch.node, x2_fetch.official_navigation, x2_fetch.official_slam, x2_fetch.official_editor
'''
    subprocess.run([sys.executable,'-c',script],check=True,timeout=15)
