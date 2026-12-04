"""Reuse the installed guided-navigation launch defaults without starting a tour."""
from functools import lru_cache
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument


@lru_cache(maxsize=1)
def guided_profile():
    path = Path(get_package_share_directory("agibot_tour")) / "launch/guided_navigation.launch.py"
    spec = importlib.util.spec_from_file_location("x2_fetch_guided_profile", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # Constructing a launch description does not execute its nodes or actions.
    declarations = {
        action.name: action
        for action in module.generate_launch_description().entities
        if isinstance(action, DeclareLaunchArgument)
    }
    names = tuple(module.NAVIGATION_PASSTHROUGH_ARGUMENTS)
    missing = set(names) - declarations.keys()
    if missing:
        raise RuntimeError(f"guided navigation is missing launch defaults: {sorted(missing)}")
    return declarations, names


def validate_controller_tree(params_file, tree_file):
    """Reject literal controller/checker names absent from the supplied profile."""
    if not tree_file:
        return
    params = yaml.safe_load(Path(params_file).read_text(encoding="utf-8"))
    server = params["controller_server"]["ros__parameters"]
    fields = {"controller_id": "controller_plugins", "goal_checker_id": "goal_checker_plugins"}
    for follow in ET.parse(tree_file).iter("FollowPath"):
        for field, plugins in fields.items():
            selected = follow.get(field, "")
            if selected and "{" not in selected and selected not in server.get(plugins, []):
                raise RuntimeError(
                    f"导航行为树 {tree_file} 使用 {field}={selected}，但 {params_file} 未加载该插件；"
                    "请使用导览的 nav2_params_robot25_mppi.yaml 或配套的场景参数"
                )
