"""Official SLAM mapping/save/export/localization; never starts a velocity bridge."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _start(context):
    def value(k): return LaunchConfiguration(k).perform(context)
    name = value('map_name')
    if not name.strip() or any(c in name for c in ':\n\r/') or name in ('.','..'):
        raise ValueError('map_name 必须指定新的官方地图名称，且不能包含路径分隔符')
    scene = str(Path(value('scene_dir') or str(Path.home()/'x2_official_maps'/name)).expanduser())
    node = Node(package='x2_fetch', executable='official_slam', output='screen', parameters=[dict(
        mode=value('mode'), map_name=ParameterValue(name, value_type=str), scene_dir=scene, map_root=value('map_root'),
        start_editor=value('start_editor')=='true', editor_port=int(value('editor_port')))])
    return [node, RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='Official SLAM adapter exited'))]))]


def generate_launch_description():
    args = dict(mode='mapping', map_name='', scene_dir='',
                map_root='/agibot/data/var/MapManagerModule', start_editor='true', editor_port='8092')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v,
        **({'choices':['mapping','save','export','localization']} if k=='mode' else {}))
        for k,v in args.items()]+[OpaqueFunction(function=_start)])
