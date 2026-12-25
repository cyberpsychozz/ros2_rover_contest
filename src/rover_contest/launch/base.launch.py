"""Base: MAVLink bridge and camera, without the driving node.

Started once and left running while the driving code is restarted. The nodes and their
parameters come from lane.launch.py, so there is only one place to change them.
"""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction


def _lane_launch():
    spec = spec_from_file_location('lane_launch', Path(__file__).with_name('lane.launch.py'))
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def generate_launch_description():
    lane = _lane_launch()
    arguments = [entity for entity in lane.generate_launch_description().entities
                 if isinstance(entity, DeclareLaunchArgument)]

    def base_nodes(context):
        return [node for node in lane._create_nodes(context)
                if node.node_executable != 'lane_follower']

    return LaunchDescription([*arguments, OpaqueFunction(function=base_nodes)])
