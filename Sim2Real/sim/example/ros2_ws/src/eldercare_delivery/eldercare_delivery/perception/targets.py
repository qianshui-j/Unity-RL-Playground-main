"""Load the SDK catalog at the RGB adapter's composition boundary."""

from rcl_interfaces.msg import ParameterDescriptor
from x2_grasp.target_catalog import (
    DEFAULT_TARGET_NAMES,
    DEFAULT_TARGET_DESCRIPTIONS,
    DEFAULT_TARGET_ALIASES,
    DEFAULT_TARGET_GRIP_POSITIONS,
    DEFAULT_TARGET_PCM_PATHS,
    build_target_catalog,
)


def catalog_from_parameters(node):
    defaults = (
        ('target_names', DEFAULT_TARGET_NAMES),
        ('target_descriptions', DEFAULT_TARGET_DESCRIPTIONS),
        ('target_aliases', DEFAULT_TARGET_ALIASES),
        ('target_grip_close_positions', DEFAULT_TARGET_GRIP_POSITIONS),
        ('target_pcm_paths', DEFAULT_TARGET_PCM_PATHS),
    )
    values = [
        node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value
        for name, default in defaults
    ]
    return build_target_catalog(*values)
