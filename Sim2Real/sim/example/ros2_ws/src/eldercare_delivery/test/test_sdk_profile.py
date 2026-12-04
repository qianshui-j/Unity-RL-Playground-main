"""Parse the unchanged profile through the actual SDK without starting actions."""

import os

from eldercare_delivery.runtime.paths import config_directory
from eldercare_delivery.perception.targets import catalog_from_parameters


def test_original_sdk_parser_reads_profile_without_starting_actions():
    import rclpy
    from rclpy.context import Context
    from x2_grasp.grasp_parameters import parse_ros_params_into_args, validate_parameters

    profile = config_directory()
    context = Context()
    rclpy.init(
        args=[
            '--ros-args',
            '--params-file',
            str(profile / 'grasp/baseline.yaml'),
            '--params-file',
            str(profile / 'grasp/override.yaml'),
        ],
        context=context,
    )
    node = rclpy.create_node('readonly_delivery_profile_' + str(os.getpid()), context=context)
    adapter = rclpy.create_node('readonly_vision_profile_' + str(os.getpid()), context=context)
    try:
        parameters = parse_ros_params_into_args(node)
        validate_parameters(parameters)
        assert parameters.execute is True
        assert parameters.grasp_plane_z == 0.14523001108115546
        assert parameters.grasp_x_offset == 0.0
        assert parameters.duration == parameters.approach_duration == 1.0
        assert parameters.grip_close_seconds == 1.2
        assert parameters.initial_close_seconds == 0.5
        assert parameters.arm_side == 'right'
        assert parameters.initial_upward == 0.02
        assert parameters.backward == 0.01
        catalog = parameters.target_catalog
        assert catalog.names == ('cup', 'medicinebottle', 'medicinebox', 'milk')
        assert catalog.normalize('BOTTLE') == 'medicinebottle'
        assert catalog.normalize('milk_bottle') == 'milk'
        assert catalog.normalize('bread') == 'medicinebox'
        assert catalog.normalize('medicine_box') == 'medicinebox'
        description = catalog.spec('medicinebox').description
        assert all(word in description for word in ('upright', 'orange', 'pill box'))
        assert all(spec.pcm_path == 'grasp_complete.pcm' for spec in catalog.specs.values())
        adapted_catalog = catalog_from_parameters(adapter)
        assert adapted_catalog.specs == catalog.specs
        assert adapted_catalog.aliases == catalog.aliases
    finally:
        adapter.destroy_node()
        node.destroy_node()
        context.shutdown()
