"""Apply task-owned IK offsets to a copy of the SDK's parsed parameters."""

import copy
import math


def parameters_for_target(args, target, settings):
    canonical = args.target_catalog.normalize(target)
    if canonical is None:
        raise ValueError('unknown grasp target: ' + target)
    result = copy.copy(args)
    offsets = settings.get('target_ik_offsets_m', {})
    for name, values in offsets.items():
        if args.target_catalog.normalize(name) != name:
            raise ValueError('IK offsets must use a canonical SDK target: ' + name)
        if set(values) != {'forward', 'vertical'} or any(
            type(value) not in (int, float) or not math.isfinite(value) for value in values.values()
        ):
            raise ValueError('IK offsets must contain finite forward and vertical metres')
    if canonical in offsets:
        offset = offsets[canonical]
        result.grasp_x_offset += offset['forward']
        result.grasp_plane_z += offset['vertical']
    return result
