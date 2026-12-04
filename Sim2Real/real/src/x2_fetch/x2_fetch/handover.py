"""Fixed, calibrated right-arm handover posture."""

from __future__ import annotations

import math


def _finite_vector(values, name, length):
    values = [float(value) for value in values]
    if len(values) != length or not all(math.isfinite(value) for value in values):
        raise ValueError(f"{name} must contain {length} finite values")
    return values


def plan_handover(current_arm_pos, cfg):
    """Return a full-joint goal with the calibrated right arm extended.

    The left arm is copied from the measured state.  The right arm is fixed to
    a target obtained from the robot's validated IK model; this first version
    deliberately avoids online IK and vision feedback during handover.
    """
    current = _finite_vector(current_arm_pos, "current_arm_pos", 14)
    right = _finite_vector(cfg["handover_fixed_right_arm"], "handover_fixed_right_arm", 7)
    goal = list(current)
    goal[7:] = right
    return [goal]
