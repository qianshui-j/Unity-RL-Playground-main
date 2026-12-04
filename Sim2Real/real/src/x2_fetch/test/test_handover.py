import pytest

from x2_fetch.handover import plan_handover


def test_handover_uses_fixed_right_arm_and_measured_left_arm():
    fixed = [-0.49, 0.056, 0.003, -1.48, -1.71, -0.09, -0.39]
    goals = plan_handover([float(i) for i in range(14)], {
        "handover_fixed_right_arm": fixed,
    })
    assert goals == [list(range(7)) + fixed]


def test_handover_rejects_invalid_fixed_goal():
    with pytest.raises(ValueError, match="contain 7"):
        plan_handover([0.0] * 14, {
            "handover_fixed_right_arm": [0.0] * 6,
        })
