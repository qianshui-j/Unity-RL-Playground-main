import math
import pytest
from x2_grasp.retreat_control import displacement, check_envelope, needs_settle, arrived, command


@pytest.mark.parametrize("yaw", [0, math.pi/2, -math.pi/2, math.pi, -2.1])
def test_backward_distance_for_any_map_heading(yaw):
    result = displacement((2, 3, yaw), (2-.5*math.cos(yaw), 3-.5*math.sin(yaw), yaw))
    assert result == pytest.approx((.5, 0, 0))


@pytest.mark.parametrize("p,l,t", [(-.05, 0, 0), (.58, 0, 0), (.2, .16, 0), (.2, 0, .36), (float('nan'), 0, 0)])
def test_unrecoverable_deviation_aborts(p, l, t):
    with pytest.raises(RuntimeError): check_envelope(p, l, t, .5)


def test_gait_transient_requires_stop_and_cannot_itself_complete_retreat():
    check_envelope(.28, .02, .23, .5)
    assert needs_settle(.02, .23)
    assert not arrived(.28, .02, .23, .5)
    assert arrived(.52, .03, .09, .5)
    assert not arrived(.4, .03, .09, .5)
    assert not arrived(.52, .11, .09, .5)
    assert not arrived(.52, .03, .21, .5)


def test_speed_cap_ramp_and_distance_braking():
    assert command(0, .5, .8, 0, 0) == -.2
    assert -.8 <= command(.1, .5, .8, 2, .2) < 0
    assert command(.1, .5, .15, 2, 0) == -.15
    assert abs(command(.35, .5, .8, 2, .1)) < abs(command(.1, .5, .8, 2, .1))
    # Faster observed motion needs earlier zero, not a faster final approach.
    assert command(.3, .5, .8, 2, .35) == 0
    assert command(.48, .5, .8, 2, 0) == 0


def test_nan_speed_cannot_disable_stopping_rule():
    with pytest.raises(RuntimeError): command(.1, .5, .8, 1, float('nan'))
