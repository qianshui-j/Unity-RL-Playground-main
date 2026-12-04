from types import SimpleNamespace

import pytest

from x2_fetch.workflow import target_is_grasp_ready


def vector(frame, x, y, z):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame),
                           vector=SimpleNamespace(x=x, y=y, z=z))


@pytest.fixture
def config():
    return dict(base_frame='base_link', grasp_target_x_min=.24,
                grasp_target_x_max=.48, grasp_target_y_min=-.60,
                grasp_target_y_max=-.10)


def test_only_fresh_right_hand_target_is_ready(config):
    assert target_is_grasp_ready(vector('base_link', .35, -.20, .20), config, .1)
    assert not target_is_grasp_ready(vector('base_link', .35, .02, .20), config, .1)
    assert not target_is_grasp_ready(vector('base_link', .70, -.20, .20), config, .1)
    assert not target_is_grasp_ready(vector('camera', .35, -.20, .20), config, .1)
    assert not target_is_grasp_ready(vector('base_link', .35, -.20, .20), config, 1.01)


@pytest.mark.parametrize('xyz', [(float('nan'), -.2, .2), (.35, float('inf'), .2)])
def test_invalid_target_is_not_ready(config, xyz):
    assert not target_is_grasp_ready(vector('base_link', *xyz), config, .1)
