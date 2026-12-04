import pytest
import yaml
from x2_fetch.navigation_parameters import (
    navigation_for_leg, navigation_from_official_site, validate_navigation)
from x2_fetch.workflow import resolve_fetch_destination


def test_import_resolve_and_return_independence(tmp_path):
    options = navigation_from_official_site({'site_range_radius': 1.5}, max_speed=.8)
    path = tmp_path/'points.yaml'
    path.write_text(yaml.safe_dump(dict(frame_id='map', waypoints=[dict(
        id='table', name='桌子', aliases=['桌上'], x=5.275, y=2.364, yaw=.369,
        navigation=options)]), allow_unicode=True))
    selected = resolve_fetch_destination('帮我去桌上拿瓶水', path)
    config = dict(official_max_speed=.2, official_target_radius=.25)
    assert navigation_for_leg(config, selected.navigation) == dict(max_speed=.8, target_radius=1.5)
    assert navigation_for_leg(config, selected.navigation, returning=True) == dict(max_speed=.2, target_radius=.25)
    config.update(official_use_point_navigation=False, official_target_radius=1.5)
    assert navigation_for_leg(config, selected.navigation) == dict(max_speed=.2, target_radius=1.5)
    assert navigation_from_official_site({'site_range_radius': 1.5}) == dict(target_radius=1.5)


@pytest.mark.parametrize('options', [None, [], {'max_speed': True}, {'max_speed': 0},
    {'max_speed': .81}, {'max_speed': float('nan')}, {'target_radius': .24},
    {'target_radius': float('inf')}, {'max_speeed': .8}])
def test_invalid_navigation_rejected(options):
    with pytest.raises(ValueError):
        validate_navigation(options)
