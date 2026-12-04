"""Per-destination official PNC settings, independent of ROS transport."""
import math


def validate_navigation(options):
    if not isinstance(options, dict) or set(options) - {'max_speed', 'target_radius'}:
        raise ValueError('navigation 只支持 max_speed 和 target_radius')
    for key, value in options.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'navigation.{key} 必须是有限数字')
        if key == 'max_speed' and not 0 < value <= .8:
            raise ValueError('navigation.max_speed 必须在 (0, 0.8] m/s')
        if key == 'target_radius' and value < .25:
            raise ValueError('navigation.target_radius 必须 >= 0.25 m')
    return dict(options)


def navigation_from_official_site(site, *, max_speed=None):
    """Preserve the vendor's occupied-goal radius; speed needs an explicit source."""
    options = {'target_radius': site['site_range_radius']}
    if max_speed is not None:
        options['max_speed'] = max_speed
    return validate_navigation(options)


def navigation_for_leg(config, point_options, *, returning=False):
    if returning:
        options = dict(max_speed=config.get('official_return_max_speed', .2),
                       target_radius=config.get('official_return_target_radius', .25))
    else:
        options = dict(max_speed=config['official_max_speed'], target_radius=config['official_target_radius'])
        if config.get('official_use_point_navigation', True):
            options.update(validate_navigation(point_options))
    return validate_navigation(options)
