from pathlib import Path

import pytest

from eldercare_delivery.runtime.local_domain import has_local_dds_environment


def test_legacy_localhost_environment_is_recognized():
    assert has_local_dds_environment({'ROS_LOCALHOST_ONLY': '1'})


@pytest.mark.parametrize('configuration', ['cyclonedds.xml', 'cyclonedds-windows.xml'])
def test_bundled_cyclone_configuration_keeps_simulation_local(configuration):
    repository = Path(__file__).resolve().parents[5]
    assert has_local_dds_environment(
        {
            'ROS_LOCALHOST_ONLY': '0',
            'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
            'CYCLONEDDS_URI': str(repository / 'example/dds' / configuration),
        }
    )


@pytest.mark.parametrize(
    'xml',
    [
        '<CycloneDDS><Domain/></CycloneDDS>',
        '<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="192.168.1.2"/></Interfaces></General></Domain></CycloneDDS>',
        '<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/><NetworkInterface name="eth0"/></Interfaces></General></Domain></CycloneDDS>',
        '<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces><ExternalNetworkAddress>192.168.1.2</ExternalNetworkAddress></General></Domain></CycloneDDS>',
        '<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces></General><Discovery><Peers><Peer address="192.168.1.2"/></Peers></Discovery></Domain></CycloneDDS>',
        '<invalid',
    ],
)
def test_unrestricted_or_invalid_configuration_is_rejected(tmp_path, xml):
    configuration = tmp_path / 'cyclone.xml'
    configuration.write_text(xml)
    assert not has_local_dds_environment(
        {
            'ROS_LOCALHOST_ONLY': '0',
            'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
            'CYCLONEDDS_URI': str(configuration),
        }
    )


@pytest.mark.parametrize(
    'environment',
    [
        {},
        {'ROS_LOCALHOST_ONLY': '0'},
        {'ROS_LOCALHOST_ONLY': '0', 'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'},
        {'ROS_LOCALHOST_ONLY': '0', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'},
    ],
)
def test_missing_or_different_middleware_is_rejected(environment):
    assert not has_local_dds_environment(environment)
