"""Recognize the supported loopback-only DDS configurations."""

from pathlib import Path
import xml.etree.ElementTree as ET


def has_local_dds_environment(environment) -> bool:
    if environment.get('ROS_LOCALHOST_ONLY') == '1':
        return True
    if (
        environment.get('ROS_LOCALHOST_ONLY') != '0'
        or environment.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp'
    ):
        return False
    try:
        root = ET.parse(Path(environment['CYCLONEDDS_URI'])).getroot()
    except (KeyError, OSError, ET.ParseError):
        return False
    domains = root.findall('Domain')
    if root.tag != 'CycloneDDS' or len(domains) != 1:
        return False
    interfaces = domains[0].findall('./General/Interfaces/NetworkInterface')
    if len(interfaces) != 1 or interfaces[0].get('address') != '127.0.0.1':
        return False
    if 'name' in interfaces[0].attrib or interfaces[0].get('autodetermine', 'false') != 'false':
        return False
    # Reject alternate interface selectors or external locators overriding the
    # loopback declaration, including legacy Cyclone XML settings.
    if any(
        element.tag in ('NetworkInterfaceAddress', 'ExternalNetworkAddress', 'ExternalNetworkMask')
        for element in root.iter()
    ):
        return False
    return all(peer.get('address') in ('127.0.0.1', 'localhost') for peer in root.iter('Peer'))
