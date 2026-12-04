"""Preserve vendor DDS peers and add this machine's actual Wi-Fi interface."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def prepare(template, output, interface='wifi0'):
    links = json.loads(subprocess.check_output(['ip','-j','-4','addr','show'],text=True))
    addresses = {a['local'] for link in links for a in link.get('addr_info',[]) if a.get('family')=='inet'}
    wifi = [a['local'] for link in links if link['ifname']==interface
            for a in link.get('addr_info',[]) if a.get('family')=='inet']
    if not wifi:
        raise RuntimeError(f'{interface} has no IPv4 address')
    tree = ET.parse(template)
    ns = 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'
    tag = lambda name: '{'+ns+'}'+name
    udp = 0
    for descriptor in tree.getroot().iter(tag('transport_descriptor')):
        if descriptor.findtext(tag('type')) != 'UDPv4': continue
        udp += 1
        limit = descriptor.find(tag('maxInitialPeersRange'))
        if limit is None: limit = ET.SubElement(descriptor,tag('maxInitialPeersRange'))
        limit.text = '64'
        whitelist = descriptor.find(tag('interfaceWhiteList'))
        if whitelist is None: whitelist = ET.SubElement(descriptor,tag('interfaceWhiteList'))
        keep = {a.text.strip() for a in whitelist if a.text and a.text.strip() in addresses}
        keep.update(wifi)
        for child in list(whitelist): whitelist.remove(child)
        for address in sorted(keep): ET.SubElement(whitelist,tag('address')).text = address
    if not udp: raise ValueError('Vendor DDS template contains no UDPv4 transport')
    ET.register_namespace('',ns)
    with tempfile.NamedTemporaryFile(dir=Path(output).parent,delete=False) as f:
        tree.write(f,encoding='utf-8',xml_declaration=True)
        temporary = f.name
    os.replace(temporary,output)
    print(f'Official DDS ready: {interface}={wifi[0]}')


if __name__ == '__main__':
    prepare(sys.argv[1], sys.argv[2], os.environ.get('X2_DDS_INTERFACE','wifi0'))
