import json
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from x2_fetch.official_map import export_map, load_binding, world_to_pixel


def source(root, map_id=123):
    p=root/str(map_id)
    p.mkdir(parents=True)
    (p/'grid_map_info.txt').write_text('20\n3 2\n8 6\n')
    (p/'occupancy_map.yaml').write_text(yaml.safe_dump(dict(free_space=[241,229,224],obstacle=[189,166,157])))
    im=np.full((6,8,3),255,dtype=np.uint8)
    im[2,3]=[241,229,224]
    im[1,4]=[189,166,157]
    assert cv2.imwrite(str(p/'occupancy_map.png'),im)
    return p


def test_vendor_colours_unknown_space_and_pixel_coordinates(tmp_path):
    source(tmp_path/'vendor')
    scene=tmp_path/'scene'
    info,cfg,pgm=export_map(tmp_path/'vendor',scene,123,'厨房地图')
    assert pgm[2,3] == 254 and pgm[1,4] == 0 and pgm[0,0] == 205
    for u,v in [(3,2),(0,0),(7,5)]:
        x=cfg['origin'][0]+(u+.5)*cfg['resolution']
        y=cfg['origin'][1]+(6-1-v+.5)*cfg['resolution']
        assert x == pytest.approx((u-3)/20)
        assert y == pytest.approx(-(v-2)/20)
        assert world_to_pixel(info,x,y) == pytest.approx((u,v))
    assert load_binding(scene/'official_map.json',scene/'points.yaml')['map_id'] == 123


def test_export_preserves_edited_points_and_rejects_changed_map(tmp_path):
    vendor=source(tmp_path/'vendor')
    scene=tmp_path/'scene'
    export_map(tmp_path/'vendor',scene,123,'new')
    p=scene/'points.yaml'
    points=yaml.safe_load(p.read_text())
    points['waypoints']=[dict(id=1,name='桌子',x=.1,y=.2,yaw=0)]
    p.write_text(yaml.safe_dump(points))
    before=p.read_bytes()
    export_map(tmp_path/'vendor',scene,123,'new')
    assert p.read_bytes()==before
    (vendor/'grid_map_info.txt').write_text('20\n4 2\n8 6\n')
    with pytest.raises(ValueError,match='变更'):
        export_map(tmp_path/'vendor',scene,123,'new')
    assert p.read_bytes()==before


def test_fastlio_points_cannot_be_used_as_official_points(tmp_path):
    m=tmp_path/'official_map.json'
    m.write_text(json.dumps(dict(backend='aimdk',map_id=123,map_sha256='a')))
    p=tmp_path/'points.yaml'
    p.write_text('frame_id: map\nwaypoints: []\n')
    with pytest.raises(ValueError,match='FAST-LIO'):
        load_binding(m,p)
