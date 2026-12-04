import json
import threading
import urllib.request
from urllib.error import HTTPError
from http.server import ThreadingHTTPServer
import pytest
import yaml
from x2_fetch.official_editor import Store,handler
from x2_fetch.official_map import export_map,load_binding
from test_official_map import source


def test_editor_http_preserves_official_points_and_rejects_stale_or_invalid_edits(tmp_path):
    source(tmp_path/'vendor')
    scene=tmp_path/'scene'
    export_map(tmp_path/'vendor',scene,123,'301')
    store=Store(scene)
    server=ThreadingHTTPServer(('127.0.0.1',0),handler(store))
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    url=f'http://127.0.0.1:{server.server_port}'
    def save(payload,origin=None):
        headers={'Content-Type':'application/json'}
        if origin: headers['Origin']=origin
        return json.load(urllib.request.urlopen(urllib.request.Request(url+'/api/waypoints',
            data=json.dumps(payload).encode(),headers=headers),timeout=3))
    try:
        state=json.load(urllib.request.urlopen(url+'/api/state'))
        assert urllib.request.urlopen(url+'/api/map-image').read().startswith(b'\x89PNG')
        assert '官方地图' in urllib.request.urlopen(url).read().decode()
        point=dict(id='official_7_0',name='桌子',x=0.,y=0.,yaw=.369,official_task_id=7,
                   navigation=dict(max_speed=.8,target_radius=1.5))
        payload=dict(revision=state['route']['revision'],waypoints=[point])
        result=save(payload)
        assert result['route']['waypoints']==[point]
        assert load_binding(scene/'official_map.json',scene/'points.yaml')['map_id']==123
        with pytest.raises(HTTPError): save(payload)
        payload['revision']=result['route']['revision']
        point['navigation']['max_speed'] = 1.0
        with pytest.raises(HTTPError): save(payload)
        point['navigation']['max_speed'] = .8
        with pytest.raises(HTTPError): save(payload,'https://evil.invalid')
        point['x']=float('nan')
        with pytest.raises(HTTPError): save(payload)
        assert yaml.safe_load((scene/'points.yaml').read_text())['waypoints'][0]['x']==0.
    finally:
        server.shutdown();server.server_close();thread.join(2)
