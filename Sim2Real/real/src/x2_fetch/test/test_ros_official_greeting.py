"""Greeting must wait for actual official localization, not only its state flag."""
import json
import os
import threading
import pytest
rclpy=pytest.importorskip('rclpy')
pytestmark=pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID')!='187' or os.environ.get('ROS_LOCALHOST_ONLY')!='1',reason='localhost domain 187 required')


def test_official_greeting_waits_for_live_pose_then_opens_audio(tmp_path,monkeypatch):
    from x2_fetch.node import FetchNode
    from aimdk_msgs.srv import PlayTts
    from aimdk_msgs.msg import TaskMasterState
    points=tmp_path/'points.yaml';manifest=tmp_path/'official_map.json'
    points.write_text('frame_id: map\nofficial_map_id: 123\nofficial_map_sha256: test\nwaypoints: []\nroute: []\n')
    manifest.write_text(json.dumps(dict(backend='aimdk',map_id=123,map_sha256='test')))
    rclpy.init(args=['--ros-args','-p',f'points_file:={points}','-p',f'official_manifest:={manifest}',
        '-p','official_map_id:=123','-p','navigation_backend:=official','-p','startup_greeting:=true',
        '-p','greeting_requires_localization:=true','-p','require_navigation_ready:=false'])
    node=FetchNode();node.greeting_timer.cancel()
    spoken=[];statuses=[];entered=threading.Event();release=threading.Event()
    monkeypatch.setattr(node.status_pub,'publish',lambda m:statuses.append(json.loads(m.data)))
    def call(client,request):
        spoken.append(request.tts_req.text);entered.set()
        assert release.wait(3)
        response=PlayTts.Response();response.tts_resp.is_success=True
        return response
    monkeypatch.setattr(node,'call',call)
    try:
        # Reproduce the real failure: mode3/map301-style state, but no odometry.
        node.navigator.on_state(TaskMasterState(slam_state=3,loc_map_id=123,main_state=0))
        node.start_greeting()
        assert node.worker is None and spoken==[]
        node.publish_status();assert not statuses[-1]['audio_enabled']
        # Readiness predicate is independently tested with valid/stale odometry.
        monkeypatch.setattr(node.navigator,'localized',lambda idle=False:True)
        node.localized=True
        node.start_greeting();assert entered.wait(2)
        assert spoken==['你好，有什么需要帮忙的吗？']
        node.publish_status();assert not statuses[-1]['audio_enabled']
        release.set();node.worker.join(.1);assert node.worker.is_alive()
        node.worker.join(8);assert not node.worker.is_alive()
        assert node.phase=='idle' and statuses[-1]['audio_enabled']
        node.localized=False;node.publish_status()
        assert not statuses[-1]['audio_enabled']
    finally:
        release.set();node.close();node.destroy_node();rclpy.shutdown()
