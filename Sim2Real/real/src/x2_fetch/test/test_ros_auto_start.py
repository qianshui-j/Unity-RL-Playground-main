"""One startup task, without ASR, and no automatic restart after cancellation."""
import json
import os

import pytest

rclpy = pytest.importorskip('rclpy')
pytestmark = pytest.mark.skipif(
    os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
    reason='Isolated localhost domain 187 required')


@pytest.mark.parametrize('case', ['ready', 'cancel', 'unknown_destination'])
def test_startup_task_is_once_and_has_no_audio(tmp_path, monkeypatch, case):
    from x2_fetch.node import FetchNode
    points = tmp_path/'points.yaml'
    manifest = tmp_path/'official_map.json'
    points.write_text('frame_id: map\nofficial_map_id: 123\nofficial_map_sha256: test\n'
                      'waypoints: [{id: table, name: 桌子, x: 2, y: 3, yaw: 0}]\nroute: []\n')
    manifest.write_text(json.dumps(dict(backend='aimdk', map_id=123, map_sha256='test')))
    destination = '不存在' if case=='unknown_destination' else '桌子'
    rclpy.init(args=['--ros-args', '-p', f'points_file:={points}',
        '-p', f'official_manifest:={manifest}', '-p', 'official_map_id:=123',
        '-p', 'navigation_backend:=official', '-p', 'startup_greeting:=true',
        '-p', f'startup_destination:={destination}'])
    node = FetchNode(); node.startup_timer.cancel()
    submitted, statuses = [], []
    localized = [False]
    monkeypatch.setattr(node.navigator, 'localized', lambda idle=False: localized[0])
    monkeypatch.setattr(node.status_pub, 'publish', lambda m: statuses.append(json.loads(m.data)))
    def run(pose):
        submitted.append(pose)
        node.stage('completed')
    monkeypatch.setattr(node, 'run', run)
    try:
        assert node.greeting_timer is None
        node.start_automatic_task()
        assert not node.startup_submitted and not submitted
        localized[0] = True
        node.start_automatic_task()
        assert not submitted  # Navigation transport has not become ready yet.
        node.ready = node.localized = True
        if case=='cancel':
            node.stop.set()
            assert not node.submit_task('去桌子拿水')
            assert node.stop.is_set() and node.worker is None
        node.start_automatic_task()
        if node.worker:node.worker.join(2)
        for _ in range(3):node.start_automatic_task()
        node.publish_status()
        assert not statuses[-1]['audio_enabled']
        if case=='ready':
            assert len(submitted)==1 and submitted[0].x==2 and node.phase=='completed'
        elif case=='cancel':
            assert not submitted and not node.startup_submitted
        else:
            assert not submitted and node.phase=='failed' and node.error
            assert node.startup_submitted
    finally:
        node.close(); node.destroy_node(); rclpy.shutdown()
