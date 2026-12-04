import os
import time
import pytest
rclpy=pytest.importorskip('rclpy')
pytestmark=pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID')!='187' or os.environ.get('ROS_LOCALHOST_ONLY')!='1',
    reason='Isolated localhost domain 187 required')


def test_task_identity_recovery_cancellation_and_stale_localization(monkeypatch,tmp_path):
    import json
    from rclpy.node import Node
    from rclpy.duration import Duration
    from aimdk_msgs.msg import PncTaskRequest, PncTaskResponse, TaskMasterState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from x2_fetch.official_navigation import OfficialNavigation
    rclpy.init()
    node=Node('official_navigation_protocol_test')
    manifest=tmp_path/'official_map.json'
    manifest.write_text(json.dumps(dict(map_sha256='test')))
    node.cfg=dict(official_map_id=123,official_max_speed=.2,official_target_radius=.25,execute=True,
                  official_manifest=str(manifest))
    nav=OfficialNavigation(node)
    sent=[]
    monkeypatch.setattr(nav.pub,'publish',lambda m:sent.append((m.task_request,m.task_id,m.map_id)))
    try:
        nav.active=PncTaskRequest(task_id=500,map_id=123,task_type=2,task_request=1)
        nav.on_reply(PncTaskResponse(task_id=499,map_id=123,task_type=2,task_status=4))
        assert nav.result is None and not nav.acked
        nav.on_reply(PncTaskResponse(task_id=500,map_id=999,task_type=2,task_status=4))
        assert nav.result is None and not nav.acked
        for status in (17,18,20,21,30):
            nav.on_reply(PncTaskResponse(task_id=500,map_id=123,task_type=2,task_status=status))
            assert nav.result is None and nav.acked
        assert sent==[]  # Recoverable blockage must not emit STOP.
        nav.cancel_active()
        assert sent==[(2,500,123)]*3
        nav.cancel_active()
        assert len(sent)==3
        nav.on_state(TaskMasterState(main_state=0,slam_state=3,loc_map_id=123))
        odom=Odometry()
        odom.header.frame_id='map'
        odom.header.stamp=node.get_clock().now().to_msg()
        odom.pose.pose.orientation.w=1.0
        nav.on_odom(odom)
        assert not nav.localized(idle=True)
        nav.on_map_status(String(data=json.dumps(dict(phase='map_loaded',map_id=123,map_sha256='test'))))
        assert nav.localized(idle=True)
        delayed=Odometry(); delayed.header.frame_id='map'
        delayed.header.stamp=(node.get_clock().now()-Duration(seconds=.521)).to_msg()
        delayed.pose.pose.orientation.w=1.0
        nav.on_odom(delayed)
        assert nav.localized(idle=True), '适配层不应再以0.5秒里程计年龄拒绝官方定位'
        nav.on_map_status(String(data=json.dumps(dict(phase='error',map_id=123,map_sha256='test'))))
        assert not nav.localized(idle=True)
        nav.on_map_status(String(data=json.dumps(dict(phase='map_loaded',map_id=123,map_sha256='test'))))
        before=nav.odom_at
        nav.on_odom(odom)
        assert nav.odom_at==before  # Replayed/latched samples cannot refresh readiness.
        nav.state_at=time.monotonic()-3
        assert not nav.localized()
        assert '2.5秒' in nav.localization_issue()
        nav.on_state(TaskMasterState(main_state=0,slam_state=3,loc_map_id=999))
        assert not nav.localized()
        assert nav.localization_issue()
    finally:
        nav.destroy();node.destroy_node();rclpy.shutdown()


@pytest.mark.parametrize('outcome',['success','failure','timeout','cancel'])
@pytest.mark.parametrize('pending_status', [18, 30])
def test_path_block_keeps_same_task_until_terminal_result_or_original_timeout(tmp_path,monkeypatch,outcome,pending_status):
    import json
    import threading
    from rclpy.node import Node
    from aimdk_msgs.msg import PncTaskResponse
    from x2_fetch.official_navigation import OfficialNavigation
    from x2_fetch.workflow import Pose
    rclpy.init();node=Node('official_block_recovery_test')
    manifest=tmp_path/'map.json';manifest.write_text(json.dumps(dict(map_sha256='test')))
    node.cfg=dict(official_map_id=123,official_max_speed=.2,official_target_radius=.25,
                  official_manifest=str(manifest),execute=True)
    nav=OfficialNavigation(node)
    monkeypatch.setattr(nav,'localized',lambda idle=False:True)
    monkeypatch.setattr(nav.pub,'get_subscription_count',lambda:1)
    blocked=threading.Event();cancel=threading.Event();sent=[];results=[]
    def publish(req):
        sent.append((req.task_request,req.task_id))
        if req.task_request==1:
            nav.on_reply(PncTaskResponse(task_id=req.task_id,map_id=123,task_type=2,task_status=pending_status))
            blocked.set()
    monkeypatch.setattr(nav.pub,'publish',publish)
    worker=threading.Thread(target=lambda:results.append(nav.navigate(Pose(1.,2.,.3),'map',.4,
        lambda:'canceled' if cancel.is_set() else None)))
    try:
        worker.start();assert blocked.wait(2)
        assert nav.acked and nav.result is None and len(sent)==1
        identifier=sent[0][1]
        if outcome=='cancel':cancel.set()
        elif outcome in ('success','failure'):
            for status in (20,1,pending_status,4 if outcome=='success' else 31):
                nav.on_reply(PncTaskResponse(task_id=identifier,map_id=123,task_type=2,task_status=status))
        worker.join(2);assert not worker.is_alive()
        assert results[0].succeeded==(outcome=='success')
        assert sum(kind==1 for kind,_ in sent)==1
        assert all(task==identifier for _,task in sent)
        assert len(sent)==(1 if outcome=='success' else 4)
    finally:
        cancel.set();worker.join(2);nav.destroy();node.destroy_node();rclpy.shutdown()
