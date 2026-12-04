"""Exercise the installed mode state machine with real, isolated ROS services."""
import os
import threading
import time
from types import MethodType, SimpleNamespace
import pytest

rclpy = pytest.importorskip('rclpy')
pytestmark = pytest.mark.skipif(
    os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
    reason='requires isolated localhost ROS domain 187')


@pytest.mark.parametrize('case', [
    'already_ready', 'stand_from_locomotion', 'accepted_no_change', 'transition',
    'busy_then_success', 'never_changes', 'stuck_transition', 'rejected',
    'unexpected_mode', 'query_failure', 'cancel', 'arm_fault', 'unknown_result'])
def test_mode_handoff_with_ros_services(case):
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from aimdk_msgs.srv import GetMcAction, SetMcAction
    from x2_fetch.node import FetchNode

    rclpy.init()
    robot=Node('fake_mode_robot');client=Node('mode_handoff_client')
    desired='STAND_DEFAULT' if case=='stand_from_locomotion' else 'UPPERBODY_REMOTE_SPLIT'
    state=dict(mode=desired if case=='already_ready' else 'LOCOMOTION_DEFAULT'
               if case=='stand_from_locomotion' else 'STAND_DEFAULT', status=100, polls=0)
    requests=[];stop=threading.Event();messages=[];arms=[]
    def query(req,res):
        if requests:
            state['polls']+=1
            if case=='transition' and state['polls']>=4:
                state.update(mode=desired,status=100)
        res.header.code=5 if case=='query_failure' else 0
        res.info.action_desc=state['mode'];res.info.status.value=state['status']
        return res
    def change(req,res):
        requests.append((req.command.action_desc,state['status'],time.monotonic()))
        assert req.source=='x2_arm'
        res.response.header.code=0;res.response.status.value=1
        if case=='rejected':
            res.response.header.code=6;res.response.status.value=2
        elif case=='busy_then_success' and len(requests)==1:
            res.response.header.code=9;res.response.status.value=2
        elif case in ('transition','stuck_transition'):
            state.update(mode=desired,status=200)
        elif case=='unexpected_mode':state.update(mode='DAMPING_DEFAULT',status=100)
        elif case=='cancel':stop.set()
        elif case in ('never_changes','arm_fault','unknown_result'):pass
        elif case=='accepted_no_change' and len(requests)==1:pass
        else:state.update(mode=desired,status=100)
        return res
    robot.create_service(GetMcAction,'/test/mode/GetMcAction',query)
    robot.create_service(SetMcAction,'/test/mode/SetMcAction',change)
    host=SimpleNamespace(cfg={'execute':True},stop=stop,approach_controller=None,
        get_mode=client.create_client(GetMcAction,'/test/mode/GetMcAction'),
        set_mode=client.create_client(SetMcAction,'/test/mode/SetMcAction'),
        get_clock=client.get_clock,
        get_logger=lambda:SimpleNamespace(info=messages.append))
    def arm():
        arms.append(time.monotonic())
        if case=='arm_fault' and requests:raise RuntimeError('机械臂故障')
    host.read_arm=arm
    for name in ('check','wait','call'):
        setattr(host,name,MethodType(getattr(FetchNode,name),host))
    if case=='unknown_result':
        call=host.call
        def unknown(c,r):
            result=call(c,r)
            if c is host.set_mode:raise TimeoutError('模拟响应丢失，结果未知')
            return result
        host.call=unknown
    executor=MultiThreadedExecutor(num_threads=2)
    executor.add_node(robot);executor.add_node(client)
    spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
    try:
        errors={'never_changes':'current=STAND_DEFAULT/100.*attempts=3/3',
                'stuck_transition':'current=UPPERBODY_REMOTE_SPLIT/200.*attempts=1/3',
                'rejected':'被拒绝.*code=6', 'unexpected_mode':'MODE_CHANGED.*DAMPING_DEFAULT',
                'query_failure':'GetMcAction查询失败.*code=5','cancel':'取消',
                'arm_fault':'机械臂故障','unknown_result':'结果未知'}
        if case in errors:
            with pytest.raises((RuntimeError,TimeoutError),match=errors[case]):FetchNode.mode(host,desired)
        else:FetchNode.mode(host,desired)
        count=0 if case in ('already_ready','query_failure') else 3 if case=='never_changes' else 2 if case in ('accepted_no_change','busy_then_success') else 1
        assert len(requests)==count
        assert all(status==100 for _,status,_ in requests)
        assert all(b[2]-a[2]>=2. for a,b in zip(requests,requests[1:]))
        assert messages and any('MC模式反馈' in m for m in messages)
        if requests and case!='unknown_result':assert any('MC模式请求返回' in m for m in messages)
    finally:
        stop.set();executor.shutdown(timeout_sec=3.);spin.join(3.)
        client.destroy_node();robot.destroy_node();rclpy.shutdown()
