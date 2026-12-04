"""Robot-initiated recognition works with no browser and never triggers grasp."""
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from urllib.request import Request, urlopen
import pytest
rclpy=pytest.importorskip('rclpy')
pytestmark=pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID')!='187' or os.environ.get('ROS_LOCALHOST_ONLY')!='1',
    reason='Isolated localhost domain 187 required')


def wait(predicate,seconds=15):
    end=time.monotonic()+seconds
    while not predicate():
        if time.monotonic()>end:raise AssertionError('timed out')
        time.sleep(.03)


@pytest.mark.parametrize('reply,count,log_failure',[
    ('name=bottle <bbox>400 300 600 700</bbox>',1,False),
    ('识别结果：\n```text\nname=bottle\n<bbox>400, 300,\n600, 700</bbox>\n```\n以上为水瓶。',1,False),
    ([{'type':'text','text':'name=bottle '},{'type':'text','text':'<bbox>400 300 600 700</bbox>'}],1,False),
    ('```text\nNONE\n```',0,False),
    ('unparseable response',None,False),
    (None,None,False),
    ('name=bottle <bbox>400 300 600 700</bbox>',1,True)])
def test_search_without_browser(tmp_path,reply,count,log_failure):
    from rclpy.node import Node
    from rclpy.action import ActionServer
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String,Header
    from x2_grasp.action import Grasp
    rclpy.init()
    source=Node('search_image_source')
    rgb=source.create_publisher(Image,'/aima/hal/sensor/rgbd_head_front/rgb_image',qos_profile_sensor_data)
    status=source.create_publisher(String,'/x2_fetch/status',QoSProfile(depth=1,
        reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    request=source.create_publisher(String,'/x2_fetch/search_request',10)
    frames,results,goals=[],[],[]
    source.create_subscription(Header,'/x2_fetch/search_frame',frames.append,qos_profile_sensor_data)
    source.create_subscription(String,'/x2_fetch/search_result',lambda m:results.append(json.loads(m.data)),10)
    active=[True];publish_rgb=[True]
    def tick():
        image=Image(width=200,height=200,step=600,encoding='bgr8',data=bytes(120000))
        image.header=Header(stamp=source.get_clock().now().to_msg(),frame_id='camera')
        if publish_rgb[0]:rgb.publish(image)
        status.publish(String(data=json.dumps(dict(web_grasp_enabled=False,vision_enabled=active[0],
            visual_approach=True,stage='visual_search' if active[0] else 'failed',search_session='session',
            error='' if active[0] else 'SEARCH_CAMERA_UNAVAILABLE: simulated stopped depth'))))
    source.create_timer(.05,tick)
    def grasp(handle):
        goals.append(handle);handle.abort();return Grasp.Result(success=False)
    server=ActionServer(source,Grasp,'/x2_fetch/web_grasp',grasp)
    executor=MultiThreadedExecutor(num_threads=3);executor.add_node(source)
    spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    config=tmp_path/'viewer.yaml'
    config.write_text('x2_grounding:\n  ros__parameters:\n    api_key: isolated-test\nx2_grasp_node:\n  ros__parameters:\n    grasp_plane_z: 0.18\n')
    response_root=tmp_path/'responses'
    if log_failure:response_root.write_text('unwritable directory')
    script='\n'.join(['import x2_fetch.camera_viewer as v',
        'save=v.persist_scan_response',
        'v.persist_scan_response=lambda record,logger: save(record,logger,root='+repr(str(response_root))+')',
        'v.ArkHttpClient.create_chat_completion=lambda *a,**kw: '+repr({'id':'test-response','choices':[{'finish_reason':'stop','message':{'content':reply}}]}),
        'v.main()'])
    log=(tmp_path/'viewer.log').open('w')
    process=subprocess.Popen([sys.executable,'-c',script,'--config',str(config),'--low-cpu','--port',str(port)],stdout=log,stderr=subprocess.STDOUT)
    try:
        wait(lambda:frames and request.get_subscription_count()>0,30)
        after=source.get_clock().now().nanoseconds
        request.publish(String(data=json.dumps(dict(id='request',session='session',after_ns=after))))
        wait(lambda:results)
        result=results[-1]
        assert result['id']=='request' and result['session']=='session'
        assert result['ok']==(count is not None),result
        if count is not None:
            assert result['bottle_count']==count and result['stamp_ns']>after
        else:assert '识别回复' in result['error']
        if not log_failure:
            records=[json.loads(p.read_text()) for p in response_root.glob('*.json')]
            assert len(records)==1
            record=records[0]
            assert record['stage']=='visual_search' and record['request_id']=='request'
            assert record['search_session']=='session' and record['image_stamp_ns']>after
            assert record['response_id']=='test-response' and record['finish_reason']=='stop'
            assert record['parsed_count']==(count or 0)
            expected=reply if isinstance(reply,str) else ''.join(x['text'] for x in (reply or []))
            assert record['text']==expected and bool(record['error'])==(count is None)
            assert 'isolated-test' not in json.dumps(record)
        else:
            assert '识别诊断日志写入失败' in (tmp_path/'viewer.log').read_text()
        if count==0:
            # Exercise live subscription destruction/recreation after a failed
            # task, while images are arriving. No browser or actuator calls.
            for _ in range(10):
                active[0]=False
                wait(lambda:rgb.get_subscription_count()==0)
                assert process.poll() is None,(tmp_path/'viewer.log').read_text()
                old=len(frames);active[0]=True
                wait(lambda:len(frames)>old)
            after=source.get_clock().now().nanoseconds
            request.publish(String(data=json.dumps(dict(id='after-recovery',session='session',after_ns=after))))
            wait(lambda:any(r['id']=='after-recovery' for r in results))
            assert results[-1]['ok'] and results[-1]['stamp_ns']>after
        if count==1:
            def get(path):
                with urlopen(f'http://127.0.0.1:{port}'+path,timeout=3) as response:return response.read()
            assert get('/frame.jpg').startswith(b'\xff\xd8')
            active[0]=False
            wait(lambda:'simulated stopped depth' in json.loads(get('/status'))['fetch_message'])
            before=json.loads(get('/status'))['frames']
            wait(lambda:json.loads(get('/status'))['frames']>before)
            assert get('/frame.jpg').startswith(b'\xff\xd8')  # Still live after task failure.
            def post(path,body):
                req=Request(f'http://127.0.0.1:{port}'+path,data=json.dumps(body).encode())
                with urlopen(req,timeout=5) as response:return json.loads(response.read())
            scanned=post('/scan',{})
            assert scanned['ok'] and len(scanned['detections'])==1,scanned
            status_now=json.loads(get('/status'))
            assert not status_now['fetch_enabled'] and status_now['fetch_stage']=='failed'
            assert len(json.loads(get('/detections'))['detections'])==1
            blocked=post('/grasp',{'index':0})
            assert not blocked['ok'] and '不能发起抓取' in blocked['error']
            assert not status_now['preview_stale']
            assert '抓取已禁用' in status_now['fetch_message']
            publish_rgb[0]=False
            time.sleep(1.2)
            stale=post('/scan',{})
            assert not stale['ok'] and not stale.get('busy') and '新鲜相机图像' in stale['error'],stale

            # No browser requests during the stale-image wait: low-CPU idle
            # unsubscribe may clear detections, while retaining preview pixels.
            wait(lambda:json.loads(get('/status'))['preview_stale'],5)
            assert get('/frame.jpg').startswith(b'\xff\xd8')  # Last frame survives actual stream loss.
            assert '最后一帧' in json.loads(get('/status'))['fetch_message']
        assert not goals
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=8)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        executor.shutdown(timeout_sec=3);spin.join(3);server.destroy()
        source.destroy_node();rclpy.shutdown();log.close()


def test_unhandled_viewer_exception_is_persisted_in_ros_log(tmp_path):
    config=tmp_path/'viewer.yaml'
    config.write_text('x2_grounding:\n  ros__parameters:\n    api_key: isolated-test\nx2_grasp_node:\n  ros__parameters:\n    grasp_plane_z: 0.18\n')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    script='''
import x2_fetch.camera_viewer as v
class BrokenExecutor(v.SingleThreadedExecutor):
    def spin(self):
        raise RuntimeError('isolated viewer exception probe')
v.SingleThreadedExecutor=BrokenExecutor
v.main()
'''
    env=dict(os.environ,ROS_LOG_DIR=str(tmp_path/'ros-logs'))
    result=subprocess.run([sys.executable,'-c',script,'--config',str(config),'--port',str(port)],
        env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=30)
    assert result.returncode!=0
    logs='\n'.join(p.read_text(errors='replace') for p in (tmp_path/'ros-logs').rglob('*.log'))
    assert 'Traceback' in logs and 'isolated viewer exception probe' in logs
