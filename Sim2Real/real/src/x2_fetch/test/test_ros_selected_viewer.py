"""Exercise HTTP selection, moving image tracking and final RGB-frame pinning."""
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from urllib.request import Request, urlopen
from urllib.error import URLError
import pytest
rclpy=pytest.importorskip('rclpy')
pytestmark=pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID')!='187' or os.environ.get('ROS_LOCALHOST_ONLY')!='1',
    reason='Isolated localhost domain 187 required')


def wait(predicate, seconds=10):
    end=time.monotonic()+seconds
    while not predicate():
        if time.monotonic()>end: raise AssertionError('timed out')
        time.sleep(.03)


@pytest.mark.parametrize('mode',['tracking','snapshot','snapshot_ambiguous','snapshot_tf_missing','snapshot_capture_loss','snapshot_no_pair','snapshot_missing'])
def test_viewer_tracks_selected_patch_and_locks_same_frame(tmp_path,monkeypatch,mode):
    import numpy as np
    from rclpy.node import Node
    from rclpy.action import ActionServer
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from std_msgs.msg import String, Header
    from std_srvs.srv import Trigger
    from geometry_msgs.msg import PolygonStamped, TransformStamped
    from tf2_ros import TransformBroadcaster
    from x2_grasp.action import Grasp
    from x2_grasp.grounding_node import GroundingNode
    rclpy.init(args=['--ros-args','-p','api_key:=isolated-test','-p','require_forced_frame:=true'])
    monkeypatch.setattr(GroundingNode,'_worker_loop',lambda self:None)
    source, grounding=Node('selected_image_source'),GroundingNode()
    group=ReentrantCallbackGroup()
    rgb=source.create_publisher(Image,'/aima/hal/sensor/rgbd_head_front/rgb_image',qos_profile_sensor_data)
    ready=source.create_publisher(Header,'/x2_rgbd_localizer/frame_ready',qos_profile_sensor_data)
    status=source.create_publisher(String,'/x2_fetch/status',QoSProfile(depth=1,
        reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    selected,boxes,locked=[],[],[]
    refresh_results=[]
    refresh=source.create_publisher(String,'/x2_fetch/reacquire_request',10)
    source.create_subscription(String,'/x2_fetch/reacquire_result',lambda m:refresh_results.append(json.loads(m.data)),10)
    info_pub=source.create_publisher(CameraInfo,'/aima/hal/sensor/rgbd_head_front/rgb_camera_info',qos_profile_sensor_data)
    tf=TransformBroadcaster(source)
    source.create_subscription(String,'/x2_fetch/selection',lambda m:selected.append(json.loads(m.data)),10)
    source.create_subscription(PolygonStamped,'/x2_rgbd_localizer/detection_bbox',boxes.append,10)
    lock=source.create_client(Trigger,'/x2_fetch/lock_selection',callback_group=group)
    patch=np.random.default_rng(12).integers(0,256,(80,40,3),dtype=np.uint8)
    offset=[0]
    phase=['waiting_for_selection'];snapshot=[False];blank=[False]
    pending_tf=[]
    initial_pair=[None];pair_at=[0.];goals=[]
    def tick():
        image=np.zeros((200,200,3),dtype=np.uint8)
        if not blank[0]:image[60:140,80+offset[0]:120+offset[0]]=patch
        msg=Image(width=200,height=200,step=600,encoding='bgr8',data=image.tobytes())
        msg.header=Header(stamp=source.get_clock().now().to_msg(),frame_id='camera')
        rgb.publish(msg)
        delayed=Header(stamp=rclpy.time.Time(nanoseconds=source.get_clock().now().nanoseconds-1_100_000_000).to_msg(),frame_id='camera')
        ready.publish(delayed)  # Advancing processed depth may be older than one second.
        info=CameraInfo(header=msg.header,width=200,height=200)
        info.k=[100.,0.,100.,0.,100.,100.,0.,0.,1.];info.distortion_model='plumb_bob';info.d=[0.]*5
        info_pub.publish(info)
        transform=TransformStamped(child_frame_id='camera');transform.header=Header(stamp=msg.header.stamp,frame_id='base_link')
        transform.transform.rotation.w=1.
        if mode=='snapshot_tf_missing' and phase[0]=='final_target_lock':
            pending_tf.clear()  # Current bottle detection no longer needs old-target projection TF.
        else:
            pending_tf.append((time.monotonic(),transform))
            while pending_tf and time.monotonic()-pending_tf[0][0]>=.1:
                tf.sendTransform(pending_tf.pop(0)[1])  # Exercise TF arriving after RGB.
        if initial_pair[0] is None and mode!='tracking':
            stamps={m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in boxes}
            pairs=[d for d in selected if d['valid'] and d['stamp_ns'] in stamps]
            if pairs:
                initial_pair[0]={k:pairs[0][k] for k in ('id','stamp_ns')};pair_at[0]=time.monotonic()
                if mode in ('snapshot_capture_loss','snapshot_no_pair'):blank[0]=True
        acknowledged=initial_pair[0]
        if mode=='snapshot_no_pair' or (mode=='snapshot_capture_loss' and time.monotonic()-pair_at[0]<.5):
            acknowledged=None
        status.publish(String(data=json.dumps(dict(web_grasp_enabled=True,vision_enabled=True,
            visual_approach=True,approach_backend='calibrated_mc' if mode=='tracking' else 'rgbd_odom_mc',
            selection_snapshot=acknowledged,stage=phase[0],approach_snapshot=snapshot[0],
            selection_id=selected[-1]['id'] if selected else ''))))
    source.create_timer(.05,tick,callback_group=group)
    def grasp(handle):
        goals.append(True)
        if mode=='snapshot_capture_loss':assert any(not d['valid'] for d in selected)
        if mode!='tracking':
            snapshot[0]=True;phase[0]='visual_align'
            time.sleep(.3)  # Allow status to reach viewer before replacing its image.
            before=len(selected);blank[0]=True
            time.sleep(.6)
            assert len(selected)==before  # No image tracker or invalid-selection stream during motion.
            blank[0]=False;offset[0]=8;phase[0]='final_target_lock'
            after=source.get_clock().now().nanoseconds
            refresh.publish(String(data=json.dumps(dict(request_id='arrival',selection_id=selected[-1]['id'],
                after_ns=after))))
            wait(lambda:refresh_results)
            reply=refresh_results[-1]
            if mode=='snapshot_missing':
                assert not reply['ok'] and '未识别到水瓶' in reply['error'],reply
                handle.abort();return Grasp.Result(success=False,error=reply['error'])
            assert reply['ok'],reply
            data=dict(id=reply['selection_id'],stamp_ns=reply['stamp_ns']);locked.append(data)
            wait(lambda:grounding._forced_image is not None)
            stamp=grounding._forced_image.header.stamp
            assert stamp.sec*10**9+stamp.nanosec==data['stamp_ns'] and data['stamp_ns']>after
            expected_box=(86,60,130,140) if mode=='snapshot_ambiguous' else (88,60,128,140)
            assert grounding._forced_pixel==expected_box
            handle.succeed();return Grasp.Result(success=True)
        offset[0]=8
        wait(lambda:boxes and abs(boxes[-1].polygon.points[0].x-88)<1)
        assert lock.wait_for_service(timeout_sec=3.)
        future=lock.call_async(Trigger.Request());wait(future.done)
        reply=future.result();assert reply.success,reply.message
        data=json.loads(reply.message);locked.append(data)
        wait(lambda:grounding._forced_image is not None)
        stamp=grounding._forced_image.header.stamp
        assert stamp.sec*10**9+stamp.nanosec==data['stamp_ns']
        assert grounding._forced_pixel==(88,60,128,140)
        handle.succeed();return Grasp.Result(success=True,target='bottle')
    server=ActionServer(source,Grasp,'/x2_fetch/web_grasp',grasp,callback_group=group)
    executor=MultiThreadedExecutor(num_threads=5);executor.add_node(source);executor.add_node(grounding)
    spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    config=tmp_path/'viewer.yaml'
    config.write_text('x2_grounding:\n  ros__parameters:\n    api_key: isolated-test\nx2_grasp_node:\n  ros__parameters:\n    grasp_plane_z: 0.18\n')
    scan_count=tmp_path/'scan_count'
    script="""
import x2_fetch.camera_viewer as v
from pathlib import Path
count_path=Path(COUNT_PATH)
save=v.persist_scan_response
v.persist_scan_response=lambda record,logger: save(record,logger,root=RESPONSE_ROOT)
def scan(*args,**kwargs):
    count=int(count_path.read_text())+1 if count_path.exists() else 1
    count_path.write_text(str(count))
    text='name=bottle <bbox>400 300 600 700</bbox>' if count==1 else 'name=bottle <bbox>440 300 640 700</bbox>'
    if AMBIGUOUS and count>1:text+='\\nname=bottle <bbox>430 300 650 700</bbox>'
    text='识别结果：\\n```text\\n'+text+'\\n```\\n以上为检测到的目标。'
    if MISSING and count>1:text='```text\\nNONE\\n```'
    return {'id':'selected-test','choices':[{'finish_reason':'stop','message':{'content':text}}]}
v.ArkHttpClient.create_chat_completion=scan
v.main()
""".replace('COUNT_PATH',repr(str(scan_count))).replace('AMBIGUOUS',repr(mode=='snapshot_ambiguous')).replace('MISSING',repr(mode=='snapshot_missing')).replace('RESPONSE_ROOT',repr(str(tmp_path/'responses')))
    log=(tmp_path/'viewer.log').open('w')
    process=subprocess.Popen([sys.executable,'-c',script,'--config',str(config),'--low-cpu','--port',str(port)],stdout=log,stderr=subprocess.STDOUT)
    def request(path,body=None):
        try:
            req=Request(f'http://127.0.0.1:{port}{path}',data=None if body is None else json.dumps(body).encode())
            with urlopen(req,timeout=15) as response:return response.read()
        except URLError:return None
    try:
        wait(lambda:request('/status'),30)
        request('/frame.jpg')
        wait(lambda:json.loads(request('/status') or b'{}').get('fetch_enabled'))
        scan=json.loads(request('/scan',{}));assert scan['ok'] and len(scan['detections'])==1
        result=json.loads(request('/grasp',{'index':0}))
        if mode=='snapshot_no_pair':
            assert not result.get('success') and not goals and not locked,result
        elif mode=='snapshot_missing':
            assert not result.get('success') and not locked,result
        else:
            assert result.get('success'),result
            assert locked
            if mode!='snapshot_capture_loss':assert all(item['valid'] for item in selected)
        count=1 if mode in ('tracking','snapshot_no_pair') else 2
        assert int(scan_count.read_text())==count
        records=[json.loads(p.read_text()) for p in (tmp_path/'responses').glob('*.json')]
        assert len(records)==count
        assert all(r['finish_reason']=='stop' and '```text' in r['text'] and not r['error'] for r in records)
        if count==2:
            final=next(r for r in records if r['request_id']=='arrival')
            assert final['stage']=='final_target_lock' and final['selection_id']==selected[-1]['id']
            assert final['parsed_count']==(0 if mode=='snapshot_missing' else 2 if mode=='snapshot_ambiguous' else 1)
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=8)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        executor.shutdown(timeout_sec=3);spin.join(3);server.destroy()
        grounding.stop();grounding.destroy_node();source.destroy_node();rclpy.shutdown();log.close()
