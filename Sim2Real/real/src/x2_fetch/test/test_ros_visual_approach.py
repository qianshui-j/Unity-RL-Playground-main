"""Real DDS/action/MC transport against a synthetic robot, isolated domain only."""
import copy
import gc
import json
import math
import os
import threading
import time
from types import SimpleNamespace

import pytest
import yaml
rclpy = pytest.importorskip('rclpy')
pytestmark = pytest.mark.skipif(
    os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
    reason='Isolated localhost domain 187 required')


@pytest.fixture(autouse=True)
def collect_closed_ros_contexts_between_cases():
    # Each case creates/destroys its own ROS context. Reclaim old cyclic Future
    # and executor objects before another case starts a timed MC command lease.
    gc.collect()
    yield
    gc.collect()


def wait(predicate, timeout=25):
    end = time.monotonic()+timeout
    while not predicate():
        if time.monotonic() >= end:
            raise AssertionError('timed out')
        time.sleep(.02)


@pytest.mark.parametrize('backend,outcome', [('calibrated_mc', name) for name in ['success', 'blocked', 'lost', 'cancel', 'old_depth',
    'wrong_id', 'no_progress', 'takeover', 'grid_stale', 'uncalibrated', 'release_failed',
    'diagonal', 'lease_expired', 'dynamic_obstacle',
    'search_visible','search_one','search_two','search_absent','search_error','search_old','search_timeout',
    'search_camera_lost','search_blocked','search_uncalibrated','rc_zero','rc_unselected',
    'expired_pnc','expired_rc','active_pnc','rc_priority','linkswarm','cancel_pending',
    'release_name_retained','retained_cancel','release_feedback_lost','movement_and_release_failed']]
    + [('rgbd_odom_mc', name) for name in ['success','diagonal','lost','cancel','no_progress',
        'takeover','release_failed','lease_expired','search_one','search_two','search_absent',
        'search_camera_lost','odom_stale','vision_stale','target_jump','delayed_vision','far','odom_jump','tf_lag',
        'nav_unavailable','search_nav_unavailable','nav_unavailable_return','rc_zero','rc_unselected',
        'arrival_height','arrival_missing','arrival_wrong_id','arrival_stale',
        'search_depth_delayed','search_depth_retry','search_depth_stuck',
        'odom_delayed','initial_vision_delayed','expired_pnc','expired_rc','active_pnc','rc_priority','linkswarm','cancel_pending','delayed_ack',
        'release_name_retained','retained_cancel','release_feedback_lost','movement_and_release_failed',
        'startup_sway','lateral_sway','heading_sway','delayed_start','short_move','speed_override','speed_cap','capture_tracking_lost',
        'budget_stop','budget_outside','budget_missing','budget_cancel','budget_release_failed','handoff_cancel',
        'correction_left','correction_right','correction_short','correction_cancel','correction_missing','correction_budget']])
def test_blocked_outbound_to_mc_approach_and_grasp(tmp_path, monkeypatch, backend, outcome):
    from approach_fixtures import profile_data
    from rclpy.node import Node
    from rclpy.action import ActionClient, ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import String, Header
    from std_srvs.srv import Trigger
    from nav_msgs.msg import Odometry, OccupancyGrid
    from geometry_msgs.msg import Vector3Stamped, TransformStamped
    from tf2_ros import TransformBroadcaster
    from aimdk_msgs.msg import (PncTaskRequest, PncTaskResponse, TaskMasterState,
        McCommonState, McLocomotionVelocity, McInputAction, JointStateArray, JointState)
    from aimdk_msgs.srv import SetMcInputSource
    from x2_arm.config import ARM_POS_ORDER
    from x2_grasp.action import Grasp
    from x2_fetch.node import FetchNode

    points, manifest, profile = tmp_path/'points.yaml', tmp_path/'map.json', tmp_path/'motion.yaml'
    points.write_text('frame_id: map\nofficial_map_id: 123\nofficial_map_sha256: test\n'
                      'waypoints: [{name: 桌子, x: 0.745, y: 0.0, yaw: 0.0}]\n')
    manifest.write_text(json.dumps(dict(backend='aimdk',map_id=123,map_sha256='test')))
    profile.write_text(yaml.safe_dump(profile_data()))
    independent = outcome in ('nav_unavailable','search_nav_unavailable','nav_unavailable_return')
    if outcome=='search_nav_unavailable':
        points.write_text(points.read_text().replace('x: 0.745, y: 0.0','x: 0.745, y: 0.3'))
    ros_args=['--ros-args', '-p', f'points_file:={points}', '-p', f'official_manifest:={manifest}',
        '-p', 'navigation_backend:=official', '-p', 'official_map_id:=123', '-p', 'execute:=true',
        '-p', 'visual_approach:=true', '-p', 'confirm_stopped:=false', '-p', 'announce:=false',
        '-p', f'approach_backend:={backend}']
    if backend=='calibrated_mc' and outcome not in ('uncalibrated','search_uncalibrated'):
        ros_args += ['-p',f'approach_profile:={profile}']
    search=outcome.startswith('search_')
    if search:ros_args += ['-p','search_before_selection:=true','-p','search_scan_timeout:=0.8']
    if outcome in ('search_depth_delayed','search_depth_retry'):
        ros_args += ['-p','search_scan_timeout:=5.0','-p','search_frame_wait_timeout:=0.5']
    if outcome=='speed_override':ros_args += ['-p','approach_mc_speed:=0.1']
    if outcome=='correction_budget':ros_args += ['-p','approach_distance_limit:=0.55']
    if outcome=='speed_cap':ros_args += ['-p','approach_max_speed:=0.2']
    if backend=='rgbd_odom_mc' and outcome=='no_progress':
        ros_args += ['-p','approach_timeout:=4.0']
    if outcome=='search_depth_stuck':ros_args += ['-p','search_frame_wait_timeout:=0.15']
    rclpy.init(args=ros_args)
    node, robot = FetchNode(), Node('approach_fake_robot')
    group = ReentrantCallbackGroup()
    event = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state = robot.create_publisher(TaskMasterState, '/task_master/state', event)
    odom = robot.create_publisher(Odometry, '/slam/lidar_odom', event)
    leg = robot.create_publisher(Odometry, '/aima/mc/leg_odometry', 10)
    mc = robot.create_publisher(McCommonState, '/aima/mc/common/state', 10)
    arms = robot.create_publisher(JointStateArray, '/aima/hal/joint/arm/state', 10)
    grids = robot.create_publisher(OccupancyGrid, '/test/approach_grid', 1)
    tf = TransformBroadcaster(robot)
    binding = robot.create_publisher(String, '/x2_official/status', latched)
    response = robot.create_publisher(PncTaskResponse, '/aima/pnc/pnc_task_response', event)
    selection = robot.create_publisher(String, '/x2_fetch/selection', 10)
    target = robot.create_publisher(Vector3Stamped, '/x2_rgbd_localizer/target_vector', 10)
    forced = robot.create_publisher(Header, '/x2_grasp/forced_bbox_ready', 10)
    camera = robot.create_publisher(Header,'/x2_fetch/search_frame',10)
    depth = robot.create_publisher(Header,'/x2_rgbd_localizer/frame_ready',10)
    search_reply = robot.create_publisher(String,'/x2_fetch/search_result',10)
    scans=[]
    pending_search=[None]
    def search_request(msg):
        request=json.loads(msg.data);scans.append(request);pending_search[0]=request
    robot.create_subscription(String,'/x2_fetch/search_request',search_request,10,callback_group=group)
    model = dict(x=0., y=0., yaw=0., target_x=.39 if outcome=='short_move' else .994 if outcome=='diagonal' else 1.001 if outcome in ('far','budget_outside') else .8, lost=False, frozen=False, source='', vx=0., vy=0., moving=False,
                 last_ns=robot.get_clock().now().nanoseconds,grid_at=0.,navigation_offline=False,
                 search_started=None,depth_stamp=robot.get_clock().now().to_msg())
    starts, stops, grasps, phases, velocities, actions = [], [], [], [], [], []
    registered_sources={}
    registered_names=[]
    acquisitions=[]
    release_yaws=[]
    pending_velocities=[]
    segment_velocities=[]
    model.update(sway_elapsed=0.,min_x=0.,max_y=0.,priority=0,timeout=1000,last_nonzero=0.,owned_at=0.,mc_stopped=False)
    if outcome in ('expired_pnc','active_pnc','cancel_pending'):
        model.update(source='pnc',priority=40)
    if outcome in ('rc_priority','expired_rc'):model.update(source='rc',priority=80)
    if outcome=='linkswarm':model.update(source='linkswarm',priority=90)
    rc_during_motion=[]
    upperbody_switches=[]
    standing_confirmed=[]
    approach_finished=[]
    approach=node.approach_selected_bottle
    def recorded_approach():
        result=approach()
        approach_finished.append(time.monotonic())
        if outcome=='handoff_cancel':threading.Timer(.1,node.stop.set).start()
        return result
    monkeypatch.setattr(node,'approach_selected_bottle',recorded_approach)
    def mode(desired):
        if desired=='STAND_DEFAULT' and approach_finished:
            assert not registered_sources
            standing_confirmed.append(time.monotonic())
        if desired=='UPPERBODY_REMOTE_SPLIT' and node.phase=='grasp_ready':
            assert approach_finished and not registered_sources
            assert standing_confirmed and time.monotonic()-standing_confirmed[-1]>=.5
            upperbody_switches.append(time.monotonic())
        if not independent:return
        if node.phase=='outbound' and starts:
            model['navigation_offline']=True
            node.navigator.map_verified_at=0.
        elif node.phase=='holding_return' and outcome!='nav_unavailable_return':
            model['navigation_offline']=False
            wait(lambda:node.navigator.localized(idle=True))
    monkeypatch.setattr(node, 'mode', mode)
    if independent:
        from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
        def forbidden_map_pose(self):
            raise AssertionError('Direct MC must not read map TF')
        monkeypatch.setattr(RGBDOdomMCController,'world_pose',forbidden_map_pose)
    monkeypatch.setattr(node, 'read_arm', lambda: [0.]*14)
    monkeypatch.setattr(node, 'verify_arm_return', lambda: None)
    monkeypatch.setattr(node, 'retreat_after_grasp', lambda: node.stage('post_grasp_retreat'))
    monkeypatch.setattr(node, 'handover', lambda: None)
    # IK has independent real-solver tests; this test exercises the MC and task lifecycle.
    node.approach_preview = SimpleNamespace(check=lambda *args: None)
    if backend=='rgbd_odom_mc':
        def forbidden_grasp_preview(*args,**kwargs):
            raise AssertionError('Direct clearance approach must not run grasp IK')
        node.approach_preview.check=forbidden_grasp_preview
        monkeypatch.setattr('x2_fetch.approach_grasp_preview.GraspPreview',forbidden_grasp_preview)
        selected_observation=node.selected_snapshot_observation
        initial_snapshot_reads=[]
        def before_capture_only(*args,**kwargs):
            initial_snapshot_reads.append(True)
            assert len(initial_snapshot_reads)==1, 'Correction reused the initial click frame'
            assert getattr(node.approach_controller,'fixed_target',None) is None, 'Movement re-read visual target'
            return selected_observation(*args,**kwargs)
        monkeypatch.setattr(node,'selected_snapshot_observation',before_capture_only)
    renewal_pauses=[]
    if outcome=='correction_short' and backend=='rgbd_odom_mc':
        from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
        original_move=RGBDOdomMCController.move
        def rounded_lateral(self,dx,dy,*args,**kwargs):
            if len(registered_names)>0:
                assert kwargs['lateral'], 'Planner lost lateral correction intent'
                dx+=1.3877787807814457e-17
            return original_move(self,dx,dy,*args,**kwargs)
        monkeypatch.setattr(RGBDOdomMCController,'move',rounded_lateral)
    if outcome in ('lease_expired','movement_and_release_failed'):
        from x2_fetch.visual_approach_controller import VisualApproachController
        health=VisualApproachController.health
        delayed=[]
        pause=VisualApproachController.pause_expired_command
        def record_pause(self,generation):
            result=pause(self,generation)
            if result:renewal_pauses.append(True)
            return result
        monkeypatch.setattr(VisualApproachController,'pause_expired_command',record_pause)
        def delayed_health(self,ownership=True):
            watchdog=threading.current_thread().name=='x2-align-watchdog'
            selected=not watchdog
            if selected and any(self.lease[:2]) and not delayed:
                delayed.append(True)
                if outcome=='movement_and_release_failed':
                    raise RuntimeError('COMMAND_EXPIRED: synthetic failed command validation')
                time.sleep(.32)
            return health(self,ownership)
        monkeypatch.setattr(VisualApproachController,'health',delayed_health)
    stage = node.stage
    def recorded_stage(value):
        if value=='visual_search' and model['search_started'] is None:
            model['search_started']=time.monotonic()
        phases.append(value); stage(value)
    monkeypatch.setattr(node, 'stage', recorded_stage)

    def reply(req, status):
        response.publish(PncTaskResponse(task_id=req.task_id,map_id=123,task_type=2,task_status=status))
    def request(req):
        if req.task_request == 2:
            stops.append(req.task_id); reply(req,4); return
        starts.append(req)
        reply(req,13 if len(starts)==1 else 4)
    robot.create_subscription(PncTaskRequest, '/aima/te/pnc_task_request', request,
        QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT),callback_group=group)
    def source(req,res):
        actions.append(req.action.value)
        name=req.input_source.name
        if req.action.value==McInputAction.INPUTACTION_ADD:
            registered_names.append(name)
            registered_sources[name]=dict(enabled=False,priority=req.input_source.priority,timeout=req.input_source.timeout)
        if req.action.value==McInputAction.INPUTACTION_ENABLE:
            registered_sources[name]['enabled']=True  # ENABLE never grants ownership.
        if req.action.value==McInputAction.INPUTACTION_DISABLE:release_yaws.append(model['yaw'])
        if req.action.value in (McInputAction.INPUTACTION_DISABLE,McInputAction.INPUTACTION_DELETE):
            if outcome in ('release_failed','movement_and_release_failed','budget_release_failed'):res.response.header.code=1
            else:
                if name in registered_sources:registered_sources[name]['enabled']=False
                if req.action.value==McInputAction.INPUTACTION_DELETE:
                    registered_sources.pop(name,None)
                    if outcome=='budget_cancel':node.stop.set()
                if model['source']==name:
                    model.update(vx=0.,vy=0.)
                    if outcome not in ('release_name_retained','retained_cancel'):
                        model.update(source='',priority=0)
                if outcome=='release_feedback_lost' and req.action.value==McInputAction.INPUTACTION_DELETE:
                    model['mc_stopped']=True
        return res
    robot.create_service(SetMcInputSource,'/aimdk_5Fmsgs/srv/SetMcInputSource',source,callback_group=group)
    def velocity(msg):
        if msg.source=='rc':
            if model['moving'] and model['source'].startswith('x2.fetch.align.'):
                rc_during_motion.append((msg.forward_velocity,msg.lateral_velocity,msg.angular_velocity))
            return  # Synthetic MC applies only its selected source.
        velocities.append((msg.forward_velocity,msg.lateral_velocity))
        segment_velocities.append((len(registered_names),msg.forward_velocity,msg.lateral_velocity))
        entry=registered_sources.get(msg.source)
        if not entry or not entry['enabled']:return
        nonzero=bool(msg.forward_velocity or msg.lateral_velocity or msg.angular_velocity)
        if nonzero and msg.source!=model['source']:
            expired=time.monotonic()-model['last_nonzero']>model['timeout']/1000.
            if not model['source'] or expired or entry['priority']>model['priority']:
                acquisitions.append((model['source'],msg.source))
                model.update(source=msg.source,priority=entry['priority'],timeout=entry['timeout'],owned_at=time.monotonic())
        if outcome=='cancel_pending' and nonzero:node.stop.set()
        if msg.source!=model['source']:return
        if nonzero:model['last_nonzero']=time.monotonic()
        if outcome=='delayed_ack' and time.monotonic()-model['owned_at']<.3:
            pending_velocities.append((msg.forward_velocity,msg.lateral_velocity))
        model['vx'],model['vy']=msg.forward_velocity,msg.lateral_velocity
        if msg.forward_velocity or msg.lateral_velocity:
            if independent:
                assert model['navigation_offline'] and not node.navigator.localized(idle=True)
            model['moving']=True
            if outcome=='lost':model['lost']=True
            if outcome in ('cancel','retained_cancel') or (outcome=='correction_cancel' and len(registered_names)>1):node.stop.set()
            # Exercise loss AFTER acknowledgement, not rc winning the initial arbitration.
            if outcome=='takeover' and node.approach_controller.owned:
                model.update(source='rc',priority=80,last_nonzero=time.monotonic())
    robot.create_subscription(McLocomotionVelocity,'/aima/mc/locomotion/velocity',velocity,10,callback_group=group)
    if outcome in ('rc_zero','rc_unselected','expired_rc'):
        rc_pub=robot.create_publisher(McLocomotionVelocity,'/aima/mc/locomotion/velocity',10)
        def broadcast_rc():
            msg=McLocomotionVelocity();msg.header.stamp=robot.get_clock().now().to_msg();msg.source='rc'
            if outcome=='rc_unselected':
                msg.forward_velocity=.02;msg.angular_velocity=.01
            rc_pub.publish(msg)
        robot.create_timer(.02,broadcast_rc,callback_group=group)

    capture_history=[]
    leg_history=[]
    def observation():
        header = Header(stamp=robot.get_clock().now().to_msg(), frame_id='base_link')
        world_x, world_y = model['target_x'], (.212 if outcome=='diagonal' else -.60 if outcome=='correction_right' else .045 if outcome.startswith('correction_') else -.35)-model['y']
        c,s=math.cos(model['yaw']),math.sin(model['yaw'])
        target_x, target_y = c*world_x+s*world_y, -s*world_x+c*world_y
        capture_history.append((copy.deepcopy(header), target_x, target_y))
        if outcome in ('delayed_vision','tf_lag') or (outcome=='initial_vision_delayed' and node.phase=='waiting_for_selection'):
            lag=1_100_000_000 if outcome=='initial_vision_delayed' else 280_000_000
            cutoff=robot.get_clock().now().nanoseconds-lag
            older=[v for v in capture_history if v[0].stamp.sec*10**9+v[0].stamp.nanosec<=cutoff]
            if not older:return {},header
            header,target_x,target_y=copy.deepcopy(older[-1])
        if outcome=='vision_stale' and model['moving']:
            header.stamp.sec-=2
        stamp = header.stamp.sec*10**9+header.stamp.nanosec
        data = dict(id='selected-bottle',stamp_ns=stamp,valid=not model['lost'],error='lost')
        selection.publish(String(data=json.dumps(data)))
        msg = Vector3Stamped(header=header)
        msg.vector.x, msg.vector.y, msg.vector.z = target_x, target_y, .2
        if outcome=='target_jump' and model['moving']:msg.vector.x+=.2
        if outcome=='arrival_height' or outcome in ('correction_left','correction_right','correction_short'):
            msg.vector.z=.161 if model['moving'] else .2767103871
        target.publish(msg)
        return data, header
    def tick():
        now=robot.get_clock().now()
        if outcome in ('active_pnc','cancel_pending','rc_priority') or (model['source']=='rc' and outcome!='expired_rc'):
            model['last_nonzero']=time.monotonic()
        if time.monotonic()-model['last_nonzero']>model['timeout']/1000.:
            model.update(vx=0.,vy=0.)  # Timeout stops motion but retains the source name.
        dt=(now.nanoseconds-model['last_ns'])/1e9
        model['last_ns']=now.nanoseconds
        offline=model['navigation_offline']
        state.publish(TaskMasterState(main_state=5 if offline else 0,slam_state=0 if offline else 3,loc_map_id=0 if offline else 123))
        if not offline:
            binding.publish(String(data=json.dumps(dict(phase='localized',map_id=123,map_sha256='test'))))
        if outcome!='no_progress' and model['source'].startswith('x2.fetch.align.'):
            if outcome=='heading_sway' and model['vx']>0:
                model['yaw']=.15 if len(registered_names)==1 else 0.
            c,s=math.cos(model['yaw']),math.sin(model['yaw'])
            delta=(c*model['vx']-s*model['vy'])*dt
            lateral=(s*model['vx']+c*model['vy'])*dt
            if outcome.startswith('correction_') and len(registered_names)>1 and abs(model['vy'])<=.3:
                lateral=0.  # Synthetic manufacturer dead zone, after ownership arbitration.
            if outcome=='delayed_start' and len(registered_names)==1 and time.monotonic()-model['owned_at']<3.4:
                delta=lateral=0.
            if outcome in ('startup_sway','lateral_sway') and model['vx']>0:
                # Physical displacement, published consistently in odometry and RGB-D.
                # Apply once per task, across any segment boundary.
                duration=.2 if outcome=='startup_sway' else .7
                sway_dt=min(dt,max(0.,duration-model['sway_elapsed']))
                model['sway_elapsed']+=sway_dt
                if outcome=='startup_sway':
                    delta=model['vx']*(dt-sway_dt)-.08*sway_dt
                else:
                    lateral+=.10*sway_dt
            if (outcome.startswith('budget_') and model['vx']>0
                    and node.approach_controller.owned and not model.get('budget_displaced')):
                # Real synthetic displacement, consistent in odometry and final RGB-D.
                # Cross the segment path budget while leaving a reachable bottle.
                delta+=.36;model['budget_displaced']=True
            if (outcome.startswith('correction_') and model['vx']>0
                    and node.approach_controller.owned and not model.get('correction_displaced')):
                delta+=.36
                lateral=(.08 if outcome=='correction_right' else .105 if outcome=='correction_short' else -.063)-model['y']
                model['correction_displaced']=True
            model['x']+=delta;model['target_x']-=delta;model['y']+=lateral
            model['min_x']=min(model['min_x'],model['x'])
            model['max_y']=max(model['max_y'],model['y'])
        header=Header(stamp=now.to_msg(),frame_id='map')
        if search and not (outcome=='search_camera_lost' and model['moving']):
            camera.publish(header)
            delayed=copy.deepcopy(header)
            if outcome=='search_depth_delayed':
                delayed.stamp=rclpy.time.Time(nanoseconds=now.nanoseconds-1_100_000_000).to_msg()
            if outcome=='search_depth_stuck':delayed.stamp=model['depth_stamp']
            paused=(outcome=='search_depth_retry' and model['search_started'] is not None
                    and time.monotonic()-model['search_started']<.8)
            if not paused:depth.publish(delayed)
        if pending_search[0] is not None and outcome!='search_timeout':
            request=pending_search[0];pending_search[0]=None
            count=0 if outcome in ('search_absent','search_camera_lost','search_blocked','search_uncalibrated') else int(len(scans)>={'search_one':2,'search_two':3,'search_nav_unavailable':2}.get(outcome,1))
            result=dict(id=request['id'],session=request['session'],ok=outcome!='search_error',
                        stamp_ns=now.nanoseconds,bottle_count=count,error='synthetic recognition failed')
            if outcome=='search_old':result['stamp_ns']=request['after_ns']-1
            search_reply.publish(String(data=json.dumps(result)))
        msg=Odometry();msg.header=header;msg.child_frame_id='base_link'
        msg.pose.pose.position.x=model['x'];msg.pose.pose.position.y=model['y']
        msg.pose.pose.orientation.z=math.sin(model['yaw']/2);msg.pose.pose.orientation.w=math.cos(model['yaw']/2)
        if not offline:odom.publish(msg)
        local=copy.deepcopy(msg);local.header.frame_id='leg_odom'
        if outcome=='tf_lag' or independent:local.child_frame_id='test_sensor'
        if outcome=='odom_jump' and model['moving']:local.pose.pose.position.x+=.5
        if outcome=='odom_delayed':
            leg_history.append(copy.deepcopy(local))
            cutoff=now.nanoseconds-200_000_000
            available=[m for m in leg_history if m.header.stamp.sec*10**9+m.header.stamp.nanosec<=cutoff]
            if available:leg.publish(available[-1])  # Delay the entire pose, not just its timestamp.
        elif not (outcome=='odom_stale' and model['moving']):leg.publish(local)
        transform=TransformStamped(header=header,child_frame_id='base_link')
        transform.transform.translation.x=model['x'];transform.transform.translation.y=model['y']
        transform.transform.rotation=copy.deepcopy(msg.pose.pose.orientation)
        if not offline:tf.sendTransform(transform)
        if outcome=='tf_lag' or independent:
            sensor=TransformStamped(child_frame_id='test_sensor')
            sensor.header.frame_id='base_link'
            sensor.header.stamp=rclpy.time.Time(nanoseconds=now.nanoseconds-(60_000_000 if outcome=='tf_lag' else 0)).to_msg()
            sensor.transform.rotation.w=1.;tf.sendTransform(sensor)
        common=McCommonState();common.header.stamp=header.stamp
        common.input_source.name=model['source'];common.action_info.action_desc='STAND_DEFAULT'
        common.input_source.priority=model['priority'];common.input_source.timeout=model['timeout']
        if outcome=='delayed_ack' and model['source'] and time.monotonic()-model['owned_at']<.3:
            common.input_source.name='pnc';common.input_source.priority=40
        common.action_info.status.value=100
        for bounds in (common.speed_status.forward_bounds,common.speed_status.lateral_bounds):
            bounds.min_value=-1.;bounds.max_value=1.
        if not model['mc_stopped']:mc.publish(common)
        arm=JointStateArray();arm.header.stamp=header.stamp
        arm.joints=[JointState(name=name) for name in ARM_POS_ORDER];arms.publish(arm)
        if backend=='calibrated_mc' and time.monotonic()-model['grid_at']>=.08 and not (outcome=='grid_stale' and model['moving']):
            model['grid_at']=time.monotonic()
            grid=OccupancyGrid(header=header);grid.info.resolution=.05
            grid.info.width=grid.info.height=80;grid.info.origin.position.x=grid.info.origin.position.y=-2.
            grid.info.origin.orientation.w=1.;grid.data=[0]*6400
            if outcome in ('blocked','search_blocked') or (outcome=='dynamic_obstacle' and model['moving']):
                grid.data[40*80+46]=100
            grids.publish(grid)
        if not model['frozen']: observation()
    robot.create_timer(.025,tick,callback_group=group)
    def lock(_req, res):
        model['frozen'] = True
        data, header = observation()
        if outcome == 'old_depth': data['stamp_ns'] -= 2*10**9
        if outcome == 'wrong_id': data['id'] = 'different-bottle'
        forced.publish(header)
        res.success, res.message = True,json.dumps(data)
        return res
    robot.create_service(Trigger,'/x2_fetch/lock_selection',lock,callback_group=group)
    refreshes=[]
    refresh_reply=robot.create_publisher(String,'/x2_fetch/reacquire_result',10)
    def reacquire(msg):
        request=json.loads(msg.data);refreshes.append(request)
        assert node.phase=='final_target_lock' and not registered_sources
        assert not model['vx'] and not model['vy']
        response=dict(request_id=request['request_id'],selection_id=request['selection_id'],ok=True)
        if outcome in ('arrival_missing','budget_missing') or (outcome=='correction_missing' and len(refreshes)>1):
            response.update(ok=False,error='没有匹配的瓶子')
        else:
            model['lost']=False
            if outcome=='vision_stale':model['moving']=False
            if outcome in ('delayed_vision','tf_lag'):
                time.sleep(.35)  # A post-request frame must reach the delayed camera first.
            model['frozen']=True
            data,header=observation();forced.publish(header)
            response['stamp_ns']=data['stamp_ns']
            if outcome=='arrival_wrong_id':response['selection_id']='other-bottle'
            if outcome=='arrival_stale':response['stamp_ns']=request['after_ns']-1
        refresh_reply.publish(String(data=json.dumps(response)))
    robot.create_subscription(String,'/x2_fetch/reacquire_request',reacquire,10,callback_group=group)
    def grasp(handle):
        assert not registered_sources and not model['vx'] and not model['vy']
        if independent:assert model['navigation_offline']
        grasps.append(handle.request.target); handle.succeed()
        return Grasp.Result(success=True,target='bottle')
    server = ActionServer(robot,Grasp,'/x2_fetch/backend_grasp',grasp,callback_group=group)
    client = ActionClient(robot,Grasp,'/x2_fetch/web_grasp',callback_group=group)
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node);executor.add_node(robot)
    spin = threading.Thread(target=executor.spin,daemon=True);spin.start()
    try:
        wait(lambda:node.ready and node.selection.get('valid'))
        assert client.wait_for_server(timeout_sec=3.)
        node.on_text(String(data='去桌子拿瓶水'))
        search_failure=outcome in ('search_absent','search_error','search_old','search_timeout',
                                   'search_camera_lost','search_blocked','search_uncalibrated','search_depth_stuck')
        if search_failure:
            wait(lambda:node.phase=='failed',20)
            reason={'search_absent':'SEARCH_NOT_FOUND','search_error':'SEARCH_RECOGNITION_FAILED',
                    'search_old':'SEARCH_RESULT_INVALID','search_timeout':'SEARCH_RECOGNITION_TIMEOUT',
                    'search_camera_lost':'SEARCH_CAMERA_UNAVAILABLE','search_depth_stuck':'SEARCH_CAMERA_UNAVAILABLE',
                    'search_blocked':'CLEARANCE_BLOCKED',
                    'search_uncalibrated':'CALIBRATION_REQUIRED'}[outcome]
            assert reason in node.error,node.error
            assert len(starts)==1 and not grasps and 'waiting_for_selection' not in phases
            if outcome=='search_absent':
                assert len(scans)==3 and phases.count('search_approach')==2
                assert 0<node.search_travelled<=.5 and model['source']==''
            elif outcome=='search_camera_lost':
                assert any(vx or vy for vx,vy in velocities) and velocities[-1]==(0.,0.)
                assert model['source']==''
            else:assert not actions and not velocities
            return
        wait(lambda:node.phase=='waiting_for_selection' and
             (backend!='rgbd_odom_mc' or node.selection_snapshot is not None))
        if outcome=='capture_tracking_lost':
            model['lost']=True
            wait(lambda:not node.selection.get('valid'))
            assert node.selection_snapshot is not None and not actions
        assert len(starts)==1 and len(stops)==3 and 'settling' not in phases
        if search:
            expected={'search_visible':0,'search_one':1,'search_two':2,'search_nav_unavailable':1,
                      'search_depth_delayed':0,'search_depth_retry':0}[outcome]
            assert phases.count('search_approach')==expected and len(scans)==expected+1
            assert model['source']=='' and 'visual_search' in phases
            if not expected:assert not actions
        sent = client.send_goal_async(Grasp.Goal(target='bottle'));wait(sent.done)
        assert sent.result().accepted
        result = sent.result().get_result_async();wait(result.done)
        success=outcome in ('success','diagonal','search_visible','search_one','search_two','delayed_vision','far','tf_lag',
                           'nav_unavailable','search_nav_unavailable','nav_unavailable_return','rc_zero','rc_unselected',
                           'search_depth_delayed','search_depth_retry','odom_delayed','initial_vision_delayed','expired_pnc','expired_rc','delayed_ack',
                           'release_name_retained','startup_sway','lateral_sway','heading_sway','delayed_start','short_move','speed_override','speed_cap','capture_tracking_lost','budget_stop','budget_outside','correction_left','correction_right','correction_short','arrival_height')
        if backend=='rgbd_odom_mc' and outcome in ('lost','vision_stale','lease_expired'):success=True
        assert result.result().result.success == success, node.error
        wait(lambda:node.phase in ('completed','failed'))
        if outcome=='nav_unavailable_return':
            assert grasps==['bottle'] and node.phase=='failed'
            assert '官方定位未就绪' in node.error and len(starts)==1
            assert model['source']=='' and velocities[-1]==(0.,0.)
            return
        if success:
            assert grasps==['bottle'] and node.phase=='completed'
            if outcome=='lease_expired':
                assert renewal_pauses and len(delayed)==1
            assert acquisitions  # First nonzero command, never ENABLE, acquired the source.
            if outcome=='heading_sway':assert release_yaws[0]>.14 and model['yaw']==0.
            if outcome=='startup_sway':assert model['min_x']<-.015
            if outcome=='lateral_sway':assert model['max_y']>.069
            if outcome in ('expired_pnc','expired_rc'):
                assert acquisitions[0][0]==('rc' if outcome=='expired_rc' else 'pnc')
            if outcome=='release_name_retained':
                assert len(registered_names)>1 and len(set(registered_names))==len(registered_names)
                assert model['source']==registered_names[-1] and not registered_sources
            if outcome=='delayed_ack':
                assert pending_velocities and max(math.hypot(*v) for v in pending_velocities)<=.040001
            if outcome in ('rc_zero','rc_unselected','expired_rc'):
                assert len(rc_during_motion)>20
                assert all(any(v) == (outcome=='rc_unselected') for v in rc_during_motion)
            assert len(starts)==2  # ONLY outbound and return; never PNC micro-goals
            assert model['x']>=(.015 if outcome=='short_move' else .32) and model['target_x']<=.48
            if backend=='rgbd_odom_mc':
                if outcome in ('budget_stop','correction_left','correction_right','correction_short'):
                    assert node.cfg['grasp_target_x_min']<=model['target_x']<=node.cfg['grasp_target_x_max']
                    assert model['target_x']-node.cfg['approach_body_front']>.22
                else:assert .17 <= model['target_x']-node.cfg['approach_body_front'] <= .221
                assert len(refreshes)==(2 if outcome in ('budget_outside','correction_left','correction_right','correction_short') else 1)
                configured=max(node.cfg['approach_mc_speed'],node.cfg['approach_mc_lateral_speed']) if outcome in ('correction_left','correction_right','correction_short') else node.cfg['approach_mc_speed']
                cruise=min(configured,node.cfg['approach_max_speed'])
                if outcome=='budget_stop':
                    assert 0<max(math.hypot(*v) for v in velocities)<=cruise
                elif outcome not in ('short_move','odom_delayed'):
                    assert max(math.hypot(*v) for v in velocities)==pytest.approx(cruise)
                else:
                    assert .04<max(math.hypot(*v) for v in velocities)<cruise
                if outcome in ('success','delayed_ack'):
                    assert any(.04<math.hypot(*v)<cruise*.5 for v in velocities)
            if outcome=='diagonal':assert model['y']>=.312
            if outcome=='search_nav_unavailable':assert abs(model['y'])<.01
            assert phases.index('visual_align' if 'visual_align' in phases else 'search_approach') < phases.index('grasping')
            assert node.search_travelled+node.approach_controller.travel.travelled<=.8
            assert phases.index('final_target_lock') < phases.index('grasping')
        else:
            assert grasps==[] and node.phase=='failed' and 'returning' not in phases
            reason={'blocked':'CLEARANCE_BLOCKED','lost':'lost','cancel':'取消',
                'old_depth':'同步','wrong_id':'不是本次','no_progress':('TIME_BUDGET' if backend=='rgbd_odom_mc' else 'NO_PROGRESS'),
                'takeover':'CONTROL_TAKEN','grid_stale':'CLEARANCE_STALE',
                'uncalibrated':'CALIBRATION_REQUIRED','release_failed':'CONTROL_RELEASE_FAILED',
                'lease_expired':'COMMAND_EXPIRED','dynamic_obstacle':'CLEARANCE_BLOCKED',
                'odom_stale':('FEEDBACK_STALE','VISION_ODOM_SYNC','ODOMETRY_TF_SYNC'),'vision_stale':'过期',
                'target_jump':'STEP_BUDGET','odom_jump':'DISTANCE_BUDGET',
                'arrival_missing':'TARGET_REFRESH','arrival_wrong_id':'TARGET_REFRESH',
                'budget_outside':'超出抓取范围','budget_missing':'TARGET_REFRESH',
                'correction_cancel':'取消','correction_missing':'TARGET_REFRESH','correction_budget':'DISTANCE_BUDGET',
                'budget_cancel':'取消','handoff_cancel':'取消','budget_release_failed':'CONTROL_RELEASE_FAILED',
                'arrival_stale':'TARGET_REFRESH','active_pnc':'CONTROL_UNCONFIRMED',
                'rc_priority':'CONTROL_UNCONFIRMED','linkswarm':'CONTROL_TAKEN','cancel_pending':'取消','retained_cancel':'取消',
                'release_feedback_lost':'CONTROL_RELEASE_FAILED','movement_and_release_failed':'COMMAND_EXPIRED'}[outcome]
            if outcome=='movement_and_release_failed':
                assert node.error.startswith('COMMAND_EXPIRED') and 'CONTROL_RELEASE_FAILED' in node.error,node.error
            if backend=='rgbd_odom_mc' and outcome in ('arrival_missing','arrival_wrong_id','arrival_stale'):
                assert len(refreshes)==1 and model['x']>.4  # Stops at destination before rejecting grasp.
            assert any(r in node.error for r in (reason if isinstance(reason,tuple) else (reason,))),node.error
            assert len(starts)==1
            if outcome=='takeover':assert len(acquisitions)==1  # Never reacquire after losing ownership.
        if outcome=='target_jump':
            assert len(refreshes)==1 and len(registered_names)==4
            assert node.approach_progress['correction']
            assert 'TARGET_CHANGED' not in node.error
        if outcome=='handoff_cancel':
            assert approach_finished and not upperbody_switches and not refreshes
            assert 'final_target_lock' not in phases and 'grasping' not in phases
        if outcome.startswith('correction_'):
            corrected=[(vx,vy) for segment,vx,vy in segment_velocities if segment>1 and (vx or vy)]
            if outcome=='correction_budget':
                # Use the affordable next segment even when the entire
                # correction cannot fit, then stop when travel is exhausted.
                assert corrected and len(registered_names)>1
                assert model['y']>-.063 and not grasps
                assert node.approach_controller.travel.travelled>.3
            else:
                assert corrected and max(abs(vx) for vx,vy in corrected)<1e-5
                assert all(vy<0 if outcome=='correction_right' else vy>0 for vx,vy in corrected)
                if success:
                    active=[abs(vy) for vx,vy in corrected if abs(vy)>.040001]
                    assert active and all(v==pytest.approx(.35) for v in active)
                    final_y=(-.60 if outcome=='correction_right' else .045)-model['y']
                    assert node.cfg['grasp_target_y_min']<=final_y<=node.cfg['grasp_target_y_max']
            assert node.approach_steps==len(registered_names)
            assert node.approach_controller.travel.travelled>.3
        if outcome.startswith('budget_') and outcome!='budget_outside':
            assert len(acquisitions)==1 and len(registered_names)==1
            if outcome in ('budget_cancel','budget_release_failed'):
                assert not refreshes and 'grasping' not in phases
            else:
                assert len(refreshes)==1 and 'final_target_lock' in phases
                assert node.approach_progress['next_action']=='verify_grasp'
                assert node.approach_progress['stop_reason'].startswith('DISTANCE_BUDGET:')
        if outcome in ('active_pnc','cancel_pending','rc_priority','linkswarm'):
            assert not acquisitions and not model['moving'] and model['x']==0.
            assert model['source']==('rc' if outcome=='rc_priority' else 'linkswarm' if outcome=='linkswarm' else 'pnc')
            assert not registered_sources and velocities[-1]==(0.,0.)
            if outcome=='linkswarm':
                assert not any(vx or vy for vx,vy in velocities)
            else:
                assert any(vx or vy for vx,vy in velocities)
                if independent:assert max(math.hypot(*v) for v in velocities)<=.040001
        elif outcome in ('blocked','uncalibrated'):
            assert not actions and not velocities
        else:
            assert any(vx or vy for vx,vy in velocities)
            if backend=='rgbd_odom_mc':
                assert not node.cfg['approach_profile']
                assert max((vx*vx+vy*vy)**.5 for vx,vy in velocities)<=min(
                    max(node.cfg['approach_mc_speed'],node.cfg['approach_mc_lateral_speed']),node.cfg['approach_max_speed'])+1e-6
            assert velocities[-1]==(0.,0.)
            assert McInputAction.INPUTACTION_DISABLE in actions and McInputAction.INPUTACTION_DELETE in actions
            if outcome in ('release_name_retained','retained_cancel'):
                assert model['source']==node.approach_controller.source and not registered_sources
            elif outcome not in ('release_failed','movement_and_release_failed','budget_release_failed'):
                assert model['source']==('rc' if outcome=='takeover' else '')
    finally:
        node.close(); executor.shutdown(timeout_sec=3.);spin.join(3.)
        server.destroy();client.destroy();node.destroy_node();robot.destroy_node();rclpy.shutdown()


@pytest.mark.parametrize('side', [-1., 1.])
def test_lateral_correction_continues_when_predicted_forward_coordinate_crosses_grasp_edge(side):
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    from x2_fetch.rgbd_odom_policy import RGBDOdomPolicy, target_in_body
    from x2_fetch.visual_approach import MeasuredTravel
    from x2_fetch.workflow import Pose

    c = RGBDOdomMCController.__new__(RGBDOdomMCController)
    c.node = SimpleNamespace(cfg=dict(execute=True, approach_max_speed=.35,
        approach_step_limit=.25, grasp_target_x_min=.24), approach_progress={})
    c.profile = RGBDOdomPolicy({'approach_mc_speed': .3, 'approach_mc_lateral_speed': .35})
    c.purpose = 'align'
    c.fixed_target = (.2471417918, -.0598931880, .2760567183)
    c.lock = threading.RLock()
    c.fault = ''
    c.owned = True
    c.lease = (0., 0., 0.)
    c.travel = MeasuredTravel(c.profile.odom_noise, c.profile.odom_speed_limit)
    start = Pose(0., 0., 0.)
    drift = Pose(.012, side*.02, 0.)
    end = Pose(.012, side*.08, 0.)
    assert target_in_body(c.fixed_target, drift)[0] < .24
    c.travel.update(start, 1.)
    poses = iter([(start, None, 1.), (drift, None, 1.1),
                  (end, None, 1.2), (end, None, 1.2)])
    c.poses = lambda: next(poses)
    c.now = lambda: 1.2
    c.prepare = lambda deadline: None
    c.begin_motion = lambda: None
    commands, finished = [], []
    c.command_health = lambda: commands.append(c.lease[:2])
    c.finish_motion = lambda error: finished.append(error)

    moved = c.move(0., side*.090106812, time.monotonic()+3., .8,
                   target=(c.fixed_target[0], c.fixed_target[1]-side*.090106812,
                           c.fixed_target[2]))

    assert moved == pytest.approx(math.hypot(.012, .08))
    assert commands[-1] == pytest.approx((0., side*.35))
    assert finished == [None]


@pytest.mark.parametrize('error', ['取水任务已取消', 'CONTROL_TAKEN: changed',
                                 'FEEDBACK_STALE: odom', 'TIME_BUDGET: expired'])
def test_paused_rgbd_command_still_stops_on_health_failure(error):
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    c=RGBDOdomMCController.__new__(RGBDOdomMCController)
    c.lock=threading.RLock();c.generation=1;c.streaming=True
    c.lease=(0.,.35,time.monotonic()-1.)
    c.command_paused=False;c.command_pauses=0;c.fault=''
    c.node=SimpleNamespace(get_logger=lambda:SimpleNamespace(warning=lambda text:None))
    calls=[];emitted=[]
    c.shutdown=SimpleNamespace(wait=lambda seconds:len(calls)>=1)
    c.emit=lambda vx,vy:emitted.append((vx,vy))
    def unhealthy():
        calls.append(True)
        raise RuntimeError(error)
    c.command_health=unhealthy
    c.watchdog()
    assert c.command_pauses==1 and c.fault==error
    assert c.lease==(0.,0.,0.) and emitted==[(0.,0.),(0.,0.)]


def test_expired_command_pause_does_not_revoke_new_segment_or_renewed_command():
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    c=RGBDOdomMCController.__new__(RGBDOdomMCController)
    c.lock=threading.RLock();c.generation=2;c.streaming=True
    c.lease=(0.,.35,time.monotonic()-1.)
    c.command_paused=False;c.command_pauses=0
    assert not c.pause_expired_command(1)
    c.lease=(0.,.35,time.monotonic()+1.)
    assert not c.pause_expired_command(2)
    assert c.lease[:2]==(0.,.35) and not c.command_paused


def test_previous_segment_watchdog_error_cannot_poison_next_segment():
    from x2_fetch.visual_approach_controller import VisualApproachController
    c=VisualApproachController.__new__(VisualApproachController)
    c.shutdown=threading.Event();c.lock=threading.RLock()
    c.streaming=True;c.acquiring=False;c.generation=1;c.lease=(.2,0.,time.monotonic()+10.)
    c.fault='';emitted=[]
    c.emit=lambda vx,vy:emitted.append((vx,vy))
    def ended_segment():
        c.generation+=1;c.lease=(0.,0.,0.);c.shutdown.set()
        raise RuntimeError('late error from old segment')
    c.health=ended_segment
    c.watchdog()
    assert not c.fault and emitted==[]


@pytest.mark.parametrize('backend',['calibrated_mc','rgbd_odom_mc'])
def test_preview_controller_rejects_motion_before_registering_source(backend):
    from x2_fetch.visual_approach_controller import VisualApproachController
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    cls=RGBDOdomMCController if backend=='rgbd_odom_mc' else VisualApproachController
    c=cls.__new__(cls)
    c.node=SimpleNamespace(cfg={'execute':False})
    with pytest.raises(RuntimeError,match='PREVIEW_ONLY'):c.move(.2,0.,time.monotonic()+3.,.8)
    with pytest.raises(RuntimeError,match='PREVIEW_ONLY'):c.emit(.1,0.)


def test_direct_mc_health_has_no_navigation_object_but_checks_mc_ownership():
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    from x2_fetch.rgbd_odom_policy import RGBDOdomPolicy
    from x2_arm.config import ARM_POS_ORDER
    from aimdk_msgs.msg import McCommonState, JointStateArray, JointState
    from geometry_msgs.msg import Vector3Stamped
    c=RGBDOdomMCController.__new__(RGBDOdomMCController)
    observation=Vector3Stamped();observation.header.stamp.sec=10
    c.node=SimpleNamespace(check=lambda:None,phase='visual_align',selected_observation=lambda:observation)
    c.profile=RGBDOdomPolicy({'approach_mc_speed':.1})
    c.purpose='align';c.fault=c.cleanup_error='';c.deadline=time.monotonic()+5.
    c.lock=threading.RLock();c.lease=(.1,0.,0.);c.source='test-mc';c.now=lambda:10.1
    mc=McCommonState();mc.input_source.name=c.source
    mc.action_info.action_desc='STAND_DEFAULT';mc.action_info.status.value=100
    for bounds in (mc.speed_status.forward_bounds,mc.speed_status.lateral_bounds):
        bounds.min_value=-1.;bounds.max_value=1.
    arm=JointStateArray();arm.joints=[JointState(name=name) for name in ARM_POS_ORDER]
    c.sample=lambda key: {'mc':mc,'arm':arm}[key]
    c.health()  # node deliberately has no navigator, map pose, or localization flag.
    mc.input_source.name='another-controller'
    with pytest.raises(RuntimeError,match='CONTROL_TAKEN'):c.health()


def test_direct_mc_handoff_only_checks_our_outstanding_request():
    from x2_fetch.node import FetchNode
    class NoGlobalNavigation:
        active=None
        def localized(self,**kwargs):raise AssertionError('Must not query global localization')
    n=SimpleNamespace(cfg={'approach_backend':'rgbd_odom_mc'},check=lambda:None,
                      navigator=NoGlobalNavigation())
    FetchNode.approach_handoff(n,time.monotonic()+1.)
    n.navigator.active=object()
    with pytest.raises(RuntimeError,match='MC_HANDOFF_PENDING'):
        FetchNode.approach_handoff(n,time.monotonic()+1.)


@pytest.mark.parametrize('case',['exact','pending','too_old'])
def test_visual_capture_uses_available_body_tf_without_future_extrapolation(case):
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    from x2_fetch.rgbd_odom_policy import RGBDOdomPolicy
    from x2_fetch.workflow import Pose
    from geometry_msgs.msg import Vector3Stamped
    from tf2_ros import TransformException
    c=RGBDOdomMCController.__new__(RGBDOdomMCController)
    obs=Vector3Stamped();obs.header.stamp.sec=10;obs.header.frame_id='base_link';obs.vector.x=.8;obs.vector.z=.2
    c.node=SimpleNamespace(selected_snapshot_observation=lambda:obs)
    c.profile=RGBDOdomPolicy({'approach_mc_speed':.1});c.now=lambda:10.1
    c.lock=threading.RLock()
    c.odom_history=[(10.,'ready'),(10.025,'pending')] if case=='exact' else [
        (9.9 if case=='too_old' else 9.975,'ready'),(10.,'pending')]
    used=[]
    def body_pose(m):
        used.append(m)
        if m=='pending':raise TransformException('body TF not yet available')
        return Pose(0.,0.,0.)
    c.local_pose=body_pose
    if case=='too_old':
        with pytest.raises(RuntimeError,match='VISION_ODOM_SYNC'):
            c.visual_target(Pose(0.,0.,0.))
    else:
        _, xyz=c.visual_target(Pose(0.,0.,0.))
        assert xyz==pytest.approx((.8,0.,.2))
        if case=='exact':assert used==['ready']


@pytest.mark.parametrize('age',[.154,.22,.4])
def test_pose_accepts_delayed_feedback_without_extra_150ms_gate(age):
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    from x2_fetch.rgbd_odom_policy import RGBDOdomPolicy
    from x2_fetch.workflow import Pose
    from tf2_ros import TransformException
    c=RGBDOdomMCController.__new__(RGBDOdomMCController)
    c.profile=RGBDOdomPolicy({'approach_mc_speed':.1})
    c.lock=threading.RLock();c.now=lambda:10.
    c.sample=lambda key:None
    c.odom_history=[(10.-age,'matched'),(9.99,'tf_pending')]
    def convert(msg):
        if msg=='tf_pending':raise TransformException('TF not arrived yet')
        return Pose(.2,0.,0.)
    c.local_pose=convert
    pose,world,stamp=c.poses()
    assert pose.x==.2 and world is None and stamp==pytest.approx(10.-age)
    c.odom_history=[(9.4,'matched'),(9.99,'tf_pending')]
    with pytest.raises(RuntimeError,match='ODOMETRY_TF_SYNC'):
        c.poses()  # A live odom stream must not disguise an indefinitely old TF.


def test_capture_reuses_prepared_pose_and_pinned_selection_frame():
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    from x2_fetch.workflow import Pose
    c=RGBDOdomMCController.__new__(RGBDOdomMCController)
    observation=object()
    c.node=SimpleNamespace(selected_snapshot_observation=lambda:observation)
    pose=Pose(.2,0.,0.);target=(1.,0.,.2);xyz=(.8,0.,.2)
    def prepare(deadline):
        assert c.capture_observation is observation and c.fixed_target is None
        return pose,target,xyz
    c.prepare=prepare
    def forbidden():raise AssertionError('Capture must reuse the prepared pose')
    c.poses=forbidden;c.visual_target=forbidden
    assert c.capture_target(time.monotonic()+3.)==(pose,xyz)
    assert c.fixed_target==target


def test_initial_capture_accepts_processed_delay_but_not_old_phase_or_wrong_selection():
    from x2_fetch.node import FetchNode
    from geometry_msgs.msg import Vector3Stamped
    msg=Vector3Stamped();msg.header.frame_id='base_link'
    n=SimpleNamespace(check=lambda:None,lock=threading.RLock(),selected_id='bottle',
        selection=dict(id='bottle',valid=True,stamp_ns=9_000_000_000),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_100_000_000)),
        selection_history={9_000_000_000:dict(id='bottle',valid=True)},
        vector_history={9_000_000_000:msg},cfg={'base_frame':'base_link'})
    assert FetchNode.selected_observation(n,8_900_000_000,max_age=None) is msg
    assert FetchNode.selected_observation(n,9_000_000_000,max_age=None) is None
    n.selection_history[9_000_000_000]['id']='different'
    assert FetchNode.selected_observation(n,8_900_000_000,max_age=None) is None
    with pytest.raises(RuntimeError,match='过期'):
        FetchNode.selected_observation(n)  # Other callers retain their default contract.


def test_acquisition_timer_starts_after_registration(monkeypatch):
    import x2_fetch.visual_approach_controller as module
    from aimdk_msgs.msg import McInputAction
    c=module.VisualApproachController.__new__(module.VisualApproachController)
    clock=[10.];actions=[]
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic=lambda:clock[0]))
    c.node=SimpleNamespace(check=lambda:None,get_logger=lambda:SimpleNamespace(info=lambda text:None))
    c.lock=threading.RLock();c.generation=0;c.source='x2.fetch.align.test';c.profile=SimpleNamespace(priority=40)
    c.registered=False;c.cleanup_error=''
    c.sample=lambda key:SimpleNamespace(input_source=SimpleNamespace(name='pnc',priority=40))
    def action(value):
        actions.append(value);clock[0]+=1.2
    c.input_action=action
    c.begin_motion()
    assert actions==[McInputAction.INPUTACTION_ADD,McInputAction.INPUTACTION_ENABLE]
    assert c.acquire_deadline==pytest.approx(14.4)
    assert c.registered and c.streaming and c.acquiring and not c.owned
    assert c.lease==(0.,0.,0.)  # The normal guarded movement loop supplies the first command.


@pytest.mark.parametrize('cleanup_fails',[False,True])
def test_motion_error_survives_release_error_and_revokes_before_logging(cleanup_fails):
    from x2_fetch.visual_approach_controller import VisualApproachController
    c=VisualApproachController.__new__(VisualApproachController)
    c.lock=threading.RLock();c.generation=0;c.lease=(.1,0.,999.);c.acquiring=True
    c.source='test-motion';c.fault='COMMAND_EXPIRED: watchdog';c.motion_guard=object()
    c.travel=SimpleNamespace(travelled=.023);events=[]
    def log(text):
        assert c.lease==(0.,0.,0.) and not c.acquiring
        events.append(text)
    c.node=SimpleNamespace(approach_progress={'remaining':.15},get_logger=lambda:SimpleNamespace(info=log,error=log))
    def release():
        events.append('release called')
        if cleanup_fails:raise RuntimeError('CONTROL_RELEASE_FAILED: service result unknown')
    c.release=release
    primary=RuntimeError('ODOMETRY_JUMP: original motion error')
    error=None
    with pytest.raises(RuntimeError) as caught:
        try:
            raise primary
        except BaseException as exc:
            error=exc
            raise
        finally:
            c.finish_motion(error)
    assert str(caught.value).startswith('ODOMETRY_JUMP')
    assert 'ODOMETRY_JUMP' in events[0] and 'watchdog' in events[0]
    assert events[1]=='release called' and c.motion_guard is None
    if cleanup_fails:
        assert 'CONTROL_RELEASE_FAILED' in str(caught.value) and 'COMMAND_EXPIRED' in str(caught.value)
        assert any('MC清理错误' in x for x in events)
    else:assert caught.value is primary


def test_shutdown_logging_error_cannot_skip_release():
    from x2_fetch.visual_approach_controller import VisualApproachController
    c=VisualApproachController.__new__(VisualApproachController)
    c.lock=threading.RLock();c.generation=0;c.lease=(.1,0.,999.);c.acquiring=True
    c.source='test-motion';c.fault='';c.motion_guard=object();c.travel=SimpleNamespace(travelled=.02)
    def failed_logger():raise RuntimeError('ROS context already closed')
    c.node=SimpleNamespace(approach_progress={},get_logger=failed_logger)
    released=[];c.release=lambda:released.append(True)
    c.finish_motion()
    assert released==[True] and c.lease==(0.,0.,0.) and c.motion_guard is None


def test_unknown_release_response_blocks_reregistration_even_with_fresh_state():
    from x2_fetch.visual_approach_controller import VisualApproachController
    from aimdk_msgs.msg import McInputAction
    c=VisualApproachController.__new__(VisualApproachController)
    c.lock=threading.RLock();c.generation=0;c.lease=(0.,0.,0.);c.acquiring=False
    c.source='retained-source';c.fault=c.cleanup_error='';c.registered=c.streaming=c.owned=True
    c.profile=SimpleNamespace(stop_hold=0.)
    c.node=SimpleNamespace(check=lambda:None,get_logger=lambda:SimpleNamespace(info=lambda x:None,error=lambda x:None))
    c.now=lambda:10.;c.stamp=lambda m:11.
    c.sample=lambda key:SimpleNamespace(input_source=SimpleNamespace(name=c.source))
    actions=[]
    def action(value):
        actions.append(value)
        if value==McInputAction.INPUTACTION_DELETE:raise RuntimeError('MC 输入源服务响应超时，结果未知')
    c.input_action=action
    with pytest.raises(RuntimeError,match='CONTROL_RELEASE_FAILED.*结果未知'):c.release()
    assert c.registered and not c.streaming and not c.owned
    with pytest.raises(RuntimeError,match='CONTROL_RELEASE_FAILED'):c.begin_motion()
    assert actions==[McInputAction.INPUTACTION_DISABLE,McInputAction.INPUTACTION_DELETE]


def test_direct_pose_projects_lean_but_legacy_still_checks_tilt():
    from nav_msgs.msg import Odometry
    from x2_fetch.rgbd_odom_controller import RGBDOdomMCController
    from x2_fetch.rgbd_odom_policy import RGBDOdomPolicy
    from x2_fetch.visual_approach_controller import VisualApproachController
    msg=Odometry();msg.header.frame_id='leg_odom';msg.child_frame_id='base_link'
    msg.pose.pose.position.x=.2
    msg.pose.pose.orientation.x=math.sin(.25/2)
    msg.pose.pose.orientation.w=math.cos(.25/2)
    direct=RGBDOdomMCController.__new__(RGBDOdomMCController)
    direct.profile=RGBDOdomPolicy({'approach_mc_speed':.1})
    assert direct.local_pose(msg).x==pytest.approx(.2)
    legacy=VisualApproachController.__new__(VisualApproachController)
    legacy.profile=SimpleNamespace(odom_frame='leg_odom')
    with pytest.raises(RuntimeError,match='POSE_TILT'):
        legacy.local_pose(msg)


@pytest.mark.parametrize('order',['vector_first','selection_first','loss_before_depth'])
def test_selection_pair_pins_once_and_survives_later_tracking_failure(order):
    from x2_fetch.node import FetchNode
    from geometry_msgs.msg import Vector3Stamped
    from std_msgs.msg import String
    n=SimpleNamespace(cfg=dict(visual_approach=True,approach_backend='rgbd_odom_mc',base_frame='base_link'),
        lock=threading.RLock(),phase='waiting_for_selection',web_handle=None,
        selection={},selection_history={},vector_history={},selection_snapshot=None,
        selection_after_ns=8_000_000_000,selected_id='bottle',target_vector_seq=0,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000)),
        check=lambda:None,publish_status=lambda:None,stamp_ns=FetchNode.stamp_ns)
    n.latch_selection_snapshot=lambda:FetchNode.latch_selection_snapshot(n)
    def selection(stamp,valid,sid='bottle'):
        FetchNode.on_selection(n,String(data=json.dumps(dict(id=sid,stamp_ns=stamp,valid=valid,error='tracking lost'))))
    msg=Vector3Stamped();msg.header.frame_id='base_link';msg.header.stamp.sec=9;msg.vector.x=.8
    if order=='vector_first':FetchNode.on_target_vector(n,msg)
    selection(9_000_000_000,True)
    if order=='loss_before_depth':selection(9_100_000_000,False)
    if order!='vector_first':FetchNode.on_target_vector(n,msg)
    selection(9_200_000_000,False)
    assert not n.selection['valid']
    assert FetchNode.selected_snapshot_observation(n) is msg
    # The bounded history can roll over without deleting the acknowledged pair.
    n.vector_history.clear();n.selection_history.clear()
    assert FetchNode.selected_snapshot_observation(n) is msg
    n.vector_history[9_000_000_000]=msg
    selection(9_000_000_000,True,'other')  # New click cannot reuse the old frame.
    with pytest.raises(RuntimeError,match='TARGET_SNAPSHOT'):
        FetchNode.selected_snapshot_observation(n)


@pytest.mark.parametrize('invalid',['wrong_id','old_phase','future','frame','nan','invalid_selection','different_stamp'])
def test_invalid_selection_pair_cannot_create_snapshot(invalid):
    from x2_fetch.node import FetchNode
    from geometry_msgs.msg import Vector3Stamped
    msg=Vector3Stamped();msg.header.frame_id='base_link';msg.header.stamp.sec=9;msg.vector.x=.8
    data=dict(id='bottle',valid=True)
    stamp=9_000_000_000
    if invalid=='wrong_id':data['id']='other'
    if invalid=='frame':msg.header.frame_id='camera'
    if invalid=='nan':msg.vector.x=float('nan')
    if invalid=='invalid_selection':data['valid']=False
    if invalid=='different_stamp':msg.header.stamp.sec=8
    if invalid=='future':stamp=11_000_000_000;msg.header.stamp.sec=11
    n=SimpleNamespace(cfg=dict(visual_approach=True,approach_backend='rgbd_odom_mc',base_frame='base_link'),
        phase='waiting_for_selection',web_handle=None,selection={'id':'bottle'},selection_snapshot=None,
        selection_after_ns=9_000_000_000 if invalid=='old_phase' else 8_000_000_000,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000)),
        selection_history={stamp:data},vector_history={stamp:msg},stamp_ns=FetchNode.stamp_ns)
    assert not FetchNode.latch_selection_snapshot(n)
    assert n.selection_snapshot is None


def test_snapshot_goal_requires_pair_but_not_later_tracker_validity():
    from x2_fetch.node import FetchNode
    from rclpy.action import GoalResponse
    n=SimpleNamespace(lock=threading.RLock(),phase='waiting_for_selection',web_handle=None,
        stop=threading.Event(),web_done=threading.Event(),selected_id='',
        cfg=dict(target='bottle',visual_approach=True,approach_backend='rgbd_odom_mc'),
        selection={'id':'bottle','valid':True},selection_snapshot=None)
    request=SimpleNamespace(target='bottle')
    assert FetchNode.web_goal(n,request)==GoalResponse.REJECT
    n.selection_snapshot={'id':'bottle','stamp_ns':9_000_000_000,'message':object()}
    n.selection['valid']=False
    assert FetchNode.web_goal(n,request)==GoalResponse.ACCEPT
    assert n.selected_id=='bottle' and n.web_handle=='reserved'


def test_new_selection_phase_clears_snapshot_after_starting_odometry():
    from x2_fetch.node import FetchNode
    events=[]
    n=SimpleNamespace(lock=threading.RLock(),phase='visual_search',selected_id='old',
        cfg=dict(visual_approach=True,approach_backend='rgbd_odom_mc'),
        selection={'id':'old'},selection_history={1:object()},selection_snapshot=object(),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000)),
        heartbeat=lambda:None,publish_status=lambda:None,
        get_logger=lambda:SimpleNamespace(info=lambda text:None))
    def controller():
        assert n.phase=='visual_search'
        events.append('subscribe')
    n.get_approach_controller=controller
    FetchNode.stage(n,'waiting_for_selection')
    assert events==['subscribe'] and n.selection_snapshot is None
    assert n.selection_after_ns==10_000_000_000 and not n.selection and not n.selection_history
    assert n.selected_id==''
