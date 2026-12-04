"""Run SLAM commands against a fake vendor, never against robot domain 0."""
import os
import json
import threading
import time

import pytest
import cv2
import numpy as np

rclpy=pytest.importorskip('rclpy')
pytestmark=pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID')!='187' or os.environ.get('ROS_LOCALHOST_ONLY')!='1',
    reason='Isolated localhost ROS domain 187 required')


def wait(predicate, timeout=15):
    end=time.monotonic()+timeout
    while not predicate():
        if time.monotonic()>end:
            raise AssertionError('timeout')
        time.sleep(.03)


@pytest.mark.parametrize('scenario', ['mapping', 'localization', 'reuse',
                                     'reuse_wrong_map', 'reuse_stale', 'reuse_no_pose'])
def test_slam_save_and_initial_pose_protocol(tmp_path,scenario):
    mode = scenario if scenario in ('mapping', 'localization') else 'localization'
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from aimdk_msgs.msg import TaskMasterState
    from aimdk_msgs.srv import GetStoredMapByName
    from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from x2_fetch.official_slam import OfficialSlam
    vendor=tmp_path/'vendor'/'123'
    vendor.mkdir(parents=True)
    (vendor/'grid_map_info.txt').write_text('20\n30 20\n80 60\n')
    (vendor/'occupancy_map.yaml').write_text('free_space: [241,229,224]\nobstacle: [189,166,157]\n')
    cv2.imwrite(str(vendor/'occupancy_map.png'),np.full((60,80,3),255,dtype=np.uint8))
    scene=tmp_path/'scene'
    rclpy.init(args=['--ros-args','-p',f'mode:={mode}','-p','map_name:=test',
                     '-p',f'map_root:={vendor.parent}','-p',f'scene_dir:={scene}',
                     '-p','start_editor:=false'])
    robot=Node('fake_official_slam')
    node=OfficialSlam()
    latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    event=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state=TaskMasterState(main_state=0,slam_state=0)
    state_pub=robot.create_publisher(TaskMasterState,'/task_master/state',event)
    timer=robot.create_timer(.1,lambda:state_pub.publish(state))
    odom_pub=robot.create_publisher(Odometry,'/slam/lidar_odom',event)
    live=[scenario.startswith('reuse') and scenario!='reuse_no_pose']
    stale=[scenario=='reuse_stale']
    if scenario.startswith('reuse'):
        state.slam_state=3
        state.loc_map_id=456 if scenario=='reuse_wrong_map' else 123
    def publish_odom():
        if live[0]:
            odom=Odometry()
            odom.header.frame_id='map'
            odom.header.stamp=robot.get_clock().now().to_msg()
            if stale[0]: odom.header.stamp.sec-=10
            odom.pose.pose.orientation.w=1.0
            odom_pub.publish(odom)
    odom_timer=robot.create_timer(.1,publish_odom)
    commands,poses=[],[]
    saved=[mode=='localization']
    def command(msg):
        commands.append(msg.data)
        if msg.data=='start_mapping': state.main_state,state.slam_state=2,2
        if msg.data=='stop_mapping:test':
            saved[0]=True
            state.main_state,state.slam_state=0,0
    def get_map(req,res):
        res.code=0 if saved[0] else 1
        res.map_id=123 if saved[0] else 0
        return res
    robot.create_subscription(String,'/integrated_command',command,latched)
    robot.create_subscription(Pose,'/relocalization_pose',lambda p:poses.append(p),
        QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
    robot.create_service(GetStoredMapByName,'/aimdk_5Fmsgs/srv/GetStoredMapByName',get_map)
    initial=robot.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    save=robot.create_client(Trigger,'/x2_official/save_map')
    executor=MultiThreadedExecutor(num_threads=6)
    executor.add_node(robot); executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    try:
        if mode=='mapping':
            wait(lambda:node.mapping_started)
            future=save.call_async(Trigger.Request())
            wait(future.done)
            assert future.result().success, future.result().message
            assert commands==['start_mapping','stop_mapping:test']
            assert (scene/'points.yaml').is_file()
        elif scenario.startswith('reuse'):
            wait(lambda:node.manifest is not None and not node.operation.locked())
            if scenario!='reuse':
                # A mode flag alone, stale pose or another map must not be adopted.
                time.sleep(.6)
                assert json.loads(node.status_message.data)['phase']=='map_loaded'
                assert commands==[] and poses==[]
                state.loc_map_id=123
                live[0],stale[0]=True,False
            wait(lambda:json.loads(node.status_message.data)['phase']=='localized')
            assert commands==[] and poses==[]  # Never require an /initialpose message.
            assert node.localization_prompt_at is None
        else:
            wait(lambda:node.manifest is not None and not node.operation.locked()
                 and initial.get_subscription_count()>0)
            assert commands==[]  # Loading a map never silently invents an initial pose.
            pose=PoseWithCovarianceStamped()
            pose.header.frame_id='map'
            pose.pose.pose.position.x=.5
            pose.pose.pose.position.y=-.25
            pose.pose.pose.orientation.w=1.0
            initial.publish(pose)
            wait(lambda:len(poses)==1)
            assert commands==['start_relocalization:123']
            assert poses[0].position.x==40.0
            assert poses[0].position.y==25.0
    finally:
        node.close()
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        node.destroy_node();robot.destroy_node();rclpy.shutdown()
