"""Real ROS services/actions with fake hardware, ONLY in localhost domain 187."""
import os
import threading
import time
import pytest

rclpy = pytest.importorskip("rclpy")
pytestmark = pytest.mark.skipif(
    os.environ.get("ROS_DOMAIN_ID") != "187" or os.environ.get("ROS_LOCALHOST_ONLY") != "1",
    reason="ROS integration requires isolated localhost domain 187")


def wait(predicate, timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError("test timed out")


@pytest.mark.parametrize("task_mode,tts_success", [("fetch", True), ("navigation_only", True),
                                                   ("navigation_only", False), ("fetch", False)])
@pytest.mark.parametrize("backend", ["nav2", "official"])
def test_real_ros_proxy_and_roundtrip_with_fake_robot(tmp_path, task_mode, tts_success, backend, monkeypatch, auto_start=False):
    import json
    from rclpy.action import ActionClient, ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped, Vector3Stamped
    from nav_msgs.msg import Odometry
    if backend == "nav2":
        from nav2_msgs.action import NavigateToPose
    from std_msgs.msg import String, Bool
    from aimdk_msgs.msg import JointState
    from aimdk_msgs.srv import GetMcAction, SetMcAction, GetAllJointState, PlayTts
    from x2_arm.config import ARM_POS_ORDER
    from x2_grasp.action import Grasp, ExecuteCommand
    from x2_fetch.node import FetchNode
    monkeypatch.setattr(
        "x2_fetch.handover.plan_handover",
        lambda current, cfg: [list(current), list(current)],
    )

    points = tmp_path / "points.yaml"
    points.write_text("frame_id: map\nwaypoints: [{id: kitchen, name: 厨房, x: 2, y: 3, yaw: 0.5}]\nroute: []\n")
    manifest = tmp_path / 'official_map.json'
    manifest.write_text(json.dumps(dict(backend='aimdk',map_id=123,map_sha256='test')))
    if backend == 'official':
        points.write_text(points.read_text()+'official_map_id: 123\nofficial_map_sha256: test\n')
        import yaml
        document = yaml.safe_load(points.read_text())
        document['waypoints'][0]['navigation'] = dict(max_speed=.8, target_radius=1.5)
        points.write_text(yaml.safe_dump(document, allow_unicode=True))
    rclpy.init(args=["--ros-args", "-p", f"points_file:={points}", "-p", "execute:=true",
                     "-p", "announce:=true", "-p", f"task_mode:={task_mode}",
                     '-p',f'navigation_backend:={backend}','-p','official_map_id:=123',
                     '-p',f'official_manifest:={manifest}'] + (['-p','startup_destination:=厨房'] if auto_start else []))
    robot = Node("fetch_fake_robot")
    node = FetchNode()
    events, nav_goals, speech_requests = [], [], []
    original_say = node.say
    def tracked_say(text, **kwargs):
        speech_requests.append((text, len(nav_goals), current[0]))
        return original_say(text, **kwargs)
    node.say = tracked_say
    current = ["STAND_DEFAULT"]
    group = ReentrantCallbackGroup()
    prefix = "/aimdk_5Fmsgs/srv/"
    def get_mode(req, res):
        res.header.code = 0
        res.info.action_desc, res.info.status.value = current[0], 100
        return res
    def set_mode(req, res):
        current[0] = req.command.action_desc
        events.append(("mode", current[0]))
        res.response.header.code, res.response.status.value = 0, 1
        return res
    def joints(req, res):
        res.arm_joints = [JointState(name=name, position=0.0) for name in ARM_POS_ORDER]
        return res
    def tts(req, res):
        if req.tts_req.text.startswith("好嘞"):
            assert node.phase == "accepting"
            assert nav_goals == []
            time.sleep(0.05)
            assert nav_goals == []
        events.append(("say", req.tts_req.text))
        res.header.header.code = 0
        res.tts_resp.is_success = tts_success
        res.tts_resp.error_message = "" if tts_success else "injected TTS rejection"
        return res
    services = [robot.create_service(PlayTts, prefix+"PlayTts", tts, callback_group=group),robot.create_service(GetMcAction, prefix+"GetMcAction", get_mode, callback_group=group),
                robot.create_service(SetMcAction, prefix+"SetMcAction", set_mode, callback_group=group),
                robot.create_service(GetAllJointState, prefix+"GetAllJointState", joints, callback_group=group)]
    def navigate(h):
        nav_goals.append(h.request.pose)
        events.append(("navigate", len(nav_goals)))
        h.succeed()
        return NavigateToPose.Result()
    def grasp(h):
        assert current[0] == "UPPERBODY_REMOTE_SPLIT"
        events.append(("grasp", h.request.target))
        h.succeed()
        return Grasp.Result(success=True, target=h.request.target)
    def command(h):
        if h.request.kind == ExecuteCommand.Goal.ARM_TRAJECTORY:
            assert current[0] == "UPPERBODY_REMOTE_SPLIT"
            events.append(("handover_arm", len(h.request.goal_arm_pos)))
        else:
            assert current[0] == "UPPERBODY_REMOTE_SPLIT"
            assert h.request.hand == "right" and h.request.right_hand_position == 1.0
            events.append(("release", "right"))
        h.succeed()
        return ExecuteCommand.Result(success=True)
    servers = [ActionServer(robot, Grasp, "/x2_fetch/backend_grasp", grasp, callback_group=group),
               ActionServer(robot, ExecuteCommand, "/x2_grasp/execute_command", command, callback_group=group)]
    if backend == "nav2":
        servers.append(ActionServer(robot, NavigateToPose, "/navigate_to_pose", navigate, callback_group=group))
    pnc_requests = []
    target_pub = robot.create_publisher(Vector3Stamped, '/x2_rgbd_localizer/target_vector', 10)
    if backend == 'official':
        from aimdk_msgs.msg import PncTaskRequest, PncTaskResponse, TaskMasterState
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        event = QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pnc = robot.create_publisher(PncTaskResponse,'/aima/pnc/pnc_task_response',event)
        state_pub = robot.create_publisher(TaskMasterState,'/task_master/state',event)
        odom_pub = robot.create_publisher(Odometry,'/slam/lidar_odom',event)
        map_status_pub = robot.create_publisher(String,'/x2_official/status',
            QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        def pnc_request(req):
            assert req.task_request == 1 and req.task_type == 2 and req.pnc_mode == 0
            assert req.map_id == 123 and req.target_pose.header.frame_id == 'map'
            expected_speed, expected_radius = (.8, 1.5) if not pnc_requests else (.2, .25)
            assert req.max_forward_speed == pytest.approx(expected_speed)
            assert req.target_pose_radius == pytest.approx(expected_radius)
            pnc_requests.append(req)
            nav_goals.append(req.target_pose)
            events.append(('navigate',len(nav_goals)))
            pnc.publish(PncTaskResponse(task_type=2,task_id=req.task_id,map_id=123,task_status=30))
            pnc.publish(PncTaskResponse(task_type=2,task_id=req.task_id,map_id=123,task_status=4))
        pnc_sub = robot.create_subscription(PncTaskRequest,'/aima/te/pnc_task_request',pnc_request,
            QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT),callback_group=group)
    allow_auto=[not auto_start]
    def telemetry():
        if not allow_auto[0]:return
        target = Vector3Stamped()
        target.header.frame_id = 'base_link'
        target.header.stamp = node.get_clock().now().to_msg()
        target.vector.x, target.vector.y, target.vector.z = .35, -.20, .20
        target_pub.publish(target)
        if backend == 'official':
            map_status_pub.publish(String(data=json.dumps(dict(phase='map_loaded',map_id=123,map_sha256='test'))))
            state_pub.publish(TaskMasterState(main_state=0,slam_state=3,loc_map_id=123))
            odom = Odometry()
            odom.header.frame_id = 'map'
            odom.child_frame_id = 'torso_link'
            odom.header.stamp = robot.get_clock().now().to_msg()
            odom.pose.pose.position.x,odom.pose.pose.position.y = 8.0,9.0
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)
            return
        node.on_ready(Bool(data=True))
        node.on_registered(Bool(data=True))
        node.on_allowed(Bool(data=True))
        node.on_odom(Odometry())
    timer = robot.create_timer(0.05, telemetry, callback_group=group)
    client = ActionClient(robot, Grasp, "/x2_fetch/web_grasp", callback_group=group)
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(robot)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        assert node.tts.wait_for_service(timeout_sec=5.0)
        assert client.wait_for_server(timeout_sec=5.0)
        early = client.send_goal_async(Grasp.Goal(target="bottle"))
        wait(early.done)
        assert not early.result().accepted
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = "map", "base_link"
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.transform.translation.x, transform.transform.translation.y = 8.0, 9.0
        transform.transform.rotation.w = 1.0
        if backend == "nav2":
            node.tf.set_transform(transform, "fake")
        else:
            assert node.tf is None
            assert not node.has_parameter("navigate_action")
        if auto_start:
            node.on_text(String(data="去厨房给我拿一瓶水"))
            node.start_automatic_task()
            assert not nav_goals and node.worker is None
            assert node.greeting_timer is None
            assert node.count_publishers(node.cfg['text_topic'])==0
            allow_auto[0]=True
        telemetry()
        if backend == 'official':
            wait(lambda: node.ready)
        if not auto_start:node.on_text(String(data="去厨房给我拿一瓶水"))
        if task_mode == "navigation_only":
            wait(lambda: node.phase == "completed")
            assert len(nav_goals) == 1
            assert (nav_goals[0].pose.position.x, nav_goals[0].pose.position.y) == (2.0, 3.0)
            assert events == [("say", "好嘞，我这就去厨房帮你拿"), ("navigate", 1)]
            return
        wait(lambda: node.phase == "waiting_for_selection")
        wrong = client.send_goal_async(Grasp.Goal(target="cup"))
        wait(wrong.done)
        assert not wrong.result().accepted
        selected = client.send_goal_async(Grasp.Goal(target="bottle"))
        wait(selected.done)
        assert selected.result().accepted
        result = selected.result().get_result_async()
        wait(result.done)
        assert result.result().result.success
        wait(lambda: node.phase == "completed")
        assert len(nav_goals) == 2
        if backend == 'official':
            assert pnc_requests[0].task_id != pnc_requests[1].task_id
        assert (nav_goals[0].pose.position.x, nav_goals[0].pose.position.y) == (2.0, 3.0)
        assert (nav_goals[1].pose.position.x, nav_goals[1].pose.position.y) == (8.0, 9.0)
        wait(lambda: ("say", "水已送到。") in events)
        if auto_start:
            assert not any(e[0]=='say' and ('好嘞' in e[1] or '你好' in e[1]) for e in events)
            for _ in range(3):node.start_automatic_task()
            node.on_text(String(data="去厨房给我拿一瓶水"))
            assert len(nav_goals)==2 and node.startup_submitted
        else:
            assert events[0] == ("say", "好嘞，我这就去厨房帮你拿")
        wait(lambda: ("say", "已经拿到啦，我来递给你。") in events)
        assert ("say", "我到了，正在帮你拿物品。") in events
        assert events.index(("say", "我到了，正在帮你拿物品。")) < events.index(("grasp", "bottle"))
        assert ("已经拿到啦，我来递给你。", 1, "STAND_DEFAULT") in speech_requests
        assert sum(text == "已经拿到啦，我来递给你。" for text, _, _ in speech_requests) == 1
        assert [event for event in events if event[0] != "say"] == [
            ("navigate", 1), ("mode", "UPPERBODY_REMOTE_SPLIT"),
            ("grasp", "bottle"), ("mode", "STAND_DEFAULT"),
            ("navigate", 2), ("mode", "UPPERBODY_REMOTE_SPLIT"),
            ("handover_arm", 14), ("handover_arm", 14),
            ("release", "right"), ("handover_arm", 14), ("mode", "STAND_DEFAULT")]

    finally:
        node.close()
        executor.shutdown(timeout_sec=3.0)
        spin.join(timeout=3.0)
        client.destroy()
        for server in servers:
            server.destroy()
        robot.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_automatic_official_roundtrip_without_asr(tmp_path, monkeypatch):
    test_real_ros_proxy_and_roundtrip_with_fake_robot(
        tmp_path, 'fetch', True, 'official', monkeypatch, auto_start=True)
