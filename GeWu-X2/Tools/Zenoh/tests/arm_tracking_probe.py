"""Exercise the production SDK's initial arm trajectory without navigation."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from aimdk_msgs.srv import SetMcAction
from aimdk_msgs.msg import DomainErrorState, JointStateArray
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from x2_arm.command_client import CppCommandClient
from x2_arm.config import ARM_POS_ORDER
from eldercare_delivery.workflow.delivery import INITIAL


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('x02_sdk_initial_arm_tracking_probe')
    control, joints, samples = {}, {}, []
    received = {}
    report = {'passed': False, 'scope': 'SDK initial arm trajectory and physical tracking only'}

    def on_control(message):
        control.clear()
        control.update(json.loads(message.data))
        received['control'] = time.monotonic()

    def on_joints(message):
        joints.clear()
        if message.state.value != DomainErrorState.NONE or any(
                joint.error_code or not all(math.isfinite(value) for value in
                    (joint.position,joint.velocity,joint.effort)) for joint in message.joints):
            received.pop('joints',None)
            return
        joints.update((joint.name,joint.position) for joint in message.joints)
        now = time.monotonic()
        received['joints'] = now
        if all(name in joints for name in ARM_POS_ORDER):
            actual = [joints[name] for name in ARM_POS_ORDER]
            samples.append(dict(wall=now, positions=actual,
                maximum_error=max(abs(a-b) for a, b in zip(actual, INITIAL))))

    node.create_subscription(String, '/x2_sim/control/state', on_control, 10)
    node.create_subscription(JointStateArray, '/aima/hal/joint/arm/state', on_joints,
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    mode_client = node.create_client(SetMcAction, '/aimdk_5Fmsgs/srv/SetMcAction')

    def wait(predicate, label, seconds=10.):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        raise TimeoutError(label)

    def mode(name):
        wait(mode_client.service_is_ready, 'MC service discovery')
        request = SetMcAction.Request()
        request.source = 'sdk_arm_tracking_probe'
        request.command.action_desc = name
        future = mode_client.call_async(request)
        wait(future.done, name)
        response = future.result().response
        if response.status.value != 1:
            raise RuntimeError(name+': '+response.message)

    entered = False
    try:
        wait(lambda: control.get('state') == 'ready' and control.get('standing') is True
             and control.get('owner') == '' and time.monotonic()-received.get('control', 0.) < .5
             and samples and time.monotonic()-received.get('joints', 0.) < .5,
             'fresh Ready, standing and joint feedback')
        start = [joints[name] for name in ARM_POS_ORDER]
        mode('STAND_DEFAULT')
        mode('UPPERBODY_REMOTE_SPLIT')
        entered = True
        command = CppCommandClient(node)
        report['trajectory'] = command.execute_arm(start, INITIAL, 2., (0., 0.),
            cancel_requested=lambda: control.get('state') not in ('ready', 'running'))
        completed = time.monotonic()
        stable_since = None
        first_stable = None
        last_received = None
        deadline = completed+5.
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            now = time.monotonic()
            if control.get('state') not in ('ready', 'running'):
                raise RuntimeError('Unity state changed: '+repr(control))
            if received.get('joints') == last_received:
                continue
            last_received = received.get('joints')
            if now-last_received < .5 and samples[-1]['maximum_error'] <= .01:
                if stable_since is None:
                    stable_since = now
                if first_stable is None and now-stable_since >= .25:
                    first_stable = now-completed
            else:
                stable_since = None
        report.update(first_stable_after_command_seconds=first_stable, samples=samples)
        report['after_command'] = [
            min(samples, key=lambda sample: abs(sample['wall']-completed-delay))
            for delay in (0., 1., 3., 5.)]
        assert first_stable is not None, 'The original .01 rad / .25 s / 5 s tracking gate failed'
        report['passed'] = True
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        try:
            if entered:
                mode('DAMPING_DEFAULT' if control.get('state') == 'failed' else 'STAND_DEFAULT')
        except Exception as error:
            report['passed'] = False
            report['cleanup_error'] = repr(error)
            raise
        finally:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, indent=2)+'\n')
            print(json.dumps({key: value for key, value in report.items()
                if key not in ('samples', 'after_command')}, indent=2), flush=True)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
