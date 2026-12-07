#!/usr/bin/env python3
"""Stream distinct path_replan snapshots from /eldercare/navigation_executor/diagnostics."""

import datetime
import json

import rclpy
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node('replan_watch')
    last = None
    print(
        'Watching /eldercare/navigation_executor/diagnostics (path_replan)... Ctrl+C to stop.',
        flush=True,
    )

    def cb(msg):
        nonlocal last
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        pr = data.get('path_replan')
        if not pr or pr == last:
            return
        last = p
        ts = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        pose = data.get('pose') or []
        pstr = f'({pose[0]:+.2f},{pose[1]:+.2f})' if len(pose) >= 2 else ''
        phase = pr.get('phase')
        trig = pr.get('trigger')
        reason = pr.get('reason', '')
        bdist = pr.get('blocked_distance_m')
        bstr = f' blocked_dist={bdist:.2f}m' if isinstance(bdist, (int, float)) else ''
        wpts = pr.get('waypoint_count')
        wstr = f' wpts={wpts}' if wpts is not None else ''
        if phase == 'switched':
            mark = ' *** SWITCH ***'
        elif 'fail' in str(phase):
            mark = ' !!! FAIL !!!'
        else:
            mark = ''
        print(
            f'[{ts}] pose={pstr} phase={phase} trigger={trig} reason={reason}{bstr}{wstr}{mark}',
            flush=True,
        )

    node.create_subscription(String, '/eldercare/navigation_executor/diagnostics', cb, 50)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
