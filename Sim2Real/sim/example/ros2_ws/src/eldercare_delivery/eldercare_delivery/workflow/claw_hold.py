"""Require fresh physical claw holding before and during loaded motion."""

import math
import time

# RGB-D callbacks on the single-threaded delivery executor can stall servo
# processing past a quarter-second; observed receipt gaps reached ~0.31 s.
CLAW_SERVO_FRESH_SECONDS = 1.0


def claw_hold_state(node):
    state = node.latest.get('claw_servo', {})
    stamp = state.get('stamp_sec', 0) + state.get('stamp_nanosec', 0) * 1e-9
    now = node.get_clock().now().nanoseconds * 1e-9
    if (
        not 0
        <= time.monotonic() - node.received.get('claw_servo', -math.inf)
        < CLAW_SERVO_FRESH_SECONDS
        or not math.isfinite(stamp)
        or not -0.05 <= now - stamp < CLAW_SERVO_FRESH_SECONDS
        or state.get('episode_id') != node.latest.get('competition', {}).get('episode_id')
    ):
        raise RuntimeError('fresh per-jaw claw servo feedback unavailable')
    right = state.get('right', {})
    if right.get('fault'):
        raise RuntimeError('claw contact hold unstable: ' + str(right.get('mode')))
    return right


def claw_hold_ready(node):
    right = claw_hold_state(node)
    if right.get('enabled') is False:
        return True  # Explicit physical baseline comparison, recorded in the servo stream.
    return right.get('holding') is True and right.get('ready') is True


def abort_grasp_on_claw_fault(node):
    """Cancel an in-flight SDK grasp only on a fresh contact fault.

    Transient servo gaps under image load must not abort grounding or lift.
    """
    try:
        claw_hold_state(node)
    except RuntimeError as error:
        if 'contact hold unstable' in str(error):
            raise
        return False
    return False


def require_claw_hold(node):
    right = claw_hold_state(node)
    if right.get('enabled') is not False and right.get('holding') is not True:
        raise RuntimeError('claw contact hold not established before loaded motion')


def wait_for_claw_hold(node):
    # A deadline, not a fixed delay: an already settled grip passes immediately.
    # Ready describes a quiet jaw, not whether the independent hold has engaged.
    def established():
        right = claw_hold_state(node)
        return right.get('enabled') is False or right.get('holding') is True

    node.wait(
        lambda: not node.healthy() or established(),
        'fresh established claw hold',
        2.0,
    )
    if not node.healthy():
        raise RuntimeError('Unity failed before claw hold confirmation')
    require_claw_hold(node)
