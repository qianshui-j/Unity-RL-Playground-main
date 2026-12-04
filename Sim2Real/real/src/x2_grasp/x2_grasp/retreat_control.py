"""Geometry and conservative stopping rules for a short backward segment."""
import math


def displacement(start, current):
    if not all(math.isfinite(v) for v in (*start, *current)):
        raise RuntimeError("Nonfinite retreat pose")
    x, y = current[0] - start[0], current[1] - start[1]
    yaw = start[2]
    return (-(x * math.cos(yaw) + y * math.sin(yaw)),
            -x * math.sin(yaw) + y * math.cos(yaw),
            math.atan2(math.sin(current[2] - yaw), math.cos(current[2] - yaw)))


def check_envelope(progress, lateral, turn, distance):
    if not all(math.isfinite(v) for v in (progress, lateral, turn)):
        raise RuntimeError("Nonfinite retreat displacement")
    if progress < -.04 or progress > distance + .07:
        raise RuntimeError("Wrong direction or excessive retreat")
    if abs(lateral) > .15 or abs(turn) > .35:
        raise RuntimeError("Retreat exceeded hard lateral/heading limit")


def needs_settle(lateral, turn):
    # A torso gait transient also causes an immediate zero command. It is not
    # success: the robot must subsequently settle inside ALL arrival bounds.
    return abs(lateral) > .10 or abs(turn) > .20


def arrived(progress, lateral, turn, distance):
    return (abs(progress - distance) <= .05 and abs(lateral) <= .10
            and abs(turn) <= .20)


def command(progress, distance, cap, elapsed, measured_speed):
    values = (progress, distance, cap, elapsed, measured_speed)
    if not all(math.isfinite(v) for v in values) or measured_speed < 0:
        raise RuntimeError("Invalid retreat speed feedback")
    remaining = distance - progress
    # The field trial coasted ~0.25 m after zero. Include reaction time and a
    # braking allowance instead of replaying its late, abrupt -0.8 -> 0 step.
    braking = .02 + .35 * measured_speed + measured_speed**2 / (2 * .5)
    if remaining <= max(.025, braking):
        return 0.0
    limit_by_distance = .10 + 1.2 * max(0.0, remaining - .10)
    return -min(cap, .20 + .5 * elapsed, limit_by_distance)
