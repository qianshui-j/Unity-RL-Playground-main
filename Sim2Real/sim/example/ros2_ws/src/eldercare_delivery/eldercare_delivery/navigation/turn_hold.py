"""Bounded position feedback during the first outbound path turn."""

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TurnHoldConfig:
    position_gain: float = 0.6
    velocity_gain: float = 0.15
    correction_limit: float = 0.10
    filter_seconds: float = 0.6
    enter_radius: float = 0.05
    exit_radius: float = 0.03
    drift_limit: float = 0.25
    timeout: float = 20.0
    release_seconds: float = 0.6

    def __post_init__(self):
        if (
            not all(math.isfinite(v) for v in vars(self).values())
            or not 0 < self.position_gain <= 3.0
            or not 0 <= self.velocity_gain <= 1.0
            or not 0 < self.correction_limit <= 0.20
            or not 0.1 <= self.filter_seconds <= 1.0
            or not 0 <= self.exit_radius < self.enter_radius < self.drift_limit <= 0.30
            or not 0 < self.timeout <= 30.0
            or not 0 < self.release_seconds <= 1.0
        ):
            raise ValueError('Invalid departure turn hold limits')


def angle_error(target, actual):
    return math.atan2(math.sin(target - actual), math.cos(target - actual))


class TurnHold:
    def __init__(self, config, pose, heading, stamp, context):
        self.config = config
        self.anchor = tuple(pose[:2])
        self.heading = heading
        self.last_yaw = pose[2]
        self.unwrapped_yaw = pose[2]
        self.target_unwrapped = pose[2] + angle_error(heading, pose[2])
        self.context = context
        self.started = stamp
        self.samples = deque([(stamp, *pose[:2])])
        self.filtered = self.anchor
        self.velocity = (0.0, 0.0)
        self.correcting = False
        self.phase = 'turn'
        self.released_at = None
        self.last_correction = (0.0, 0.0)
        self.diagnostic = {}

    def discard_velocity_history(self):
        # Preserve the original safety anchor across pauses/input gaps.
        self.samples.clear()
        self.velocity = (0.0, 0.0)

    def update(self, pose, stamp, context, heading_tolerance):
        if context != self.context:
            raise ValueError('Departure turn context changed')
        if not all(math.isfinite(v) for v in (*pose, stamp)):
            raise ValueError('Non-finite departure turn feedback')
        if stamp < self.started or (self.samples and stamp < self.samples[-1][0]):
            raise ValueError('Departure turn odometry clock moved backwards')
        if stamp - self.started > self.config.timeout:
            raise ValueError('Departure turn timed out')
        drift = math.dist(pose[:2], self.anchor)
        if drift > self.config.drift_limit:
            raise ValueError('Departure turn exceeded its drift limit')
        if not self.samples or stamp > self.samples[-1][0]:
            self.samples.append((stamp, *pose[:2]))
            while (
                len(self.samples) > 2 and self.samples[1][0] <= stamp - self.config.filter_seconds
            ):
                self.samples.popleft()
            # Time-weighted trapezoidal mean: duplicates/timer rate cannot
            # overweight one odometry sample. Use only a complete source clock.
            dt = stamp - self.samples[0][0]
            if dt > 1e-6:
                self.filtered = tuple(
                    sum(
                        (b[0] - a[0]) * (a[axis] + b[axis]) * 0.5
                        for a, b in zip(self.samples, list(self.samples)[1:])
                    )
                    / dt
                    for axis in (1, 2)
                )
                self.velocity = (
                    tuple((self.samples[-1][axis] - self.samples[0][axis]) / dt for axis in (1, 2))
                    if dt >= self.config.filter_seconds * 0.8
                    else (0.0, 0.0)
                )
            else:
                self.filtered = tuple(pose[:2])
        error = tuple(a - p for a, p in zip(self.anchor, self.filtered))
        radius = math.hypot(*error)
        if radius >= self.config.enter_radius:
            self.correcting = True
        elif radius <= self.config.exit_radius:
            self.correcting = False
        # Subtract the exit deadzone, making position correction continuous at
        # the exit radius. Never apply the ordinary gait minimum speed floor.
        scale = max(0.0, 1.0 - self.config.exit_radius / radius) if radius else 0.0
        world = (
            tuple(
                self.config.position_gain * e * scale - self.config.velocity_gain * v
                for e, v in zip(error, self.velocity)
            )
            if self.correcting
            else (0.0, 0.0)
        )
        norm = math.hypot(*world)
        if norm > self.config.correction_limit:
            world = tuple(v * self.config.correction_limit / norm for v in world)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        correction = (c * world[0] + s * world[1], -s * world[0] + c * world[1])
        self.unwrapped_yaw += angle_error(pose[2], self.last_yaw)
        self.last_yaw = pose[2]
        yaw_error = self.target_unwrapped - self.unwrapped_yaw
        if self.phase == 'turn' and abs(yaw_error) <= heading_tolerance * 0.8:
            self.phase = 'release'
            self.released_at = stamp
        weight = 1.0
        if self.phase == 'release':
            weight = max(0.0, 1.0 - (stamp - self.released_at) / self.config.release_seconds)
            if weight == 0.0:
                self.phase = 'done'
        self.last_correction = tuple(v * weight for v in correction)
        self.diagnostic = dict(
            phase=self.phase,
            anchor=list(self.anchor),
            reference_yaw=self.heading,
            raw_drift_m=drift,
            filtered_xy=list(self.filtered),
            error_map=list(error),
            velocity_map=list(self.velocity),
            correction_body=list(self.last_correction),
            correcting=self.correcting,
            saturated=norm > self.config.correction_limit,
            yaw_error=yaw_error,
            elapsed_sim_s=stamp - self.started,
        )
        return self.last_correction, yaw_error
