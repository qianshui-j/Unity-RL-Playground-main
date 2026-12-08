#!/usr/bin/env python3
"""Tool implementations (look, grasp, gripper) for MLLM-driven closed-loop grasping.

All perception relies strictly on head RGB-D images, CameraInfo, and TF (never
Unity ground-truth target_poses). All motion uses the read-only X2 IK solver and
standard AimDK upper-body / hand interfaces without modifying x2_grasp.
"""

from __future__ import annotations

import base64
import json
import math
import time
from typing import Any

import cv2
import numpy as np
import pinocchio as pin
from rclpy.time import Time
from x2_arm.config import ARM_POS_ORDER, ArmSide, X2IKConfig
from x2_arm.native_solver import create_ik_solver
from x2_grasp.grasp_constants import (
    ARM_CENTERLINE_CLEARANCE,
    GRASP_AXIS_WORLD,
    GRASP_X_REACHABLE,
    GRIPPER_REACH_M,
)

from ..runtime.joint_feedback import hand_openings
from ..runtime.paths import config_directory
from .delivery import INITIAL
from .placement import wait_arm_tracking


DEFAULT_GRASP_PLANE_Z = 0.14523001108115546
FRONT_SURFACE_MIN_OFFSET_M = 0.016
FRONT_SURFACE_MAX_OFFSET_M = 0.026
TABLETOP_OBJECT_MIN_Z_BASE = 0.108
TABLETOP_OBJECT_MAX_Z_BASE = 0.290
PRE_GRASP_STANDOFF_M = 0.12
PRE_GRASP_UPWARD_M = 0.02
POST_GRASP_LIFT_M = 0.08
APPROACH_STEPS = 4
LIFT_STEPS = 4
GRIP_CLOSE_POSITION = 0.10
GRID_STEP_PX = 80
MAX_FORWARD_ADJUST_M = 0.07
FORWARD_ADJUST_MAX_EXCESS_M = 0.08
FAR_REACH_IK_X_THRESHOLD_M = 0.325

TARGET_DESCRIPTIONS_EN = {
    'cup': (
        'a transparent / clear drinking cup (glass/plastic tumbler, NOT an opaque blue '
        'canister/tin or an orange medicine bottle)'
    ),
    'medicinebottle': (
        'an orange cylindrical medicine bottle with a cap (NOT a transparent cup or blue canister)'
    ),
    'medicinebox': (
        'an upright orange rectangular pill / medicine box (NOT a blue book or teal canister)'
    ),
    'milk': (
        'a white milk bottle / carton (NOT a red mug or green box)'
    ),
}


def decode_rgb_image(image_msg) -> np.ndarray:
    """Decode ROS RGB8 Image message into an (H, W, 3) uint8 RGB numpy array."""
    if image_msg.encoding != 'rgb8':
        raise ValueError(f'expected rgb8 image encoding, got {image_msg.encoding}')
    rows = np.frombuffer(bytes(image_msg.data), dtype=np.uint8).reshape(
        image_msg.height, image_msg.step
    )
    return rows[:, : image_msg.width * 3].reshape(image_msg.height, image_msg.width, 3).copy()


def decode_depth_image_m(depth_msg) -> np.ndarray:
    """Decode ROS depth Image (16UC1 mm or 32FC1 m) into float32 meters."""
    if depth_msg.encoding == '16UC1':
        raw = np.frombuffer(bytes(depth_msg.data), dtype=np.uint16).reshape(
            depth_msg.height, depth_msg.step // 2
        )[:, : depth_msg.width]
        return raw.astype(np.float32) * 0.001
    if depth_msg.encoding == '32FC1':
        raw = np.frombuffer(bytes(depth_msg.data), dtype=np.float32).reshape(
            depth_msg.height, depth_msg.step // 4
        )[:, : depth_msg.width]
        return raw.copy()
    raise ValueError(f'unsupported depth encoding: {depth_msg.encoding}')


def draw_coordinate_grid(
    rgb: np.ndarray,
    step: int = GRID_STEP_PX,
    *,
    last_attempt_uv: tuple[float, float] | None = None,
) -> np.ndarray:
    """Overlay a crisp labeled pixel grid + optional previous-attempt marker for MLLM accuracy."""
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    height, width = bgr.shape[:2]
    overlay = bgr.copy()

    minor = max(20, step // 2)
    for x in range(minor, width, minor):
        if x % step != 0:
            cv2.line(overlay, (x, 0), (x, height - 1), (170, 210, 170), 1)
    for y in range(minor, height, minor):
        if y % step != 0:
            cv2.line(overlay, (0, y), (width - 1, y), (170, 210, 170), 1)

    for x in range(step, width, step):
        cv2.line(overlay, (x, 0), (x, height - 1), (0, 255, 255), 1)
    for y in range(step, height, step):
        cv2.line(overlay, (0, y), (width - 1, y), (0, 255, 255), 1)

    blended = cv2.addWeighted(overlay, 0.42, bgr, 0.58, 0.0)

    font = cv2.FONT_HERSHEY_SIMPLEX
    # Top and bottom u-axis rulers
    for x in range(0, width, step):
        label = str(x)
        tx = min(width - 30, x + 2)
        for ty in (14, height - 5):
            cv2.putText(blended, label, (tx, ty), font, 0.42, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(blended, label, (tx, ty), font, 0.42, (0, 255, 255), 1, cv2.LINE_AA)
    # Left and right v-axis rulers
    for y in range(step, height, step):
        label = str(y)
        for tx in (3, width - 30):
            cv2.putText(blended, label, (tx, y - 3), font, 0.42, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(blended, label, (tx, y - 3), font, 0.42, (0, 255, 255), 1, cv2.LINE_AA)

    # In-scene intersection labels across the tabletop region so u/v never drift
    for y in range(step, height - 20, step):
        for x in range(step, width - 20, step):
            cv2.circle(blended, (x, y), 2, (0, 255, 255), -1)
            tag = f'{x},{y}'
            cv2.putText(blended, tag, (x + 3, y - 3), font, 0.34, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(blended, tag, (x + 3, y - 3), font, 0.34, (255, 255, 160), 1, cv2.LINE_AA)

    # Highlight previously attempted pixel so the MLLM can visually see and correct offset
    if last_attempt_uv is not None:
        lu, lv = int(round(last_attempt_uv[0])), int(round(last_attempt_uv[1]))
        if 0 <= lu < width and 0 <= lv < height:
            cv2.drawMarker(
                blended,
                (lu, lv),
                (255, 0, 255),
                markerType=cv2.MARKER_TILTED_CROSS,
                markerSize=18,
                thickness=2,
            )
            tag = f'PREV({lu},{lv})'
            tx = min(width - 96, max(4, lu + 8))
            ty = max(18, lv - 8)
            cv2.putText(blended, tag, (tx, ty), font, 0.42, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(blended, tag, (tx, ty), font, 0.42, (255, 80, 255), 1, cv2.LINE_AA)

    return cv2.cvtColor(blended, cv2.COLOR_BGR2RGB)


def encode_rgb_jpeg_base64(rgb: np.ndarray, quality: int = 88) -> str:
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError('failed to JPEG-encode RGB image')
    return base64.b64encode(encoded.tobytes()).decode('ascii')


def project_rgb_pixel_to_camera_3d(
    u: float,
    v: float,
    rgb_info,
    depth_m: np.ndarray,
    depth_info,
    *,
    bbox: list[float] | None = None,
    min_depth_m: float = 0.20,
    max_depth_m: float = 2.00,
) -> tuple[np.ndarray, float, tuple[int, int]]:
    """Project an RGB pixel (u, v) via RGB/Depth CameraInfo intrinsics to camera optical 3D."""
    fx_r, cx_r = float(rgb_info.k[0]), float(rgb_info.k[2])
    fy_r, cy_r = float(rgb_info.k[4]), float(rgb_info.k[5])
    fx_d, cx_d = float(depth_info.k[0]), float(depth_info.k[2])
    fy_d, cy_d = float(depth_info.k[4]), float(depth_info.k[5])
    if min(fx_r, fy_r, fx_d, fy_d) <= 0.0:
        raise ValueError('invalid camera intrinsics (non-positive focal length)')

    x_norm = (float(u) - cx_r) / fx_r
    y_norm = (float(v) - cy_r) / fy_r
    u_d = fx_d * x_norm + cx_d
    v_d = fy_d * y_norm + cy_d
    h_d, w_d = depth_m.shape[:2]

    if bbox is not None and len(bbox) == 4:
        x0, y0, x1, y1 = [float(val) for val in bbox]
        # Shrink to inner 50% core of the bounding box to avoid background spillover
        mx = 0.25 * max(4.0, x1 - x0)
        my = 0.25 * max(4.0, y1 - y0)
        ux0 = int(round(fx_d * ((x0 + mx - cx_r) / fx_r) + cx_d))
        ux1 = int(round(fx_d * ((x1 - mx - cx_r) / fx_r) + cx_d))
        vy0 = int(round(fy_d * ((y0 + my - cy_r) / fy_r) + cy_d))
        vy1 = int(round(fy_d * ((y1 - my - cy_r) / fy_r) + cy_d))
        c0 = max(0, min(w_d - 1, min(ux0, ux1)))
        c1 = max(c0 + 1, min(w_d, max(ux0, ux1) + 1))
        r0 = max(0, min(h_d - 1, min(vy0, vy1)))
        r1 = max(r0 + 1, min(h_d, max(vy0, vy1) + 1))
    else:
        radius = 8
        cu = int(round(u_d))
        cv_idx = int(round(v_d))
        c0 = max(0, min(w_d - 1, cu - radius))
        c1 = max(c0 + 1, min(w_d, cu + radius + 1))
        r0 = max(0, min(h_d - 1, cv_idx - radius))
        r1 = max(r0 + 1, min(h_d, cv_idx + radius + 1))

    patch = depth_m[r0:r1, c0:c1]
    valid = patch[np.isfinite(patch) & (patch >= min_depth_m) & (patch <= max_depth_m)]
    if valid.size == 0:
        raise ValueError(
            f'no valid depth samples near RGB ({u:.1f}, {v:.1f}) -> depth ({u_d:.1f}, {v_d:.1f})'
        )

    # Use 35th percentile so thin foreground objects (bottle/cup) win over table background.
    z_m = float(np.percentile(valid, 35))
    point_cam = np.array([x_norm * z_m, y_norm * z_m, z_m], dtype=float)
    return point_cam, z_m, (int(round(u_d)), int(round(v_d)))


def refine_object_centroid_in_base_link(
    u: float,
    v: float,
    rgb_info,
    depth_m: np.ndarray,
    depth_info,
    tf_se3: pin.SE3,
    *,
    bbox: list[float] | None = None,
    min_depth_m: float = 0.20,
    max_depth_m: float = 1.60,
) -> tuple[np.ndarray, float, tuple[int, int], bool]:
    """Refine an MLLM-selected RGB pixel (u, v) to the 3D centroid of that foreground object.

    Uses strictly RGB-D intrinsics, metric depth, and TF (zero ground-truth topics):
    projects the local depth window into base_link, masks pixels standing strictly above
    the tabletop surface, picks the connected component closest to (u_d, v_d), and returns
    its front-surface-compensated 3D center (falling back to single-point projection).
    """
    fx_r, cx_r = float(rgb_info.k[0]), float(rgb_info.k[2])
    fy_r, cy_r = float(rgb_info.k[4]), float(rgb_info.k[5])
    fx_d, cx_d = float(depth_info.k[0]), float(depth_info.k[2])
    fy_d, cy_d = float(depth_info.k[4]), float(depth_info.k[5])
    if min(fx_r, fy_r, fx_d, fy_d) <= 0.0:
        raise ValueError('invalid camera intrinsics (non-positive focal length)')

    x_norm = (float(u) - cx_r) / fx_r
    y_norm = (float(v) - cy_r) / fy_r
    u_d = fx_d * x_norm + cx_d
    v_d = fy_d * y_norm + cy_d
    h_d, w_d = depth_m.shape[:2]

    # Search window around MLLM click (covers typical ±35 px grid snapping without jumping tables)
    pad = 42
    if bbox is not None and len(bbox) == 4:
        x0, y0, x1, y1 = [float(val) for val in bbox]
        ux0 = int(round(fx_d * ((x0 - cx_r) / fx_r) + cx_d))
        ux1 = int(round(fx_d * ((x1 - cx_r) / fx_r) + cx_d))
        vy0 = int(round(fy_d * ((y0 - cy_r) / fy_r) + cy_d))
        vy1 = int(round(fy_d * ((y1 - cy_r) / fy_r) + cy_d))
        c0 = max(0, min(w_d - 1, min(ux0, ux1) - 16))
        c1 = max(c0 + 1, min(w_d, max(ux0, ux1) + 17))
        r0 = max(0, min(h_d - 1, min(vy0, vy1) - 16))
        r1 = max(r0 + 1, min(h_d, max(vy0, vy1) + 17))
    else:
        cu, cv_idx = int(round(u_d)), int(round(v_d))
        c0 = max(0, min(w_d - 1, cu - pad))
        c1 = max(c0 + 1, min(w_d, cu + pad + 1))
        r0 = max(0, min(h_d - 1, cv_idx - pad))
        r1 = max(r0 + 1, min(h_d, cv_idx + pad + 1))

    patch = depth_m[r0:r1, c0:c1]
    ys, xs = np.mgrid[r0:r1, c0:c1]
    valid = np.isfinite(patch) & (patch >= min_depth_m) & (patch <= max_depth_m)
    if not np.any(valid):
        point_cam, z_m, depth_uv = project_rgb_pixel_to_camera_3d(
            u, v, rgb_info, depth_m, depth_info, bbox=bbox
        )
        return np.asarray(tf_se3.act(point_cam), dtype=float), z_m, depth_uv, False

    xn = (xs - cx_d) / fx_d
    yn = (ys - cy_d) / fy_d
    pts_cam = np.stack([xn * patch, yn * patch, patch], axis=-1)
    rot = np.asarray(tf_se3.rotation, dtype=float)
    trans = np.asarray(tf_se3.translation, dtype=float)
    pts_base = np.einsum('ij,hwj->hwi', rot, pts_cam) + trans

    fg_mask = (
        valid
        & (pts_base[..., 0] >= 0.25)
        & (pts_base[..., 0] <= 0.68)
        & (pts_base[..., 1] >= -0.52)
        & (pts_base[..., 1] <= 0.30)
        & (pts_base[..., 2] >= TABLETOP_OBJECT_MIN_Z_BASE)
        & (pts_base[..., 2] <= TABLETOP_OBJECT_MAX_Z_BASE)
    ).astype(np.uint8)

    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(fg_mask, connectivity=8)
    local_u = u_d - c0
    local_v = v_d - r0
    best_label = -1
    best_dist = float('inf')
    for lbl in range(1, num_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < 25:
            continue
        # Prefer the connected object component whose pixel mask is closest to the MLLM click
        comp_ys, comp_xs = np.where(labels == lbl)
        d2 = (comp_xs - local_u) ** 2 + (comp_ys - local_v) ** 2
        min_d = float(np.sqrt(np.min(d2)))
        cx_c, cy_c = float(centroids[lbl][0]), float(centroids[lbl][1])
        cent_d = math.hypot(cx_c - local_u, cy_c - local_v)
        score = min_d + 0.25 * cent_d
        if score < best_dist:
            best_dist = score
            best_label = lbl

    if best_label < 0:
        point_cam, z_m, depth_uv = project_rgb_pixel_to_camera_3d(
            u, v, rgb_info, depth_m, depth_info, bbox=bbox
        )
        return np.asarray(tf_se3.act(point_cam), dtype=float), z_m, depth_uv, False

    sel = labels == best_label
    obj_pts = pts_base[sel]
    obj_depths = patch[sel]
    # Estimate front-surface-to-center depth offset directly from observed 3D cluster depth span
    # (thin flat boxes get ~12 mm; round cylinders like cup/milk get ~18-24 mm).
    x_front = float(np.percentile(obj_pts[:, 0], 20))
    x_back = float(np.percentile(obj_pts[:, 0], 85))
    surface_to_center = float(
        np.clip(0.55 * max(0.0, x_back - x_front), FRONT_SURFACE_MIN_OFFSET_M, FRONT_SURFACE_MAX_OFFSET_M)
    )
    x_center = x_front + surface_to_center
    y_center = float(np.median(obj_pts[:, 1]))
    z_center = float(np.median(obj_pts[:, 2]))
    z_m = float(np.median(obj_depths))
    refined_uv = (int(round(centroids[best_label][0] + c0)), int(round(centroids[best_label][1] + r0)))
    return np.array([x_center, y_center, z_center], dtype=float), z_m, refined_uv, True


def lookup_se3(tf_buffer, source_frame: str, target_frame: str) -> pin.SE3:
    tf_msg = tf_buffer.lookup_transform(target_frame, source_frame, Time()).transform
    p = tf_msg.translation
    q = tf_msg.rotation
    return pin.SE3(pin.Quaternion(q.w, q.x, q.y, q.z).matrix(), np.array([p.x, p.y, p.z]))


def transform_point_to_frame(tf_buffer, point_xyz: np.ndarray, source_frame: str, target_frame: str) -> np.ndarray:
    """Transform a 3D point from source_frame to target_frame using the latest TF."""
    se3 = lookup_se3(tf_buffer, source_frame, target_frame)
    return np.asarray(se3.act(np.asarray(point_xyz, dtype=float)), dtype=float)


class GraspToolExecutor:
    """Implements the three simulation-facing tools (look, grasp, gripper)."""

    def __init__(self, node, target: str, *, solver=None, settings: dict | None = None) -> None:
        self.node = node
        self.target = target
        self.solver = solver or create_ik_solver(X2IKConfig.default_omnipicker(), backend='auto')
        if settings is None:
            handoff_path = config_directory() / 'grasp/handoff.json'
            settings = json.loads(handoff_path.read_text()) if handoff_path.is_file() else {}
        self.settings = settings
        self.target_offsets = self.settings.get('target_ik_offsets_m', {}).get(
            target, {'forward': 0.0, 'vertical': 0.0}
        )
        self.last_rgb = None
        self.last_depth_m = None
        self.last_rgb_info = None
        self.last_depth_info = None
        self.last_attempt_uv: tuple[float, float] | None = None
        self.last_annotated_rgb = None
        self.last_grasp_ee_xyz: list[float] | None = None
        self.last_grasp_arm_pos: list[float] | None = None
        self.arm_state_label = 'folded'
        self.holding_confirmed = False
        self.backoff_total_m = 0.0
        self.max_backoff_m = 0.10
        self.forward_adjust_total_m = 0.0
        self.max_forward_adjust_m = MAX_FORWARD_ADJUST_M

    def _spin_sleep(self, seconds: float) -> None:
        end = time.monotonic() + max(0.0, seconds)
        while time.monotonic() < end and self.node.healthy():
            self.node.wait(lambda: True, 'spin', 0.05)
            time.sleep(min(0.02, max(0.0, end - time.monotonic())))

    def _fresh_arm_pos(self) -> list[float]:
        values = self.node.wait_for_arm_positions('fresh AimDK arm feedback for LLM grasp')
        return [float(values[name]) for name in ARM_POS_ORDER]

    def _servo_right(self) -> dict[str, Any]:
        servo = self.node.latest.get('claw_servo')
        if isinstance(servo, dict) and isinstance(servo.get('right'), dict):
            return dict(servo['right'])
        return {}

    def _hand_opening_pair(self) -> tuple[float, float]:
        msg = self.node.latest.get('hands')
        if msg is not None:
            try:
                vals = hand_openings(msg)
                return float(vals[0]), float(vals[1])
            except ValueError:
                pass
        return (1.0, 1.0)

    def _solve_right_axis(self, target_xyz: list[float], seed_arm: list[float]) -> list[float]:
        candidates = [list(seed_arm), list(INITIAL)]
        for idx in (9, 10, 13):
            for delta in (-0.2, 0.2):
                perturbed = list(seed_arm)
                perturbed[idx] += delta
                candidates.append(self.solver.clip_arm_pos(perturbed))

        best = None
        for ori_eps in (0.05, 0.08, 0.12):
            for seed in candidates:
                res = self.solver.solve_axis(
                    side=ArmSide.RIGHT,
                    target_xyz=target_xyz,
                    target_axis=GRASP_AXIS_WORLD,
                    current_arm_pos=seed,
                    orientation_weight=1.0,
                    orientation_eps=ori_eps,
                )
                if res.success:
                    return list(res.arm_pos)
                if best is None or res.error_norm < best.error_norm:
                    best = res
        if best is not None:
            pos_err = getattr(best, 'position_error_norm', best.error_norm)
            ori_err = getattr(best, 'orientation_error_norm', 0.0)
            if pos_err is not None and pos_err <= 0.008 and (ori_err is None or ori_err <= 0.15):
                return list(best.arm_pos)
        err = best.error_norm if best is not None else float('inf')
        raise RuntimeError(
            f'right-arm IK failed for {target_xyz} (best error={err:.4f} m)'
        )

    def _execute_arm_segment(
        self, start_arm: list[float], goal_arm: list[float], duration: float, hands: tuple[float, float]
    ) -> None:
        self.node.command.execute_arm(
            list(start_arm),
            list(goal_arm),
            float(duration),
            (float(hands[0]), float(hands[1])),
            cancel_requested=lambda: not self.node.healthy(),
        )
        if not self.node.healthy():
            raise RuntimeError('Unity failed during arm motion: ' + str(self.node.latest.get('competition')))

    def _execute_right_hand(self, position: float, seconds: float) -> None:
        self.node.command.execute_hand(
            'right',
            None,
            float(position),
            float(seconds),
            cancel_requested=lambda: not self.node.healthy(),
        )
        if not self.node.healthy():
            raise RuntimeError('Unity failed during gripper motion: ' + str(self.node.latest.get('competition')))

    def _perform_safe_backoff(self, distance_m: float) -> tuple[bool, str]:
        remaining = self.max_backoff_m - self.backoff_total_m
        step = min(0.05, max(0.02, float(distance_m)), remaining)
        if step < 0.02 - 1e-6:
            return False, 'backoff budget exhausted (10 cm max)'
        odom = self.node.latest.get('odom')
        if odom is None:
            return False, 'odometry unavailable for backoff'
        pose = odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        goal = (
            pose.position.x - step * math.cos(yaw),
            pose.position.y - step * math.sin(yaw),
            yaw,
        )
        from eldercare_delivery.msg import NavigationGoal

        self.node.mode('STAND_DEFAULT')
        self.node.nav(goal, NavigationGoal.GRASP_ADJUST)
        self.node.wait(lambda: self.node.latest['control'].get('standing'), 'standing after backoff', 15)
        self.node.mode('UPPERBODY_REMOTE_SPLIT')
        self.backoff_total_m += step
        self.node.parking_pose = goal
        return True, f'backed off {step:.3f} m safely; call look() to re-observe before grasping'

    def _perform_safe_forward_adjust(self, distance_m: float) -> tuple[bool, str]:
        remaining = self.max_forward_adjust_m - self.forward_adjust_total_m
        step = min(0.04, max(0.02, float(distance_m)), remaining)
        if step < 0.02 - 1e-6:
            max_cm = int(round(self.max_forward_adjust_m * 100))
            return False, f'forward adjust budget exhausted ({max_cm} cm max)'
        odom = self.node.latest.get('odom')
        if odom is None:
            return False, 'odometry unavailable for forward adjust'
        if self.arm_state_label != 'folded':
            current_arm = self._fresh_arm_pos()
            self._execute_right_hand(1.0, 0.5)
            self._execute_arm_segment(current_arm, INITIAL, 1.2, (0.0, 1.0))
            self.arm_state_label = 'folded'
        pose = odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        goal = (
            pose.position.x + step * math.cos(yaw),
            pose.position.y + step * math.sin(yaw),
            yaw,
        )
        from eldercare_delivery.msg import NavigationGoal

        self.node.mode('STAND_DEFAULT')
        self.node.nav(goal, NavigationGoal.GRASP_ADJUST)
        self.node.wait(
            lambda: self.node.latest['control'].get('standing'),
            'standing after forward adjust',
            15,
        )
        self.node.mode('UPPERBODY_REMOTE_SPLIT')
        self.forward_adjust_total_m += step
        self.node.parking_pose = goal
        return True, (
            f'moved forward {step:.3f} m safely (total +{self.forward_adjust_total_m:.3f} m); '
            'call look() to re-observe before grasping'
        )

    def look(self, *, head_yaw: float = 0.0, head_pitch: float = 0.0) -> dict[str, Any]:
        """Capture fresh RGB-D frame, render labeled grid overlay, and return robot telemetry."""
        requested_at = time.monotonic()
        self.node.wait(
            lambda: not self.node.healthy()
            or (
                self.node.received.get('rgb', 0.0) >= requested_at - 0.5
                and 'rgb' in self.node.latest
                and 'depth' in self.node.latest
                and 'rgb_camera_info' in self.node.latest
                and 'depth_camera_info' in self.node.latest
            ),
            'fresh RGB-D frame and CameraInfo',
            10.0,
        )
        if not self.node.healthy():
            raise RuntimeError('Unity failed while capturing camera frame')

        rgb_msg = self.node.latest['rgb']
        depth_msg = self.node.latest['depth']
        rgb_info = self.node.latest['rgb_camera_info']
        depth_info = self.node.latest['depth_camera_info']

        rgb = decode_rgb_image(rgb_msg)
        depth_m = decode_depth_image_m(depth_msg)
        self.last_rgb = rgb
        self.last_depth_m = depth_m
        self.last_rgb_info = rgb_info
        self.last_depth_info = depth_info

        annotated = draw_coordinate_grid(
            rgb, step=GRID_STEP_PX, last_attempt_uv=self.last_attempt_uv
        )
        self.last_annotated_rgb = annotated
        image_b64 = encode_rgb_jpeg_base64(annotated)

        arm_pos = self._fresh_arm_pos()
        right_ee = self.solver.fk_xyz(ArmSide.RIGHT, arm_pos)
        hand_l, hand_r = self._hand_opening_pair()
        servo_r = self._servo_right()

        return {
            'success': True,
            'image_width': int(rgb.shape[1]),
            'image_height': int(rgb.shape[0]),
            'grid_step_px': GRID_STEP_PX,
            'target': self.target,
            'target_description': TARGET_DESCRIPTIONS_EN.get(self.target, self.target),
            'arm_state': self.arm_state_label,
            'right_ee_xyz_base_link': [round(float(v), 4) for v in right_ee],
            'gripper_openings': {'left': round(hand_l, 3), 'right': round(hand_r, 3)},
            'right_gripper_holding': bool(servo_r.get('holding', False)),
            'right_gripper_fault': bool(servo_r.get('fault', False)),
            'image_base64': image_b64,
        }

    def grasp(
        self,
        *,
        u: float,
        v: float,
        bbox: list[float] | None = None,
        x_offset_m: float = 0.0,
        y_offset_m: float = 0.0,
        z_offset_m: float = 0.0,
    ) -> dict[str, Any]:
        """Project target pixel (u, v) to 3D base_link, validate reachability, and approach."""
        if (
            self.last_rgb is None
            or self.last_depth_m is None
            or self.last_rgb_info is None
            or self.last_depth_info is None
        ):
            return {
                'success': False,
                'error': 'No camera observation yet. Call look() first.',
            }

        width, height = int(self.last_rgb.shape[1]), int(self.last_rgb.shape[0])
        if not (0.0 <= float(u) < width and 0.0 <= float(v) < height):
            return {
                'success': False,
                'error': f'Pixel ({u}, {v}) is outside image bounds [0..{width - 1}, 0..{height - 1}].',
            }
        self.last_attempt_uv = (float(u), float(v))

        source_frame = self.last_rgb_info.header.frame_id or 'rgbd_head_front'
        try:
            self.node.wait(
                lambda: not self.node.healthy()
                or self.node.tf.can_transform('base_link', source_frame, Time()),
                'TF base_link <- ' + source_frame,
                5.0,
            )
            tf_se3 = lookup_se3(self.node.tf, source_frame, 'base_link')
            point_base, depth_val, depth_uv, refined = refine_object_centroid_in_base_link(
                u,
                v,
                self.last_rgb_info,
                self.last_depth_m,
                self.last_depth_info,
                tf_se3,
                bbox=bbox,
            )
        except Exception as error:
            return {'success': False, 'error': f'RGB-D 3D localization failed: {error}'}

        # Avoid double-counting forward offset when RGB-D centroid already adds front-to-center.
        extra_forward = 0.0 if refined else float(self.target_offsets.get('forward', 0.0))
        x_off = float(np.clip(x_offset_m, -0.05, 0.05)) + extra_forward
        y_off = float(np.clip(y_offset_m, -0.05, 0.05))
        z_off = float(np.clip(z_offset_m, -0.04, 0.04)) + float(self.target_offsets.get('vertical', 0.0))

        # Gripper base sits GRIPPER_REACH_M (0.10 m) behind the fingertip grasp center.
        base_grasp_x = float(point_base[0]) - GRIPPER_REACH_M + extra_forward
        raw_grasp_x = float(point_base[0]) - GRIPPER_REACH_M + x_off
        grasp_x = raw_grasp_x
        grasp_y = float(point_base[1]) + y_off
        grasp_z = float(np.clip(DEFAULT_GRASP_PLANE_Z + z_off, 0.125, 0.190))

        # Sanity & reachability checks matching X2 right-arm envelope
        low_x, high_x = GRASP_X_REACHABLE
        if grasp_y > -ARM_CENTERLINE_CLEARANCE:
            return {
                'success': False,
                'target_3d_base_link': [round(float(v), 4) for v in point_base],
                'planned_ee_xyz': [round(grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                'error': (
                    f'Selected pixel ({u:.0f}, {v:.0f}) maps to Y={grasp_y:.3f} m which is too close '
                    f'to/left of robot centerline (right arm requires Y <= {-ARM_CENTERLINE_CLEARANCE:.2f} m). '
                    'Verify you selected the right target object and not a neighboring distractor.'
                ),
            }
        if raw_grasp_x < low_x:
            ok, msg = self._perform_safe_backoff(low_x + 0.05 - raw_grasp_x)
            return {
                'success': False,
                'backed_off': ok,
                'target_3d_base_link': [round(float(v), 4) for v in point_base],
                'error': f'Target too close (grasp_x={raw_grasp_x:.3f} < {low_x:.2f} m): {msg}',
            }
        if raw_grasp_x > high_x + FORWARD_ADJUST_MAX_EXCESS_M:
            return {
                'success': False,
                'target_3d_base_link': [round(float(v), 4) for v in point_base],
                'planned_ee_xyz': [round(raw_grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                'error': (
                    f'Selected pixel ({u:.0f}, {v:.0f}) maps to grasp_x={raw_grasp_x:.3f} m > '
                    f'{high_x:.2f} m (far beyond right-arm reach). Check if you clicked a '
                    'background object or far edge; choose the front/center of the actual '
                    'target object and do NOT use positive x_offset_m.'
                ),
            }
        if raw_grasp_x > high_x + 0.005:
            if x_offset_m > 0.005 and base_grasp_x <= high_x:
                return {
                    'success': False,
                    'target_3d_base_link': [round(float(v), 4) for v in point_base],
                    'planned_ee_xyz': [round(raw_grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                    'error': (
                        f'Positive x_offset_m={x_offset_m:+.3f} m pushed grasp_x={raw_grasp_x:.3f} '
                        f'm beyond right-arm reach ({high_x:.2f} m). Target is too far; remove '
                        'positive x_offset_m (use 0 or a small negative x_offset_m) and retry.'
                    ),
                }
            ok, msg = self._perform_safe_forward_adjust(raw_grasp_x - (high_x - 0.035))
            if ok:
                return {
                    'success': False,
                    'moved_forward': True,
                    'target_3d_base_link': [round(float(v), 4) for v in point_base],
                    'planned_ee_xyz': [round(raw_grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                    'error': (
                        f'Target too far for right-arm reach (grasp_x={raw_grasp_x:.3f} > '
                        f'{high_x:.2f} m): {msg}. Do NOT add positive x_offset_m on retry.'
                    ),
                }
            return {
                'success': False,
                'moved_forward': False,
                'target_3d_base_link': [round(float(v), 4) for v in point_base],
                'planned_ee_xyz': [round(raw_grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                'error': (
                    f'Target too far for right-arm reach (grasp_x={raw_grasp_x:.3f} > '
                    f'{high_x:.2f} m; {msg}). Do NOT increase x_offset_m; try a small '
                    'negative x_offset_m (e.g. -0.02) or choose the front/center pixel '
                    'of the actual target object.'
                ),
            }
        grasp_x = min(raw_grasp_x, high_x - 0.008)

        pre_xyz = [max(0.16, grasp_x - PRE_GRASP_STANDOFF_M), grasp_y, grasp_z + PRE_GRASP_UPWARD_M]
        approach_waypoints = []
        for idx in range(1, APPROACH_STEPS + 1):
            alpha = idx / float(APPROACH_STEPS)
            approach_waypoints.append(
                [
                    pre_xyz[0] + alpha * (grasp_x - pre_xyz[0]),
                    grasp_y,
                    pre_xyz[2] + alpha * (grasp_z - pre_xyz[2]),
                ]
            )

        # Solve full IK sequence before moving hardware so partial failures never leave arm stranded
        try:
            current_arm = self._fresh_arm_pos()
            pre_arm = self._solve_right_axis(pre_xyz, INITIAL)
            approach_arms = []
            prev_seed = pre_arm
            for wp in approach_waypoints:
                solved = self._solve_right_axis(wp, prev_seed)
                approach_arms.append(solved)
                prev_seed = solved
        except RuntimeError as error:
            if raw_grasp_x >= FAR_REACH_IK_X_THRESHOLD_M:
                if x_offset_m > 0.005 and base_grasp_x < FAR_REACH_IK_X_THRESHOLD_M:
                    return {
                        'success': False,
                        'target_3d_base_link': [round(float(v), 4) for v in point_base],
                        'planned_ee_xyz': [round(grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                        'error': (
                            f'{error}. Target is TOO FAR because positive '
                            f'x_offset_m={x_offset_m:+.3f} m pushed grasp_x={raw_grasp_x:.3f} m '
                            'to the far right-arm reach limit. Remove positive x_offset_m '
                            '(use 0 or a small negative value) and retry.'
                        ),
                    }
                ok, msg = self._perform_safe_forward_adjust(max(0.03, raw_grasp_x - 0.315))
                if ok:
                    return {
                        'success': False,
                        'moved_forward': True,
                        'target_3d_base_link': [round(float(v), 4) for v in point_base],
                        'planned_ee_xyz': [round(grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                        'error': (
                            f'{error}. Target is near/beyond the far right-arm reach limit '
                            f'(grasp_x={raw_grasp_x:.3f} m): {msg}. '
                            'Do NOT add positive x_offset_m on retry.'
                        ),
                    }
                return {
                    'success': False,
                    'moved_forward': False,
                    'target_3d_base_link': [round(float(v), 4) for v in point_base],
                    'planned_ee_xyz': [round(grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                    'error': (
                        f'{error}. Target is TOO FAR (near/beyond far right-arm reach limit '
                        f'at grasp_x={raw_grasp_x:.3f} m; {msg}). Do NOT increase x_offset_m; '
                        'try a small negative x_offset_m (e.g. -0.015 to -0.025) or slightly '
                        'higher z_offset_m (e.g. +0.01) after re-checking with look().'
                    ),
                }
            return {
                'success': False,
                'target_3d_base_link': [round(float(v), 4) for v in point_base],
                'planned_ee_xyz': [round(grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
                'error': (
                    f'{error}. Requested pose (x={grasp_x:.3f}, y={grasp_y:.3f}, '
                    f'z={grasp_z:.3f} m) is outside right-arm IK workspace. Call look() to '
                    'verify the target pixel (u, v) and avoid pushing x farther away.'
                ),
            }

        # Execute collision-safe sequence: ensure folded -> open right claw -> pre-grasp -> approach
        self.node.mode('UPPERBODY_REMOTE_SPLIT')
        if self.arm_state_label != 'folded':
            self._execute_right_hand(1.0, 0.5)
            self._execute_arm_segment(current_arm, INITIAL, 1.2, (0.0, 1.0))
            current_arm = list(INITIAL)

        self._execute_right_hand(1.0, 0.6)
        self._execute_arm_segment(current_arm, pre_arm, 1.1, (0.0, 1.0))
        step_dur = 1.2 / float(APPROACH_STEPS)
        prev_arm = pre_arm
        for wp_arm in approach_arms:
            self._execute_arm_segment(prev_arm, wp_arm, step_dur, (0.0, 1.0))
            prev_arm = wp_arm
        self._spin_sleep(0.20)

        self.last_grasp_ee_xyz = [grasp_x, grasp_y, grasp_z]
        self.last_grasp_arm_pos = list(prev_arm)
        self.arm_state_label = 'at_target'

        final_ee = self.solver.fk_xyz(ArmSide.RIGHT, self._fresh_arm_pos())
        return {
            'success': True,
            'depth_m': round(depth_val, 4),
            'depth_pixel': list(depth_uv),
            'centroid_refined': refined,
            'target_3d_base_link': [round(float(v), 4) for v in point_base],
            'planned_ee_xyz': [round(grasp_x, 4), round(grasp_y, 4), round(grasp_z, 4)],
            'actual_ee_xyz': [round(float(v), 4) for v in final_ee],
            'message': 'Right gripper positioned around target. Call gripper(action="close") to grasp and lift.',
        }

    def gripper(
        self,
        *,
        action: str,
        position: float | None = None,
        lift_after_close: bool = True,
    ) -> dict[str, Any]:
        """Open or close right gripper; on close, verify physical hold, lift, and retract."""
        action = str(action).strip().lower()
        if action not in ('open', 'close', 'set'):
            return {'success': False, 'error': f'invalid gripper action: {action}'}

        if action == 'open':
            target_pos = 1.0 if position is None else float(np.clip(position, 0.0, 1.0))
            self._execute_right_hand(target_pos, 0.6)
            self.holding_confirmed = False
            hand_l, hand_r = self._hand_opening_pair()
            return {
                'success': True,
                'action': 'open',
                'right_opening': round(hand_r, 3),
                'holding': False,
            }

        target_pos = (
            GRIP_CLOSE_POSITION if position is None else float(np.clip(position, 0.0, 1.0))
        )
        self._execute_right_hand(target_pos, 1.2)
        self._spin_sleep(0.35)

        servo_r = self._servo_right()
        holding = bool(servo_r.get('holding', False))
        fault = bool(servo_r.get('fault', False))
        hand_l, hand_r = self._hand_opening_pair()

        # Check physical hold before lifting; if not holding, retract cleanly for retry
        if not holding or fault:
            # Wait briefly up to 0.6s in case preload hold is still settling
            deadline = time.monotonic() + 0.6
            while time.monotonic() < deadline and self.node.healthy():
                servo_r = self._servo_right()
                holding = bool(servo_r.get('holding', False))
                fault = bool(servo_r.get('fault', False))
                if holding and not fault:
                    break
                self._spin_sleep(0.05)

        if not holding or fault:
            # Open and retract back to folded pose so camera view is clear for retry
            self._execute_right_hand(1.0, 0.5)
            cur = self._fresh_arm_pos()
            if self.last_grasp_ee_xyz is not None:
                gx, gy, gz = self.last_grasp_ee_xyz
                try:
                    clear_arm = self._solve_right_axis([max(0.16, gx - 0.12), gy, gz + 0.04], cur)
                    self._execute_arm_segment(cur, clear_arm, 0.8, (0.0, 1.0))
                    cur = clear_arm
                except RuntimeError:
                    pass
            self._execute_arm_segment(cur, INITIAL, 1.2, (0.0, 1.0))
            self.arm_state_label = 'folded'
            self.holding_confirmed = False
            return {
                'success': False,
                'action': action,
                'holding': False,
                'fault': fault,
                'right_opening': round(hand_r, 3),
                'message': (
                    'Gripper closed without establishing physical contact hold on the object. '
                    'Arm has retracted to a clear view; call look() to re-check alignment and retry.'
                ),
            }

        if not lift_after_close:
            self.holding_confirmed = True
            return {
                'success': True,
                'action': action,
                'holding': True,
                'ready_for_carry': False,
                'right_opening': round(hand_r, 3),
            }

        # Smoothly lift vertically, pull back clear of table, then fold gently to INITIAL carry pose
        cur_arm = self._fresh_arm_pos()
        base_ee = self.last_grasp_ee_xyz or self.solver.fk_xyz(ArmSide.RIGHT, cur_arm)
        gx, gy, gz = float(base_ee[0]), float(base_ee[1]), float(base_ee[2])
        lift_step_dur = 1.4 / float(LIFT_STEPS)
        for idx in range(1, LIFT_STEPS + 1):
            alpha = idx / float(LIFT_STEPS)
            wp_xyz = [gx, gy, gz + alpha * POST_GRASP_LIFT_M]
            try:
                wp_arm = self._solve_right_axis(wp_xyz, cur_arm)
            except RuntimeError:
                break
            self._execute_arm_segment(cur_arm, wp_arm, lift_step_dur, (0.0, target_pos))
            cur_arm = wp_arm

        # High retract away from table before folding to INITIAL
        retract_xyz = [max(0.16, gx - 0.12), gy, gz + POST_GRASP_LIFT_M]
        try:
            retract_arm = self._solve_right_axis(retract_xyz, cur_arm)
            self._execute_arm_segment(cur_arm, retract_arm, 1.2, (0.0, target_pos))
            cur_arm = retract_arm
        except RuntimeError:
            pass

        self._execute_arm_segment(cur_arm, INITIAL, 2.2, (0.0, target_pos))
        wait_arm_tracking(self.node, INITIAL, 'LLM post-grasp carry pose tracking', tolerance=0.04)
        self._spin_sleep(0.25)

        servo_after = self._servo_right()
        holding_after = bool(servo_after.get('holding', False))
        fault_after = bool(servo_after.get('fault', False))
        self.arm_state_label = 'folded'
        self.holding_confirmed = holding_after and not fault_after

        if not self.holding_confirmed:
            self._execute_right_hand(1.0, 0.5)
            return {
                'success': False,
                'action': action,
                'holding': False,
                'fault': fault_after,
                'message': (
                    'Object slipped during lift/retract. Gripper opened and arm is clear; '
                    'call look() to inspect the table and retry.'
                ),
            }

        return {
            'success': True,
            'action': action,
            'holding': True,
            'fault': False,
            'ready_for_carry': True,
            'right_opening': round(self._hand_opening_pair()[1], 3),
            'message': 'Object grasped, lifted, and retracted into carry pose with confirmed physical hold.',
        }
