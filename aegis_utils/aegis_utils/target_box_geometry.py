"""
Geometry of the `ReacherEnv` target box seen by the scene camera, without ROS.

The box lies on the table at (x, y, yaw) of the robot base frame. Its pose in the image is measured by
fitting the projected silhouette of the box (top and side faces, so no parallax error) to the red blob.
"""

import math
from typing import NamedTuple

import cv2
import numpy as np
from scipy.optimize import least_squares

# aegis_gym ReacherEnv: `box_size_default` and the spawn area (offset, length) [m]
BOX_SIZE = (0.03, 0.08, 0.06)
SPAWN_X = (0.36, 0.22)
SPAWN_Y = (-0.2, 0.4)
MAX_YAW = math.pi / 4

_MASK_32 = 0xFFFFFFFF


class PlanarPose(NamedTuple):
    x: float  # [m]
    y: float  # [m]
    yaw: float  # [rad]


class Camera(NamedTuple):
    K: np.ndarray  # [3, 3] of the rectified image
    T_base_cam: np.ndarray  # [4, 4] pose of the optical frame in the base frame


def cropped_intrinsics(K: np.ndarray, full_size, size) -> np.ndarray:
    """`K` of the `full_size` (width, height) image for its centred crop of `size`."""
    K = np.array(K, dtype=float)
    K[0, 2] -= (full_size[0] - size[0]) / 2
    K[1, 2] -= (full_size[1] - size[1]) / 2
    return K


def _lowbias32(x: int) -> int:
    x ^= x >> 16
    x = (x * 0x7FEB352D) & _MASK_32
    x ^= x >> 15
    x = (x * 0x846CA68B) & _MASK_32
    return x ^ (x >> 16)


def seeded_target(seed: int) -> PlanarPose:
    """The box pose of `ReacherEnv.reset_seeded([seed])` (aegis_gym `hash_uniform()`)."""
    key = _lowbias32(seed & _MASK_32)
    u = [
        (_lowbias32((key + j * 0x9E3779B9) & _MASK_32) >> 8) / float(1 << 24)
        for j in (1, 2, 3)
    ]
    return PlanarPose(
        SPAWN_X[0] + u[0] * SPAWN_X[1],
        SPAWN_Y[0] + u[1] * SPAWN_Y[1],
        (2.0 * u[2] - 1.0) * MAX_YAW,
    )


def yaw_difference(a: float, b: float) -> float:
    """a - b in [-90, 90) deg: the box looks the same after a half turn."""
    return (a - b + math.pi / 2) % math.pi - math.pi / 2


def box_corners(pose: PlanarPose, size, table_z: float) -> np.ndarray:
    """[8, 3] corners in the base frame: the bottom face (counterclockwise), then the top one."""
    hx, hy = size[0] / 2, size[1] / 2
    local = np.array([(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)])
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    xy = local @ np.array([[c, s], [-s, c]]) + [pose.x, pose.y]
    return np.vstack(
        [np.c_[xy, np.full(4, table_z)], np.c_[xy, np.full(4, table_z + size[2])]]
    )


def project(points: np.ndarray, cam: Camera) -> np.ndarray:
    """[N, 3] points in the base frame -> [N, 2] pixels."""
    p_cam = (points - cam.T_base_cam[:3, 3]) @ cam.T_base_cam[:3, :3]
    uvw = p_cam @ cam.K.T
    return uvw[:, :2] / uvw[:, 2:3]


def _polygon_descriptor(polygon: np.ndarray) -> np.ndarray:
    """Centroid, axis (doubled angle) and size of a filled polygon, all in pixels."""
    m = cv2.moments(polygon.astype(np.float32).reshape(-1, 1, 2))
    area = max(m["m00"], 1e-6)
    a, b, c = m["mu20"] / area, 2.0 * m["mu11"] / area, m["mu02"] / area
    angle2 = math.atan2(b, a - c)
    r = math.sqrt(area)
    return np.array(
        [
            m["m10"] / area,
            m["m01"] / area,
            r * math.cos(angle2),
            r * math.sin(angle2),
        ]
    )


def silhouette(pose: PlanarPose, size, table_z: float, cam: Camera) -> np.ndarray:
    """[M, 2] convex outline of the projected box."""
    px = project(box_corners(pose, size, table_z), cam).astype(np.float32)
    return cv2.convexHull(px).reshape(-1, 2)


def red_blob(bgr: np.ndarray, min_area_px: float = 150.0) -> np.ndarray | None:
    """[M, 2] convex outline of the largest saturated red blob, None without one."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 130, 60), (10, 255, 255)) | cv2.inRange(
        hsv, (170, 130, 60), (180, 255, 255)
    )
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    blob = max(contours, key=cv2.contourArea)
    if cv2.contourArea(blob) < min_area_px:
        return None
    return cv2.convexHull(blob).reshape(-1, 2)


def fit_box(
    outline: np.ndarray, size, table_z: float, cam: Camera
) -> tuple[PlanarPose, float]:
    """
    The pose whose silhouette matches the measured `outline`, and the ratio of the measured to the
    expected area (well below 1: the box is partly hidden, the pose is not reliable).
    """
    target = _polygon_descriptor(outline)
    # start: the blob centre on the plane of half the box height, four headings
    ray = cam.T_base_cam[:3, :3] @ np.linalg.solve(cam.K, [*target[:2], 1.0])
    origin = cam.T_base_cam[:3, 3]
    t = (table_z + size[2] / 2 - origin[2]) / ray[2]
    x0, y0 = origin[:2] + t * ray[:2]

    def residual(p):
        return (
            _polygon_descriptor(silhouette(PlanarPose(*p), size, table_z, cam)) - target
        )

    fits = [
        least_squares(
            residual, (x0, y0, yaw), x_scale=(0.01, 0.01, 0.1), diff_step=1e-4
        )
        for yaw in np.arange(4) * math.pi / 4 + 0.1
    ]
    x, y, yaw = min(fits, key=lambda f: f.cost).x
    pose = PlanarPose(float(x), float(y), yaw_difference(float(yaw), 0.0))
    expected = cv2.contourArea(silhouette(pose, size, table_z, cam))
    return pose, float(
        cv2.contourArea(outline.astype(np.float32)) / max(expected, 1e-6)
    )
