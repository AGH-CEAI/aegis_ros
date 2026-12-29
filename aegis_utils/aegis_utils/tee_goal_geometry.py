"""
Geometry of the `PushTEnv` goal marker (a flat red T on the table) seen by the scene camera, without ROS.

The marker lies in the table plane, so its image is a homography of it: the red pixels are moved to a metric
top view and the T is fitted there. Unlike the target box, the T has no symmetry: the yaw is unambiguous.
"""

import math

import cv2
import numpy as np
from scipy.optimize import least_squares

from aegis_utils.target_box_geometry import Camera, PlanarPose, project

# aegis_gym PushTEnv: the T_shape footprint, bar 200 x 50 mm along x, stem 50 x 150 mm along -y [m]
TEE_OUTLINE = np.array(
    [
        (0.1, 0.025),
        (-0.1, 0.025),
        (-0.1, -0.025),
        (-0.025, -0.025),
        (-0.025, -0.175),
        (0.025, -0.175),
        (0.025, -0.025),
        (0.1, -0.025),
    ]
)
# the top view of the table: the area of the marker around any goal of the training [m] and its resolution [m/px]
VIEW_MIN, VIEW_MAX = np.array([0.20, -0.36]), np.array([0.76, 0.36])
RESOLUTION = 0.001
COARSE = 5  # [px] of the fine top view per pixel of the search
MIN_VISIBLE = (
    0.6  # of the marker's area, below: most of it is hidden, the pose is not reliable
)


def angle_difference(a: float, b: float) -> float:
    """a - b in [-pi, pi)."""
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def tee_outline(pose: PlanarPose) -> np.ndarray:
    """[8, 2] corners of the T in the base frame [m]."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return TEE_OUTLINE @ np.array([[c, s], [-s, c]]) + [pose.x, pose.y]


def tee_pixels(pose: PlanarPose, table_z: float, cam: Camera) -> np.ndarray:
    """[8, 2] corners of the T lying on the table, in the undistorted image."""
    return project(np.c_[tee_outline(pose), np.full(len(TEE_OUTLINE), table_z)], cam)


def red_mask(bgr: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 130, 60), (10, 255, 255)) | cv2.inRange(
        hsv, (170, 130, 60), (180, 255, 255)
    )
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def top_view(mask: np.ndarray, table_z: float, cam: Camera) -> np.ndarray:
    """The mask on the table plane: row = x, column = y of the base frame, `RESOLUTION` per pixel."""
    rows, cols = np.round((VIEW_MAX - VIEW_MIN) / RESOLUTION).astype(int)
    view_px = np.float32([(0, 0), (cols, 0), (cols, rows), (0, rows)])
    xy = VIEW_MIN + view_px[:, ::-1] * RESOLUTION
    image_px = project(np.c_[xy, np.full(4, table_z)], cam).astype(np.float32)
    H = cv2.getPerspectiveTransform(view_px, image_px)
    return cv2.warpPerspective(
        mask, H, (int(cols), int(rows)), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP
    )


def table_window(table_z: float, cam: Camera, size) -> np.ndarray:
    """[[left, top], [right, bottom]] pixels of the area of `top_view()`, within the image of `size` (width, height)."""
    corners = [
        (x, y) for x in (VIEW_MIN[0], VIEW_MAX[0]) for y in (VIEW_MIN[1], VIEW_MAX[1])
    ]
    px = project(np.c_[corners, np.full(4, table_z)], cam)
    window = np.round([px.min(axis=0), px.max(axis=0)])
    return np.clip(window, 0, size).astype(int)


def _to_view(xy: np.ndarray) -> np.ndarray:
    """[N, 2] base frame points -> (column, row) of the top view."""
    return ((xy - VIEW_MIN) / RESOLUTION)[:, ::-1]


def _coarse_pose(view: np.ndarray) -> PlanarPose:
    """The best of all the headings (5 deg) and positions: red inside the T, no red around it."""
    small = cv2.resize(
        view, None, fx=1 / COARSE, fy=1 / COARSE, interpolation=cv2.INTER_AREA
    )
    small = small.astype(np.float32) / 255
    half = round(0.22 / RESOLUTION / COARSE)
    best = (-np.inf, None)
    for yaw in np.radians(np.arange(0, 360, 5)):
        outline = tee_outline(PlanarPose(0.0, 0.0, yaw))[:, ::-1] / RESOLUTION / COARSE
        inside = np.zeros((2 * half + 1,) * 2, np.uint8)
        cv2.fillPoly(inside, [np.round(outline + half).astype(np.int32)], 1)
        ring = cv2.dilate(inside, np.ones((7, 7), np.uint8)) - inside
        kernel = inside / inside.sum() - ring / ring.sum()
        score = cv2.filter2D(small, cv2.CV_32F, kernel, borderType=cv2.BORDER_CONSTANT)
        _, value, _, (col, row) = cv2.minMaxLoc(score)
        if value > best[0]:
            xy = VIEW_MIN + (np.array([row, col]) + 0.5) * COARSE * RESOLUTION
            best = (value, PlanarPose(float(xy[0]), float(xy[1]), float(yaw)))
    return best[1]


def _outline_distances(points: np.ndarray, corners: np.ndarray) -> np.ndarray:
    """[N] distances of the points to the closed outline."""
    a, b = corners, np.roll(corners, -1, axis=0)
    ab, ap = b - a, points[:, None] - a
    t = np.clip((ap * ab).sum(-1) / (ab * ab).sum(-1), 0.0, 1.0)
    return np.linalg.norm(ap - t[..., None] * ab, axis=-1).min(axis=1)


def fit_tee(
    bgr: np.ndarray, table_z: float, cam: Camera
) -> tuple[PlanarPose | None, float]:
    """
    The pose of the red T in the undistorted image and the visible share of its area; the pose is None
    below `MIN_VISIBLE`.
    """
    view = top_view(red_mask(bgr), table_z, cam)
    if cv2.countNonZero(view) < 0.2 * 0.0175 / RESOLUTION**2:  # the T: 175 cm^2
        return None, 0.0
    start = _coarse_pose(view)

    # refined with the outline of the red area: the parts cut by what hides the marker are outliers
    contours, _ = cv2.findContours(
        (view > 127).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
    )
    columns_rows = np.vstack(contours).reshape(-1, 2)
    points = VIEW_MIN + (columns_rows[:, ::-1] + 0.5) * RESOLUTION
    for reach in (0.02, 0.006):
        near = points[_outline_distances(points, tee_outline(start)) < reach]
        if len(near) < 50:
            return None, 0.0
        fit = least_squares(
            lambda p, near=near: (
                1e3 * _outline_distances(near, tee_outline(PlanarPose(*p)))
            ),
            start,
            x_scale=(0.01, 0.01, 0.1),
            diff_step=1e-4,
            loss="soft_l1",
        )
        start = PlanarPose(*map(float, fit.x))

    template = np.zeros_like(view)
    cv2.fillPoly(template, [np.round(_to_view(tee_outline(start))).astype(np.int32)], 1)
    visible = float((view[template > 0] > 127).mean())
    pose = PlanarPose(start.x, start.y, angle_difference(start.yaw, 0.0))
    return (pose if visible >= MIN_VISIBLE else None), visible
