import math

import cv2
import numpy as np
import pytest
from aegis_utils.target_box_geometry import Camera, PlanarPose
from aegis_utils.tee_goal_geometry import (
    TEE_OUTLINE,
    angle_difference,
    fit_tee,
    table_window,
    tee_pixels,
)

TABLE_Z = -0.003
CAM = Camera(
    K=np.array([[1035.4, 0.0, 335.9], [0.0, 1034.0, 369.0], [0.0, 0.0, 1.0]]),
    T_base_cam=np.array(
        [
            [0.0, 1.0, 0.0, 0.3294],
            [1.0, 0.0, 0.0, -0.0206],
            [0.0, 0.0, -1.0, 1.1598],
            [0.0, 0.0, 0.0, 1.0],
        ]
    ),
)
GOAL = PlanarPose(0.47, 0.0, 0.0)


def _render(pose: PlanarPose) -> np.ndarray:
    img = np.full((704, 704, 3), 190, np.uint8)
    corners = np.round(tee_pixels(pose, TABLE_Z, CAM) * 16).astype(np.int32)
    cv2.fillPoly(img, [corners], (20, 20, 200), 8, 4)
    return img


def _assert_close(pose: PlanarPose, truth: PlanarPose) -> None:
    assert math.hypot(pose.x - truth.x, pose.y - truth.y) < 0.0015
    assert abs(angle_difference(pose.yaw, truth.yaw)) < math.radians(0.5)


@pytest.mark.parametrize("yaw_deg", range(-180, 180, 30))
@pytest.mark.parametrize("x, y", [(0.47, 0.0), (0.42, -0.1), (0.52, 0.1)])
def test_measures_the_rendered_marker(x, y, yaw_deg):
    truth = PlanarPose(x, y, math.radians(yaw_deg + 3))
    pose, visible = fit_tee(_render(truth), TABLE_Z, CAM)
    _assert_close(pose, truth)
    assert visible > 0.95


def test_partly_hidden_marker_is_still_measured():
    img = _render(GOAL)
    u, v = tee_pixels(GOAL, TABLE_Z, CAM)[0].astype(int)  # an end of the bar
    cv2.rectangle(img, (u - 60, v - 50), (u + 30, v + 40), (60, 120, 40), -1)
    pose, visible = fit_tee(img, TABLE_Z, CAM)
    _assert_close(pose, GOAL)
    assert 0.6 < visible < 0.95


def test_mostly_hidden_marker_has_no_pose():
    img = _render(GOAL)
    u, _v = tee_pixels(GOAL, TABLE_Z, CAM)[3].astype(int)  # the stem stays visible
    img[:, u - 40 :] = 190
    pose, visible = fit_tee(img, TABLE_Z, CAM)
    assert pose is None and visible < 0.6


def test_no_marker():
    pose, visible = fit_tee(np.full((704, 704, 3), 190, np.uint8), TABLE_Z, CAM)
    assert pose is None and visible == 0.0


def test_the_outline_is_the_tee_of_the_env():
    assert cv2.contourArea(TEE_OUTLINE.astype(np.float32)) == pytest.approx(0.0175)
    assert np.ptp(TEE_OUTLINE, axis=0).tolist() == pytest.approx([0.2, 0.2])


def test_table_window_is_inside_the_image_and_contains_the_goal():
    (left, top), (right, bottom) = table_window(TABLE_Z, CAM, (704, 704))
    assert 0 <= left < right <= 704 and 0 <= top < bottom <= 704
    px = tee_pixels(GOAL, TABLE_Z, CAM)
    assert (px > (left, top)).all() and (px < (right, bottom)).all()
