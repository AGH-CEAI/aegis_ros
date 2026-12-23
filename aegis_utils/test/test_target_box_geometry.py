import math

import cv2
import numpy as np
import pytest
from aegis_utils.target_box_geometry import (
    BOX_SIZE,
    MAX_YAW,
    Camera,
    PlanarPose,
    cropped_intrinsics,
    fit_box,
    red_blob,
    seeded_target,
    silhouette,
    yaw_difference,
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


def _render(pose: PlanarPose) -> np.ndarray:
    img = np.full((704, 704, 3), 190, np.uint8)
    outline = silhouette(pose, BOX_SIZE, TABLE_Z, CAM)
    cv2.fillPoly(img, [np.round(outline * 16).astype(np.int32)], (20, 20, 200), 8, 4)
    return img


@pytest.mark.parametrize("seed", range(20))
def test_measures_the_rendered_box(seed):
    truth = seeded_target(seed)
    pose, area_ratio = fit_box(red_blob(_render(truth)), BOX_SIZE, TABLE_Z, CAM)
    assert math.hypot(pose.x - truth.x, pose.y - truth.y) < 0.001
    assert abs(yaw_difference(pose.yaw, truth.yaw)) < math.radians(1.0)
    assert 0.9 < area_ratio < 1.1


def test_partly_hidden_box_has_a_small_area_ratio():
    truth = PlanarPose(0.45, 0.0, 0.3)
    img = _render(truth)
    u, _v = silhouette(truth, BOX_SIZE, TABLE_Z, CAM).mean(axis=0).astype(int)
    img[:, u:] = 190
    _, area_ratio = fit_box(red_blob(img), BOX_SIZE, TABLE_Z, CAM)
    assert area_ratio < 0.75


def test_no_red_object():
    assert red_blob(np.full((704, 704, 3), 190, np.uint8)) is None


def test_seeded_targets_stay_in_the_spawn_area():
    for seed in range(200):
        p = seeded_target(seed)
        assert 0.36 <= p.x <= 0.58 and -0.2 <= p.y <= 0.2 and abs(p.yaw) <= MAX_YAW


def test_yaw_difference_ignores_half_turns():
    assert yaw_difference(math.radians(179), 0.0) == pytest.approx(math.radians(-1))


def test_cropping_moves_only_the_principal_point():
    K = cropped_intrinsics(
        [[1035.0, 0, 623.9], [0, 1034.0, 377.0], [0, 0, 1]], (1280, 720), (704, 704)
    )
    assert K[0].tolist() == pytest.approx([1035.0, 0.0, 335.9])
    assert K[1].tolist() == pytest.approx([0.0, 1034.0, 369.0])
