from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
from typing import NamedTuple

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation

CAMERA_CONFIG = {
    "scene": {},
    "scene_front": {},
    "tool_front_right": {},
    "tool_front_left": {},
    "tool_right": {},
    "tool_left": {},
}


class ViewTransforms(NamedTuple):
    R_base2tcp: np.ndarray
    t_base2tcp: np.ndarray
    R_tcp2base: np.ndarray
    t_tcp2base: np.ndarray
    R_cam2target: np.ndarray
    t_cam2target: np.ndarray


def main() -> None:
    args = parse_args()
    cam_name = args.camera
    path_name = args.path

    base_path = (
        Path(path_name).expanduser()
        if args.path
        else Path("~/ceai_ws/calib_data").expanduser()
    )
    data_path = get_latest_folder(base_path, cam_name)
    if not data_path:
        print(f"No calibration data folder found in {base_path} directory")
        return

    package_share_path = Path(get_package_share_directory("aegis_utils"))
    board_path = package_share_path / "config" / "charuco_board.yaml"

    with open(board_path, "r") as f:
        board_cfg = yaml.safe_load(f)

    if cam_name.startswith("tool_front"):
        board_params = board_cfg["big"]
    else:
        board_params = board_cfg["small"]

    squares_x = board_params["squares_x"]
    squares_y = board_params["squares_y"]
    square_size = board_params["square_size"]
    marker_size = board_params["marker_size"]
    aruco_dict = cv2.aruco.getPredefinedDictionary(
        getattr(cv2.aruco, board_params["aruco_dict"])
    )

    calibrate_extrinsics(
        cam_name, data_path, squares_x, squares_y, square_size, marker_size, aruco_dict
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-c",
        "--camera",
        type=str,
        required=True,
        choices=CAMERA_CONFIG.keys(),
        help="Which camera: scene, scene_front, tool_front_right, tool_front_left, tool_right, tool_left",
    )
    parser.add_argument(
        "-p",
        "--path",
        type=str,
        default=None,
        help="Optional path to calibration data folder",
    )
    return parser.parse_args()


def get_latest_folder(base_path: Path, camera: str) -> Path | None:
    folders = []
    for path in base_path.glob(f"{camera}_??-??-??_??-??-??"):
        if not path.is_dir():
            continue
        try:
            datetime.strptime(path.name.removeprefix(f"{camera}_"), "%y-%m-%d_%H-%M-%S")
        except ValueError:
            continue  # Ignore directories without a valid session timestamp.
        folders.append(path)
    return max(folders, default=None)


def calibrate_extrinsics(
    cam_name: str,
    data_path: Path,
    squares_x: int,
    squares_y: int,
    square_size: float,
    marker_size: float,
    aruco_dict: cv2.aruco_Dictionary,
) -> None:
    board = cv2.aruco.CharucoBoard(
        (squares_x, squares_y),
        square_size,
        marker_size,
        aruco_dict,
    )
    board.setLegacyPattern(True)

    image_paths = sorted(data_path.glob(f"{cam_name}_image_*.png"))
    intrinsics_path = data_path / f"{cam_name}_intrinsics.yaml"
    extrinsics_path = data_path / f"{cam_name}_extrinsics.yaml"

    if not image_paths:
        print(f"No images found in {data_path}")
        return
    if not intrinsics_path.is_file():
        config_dir = Path.home() / "ceai_ws/src/aegis_ros/aegis_utils/config"
        fallback_path = config_dir / intrinsics_path.name
        if not fallback_path.is_file():
            print(
                f"Intrinsics file not found. Checked {intrinsics_path} and {fallback_path}"
            )
            return
        intrinsics_path = fallback_path

    print(f"Loading intrinsics from {intrinsics_path}")
    camera_matrix, dist_coeffs = load_intrinsics(intrinsics_path)

    base2tcp_list_R = []
    base2tcp_list_t = []
    tcp2base_list_R = []
    tcp2base_list_t = []
    cam2target_list_R = []
    cam2target_list_t = []

    valid_views = 0

    for image_path in image_paths:
        index = image_path.stem.removeprefix(f"{cam_name}_image_")
        if not index.isdecimal():
            print(f"Invalid image index: {image_path.name}. Skipping.")
            continue
        tcp_path = data_path / f"{cam_name}_tcp_{index}.yaml"
        if not tcp_path.is_file():
            print(f"Missing {tcp_path.name}. Skipping {image_path.name}.")
            continue
        transforms = process_view(
            image_path, tcp_path, board, aruco_dict, camera_matrix, dist_coeffs
        )
        if transforms is None:
            continue

        base2tcp_list_R.append(transforms.R_base2tcp)
        base2tcp_list_t.append(transforms.t_base2tcp)
        tcp2base_list_R.append(transforms.R_tcp2base)
        tcp2base_list_t.append(transforms.t_tcp2base)
        cam2target_list_R.append(transforms.R_cam2target)
        cam2target_list_t.append(transforms.t_cam2target)

        valid_views += 1

    print(f"Processed {valid_views} valid views for extrinsic calibration")

    if valid_views < 3:
        print("Not enough valid views for calibration")
        return

    if cam_name in ("scene", "scene_front"):
        calib_data = calibrate_eye_to_hand(
            tcp2base_list_R, tcp2base_list_t, cam2target_list_R, cam2target_list_t
        )
    else:
        calib_data = calibrate_eye_in_hand(
            base2tcp_list_R, base2tcp_list_t, cam2target_list_R, cam2target_list_t
        )

    with open(extrinsics_path, "w") as f:
        yaml.safe_dump(
            calib_data,
            f,
            sort_keys=False,
            default_flow_style=None,
        )

    print(f"Extrinsics saved to {extrinsics_path}")


def load_intrinsics(intrinsics_path: Path) -> tuple[np.ndarray, np.ndarray]:
    with open(intrinsics_path, "r") as f:
        data = yaml.safe_load(f)
    camera_matrix = np.array(data["camera_matrix"]["data"]).reshape(
        (data["camera_matrix"]["rows"], data["camera_matrix"]["cols"])
    )
    dist_coeffs = np.array(data["distortion_coefficients"]["data"]).reshape(
        (
            data["distortion_coefficients"]["rows"],
            data["distortion_coefficients"]["cols"],
        )
    )
    return camera_matrix, dist_coeffs


def process_view(
    image_path: Path,
    tcp_path: Path,
    board: cv2.aruco_CharucoBoard,
    aruco_dict: cv2.aruco_Dictionary,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> ViewTransforms | None:
    img = cv2.imread(str(image_path))
    if img is None:
        print(f"Cannot read {image_path}. Skipping.")
        return None
    img_gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(img_gray, aruco_dict)

    if ids is None or len(ids) == 0:
        print(f"No ArUco markers detected in {image_path}\nSkipping")
        return None

    retval, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
        corners, ids, img_gray, board
    )

    if retval < 4 or charuco_ids is None or charuco_corners is None:
        print(f"Not enough Charuco corners detected in view {image_path}\nSkipping")
        return None

    object_points = board.getChessboardCorners()[charuco_ids.ravel()]
    if np.linalg.matrix_rank(object_points - object_points[0]) < 2:
        print(f"Collinear ChArUco corners in {image_path}. Skipping.")
        return None

    valid, rvec, tvec = cv2.solvePnP(
        object_points, charuco_corners, camera_matrix, dist_coeffs
    )

    if not valid or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
        print(f"Could not estimate pose for {image_path}\nSkipping")
        return None

    R_cam2target, _ = cv2.Rodrigues(rvec)
    if np.any(object_points @ R_cam2target[2] + tvec.ravel()[2] <= 0):
        print(f"Board behind the camera in {image_path}. Skipping.")
        return None

    tcp_pos, tcp_ori = load_tcp(tcp_path)

    R_base2tcp = Rotation.from_quat(tcp_ori).as_matrix()
    t_base2tcp = tcp_pos.reshape(3, 1)

    R_tcp2base = R_base2tcp.T
    t_tcp2base = -R_base2tcp.T @ t_base2tcp

    t_cam2target = tvec.reshape(3, 1)

    return ViewTransforms(
        R_base2tcp, t_base2tcp, R_tcp2base, t_tcp2base, R_cam2target, t_cam2target
    )


def load_tcp(tcp_path: Path) -> tuple[np.ndarray, np.ndarray]:
    with open(tcp_path, "r") as f:
        data = yaml.safe_load(f)
    pos = np.array(data["tcp_pose"]["position"], dtype=float)
    ori = np.array(data["tcp_pose"]["orientation"], dtype=float)
    if pos.shape != (3,) or not np.isfinite(pos).all():
        raise ValueError(f"Invalid TCP position in {tcp_path}")
    if ori.shape != (4,) or not np.isfinite(ori).all() or np.linalg.norm(ori) == 0:
        raise ValueError(f"Invalid TCP quaternion in {tcp_path}")
    return pos, ori


def check_motion_diversity(rotations: list[np.ndarray]) -> None:
    # A common rotation axis leaves one translation component unconstrained.
    differences = np.vstack([rotation - rotations[0] for rotation in rotations])
    if np.linalg.matrix_rank(differences, tol=1e-6) < 3:
        raise ValueError(
            "Insufficient rotation diversity. Use at least two distinct axes."
        )


def validate_eye_to_hand(
    T_base2cam: np.ndarray,
    tcp2base_list_R: list[np.ndarray],
    tcp2base_list_t: list[np.ndarray],
    cam2target_list_R: list[np.ndarray],
    cam2target_list_t: list[np.ndarray],
) -> None:
    if not np.isfinite(T_base2cam).all():
        raise ValueError("Non-finite camera transform.")
    rotation = T_base2cam[:3, :3]
    if not np.allclose(
        rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0
    ) or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6, rtol=0):
        raise ValueError("Invalid camera rotation.")

    # The board is rigidly attached to the TCP in every view.
    poses = np.stack(
        [
            make_homogeneous(R_tb, t_tb) @ T_base2cam @ make_homogeneous(R_ct, t_ct)
            for R_tb, t_tb, R_ct, t_ct in zip(
                tcp2base_list_R,
                tcp2base_list_t,
                cam2target_list_R,
                cam2target_list_t,
                strict=True,
            )
        ]
    )
    translations = poses[:, :3, 3]
    offsets = translations - translations.mean(axis=0)
    translation_rms = np.sqrt(np.mean(np.sum(offsets**2, axis=1)))
    rotations = Rotation.from_matrix(poses[:, :3, :3])
    angles = (rotations.mean().inv() * rotations).magnitude()
    rotation_rms = np.sqrt(np.mean(angles**2))
    if not np.isfinite([translation_rms, rotation_rms]).all():
        raise ValueError("Non-finite board pose residuals.")
    print(
        f"Board pose RMS relative to TCP: {translation_rms * 1000:.2f} mm, "
        f"{np.degrees(rotation_rms):.3f} deg"
    )


def calibrate_eye_to_hand(
    tcp2base_list_R: list[np.ndarray],
    tcp2base_list_t: list[np.ndarray],
    cam2target_list_R: list[np.ndarray],
    cam2target_list_t: list[np.ndarray],
) -> dict[str, list[list[float]]]:
    check_motion_diversity(tcp2base_list_R)
    check_motion_diversity(cam2target_list_R)
    R_base2cam, t_base2cam = cv2.calibrateHandEye(
        tcp2base_list_R,
        tcp2base_list_t,
        cam2target_list_R,
        cam2target_list_t,
        method=cv2.CALIB_HAND_EYE_TSAI,
    )

    T_base2cam = make_homogeneous(R_base2cam, t_base2cam)
    validate_eye_to_hand(
        T_base2cam,
        tcp2base_list_R,
        tcp2base_list_t,
        cam2target_list_R,
        cam2target_list_t,
    )
    T_cam2base = np.linalg.inv(T_base2cam)

    print("Camera pose in base frame:\n", T_base2cam)
    print("Base pose in camera frame:\n", T_cam2base)

    calib_data = {
        "T_base2cam": T_base2cam.tolist(),
        "T_cam2base": T_cam2base.tolist(),
    }

    return calib_data


def calibrate_eye_in_hand(
    base2tcp_list_R: list[np.ndarray],
    base2tcp_list_t: list[np.ndarray],
    cam2target_list_R: list[np.ndarray],
    cam2target_list_t: list[np.ndarray],
) -> dict[str, list[list[float]]]:
    R_tcp2cam, t_tcp2cam = cv2.calibrateHandEye(
        base2tcp_list_R,
        base2tcp_list_t,
        cam2target_list_R,
        cam2target_list_t,
        method=cv2.CALIB_HAND_EYE_TSAI,
    )

    T_tcp2cam = make_homogeneous(R_tcp2cam, t_tcp2cam)
    T_cam2tcp = np.linalg.inv(T_tcp2cam)

    print("Transformation matrix (TCP to camera):\n", T_tcp2cam)
    print("Transformation matrix (camera to TCP):\n", T_cam2tcp)

    calib_data = {
        "T_tcp2cam": T_tcp2cam.tolist(),
        "T_cam2tcp": T_cam2tcp.tolist(),
    }

    return calib_data


def make_homogeneous(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t.ravel()
    return T


if __name__ == "__main__":
    main()
