import argparse
import time
from datetime import UTC, datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from aegis_director.robot_director import RobotDirector
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

if __package__:
    from . import calib_position_collect as arm
else:
    import calib_position_collect as arm

TARGET_TOLERANCE_RAD = 0.005
HOME = {
    "shoulder_pan_joint": 0.0,
    "shoulder_lift_joint": -2.09,
    "elbow_joint": 2.09,
    "wrist_1_joint": -1.57,
    "wrist_2_joint": -1.57,
    "wrist_3_joint": 0.0,
}

CAMERA_CONFIG = {
    "scene_front": {
        "pos_config": "cam_scene_front.yaml",
        "topic": "/cam_scene_front/rgb/image_raw",
    },
    "scene": {"pos_config": "cam_scene.yaml", "topic": "/cam_scene/rgb/image_raw"},
    "tool_front_right": {
        "pos_config": "cam_tool_front.yaml",
        "topic": "/cam_tool_front/right/image_raw",
    },
    "tool_front_left": {
        "pos_config": "cam_tool_front.yaml",
        "topic": "/cam_tool_front/left/image_raw",
    },
    "tool_right": {
        "pos_config": "cam_tool_right.yaml",
        "topic": "/cam_tool_right/image_color",
    },
    "tool_left": {
        "pos_config": "cam_tool_left.yaml",
        "topic": "/cam_tool_left/image_color",
    },
}


class CalibCollectNode(Node):
    def __init__(
        self, robot: RobotDirector | None, image_topic: str, data_path: Path
    ) -> None:
        super().__init__("calib_collect_node")
        self.robot = robot
        self.bridge = CvBridge()
        self.image = None
        self.timestamp = None
        self.data_path = data_path
        self.sub = self.create_subscription(
            Image, image_topic, self.image_callback, qos_profile_sensor_data
        )
        self.log(f"Subscribed to image topic: {image_topic}")

    def move_to_home(self) -> None:
        if self.robot is None:
            raise RuntimeError("Robot is not initialized.")
        self.robot.joint_move(joint_positions=HOME, max_vel=0.1, max_accel=0.5)

    def image_callback(self, msg: Image) -> None:
        self.timestamp = self.get_timestamp(msg.header.stamp)
        self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def get_timestamp(self, stamp: Time) -> float:
        return stamp.sec + stamp.nanosec * 1e-9

    def get_image(self, time_start: float, timeout: float = 3.0) -> np.ndarray | None:
        # Only spin this node on demand. RobotDirector has its own executor.
        deadline = time.monotonic() + timeout
        self.image = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.image is None or self.timestamp is None:
                continue
            now = self.get_clock().now().nanoseconds / 1e9
            if time_start < self.timestamp <= now and self.image.size:
                return self.image
        return None

    def fresh_image(self) -> np.ndarray:
        image = self.get_image(self.get_clock().now().nanoseconds / 1e9)
        if image is None:
            raise TimeoutError("No fresh image. Check the camera topic, QoS and clock.")
        return image

    def save_image(self, image: np.ndarray | None, path: Path) -> None:
        if image is None or not cv2.imwrite(str(path), image):
            raise OSError(f"Could not write image: {path}")

    def save_tcp(self, tcp_pose: dict[str, np.ndarray], path: Path) -> None:
        pose = {}
        for key, size in (("position", 3), ("orientation", 4)):
            values = np.asarray(tcp_pose[key], dtype=float)
            if values.shape != (size,) or not np.isfinite(values).all():
                raise ValueError(f"Invalid TCP {key}: {values}")
            pose[key] = values.tolist()
        with path.open("w") as stream:
            yaml.safe_dump({"tcp_pose": pose}, stream)

    def save_pair(
        self, image: np.ndarray, pose: dict[str, np.ndarray], png: Path, tcp: Path
    ) -> None:
        # The session directory is exclusive to this run.
        try:
            self.save_tcp(pose, tcp)
            self.save_image(image, png)
        except BaseException:
            png.unlink(missing_ok=True)
            tcp.unlink(missing_ok=True)
            raise

    def log(self, msg: str) -> None:
        self.get_logger().info(msg)


def main() -> None:
    args = parse_args()
    camera = CAMERA_CONFIG[args.camera]
    if args.positions_file:
        path = args.positions_file.expanduser()
    else:
        share = Path(get_package_share_directory("aegis_utils"))
        path = share / "config" / camera["pos_config"]
    positions = load_positions(path)
    print(f"Camera: {args.camera} | Positions: {len(positions)} | File: {path}")

    base = Path(args.path or "~/ceai_ws/calib_data").expanduser()
    timestamp = datetime.now(UTC).strftime("%y-%m-%d_%H-%M-%S")
    data_path = base / f"{args.camera}_{timestamp}"

    rclpy.init()
    node = CalibCollectNode(None, camera["topic"], data_path)
    try:
        image = node.fresh_image()
        node.log(f"Camera ready: {image.shape[1]}x{image.shape[0]}")
        if args.dry_run:
            node.log("Dry run passed. No robot initialized or files written.")
            return

        data_path.mkdir(parents=True, exist_ok=False)
        node.robot = RobotDirector(synchronous=True)
        collect_data(node, node.robot, args.camera, data_path, positions)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-c",
        "--camera",
        type=str,
        required=True,
        choices=CAMERA_CONFIG.keys(),
        help="Camera to collect data from",
    )
    parser.add_argument(
        "-p",
        "--path",
        type=str,
        default=None,
        help="Optional path to calibration data folder",
    )
    parser.add_argument(
        "--positions-file", type=Path, help="Override the installed positions YAML."
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Check positions and camera without motion.",
    )
    return parser.parse_args()


def load_positions(config_file_path: Path) -> list[arm.Position]:
    if not config_file_path.is_file():
        raise FileNotFoundError(f"Missing positions file: {config_file_path}")
    positions = arm.load_positions(config_file_path)
    if not positions:
        raise ValueError(f"Empty positions file: {config_file_path}")
    return positions


def verify_target(monitor: arm.CalibPositionsCollector, target: arm.Position) -> None:
    actual = monitor.get_current_positions(require_still=True)
    for name, expected in target.items():
        error = abs(actual[name] - expected)
        if error > TARGET_TOLERANCE_RAD:
            raise RuntimeError(f"Target missed: {name} error {error:.6f} rad.")


def collect_data(
    node: CalibCollectNode,
    robot: RobotDirector,
    camera_name: str,
    data_path: Path,
    positions: list[dict[str, float]],
) -> None:
    monitor = arm.CalibPositionsCollector()
    saved = 0
    total = len(positions)
    completed = False
    try:
        # Check that feedback is available before issuing the first command.
        monitor.get_current_positions(require_still=True)
        node.log("Moving to HOME")
        node.move_to_home()
        verify_target(monitor, HOME)

        for i, target in enumerate(positions):
            progress = f"[{i + 1}/{total}]"
            node.log(f"{progress} Moving to view position")
            robot.joint_move(joint_positions=target, max_vel=0.1, max_accel=0.5)
            verify_target(monitor, target)
            image = node.fresh_image()
            pose = robot.get_tcp_pose()
            verify_target(monitor, target)
            node.save_pair(
                image,
                pose,
                data_path / f"{camera_name}_image_{i:02}.png",
                data_path / f"{camera_name}_tcp_{i:02}.yaml",
            )
            saved += 1
            node.log(f"{progress} Saved image and TCP pose")

        node.log("Returning to HOME")
        node.move_to_home()
        verify_target(monitor, HOME)
        completed = True
    finally:
        monitor.destroy_node()
        status = "Completed" if completed else "Interrupted"
        print(f"{status}. Saved {saved}/{total} pairs. Missing: {total - saved}.")
        print(f"Output: {data_path}")


if __name__ == "__main__":
    main()
