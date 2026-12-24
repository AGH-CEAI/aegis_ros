"""
Shows the operator where to put the `ReacherEnv` target box, and how far off the real one is.

Draws the outline of the requested box pose on the scene camera image, measures the red box
in the same image and prints the correction. RViz gets the drawn image and the box as a marker.

The requested pose comes from aegis_gym over UDP (`eval.py --target-seeds`, which waits for the operator
between the trials) or, without aegis_gym, from the `seed` parameter (the pose of `reset_seeded([seed])`).
"""

import json
import math
import socket
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from aegis_utils.target_box_geometry import (
    BOX_SIZE,
    Camera,
    PlanarPose,
    box_corners,
    cropped_intrinsics,
    fit_box,
    project,
    red_blob,
    seeded_target,
    silhouette,
    yaw_difference,
)

MIN_VISIBLE = 0.8  # of the expected outline area, below: the box is partly hidden
GREEN, YELLOW, RED, WHITE = (0, 220, 0), (0, 220, 255), (0, 0, 255), (255, 255, 255)


class TargetBoxHologram(Node):
    def __init__(self):
        super().__init__("target_box_hologram")
        p = self.declare_parameter
        self._seed = p("seed", 0).value
        image_topic = p("image_topic", "/cam_scene/rgb/image_raw").value
        self._base_frame = p("base_frame", "base_link").value
        self._cam_frame = p(
            "camera_frame", "cam_scene_rgb_camera_optical_frame_cal"
        ).value
        share = Path(get_package_share_directory("aegis_utils"))
        self._extrinsics_file = p(
            "extrinsics_file", str(share / "config" / "scene_extrinsics.yaml")
        ).value
        # not the CameraInfo topic: for the cropped image (`i_width`, `i_height`) the driver scales the
        # intrinsics as if the image were resized (focal length 569 px instead of 1035 px)
        intrinsics_file = p(
            "intrinsics_file", str(share / "config" / "scene_intrinsics.yaml")
        ).value
        with open(intrinsics_file) as f:
            intrinsics = yaml.safe_load(f)
        self._full_size = (intrinsics["image_width"], intrinsics["image_height"])
        self._full_K = np.reshape(intrinsics["camera_matrix"]["data"], (3, 3))
        self._distortion = np.array(intrinsics["distortion_coefficients"]["data"])
        # the sim table top is at z = 0.818 - 0.821 m in base_link (aegis_gym env.yaml)
        self._table_z = p("table_top_z", -0.003).value
        self._size = tuple(p("box_size", list(BOX_SIZE)).value)
        self._tol_pos = p("tolerance_mm", 3.0).value * 1e-3
        self._tol_yaw = math.radians(p("tolerance_deg", 2.0).value)

        self._bridge = CvBridge()
        self._maps: tuple[np.ndarray, np.ndarray] | None = None
        self._T_base_cam: np.ndarray | None = None
        self._history: deque[PlanarPose] = deque(maxlen=10)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx.bind(("0.0.0.0", p("listen_port", 5603).value))
        self._rx.setblocking(False)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._marker_pub = self.create_publisher(MarkerArray, "~/markers", latched)
        self._image_pub = self.create_publisher(Image, "~/image", 1)
        self._measured_pub = self.create_publisher(PoseStamped, "~/measured_pose", 10)
        self.create_subscription(
            Image, image_topic, self._on_image, qos_profile_sensor_data
        )
        self.create_service(Trigger, "~/next", lambda q, r: self._step_seed(1, r))
        self.create_service(Trigger, "~/previous", lambda q, r: self._step_seed(-1, r))
        self.add_on_set_parameters_callback(self._on_parameters)
        self.create_timer(0.1, self._poll_udp)
        self._set_target(seeded_target(self._seed), f"seed {self._seed}")

    def _set_target(self, pose: PlanarPose, label: str) -> None:
        self._target, self._label = pose, label
        self._history.clear()
        self.get_logger().info(
            f"Target ({label}): x {pose.x:.3f} m, y {pose.y:.3f} m, "
            f"yaw {math.degrees(pose.yaw):.1f} deg"
        )
        self._marker_pub.publish(self._markers())

    def _on_parameters(self, params) -> SetParametersResult:
        for param in params:
            if param.name == "seed":
                if not 0 <= param.value < 2**32:
                    return SetParametersResult(
                        successful=False, reason="seed must be in [0, 2^32)"
                    )
                self._seed = param.value
                self._set_target(seeded_target(self._seed), f"seed {self._seed}")
        return SetParametersResult(successful=True)

    def _step_seed(self, step: int, response: Trigger.Response) -> Trigger.Response:
        seed = max(0, self._seed + step)
        self.set_parameters(
            [rclpy.Parameter("seed", rclpy.Parameter.Type.INTEGER, seed)]
        )
        response.success, response.message = True, f"seed {seed}"
        return response

    def _poll_udp(self) -> None:
        while True:
            try:
                data, _ = self._rx.recvfrom(4096)
            except BlockingIOError:
                return
            try:
                msg = json.loads(data)
                pose = PlanarPose(float(msg["x"]), float(msg["y"]), float(msg["yaw"]))
                label = str(msg["label"])
            except (ValueError, KeyError, TypeError) as e:
                self.get_logger().warning(f"Ignored a malformed target packet: {e!r}")
                continue
            self._set_target(pose, label)

    def _undistort(self, img: np.ndarray) -> np.ndarray:
        size = (img.shape[1], img.shape[0])
        if self._maps is None or self._maps[0].shape != img.shape[:2]:
            self._K = cropped_intrinsics(self._full_K, self._full_size, size)
            self._maps = cv2.initUndistortRectifyMap(
                self._K, self._distortion, None, self._K, size, cv2.CV_32FC1
            )
        return cv2.remap(img, *self._maps, cv2.INTER_LINEAR)

    def _camera(self) -> Camera:
        if self._T_base_cam is None:
            T = np.eye(4)
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base_frame, self._cam_frame, rclpy.time.Time()
                ).transform
                q, t = tf.rotation, tf.translation
                T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                T[:3, 3] = [t.x, t.y, t.z]
                source = f"TF {self._base_frame} <- {self._cam_frame}"
            except TransformException:
                with open(self._extrinsics_file) as f:
                    T = np.array(yaml.safe_load(f)["T_base2cam"], dtype=float)
                source = f"{self._extrinsics_file} (no calibrated TF)"
            self._T_base_cam = T
            self.get_logger().info(f"Camera pose from {source}:\n{np.round(T, 4)}")
        return Camera(self._K, self._T_base_cam)

    def _markers(self) -> MarkerArray:
        pose = self._target
        box = Marker()
        box.header.frame_id = self._base_frame
        box.ns, box.type, box.action = "target_box", Marker.CUBE, Marker.ADD
        box.pose.position.x, box.pose.position.y = pose.x, pose.y
        box.pose.position.z = self._table_z + self._size[2] / 2
        box.pose.orientation.z = math.sin(pose.yaw / 2)
        box.pose.orientation.w = math.cos(pose.yaw / 2)
        box.scale.x, box.scale.y, box.scale.z = self._size
        box.color.r, box.color.a = 0.8, 0.5

        text = Marker()
        text.header.frame_id = self._base_frame
        text.ns, text.type, text.action = (
            "target_label",
            Marker.TEXT_VIEW_FACING,
            Marker.ADD,
        )
        text.pose.position.x, text.pose.position.y = pose.x, pose.y
        text.pose.position.z = self._table_z + self._size[2] + 0.05
        text.pose.orientation.w = 1.0
        text.scale.z = 0.03
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        # RViz draws the spaces of a text marker far too wide
        text.text = self._label.replace(", ", "\n").replace(" ", ":")
        return MarkerArray(markers=[box, text])

    def _measure(self, img: np.ndarray, cam: Camera) -> tuple[PlanarPose | None, str]:
        outline = red_blob(img)
        if outline is None:
            self._history.clear()
            return None, "no red box in the image"
        pose, visible = fit_box(outline, self._size, self._table_z, cam)
        if visible < MIN_VISIBLE:
            self._history.clear()
            return None, f"box partly hidden ({100 * visible:.0f} % visible)"
        self._history.append(pose)
        x, y = np.median([p[:2] for p in self._history], axis=0)
        # around the last yaw, so the median doesn't break at +-90 deg
        yaw = pose.yaw + np.median(
            [yaw_difference(p.yaw, pose.yaw) for p in self._history]
        )
        return PlanarPose(float(x), float(y), yaw_difference(float(yaw), 0.0)), ""

    def _on_image(self, msg: Image) -> None:
        img = self._undistort(self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8"))
        cam = self._camera()
        measured, problem = self._measure(img, cam)
        if measured is None:
            color, lines = RED, [problem]
        else:
            self._publish_measured(measured, msg)
            dx, dy = self._target.x - measured.x, self._target.y - measured.y
            dyaw = yaw_difference(self._target.yaw, measured.yaw)
            ok = math.hypot(dx, dy) <= self._tol_pos and abs(dyaw) <= self._tol_yaw
            color = GREEN if ok else YELLOW
            turn = "counterclockwise" if dyaw > 0 else "clockwise"
            down = f"{1e3 * abs(dx):.0f} mm {'down' if dx > 0 else 'up'}"
            right = f"{1e3 * abs(dy):.0f} mm {'right' if dy > 0 else 'left'}"
            lines = [
                "OK" if ok else "MOVE THE BOX",
                f"{down}, {right}",
                f"turn {math.degrees(abs(dyaw)):.1f} deg {turn}",
            ]
        self._draw(img, cam, measured, color, lines)
        out = self._bridge.cv2_to_imgmsg(img, encoding="bgr8")
        out.header = msg.header
        self._image_pub.publish(out)

    def _publish_measured(self, pose: PlanarPose, msg: Image) -> None:
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._base_frame
        out.pose.position.x, out.pose.position.y = pose.x, pose.y
        out.pose.position.z = self._table_z + self._size[2] / 2
        out.pose.orientation.z = math.sin(pose.yaw / 2)
        out.pose.orientation.w = math.cos(pose.yaw / 2)
        self._measured_pub.publish(out)

    def _draw(self, img, cam, measured, color, lines) -> None:
        def polygon(points, c, width):
            cv2.polylines(
                img, [np.round(points).astype(np.int32)], True, c, width, cv2.LINE_AA
            )

        corners = project(box_corners(self._target, self._size, self._table_z), cam)
        polygon(silhouette(self._target, self._size, self._table_z, cam), color, 2)
        polygon(corners[4:], color, 1)
        if measured is not None:
            polygon(silhouette(measured, self._size, self._table_z, cam), WHITE, 1)
            now = project(box_corners(measured, self._size, self._table_z), cam)[4:]
            a, b = now.mean(axis=0), corners[4:].mean(axis=0)
            if np.linalg.norm(b - a) > 4.0:
                cv2.arrowedLine(
                    img, tuple(map(int, a)), tuple(map(int, b)), color, 2, cv2.LINE_AA
                )
        for i, line in enumerate([self._label, *lines]):
            at = (12, img.shape[0] - 24 * (len(lines) + 1 - i) + 8)
            for c, width in (((0, 0, 0), 4), (WHITE if i == 0 else color, 1)):
                cv2.putText(
                    img, line, at, cv2.FONT_HERSHEY_SIMPLEX, 0.65, c, width, cv2.LINE_AA
                )


def main():
    rclpy.init()
    node = TargetBoxHologram()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
