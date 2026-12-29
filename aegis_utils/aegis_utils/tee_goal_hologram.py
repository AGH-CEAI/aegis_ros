"""
Shows the operator where to put the red goal marker of the `PushTEnv` (T-Pusher), and how far off it is.

Draws the outline of the goal T, at (`goal_x`, `goal_y`, `goal_yaw_deg`) of the robot base frame, on the scene
camera image, measures the red marker lying on the table in the same image and prints the correction. With
`show_start` it also draws where to put the T itself before an episode. RViz gets the drawn image of the table and
the goal as a marker. The robot is not moved.
"""

import math
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray

from aegis_utils.target_box_geometry import Camera, PlanarPose, cropped_intrinsics
from aegis_utils.tee_goal_geometry import (
    angle_difference,
    fit_tee,
    table_window,
    tee_outline,
    tee_pixels,
)

GREEN, YELLOW, RED, WHITE = (0, 220, 0), (0, 220, 255), (0, 0, 255), (255, 255, 255)
CYAN = (255, 255, 0)
GOAL_PARAMETERS = ("goal_x", "goal_y", "goal_yaw_deg")
START_PARAMETERS = ("start_x", "start_y", "start_yaw_deg")


class TeeGoalHologram(Node):
    def __init__(self):
        super().__init__("tee_goal_hologram")
        p = self.declare_parameter
        # aegis_gym PushTEnv: `goal_offset`, `goal_z_rot_deg`
        goal = [float(p(n, v).value) for n, v in zip(GOAL_PARAMETERS, (0.47, 0.0, 0.0))]
        image_topic = p("image_topic", "/cam_scene/rgb/image_raw").value
        self._base_frame = p("base_frame", "base_link").value
        config = Path(get_package_share_directory("aegis_utils")) / "config"
        # not the CameraInfo topic: for the cropped image (`i_width`, `i_height`) the driver scales the
        # intrinsics as if the image were resized (focal length 569 px instead of 1035 px)
        with open(
            p("intrinsics_file", str(config / "scene_intrinsics.yaml")).value
        ) as f:
            intrinsics = yaml.safe_load(f)
        with open(
            p("extrinsics_file", str(config / "scene_extrinsics.yaml")).value
        ) as f:
            self._T_base_cam = np.array(yaml.safe_load(f)["T_base2cam"], dtype=float)
        self._full_size = (intrinsics["image_width"], intrinsics["image_height"])
        self._full_K = np.reshape(intrinsics["camera_matrix"]["data"], (3, 3))
        self._distortion = np.array(intrinsics["distortion_coefficients"]["data"])
        # the sim table top is at z = 0.818 - 0.821 m in base_link (aegis_gym env.yaml)
        self._table_z = p("table_top_z", -0.003).value
        self._tol_pos = p("tolerance_mm", 3.0).value * 1e-3
        self._tol_yaw = math.radians(p("tolerance_deg", 1.0).value)
        self._view_height = p("view_height", 900).value  # [px] of the enlarged view
        self._show_start = p("show_start", False).value
        start = [
            float(p(n, v).value)
            for n, v in zip(START_PARAMETERS, (0.543, -0.116, 184.0))
        ]
        self._start = PlanarPose(start[0], start[1], math.radians(start[2]))
        self._tee_height = p("tee_height", 0.04).value

        self._bridge = CvBridge()
        self._maps: tuple[np.ndarray, np.ndarray] | None = None
        self._history: deque[PlanarPose] = deque(maxlen=10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._marker_pub = self.create_publisher(MarkerArray, "~/markers", latched)
        self._image_pub = self.create_publisher(Image, "~/image", 1)
        self._measured_pub = self.create_publisher(PoseStamped, "~/measured_pose", 10)
        self.create_subscription(
            Image, image_topic, self._on_image, qos_profile_sensor_data
        )
        self.add_on_set_parameters_callback(self._on_parameters)
        self._set_goal(goal)

    def _set_goal(self, goal: list[float]) -> None:
        self._goal = PlanarPose(goal[0], goal[1], math.radians(goal[2]))
        self._history.clear()
        self.get_logger().info(
            f"Goal: x {goal[0]:.3f} m, y {goal[1]:.3f} m, yaw {goal[2]:.1f} deg"
        )
        self._marker_pub.publish(self._markers())

    def _on_parameters(self, params) -> SetParametersResult:
        new = {param.name: param.value for param in params}
        self._show_start = new.get("show_start", self._show_start)
        self._start = self._changed_pose(self._start, START_PARAMETERS, new)
        goal = self._changed_pose(self._goal, GOAL_PARAMETERS, new)
        if goal != self._goal:
            self._set_goal([goal.x, goal.y, math.degrees(goal.yaw)])
        return SetParametersResult(successful=True)

    @staticmethod
    def _changed_pose(pose: PlanarPose, names, new: dict) -> PlanarPose:
        x, y, yaw_deg = names
        yaw = math.radians(new[yaw_deg]) if yaw_deg in new else pose.yaw
        return PlanarPose(new.get(x, pose.x), new.get(y, pose.y), yaw)

    def _undistort(self, img: np.ndarray) -> np.ndarray:
        size = (img.shape[1], img.shape[0])
        if self._maps is None or self._maps[0].shape != img.shape[:2]:
            K = cropped_intrinsics(self._full_K, self._full_size, size)
            self._maps = cv2.initUndistortRectifyMap(
                K, self._distortion, None, K, size, cv2.CV_32FC1
            )
            self._camera = Camera(K, self._T_base_cam)
            self._window = table_window(self._table_z, self._camera, size)
        return cv2.remap(img, *self._maps, cv2.INTER_LINEAR)

    def _markers(self) -> MarkerArray:
        line = Marker()
        line.header.frame_id = self._base_frame
        line.ns, line.type, line.action = "tee_goal", Marker.LINE_STRIP, Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.004
        line.color.r, line.color.a = 1.0, 1.0
        outline = tee_outline(self._goal)
        line.points = [
            Point(x=float(x), y=float(y), z=self._table_z + 0.002)
            for x, y in [*outline, outline[0]]
        ]
        return MarkerArray(markers=[line])

    def _measure(self, img: np.ndarray) -> tuple[PlanarPose | None, str]:
        pose, visible = fit_tee(img, self._table_z, self._camera)
        if pose is None:
            self._history.clear()
            if visible > 0.0:
                return None, f"marker hidden ({100 * visible:.0f} % visible)"
            return None, "no red marker on the table"
        self._history.append(pose)
        x, y = np.median([p[:2] for p in self._history], axis=0)
        # around the last yaw, so the median doesn't break at +-180 deg
        yaw = pose.yaw + np.median(
            [angle_difference(p.yaw, pose.yaw) for p in self._history]
        )
        return PlanarPose(float(x), float(y), angle_difference(float(yaw), 0.0)), ""

    def _on_image(self, msg: Image) -> None:
        img = self._undistort(self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8"))
        measured, problem = self._measure(img)
        if measured is None:
            # the T at its start may cover the marker
            color, lines = WHITE if self._show_start else RED, [problem]
        else:
            self._publish_measured(measured, msg)
            dx, dy = self._goal.x - measured.x, self._goal.y - measured.y
            dyaw = angle_difference(self._goal.yaw, measured.yaw)
            ok = math.hypot(dx, dy) <= self._tol_pos and abs(dyaw) <= self._tol_yaw
            color = GREEN if ok else YELLOW
            down = f"{1e3 * abs(dx):.0f} mm {'down' if dx > 0 else 'up'}"
            right = f"{1e3 * abs(dy):.0f} mm {'right' if dy > 0 else 'left'}"
            turn = "counterclockwise" if dyaw > 0 else "clockwise"
            lines = [
                "MARKER OK" if ok else "MOVE THE RED MARKER",
                f"{down}, {right}",
                f"turn {math.degrees(abs(dyaw)):.1f} deg {turn}",
            ]
        out = self._bridge.cv2_to_imgmsg(
            self._draw(img, measured, color, lines), encoding="bgr8"
        )
        out.header = msg.header
        self._image_pub.publish(out)

    def _publish_measured(self, pose: PlanarPose, msg: Image) -> None:
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self._base_frame
        out.pose.position.x, out.pose.position.y = pose.x, pose.y
        out.pose.position.z = self._table_z
        out.pose.orientation.z = math.sin(pose.yaw / 2)
        out.pose.orientation.w = math.cos(pose.yaw / 2)
        self._measured_pub.publish(out)

    def _draw(self, img, measured, color, lines) -> np.ndarray:
        """The table, enlarged, with the outlines. The view is fixed: it doesn't follow the marker."""
        (left, top), (right, bottom) = self._window
        scale = self._view_height / (bottom - top)
        view = cv2.resize(
            img[top:bottom, left:right],
            None,
            fx=scale,
            fy=scale,
            interpolation=cv2.INTER_CUBIC,
        )

        def outline(pose, z, c, width):
            px = tee_pixels(pose, z, self._camera)
            points = np.round((px - (left, top) + 0.5) * scale - 0.5).astype(np.int32)
            cv2.polylines(view, [points], True, c, width, cv2.LINE_AA)

        outline(self._goal, self._table_z, color, 2)
        if measured is not None:
            outline(measured, self._table_z, WHITE, 1)
        texts = [(line, color) for line in lines]
        if self._show_start:
            outline(self._start, self._table_z + self._tee_height, CYAN, 2)
            texts.append(("start: top edges of the T on the cyan outline", CYAN))
        for i, (text, text_color) in enumerate(texts):
            for c, width in (((0, 0, 0), 6), (text_color, 2)):
                cv2.putText(
                    view,
                    text,
                    (12, 34 + 34 * i),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.95,
                    c,
                    width,
                    cv2.LINE_AA,
                )
        return view


def main():
    rclpy.init()
    node = TeeGoalHologram()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
