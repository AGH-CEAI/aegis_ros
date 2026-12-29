#!/usr/bin/env python3
from collections import deque
from pathlib import Path

import rclpy
import yaml
from pylon_ros2_camera_interfaces.msg import CurrentParams
from pylon_ros2_camera_interfaces.srv import SetExposure, SetGain
from rclpy.node import Node


class PylonExposureFreezer(Node):
    """Fixes the exposure and the gain of the cameras with `brightness_continuous: false` at the
    values the auto functions settle on after the start.

    The driver overrides `brightness_continuous` with true unless both `exposure` and `gain` are
    given, so without this node the image brightness follows whatever enters the view.
    """

    STABLE_SAMPLES = 10
    STABLE_TOLERANCE = 0.02

    def __init__(self):
        super().__init__("pylon_exposure_freezer")
        self.declare_parameter("config_file", "config/cameras/pylon_cameras.yaml")
        self.declare_parameter("camera_names", "cam_tool_left,cam_tool_right")
        self.declare_parameter("timeout_s", 60.0)

        self.failed: list[str] = []
        with open(Path(self.get_parameter("config_file").value), "r") as f:
            config: dict[str, dict] = yaml.safe_load(f)
        for name in self.get_parameter("camera_names").value.split(","):
            name = name.strip()
            if name not in config:
                self.get_logger().warning(
                    f"Missing configuration for {name}! Skipping."
                )
                continue
            params = config[name].get("ros__parameters", config[name])
            if params.get("brightness_continuous", True):
                self.get_logger().info(f"{name} keeps the continuous auto exposure")
                continue
            if not self.freeze(name):
                self.failed.append(name)

    def freeze(self, cam_name: str) -> bool:
        settled = self.wait_until_settled(cam_name)
        if settled is None:
            self.get_logger().error(
                f"The exposure of {cam_name} did not settle, it stays automatic"
            )
            return False
        exposure, gain = settled
        # each setter also switches its auto function off
        if not self.call(
            SetExposure,
            f"{cam_name}/set_exposure",
            SetExposure.Request(target_exposure=exposure),
        ) or not self.call(
            SetGain, f"{cam_name}/set_gain", SetGain.Request(target_gain=gain)
        ):
            self.get_logger().error(f"Failed to fix the exposure of {cam_name}")
            return False
        self.get_logger().info(
            f"Fixed {cam_name}: exposure {exposure:.0f} us, gain {gain:.3f}"
        )
        return True

    def wait_until_settled(self, cam_name: str) -> tuple[float, float] | None:
        """The (exposure, gain) once the last samples differ by less than the tolerance."""
        samples: deque[tuple[float, float]] = deque(maxlen=self.STABLE_SAMPLES)

        def store(msg: CurrentParams) -> None:
            if msg.success and msg.exposure > 0.0:
                samples.append((msg.exposure, msg.gain))

        subscription = self.create_subscription(
            CurrentParams, f"{cam_name}/current_params", store, 10
        )
        deadline = self.get_clock().now().nanoseconds + int(
            self.get_parameter("timeout_s").value * 1e9
        )
        try:
            while rclpy.ok() and self.get_clock().now().nanoseconds < deadline:
                rclpy.spin_once(self, timeout_sec=0.5)
                if len(samples) < self.STABLE_SAMPLES:
                    continue
                exposures, gains = zip(*samples)
                if (
                    max(exposures) - min(exposures)
                    <= self.STABLE_TOLERANCE * max(exposures)
                    and max(gains) - min(gains) <= self.STABLE_TOLERANCE
                ):
                    return samples[-1]
            return None
        finally:
            self.destroy_subscription(subscription)

    def call(self, srv_type: type, service: str, request) -> bool:
        client = self.create_client(srv_type, service)
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"Service {service} not available")
            return False
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.result() is not None and future.result().success


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PylonExposureFreezer()
    failed = node.failed
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(1 if failed else 0)


if __name__ == "__main__":
    main()
