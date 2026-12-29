"""Record arm joint positions for calibration without commanding motion."""

import argparse
import math
import tempfile
import time
from collections import deque
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
CONFIG_DIR = Path.home() / "ceai_ws/src/aegis_ros/aegis_utils/config"
STILL_TOLERANCE_RAD = 0.001
DUPLICATE_TOLERANCE_RAD = math.radians(1.0)
STILL_SECONDS = 0.3
MAX_GAP_SECONDS = 0.15
MAX_AGE_SECONDS = 0.5
Position = dict[str, float]


def validate_position(values: Position) -> Position:
    if not isinstance(values, dict) or set(values) != set(JOINTS):
        raise ValueError("Expected exactly six arm joints.")
    if any(
        type(v) not in (int, float) or not math.isfinite(v) for v in values.values()
    ):
        raise ValueError("Joint positions must be finite numbers.")
    return {name: float(values[name]) for name in JOINTS}


def load_positions(path: Path) -> list[Position]:
    if not path.exists():
        return []
    with path.open() as stream:
        data = yaml.safe_load(stream)
    if (
        not isinstance(data, dict)
        or set(data) != {"positions"}
        or not isinstance(data["positions"], list)
    ):
        raise ValueError(f"Invalid positions file: {path}")
    return [validate_position(row) for row in data["positions"]]


def write_positions(path: Path, positions: list[Position]) -> None:
    # Replace only after a complete write, on the same filesystem.
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as stream:
        tmp = Path(stream.name)
        try:
            yaml.safe_dump({"positions": positions}, stream, sort_keys=False)
            stream.close()
            tmp.replace(path)
        finally:
            tmp.unlink(missing_ok=True)


def same_position(first: Position, second: Position) -> bool:
    return all(
        abs(first[name] - second[name]) <= DUPLICATE_TOLERANCE_RAD for name in JOINTS
    )


class CalibPositionsCollector(Node):
    def __init__(self):
        super().__init__("calib_positions_collect")
        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            qos_profile_sensor_data,
        )
        self.sample = None
        self.missing_joints = set()

    def joint_state_callback(self, msg: JointState) -> None:
        missing = set(JOINTS).difference(msg.name)
        if len(missing) == len(JOINTS):
            return  # Ignore separate gripper messages.
        self.missing_joints = missing
        if missing:
            return
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            raise ValueError("Malformed JointState names or positions.")
        values = dict(zip(msg.name, msg.position))
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        self.sample = stamp, validate_position({name: values[name] for name in JOINTS})

    def get_current_positions(self, require_still: bool) -> Position:
        # Spin only on demand. Discard samples queued while waiting for input.
        start = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 3.0
        self.missing_joints.clear()
        window = deque()
        reason = "No arm messages received on /joint_states."
        last_stamp = start
        while rclpy.ok() and time.monotonic() < deadline:
            self.sample = None
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.sample is None:
                continue
            stamp, current = self.sample
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp <= last_stamp or not 0 <= age <= MAX_AGE_SECONDS:
                reason = "Stale, future or non-increasing /joint_states timestamps."
                continue
            if not require_still:
                return current
            gap = (stamp - last_stamp) / 1e9
            last_stamp = stamp
            if window and gap > MAX_GAP_SECONDS:
                window.clear()
                reason = f"Arm sample gap {gap:.3f} s exceeds {MAX_GAP_SECONDS} s."
            elif not window:
                reason = "Too few fresh arm samples to confirm stability."
            window.append((stamp, current))
            # Keep the last sample at or before the start of the interval.
            cutoff = stamp - int(STILL_SECONDS * 1e9)
            while len(window) > 1 and window[1][0] <= cutoff:
                window.popleft()
            if window[0][0] > cutoff:
                continue
            average = {}
            for name in JOINTS:
                values = [position[name] for _, position in window]
                span = max(values) - min(values)
                if span > STILL_TOLERANCE_RAD:
                    reason = f"Unstable {name}: range {span:.6f} rad."
                    break
                average[name] = math.fsum(values) / len(values)
            else:
                return average
        if self.missing_joints:
            reason = "Missing arm joints: " + ", ".join(sorted(self.missing_joints))
        raise TimeoutError(reason)


def collect(node: CalibPositionsCollector, path: Path) -> None:
    positions = load_positions(path)
    initial_count = len(positions)
    print(f"Output: {path} (loaded {initial_count} positions)")
    while rclpy.ok():
        command = input("[S] Save  [P] Print  [U] Undo  [Q] Quit > ").strip().lower()
        try:
            if command == "q":
                return
            if command == "u":
                if len(positions) == initial_count:
                    print("No positions added in this session.")
                    continue
                updated = positions[:-1]
                message = f"Removed position {len(positions)}."
            elif command in ("s", "p"):
                if command == "s":
                    print("Collecting stable joint positions...")
                current = node.get_current_positions(require_still=command == "s")
                current = {name: round(value, 4) for name, value in current.items()}
                for name, value in current.items():
                    print(f"{name}: {value:.4f} rad")
                if command == "p":
                    continue
                duplicate = next(
                    (
                        i
                        for i, row in enumerate(positions, 1)
                        if same_position(row, current)
                    ),
                    None,
                )
                if duplicate is not None:
                    limit = math.degrees(DUPLICATE_TOLERANCE_RAD)
                    print(
                        f"Skipped: within {limit:g}° per joint of position {duplicate}."
                    )
                    continue
                updated = positions + [current]
                message = f"Saved position {len(updated)}."
            else:
                print("Choose S, P, U or Q.")
                continue
            write_positions(path, updated)
            positions = updated
            print(message)
        except (ValueError, OSError, yaml.YAMLError) as error:
            print(f"Command failed: {error}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "-c",
        "--camera",
        default="scene_front",
        choices=["scene", "scene_front"],
        help="Camera for which calibration positions are recorded.",
    )
    parser.add_argument(
        "--output", type=Path, help="Override the destination YAML file."
    )
    args = parser.parse_args(remove_ros_args()[1:])
    camera = args.camera
    path = (
        args.output.expanduser() if args.output else CONFIG_DIR / f"cam_{camera}.yaml"
    )
    print(f"Camera: {camera}")
    rclpy.init()
    node = CalibPositionsCollector()
    try:
        collect(node, path)
    except (KeyboardInterrupt, EOFError):
        print("Recording stopped.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
