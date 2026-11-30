"""Поочерёдно проверить суставы и сверить положение pen_tip по данным Gazebo."""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path
from tempfile import TemporaryDirectory

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from design.model import CHECKPOINT, CONFIG, HOME, JOINTS, tip_mm  # noqa: E402
from verification.layout import inverse  # noqa: E402

MODEL = "/model/so101_a4"


class Demo(Node):
    def __init__(self):
        super().__init__("so101_gazebo_demo")
        self.positions = {}
        self.tip = None
        self.pose_frame = None
        self.pose_count = 0
        self.state_count = 0
        self.move_commands = [self.create_publisher(Float64, f"{MODEL}/joint/{joint}/cmd_pos", 10)
                              for joint in JOINTS]
        self.create_subscription(JointState, "/world/a4/model/so101_a4/joint_state", self.on_joints, 10)
        self.create_subscription(TFMessage, f"{MODEL}/pose", self.on_poses, 10)

    def on_joints(self, msg):
        self.positions = dict(zip(msg.name, msg.position))
        self.state_count += 1

    def on_poses(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id.split("::")[-1].split("/")[-1] == "pen_tip":
                t = transform.transform.translation
                self.tip = [1000 * t.x, 1000 * t.y, 1000 * t.z]
                self.pose_frame = (transform.header.frame_id, transform.child_frame_id)
                self.pose_count += 1
                break

    def move(self, label, command):
        deadline = time.monotonic() + 20
        stable_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            for publisher, target in zip(self.move_commands, command):
                publisher.publish(Float64(data=target))
            rclpy.spin_once(self, timeout_sec=.05)
            if self.tip is None or not all(name in self.positions for name in JOINTS):
                continue
            actual = list(self.positions[name] for name in JOINTS)
            expected = tip_mm(actual)
            error = math.dist(self.tip, expected)
            if all(abs(current - goal) <= tol for current, goal, tol in zip(actual, command, (.012, .012, .001))):
                stable_since = stable_since or time.monotonic()
                if time.monotonic() - stable_since >= .45 and error <= .70:
                    report = {"pose": label, "command_rad_rad_m": command, "actual_rad_rad_m": actual,
                              "gazebo_tip_mm": self.tip, "fk_at_measured_joints_mm": expected,
                              "error_mm": error, "gazebo_frame": self.pose_frame}
                    print(json.dumps(report), flush=True)
                    return report
            else:
                stable_since = None
        raise RuntimeError(f"{label}: Gazebo не достиг цели {command}; суставы {self.positions} "
                           f"({self.state_count} сообщений), кончик {self.tip} "
                           f"({self.pose_count} сообщений), кадр {self.pose_frame}")



def screenshot(folder, label):
    """Дождаться, когда графическое окно отрисует и удержит контрольную позу."""
    from PIL import Image, ImageStat

    previous = None
    stable_since = None
    deadline = time.monotonic() + 30
    with TemporaryDirectory(dir=folder) as temp:
        directory = Path(temp)
        while time.monotonic() < deadline:
            try:
                response = subprocess.run(
                    ["gz", "service", "-s", "/gui/screenshot", "--reqtype", "gz.msgs.StringMsg",
                     "--reptype", "gz.msgs.Boolean", "--timeout", "1000",
                     "--req", "data: " + json.dumps(str(directory.resolve()))],
                    capture_output=True, text=True, timeout=6)
            except subprocess.TimeoutExpired:
                continue
            if response.returncode != 0 or "true" not in response.stdout:
                time.sleep(.25)
                continue
            image = None
            for _ in range(30):
                for candidate in directory.glob("*.png"):
                    try:
                        with Image.open(candidate) as frame:
                            image = frame.convert("RGB").resize((160, 100))
                        break
                    except OSError:
                        continue
                if image is not None:
                    break
                time.sleep(.1)
            if image is None:
                continue
            signature = image.tobytes()
            if signature != previous or max(ImageStat.Stat(image).stddev) < 10:
                stable_since = None
            else:
                stable_since = stable_since or time.monotonic()
                if time.monotonic() - stable_since >= 1.5:
                    candidate.replace(folder / f"gazebo-{label}.png")
                    return
            candidate.unlink()
            previous = signature
            time.sleep(.55)
    raise RuntimeError(f"Gazebo не отрисовал устойчивый кадр для позы {label}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--snapshots", type=Path)
    args = parser.parse_args()
    qx, qy = map(math.radians, inverse(195, 0, CONFIG))
    poses = [("home", HOME), ("shoulder", (-.45, *HOME[1:])), ("elbow", (-.45, 1.22, HOME[2])),
             ("checkpoint", CHECKPOINT), ("above_paper", (qx, qy, .016)), ("on_paper", (qx, qy, .001))]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.snapshots:
        args.snapshots.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Demo()
    report = {"passed": False, "poses": []}
    try:
        if args.snapshots:
            # Gazebo GUI может подключиться после первого сообщения с позой робота.
            # Дожидаемся сцены и задаём движение, которое уже увидит графический клиент.
            with TemporaryDirectory(dir=args.snapshots) as ready:
                screenshot(Path(ready), "ready")
            node.move("prepare_camera", CHECKPOINT)
        for label, pose in poses:
            report["poses"].append(node.move(label, pose))
            if args.snapshots and label in ("home", "checkpoint", "on_paper"):
                screenshot(args.snapshots, label)
        report["passed"] = True
    finally:
        args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
