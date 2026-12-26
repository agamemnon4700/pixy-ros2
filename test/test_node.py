"""The node against the fake camera. Skipped where ROS 2 is not installed."""

import time

import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import Vector3  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from pixy_ros2 import camera as cam  # noqa: E402
from pixy_ros2 import probe  # noqa: E402
from pixy_ros2.node import PixyNode  # noqa: E402


@pytest.fixture
def ros(monkeypatch, tmp_path):
    monkeypatch.setattr(cam, "DEFAULT_STOP_FILES", (str(tmp_path / "estop"),))
    rclpy.init()
    node = PixyNode(parameter_overrides=[Parameter("device", value="fake"), Parameter("brightness", value=20)])
    listener = rclpy.create_node("listener")
    seen = {"position": [], "status": []}
    listener.create_subscription(Vector3, "pixy/position", seen["position"].append, 10)
    listener.create_subscription(String, "pixy/status", lambda m: seen["status"].append(m.data), 10)
    target = listener.create_publisher(Vector3, "pixy/target", 1)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(listener)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)

    spin(0.5)
    yield node, target, seen, spin, tmp_path
    node.destroy_node()
    listener.destroy_node()
    rclpy.shutdown()


def test_start_up_moves_nothing_and_applies_settings(ros):
    node, _, seen, _, _ = ros
    assert node.camera.device.writes == [(probe.BRIGHTNESS, 20)]
    assert seen["position"] and (seen["position"][-1].x, seen["position"][-1].y) == (0.0, 0.0)


def test_target_moves_and_is_reported(ros):
    _, target, seen, spin, _ = ros
    target.publish(Vector3(x=8.0, y=-4.0))
    spin(1.5)
    assert (seen["position"][-1].x, seen["position"][-1].y) == (8.0, -4.0)


def test_stop_file_refuses(ros):
    node, target, seen, spin, tmp_path = ros
    (tmp_path / "estop").write_text("")
    target.publish(Vector3(x=8.0))
    spin(0.5)
    assert any("refused" in s for s in seen["status"])
    assert probe.PAN_ABSOLUTE not in [c for c, _ in node.camera.device.writes]


def test_settings_can_change_while_running(ros):
    node = ros[0]
    assert node.set_parameters([Parameter("auto_exposure", value=False)])[0].successful
    assert node.set_parameters([Parameter("exposure", value=50)])[0].successful
    assert not node.set_parameters([Parameter("exposure", value=999999)])[0].successful
    assert not node.set_parameters([Parameter("max_speed", value=50.0)])[0].successful
    assert node.camera.device.values[probe.EXPOSURE_ABSOLUTE] == 50
