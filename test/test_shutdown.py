"""Both nodes must exit cleanly, so launch does not report a normal stop as a crash."""

import importlib
import signal
import subprocess
import sys
import time

import pytest
import rclpy
from conftest import ROOT
from geometry_msgs.msg import Twist


@pytest.mark.parametrize("script", ["cmd_vel_filter.py", "odometry_node.py"])
@pytest.mark.parametrize(
    "stop_signals",
    [
        [signal.SIGINT],
        [signal.SIGTERM],
        # Ctrl-C on ros2 launch reaches the nodes from the terminal and from launch.
        [signal.SIGINT, signal.SIGINT],
    ],
)
def test_exits_cleanly(script, stop_signals):
    process = subprocess.Popen(
        [sys.executable, str(ROOT / "src" / script)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    time.sleep(2)
    for stop_signal in stop_signals:
        process.send_signal(stop_signal)
        time.sleep(0.003)
    output, _ = process.communicate(timeout=10)
    assert "Traceback" not in output, output
    assert process.returncode == 0


@pytest.mark.parametrize("module", ["cmd_vel_filter", "odometry_node"])
def test_signal_just_before_ros_is_used_is_a_clean_exit(monkeypatch, module):
    def spin(node):
        rclpy.shutdown()
        node.create_publisher(Twist, "late", 1)  # raises, like any use after shutdown

    monkeypatch.setattr(rclpy, "spin", spin)
    monkeypatch.setattr(signal, "signal", lambda *args: None)
    importlib.import_module(module).main()


@pytest.mark.parametrize("module", ["cmd_vel_filter", "odometry_node"])
def test_real_errors_are_still_reported(monkeypatch, module):
    def spin(node):
        raise RuntimeError("bug")

    monkeypatch.setattr(rclpy, "spin", spin)
    monkeypatch.setattr(signal, "signal", lambda *args: None)
    with pytest.raises(RuntimeError, match="bug"):
        importlib.import_module(module).main()
